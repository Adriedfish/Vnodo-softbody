package com.bamng.core;

/**
 * BcShell: the visible soft shell (VehicleBody's 780-node / 4814-beam lattice)
 * simulated by the Beamcraft-style {@link BcKernel} instead of the old
 * anchor/8-substep {@link SoftBodyWorld} solver.
 *
 * <p>Per 20 Hz tick: the bridge has already updated each node's target (the
 * undeformed vehicle-frame anchor) and rigidly carried the node positions
 * with the truck.  This class copies the node state into the kernel, runs
 * 1600 Hz substeps with anchor springs (target + plastic offset) on the
 * anchored nodes, and writes positions/velocities (and beam rest length /
 * broken flags) back into the SoftNode/SoftBeam objects so rendering,
 * damage bookkeeping and the collision field keep reading the same objects.</p>
 */
public final class BcShell {
    public final SoftBodyWorld world;
    public final BcCoupledStep simulation=new BcCoupledStep(this);
    public final BcKernel kernel;
    public final float[] anchorK;
    private final float[] anchorC;
    private final float[] shearRatio;
    private final boolean[] slipped;
    private final double[] workStart;
    private final org.joml.Vector3f up=new org.joml.Vector3f(0,1,0);
    public double mountWork,beamWork;
    private final BcCrushContact crushContact;
    private final org.joml.Quaternionf pose=new org.joml.Quaternionf(),turn=new org.joml.Quaternionf();
    private final org.joml.Vector3f tmp=new org.joml.Vector3f();
    private final org.joml.Vector3f axis=new org.joml.Vector3f();
    private final float[] tx, ty, tz;
    private final float[] restOffset;
    public double maxLag;
    public double maxSpeed;
    public int yieldBumps;
    public int depenetrated;
    /** Velocity of the truck frame (for relative anchor damping; the shell carries its own velocity). */
    public float frameVx, frameVy, frameVz;
    /** Rigid-follow displacement applied to the node positions this tick (for depenetration). */
    public float shiftX, shiftY, shiftZ;
    private double lastShiftX, lastShiftY, lastShiftZ;
    private double lastVxForInertia, lastVyForInertia, lastVzForInertia;
    private boolean hasShift;
    private final VoxelSnapshot.Hit hit = new VoxelSnapshot.Hit();
    private boolean carried, contact;
    private double supportX,supportY,supportZ,supportWeight;
    private int lastBroken,lastGroups;
    private double quietTime;
    public int solvedSubsteps;
    private double blockedX, blockedZ;
    private double reactionAx,reactionAz;
    private double hitX,hitY,hitZ,hitWeight;
    public double plasticWork;
    private final float[] yieldScale;
    public final PanelFolds folds;
    // Per-contact upper bound for the extra swept weld and beam plasticity.
    // Accumulate all proposals before applying them so node order cannot
    // allocate the entire impact to one side of the vehicle.
    private final double[] slideX, slideZ, shortening;
    private double lastMass, lastSpeedSq, remainingWork;
    private boolean loading;
    // Keep the yield branch open for a physical relaxation interval.
    // The previous implementation discarded the state at every synchronization.
    private double relaxation;
    private final boolean[] wallNode;
    double rmsSpeed;
    public String contactPart;

    /** Authored longitudinal section, current world-space node extents. */
    public boolean sectionBounds(double center, double half, double[] out) {
        boolean[] detached=world.detachedMask();
        out[0]=out[1]=out[2]=Double.POSITIVE_INFINITY;
        out[3]=out[4]=out[5]=Double.NEGATIVE_INFINITY;
        for (SoftNode n : world.nodes) {
            if ((detached!=null && detached[n.index]) || Math.abs(n.rest.x-center)>half+n.radius) continue;
            var p=n.position;
            if (!Double.isFinite(p.x+p.y+p.z)) continue;
            out[0]=Math.min(out[0],p.x-n.radius);
            out[1]=Math.min(out[1],p.y-n.radius);
            out[2]=Math.min(out[2],p.z-n.radius);
            out[3]=Math.max(out[3],p.x+n.radius);
            out[4]=Math.max(out[4],p.y+n.radius);
            out[5]=Math.max(out[5],p.z+n.radius);
        }
        return out[0]<=out[3];
    }

    /**
     * Transport the whole relative displacement (including the elastic part)
     * and its velocity in the same rotating frame. Target motion alone does
     * not rotate a pre-existing dent. Detached debris stays in world space.
     */
    public void carry(double x, double y, double z, org.joml.Quaternionfc orientation,
                      org.joml.Quaternionfc spawn, org.joml.Quaternionf previous,
                      VoxelSnapshot snap) {
        pose.set(spawn).conjugate().premul(orientation).normalize();
        turn.set(previous).conjugate().premul(orientation).normalize();
        boolean[] detached = world.detachedMask();
        orientation.transformPositiveY(up);
        orientation.transformPositiveZ(axis).negate();
        carried = true;
        supportX=supportY=supportZ=supportWeight=0;
        contact = false;
        contactPart = null;
        blockedX = blockedZ = 0;
        hitX=hitY=hitZ=hitWeight=0;
        plasticWork=0;
        java.util.Arrays.fill(slideX,0);
        java.util.Arrays.fill(slideZ,0);
        java.util.Arrays.fill(wallNode,false);
        double motion = 0, mass = 0;
        for (SoftNode n : world.nodes) {
            if (detached != null && detached[n.index]) {
                continue;
            }
            turn.transform(tmp.set(n.plasticX, n.plasticY, n.plasticZ));
            n.plasticX = tmp.x; n.plasticY = tmp.y; n.plasticZ = tmp.z;
            turn.transform(tmp.set(n.velocity.x, n.velocity.y, n.velocity.z));
            n.velocity.set(tmp.x, tmp.y, tmp.z);
            double speed2 = n.velocity.x*n.velocity.x + n.velocity.y*n.velocity.y + n.velocity.z*n.velocity.z;
            motion += n.mass * speed2;
            mass += n.mass;
            if (speed2 > 4) contact = true;
            double ox = n.position.x, oy = n.position.y, oz = n.position.z, previousY=oy;
            turn.transform(tmp.set(ox - n.targetX, oy - n.targetY, oz - n.targetZ));
            double ex = tmp.x, ey = tmp.y, ez = tmp.z;
            pose.transform(tmp.set(n.localX, n.localY, n.localZ));
            n.targetX = x + tmp.x;
            n.targetY = y + tmp.y;
            n.targetZ = z + tmp.z;
            double dx = n.targetX + ex - ox, dy = n.targetY + ey - oy, dz = n.targetZ + ez - oz;
            // Stop only the incoming component. Unlike a destination test this
            // also catches a wall crossed completely at 100+ km/h.
            if (snap != null && !(n.anchored && n.roadWheel())) {
                boolean swept=snap.sweep(ox,oy,oz,dx,dy,dz,hit);
                if (swept && snap.groundSeam(hit,ox,oy,oz,dx,dy,dz)) {
                    // Step up only to the exposed surface, then sweep the
                    // entire remaining horizontal path for a wall behind it.
                    double raised=hit.top+0.0001;
                    dy=Math.max(0,oy+dy-raised);
                    oy=raised;
                    swept=snap.sweep(ox,oy,oz,dx,dy,dz,hit);
                    contact=true;
                }
                if (swept) {
                    double f = hit.fraction;
                    // The lowest authored row sits at road height. Keep
                    // supporting it without waking all the beams for small
                    // vertical tyre/suspension oscillations.
                    // A smooth ramp is a support surface. Only normal motion
                    // should wake a settled panel, not the ascent along it.
                    double normalTravel=hit.axis==4 ? dx*hit.nx+dy*hit.ny+dz*hit.nz : dy;
                    double normalOffset=hit.axis==4 ? ex*hit.nx+ey*hit.ny+ez*hit.nz : ey;
                    if ((hit.axis!=2 && hit.axis!=4) || Math.abs(normalTravel)>0.01
                            || Math.abs((1-f)*normalTravel-normalOffset)>0.02) {
                        contactPart = n.part;
                        contact = true;
                    }
                    if (hit.axis==1 || hit.axis==3) {
                        wallNode[n.index]=true;
                        double w=n.mass*Math.abs(hit.axis==1 ? dx : dz);
                        hitX+=w*(ox+dx*f); hitY+=w*(oy+dy*f); hitZ+=w*(oz+dz*f); hitWeight+=w;
                        // The weld can only yield in compression at a real
                        // contact, beyond the elastic travel F_yield / k.
                        if (n.anchored && n.anchorStiffness>0 && !n.roadWheel()) {
                            boolean alongX=hit.axis==1;
                            double sign=Math.signum(alongX?dx:dz);
                            double travel=sign*(alongX ? n.targetX+n.plasticX-(ox+dx*f)
                                    : n.targetZ+n.plasticZ-(oz+dz*f));
                            double excess=travel-mountYield[n.index]/n.anchorStiffness;
                            if (excess>0) {
                                double used=Math.sqrt(n.plasticX*n.plasticX+n.plasticY*n.plasticY+n.plasticZ*n.plasticZ);
                                double slide=Math.min(excess,Math.max(0,mountTravel[n.index]-used));
                                if (alongX) slideX[n.index]=-sign*slide; else slideZ[n.index]=-sign*slide;
                                plasticWork+=slide*mountYield[n.index];
                            }
                        }
                    }
                    if (hit.axis==4) {
                        double push=0.0001-(1-f)*(dx*hit.nx+dy*hit.ny+dz*hit.nz);
                        dx+=push*hit.nx; dy+=push*hit.ny; dz+=push*hit.nz;
                    } else if (hit.axis == 1) {
                        blockedX += n.mass * dx;
                        dx = dx * f - Math.copySign(0.0001,dx);
                    } else if (hit.axis == 3) {
                        blockedZ += n.mass * dz;
                        dz = dz * f - Math.copySign(0.0001,dz);
                    } else {
                        // A rolled cab carries the chassis through its side and roof.
                        // Clipping the skin alone lets the truss fall through it.
                        if(dy<0 && n.anchored && upperCab(n.part)) {
                            double w=-dy*n.mass;
                            supportWeight+=w;
                            supportX+=w*(ox+dx*f);
                            supportY+=w*(oy+dy*f);
                            supportZ+=w*(oz+dz*f);
                        }
                        dy = dy * f - Math.copySign(0.0001,dy);
                        // A floor hit still leaves horizontal travel. Sweep that
                        // segment as well, especially at the wall/floor seam.
                        boolean second=snap.sweep(ox,oy,oz,dx,dy,dz,hit);
                        if(second && snap.groundSeam(hit,ox,oy,oz,dx,dy,dz)) {
                            oy=hit.top+0.0001;
                            dy=0;
                            second=snap.sweep(ox,oy,oz,dx,dy,dz,hit);
                        }
                        if (second && (hit.axis==1 || hit.axis==3)) {
                            wallNode[n.index]=true;
                            contact=true;
                            contactPart=n.part;
                            double q=hit.fraction;
                            double w=n.mass*Math.abs(hit.axis==1 ? dx : dz);
                            hitX+=w*(ox+dx*q); hitY+=w*(oy+dy*q); hitZ+=w*(oz+dz*q); hitWeight+=w;
                            if(hit.axis==1) {
                                blockedX+=n.mass*dx;
                                dx=dx*q-Math.copySign(0.0001,dx);
                            } else {
                                blockedZ+=n.mass*dz;
                                dz=dz*q-Math.copySign(0.0001,dz);
                            }
                        }
                    }
                } else if (snap.isSolid(ox+dx,oy+dy,oz+dz)) {
                    contactPart = n.part;
                    contact = true;
                }
            }
            // Sliding along the first face can cross a second face at a
            // corner. Re-sweep the clipped trajectory before committing it.
            if (snap!=null && wallNode[n.index] && snap.sweep(ox,oy,oz,dx,dy,dz,hit)
                    && hit.axis!=4) {
                double span=hit.axis==1?dx:hit.axis==2?dy:dz;
                double fraction=Math.max(0,hit.fraction-0.0001/Math.abs(span));
                dx*=fraction; dy*=fraction; dz*=fraction;
            }
            carryX[n.index]=dx; carryY[n.index]=dy; carryZ[n.index]=dz;
            n.position.set(ox+dx, oy+dy, oz+dz);
            n.previous.set(ox,previousY,oz);
        }
        // Support is a property of the whole loose panel. Its upper
        // nodes need not contact the floor for the panel to sleep.
        if(detached!=null) for(var island:world.debris()) {
            boolean supported=false;
            double v2=0;
            for(var n:island.nodes) {
                if(!supported && snap!=null)
                    supported=snap.isSolid(n.position.x,n.position.y-0.02,n.position.z);
                var v=n.velocity;
                v2+=v.x*v.x+v.y*v.y+v.z*v.z;
            }
            if(!supported || v2>0.01*island.nodes.size()) {contact=true;break;}
        }
        if (hitWeight>0) {
            if (!loading) {
                // Standalone shell replays may not have a truss sample yet.
                remainingWork = lastMass>0 ? 0.5*lastMass*lastSpeedSq
                        : 0.5*mass*(lastVxForInertia*lastVxForInertia+lastVzForInertia*lastVzForInertia);
            }
            loading=true;
        } else loading=false;
        previous.set(orientation);
        rmsSpeed = Math.sqrt(motion / Math.max(1, mass));
        if (rmsSpeed > 0.12 || Math.abs(turn.w) < 0.99995) contact = true;
    }

    /** Transfer the incoming momentum stopped by the sweep. Only the
     * normal motion still present after the chassis collision can be lost. */
    public void react(BcVehicle v, double dt) {
        // In addition to the incoming skin momentum, transfer the support
        // impulse generated by the compressed beams during the substeps.
        if (kernel.wallJx*blockedX>0) blockedX+=dt*kernel.wallJx;
        if (kernel.wallJz*blockedZ>0) blockedZ+=dt*kernel.wallJz;
        reactionAx=reactionAz=0;
        if(supportWeight>0 && v.upY<0.6) {
            double x=supportX/supportWeight,y=supportY/supportWeight,z=supportZ/supportWeight;
            var normal=v.impact(x,y,z,0,1,0);
            if(normal.speed<0) {
                double j=-normal.speed/normal.inverseMass;
                normal.apply(j);
                var tx=v.impact(x,y,z,1,0,0);
                var tz=v.impact(x,y,z,0,0,1);
                double slip=Math.hypot(tx.speed,tz.speed);
                if(slip>1e-6) {
                    var friction=v.impact(x,y,z,tx.speed,0,tz.speed);
                    friction.apply(-Math.min(j*v.kernel.muK,slip/friction.inverseMass));
                }
                v.computePose();
            }
        }
        double mag=Math.hypot(blockedX,blockedZ);
        if (mag>1e-9 && hitWeight>0) {
            BcImpact impact = v.impact(hitX/hitWeight,hitY/hitWeight,hitZ/hitWeight,
                    -blockedX,0,-blockedZ);
            // Allow recovery of elastic bumper travel. Cap the restitution
            // by available reaction and reduce it as plastic work increases.
            if (impact.speed<0) {
                double energy=0.5*impact.speed*impact.speed/impact.inverseMass;
                // Bound recovered speed by the bumper's elastic travel per tick.
                // Once the structure is crushing, the beams already account
                // for unloading. Reserve additional rebound for elastic bumps.
                double elastic=Math.max(0,Math.min(1,(4.0+impact.speed)/2.0));
                double restitution=0.42*elastic*Math.sqrt(Math.max(0,1-plasticWork/energy));
                double impulse=Math.min(mag/dt,-(1+restitution)*impact.speed/impact.inverseMass);
                impact.apply(impulse);
                impact.slide(hitX/hitWeight-v.baseX,hitY/hitWeight-v.baseY,hitZ/hitWeight-v.baseZ,
                        -blockedX,-blockedZ,impulse);
                reactionAx=-blockedX*impulse/(mag*v.totalMass*dt);
                reactionAz=-blockedZ*impulse/(mag*v.totalMass*dt);
            }
            v.computePose();
        }
        lastMass=v.totalMass;
        lastSpeedSq=v.vx*v.vx+v.vz*v.vz;
        blockedX = blockedZ = 0;
    }

    public BcShell(SoftBodyWorld world) {
        this.world = world;
        crushContact=new BcCrushContact(world);
        this.kernel = new BcKernel(world);
        wallNode=new boolean[kernel.n];
        slideX=new double[kernel.n]; slideZ=new double[kernel.n];
        shortening=new double[kernel.m];
        restOffset = new float[kernel.m];
        this.kernel.carriedTire = new boolean[this.kernel.n];
        // The crush-lattice beam limits (deform / strength) were tuned for the
        // old anchor solver.  At the 2000 Hz Bc kernel an 8 m/s wall hit was
        // purely elastic (no beam yielded) - scale them down so an 8 m/s
        // impact actually deforms the shell.
        double crushScale = Double.parseDouble(
                System.getProperty("vnodo.bc.crushScale", "0.25"));
        if (crushScale > 0.0 && crushScale != 1.0) {
            for (int i = 0; i < this.kernel.m; i++) {
                // The four wheel tethers (region "wheel", breakGroups
                // wheel_fl/fr/rl/rr) are the wheel part-loss signal, not crush
                // members.  They are already the weakest members (12 kN
                // nominal, x3 breakScale = 36 kN) and the suspension targets
                // move their ends at spawn; scaling them by 0.25 (9 kN) let the
                // first spawn tick tear all four and fire groupBroken for
                // every wheel group (18:40 log).  Leave them at the authored
                // strength and scale only the crush lattice.
                if (i < this.world.beams.size()
                        && ("wheel".equals(this.world.beams.get(i).region)
                        || this.world.beams.get(i).breakGroups.contains("tire"))) {
                    continue;
                }
                this.kernel.deform[i] *= (float) crushScale;
                this.kernel.strength[i] *= (float) crushScale;
            }
        }
        yieldScale=new float[kernel.m];
        for (int i=0;i<kernel.m;i++)
            yieldScale[i]=(float)(kernel.deform[i]/Math.max(1,world.beams.get(i).beamDeform));
        kernel.compressionYield=kernel.deform.clone();
        kernel.tensileLimit=new float[kernel.m];
        kernel.tearDamage=new float[kernel.m];
        kernel.crushRate=new float[kernel.m];
        roofYield=new float[kernel.m];
        foldSlope=new float[kernel.n];
        carryX=new double[kernel.n];carryY=new double[kernel.n];carryZ=new double[kernel.n];
        double crown=Double.NEGATIVE_INFINITY;
        for(var n0:world.nodes) if("cab_pillar".equals(n0.part)) crown=Math.max(crown,n0.rest.y);
        for(var node:world.nodes) {
            // T15 side view, x forward. A-post feet, cowl knee and header
            // lie on three different panels. Yield across the inclined post.
            if("cab_upper".equals(node.part) && node.rest.x>0.70 && node.rest.y>crown-0.50)
                foldSlope[node.index]=0.40f/0.775f;
            if("cab_pillar".equals(node.part) && node.rest.y>crown-0.01 && Math.abs(node.rest.x-0.125)<0.05)
                foldSlope[node.index]=1.1f;
            // Inclined shear at the bed crossmember. The central span
            // can buckle up under forward slip while the end hoops hold.
            if(("bed_floor".equals(node.part) || node.part.startsWith("bed_wall") || "bed".equals(node.part))
                    && node.rest.x<-.40 && node.rest.x> -2.22) {
                double mode=Math.sin(Math.PI*(-node.rest.x-.40)/1.82);
                foldSlope[node.index]=(float)(.42*mode*mode);
            }
        }
        kernel.compressionSpring=kernel.spring.clone();
        kernel.tearTravel=new float[kernel.m];
        kernel.minRest=new float[kernel.m];
        kernel.maxRest=new float[kernel.m];
        kernel.workLeft=new float[kernel.m];
        workStart=new double[kernel.m];
        for(int i=0;i<kernel.m;i++) {
            var beam=world.beams.get(i);
            var a=world.nodes.get(beam.a);
            var b=world.nodes.get(beam.b);
            // Resolve axial folding along the existing front lattice.
            // The bumper end yields first, with longer relaxation at the
            // firewall. Transverse bracing retains the ordinary flow law.
            if ("engine_bay".equals(a.part) && "engine_bay".equals(b.part)) {
                double axial=Math.abs(a.rest.x-b.rest.x);
                if(axial>0.5*beam.originalRestLength) {
                    double depth=Math.max(0,2.275-(a.rest.x+b.rest.x)*0.5);
                    kernel.crushRate[i]=(float)(1/(0.004+0.012*depth/0.625));
                }
            }
            double length=beam.originalRestLength;
            double plasticTravel=length*Math.max(0,beam.deformLimit);
            double compression=plasticTravel;
            // Short panel joints can close across their gap but tear in peel.
            if (length<0.05 && ("engine_bay".equals(a.part) && frontJoint(b.part)
                    || "engine_bay".equals(b.part) && frontJoint(a.part))) {
                plasticTravel=Math.min(plasticTravel,0.20*length);
            }
            if (a.part.equals(b.part) && ("cab_front".equals(a.part) || "cab".equals(a.part))
                    && Math.abs(a.rest.x-b.rest.x)>0.5*length) {
                boolean front="cab_front".equals(a.part);
                compression=Math.max(compression,length*(front ? 0.40 : 0.24));
                kernel.crushRate[i]=front ? 260 : 130;
            }
            // The cowl must be able to retreat relative to the upper cage.
            // Preserve the tensile load path across the windshield opening.
            if (("cab_front".equals(a.part) && "cab_pillar".equals(b.part)
                    || "cab_front".equals(b.part) && "cab_pillar".equals(a.part))
                    && Math.abs(a.rest.x-b.rest.x)>0.4*length) {
                compression=Math.max(compression,0.30*length);
                kernel.compressionSpring[i]=kernel.spring[i]*0.32f;
                kernel.crushRate[i]=260;
                roofYield[i]=(float)(0.035*length*kernel.compressionSpring[i]);
            }
            // Diagonal ties share the load of one sheet at a fold line.
            if ((foldSlope[a.index]>0 || foldSlope[b.index]>0)
                    && upperCab(a.part) && upperCab(b.part)
                    && Math.abs(a.rest.y-b.rest.y)>0.25*length) {
                kernel.compressionSpring[i]=Math.min(kernel.compressionSpring[i],0.24f*kernel.spring[i]);
                compression=Math.max(compression,0.22*length);
                kernel.crushRate[i]=360;
                roofYield[i]=(float)(0.022*length*kernel.compressionSpring[i]);
            }
            boolean tire=a.roadWheel() || b.roadWheel();
            // Roof press reinforcement is vertical. Longitudinal members
            // buckle under axial compression before their tensile rating.
            if (upperCab(a.part) && upperCab(b.part)
                    && Math.abs(a.rest.x-b.rest.x)>0.15*length) {
                compression=Math.max(compression,0.30*length);
                kernel.crushRate[i]=550;
                // Share axial stiffness across the redundant roof ties.
                // Preserve their original tension and vertical post ratings.
                kernel.compressionSpring[i]=kernel.spring[i]*0.16f;
                kernel.damp[i]*=0.4f;
                roofYield[i]=(float)(0.010*length*kernel.compressionSpring[i]);
            }
            kernel.tearTravel[i]=(float)plasticTravel;
            kernel.minRest[i]=tire ? 0 : (float)Math.max(1e-6,length-compression);
            kernel.maxRest[i]=tire ? Float.POSITIVE_INFINITY : (float)(beam.originalRestLength+plasticTravel);
            kernel.tensileLimit[i]=tire || kernel.spring[i]<=0
                    ? Float.POSITIVE_INFINITY
                    : (float)(beam.originalRestLength+plasticTravel+kernel.deform[i]/kernel.spring[i]);
        }
        folds=new PanelFolds(world);
        int n = this.kernel.n;
        this.anchorK = new float[n];
        this.anchorC = new float[n];
        this.shearRatio=new float[n];
        slipped=new boolean[n];
        java.util.Arrays.fill(shearRatio,1);
        // A lattice sampling point is not a separate full-strength chassis
        // mount. Distribute in-plane compliance among samples in a section.
        java.util.Map<String,Integer> counts=new java.util.HashMap<>();
        for (SoftNode node:world.nodes)
            if (node.anchored && !node.roadWheel()) counts.merge(node.part,1,Integer::sum);
        for (SoftNode node:world.nodes) {
            if (!node.anchored || node.roadWheel() || node.anchorYieldForce==Double.MAX_VALUE) continue;
            // The rear cab wall shares the floor crossmember with the bed.
            boolean rearWall="cab".equals(node.part) && node.rest.x< -0.29;
            shearRatio[node.index]=rearWall ? 0.40f : (float)Math.min(1,4.0/counts.get(node.part));
        }
        this.tx = new float[n];
        this.ty = new float[n];
        this.tz = new float[n];
        for (SoftNode node : world.nodes) {
            if (node.anchored) {
                this.anchorK[node.index] = (float) node.anchorStiffness;
                this.anchorC[node.index] = (float) node.anchorDamping;
            }
        }
        mountYield=new double[n]; mountTravel=new double[n];
        stockCompression=kernel.compressionSpring.clone();
        stockRates=kernel.crushRate.clone();
        stockMinimum=kernel.minRest.clone();
        stockDamping=kernel.damp.clone();
        foldDrag=new float[n];
        tuneMounts();
    }

    private final float[] roofYield, foldSlope;
    private final double[] mountYield,mountTravel;
    private final float[] stockCompression,stockRates;
    private final float[] stockMinimum,stockDamping,foldDrag;
    private float roofScale;

    // Precompute material data on creation and slider changes. Tuning only
    // changes future yielding, never repairs an existing permanent set.
    private void tuneMounts() {
        var tuning=new java.util.HashMap<String,Double>();
        for(String region:VnodoConfig.REGIONS) tuning.put(region,relative(region));
        double body=tuning.get("body"), bed=tuning.get("bed_floor");
        roofScale=(float)body;
        for(SoftNode n:world.nodes) {
            int i=n.index;
            String part=n.part;
            double limit=n.plasticLimit;
            double ratio=switch(part) {
                case "front_bumper","rear_bumper","hood","tailgate" -> tuning.get(VnodoConfig.baseRegion(part));
                case "bed","bed_floor","bed_bulkhead","bed_wall_left","bed_wall_right","side_left","side_right" -> bed;
                default -> body;
            };
            // Retain the onset of yielding at the firewall and bumper.
            // Increase post-yield stroke without losing the early load path.
            if("cab_front".equals(part) || "engine_bay".equals(part) || "front_bumper".equals(part))
                ratio=Math.sqrt(ratio);
            double soft=Math.max(0,1-ratio);
            if("cab_front".equals(part)) limit=Math.max(limit,.32)+.24*soft;
            else if("cab".equals(part) || upperCab(part)) {
                double span=upperCab(part)?1.10:1.25;
                double front=Math.min(1,Math.max(0,(n.rest.x+.30)/span));
                limit=.025+.195*front+soft*(.05+.22*front);
            } else if(part.startsWith("bed") || "rear_bumper".equals(part)) {
                // The bulkhead is braced. Longer rear spans can slide farther
                // as the cargo box compresses against its front crossmember.
                double span=Math.max(0,Math.min(1,(-n.rest.x-.36)/1.895));
                limit+=soft*(.075+.39*span);
            } else if("hood".equals(part)) limit+=soft*.30;
            mountTravel[i]=limit;
            mountYield[i]=n.anchorYieldForce==Double.MAX_VALUE ? Double.MAX_VALUE
                    : n.anchorYieldForce*ratio*(foldSlope[i]>0 && "cab_upper".equals(part)?.72:1);
        }
        for(int i=0;i<kernel.m;i++) {
            SoftBeam b=world.beams.get(i);
            double ratio=tuning.get(VnodoConfig.baseRegion(b.region));
            double soft=Math.max(0,1-ratio);
            if("wheel".equals(b.region)) continue;
            double length=b.originalRestLength;
            var a=world.nodes.get(b.a); var d=world.nodes.get(b.b);
            boolean axial=Math.abs(a.rest.x-d.rest.x)>.4*length;
            boolean rear=a.part.startsWith("bed") && d.part.startsWith("bed");
            boolean rail=rear || upperCab(a.part) || "hood".equals(a.part);
            // Folded rail layers dissipate energy through sliding. Damp
            // relative motion only, so free translation is unaffected.
            boolean nose="engine_bay".equals(a.part) || "engine_bay".equals(d.part)
                    || "front_bumper".equals(a.part) || "front_bumper".equals(d.part);
            kernel.damp[i]=stockDamping[i]*(float)(1+(nose && axial ? 3.6*soft : 0));
            kernel.compressionSpring[i]=stockCompression[i]*(rail ? (float)Math.sqrt(ratio):1f);
            kernel.minRest[i]=axial && rail ? (float)Math.max(.08*length,stockMinimum[i]-.45*length*soft):stockMinimum[i];
            kernel.crushRate[i]=(float)(stockRates[i]/(rail ? ratio : 1.0));
            if(axial && nose && soft>0)
                kernel.crushRate[i]=Math.max(kernel.crushRate[i],(float)(soft*720));
            if(axial && rear && soft>0)kernel.crushRate[i]=Math.max(kernel.crushRate[i],(float)(soft*550));
        }
    }

    private static double relative(String region) {
        double nominal=VnodoConfig.defaultScale(region);
        return Math.max(.55,Math.min(1.35,VnodoConfig.scale(region)/nominal));
    }
    private final double[] carryX,carryY,carryZ;
    private static boolean upperCab(String part) {
        return "cab_pillar".equals(part) || "cab_upper".equals(part);
    }

    private static boolean frontJoint(String part) {
        return "cab_front".equals(part) || "front_bumper".equals(part);
    }

    public void refreshMaterial() {
        tuneMounts();
        for (int i=0;i<kernel.m;i++) {
            SoftBeam beam=world.beams.get(i);
            kernel.deform[i]=(float)(Math.max(1,beam.beamDeform)*yieldScale[i]);
            kernel.compressionYield[i]=kernel.deform[i];
            if (kernel.spring[i]>0)
                kernel.tensileLimit[i]=kernel.maxRest[i]+kernel.deform[i]/kernel.spring[i];
        }
    }

    /** A vehicle in game uses road-relative hubs and base-relative chassis
     * nodes. Convert just the links spanning those frames to the same datum.
     * The old solver and saved lengths keep the authored coordinate system. */
    public BcShell(VehicleBody body) {
        this(body.world);
        for (int i = 0; i < kernel.m; i++) {
            SoftBeam beam = world.beams.get(i);
            if (!"wheel".equals(beam.region)) continue;
            SoftNode a = world.nodes.get(beam.a), b = world.nodes.get(beam.b);
            double dx = a.rest.x - b.rest.x, dz = a.rest.z - b.rest.z;
            double dy = a.rest.y - b.rest.y + (a.roadWheel() ? body.baseY : -body.baseY);
            if (a.roadWheel() != b.roadWheel()) {
                restOffset[i] = (float)(Math.sqrt(dx*dx + dy*dy + dz*dz) - beam.originalRestLength);
                kernel.rest[i] += restOffset[i];
            }
        }
    }

    /**
     * The rigid follow can land a node inside a solid block (at 20 m/s one
     * tick moves 1 m).  The kernel collision falls back to the previous
     * position per axis, which is already inside, so it can never recover.
     * Here a node found inside is bisected back along this tick's displacement
     * to the last free point; if even the start of the displacement is solid,
     * it is pushed out along the nearest free axis.  The velocity component
     * towards the wall is removed.
     */
    private void depenetrate(VoxelSnapshot snap) {
        BcKernel k = this.kernel;
        double sx = this.shiftX, sy = this.shiftY, sz = this.shiftZ;
        double slen = Math.sqrt(sx * sx + sy * sy + sz * sz);
        for (int i = 0; i < k.n; i++) {
            double wx = k.px[i], wy = k.py[i], wz = k.pz[i];
            if (k.carriedTire[i] || !snap.isSolid(wx, wy, wz)) {
                continue;
            }
            this.depenetrated++;
            // At a grade transition the previous position can already be
            // below the new triangle. Prefer the actual road top over a
            // six-direction search which can push the car below the slab.
            if(snap.road(wx,wy,wz,support) && support.height-wy<=0.10) {
                float surface=(float)(support.height+0.0001);
                if(!snap.isSolid(wx,surface,wz)) {
                    k.py[i]=surface;
                    double vn=k.vx[i]*support.nx+k.vy[i]*support.ny+k.vz[i]*support.nz;
                    if(vn<0) {
                        k.vx[i]-=vn*support.nx; k.vy[i]-=vn*support.ny; k.vz[i]-=vn*support.nz;
                    }
                    continue;
                }
            }
            double nx = wx, ny = wy, nz = wz;
            {
                // The previous physical node is a better entry witness than
                // subtracting chassis translation after pitch or deformation.
                var prev=world.nodes.get(i).previous;
                double lox=prev.x-baseX, loy=prev.y-baseY, loz=prev.z-baseZ;
                if (!coupled || !Double.isFinite(lox+loy+loz)
                        || Math.abs(lox-wx)+Math.abs(loy-wy)+Math.abs(loz-wz)>3
                        || snap.isSolid(lox,loy,loz)) {
                    lox=wx-sx; loy=wy-sy; loz=wz-sz;
                }
                double startX=lox,startY=loy,startZ=loz;
                if (!snap.isSolid(lox, loy, loz)) {
                    for (int it = 0; it < 24; it++) {
                        double mx = 0.5 * (lox + nx), my = 0.5 * (loy + ny), mz = 0.5 * (loz + nz);
                        if (snap.isSolid(mx, my, mz)) {
                            nx = mx; ny = my; nz = mz;
                        } else {
                            lox = mx; loy = my; loz = mz;
                        }
                    }
                    // Bisection converges to the face in double precision.
                    // A float cast can round the position back into the block.
                    nx=lox; ny=loy; nz=loz;
                    if(snap.isSolid((float)nx,(float)ny,(float)nz)) {
                        nx=Math.nextAfter((float)lox,startX);
                        ny=Math.nextAfter((float)loy,startY);
                        nz=Math.nextAfter((float)loz,startZ);
                    }
                } else {
                    // start of the shift is solid too: nearest free axis
                    double best = Double.MAX_VALUE;
                    for (int d = 0; d < 6; d++) {
                        double ax = d == 0 ? 1 : d == 1 ? -1 : 0;
                        double ay = d == 2 ? 1 : d == 3 ? -1 : 0;
                        double az = d == 4 ? 1 : d == 5 ? -1 : 0;
                        for (double dist = 0.02; dist <= 2.0; dist += 0.02) {
                            if (!snap.isSolid(wx + ax * dist, wy + ay * dist, wz + az * dist)) {
                                if (dist < best) {
                                    best = dist;
                                    nx = wx + ax * dist;
                                    ny = wy + ay * dist;
                                    nz = wz + az * dist;
                                }
                                break;
                            }
                        }
                    }
                }
            }
            k.px[i] = (float) nx;
            k.py[i] = (float) ny;
            k.pz[i] = (float) nz;
            if (slen > 1.0e-6) {
                double ux = sx / slen, uy = sy / slen, uz = sz / slen;
                double vn = k.vx[i] * ux + k.vy[i] * uy + k.vz[i] * uz;
                if (vn > 0.0) {
                    k.vx[i] -= (float) (vn * ux);
                    k.vy[i] -= (float) (vn * uy);
                    k.vz[i] -= (float) (vn * uz);
                }
            }
        }
    }

    private double inputX,inputY,inputZ,outputX,outputY,outputZ,inputMass;
    private final VoxelSnapshot.Surface support=new VoxelSnapshot.Surface();
    private boolean sampled, coupled;
    private double baseX,baseY,baseZ;
    private BcFrameContact frameHit;
    public double transferredWork,availableWork;

    /** The integral of velocity (origin displacement) smears a hard stop over
     * two ticks. Measure the momentum change on the same truss step instead. */
    public void step(double dt,int substeps,VoxelSnapshot snap,BcVehicle frame) {
        coupled=true;
        BcFrameContact contactFrame=frame.kernel.frameContact;
        if (contactFrame!=null && contactFrame.hasSample) {
            inputMass=frame.totalMass;
            inputX=contactFrame.inX; inputY=contactFrame.inY; inputZ=contactFrame.inZ;
            outputX=frame.vx; outputY=frame.vy; outputZ=frame.vz;
            sampled=true;
            frameHit=contactFrame;
        }
        baseX=frame.baseX; baseY=frame.baseY; baseZ=frame.baseZ;
        if(snap!=null)snap.localTo(frame);
        try { step(dt,substeps,snap); }
        finally {
            if(snap!=null)snap.worldSpace();
            baseX=baseY=baseZ=0;
            sampled=false; coupled=false; frameHit=null;
        }
    }

    /** One 20 Hz tick. */
    public void step(double dt, int substeps, VoxelSnapshot snap) {
        BcKernel k = this.kernel;
        k.wallJx=k.wallJz=0;
        mountWork=beamWork=transferredWork=availableWork=0;
        int n = k.n;
        int brokenNow = world.damage.brokenBeamCount(), groups = world.damage.brokenGroups().size();
        boolean shock = sampled && Math.hypot(inputX,inputZ)-Math.hypot(outputX,outputZ)>1.5;
        relaxation=shock ? BcDrive.TICK : Math.max(0,relaxation-dt);
        boolean moved=carried;
        boolean quiet = carried && !shock && !contact && brokenNow == lastBroken && groups == lastGroups
                && Math.abs(shiftY - lastShiftY) < 0.025
                && Math.abs(Math.hypot(shiftX,shiftZ) - Math.hypot(lastShiftX,lastShiftZ)) < 0.025;
        lastBroken = brokenNow; lastGroups = groups;
        carried = false;
        quietTime = quiet ? quietTime+dt : 0;
        // The truss and all swept contacts remain live. Skip only settled
        // internal shell oscillations, waking immediately on contact or shock.
        if (quietTime >= 0.25 && hasShift) {
            solvedSubsteps = 0;
            lastShiftX = shiftX; lastShiftY = shiftY; lastShiftZ = shiftZ;
            lastVxForInertia = shiftX/dt; lastVyForInertia = shiftY/dt; lastVzForInertia = shiftZ/dt;
            for (SoftNode node : world.nodes) node.velocity.set(0,0,0);
            maxSpeed = 0;
            return;
        }
        solvedSubsteps = substeps;
        for (SoftNode node : this.world.nodes) {
            int i = node.index;
            k.carriedTire[i] = node.anchored && node.roadWheel();
            if (relaxation==0 || !node.anchored)
                slipped[i]=node.plasticX!=0 || node.plasticY!=0 || node.plasticZ!=0;
            k.px[i] = (float)(node.position.x-baseX);
            k.py[i] = (float)(node.position.y-baseY);
            k.pz[i] = (float)(node.position.z-baseZ);
            k.vx[i] = (float) node.velocity.x;
            k.vy[i] = (float) node.velocity.y;
            k.vz[i] = (float) node.velocity.z;
        }
        if (snap != null) {
            depenetrate(snap);
        }
        java.util.Arrays.fill(foldDrag,0);
        // rest lengths / broken flags may have been changed by damage code
        for (int i = 0; i < k.m && i < this.world.beams.size(); i++) {
            SoftBeam beam = this.world.beams.get(i);
            k.rest[i] = (float) beam.restLength + restOffset[i];
            k.broken[i] = beam.broken;
            k.tearDamage[i]=beam.tearDamage;
            workStart[i]=k.workLeft[i]=(float)Math.max(0,beam.plasticWorkLimit-beam.plasticWork);
            k.compressionYield[i]=k.deform[i];
            if (!k.broken[i] && beam.originalRestLength>0 && beam.restLength<beam.originalRestLength) {
                double shortening=beam.originalRestLength-beam.restLength;
                // Folded material rubs against the adjacent structure.
                // Activate only beyond permanent shortening, never on
                // detached fragments or elastic travel over road seams.
                if(shortening>.04*beam.originalRestLength && !"wheel".equals(beam.region)) {
                    float drag=(float)Math.min(45,180*(shortening/beam.originalRestLength-.04));
                    foldDrag[beam.a]=Math.max(foldDrag[beam.a],drag);
                    foldDrag[beam.b]=Math.max(foldDrag[beam.b],drag);
                }
                double gain=0;
                if (beam.foldStep>0 && beam.foldHardening>0) {
                    int steps=(int)(shortening/beam.foldStep);
                    beam.foldEvents=steps;
                    gain=steps*beam.foldHardening/Math.max(1,beam.beamDeform);
                } else if (PanelFolds.sheet(world,beam)) {
                    gain=Math.min(0.35,Math.max(0,shortening/beam.originalRestLength-0.04));
                }
                k.compressionYield[i]=(float)Math.max(k.deform[i],Math.min(k.strength[i]*0.85,
                        k.deform[i]*(1+gain)));
            } else if (!k.broken[i]) beam.foldEvents=0;
            if(roofYield[i]>0) k.compressionYield[i]=Math.min(k.compressionYield[i],roofYield[i]*roofScale);
        }
        // Free bumper panels have no anchor. Let a compressed member
        // touching the obstacle yield to its authored elastic limit before
        // the first substep can turn a full tick of intrusion into rebound.
        if (hitWeight>0) {
            java.util.Arrays.fill(shortening,0);
            double elasticWork=0;
            for (int i=0;i<k.m;i++) {
                int a=k.beamA[i],b=k.beamB[i];
                if (k.broken[i] || (!wallNode[a] && !wallNode[b]) || k.spring[i]<=0
                        || k.carriedTire[a] || k.carriedTire[b]) continue;
                double dx=k.px[a]-k.px[b],dy=k.py[a]-k.py[b],dz=k.pz[a]-k.pz[b];
                double length=Math.sqrt(dx*dx+dy*dy+dz*dz);
                double compression=k.rest[i]-length;
                if (compression<=0 || compression*k.compressionSpring[i]>=k.strength[i]) continue;
                double elastic=Math.min(compression,k.compressionYield[i]/k.compressionSpring[i]);
                elasticWork+=0.5*k.compressionSpring[i]*elastic*elastic;
                double excess=compression-k.compressionYield[i]/k.compressionSpring[i];
                if (excess>0) {
                    excess=Math.min(excess,Math.max(0,k.rest[i]-k.minRest[i]));
                    excess=Math.min(excess,k.workLeft[i]/k.compressionYield[i]);
                    shortening[i]=excess;
                    plasticWork+=excess*k.compressionYield[i];
                }
            }
            // Scale the trial work of the whole contact patch together.
            double trialWork=elasticWork+plasticWork;
            double scale=trialWork>remainingWork ? remainingWork/trialWork : 1.0;
            for (SoftNode node:world.nodes) {
                node.plasticX+=scale*slideX[node.index];
                node.plasticZ+=scale*slideZ[node.index];
            }
            for (int i=0;i<k.m;i++) {
                k.rest[i]-=scale*shortening[i];
                k.workLeft[i]-=scale*shortening[i]*k.compressionYield[i];
            }
            plasticWork*=scale;
            remainingWork=Math.max(0,remainingWork-plasticWork);
        }
        // targets are constant for the whole tick: cache them once (the old
        // per-substep SoftNode lookup cost ~5 ms/tick at 100 substeps)
        for (SoftNode node : this.world.nodes) {
            int i = node.index;
            this.tx[i] = (float)(node.targetX-baseX+node.plasticX);
            this.ty[i] = (float)(node.targetY-baseY+node.plasticY);
            this.tz[i] = (float)(node.targetZ-baseZ+node.plasticZ);
            // a detached part must stop being pulled by its anchor (the old
            // solver released anchors in refreshDetachedAnchors(); the Bc shell
            // has to see that too or a broken-off wheel keeps being dragged)
            this.anchorK[i] = node.anchored ? (float) node.anchorStiffness : 0.0f;
        }
        // Fall back to shift differences for callers without a truss sample.
        // The frame motion itself is applied by the position shift, so the
        // nodes get the opposite impulse: when the truck stops at a wall the
        // shell keeps its world velocity and is crushed into the wall (the old
        // solver did the same: "when the truck stops, the shell keeps going
        // forward in truck space").  Constant-speed driving gives dv = 0.
        if (!this.hasShift) {
            // First tick after attach: there is no previous frame velocity to
            // decelerate from.  Using lastShift = 0 made the truck snap look
            // like an 7.5 m/s deceleration, injected it into all 780 nodes and
            // broke 535 beams in 40 ms (wheels + hood detached at spawn).
            this.hasShift = true;
            this.lastShiftX = this.shiftX;
            this.lastShiftY = this.shiftY;
            this.lastShiftZ = this.shiftZ;
            this.lastVxForInertia = this.shiftX / dt;
            this.lastVyForInertia = this.shiftY / dt;
            this.lastVzForInertia = this.shiftZ / dt;
        }
        {
            double dvx = (this.shiftX - this.lastShiftX) / dt;
            double dvy = (this.shiftY - this.lastShiftY) / dt;
            double dvz = (this.shiftZ - this.lastShiftZ) / dt;
            this.lastShiftX = this.shiftX;
            this.lastShiftY = this.shiftY;
            this.lastShiftZ = this.shiftZ;
            // Only a real deceleration (frame velocity drops) gives the shell its
            // forward inertia.  Per-tick velocity noise while simply driving used
            // to inject energy every tick (in game: broken 4 -> 1744, vmax 144 m/s);
            // the acceleration side and small dv (< 1.5 m/s per tick) are ignored.
            if (sampled) {
                dvx=outputX-inputX; dvy=outputY-inputY; dvz=outputZ-inputZ;
            }
            double dvSq = dvx * dvx + dvy * dvy + dvz * dvz;
            double vOldX = this.lastVxForInertia, vOldY = this.lastVyForInertia, vOldZ = this.lastVzForInertia;
            double oldSpeed = Math.sqrt(vOldX*vOldX + vOldY*vOldY + vOldZ*vOldZ);
            double newSpeed = Math.sqrt(shiftX*shiftX + shiftY*shiftY + shiftZ*shiftZ) / dt;
            // A sleeping frame supplies no momentum sample. Do not interpret
            // an entity correction or a change of slice duration as braking.
            boolean decel = sampled ? shock : !coupled && oldSpeed - newSpeed > 1.5;
            if (shock && frameHit.stopEnergy>0) {
                // The COM impulse has already been applied to the truss.
                // Couple only the internal (zero net momentum) component.
                double loss=0.5*inputMass*(inputX*inputX+inputZ*inputZ-outputX*outputX-outputZ*outputZ);
                // The frame stop precedes react() in this slice. Account for
                // the portion of the ongoing skin reaction before the stop:
                // the previous slice's measured deceleration supplies a force
                // estimate, not another impulse on the stopped chassis.
                double normalSpeed=Math.max(0,-inputX*frameHit.normalX-inputZ*frameHit.normalZ);
                double braking=reactionAx*frameHit.normalX+reactionAz*frameHit.normalZ;
                double dv=hitWeight>0 ? Math.min(normalSpeed,Math.max(0,braking)*frameHit.stopTime) : 0;
                double skinLoss=inputMass*dv*(normalSpeed-0.5*dv);
                availableWork=Math.max(0,Math.min(loss,frameHit.stopEnergy)-Math.max(plasticWork,skinLoss));
                transferredWork=crushContact.transfer(k,world.detachedMask(),frameHit,availableWork);
            } else if (dvSq > 2.25 && decel) {
                boolean[] detached = world.detachedMask();
                for (int i = 0; i < n; i++) {
                    if (detached != null && detached[i]) continue;
                    k.vx[i] -= (float) dvx;
                    k.vy[i] -= (float) dvy;
                    k.vz[i] -= (float) dvz;
                }
            }
            this.lastVxForInertia = this.shiftX / dt;
            this.lastVyForInertia = this.shiftY / dt;
            this.lastVzForInertia = this.shiftZ / dt;
        }
        if (snap != null) {
            // The anchor target is the rest pose; when the truck stops at a wall
            // the target can sit inside the wall block.  The anchor spring then
            // pulls the node into the solid while the collision pushes it out:
            // a sustained pump (KE 9 kJ -> 81 kJ after an 8 m/s hit).  Project
            // such targets to the nearest free point first (old applyAnchor did
            // the same).
            for (int i = 0; i < n; i++) {
                if (k.carriedTire[i]) continue;
                boolean inside=snap.isSolid(tx[i],ty[i],tz[i]);
                if (!inside && !wallNode[i]) {
                    continue;
                }
                // A target inside a thin wall belongs on the entry face.
                // Searching six axes can select the far face or the underside.
                double dx=tx[i]-k.px[i],dy=ty[i]-k.py[i],dz=tz[i]-k.pz[i];
                if (!snap.isSolid(k.px[i],k.py[i],k.pz[i])
                        && snap.sweep(k.px[i],k.py[i],k.pz[i],dx,dy,dz,hit)) {
                    double t=Math.max(0,hit.fraction-0.0001/Math.max(1e-9,Math.max(Math.abs(dx),Math.max(Math.abs(dy),Math.abs(dz)))));
                    tx[i]=(float)(k.px[i]+dx*t);
                    ty[i]=(float)(k.py[i]+dy*t);
                    tz[i]=(float)(k.pz[i]+dz*t);
                    continue;
                }
                if (!inside) continue;
                double best = Double.MAX_VALUE;
                double bx = this.tx[i], by = this.ty[i], bz = this.tz[i];
                for (int d = 0; d < 6; d++) {
                    double ux = d == 0 ? 1 : d == 1 ? -1 : 0;
                    double uy = d == 2 ? 1 : d == 3 ? -1 : 0;
                    double uz = d == 4 ? 1 : d == 5 ? -1 : 0;
                    for (double dist = 0.02; dist < best && dist <= 1.0; dist += 0.02) {
                        if (!snap.isSolid(this.tx[i] + ux * dist, this.ty[i] + uy * dist,
                                this.tz[i] + uz * dist)) {
                            if (dist < best) {
                                best = dist;
                                bx = this.tx[i] + ux * dist;
                                by = this.ty[i] + uy * dist;
                                bz = this.tz[i] + uz * dist;
                            }
                            break;
                        }
                    }
                }
                if (best < Double.MAX_VALUE) {
                    this.tx[i] = (float) bx;
                    this.ty[i] = (float) by;
                    this.tz[i] = (float) bz;
                }
            }
        }
        boolean[] lost=world.detachedMask();
        k.detached=lost;
        float h = (float) (dt / substeps);
        for (int s = 0; s < substeps; s++) {
            for (int i = 0; i < n; i++) {
                float ka = this.anchorK[i];
                if (ka <= 0.0f) {
                    // Shell velocities are in the moving frame. Dissipate
                    // relative oscillation without an elastic return spring.
                    float drag=(lost!=null && lost[i]) || k.carriedTire[i] ? 0 : foldDrag[i]*k.mass[i];
                    if(drag>0) {
                        float work=(k.px[i]-tx[i])*k.vx[i]+(k.py[i]-ty[i])*k.vy[i]+(k.pz[i]-tz[i])*k.vz[i];
                        // Loading already spends work on plastic shortening.
                        // A closing fold resists reopening much more strongly.
                        if(work>=0) drag*=.07f;
                    }
                    k.extX[i]=-drag*k.vx[i];
                    k.extY[i]=-drag*k.vy[i];
                    k.extZ[i]=-drag*k.vz[i];
                    continue;
                }
                float kc = this.anchorC[i];
                // The truss already supplies the vertical support. A panel
                // mount has finite shear travel relative to that support.
                double dampingScale=1;
                // Do not switch back to the stiffer spring while unloading
                // within a step. Plastic set keeps it yielded across ticks.
                float ratio=slipped[i]?shearRatio[i]:1;
                if (!k.carriedTire[i] && (relaxation>0 || loading)) {
                    SoftNode node=world.nodes.get(i);
                    double rx=k.px[i]-tx[i], ry=k.py[i]-ty[i], rz=k.pz[i]-tz[i];
                    double normal=rx*up.x+ry*up.y+rz*up.z;
                    rx-=normal*up.x; ry-=normal*up.y; rz-=normal*up.z;
                    // Project slip onto the hinge direction. Its plastic work is
                    // non-negative and a rigid translation produces no fold.
                    double slope=foldSlope[i];
                    if(slope>0 && axis.lengthSquared()>0.9f) {
                        double axial=rx*axis.x+ry*axis.y+rz*axis.z;
                        double slip=(axial+slope*normal)/(1+slope*slope);
                        rx+=(slip-axial)*axis.x+slope*slip*up.x;
                        ry+=(slip-axial)*axis.y+slope*slip*up.y;
                        rz+=(slip-axial)*axis.z+slope*slip*up.z;
                    }
                    double r2=rx*rx+ry*ry+rz*rz;
                    // The folded post joint yields before the continuous rail.
                    double jointYield=mountYield[i];
                    double yield=jointYield/ka;
                    // Damping must not bypass a yielding joint. Limit only
                    // the dissipative term during outward shear loading.
                    double vx=k.vx[i]-frameVx, vy=k.vy[i]-frameVy, vz=k.vz[i]-frameVz;
                    double vn=vx*up.x+vy*up.y+vz*up.z;
                    double v2=Math.max(0,vx*vx+vy*vy+vz*vz-vn*vn);
                    // A shear impulse can load the support before its first
                    // displacement sample. Compare energy to elastic capacity.
                    if (relaxation>0 && k.mass[i]*v2>ka*yield*yield) {
                        slipped[i]=true;
                        ratio=shearRatio[i];
                    }
                    if (rx*vx+ry*vy+rz*vz>0 && kc>0 && v2>1e-8) {
                        double reserve=Math.sqrt(ratio)*(jointYield-ka*Math.sqrt(r2));
                        dampingScale=Math.min(1,Math.max(0,reserve)/(kc*Math.sqrt(v2)));
                    }
                    if (r2>yield*yield) {
                        double r=Math.sqrt(r2);
                        double used=Math.sqrt(node.plasticX*node.plasticX+node.plasticY*node.plasticY+node.plasticZ*node.plasticZ);
                        double limit=mountTravel[i];
                        // Reverse loading of a yielded weld must overcome the
                        // hardened joint before undoing its permanent set.
                        double reverse=node.plasticX*rx+node.plasticY*ry+node.plasticZ*rz;
                        double resistance=reverse<0 ? Math.min(2*yield,-reverse/r) : 0;
                        double slide=Math.min(Math.max(0,r-yield-resistance),Math.max(0,limit-used));
                        if(slide==0) dampingScale=1;
                        double f=slide/r;
                        node.plasticX+=f*rx; node.plasticY+=f*ry; node.plasticZ+=f*rz;
                        tx[i]+=f*rx; ty[i]+=f*ry; tz[i]+=f*rz;
                        if(slide>0) { slipped[i]=true; ratio=shearRatio[i]; }
                        mountWork+=(jointYield+ka*resistance)*ratio*slide;
                    }
                }
                if (ratio<1) {
                    double ex=tx[i]-k.px[i],ey=ty[i]-k.py[i],ez=tz[i]-k.pz[i];
                    double vx=k.vx[i]-frameVx,vy=k.vy[i]-frameVy,vz=k.vz[i]-frameVz;
                    double ks=ka*ratio,cs=kc*Math.sqrt(ratio)*dampingScale;
                    double vertical=(ka-ks)*(ex*up.x+ey*up.y+ez*up.z)
                            -(kc-cs)*(vx*up.x+vy*up.y+vz*up.z);
                    k.extX[i]=(float)(ks*ex-cs*vx+vertical*up.x);
                    k.extY[i]=(float)(ks*ey-cs*vy+vertical*up.y);
                    k.extZ[i]=(float)(ks*ez-cs*vz+vertical*up.z);
                    continue;
                }
                kc*=dampingScale;
                k.extX[i] = ka * (this.tx[i] - k.px[i]) - kc * (k.vx[i] - this.frameVx);
                k.extY[i] = ka * (this.ty[i] - k.py[i]) - kc * (k.vy[i] - this.frameVy);
                k.extZ[i] = ka * (this.tz[i] - k.pz[i]) - kc * (k.vz[i] - this.frameVz);
            }
            if(lost!=null) for(var island:world.debris()) island.support(k,h);
            k.substep(h, snap);
            if (axis.lengthSquared()>0.9f) crushContact.solve(k,axis,lost,snap);
        }
        // Crush constraints run after the point contact pass. Validate their
        // result before publishing the pose, while the snapshot is still local.
        if (snap!=null) depenetrate(snap);
        double lag = 0.0;
        double speed = 0.0;
        int broken = 0;
        for (SoftNode node : this.world.nodes) {
            int i = node.index;
            node.position.set(baseX+k.px[i],baseY+k.py[i],baseZ+k.pz[i]);
            node.velocity.set(k.vx[i], k.vy[i], k.vz[i]);
            if (node.anchored) {
                double ex = node.position.x - (node.targetX + node.plasticX);
                double ey = node.position.y - (node.targetY + node.plasticY);
                double ez = node.position.z - (node.targetZ + node.plasticZ);
                double e = Math.sqrt(ex * ex + ey * ey + ez * ez);
                if (e > lag) {
                    lag = e;
                }
            }
            double v = Math.sqrt((double) k.vx[i] * k.vx[i] + (double) k.vy[i] * k.vy[i]
                    + (double) k.vz[i] * k.vz[i]);
            if (v > speed) {
                speed = v;
            }
        }
        for (int i = 0; i < k.m && i < this.world.beams.size(); i++) {
            SoftBeam beam = this.world.beams.get(i);
            if (Double.isFinite(workStart[i])) {
                double used=Math.max(0,workStart[i]-k.workLeft[i]);
                beam.plasticWork+=used;
                beamWork+=used;
            }
            beam.tearDamage=k.tearDamage[i];
            if (k.broken[i] && !beam.broken) {
                broken++;
                this.world.damage.recordKernelBreak(beam);
            }
            if (!k.broken[i]) {
                beam.restLength = k.rest[i] - restOffset[i];
            }
        }
        this.world.damage.finishKernelBreaks();
        if (broken > 0) {
            // recompute connected components so detachedMask (used by
            // VnodoCollisionField to drop detached parts from the hull) is fresh
            this.world.refreshDetachedAnchors();
            // Shell velocities are frame-relative until release. Inherit
            // translation and rotation once, then integrate in world space.
            boolean[] released=world.detachedMask();
            if(moved && released!=null && dt>0) for(SoftNode node:world.nodes) {
                int i=node.index;
                if(!released[i] || lost!=null && lost[i]) continue;
                node.velocity.x+=carryX[i]/dt;
                node.velocity.y+=carryY[i]/dt;
                node.velocity.z+=carryZ[i]/dt;
            }
        }
        this.yieldBumps += broken;
        this.maxLag = lag;
        this.maxSpeed = speed;
    }
}
