package com.bamng.core;

/**
 * P1 prototype: Beamcraft-style explicit soft-body kernel (float SoA).
 *
 * <p>Structure copied from the idea, not the code: nodes in flat float arrays
 * (pos/vel/force/mass), explicit edge springs with rest-length plasticity and
 * breaking, and a 2000 Hz substep.  This class is standalone: it runs on a
 * snapshot of the current {@link SoftBodyWorld} lattice and is only used by
 * the headless benchmark probe until the P5 switch-over.</p>
 */
public final class BcKernel {
    public final int n;
    public final int m;
    public final float[] px, py, pz;
    public final float[] vx, vy, vz;
    public final float[] fx, fy, fz;
    /** External forces added every substep (drive torque etc.), reset by the owner. */
    public final float[] extX, extY, extZ;
    public final float[] mass, invMass;
    public final float[] prevPx, prevPy, prevPz;

    // P2: environment collision (world = entity position + local node position)
    public float entityX, entityY, entityZ;
    public float rebound = 0.0f;
    public float muS = 0.9f;
    public float muK = 0.8f;
    public int envHits = 0;
    public BcFrameContact frameContact;
    private final VoxelSnapshot.Surface road = new VoxelSnapshot.Surface();
    private final double[] contactMu = new double[2];
    public int roadHits;
    public double aeroDrag;
    // A folded sheet resists additional compression without strengthening its tensile seams.
    float[] compressionYield, compressionSpring;
    // Shell-only tensile ductility. A compressed fold can unload without
    // tearing. Strain beyond the original tensile envelope ruptures the link.
    float[] tearDamage, crushRate, tearTravel;
    // Empirical rate law for short-lived tensile overloads in the shell.
    // One full ductile travel beyond onset for 10 ms exhausts the ligament.
    // Compression and unloading cannot heal previous tearing.
    boolean tearing(int i,float dist,float dt) {
        float travel=Math.max(0.001f,tearTravel==null ? 0.5f*(maxRest[i]-minRest[i]) : tearTravel[i]);
        float opening=(dist-tensileLimit[i])/travel;
        float d=Math.min(1f,tearDamage[i]+opening*dt*100f);
        tearDamage[i]=d;
        return d>=1f;
    }

    float[] tensileLimit, minRest, maxRest, workLeft;

    /** Uniform external acceleration from horizontal COM motion.
     * Wheel spin and suspension velocities do not contribute to wind speed. */
    public void applyAirDrag(double seconds) {
        if (!(aeroDrag>0)) return;
        double mx=0,mz=0,total=0;
        for (int i=0;i<n;i++) {
            total+=mass[i]; mx+=mass[i]*vx[i]; mz+=mass[i]*vz[i];
        }
        if (total<=0) return;
        double x=mx/total,z=mz/total;
        double rate=aeroDrag*Math.hypot(x,z)*seconds/total;
        float dx=(float)(x*rate/(1+rate)), dz=(float)(z*rate/(1+rate));
        for (int i=0;i<n;i++) if (invMass[i]>0) { vx[i]-=dx; vz[i]-=dz; }
    }
    double wallJx,wallJz;
    public double statJn = 0.0;
    public double statFriction = 0.0;
    public int statContacts = 0;

    public final int[] beamA, beamB;
    public final float[] rest;
    public final float[] spring;
    public final float[] damp;
    public final float[] deform;
    public final float[] strength;
    public final boolean[] broken;

    public float gravity = -9.81f;
    public float flow = 100.0f;          // plastic flow rate (per second)
    public float maxBeamForce = 0.0f;
    public int brokenCount = 0;

    public BcKernel(SoftBodyWorld world) {
        this(world.nodes.size(), world.beams.size());
        for (SoftNode node : world.nodes) {
            int i = node.index;
            this.px[i] = (float) node.position.x;
            this.py[i] = (float) node.position.y;
            this.pz[i] = (float) node.position.z;
            this.mass[i] = (float) node.mass;
            this.invMass[i] = node.pinned ? 0.0f : (float) node.inverseMass;
        }
        for (int i = 0; i < this.m; i++) {
            SoftBeam beam = world.beams.get(i);
            this.beamA[i] = beam.a;
            this.beamB[i] = beam.b;
            float r = (float) beam.restLength;
            float k = (float) Math.max(beam.beamSpring, beam.beamSpringCompress);
            this.rest[i] = r;
            this.spring[i] = k;
            this.damp[i] = (float) beam.beamDamp;
            // Force thresholds, not strains: SoftBeam yields at beamDeform (N)
            // and breaks at beamStrength (N); the old yieldStrain/breakStrain
            // fields are legacy and read 202..522 N for these beams.
            this.deform[i] = (float) Math.max(1.0, beam.beamDeform);
            float s = (float) Math.max(beam.beamDeform, beam.beamStrength);
            this.strength[i] = s;
        }
    }

    /** Empty kernel of explicit sizes (probe / wheel builder fills the public arrays). */
    public BcKernel(int n, int m) {
        this.n = n;
        this.m = m;
        this.px = new float[n];
        this.py = new float[n];
        this.pz = new float[n];
        this.vx = new float[n];
        this.vy = new float[n];
        this.vz = new float[n];
        this.fx = new float[n];
        this.fy = new float[n];
        this.fz = new float[n];
        this.extX = new float[n];
        this.extY = new float[n];
        this.extZ = new float[n];
        this.mass = new float[n];
        this.invMass = new float[n];
        this.prevPx = new float[n];
        this.prevPy = new float[n];
        this.prevPz = new float[n];
        this.beamA = new int[m];
        this.beamB = new int[m];
        this.rest = new float[m];
        this.spring = new float[m];
        this.damp = new float[m];
        this.deform = new float[m];
        this.strength = new float[m];
        this.broken = new boolean[m];
    }

    // ---- P4: PressureWheel / Stribeck tyres ----
    public int triCount = 0;
    public int[] triA = new int[0], triB = new int[0], triC = new int[0];
    public BcWheel[] wheels = new BcWheel[0];
    /** per node: wheel index, or -1 for a body node. null = no wheels. */
    public int[] nodeWheel;
    // The separate body shell has wheel proxies for damage linkage. The
    // pressure wheels in the chassis kernel own road contact while attached.
    boolean[] carriedTire, detached;

    /** Inflate the wheels: ideal gas pV = const on each wheel's closed surface. */
    public void solveTirePressure() {
        for (BcWheel w : this.wheels) {
            if (w == null || w.deflated || w.triEnd <= w.triStart || w.prevVolume < 1.0e-8f) {
                continue;
            }
            double p0Pa = w.pressurePSI * 6894.76;
            double absP0 = p0Pa + 101325.0;
            double currentAbs = absP0 * (w.initialVolume / w.prevVolume);
            double pDiff = currentAbs - 101325.0;
            double mult = pDiff * w.normalSign / 6.0;
            double nextVolume = 0.0;
            for (int i = w.triStart; i < w.triEnd; i++) {
                int a = this.triA[i], b = this.triB[i], c = this.triC[i];
                double ax = this.px[a], ay = this.py[a], az = this.pz[a];
                double abx = this.px[b] - ax, aby = this.py[b] - ay, abz = this.pz[b] - az;
                double acx = this.px[c] - ax, acy = this.py[c] - ay, acz = this.pz[c] - az;
                double nx = aby * acz - abz * acy;
                double ny = abz * acx - abx * acz;
                double nz = abx * acy - aby * acx;
                double fx = nx * mult, fy = ny * mult, fz = nz * mult;
                this.fx[a] += (float) fx; this.fy[a] += (float) fy; this.fz[a] += (float) fz;
                this.fx[b] += (float) fx; this.fy[b] += (float) fy; this.fz[b] += (float) fz;
                this.fx[c] += (float) fx; this.fy[c] += (float) fy; this.fz[c] += (float) fz;
                nextVolume += ax * nx + ay * ny + az * nz;
            }
            w.normalSign = nextVolume < 0.0 ? -1.0f : 1.0f;
            w.prevVolume = (float) Math.abs(nextVolume / 6.0);
        }
    }

    /** Wheel friction profile for the equivalent load (N). */
    public static void wheelMu(BcWheel w, double loadN, double speed, double[] outMu) {
        double loadFactor = w.noLoad - w.slope * loadN;
        if (loadFactor < w.fullLoad) {
            loadFactor = w.fullLoad;
        }
        double speedFactor = 1.0;
        if (speed > 1.0e-4 && w.stribeckVel > 1.0e-4) {
            speedFactor = Math.exp(-Math.pow(speed / w.stribeckVel, w.stribeckExp));
        }
        outMu[0] = w.staticBase * loadFactor * w.treadCoef;
        outMu[1] = (w.slidingBase + (w.staticBase - w.slidingBase) * speedFactor)
                * loadFactor * w.treadCoef;
    }

    /**
     * Height of the lowest free point above (x, y, z) inside a low column, or
     * NaN when the obstacle is taller than {@code maxStep}.  Walks up in 2 cm
     * steps.  It must not return 0.0 as the "not found" sentinel: the world y
     * is negative on every Minecraft terrain below sea level (the spawn ground
     * is y = -60), so a found lift is a negative number too and the old
     * {@code lift > 0.0} test threw it away - a wheel node that started a
     * couple of cm inside the ground could never step out and the truck could
     * not drive (all three hit axes stay true, velocity is zeroed every
     * substep).
     */
    private double stepTop(VoxelSnapshot snap, double x, double y, double z, double maxStep) {
        double top = y;
        double limit = y + maxStep;
        while (top <= limit) {
            if (!snap.isSolid(x, top, z)) {
                return top + 0.01;
            }
            top += 0.02;
        }
        return Double.NaN;
    }

    /** One explicit substep (the Beamcraft loop: springs, gravity, damping, integrate). */
    public void substep(float dt) {
        System.arraycopy(this.extX, 0, this.fx, 0, this.n);
        System.arraycopy(this.extY, 0, this.fy, 0, this.n);
        System.arraycopy(this.extZ, 0, this.fz, 0, this.n);
        this.solveTirePressure();
        solveBeams(dt);
        integrateNodes(dt);
    }

    private void solveBeams(float dt) {
        float dt2 = dt;
        float maxF = 0.0f;
        for (int i = 0; i < this.m; i++) {
            if (this.broken[i]) {
                continue;
            }
            int a = this.beamA[i];
            int b = this.beamB[i];
            float dx = this.px[b] - this.px[a];
            float dy = this.py[b] - this.py[a];
            float dz = this.pz[b] - this.pz[a];
            float d2 = dx * dx + dy * dy + dz * dz;
            if (d2 < 1.0e-8f) {
                continue;
            }
            float dist = (float) Math.sqrt(d2);
            float invDist = 1.0f / dist;
            float restL = this.rest[i];
            float k = dist<restL && compressionSpring!=null ? compressionSpring[i] : spring[i];
            float force = k * (dist - restL);
            // Damping is NOT added to the force here: it is applied as a
            // relative-velocity projection after integration (see the damping
            // pass).  Absolute per-node damping would brake a rigid translation
            // (the wall test at 10 m/s stopped dead in 2 s), and the explicit
            // per-beam damping force was unstable at 2000 Hz with 1200 N s/m
            // over several beams per node.
            float absF = Math.abs(force);
            if (absF > maxF) {
                maxF = absF;
            }
            if (absF > this.strength[i] || (tensileLimit!=null &&
                    force>deform[i] && dist>tensileLimit[i] && tearing(i,dist,dt))) {
                this.broken[i] = true;
                this.brokenCount++;
                continue;
            }
            float threshold=force<0 && compressionYield!=null ? compressionYield[i] : deform[i];
            if (absF > threshold && k > 1.0e-8f) {
                float over = absF - threshold;
                float amount = over * over / (threshold * k) * this.flow * dt2;
                // cap the flow per substep: with a low deform threshold over/deform
                // is huge and the rest length collapsed to 0 in one tick (then the
                // beam force exploded -> 48 kJ from an 8 m/s hit)
                float maxAmount = 0.002f * restL;
                // Relax only the elastic overtravel. This cannot reverse
                // force, exceed the remaining work, or shorten a slack member.
                if (force<0 && crushRate!=null && crushRate[i]>0) {
                    float rate=crushRate[i]*dt;
                    // A rate-limited hinge must actually flow while loaded.
                    // Merely raising the cap leaves most elastic energy stored.
                    float relax=(over/k)*rate/(1+rate);
                    maxAmount=Math.max(maxAmount,relax);
                    amount=Math.max(amount,relax);
                }
                if (amount > maxAmount) {
                    amount = maxAmount;
                }
                if (minRest!=null) {
                    float travel=dist>restL ? maxRest[i]-restL : restL-minRest[i];
                    amount=Math.max(0,Math.min(amount,Math.min(travel,workLeft[i]/threshold)));
                    workLeft[i]-=threshold*amount;
                }
                this.rest[i]=Math.max(1e-8f,restL+Math.copySign(amount,force));
            }
            if (force<0 && crushRate!=null && crushRate[i]>0)
                force=k*(dist-rest[i]);
            float ux = dx * invDist, uy = dy * invDist, uz = dz * invDist;
            // Soften tensile traction only. Keep folded layers load-bearing in compression.
            if (force>0 && tearDamage!=null) force*=1f-tearDamage[i];
            float f = force * invDist;
            float ffx = f * dx, ffy = f * dy, ffz = f * dz;
            this.fx[a] += ffx;
            this.fy[a] += ffy;
            this.fz[a] += ffz;
            this.fx[b] -= ffx;
            this.fy[b] -= ffy;
            this.fz[b] -= ffz;
            // damping: remove a fraction of this beam's relative axial velocity
            // right here (was a second pass over all beams)
            if (this.damp[i] > 0.0f) {
                float wa = this.invMass[a];
                float wb = this.invMass[b];
                float wsum = wa + wb;
                if (wsum > 0.0f) {
                    float rel = (this.vx[b] - this.vx[a]) * ux + (this.vy[b] - this.vy[a]) * uy
                            + (this.vz[b] - this.vz[a]) * uz;
                    float fd = this.damp[i] * dt * wsum;
                    if (fd > 1.0f) {
                        fd = 1.0f;
                    }
                    float jd = fd * rel / wsum;
                    this.vx[a] += jd * wa * ux;
                    this.vy[a] += jd * wa * uy;
                    this.vz[a] += jd * wa * uz;
                    this.vx[b] -= jd * wb * ux;
                    this.vy[b] -= jd * wb * uy;
                    this.vz[b] -= jd * wb * uz;
                }
            }
        }
        this.maxBeamForce = maxF;
    }

    private void integrateNodes(float dt) {
        for (int i = 0; i < this.n; i++) {
            if (this.mass[i] < 1.0e-8f) {
                continue;
            }
            float invM = this.invMass[i];
            this.fy[i] += this.gravity * this.mass[i];
            this.vx[i] += this.fx[i] * invM * dt;
            this.vy[i] += this.fy[i] * invM * dt;
            this.vz[i] += this.fz[i] * invM * dt;

            float speedSq = this.vx[i] * this.vx[i] + this.vy[i] * this.vy[i]
                    + this.vz[i] * this.vz[i];
            // Keep a runaway guard for unstable nodes, outside normal rolling speeds.
            if(speedSq>40000f) {
                float factor=200f/(float)Math.sqrt(speedSq);
                this.vx[i]*=factor;
                this.vy[i]*=factor;
                this.vz[i]*=factor;
            }
            if (!Float.isFinite(this.vx[i]) || !Float.isFinite(this.vy[i])
                    || !Float.isFinite(this.vz[i])) {
                this.vx[i] = 0.0f;
                this.vy[i] = 0.0f;
                this.vz[i] = 0.0f;
            }
            this.prevPx[i] = this.px[i];
            this.prevPy[i] = this.py[i];
            this.prevPz[i] = this.pz[i];
            this.px[i] += this.vx[i] * dt;
            this.py[i] += this.vy[i] * dt;
            this.pz[i] += this.vz[i] * dt;
        }
    }

    public void substep(float dt, VoxelSnapshot snap) {
        this.substep(dt);
        if (snap != null) {
            this.solveEnvironment(snap, dt);
        }
    }

    /**
     * P2 environment collision: per node, per axis (x/y/z tested separately)
     * against the block snapshot.  On a hit the axis is pushed back to the
     * previous position, the normal velocity is killed (or bounced by
     * rebound), and the tangential motion gets a Coulomb friction impulse
     * (static -> stop, sliding -> muK * jn); leftover creep is also limited.
     */
    private void solveRoad(int i,double y,double dt) {
        double nx=road.nx,ny=road.ny,nz=road.nz;
        double depth=(road.height-y)*ny+0.00001;
        px[i]+=nx*depth; py[i]+=ny*depth; pz[i]+=nz*depth;
        double vn=vx[i]*nx+vy[i]*ny+vz[i]*nz;
        if (vn>=0) return;
        // Gravity is already integrated. Apply Coulomb friction in the
        // tangent plane, leaving the normal impulse perpendicular to the road.
        double tx=vx[i]-vn*nx,ty=vy[i]-vn*ny,tz=vz[i]-vn*nz;
        double vt=Math.sqrt(tx*tx+ty*ty+tz*tz);
        double delta=-(1+rebound)*vn, j=mass[i]*delta;
        double ms=muS,mk=muK;
        int w=nodeWheel==null?-1:nodeWheel[i];
        if(w>=0) {
            wheelMu(wheels[w],j/dt,vt,contactMu);
            ms=contactMu[0]; mk=contactMu[1];
        }
        double keep=vt<=ms*delta ? 0 : Math.max(0,1-mk*delta/vt);
        vx[i]=(float)(tx*keep-rebound*vn*nx);
        vy[i]=(float)(ty*keep-rebound*vn*ny);
        vz[i]=(float)(tz*keep-rebound*vn*nz);
        statJn+=j; statFriction+=mass[i]*vt*(1-keep); statContacts++; envHits++; roadHits++;
    }

    // A point on a rolling tyre enters and leaves the patch each turn.
    // Store elastic energy during compression instead of deleting all of
    // its vertical speed on first contact. Limit travel at the rim guard.
    private boolean treadContact(int i, int w, double depth, double nx, double ny, double nz, double dt) {
        if (depth<=0 || depth>0.105) return false;
        // Keep the tyre compliant at a 1/16 lip instead of teleporting
        // its compressed tread up a voxel and preloading all spokes.
        depth=Math.min(depth,0.065);
        double vn=vx[i]*nx+vy[i]*ny+vz[i]*nz;
        // Dissipate compression and rebound from landing or climbing a lip.
        // Use hub approach speed to avoid damping normal tread rotation.
        int hub=wheels[w].hub;
        double approach=hub<0 ? 0 : 0.5*((vx[hub]+vx[hub+1])*nx+(vy[hub]+vy[hub+1])*ny+(vz[hub]+vz[hub+1])*nz);
        double compression=Math.min(1,Math.max(0,-approach-0.45));
        double force=Math.max(0,160000*depth-(14+300*compression)*vn);
        // As the hub unloads, dissipate stored energy instead of applying
        // the full spring force again to the next rotating tread point.
        // The road may fall away faster than the suspension can extend.
        // Distinguish that loss of contact from rebound on level ground.
        double fall=hub<0 ? 0 : approach-0.5*(vy[hub]+vy[hub+1])*ny;
        force/=1+2.0*Math.max(0,approach-0.20);
        if(fall>0) force*=Math.max(0,1-Math.min(fall,Math.max(0,approach))/1.25);
        if (force==0) return true;
        double tx=vx[i]-vn*nx, ty=vy[i]-vn*ny, tz=vz[i]-vn*nz;
        double slip=Math.sqrt(tx*tx+ty*ty+tz*tz);
        double dv=force*dt*invMass[i];
        wheelMu(wheels[w],force,slip,contactMu);
        double grip=slip<=contactMu[0]*dv ? 1 : Math.min(1,contactMu[1]*dv/slip);
        vx[i]+=nx*dv-tx*grip;
        vy[i]+=ny*dv-ty*grip;
        vz[i]+=nz*dv-tz*grip;
        statJn+=force*dt; statFriction+=mass[i]*slip*grip; statContacts++; envHits++;
        return true;
    }

    private final VoxelSnapshot.Hit crossing = new VoxelSnapshot.Hit();

    // An end-point occupancy test misses a complete crossing of a thin pane
    // and corner cuts between adjacent empty cells. Stop at first contact.
    private void sweepFreeEnd(VoxelSnapshot snap,int i,double x,double y,double z) {
        double a=entityX+(double)prevPx[i], b=entityY+(double)prevPy[i], c=entityZ+(double)prevPz[i];
        if (!snap.needsSweep(a,b,c,x,y,z)) return;
        double dx=x-a,dy=y-b,dz=z-c;
        if (!snap.sweep(a,b,c,dx,dy,dz,crossing) || crossing.axis==4) return;
        int axis=crossing.axis;
        double normal=Math.abs(axis==1 ? dx : axis==2 ? dy : dz);
        double t=Math.max(0,crossing.fraction-0.00001/normal);
        px[i]=(float)(prevPx[i]+dx*t);
        py[i]=(float)(prevPy[i]+dy*t);
        pz[i]=(float)(prevPz[i]+dz*t);
        if (snap.isSolid(entityX+(double)px[i],entityY+(double)py[i],entityZ+(double)pz[i])) {
            px[i]=prevPx[i]; py[i]=prevPy[i]; pz[i]=prevPz[i];
        }
        double jx=0,jz=0;
        if (axis==1 && vx[i]*dx>0) { jx=mass[i]*vx[i]; vx[i]=0; }
        if (axis==2 && vy[i]*dy>0) vy[i]=0;
        if (axis==3 && vz[i]*dz>0) { jz=mass[i]*vz[i]; vz[i]=0; }
        if (carriedTire!=null && (detached==null || !detached[i])) {
            wallJx+=jx; wallJz+=jz;
        }
        if (frameContact!=null && (jx!=0 || jz!=0))
            frameContact.wall(a+dx*t,b+dy*t,c+dz*t,jx,jz);
        envHits++;
    }

    public void solveEnvironment(VoxelSnapshot snap, float dt) {
        double invDt = 1.0 / dt;
        double gravityImpulse = Math.abs(this.gravity) * dt;
        for (int i = 0; i < this.n; i++) {
            if (carriedTire != null && carriedTire[i]) continue;
            float invM = this.invMass[i];
            if (invM <= 0.0f) {
                continue;
            }
            double wx = this.entityX + (double) this.px[i];
            double wy = this.entityY + (double) this.py[i];
            double wz = this.entityZ + (double) this.pz[i];
            if (snap.above(wy) && snap.above(entityY+(double)prevPy[i])) continue;
            if (!snap.isSolid(wx, wy, wz)) {
                sweepFreeEnd(snap,i,wx,wy,wz);
                continue;
            }
            int tread=nodeWheel==null ? -1 : nodeWheel[i];
            if (snap.road(wx,wy,wz,road) && (road.height-wy<0.10
                    || (this.entityY+prevPy[i]-road.height
                        + ((prevPx[i]-px[i])*road.nx+(prevPz[i]-pz[i])*road.nz)/road.ny >= -0.10))) {
                if (tread>=0 && treadContact(i,tread,(road.height-wy)*road.ny,road.nx,road.ny,road.nz,dt)) {
                    roadHits++;
                    continue;
                }
                solveRoad(i,wy,dt);
                continue;
            }
            if (tread>=0) {
                double top=snap.topAt(wx,wy,wz);
                if (top-wy<=0.105 && !snap.isSolid(wx,top+0.00001,wz)
                        && treadContact(i,tread,top-wy,0,1,0,dt)) continue;
            }
            double ox = this.entityX + (double) this.prevPx[i];
            double oy = this.entityY + (double) this.prevPy[i];
            double oz = this.entityZ + (double) this.prevPz[i];
            boolean hitX = snap.isSolid(wx, oy, oz);
            boolean hitY = snap.isSolid(ox, wy, oz);
            boolean hitZ = snap.isSolid(ox, oy, wz);
            if (!hitX && !hitY && !hitZ) {
                // Diagonal entry into a block corner: each single axis
                // endpoint can still be clear. Stay on the entry side.
                this.px[i]=prevPx[i]; this.py[i]=prevPy[i]; this.pz[i]=prevPz[i];
                this.vx[i]=this.vy[i]=this.vz[i]=0;
                continue;
            }
            double mass = this.mass[i];
            double muS = this.muS;
            double muK = this.muK;
            double e = this.rebound;
            int wi = this.nodeWheel != null ? this.nodeWheel[i] : -1;
            if (wi >= 0 && wi < this.wheels.length && this.wheels[wi] != null) {
                BcWheel wheel = this.wheels[wi];
                double pushX = hitX ? Math.abs((double) this.px[i] - this.prevPx[i]) : 0.0;
                double pushY = hitY ? Math.abs((double) this.py[i] - this.prevPy[i]) : 0.0;
                double pushZ = hitZ ? Math.abs((double) this.pz[i] - this.prevPz[i]) : 0.0;
                double totalPush = Math.sqrt(pushX * pushX + pushY * pushY + pushZ * pushZ);
                double equivalentLoadN = mass * totalPush * invDt * invDt;
                double gravityLoad = mass * Math.abs(this.gravity);
                if (equivalentLoadN < gravityLoad) {
                    equivalentLoadN = gravityLoad;
                }
                double vtSq = (hitX ? 0.0 : (double) this.vx[i] * this.vx[i])
                        + (hitY ? 0.0 : (double) this.vy[i] * this.vy[i])
                        + (hitZ ? 0.0 : (double) this.vz[i] * this.vz[i]);
                double vtLenSpeed = Math.sqrt(vtSq);
                double loadFactor = wheel.noLoad - wheel.slope * equivalentLoadN;
                if (loadFactor < wheel.fullLoad) {
                    loadFactor = wheel.fullLoad;
                }
                double speedFactor = 1.0;
                if (vtLenSpeed > 1.0e-4 && wheel.stribeckVel > 1.0e-4) {
                    speedFactor = Math.exp(-Math.pow(vtLenSpeed / wheel.stribeckVel, wheel.stribeckExp));
                }
                muS = wheel.staticBase * loadFactor * wheel.treadCoef;
                muK = (wheel.slidingBase + (wheel.staticBase - wheel.slidingBase) * speedFactor)
                        * loadFactor * wheel.treadCoef;
            }
            if (hitY) {
                double jn = mass * Math.abs(this.vy[i]) * (1.0 + e) + mass * gravityImpulse;
                this.statJn += jn;
                this.statContacts++;
                this.vy[i] = (float) (-e * this.vy[i]);
                this.py[i] = this.prevPy[i];
                double vtLen = Math.sqrt((double) this.vx[i] * this.vx[i]
                        + (double) this.vz[i] * this.vz[i]);
                double jtReq = vtLen * mass;
                double keep = 0.0;
                if (jtReq > 1.0e-8) {
                    if (jtReq <= muS * jn) {
                        this.vx[i] = 0.0f;
                        this.vz[i] = 0.0f;
                    } else {
                        keep = Math.max(0.0, 1.0 - muK * jn / jtReq);
                        this.statFriction += muK * jn;
                        this.vx[i] *= (float) keep;
                        this.vz[i] *= (float) keep;
                    }
                }
                double creepX = (double) this.px[i] - this.prevPx[i];
                double creepZ = (double) this.pz[i] - this.prevPz[i];
                double creepLen = Math.sqrt(creepX * creepX + creepZ * creepZ);
                double posForceReq = creepLen * mass * invDt * invDt;
                if (posForceReq <= muS * (jn * invDt)) {
                    this.px[i] = this.prevPx[i];
                    this.pz[i] = this.prevPz[i];
                } else {
                    this.px[i] = (float) (this.prevPx[i] + creepX * keep);
                    this.pz[i] = (float) (this.prevPz[i] + creepZ * keep);
                }
            }
            if (hitX || hitZ) {
                // step-up: a low ledge (<= 0.8 m, Minecraft-like) is climbed
                // instead of blocking the node: lift to the top of the solid
                // column in front and keep moving forward.
                // Body points partway up a wall must never climb to its top.
                double lift = carriedTire != null || (nodeWheel != null && wi < 0)
                        ? Double.NaN : this.stepTop(snap, wx, wy, wz,
                        wi >= 0 ? wheels[wi].radius : 0.8);
                if (!Double.isNaN(lift)) {
                    this.py[i] = (float) (lift - this.entityY);
                    this.prevPy[i] = this.py[i];
                    hitX = false;
                    hitZ = false;
                    if (!hitY) {
                        this.envHits++;
                        continue;
                    }
                }
            }
            if (hitX) {
                double jn = mass * Math.abs(this.vx[i]) * (1.0 + e) + mass * gravityImpulse;
                if (carriedTire!=null && (detached==null || !detached[i])) wallJx+=mass*this.vx[i]*(1+e);
                if (frameContact!=null && !hitY && !snap.isSolid(ox,oy,oz)
                        && snap.isSolid(wx,wy+0.5,wz)) frameContact.wall(wx,wy,wz,mass*vx[i],0);
                this.vx[i] = (float) (-e * this.vx[i]);
                this.px[i] = this.prevPx[i];
                double vtLen = Math.sqrt((double) this.vy[i] * this.vy[i]
                        + (double) this.vz[i] * this.vz[i]);
                double jtReq = vtLen * mass;
                double keep = 0.0;
                if (jtReq > 1.0e-8) {
                    if (jtReq <= muS * jn) {
                        this.vy[i] = 0.0f;
                        this.vz[i] = 0.0f;
                    } else {
                        keep = Math.max(0.0, 1.0 - muK * jn / jtReq);
                        this.vy[i] *= (float) keep;
                        this.vz[i] *= (float) keep;
                    }
                }
                double creepY = (double) this.py[i] - this.prevPy[i];
                double creepZ = (double) this.pz[i] - this.prevPz[i];
                double creepLen = Math.sqrt(creepY * creepY + creepZ * creepZ);
                double posForceReq = creepLen * mass * invDt * invDt;
                if (posForceReq <= muS * (jn * invDt)) {
                    this.py[i] = this.prevPy[i];
                    this.pz[i] = this.prevPz[i];
                } else {
                    this.py[i] = (float) (this.prevPy[i] + creepY * keep);
                    this.pz[i] = (float) (this.prevPz[i] + creepZ * keep);
                }
            }
            if (hitZ) {
                double jn = mass * Math.abs(this.vz[i]) * (1.0 + e) + mass * gravityImpulse;
                if (carriedTire!=null && (detached==null || !detached[i])) wallJz+=mass*this.vz[i]*(1+e);
                if (frameContact!=null && !hitY && !snap.isSolid(ox,oy,oz)
                        && snap.isSolid(wx,wy+0.5,wz)) frameContact.wall(wx,wy,wz,0,mass*vz[i]);
                this.vz[i] = (float) (-e * this.vz[i]);
                this.pz[i] = this.prevPz[i];
                double vtLen = Math.sqrt((double) this.vx[i] * this.vx[i]
                        + (double) this.vy[i] * this.vy[i]);
                double jtReq = vtLen * mass;
                double keep = 0.0;
                if (jtReq > 1.0e-8) {
                    if (jtReq <= muS * jn) {
                        this.vx[i] = 0.0f;
                        this.vy[i] = 0.0f;
                    } else {
                        keep = Math.max(0.0, 1.0 - muK * jn / jtReq);
                        this.vx[i] *= (float) keep;
                        this.vy[i] *= (float) keep;
                    }
                }
                double creepX = (double) this.px[i] - this.prevPx[i];
                double creepY = (double) this.py[i] - this.prevPy[i];
                double creepLen = Math.sqrt(creepX * creepX + creepY * creepY);
                double posForceReq = creepLen * mass * invDt * invDt;
                if (posForceReq <= muS * (jn * invDt)) {
                    this.px[i] = this.prevPx[i];
                    this.py[i] = this.prevPy[i];
                } else {
                    this.px[i] = (float) (this.prevPx[i] + creepX * keep);
                    this.py[i] = (float) (this.prevPy[i] + creepY * keep);
                }
            }
            this.envHits++;
        }
    }

    public void step(double dt, int substeps, VoxelSnapshot snap) {
        float h = (float) (dt / substeps);
        for (int s = 0; s < substeps; s++) {
            this.substep(h, snap);
        }
    }

    public void step(double dt, int substeps) {
        float h = (float) (dt / substeps);
        for (int s = 0; s < substeps; s++) {
            this.substep(h);
        }
    }

    public double maxSpeed() {
        double max = 0.0;
        for (int i = 0; i < this.n; i++) {
            double v = Math.sqrt(this.vx[i] * this.vx[i] + this.vy[i] * this.vy[i]
                    + this.vz[i] * this.vz[i]);
            if (v > max) {
                max = v;
            }
        }
        return max;
    }

    public boolean finite() {
        for (int i = 0; i < this.n; i++) {
            if (!Float.isFinite(this.px[i] + this.py[i] + this.pz[i] + this.vx[i]
                    + this.vy[i] + this.vz[i])) {
                return false;
            }
        }
        return true;
    }
}
