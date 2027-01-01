package com.bamng.core;

/**
 * P5 prototype: the soft body itself is the vehicle.  There is no rigid chassis:
 * the T15 lattice (nodes + beams) moves under its own beams, wheels, gravity
 * and contacts, and the entity pose is derived from the deformed lattice
 * (mass-weighted centre of mass + a fitted body frame), the same way
 * Beamcraft's {@code updateEntityLocation()} derives its entity from the soft
 * body's local COM.
 *
 * <p>Frame convention matches the rest of Vnodo: local +x forward, +y up,
 * +z right; world yaw positive turns forward toward -z (same as the probe's
 * applyPose).  The quaternion is local -> world; VetturaBridge multiplies by
 * Q_M (rotateY(-90 deg)) to get Vettura's frame.</p>
 */
public final class BcVehicle {
    public VehicleBody body;
    public final BcKernel kernel;

    // reference node groups (chosen once from the rest pose)
    private final int[] frontNodes, rearNodes, topNodes, bottomNodes;
    public final float totalMass;

    // derived pose (written every tick)
    public double comX, comY, comZ;
    // Only the float kernel uses local coordinates. Pose, contacts between
    // cars and render data stay in double-precision world space.
    int baseX,baseY,baseZ;
    public double worldX(int i){return (double)baseX+kernel.px[i];}
    public double worldY(int i){return (double)baseY+kernel.py[i];}
    public double worldZ(int i){return (double)baseZ+kernel.pz[i];}
    public BcImpact impact(double x,double y,double z,double nx,double ny,double nz){
        return new BcImpact(kernel,x-baseX,y-baseY,z-baseZ,nx,ny,nz);
    }
    /** Set before rotating the factory truss. Keep world coordinates out of float storage. */
    public void spawnOrigin(int x,int y,int z) {
        baseX=x; baseY=y; baseZ=z;
    }
    void recenter(double x,double y,double z) {
        if(Math.abs(x-baseX)<12 && Math.abs(y-baseY)<12 && Math.abs(z-baseZ)<12)return;
        int dx=(int)Math.rint(x)-baseX,dy=(int)Math.rint(y)-baseY,dz=(int)Math.rint(z)-baseZ;
        for(int i=0;i<kernel.n;i++){
            kernel.px[i]-=dx;kernel.py[i]-=dy;kernel.pz[i]-=dz;
            kernel.prevPx[i]-=dx;kernel.prevPy[i]-=dy;kernel.prevPz[i]-=dz;
        }
        baseX+=dx;baseY+=dy;baseZ+=dz;
    }
    public double vx, vy, vz;            // COM velocity
    public double yaw, pitch, roll;      // radians
    public double qx, qy = 0.0, qz = 0.0, qw = 1.0; // local -> world quaternion
    public double fwdX = 1.0, fwdY, fwdZ;
    public double upX, upY = 1.0, upZ;
    public double rightX, rightY, rightZ = 1.0;
    public double speedForward;

    public BcVehicle(VehicleBody body) {
        this(new BcKernel(body.world));
        this.body = body;
    }

    /** Wrap an already built kernel (stiff-skeleton variant, rotated copies, ...). */
    public BcVehicle(BcKernel kernel) {
        this.body = null;
        this.kernel = kernel;
        float m = 0.0f;
        java.util.ArrayList<Integer> a = new java.util.ArrayList<>();
        java.util.ArrayList<Integer> b = new java.util.ArrayList<>();
        java.util.ArrayList<Integer> c = new java.util.ArrayList<>();
        java.util.ArrayList<Integer> d = new java.util.ArrayList<>();
        float minX = Float.MAX_VALUE, maxX = -Float.MAX_VALUE;
        float minY = Float.MAX_VALUE, maxY = -Float.MAX_VALUE;
        for (int i = 0; i < this.kernel.n; i++) {
            m += this.kernel.mass[i];
            if (kernel.nodeWheel != null && kernel.nodeWheel[i] >= 0) continue;
            minX = Math.min(minX, this.kernel.px[i]);
            maxX = Math.max(maxX, this.kernel.px[i]);
            minY = Math.min(minY, this.kernel.py[i]);
            maxY = Math.max(maxY, this.kernel.py[i]);
        }
        float midX = 0.5f * (minX + maxX);
        float spanX = maxX - minX;
        float spanY = maxY - minY;
        for (int i = 0; i < this.kernel.n; i++) {
            // Rotating tyre material is not a body-frame reference.
            if (kernel.nodeWheel != null && kernel.nodeWheel[i] >= 0) continue;
            if (this.kernel.px[i] > midX + 0.25f * spanX) {
                a.add(i);
            } else if (this.kernel.px[i] < midX - 0.25f * spanX) {
                b.add(i);
            }
            if (this.kernel.py[i] > minY + 0.75f * spanY) {
                c.add(i);
            } else if (this.kernel.py[i] < minY + 0.25f * spanY) {
                d.add(i);
            }
        }
        this.frontNodes = toInt(a);
        this.rearNodes = toInt(b);
        this.topNodes = toInt(c);
        this.bottomNodes = toInt(d);
        this.totalMass = m;
        this.computePose();
    }

    private static int[] toInt(java.util.ArrayList<Integer> list) {
        int[] out = new int[list.size()];
        for (int i = 0; i < out.length; i++) {
            out[i] = list.get(i);
        }
        return out;
    }

    double tickX,tickZ;
    public boolean pairCorrected;

    // Roll back only travel into the contact along this tick's actual path.
    // Do not teleport a stationary target forward through a nearby wall.
    private void rewind(SoftBodyWorld w,double fraction) {
        if(!(fraction>0))return;
        pairCorrected=true;
        double dx=-tickX*fraction,dz=-tickZ*fraction;
        tickX+=dx; tickZ+=dz;
        for(int i=0;i<kernel.n;i++) {
            kernel.px[i]+=dx; kernel.pz[i]+=dz;
            kernel.prevPx[i]+=dx; kernel.prevPz[i]+=dz;
        }
        boolean[] lost=w.detachedMask();
        for(var n:w.nodes) if(lost==null || !lost[n.index]) {
            n.position.x+=dx; n.position.z+=dz;
            n.targetX+=dx; n.targetZ+=dz;
        }
        computePose();
    }

    public static void resolvePair(SoftBodyWorld a,BcVehicle va,SoftBodyWorld b,BcVehicle vb) {
        if(!a.mayTouch(b))return;
        int ia=a.stepForeignImpulseCount(),ib=b.stepForeignImpulseCount();
        // T15 has a sparse triangle skin (including wheel faces). Sweep the
        // outer nodes before a deeper wheel can mask the bumper contact.
        double time=a.sweepForeignNodes(b,va,vb);
        if(a.stepForeignImpulseCount()==ia) {
            if(a.resolveForeign(b,va,vb)==0)b.resolveForeign(a,vb,va);
            if(a.stepForeignImpulseCount()==ia)return;
        }
        double ax=va.vx,az=va.vz,bx=vb.vx,bz=vb.vz;
        couplePair(a,ia,va,b,ib,vb);
        if(time<1) {
            double dx=va.tickX-vb.tickX,dz=va.tickZ-vb.tickZ;
            double dist=Math.hypot(dx,dz);
            if(dist<1e-6)return;
            double lostSpeed=((ax-va.vx-bx+vb.vx)*dx+(az-va.vz-bz+vb.vz)*dz)/dist;
            double correction=(1-time)*Math.min(dist,Math.max(0,lostSpeed*BcDrive.TICK));
            double ca=Math.max(0,(va.tickX*dx+va.tickZ*dz)/dist);
            double cb=Math.max(0,-(vb.tickX*dx+vb.tickZ*dz)/dist);
            if(ca>0)va.rewind(a,correction/(ca+cb));
            if(cb>0)vb.rewind(b,correction/(ca+cb));
        }
    }

    /** A single inelastic normal constraint for the two moving frames.
     * The shell solver already handled deformation. Its impulse-weighted
     * normal selects the direction, not the mass of a few skin vertices. */
    public static void couplePair(SoftBodyWorld a, int fromA, BcVehicle va,
                                  SoftBodyWorld b, int fromB, BcVehicle vb) {
        if (a.stepForeignImpulseCount()==fromA && b.stepForeignImpulseCount()==fromB)
            a.sweepForeignNodes(b,va,vb);
        double x=0,y=0,z=0,px=0,py=0,pz=0,weight=0;
        for (int i=fromA; i<a.stepForeignImpulseCount(); i++) {
            var p=a.stepForeignImpulse(i);
            x+=p.jx; y+=p.jy; z+=p.jz;
            double w=Math.sqrt(p.jx*p.jx+p.jy*p.jy+p.jz*p.jz);
            px+=p.x*w; py+=p.y*w; pz+=p.z*w; weight+=w;
        }
        double j2=x*x+y*y+z*z;
        if (!(j2>1e-12) || !Double.isFinite(j2)) return;
        px/=weight; py/=weight; pz/=weight;
        var ia=va.impact(px,py,pz,x,y,z);
        var ib=vb.impact(px,py,pz,x,y,z);
        double scale=Math.max(0,ib.speed-ia.speed)/(Math.sqrt(j2)*(ia.inverseMass+ib.inverseMass));
        // Solve in relative velocity space. Clamping each vehicle against
        // a static wall discards the impulse on a stationary target.
        double impulse=scale*Math.sqrt(j2);
        ia.apply(impulse);
        ib.apply(-impulse);
        va.computePose();
        vb.computePose();
        scaleContact(a,fromA,scale);
        scaleContact(b,fromB,scale);
    }

    private static void scaleContact(SoftBodyWorld w,int first,double scale) {
        for (int i=first;i<w.stepForeignImpulseCount();i++) {
            var p=w.stepForeignImpulse(i);
            p.coupled=true;
            p.jx*=scale; p.jy*=scale; p.jz*=scale;
        }
    }

    /** A translational impulse must reach the simulated masses, otherwise
     * next tick's pose writeback discards it. */
    public void applyImpulse(double jx, double jy, double jz) {
        for (int i = 0; i < kernel.n; i++) {
            kernel.vx[i] += (float)(jx / totalMass);
            kernel.vy[i] += (float)(jy / totalMass);
            kernel.vz[i] += (float)(jz / totalMass);
        }
        computePose();
    }

    /** Derive COM, forward/up/right frame, yaw/pitch/roll and the quaternion from the current node positions. */
    public void computePose() {
        BcKernel k = this.kernel;
        double m = 0.0;
        double cx = 0.0, cy = 0.0, cz = 0.0;
        double vx = 0.0, vy = 0.0, vz = 0.0;
        for (int i = 0; i < k.n; i++) {
            double mi = k.mass[i];
            m += mi;
            cx += mi * k.px[i];
            cy += mi * k.py[i];
            cz += mi * k.pz[i];
            vx += mi * k.vx[i];
            vy += mi * k.vy[i];
            vz += mi * k.vz[i];
        }
        if (m <= 0.0) {
            return;
        }
        this.comX = baseX + cx / m;
        this.comY = baseY + cy / m;
        this.comZ = baseZ + cz / m;
        this.vx = vx / m;
        this.vy = vy / m;
        this.vz = vz / m;

        double fx = centroidX(k, this.frontNodes) - centroidX(k, this.rearNodes);
        double fy = centroidY(k, this.frontNodes) - centroidY(k, this.rearNodes);
        double fz = centroidZ(k, this.frontNodes) - centroidZ(k, this.rearNodes);
        double fl = Math.sqrt(fx * fx + fy * fy + fz * fz);
        if (fl < 1.0e-9) {
            fx = 1.0; fy = 0.0; fz = 0.0; fl = 1.0;
        }
        fx /= fl; fy /= fl; fz /= fl;

        double ux = centroidX(k, this.topNodes) - centroidX(k, this.bottomNodes);
        double uy = centroidY(k, this.topNodes) - centroidY(k, this.bottomNodes);
        double uz = centroidZ(k, this.topNodes) - centroidZ(k, this.bottomNodes);
        double ul = Math.sqrt(ux * ux + uy * uy + uz * uz);
        if (ul < 1.0e-9) {
            ux = 0.0; uy = 1.0; uz = 0.0; ul = 1.0;
        }
        ux /= ul; uy /= ul; uz /= ul;

        // right = forward x up (local frame is x forward, y up, z right)
        double rx = fy * uz - fz * uy;
        double ry = fz * ux - fx * uz;
        double rz = fx * uy - fy * ux;
        double rl = Math.sqrt(rx * rx + ry * ry + rz * rz);
        if (rl < 1.0e-9) {
            rx = 0.0; ry = 0.0; rz = 1.0; rl = 1.0;
        }
        rx /= rl; ry /= rl; rz /= rl;
        // re-orthogonalise: up = right x forward
        ux = ry * fz - rz * fy;
        uy = rz * fx - rx * fz;
        uz = rx * fy - ry * fx;
        ul = Math.sqrt(ux * ux + uy * uy + uz * uz);
        if (ul < 1.0e-9) {
            ux = 0.0; uy = 1.0; uz = 0.0; ul = 1.0;
        }
        ux /= ul; uy /= ul; uz /= ul;

        this.fwdX = fx; this.fwdY = fy; this.fwdZ = fz;
        this.upX = ux; this.upY = uy; this.upZ = uz;
        this.rightX = rx; this.rightY = ry; this.rightZ = rz;
        this.speedForward = this.vx * fx + this.vy * fy + this.vz * fz;

        double hl = Math.sqrt(fx * fx + fz * fz);
        this.yaw = hl > 1.0e-9 ? Math.atan2(-fz, fx) : 0.0;
        this.pitch = Math.atan2(fy, Math.max(1.0e-9, hl));
        // roll: the up vector leaning toward the horizontal right direction
        double hc = Math.cos(this.yaw), hs = Math.sin(this.yaw);
        double rohX = hs, rohZ = hc;   // horizontal right
        double dot = ux * rohX + uz * rohZ;
        this.roll = Math.asin(Math.max(-1.0, Math.min(1.0, dot)));

        // rotation matrix local -> world: columns are forward, up, right
        double m00 = fx, m01 = ux, m02 = rx;
        double m10 = fy, m11 = uy, m12 = ry;
        double m20 = fz, m21 = uz, m22 = rz;
        double tr = m00 + m11 + m22;
        double qw, qx, qy, qz;
        if (tr > 0.0) {
            double s = Math.sqrt(tr + 1.0) * 2.0;
            qw = 0.25 * s;
            qx = (m21 - m12) / s;
            qy = (m02 - m20) / s;
            qz = (m10 - m01) / s;
        } else if (m00 > m11 && m00 > m22) {
            double s = Math.sqrt(1.0 + m00 - m11 - m22) * 2.0;
            qw = (m21 - m12) / s;
            qx = 0.25 * s;
            qy = (m01 + m10) / s;
            qz = (m02 + m20) / s;
        } else if (m11 > m22) {
            double s = Math.sqrt(1.0 + m11 - m00 - m22) * 2.0;
            qw = (m02 - m20) / s;
            qx = (m01 + m10) / s;
            qy = 0.25 * s;
            qz = (m12 + m21) / s;
        } else {
            double s = Math.sqrt(1.0 + m22 - m00 - m11) * 2.0;
            qw = (m10 - m01) / s;
            qx = (m02 + m20) / s;
            qy = (m12 + m21) / s;
            qz = 0.25 * s;
        }
        this.qx = qx; this.qy = qy; this.qz = qz; this.qw = qw;
    }

    private static double centroidX(BcKernel k, int[] nodes) {
        double s = 0.0;
        double m = 0.0;
        for (int i : nodes) {
            s += k.mass[i] * k.px[i];
            m += k.mass[i];
        }
        return m > 0.0 ? s / m : 0.0;
    }

    private static double centroidY(BcKernel k, int[] nodes) {
        double s = 0.0;
        double m = 0.0;
        for (int i : nodes) {
            s += k.mass[i] * k.py[i];
            m += k.mass[i];
        }
        return m > 0.0 ? s / m : 0.0;
    }

    private static double centroidZ(BcKernel k, int[] nodes) {
        double s = 0.0;
        double m = 0.0;
        for (int i : nodes) {
            s += k.mass[i] * k.pz[i];
            m += k.mass[i];
        }
        return m > 0.0 ? s / m : 0.0;
    }
}
