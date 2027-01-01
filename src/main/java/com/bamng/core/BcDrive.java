package com.bamng.core;

/** Wheel kinematics, tyre torque and chassis integration. No game state here. */
public final class BcDrive {
    private BcDrive() {}
    static final double TICK=0.05;
    private static final int SUBSTEPS=100;

    public static double wheelOmega(BcKernel k, int wheel) {
        int base = 12 + wheel * 34;
        int cL = base + 32, cR = base + 33;
        double cx = 0.5 * (k.px[cL] + k.px[cR]);
        double cy = 0.5 * (k.py[cL] + k.py[cR]);
        double cz = 0.5 * (k.pz[cL] + k.pz[cR]);
        double ax = k.px[cR] - k.px[cL], ay = k.py[cR] - k.py[cL], az = k.pz[cR] - k.pz[cL];
        double al = Math.sqrt(ax * ax + ay * ay + az * az) + 1.0e-9;
        ax /= al; ay /= al; az /= al;
        double vcx = 0.5 * (k.vx[cL] + k.vx[cR]);
        double vcy = 0.5 * (k.vy[cL] + k.vy[cR]);
        double vcz = 0.5 * (k.vz[cL] + k.vz[cR]);
        double sum = 0.0;
        for (int i = 0; i < 32; i++) {
            int nid = base + i;
            double rx = k.px[nid] - cx, ry = k.py[nid] - cy, rz = k.pz[nid] - cz;
            double rd = rx * ax + ry * ay + rz * az;
            rx -= rd * ax; ry -= rd * ay; rz -= rd * az;
            double r2 = rx * rx + ry * ry + rz * rz + 1.0e-9;
            // omega = (axis x r) . v / |r_perp|^2
            double tx = ay * rz - az * ry;
            double ty = az * rx - ax * rz;
            double tz = ax * ry - ay * rx;
            sum += (tx * (k.vx[nid] - vcx) + ty * (k.vy[nid] - vcy) + tz * (k.vz[nid] - vcz)) / r2;
        }
        return sum / 32.0;
    }

    public static void tangential(BcKernel k, int wheel, double force) {
        int base = 12 + wheel * 34;
        int cL = base + 32, cR = base + 33;
        double cx = 0.5 * (k.px[cL] + k.px[cR]);
        double cy = 0.5 * (k.py[cL] + k.py[cR]);
        double cz = 0.5 * (k.pz[cL] + k.pz[cR]);
        double ax = k.px[cR] - k.px[cL], ay = k.py[cR] - k.py[cL], az = k.pz[cR] - k.pz[cL];
        double al = Math.sqrt(ax * ax + ay * ay + az * az) + 1.0e-9;
        ax /= al; ay /= al; az /= al;
        for (int i = 0; i < 32; i++) {
            int nid = base + i;
            double rx = k.px[nid] - cx, ry = k.py[nid] - cy, rz = k.pz[nid] - cz;
            double rd = rx * ax + ry * ay + rz * az;
            rx -= rd * ax; ry -= rd * ay; rz -= rd * az;
            // t = r x axis: at yaw 0 axis = +z -> (ry, -rx, 0), the old formula
            double tx = ry * az - rz * ay;
            double ty = rz * ax - rx * az;
            double tz = rx * ay - ry * ax;
            double tl = Math.sqrt(tx * tx + ty * ty + tz * tz) + 1.0e-9;
            k.extX[nid] += (float) (tx / tl * force);
            k.extY[nid] += (float) (ty / tl * force);
            k.extZ[nid] += (float) (tz / tl * force);
        }
    }

    public static void advance(BcKernel k, VoxelSnapshot snap, double drive, double brake) {
        advance(k,snap,drive,brake,1,true);
    }

    static void advance(BcKernel k,VoxelSnapshot snap,double drive,double brake,int slices,boolean first) {
        if (snap!=null && k.frameContact!=null) {
            if (first && slices==1 && k.frameContact.resting(k,snap,drive)) return;
            k.frameContact.begin(k);
        }
        k.applyAirDrag(TICK/slices);
        final int batch = 5;
        for (int s = 0; s < SUBSTEPS/slices; s += batch) {
            java.util.Arrays.fill(k.extX, 0f);
            java.util.Arrays.fill(k.extY, 0f);
            java.util.Arrays.fill(k.extZ, 0f);
            for (int w = 0; w < 4; w++) {
                double force = w >= 2 ? drive / 64.0 : 0;
                if (brake > 0.05) {
                    // r x axis drives negative omega. Brake the actual spin, including reverse.
                    double surface = wheelOmega(k, w) * k.wheels[w].radius;
                    double perNode = k.wheels[w].brakeForce / 32;
                    force += Math.max(-perNode, Math.min(perNode, surface * 80)) * brake;
                }
                if (force != 0) tangential(k, w, force);
            }
            for (int j=0;j<batch;j++) {
                k.substep((float)(TICK/SUBSTEPS),snap);
                if (snap!=null && k.frameContact!=null) {
                    k.frameContact.elapsed=(s+j+1)*TICK/SUBSTEPS;
                    k.frameContact.resolveBatch(k,snap);
                }
            }
        }
        if (snap != null && k.frameContact != null) k.frameContact.finish(k, snap);
    }
}
