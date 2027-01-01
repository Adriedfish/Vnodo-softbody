package com.bamng.core;

import java.util.Locale;

/**
 * P5 step 4: drive the soft-body truss vehicle (BamngChassisProbe.Builder)
 * with tangential forces on the rear tyre rings, step it with the voxel
 * snapshot, and check the pose derived by {@link BcVehicle} plus the
 * Vettura state write-back (com / q / v).
 */
public final class BamngBcDriveProbe {
    private static final int SUBSTEPS = 100;
    private static final double WHEEL_X = 1.4;
    private static final double WHEEL_Z = 0.85;
    private static final double WHEEL_R = 0.36;

    public static void main(String[] args) {
        BamngChassisProbe.Builder b = new BamngChassisProbe.Builder();
        int[] chassis = b.addChassis();
        double[][] wc = {{WHEEL_X, WHEEL_Z}, {WHEEL_X, -WHEEL_Z},
                {-WHEEL_X, WHEEL_Z}, {-WHEEL_X, -WHEEL_Z}};
        for (double[] c : wc) {
            b.addWheel(c[0], WHEEL_R + 0.02, c[1], chassis);
        }
        BcKernel k = b.build();
        BcVehicle v = new BcVehicle(k);
        VoxelSnapshot snap = new VoxelSnapshot();
        snap.build(-8, -3, -8, 12, 4, 8, (x, y, z, boxes) -> y < 0 ? VoxelSnapshot.FULL : 0);

        // settle 1 s
        for (int t = 0; t < 20; t++) {
            k.step(0.05, SUBSTEPS, snap);
        }
        v.computePose();
        double x0 = v.comX;
        double y0 = v.comY;
        System.out.println(String.format(Locale.ROOT,
                "after settle: com=(%.2f %.2f %.2f) yaw=%.3f roll=%.3f pitch=%.3f",
                v.comX, v.comY, v.comZ, v.yaw, v.roll, v.pitch));

        // rear wheels = wheels 2, 3 (x = -1.4); ring nodes: 12 + w*34 + 0..31
        double perNode = 105.0; // N, tangential; 2 wheels x 32 nodes -> ~6.7 kN
        int step = 0;
        double maxVf = 0.0;
        long t0 = System.nanoTime();
        for (int t = 0; t < 60; t++) {
            for (int w = 2; w < 4; w++) {
                int base = 12 + w * 34;
                double cx = wc[w][0], cy = WHEEL_R + 0.02;
                for (int i = 0; i < 32; i++) {
                    int nid = base + i;
                    double dx = k.px[nid] - cx;
                    double dy = k.py[nid] - cy;
                    double len = Math.sqrt(dx * dx + dy * dy) + 1.0e-9;
                    double tx = dy / len;      // (sin, -cos) rotated 90 deg: (dy, -dx)/len
                    double ty = -dx / len;
                    k.extX[nid] = (float) (tx * perNode);
                    k.extY[nid] = (float) (ty * perNode);
                    k.extZ[nid] = 0.0f;
                }
            }
            k.step(0.05, SUBSTEPS, snap);
            v.computePose();
            maxVf = Math.max(maxVf, v.speedForward);
            if ((t % 10) == 9) {
                System.out.println(String.format(Locale.ROOT,
                        "  t=%.1f com=(%.2f %.2f %.2f) vF=%.2f yaw=%.3f roll=%.3f pitch=%.3f maxSpeed=%.2f",
                        (t + 1) * 0.05, v.comX, v.comY, v.comZ, v.speedForward, v.yaw,
                        v.roll, v.pitch, k.maxSpeed()));
            }
        }
        double ms = (System.nanoTime() - t0) / 1.0e6 / 60.0;
        v.computePose();
        System.out.println(String.format(Locale.ROOT,
                "drive: finite=%b dx=%.2f vF=%.2f maxVf=%.2f dy=%.3f yaw=%.3f ms/tick=%.1f",
                k.finite(), v.comX - x0, v.speedForward, maxVf, v.comY - y0, v.yaw, ms));

        // compatibility: write the pose into a real Vettura physics object
        com.antaurora.vettura.vehicle.physics.VehiclePhysics physics =
                new com.antaurora.vettura.vehicle.physics.VehiclePhysics(
                        com.antaurora.vettura.vehicle.physics.VehicleSpec.T15);
        physics.reset(0.0, 0.0, 0.0, 0.0f);
        VetturaBridge.writeBackSoft(v, physics);
        boolean bridge = Double.isFinite(physics.com.x + physics.com.y + physics.com.z)
                && Double.isFinite(physics.q.x + physics.q.y + physics.q.z + physics.q.w)
                && Double.isFinite(physics.v.x + physics.v.y + physics.v.z);
        System.out.println(String.format(Locale.ROOT,
                "bridge: physics.com=(%.2f %.2f %.2f) q=(%.3f %.3f %.3f %.3f) v=(%.2f %.2f %.2f) finite=%b",
                physics.com.x, physics.com.y, physics.com.z,
                physics.q.x, physics.q.y, physics.q.z, physics.q.w,
                physics.v.x, physics.v.y, physics.v.z, bridge));

        boolean pass = k.finite() && v.comX - x0 > 1.0 && maxVf > 0.5
                && Math.abs(v.comY - y0) < 0.2 && bridge && ms <= 80.0;
        System.out.println("BC DRIVE " + (pass ? "OK" : "FAIL"));
    }
}
