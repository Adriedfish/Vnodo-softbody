package com.bamng.core;

import com.antaurora.vettura.vehicle.physics.VehicleSpec;

import java.util.Locale;

/**
 * Slope probe: flat ground then a 10 % ramp (a 10 cm step per block column,
 * built from partial-height boxes in the VoxelSnapshot) for 10 blocks, then
 * flat on top.  The spec-built truss vehicle drives up with 3000 N.
 */
public final class BamngBcSlopeProbe {
    private static final int SUBSTEPS = 100;
    private static final int CHASSIS = 12;
    private static final int WHEEL_STRIDE = 34;

    public static void main(String[] args) {
        BcKernel k = BcVehicleFactory.build(VehicleSpec.T15);
        BcVehicle v = new BcVehicle(k);
        VoxelSnapshot snap = new VoxelSnapshot();
        final int rampStart = 5;
        final int rampEnd = 15;
        snap.build(-4, -2, -4, rampEnd + 10, 6, 4, (x, y, z, boxes) -> {
            if (y < 0) {
                return VoxelSnapshot.FULL;
            }
            if (y == 0 && x >= rampStart && x < rampEnd) {
                float h = 0.1f * (x - rampStart + 1);   // 0.1 .. 1.0
                boxes.add(new float[]{0.0f, 0.0f, 0.0f, 1.0f, h, 1.0f});
                return VoxelSnapshot.BOXES;
            }
            if (y == 0 && x >= rampEnd) {
                return VoxelSnapshot.FULL;              // flat top after the ramp (y=1 surface)
            }
            return VoxelSnapshot.EMPTY;
        });
        // settle
        for (int t = 0; t < 20; t++) {
            k.step(0.05, SUBSTEPS, snap);
        }
        v.computePose();
        double y0 = v.comY;
        System.out.println(String.format(Locale.ROOT, "settle: com=(%.2f %.2f %.2f) vF=%.2f",
                v.comX, v.comY, v.comZ, v.speedForward));
        double maxY = v.comY;
        for (int t = 0; t < 120; t++) {
            drive(k, 3000.0);
            k.step(0.05, SUBSTEPS, snap);
            v.computePose();
            maxY = Math.max(maxY, v.comY);
            if (t % 20 == 19) {
                System.out.println(String.format(Locale.ROOT,
                        "  t=%.1f com=(%.2f %.2f %.2f) vF=%.2f pitch=%.3f",
                        (t + 1) * 0.05, v.comX, v.comY, v.comZ, v.speedForward, v.pitch));
            }
        }
        System.out.println(String.format(Locale.ROOT,
                "slope: finite=%b comX=%.2f dy=%.2f maxY=%.2f", k.finite(), v.comX, v.comY - y0, maxY - y0));
        boolean pass = k.finite() && (maxY - y0) > 0.25 && v.comX > rampStart;
        System.out.println("BC SLOPE " + (pass ? "OK" : "FAIL"));
    }

    private static void drive(BcKernel k, double totalForce) {
        java.util.Arrays.fill(k.extX, 0.0f);
        java.util.Arrays.fill(k.extY, 0.0f);
        java.util.Arrays.fill(k.extZ, 0.0f);
        for (int w = 2; w < 4; w++) {
            tangential(k, w, totalForce / 64.0);
        }
    }

    private static void tangential(BcKernel k, int w, double force) {
        int base = CHASSIS + w * WHEEL_STRIDE;
        int cL = base + 32, cR = base + 33;
        double cx = 0.5 * (k.px[cL] + k.px[cR]);
        double cy = 0.5 * (k.py[cL] + k.py[cR]);
        for (int i = 0; i < 32; i++) {
            int nid = base + i;
            double dx = k.px[nid] - cx, dy = k.py[nid] - cy;
            double len = Math.sqrt(dx * dx + dy * dy) + 1.0e-9;
            k.extX[nid] += (float) ((dy / len) * force);
            k.extY[nid] += (float) ((-dx / len) * force);
        }
    }
}
