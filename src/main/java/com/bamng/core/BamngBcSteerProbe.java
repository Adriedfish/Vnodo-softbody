package com.bamng.core;

import com.antaurora.vettura.vehicle.physics.VehicleSpec;

import java.util.Locale;

/**
 * Drive / steer / brake probe for the spec-built truss vehicle (same helper
 * math as BcInGame: rear-wheel tangential drive, front-wheel steer rotation,
 * all-wheel brake force) on flat ground, 100 substeps.
 */
public final class BamngBcSteerProbe {
    private static final int SUBSTEPS = 100;

    public static void main(String[] args) {
        BcKernel k = BcVehicleFactory.build(VehicleSpec.T15);
        BcVehicle v = new BcVehicle(k);
        VoxelSnapshot snap = new VoxelSnapshot();
        snap.build(-12, -3, -12, 30, 4, 12, (x, y, z, boxes) -> y < 0 ? VoxelSnapshot.FULL : 0);
        for (int t = 0; t < 20; t++) {
            k.step(0.05, SUBSTEPS, snap);
        }
        v.computePose();
        System.out.println(String.format(Locale.ROOT, "settle: yaw=%.3f vF=%.2f", v.yaw, v.speedForward));

        // B) drive 2 s
        long t0 = System.nanoTime();
        for (int t = 0; t < 40; t++) {
            k.statJn = 0.0;
            k.statFriction = 0.0;
            k.statContacts = 0;
            double pxBefore = 0.0;
            for (int i = 0; i < k.n; i++) {
                pxBefore += k.mass[i] * k.vx[i];
            }
            com.bamng.client.BcInGame.advance(k, snap, 3000, 0);
            if (t < 6 || t % 8 == 7) {
                double pxAfter = 0.0;
                for (int i = 0; i < k.n; i++) {
                    pxAfter += k.mass[i] * k.vx[i];
                }
                System.out.println(String.format(Locale.ROOT,
                        "   t=%d dPx=%.1f N s (nominal input=%.0f N s)",
                        t, pxAfter - pxBefore, 3000.0 * 0.05));
            }
            if (t % 8 == 7) {
                System.out.println(String.format(Locale.ROOT,
                        "   stats: contacts=%d sumJn=%.2f N s  sumFriction=%.2f N s  (/tick)",
                        k.statContacts, k.statJn, k.statFriction));
                v.computePose();
                System.out.println(String.format(Locale.ROOT,
                        "  t=%.1f vF=%.2f pitch=%.3f roll=%.3f yaw=%.3f wheel0omega=%.1f",
                        (t + 1) * 0.05, v.speedForward, v.pitch, v.roll, v.yaw,
                        com.bamng.client.BcInGame.wheelOmega(k, 0)));
            }
        }
        v.computePose();
        double ms = (System.nanoTime() - t0) / 1.0e6 / 40.0;
        double mv = 0.0, mm = 0.0;
        for (int i = 0; i < k.n; i++) {
            mv += k.mass[i] * k.vx[i];
            mm += k.mass[i];
        }
        System.out.println(String.format(Locale.ROOT,
                "  comVx=%.3f (speedForward=%.3f) totalMass=%.0f", mv / mm, v.speedForward, mm));
        double v1 = v.speedForward;
        double yaw1 = v.yaw;
        System.out.println(String.format(Locale.ROOT, "drive: vF=%.2f yaw=%.3f ms/tick=%.1f", v1, yaw1, ms));

        // C) steer the front wheels 0.3 rad and keep driving 3 s
        double steer = 0.3;
        for (int w = 0; w < 2; w++) {
            com.bamng.client.BcInGame.rotateWheel(k, v, w, -steer);
        }
        for (int t = 0; t < 60; t++) {
            com.bamng.client.BcInGame.advance(k, snap, 3000, 0);
        }
        v.computePose();
        double yaw2 = v.yaw;
        System.out.println(String.format(Locale.ROOT, "steer: yaw=%.3f (delta %.3f) vF=%.2f",
                yaw2, yaw2 - yaw1, v.speedForward));

        // D) brake: opposite tangential force on all 4 wheels, 2 s
        for (int w = 0; w < 2; w++) {
            com.bamng.client.BcInGame.rotateWheel(k, v, w, steer);
        }
        for (int t = 0; t < 40; t++) {
            com.bamng.client.BcInGame.advance(k, snap, 0, 1);
        }
        v.computePose();
        System.out.println(String.format(Locale.ROOT, "brake: vF=%.2f yaw=%.3f finite=%b",
                v.speedForward, v.yaw, k.finite()));

        boolean pass = k.finite() && v1 > 2.0 && Math.abs(yaw2 - yaw1) > 0.15
                && Math.abs(v.speedForward) < v1 * 0.6;
        System.out.println("BC STEER " + (pass ? "OK" : "FAIL"));
    }

}
