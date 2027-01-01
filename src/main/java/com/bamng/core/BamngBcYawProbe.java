package com.bamng.core;

import com.antaurora.vettura.vehicle.physics.VehicleSpec;
import com.bamng.client.BcInGame;

import java.util.Locale;

/**
 * Spawn-yaw regression: BcInGame rotates the truss into the truck's heading,
 * so the wheel hub axes are no longer world z.  Drive at yaw 59.5 deg (the
 * heading in the 18:01 log) with the same BcInGame.tangential() / wheelOmega()
 * code and check that vF builds up, the truck moves along its own forward
 * direction and the pose yaw stays at -(yaw+90 deg).
 */
public final class BamngBcYawProbe {
    public static void main(String[] args) {
        double yawDeg = 59.5;
        BcKernel k = BcVehicleFactory.build(VehicleSpec.T15);
        BcVehicle v = new BcVehicle(k);
        double yaw = Math.toRadians(yawDeg);
        double fx = -Math.sin(yaw), fz = Math.cos(yaw);
        double rx = -Math.cos(yaw), rz = -Math.sin(yaw);
        for (int i = 0; i < k.n; i++) {
            double lx = k.px[i], lz = k.pz[i];
            k.px[i] = (float) (lx * fx + lz * rx);
            k.pz[i] = (float) (lx * fz + lz * rz);
        }
        v.computePose();
        double expectYaw = Math.atan2(-fz, fx);
        System.out.println(String.format(Locale.ROOT,
                "spawn yaw=%.1f deg -> bc yaw=%.3f (expect %.3f) com=(%.2f %.2f %.2f)",
                yawDeg, v.yaw, expectYaw, v.comX, v.comY, v.comZ));
        VoxelSnapshot snap = new VoxelSnapshot();
        snap.build(-14, -3, -14, 30, 4, 12, (x, yy, z, boxes) -> yy < 0 ? VoxelSnapshot.FULL : 0);
        for (int t = 0; t < 20; t++) {
            k.step(0.05, 100, snap);
        }
        v.computePose();
        double x0 = v.comX, z0 = v.comZ;
        double maxVf = 0.0, yawErrMax = 0.0;
        for (int t = 0; t < 40; t++) {
            java.util.Arrays.fill(k.extX, 0.0f);
            java.util.Arrays.fill(k.extY, 0.0f);
            java.util.Arrays.fill(k.extZ, 0.0f);
            for (int w = 2; w < 4; w++) {
                BcInGame.tangential(k, w, 3000.0 / 64.0);
            }
            k.step(0.05, 100, snap);
            v.computePose();
            maxVf = Math.max(maxVf, v.speedForward);
            double dy = Math.atan2(Math.sin(v.yaw - expectYaw), Math.cos(v.yaw - expectYaw));
            yawErrMax = Math.max(yawErrMax, Math.abs(dy));
        }
        double dx = v.comX - x0, dz = v.comZ - z0;
        double along = dx * fx + dz * fz;
        double omega = BcInGame.wheelOmega(k, 2);
        System.out.println(String.format(Locale.ROOT,
                "drive: vF=%.2f maxVf=%.2f along=%.2f m yaw=%.3f (err %.3f) omega=%.1f finite=%b",
                v.speedForward, maxVf, along, v.yaw, yawErrMax, omega, k.finite()));
        boolean pass = k.finite() && v.speedForward > 2.0 && along > 1.0 && yawErrMax < 0.08;
        System.out.println("BC YAW " + (pass ? "OK" : "FAIL"));
    }
}
