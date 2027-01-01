package com.bamng.core;

import com.antaurora.vettura.vehicle.VehicleLayout;
import com.antaurora.vettura.vehicle.physics.VehicleSpec;

import java.util.Locale;

/**
 * Whole-vehicle performance probe (the in-game bc_physics path in one loop):
 *   BcShell (780 nodes / 4814 beams, anchor springs, voxel collision) at 100
 *   substeps + the spec-built truss/wheels (148 nodes) at 200 substeps +
 *   snapshot fills, at 20 Hz.
 */
public final class BamngPerfProbe {
    public static void main(String[] args) {
        VehicleBody body = VehicleBody.create(VehicleLayout.T15, VehicleSpec.T15, 0.82);
        SoftBodyWorld world = body.world;
        world.damageUpdateEnabled = false;
        for (SoftNode node : world.nodes) {
            node.targetX = node.position.x;
            node.targetY = node.position.y;
            node.targetZ = node.position.z;
        }
        BcShell shell = new BcShell(world);
        BcKernel vehicle = BcVehicleFactory.build(VehicleSpec.T15);
        double vy = 0.0;
        for (int i = 0; i < vehicle.n; i++) {
            vy += vehicle.py[i] * vehicle.mass[i];
        }
        System.out.println(String.format(Locale.ROOT,
                "shell nodes=%d beams=%d | truss nodes=%d beams=%d wheels=%d",
                shell.kernel.n, shell.kernel.m, vehicle.n, vehicle.m, vehicle.wheels.length));

        VoxelSnapshot snap = new VoxelSnapshot();
        double shellMs = 0.0;
        double vehMs = 0.0;
        double snapMs = 0.0;
        int ticks = 60;
        for (int t = 0; t < ticks; t++) {
            long t0 = System.nanoTime();
            snap.clear();
            snap.build(-6, -3, -10, 14, 4, 10,
                    (x, y, z, boxes) -> y < 0 ? VoxelSnapshot.FULL : 0);
            long t1 = System.nanoTime();
            for (SoftNode node : world.nodes) {
                node.targetX += 1.0;
                node.position.x += 1.0;
            }
            shell.shiftX = 1.0f;
            shell.step(0.05, 80, snap);
            long t2 = System.nanoTime();
            vehicle.step(0.05, 100, snap);
            long t3 = System.nanoTime();
            snapMs += (t1 - t0) / 1.0e6;
            shellMs += (t2 - t1) / 1.0e6;
            vehMs += (t3 - t2) / 1.0e6;
        }
        double total = (snapMs + shellMs + vehMs) / ticks;
        System.out.println(String.format(Locale.ROOT,
                "per 20 Hz tick: snapshot=%.1f ms  shell(80 sub)=%.1f ms  truss(100 sub)=%.1f ms  TOTAL=%.1f ms",
                snapMs / ticks, shellMs / ticks, vehMs / ticks, total));
        System.out.println(String.format(Locale.ROOT,
                "finite shell=%b truss=%b  lag=%.3f m  shellMaxV=%.2f",
                shell.kernel.finite(), vehicle.finite(), shell.maxLag, shell.maxSpeed));
        System.out.println(total <= 25.0 ? "PERF OK" : "PERF FAIL");
    }
}
