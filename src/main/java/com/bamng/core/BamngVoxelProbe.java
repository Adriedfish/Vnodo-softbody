package com.bamng.core;

import com.antaurora.vettura.vehicle.VehicleLayout;
import com.antaurora.vettura.vehicle.physics.VehicleSpec;

import java.util.ArrayList;
import java.util.Locale;

/**
 * P2 probe: block snapshot (VoxelSnapshot) + per-node per-axis environment
 * collision in the 2000 Hz kernel.  Test world: ground (y &lt; 0), a 1-block
 * step (x in [2,4), y in [0,1)), and a wall (x &gt;= 6).
 */
public final class BamngVoxelProbe {
    private static final int SUBSTEPS = 100;
    private static final float STEP_X = 2.0f;
    private static final float STEP_W = 2.0f;
    private static final float WALL_X = 3.0f;

    public static void main(String[] args) {
        VehicleBody body = VehicleBody.create(VehicleLayout.T15, VehicleSpec.T15, 0.82);
        SoftBodyWorld world = body.world;
        VoxelSnapshot snap = new VoxelSnapshot();
        snap.build(-4, -3, -4, 9, 4, 4, (x, y, z, boxes) -> {
            if (y < 0) {
                return VoxelSnapshot.FULL;
            }
            if (x >= (int) WALL_X) {
                return VoxelSnapshot.FULL;
            }
            if (x >= (int) STEP_X && x < (int) (STEP_X + STEP_W) && y < 1) {
                return VoxelSnapshot.FULL;
            }
            return VoxelSnapshot.EMPTY;
        });

        BcKernel base = new BcKernel(world);
        float minY = Float.MAX_VALUE;
        float maxY = -Float.MAX_VALUE;
        float maxX = -Float.MAX_VALUE;
        for (int i = 0; i < base.n; i++) {
            minY = Math.min(minY, base.py[i]);
            maxY = Math.max(maxY, base.py[i]);
            maxX = Math.max(maxX, base.px[i]);
        }
        System.out.println(String.format(Locale.ROOT,
                "lattice y=[%.2f..%.2f] maxX=%.2f  snapshot cells=%d queried=%d",
                minY, maxY, maxX, snap.cellCount(), snap.queried()));

        // 1) drop: raise the body 0.2 m, let it settle 3 s
        BcKernel drop = new BcKernel(world);
        drop.entityY = 0.2f;
        long t0 = System.nanoTime();
        for (int t = 0; t < 120; t++) {
            drop.step(0.05, SUBSTEPS, snap);
        }
        double ms = (System.nanoTime() - t0) / 1.0e6 / 120.0;
        float low = Float.MAX_VALUE;
        for (int i = 0; i < drop.n; i++) {
            low = Math.min(low, drop.py[i]);
        }
        System.out.println(String.format(Locale.ROOT,
                "drop : finite=%b maxSpeed=%.3f minY=%.3f envHits=%d ms/tick=%.1f",
                drop.finite(), drop.maxSpeed(), low, drop.envHits, ms));

        // 2) wall: 10 m/s straight at x >= 6
        BcKernel wall = new BcKernel(world);
        wall.gravity = 0.0f;   // float at the wall: ground friction would drag the body to a stop first
        for (int i = 0; i < wall.n; i++) {
            wall.vx[i] = 10.0f;
        }
        for (int t = 0; t < 20; t++) {
            wall.step(0.05, SUBSTEPS, snap);
        }
        float front = -Float.MAX_VALUE;
        for (int i = 0; i < wall.n; i++) {
            front = Math.max(front, wall.px[i]);
        }
        System.out.println(String.format(Locale.ROOT,
                "wall : finite=%b maxSpeed=%.3f frontX=%.3f (wall %.1f) envHits=%d",
                wall.finite(), wall.maxSpeed(), front, WALL_X, wall.envHits));

        // 3) step: 5 m/s over the 1-block step
        BcKernel step = new BcKernel(world);
        step.entityY = 0.2f;
        for (int i = 0; i < step.n; i++) {
            step.vx[i] = 5.0f;
        }
        for (int t = 0; t < 20; t++) {
            step.step(0.05, SUBSTEPS, snap);
        }
        float lowStep = Float.MAX_VALUE;
        for (int i = 0; i < step.n; i++) {
            lowStep = Math.min(lowStep, step.py[i]);
        }
        System.out.println(String.format(Locale.ROOT,
                "step : finite=%b maxSpeed=%.3f minY=%.3f envHits=%d",
                step.finite(), step.maxSpeed(), lowStep, step.envHits));

        boolean pass = drop.finite() && wall.finite() && step.finite()
                && front < WALL_X + 0.05f && low >= -0.205f && ms <= 40.0;
        System.out.println(String.format(Locale.ROOT,
                "VOXEL %s  ms/tick=%.1f", pass ? "OK" : "FAIL", ms));
    }
}
