package com.bamng.core;

import com.antaurora.vettura.vehicle.VehicleLayout;
import com.antaurora.vettura.vehicle.physics.VehicleSpec;

import java.util.Locale;

/**
 * BcShell probe: the 780-node / 4814-beam T15 shell simulated by the Bc kernel.
 *  1) 20 m/s straight: rigid follow (target+position shifted together) + anchor
 *     springs -> lag must stay small, no runaway (the old solver hit the 45 m/s cap)
 *  2) 20 m/s into a wall: nodes must stop at the wall, finite, no explosion
 */
public final class BamngBcShellProbe {
    private static final int SUBSTEPS = 80;    // 1600 Hz
    private static final double DT = 0.05;

    public static void main(String[] args) {
        VehicleBody body = VehicleBody.create(VehicleLayout.T15, VehicleSpec.T15, 0.82);
        SoftBodyWorld world = body.world;
        world.damageUpdateEnabled = false;
        // the game initialises targets via updateTargets(); here start at the rest pose
        for (SoftNode node : world.nodes) {
            node.targetX = node.position.x;
            node.targetY = node.position.y;
            node.targetZ = node.position.z;
        }
        BcShell shell = new BcShell(world);
        System.out.println(String.format(Locale.ROOT,
                "shell: nodes=%d beams=%d anchored=%d",
                shell.kernel.n, shell.kernel.m, anchoredCount(world)));

        double v = 20.0;
        long t0 = System.nanoTime();
        double maxLag = 0.0;
        double maxSpeed = 0.0;
        for (int t = 0; t < 40; t++) {
            shift(world, v * DT);
            shell.shiftX = (float) (v * DT);
            shell.step(DT, SUBSTEPS, null);
            maxLag = Math.max(maxLag, shell.maxLag);
            maxSpeed = Math.max(maxSpeed, shell.maxSpeed);
            if (t < 6) {
                System.out.println(String.format(Locale.ROOT,
                        "  t=%d maxLag=%.4f maxSpeed=%.2f", t, shell.maxLag, shell.maxSpeed));
            }
        }
        double ms = (System.nanoTime() - t0) / 1.0e6 / 40.0;
        System.out.println(String.format(Locale.ROOT,
                "drive 20 m/s: finite=%b maxLag=%.3f m maxNodeSpeed=%.2f ms/tick=%.1f",
                shell.kernel.finite(), maxLag, maxSpeed, ms));

        // wall ahead: snapshot with full blocks from x >= wallX
        float front = -Float.MAX_VALUE;
        for (SoftNode node : world.nodes) {
            front = Math.max(front, (float) node.position.x);
        }
        float wallX = front + 1.0f;
        VoxelSnapshot snap = new VoxelSnapshot();
        snap.build((int) Math.floor(wallX) - 2, -3, -5, (int) Math.floor(wallX) + 2, 4, 5,
                (x, y, z, boxes) -> x >= (int) Math.floor(wallX) ? VoxelSnapshot.FULL : 0);
        double topLag = 0.0;
        double topSpeed = 0.0;
        for (int t = 0; t < 30; t++) {
            boolean canMove = targetFront(world) + v * DT < wallX + 0.05;
            if (canMove) {
                shift(world, v * DT);
                shell.shiftX = (float) (v * DT);
            } else {
                shell.shiftX = 0.0f;
            }
            shell.step(DT, SUBSTEPS, snap);
            topLag = Math.max(topLag, shell.maxLag);
            topSpeed = Math.max(topSpeed, shell.maxSpeed);
        }
        float nowFront = -Float.MAX_VALUE;
        for (SoftNode node : world.nodes) {
            nowFront = Math.max(nowFront, (float) node.position.x);
        }
        System.out.println(String.format(Locale.ROOT,
                "wall 20 m/s: finite=%b wallX=%.2f frontX=%.2f maxLag=%.3f m maxNodeSpeed=%.2f broken=%d",
                shell.kernel.finite(), wallX, nowFront, topLag, topSpeed, shell.yieldBumps));

        boolean pass = shell.kernel.finite() && maxLag < 0.05 && maxSpeed < 30.0
                && nowFront < wallX + 0.5f && topSpeed < 60.0 && ms <= 40.0;
        System.out.println("BC SHELL " + (pass ? "OK" : "FAIL"));
    }

    private static void shift(SoftBodyWorld world, double dx) {
        for (SoftNode node : world.nodes) {
            node.targetX += dx;
            node.position.x += dx;
        }
    }

    private static float targetFront(SoftBodyWorld world) {
        float f = -Float.MAX_VALUE;
        for (SoftNode node : world.nodes) {
            f = Math.max(f, (float) node.targetX);
        }
        return f;
    }

    private static int anchoredCount(SoftBodyWorld world) {
        int c = 0;
        for (SoftNode n : world.nodes) {
            if (n.anchored) {
                c++;
            }
        }
        return c;
    }
}
