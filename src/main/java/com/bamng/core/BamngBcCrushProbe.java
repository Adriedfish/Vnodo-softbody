package com.bamng.core;

import com.antaurora.vettura.vehicle.VehicleLayout;
import com.antaurora.vettura.vehicle.physics.VehicleSpec;

import java.util.Locale;

/**
 * 8 m/s wall-crush probe for the Bc shell, position-carry path (same as the
 * game): targets and positions are shifted 0.4 m per tick until the front
 * reaches the wall; then the shift stops (truck stopped) and BcShell's inertia
 * impulse (dv = -8 m/s) throws the shell into the wall.
 * Total energy = KE + beam springs + anchor springs (+ gravity mgy).
 */
public final class BamngBcCrushProbe {
    private static final int SUBSTEPS = 80;
    private static final double DT = 0.05;
    private static final double V = 8.0;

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
        // fly horizontally: no ground, no gravity (gravity potential is then 0)
        shell.kernel.gravity = 0.0f;
        float front = -Float.MAX_VALUE;
        for (SoftNode node : world.nodes) {
            front = Math.max(front, (float) node.position.x);
        }
        float wallX = front + 2.0f;
        VoxelSnapshot snap = new VoxelSnapshot();
        snap.build((int) Math.floor(wallX) - 3, -3, -5, (int) Math.floor(wallX) + 3, 4, 5,
                (x, y, z, boxes) -> x >= (int) Math.floor(wallX) ? VoxelSnapshot.FULL : 0);

        float[] rest0 = shell.kernel.rest.clone();
        double eBefore = 0.0;
        double eMaxAfter = 0.0;
        boolean hit = false;
        double maxLag = 0.0;
        for (int t = 0; t < 40; t++) {
            boolean move = targetFront(world) + V * DT < wallX + 0.05;
            if (move) {
                for (SoftNode node : world.nodes) {
                    node.targetX += V * DT;
                    node.position.x += V * DT;
                }
                shell.shiftX = (float) (V * DT);
            } else {
                shell.shiftX = 0.0f;
                hit = true;
            }
            shell.step(DT, SUBSTEPS, snap);
            double e = energy(shell, world);
            if (!hit) {
                eBefore = e;
            } else {
                eMaxAfter = Math.max(eMaxAfter, e);
            }
            maxLag = Math.max(maxLag, shell.maxLag);
            if (t % 4 == 3) {
                System.out.println(String.format(Locale.ROOT,
                        "  t=%.2f hit=%b E=%.0f J maxV=%.2f broken=%d", (t + 1) * DT, hit, e,
                        shell.maxSpeed, shell.yieldBumps));
            }
        }
        int flowed = 0;
        for (int i = 0; i < shell.kernel.m; i++) {
            if (Math.abs(shell.kernel.rest[i] - rest0[i]) > 1.0e-4f) {
                flowed++;
            }
        }
        System.out.println(String.format(Locale.ROOT,
                "crush 8 m/s: finite=%b E_before=%.0f J E_max_after=%.0f J (ratio %.2f) broken=%d flowed=%d maxLag=%.3f m",
                shell.kernel.finite(), eBefore, eMaxAfter, eMaxAfter / Math.max(1.0, eBefore),
                shell.yieldBumps, flowed, maxLag));
        boolean pass = shell.kernel.finite() && eMaxAfter <= eBefore * 1.05
                && (shell.yieldBumps > 0 || flowed > 0);
        System.out.println("BC CRUSH " + (pass ? "OK" : "FAIL"));
    }

    private static double energy(BcShell shell, SoftBodyWorld world) {
        double e = 0.0;
        for (SoftNode node : world.nodes) {
            e += 0.5 * node.mass * (node.velocity.x * node.velocity.x
                    + node.velocity.y * node.velocity.y + node.velocity.z * node.velocity.z);
            double lagx = node.position.x - (node.targetX + node.plasticX);
            double lagy = node.position.y - (node.targetY + node.plasticY);
            double lagz = node.position.z - (node.targetZ + node.plasticZ);
            e += 0.5 * shell.anchorK[node.index] * (lagx * lagx + lagy * lagy + lagz * lagz);
            e += -node.mass * shell.kernel.gravity * node.position.y;
        }
        BcKernel bk = shell.kernel;
        for (int bi = 0; bi < bk.m; bi++) {
            if (bk.broken[bi]) {
                continue;
            }
            int a = bk.beamA[bi], b = bk.beamB[bi];
            double dx = bk.px[b] - bk.px[a], dy = bk.py[b] - bk.py[a], dz = bk.pz[b] - bk.pz[a];
            double d = Math.sqrt(dx * dx + dy * dy + dz * dz) - bk.rest[bi];
            e += 0.5 * bk.spring[bi] * d * d;
        }
        return e;
    }

    private static float targetFront(SoftBodyWorld world) {
        float f = -Float.MAX_VALUE;
        for (SoftNode node : world.nodes) {
            f = Math.max(f, (float) node.targetX);
        }
        return f;
    }
}
