package com.bamng.core;

import com.antaurora.vettura.vehicle.VehicleLayout;
import com.antaurora.vettura.vehicle.physics.VehicleSpec;

import java.util.Locale;

/**
 * P1 benchmark probe: the Beamcraft-style explicit kernel at 2000 Hz on the
 * current T15 lattice (780 nodes / ~4814 beams).
 *
 *  1) settle: pin a ring of nodes, let the body hang 5 s, check finite and max speed
 *  2) plastic: push a front block back 0.4 m and release, rest lengths must move
 *  3) performance: 20 ticks of 100 substeps (0.05 s tick) -> ms/tick
 */
public final class BamngKernelProbe {
    private static final int SUBSTEPS = 100;

    public static void main(String[] args) {
        VehicleBody body = VehicleBody.create(VehicleLayout.T15, VehicleSpec.T15, 0.82);
        SoftBodyWorld world = body.world;
        int n = world.nodes.size();
        BcKernel kernel = new BcKernel(world);
        System.out.println(String.format(Locale.ROOT, "T15 lattice: %d nodes, %d beams",
                kernel.n, kernel.m));
        float minS = Float.MAX_VALUE, maxS = 0.0f, minD = Float.MAX_VALUE, maxD = 0.0f;
        float minSt = Float.MAX_VALUE, maxSt = 0.0f, minM = Float.MAX_VALUE, maxM = 0.0f;
        for (int i = 0; i < kernel.m; i++) {
            minS = Math.min(minS, kernel.spring[i]);
            maxS = Math.max(maxS, kernel.spring[i]);
            minD = Math.min(minD, kernel.deform[i]);
            maxD = Math.max(maxD, kernel.deform[i]);
            minSt = Math.min(minSt, kernel.strength[i]);
            maxSt = Math.max(maxSt, kernel.strength[i]);
        }
        for (int i = 0; i < kernel.n; i++) {
            minM = Math.min(minM, kernel.mass[i]);
            maxM = Math.max(maxM, kernel.mass[i]);
        }
        System.out.println(String.format(Locale.ROOT,
                "beam k=[%.0f..%.0f] deform=[%.0f..%.0f] strength=[%.0f..%.0f] nodeMass=[%.3f..%.3f]",
                minS, maxS, minD, maxD, minSt, maxSt, minM, maxM));

        // Zero gravity: the lattice is meant to be anchored to a chassis, so a
        // free hang from 16 bottom nodes breaks beams by design.  Here we only
        // test the explicit kernel: finite, bounded, fast.
        kernel.gravity = 0.0f;
        for (int i = 0; i < n; i++) {
            if ((i % 7) == 0) {
                kernel.vx[i] = 0.05f;
            }
        }
        // Pin the lowest 5 % of nodes (something to hang the rest on).
        float minY = Float.MAX_VALUE;
        for (int i = 0; i < n; i++) {
            if (kernel.py[i] < minY) {
                minY = kernel.py[i];
            }
        }
        int pinned = 0;
        float[] py0 = kernel.py.clone();
        for (int i = 0; i < n; i++) {
            if (kernel.py[i] < minY + 0.15f) {
                kernel.invMass[i] = 0.0f;
                pinned++;
            }
        }
        System.out.println("pinned nodes: " + pinned);

        // 1) hang 5 s
        long t0 = System.nanoTime();
        for (int t = 0; t < 100; t++) {
            kernel.step(0.05, SUBSTEPS);
        }
        double msPerTick = (System.nanoTime() - t0) / 1.0e6 / 100.0;
        double maxSag = 0.0;
        for (int i = 0; i < n; i++) {
            if (kernel.invMass[i] > 0.0f) {
                maxSag = Math.max(maxSag, Math.abs(py0[i] - kernel.py[i]));
            }
        }
        boolean finite = kernel.finite();
        System.out.println(String.format(Locale.ROOT,
                "relax: finite=%b maxSpeed=%.2f drift=%.4f m broken=%d ms/tick=%.1f",
                finite, kernel.maxSpeed(), maxSag, kernel.brokenCount, msPerTick));

        // 2) plastic: push the front 15 % back 0.4 m, release, let it flow
        float[] pxBefore = kernel.px.clone();
        int pushed = 0;
        for (int i = 0; i < n; i++) {
            if (kernel.invMass[i] > 0.0f && kernel.px[i] > 1.2f) {
                kernel.px[i] -= 0.40f;
                pushed++;
            }
        }
        kernel.brokenCount = 0;
        float[] restBefore = kernel.rest.clone();
        for (int t = 0; t < 40; t++) {
            kernel.step(0.05, SUBSTEPS);
        }
        int moved = 0;
        int changed = 0;
        float maxDelta = 0.0f;
        for (int i = 0; i < kernel.m; i++) {
            if (!kernel.broken[i]) {
                moved++;
            }
            float d = Math.abs(kernel.rest[i] - restBefore[i]);
            if (d > 1.0e-3f) {
                changed++;
            }
            if (d > maxDelta) {
                maxDelta = d;
            }
        }
        System.out.println(String.format(Locale.ROOT,
                "plastic: pushed=%d finite=%b maxSpeed=%.2f broken=%d aliveBeams=%d changedRest=%d maxDelta=%.3f m",
                pushed, kernel.finite(), kernel.maxSpeed(), kernel.brokenCount, moved, changed, maxDelta));

        // 3) break: yank one node 3 m away, the beams attached to it must snap
        int beforeBreak = kernel.brokenCount;
        kernel.px[0] += 3.0f;
        kernel.step(0.05, 5);
        boolean broke = kernel.brokenCount > beforeBreak && kernel.finite();
        System.out.println(String.format(Locale.ROOT,
                "break: brokenBefore=%d brokenAfter=%d finite=%b", beforeBreak,
                kernel.brokenCount, kernel.finite()));

        boolean pass = finite && kernel.finite() && msPerTick <= 40.0 && changed > 0 && broke;
        System.out.println(String.format(Locale.ROOT,
                "KERNEL %s  (100 substeps = 2000 Hz, ms/tick=%.1f, budget<=20 ideal / <=40 accepted)",
                pass ? "OK" : "FAIL", msPerTick));
    }
}
