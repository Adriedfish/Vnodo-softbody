package com.bamng.core;

import java.util.ArrayList;
import java.util.Locale;

/**
 * P4 probe: a pressure wheel built only from the kernel primitives (ring
 * nodes, tread/ring/beam structure, closed surface for gas pressure), with
 * Beamcraft-style wheel friction (load sensitivity + Stribeck).
 *
 * 1) friction profile: static vs sliding mu at speeds / loads
 * 2) drop on flat ground: 30 PSI keeps the round wheel, deflated collapses
 * 3) slide on the ground at 10 m/s: Stribeck friction slows it
 */
public final class BamngWheelProbe {
    private static final int RAYS = 16;
    private static final double RADIUS = 0.36;
    private static final double WIDTH = 0.24;
    private static final int SUBSTEPS = 100;

    public static void main(String[] args) {
        // 1) friction profile (pure function)
        BcWheel w = new BcWheel();
        double[] mu = new double[2];
        for (double speed : new double[]{0.01, 0.5, 1.0, 2.0, 5.0}) {
            BcKernel.wheelMu(w, 4000.0, speed, mu);
            System.out.println(String.format(Locale.ROOT,
                    "mu  load=4000N speed=%.2f  static=%.3f sliding=%.3f", speed, mu[0], mu[1]));
        }
        for (double load : new double[]{0.0, 2000.0, 8000.0, 20000.0}) {
            BcKernel.wheelMu(w, load, 1.0, mu);
            System.out.println(String.format(Locale.ROOT,
                    "mu  speed=1.0 load=%.0fN    static=%.3f sliding=%.3f", load, mu[0], mu[1]));
        }

        // 2) drop: 30 PSI vs deflated
        BcKernel inflated = build(30.0f);
        BcKernel flat = build(30.0f);
        flat.wheels[0].deflated = true;
        for (BcKernel k : new BcKernel[]{inflated, flat}) {
            // pin the hub centres: a free standing wheel would simply tip over,
            // this loads the tire between its hub and the ground instead
            k.invMass[2 * RAYS] = 0.0f;
            k.invMass[2 * RAYS + 1] = 0.0f;
            k.entityY = 0.05f;
            for (int t = 0; t < 60; t++) {
                k.step(0.05, SUBSTEPS, snap());
            }
        }
        System.out.println(String.format(Locale.ROOT,
                "drop inflated : finite=%b roundness=%.3f lowest=%.3f maxSpeed=%.3f",
                inflated.finite(), roundness(inflated), lowest(inflated), inflated.maxSpeed()));
        System.out.println(String.format(Locale.ROOT,
                "drop deflated : finite=%b roundness=%.3f lowest=%.3f maxSpeed=%.3f",
                flat.finite(), roundness(flat), lowest(flat), flat.maxSpeed()));

        // 3) slide at 10 m/s on the ground
        BcKernel slide = build(30.0f);
        slide.entityY = 0.05f;
        for (int i = 0; i < slide.n; i++) {
            slide.vx[i] = 10.0f;
        }
        slide.solveEnvironment(snap(), 0.0005f); // settle the contact state
        for (int t = 0; t < 40; t++) {
            slide.step(0.05, SUBSTEPS, snap());
        }
        double vx = 0.0;
        for (int i = 0; i < slide.n; i++) {
            vx += slide.vx[i];
        }
        vx /= slide.n;
        System.out.println(String.format(Locale.ROOT,
                "slide: finite=%b meanVx=%.2f (was 10) maxSpeed=%.3f",
                slide.finite(), vx, slide.maxSpeed()));

        boolean pass = inflated.finite() && flat.finite() && slide.finite()
                && roundness(inflated) > roundness(flat) + 0.05
                && vx > 0.02 && vx < 9.9;
        System.out.println("WHEEL " + (pass ? "OK" : "FAIL"));
    }

    private static VoxelSnapshot snap() {
        VoxelSnapshot snap = new VoxelSnapshot();
        snap.build(-4, -3, -4, 4, 4, 4, (x, y, z, boxes) -> y < 0 ? VoxelSnapshot.FULL : 0);
        return snap;
    }

    /** 0..1: how well the ring keeps its radius (deviation of ring nodes from RADIUS). */
    private static double roundness(BcKernel k) {
        int n = RAYS;
        double cx = 0.0, cy = 0.0;
        for (int i = 0; i < 2 * n; i++) {
            cx += k.px[i];
            cy += k.py[i];
        }
        cx /= 2.0 * n;
        cy /= 2.0 * n;
        double mean = 0.0;
        for (int i = 0; i < 2 * n; i++) {
            mean += Math.hypot(k.px[i] - cx, k.py[i] - cy);
        }
        mean /= 2.0 * n;
        double sum = 0.0;
        for (int i = 0; i < 2 * n; i++) {
            double r = Math.hypot(k.px[i] - cx, k.py[i] - cy);
            sum += Math.abs(r - mean) / mean;
        }
        double rad = sum / (2.0 * n);
        return Math.max(0.0, 1.0 - rad);
    }

    private static double lowest(BcKernel k) {
        double y = Double.MAX_VALUE;
        for (int i = 0; i < k.n; i++) {
            y = Math.min(y, k.py[i] + k.entityY);
        }
        return y;
    }

    // ------------------------------------------------------------------
    private static BcKernel build(float pressurePSI) {
        int n = 2 * RAYS + 2;
        int cL = 2 * RAYS;
        int cR = 2 * RAYS + 1;
        // beam endpoint lists
        ArrayList<int[]> beams = new ArrayList<>();
        ArrayList<Float> beamK = new ArrayList<>();
        for (int i = 0; i < RAYS; i++) {
            int j = (i + 1) % RAYS;
            beams.add(new int[]{i, j});
            beamK.add(3000.0f);             // ring circumference (pressure is the main stiffness)
            beams.add(new int[]{RAYS + i, RAYS + j});
            beamK.add(3000.0f);
            beams.add(new int[]{i, RAYS + i});
            beamK.add(2000.0f);             // width
            beams.add(new int[]{i, RAYS + j});
            beamK.add(1500.0f);             // shear diagonal
            beams.add(new int[]{RAYS + i, j});
            beamK.add(1500.0f);
            beams.add(new int[]{cL, i});
            beamK.add(1500.0f);             // spoke
            beams.add(new int[]{cR, RAYS + i});
            beamK.add(8000.0f);
        }
        beams.add(new int[]{cL, cR});
        beamK.add(2000.0f);

        BcKernel k = new BcKernel(n, beams.size());
        double cy = RADIUS + 0.02;
        for (int i = 0; i < RAYS; i++) {
            double a = 2.0 * Math.PI * i / RAYS;
            double x = RADIUS * Math.cos(a);
            double y = cy + RADIUS * Math.sin(a);
            k.px[i] = (float) x;
            k.py[i] = (float) y;
            k.pz[i] = (float) (-WIDTH / 2.0);
            k.px[RAYS + i] = (float) x;
            k.py[RAYS + i] = (float) y;
            k.pz[RAYS + i] = (float) (WIDTH / 2.0);
            double m = 0.8;
            k.mass[i] = k.mass[RAYS + i] = (float) m;
            k.invMass[i] = k.invMass[RAYS + i] = (float) (1.0 / m);
        }
        k.px[cL] = 0.0f; k.py[cL] = (float) cy; k.pz[cL] = (float) (-WIDTH / 2.0);
        k.px[cR] = 0.0f; k.py[cR] = (float) cy; k.pz[cR] = (float) (WIDTH / 2.0);
        k.mass[cL] = k.mass[cR] = 2.0f;
        k.invMass[cL] = k.invMass[cR] = 0.5f;

        for (int i = 0; i < beams.size(); i++) {
            int a = beams.get(i)[0], b = beams.get(i)[1];
            k.beamA[i] = a;
            k.beamB[i] = b;
            double dx = k.px[b] - k.px[a], dy = k.py[b] - k.py[a], dz = k.pz[b] - k.pz[a];
            k.rest[i] = (float) Math.sqrt(dx * dx + dy * dy + dz * dz);
            k.spring[i] = beamK.get(i);
            k.damp[i] = 100.0f;
            k.deform[i] = 1.0e9f;
            k.strength[i] = 2.0e9f;
        }

        // closed surface: tread quads + two side fans (outward winding)
        ArrayList<int[]> tris = new ArrayList<>();
        for (int i = 0; i < RAYS; i++) {
            int j = (i + 1) % RAYS;
            tris.add(new int[]{i, j, RAYS + j});
            tris.add(new int[]{i, RAYS + j, RAYS + i});
            tris.add(new int[]{cR, RAYS + i, RAYS + j});
            tris.add(new int[]{cL, j, i});
        }
        k.triCount = tris.size();
        k.triA = new int[k.triCount];
        k.triB = new int[k.triCount];
        k.triC = new int[k.triCount];
        for (int i = 0; i < k.triCount; i++) {
            k.triA[i] = tris.get(i)[0];
            k.triB[i] = tris.get(i)[1];
            k.triC[i] = tris.get(i)[2];
        }

        BcWheel w = new BcWheel();
        w.pressurePSI = pressurePSI;
        w.triStart = 0;
        w.triEnd = k.triCount;
        double volumeSum = 0.0;
        for (int i = 0; i < k.triCount; i++) {
            int a = k.triA[i], b = k.triB[i], c = k.triC[i];
            double ax = k.px[a], ay = k.py[a], az = k.pz[a];
            double abx = k.px[b] - ax, aby = k.py[b] - ay, abz = k.pz[b] - az;
            double acx = k.px[c] - ax, acy = k.py[c] - ay, acz = k.pz[c] - az;
            double nx = aby * acz - abz * acy;
            double ny = abz * acx - abx * acz;
            double nz = abx * acy - aby * acx;
            volumeSum += ax * nx + ay * ny + az * nz;
        }
        w.normalSign = volumeSum < 0.0 ? -1.0f : 1.0f;
        w.initialVolume = (float) (Math.abs(volumeSum) / 6.0);
        w.prevVolume = w.initialVolume;
        k.wheels = new BcWheel[]{w};
        k.nodeWheel = new int[n];
        for (int i = 0; i < n; i++) {
            k.nodeWheel[i] = 0;
        }
        System.out.println(String.format(Locale.ROOT,
                "wheel: nodes=%d beams=%d triangles=%d initialVolume=%.4f m3 pressure=%.0f PSI",
                n, k.m, k.triCount, w.initialVolume, pressurePSI));
        return k;
    }
}
