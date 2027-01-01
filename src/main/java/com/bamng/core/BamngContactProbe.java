package com.bamng.core;

import com.antaurora.vettura.vehicle.VehicleLayout;
import com.antaurora.vettura.vehicle.physics.VehicleSpec;

import java.util.ArrayList;
import java.util.Locale;

/**
 * P3 probe: two T15 lattices flying at each other (4 m/s + 4 m/s, no
 * gravity), soft-body node-vs-triangle contacts via SAP broadphase, batch
 * colouring and PBD position / velocity / friction resolution.
 */
public final class BamngContactProbe {
    private static final int SUBSTEPS = 100;

    public static void main(String[] args) {
        VehicleBody body = VehicleBody.create(VehicleLayout.T15, VehicleSpec.T15, 0.82);
        SoftBodyWorld sw = body.world;
        ArrayList<Integer> ta = new ArrayList<>();
        ArrayList<Integer> tb = new ArrayList<>();
        ArrayList<Integer> tc = new ArrayList<>();
        for (SoftTriangle tri : sw.triangles) {
            if (tri.collision && !tri.broken) {
                ta.add(tri.a);
                tb.add(tri.b);
                tc.add(tri.c);
            }
        }
        int[] triA = ta.stream().mapToInt(Integer::intValue).toArray();
        int[] triB = tb.stream().mapToInt(Integer::intValue).toArray();
        int[] triC = tc.stream().mapToInt(Integer::intValue).toArray();
        System.out.println("triangles: " + triA.length);

        float minX = Float.MAX_VALUE, maxX = -Float.MAX_VALUE;
        BcKernel probeK = new BcKernel(sw);
        for (int i = 0; i < probeK.n; i++) {
            minX = Math.min(minX, probeK.px[i]);
            maxX = Math.max(maxX, probeK.px[i]);
        }
        float shift = (maxX - minX) + 3.0f;
        System.out.println(String.format(Locale.ROOT, "lattice x=[%.2f..%.2f], B shifted by %.2f",
                minX, maxX, shift));

        BcKernel a = new BcKernel(sw);
        BcKernel b = new BcKernel(sw);
        a.gravity = 0.0f;
        b.gravity = 0.0f;
        for (int i = 0; i < b.n; i++) {
            b.px[i] += shift;
        }
        // fly at each other: A +4 m/s, B -4 m/s
        for (int i = 0; i < a.n; i++) {
            a.vx[i] = 4.0f;
            b.vx[i] = -4.0f;
        }
        BcWorld w = new BcWorld();
        w.add(a, triA, triB, triC);
        w.add(b, triA, triB, triC);

        double m = 0.0, momBefore = 0.0;
        for (int i = 0; i < a.n; i++) {
            m += a.mass[i];
            momBefore += a.mass[i] * a.vx[i];
        }
        double momB = 0.0;
        for (int i = 0; i < b.n; i++) {
            momB += b.mass[i] * b.vx[i];
        }
        double totalBefore = momBefore + momB;
        double totalMass = 2.0 * m;

        long t0 = System.nanoTime();
        int firstContactTick = -1;
        int maxContacts = 0;
        int maxCandidates = 0;
        int maxBatches = 0;
        for (int t = 0; t < 40; t++) {
            w.step(0.05, SUBSTEPS, null);
            if (w.lastContacts > 0 && firstContactTick < 0) {
                firstContactTick = t;
            }
            maxContacts = Math.max(maxContacts, w.lastContacts);
            maxCandidates = Math.max(maxCandidates, w.lastCandidates);
            maxBatches = Math.max(maxBatches, w.lastBatchCount);
        }
        double ms = (System.nanoTime() - t0) / 1.0e6 / 40.0;

        double vax = 0.0, vbx = 0.0;
        for (int i = 0; i < a.n; i++) {
            vax += a.vx[i];
            vbx += b.vx[i];
        }
        vax /= a.n;
        vbx /= b.n;
        double totalAfter = 0.0;
        for (int i = 0; i < a.n; i++) {
            totalAfter += a.mass[i] * a.vx[i] + b.mass[i] * b.vx[i];
        }
        System.out.println(String.format(Locale.ROOT,
                "firstContactTick=%d maxContacts=%d maxCandidates=%d maxBatches=%d",
                firstContactTick, maxContacts, maxCandidates, maxBatches));
        System.out.println(String.format(Locale.ROOT,
                "meanVx A=%.2f B=%.2f (was +4 / -4)  momentum before=%.1f after=%.1f totalMass=%.0f",
                vax, vbx, totalBefore, totalAfter, totalMass));
        System.out.println(String.format(Locale.ROOT,
                "finite=%b/%b  ms/tick=%.1f", a.finite(), b.finite(), ms));

        boolean pass = a.finite() && b.finite() && firstContactTick >= 0
                && maxContacts > 0 && maxBatches >= 1
                && vax < 1.0 && vbx > -1.0
                && Math.abs(totalAfter - totalBefore) < 0.05 * Math.max(1.0, Math.abs(totalBefore) + Math.abs(momB))
                && ms <= 60.0;
        System.out.println(String.format(Locale.ROOT,
                "phase ms/tick: contactBuild=%.1f (sort=%.1f) resolve=%.1f",
                w.buildNs / 1.0e6 / 40.0, w.sortNs / 1.0e6 / 40.0, w.resolveNs / 1.0e6 / 40.0));
        System.out.println("CONTACT " + (pass ? "OK" : "FAIL"));
    }
}
