package com.bamng.core;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * P5 step 2: a self-supporting Beamcraft-style vehicle = stiff chassis truss +
 * four pressure wheels, all in one BcKernel.
 *
 * Chassis: 12 nodes on a 3x2x2 grid (x -2..2, y 0.55..1.15, z -0.8..0.8),
 * 120.8 kg each (1450 kg total), all pairs tied by stiff beams (k=1e7), which
 * at 120 kg per node keeps omega*dt well below 2 at 2000 Hz.
 * Wheels: the P4 pressure wheel (34 nodes, 113 beams, 64 triangles, 30 PSI)
 * attached by two suspension springs (k=4e5, c=20000) per hub.
 *
 * Probe: rest on the ground, settle 3 s, then push the whole thing at 5 m/s
 * and check it rolls (COM moves, stays finite).
 */
public final class BamngChassisProbe {
    private static final int SUBSTEPS = 100;
    private static final double WHEEL_R = 0.36;
    private static final double WHEEL_W = 0.24;
    private static final int RAYS = 16;
    private static final double[] AX = {-2.0, 0.0, 2.0};
    private static final double[] AY = {0.55, 1.15};
    private static final double[] AZ = {-0.8, 0.8};
    private static final double WHEEL_X = 1.4;
    private static final double WHEEL_Z = 0.85;
    private static final float CHASSIS_K = 1.0e7f;
    private static final float SUSP_K = 4.0e5f;
    private static final float SUSP_DAMP = 2.0e4f;

    public static void main(String[] args) {
        Builder b = new Builder();
        int[] chassis = b.addChassis();
        for (double[] wc : new double[][]{{WHEEL_X, WHEEL_Z}, {WHEEL_X, -WHEEL_Z},
                {-WHEEL_X, WHEEL_Z}, {-WHEEL_X, -WHEEL_Z}}) {
            b.addWheel(wc[0], WHEEL_R + 0.02, wc[1], chassis);
        }
        BcKernel k = b.build();
        System.out.println(String.format(Locale.ROOT,
                "chassis: nodes=%d beams=%d triangles=%d wheels=%d totalMass=%.0f kg",
                k.n, k.m, k.triCount, k.wheels.length, b.mass));

        VoxelSnapshot snap = new VoxelSnapshot();
        snap.build(-5, -3, -5, 5, 4, 5, (x, y, z, boxes) -> y < 0 ? VoxelSnapshot.FULL : 0);

        double cy0 = comY(k);
        long t0 = System.nanoTime();
        for (int t = 0; t < 60; t++) {
            k.step(0.05, SUBSTEPS, snap);
        }
        double ms = (System.nanoTime() - t0) / 1.0e6 / 60.0;
        double vAfterSettle = k.maxSpeed();
        {
            // wheel 0 diagnostics: ring indices 12..43, hub cL 44, cR 45
            double minY = 1e9, maxY = -1e9;
            for (int i = 12; i < 44; i++) {
                minY = Math.min(minY, k.py[i]);
                maxY = Math.max(maxY, k.py[i]);
            }
            System.out.println(String.format(Locale.ROOT,
                    "  wheel0 ring y=[%.3f..%.3f] hubY=%.3f (cL) %.3f (cR) volume=%.4f (init %.4f) pressure=%.0f",
                    minY, maxY, k.py[44], k.py[45], k.wheels[0].prevVolume,
                    k.wheels[0].initialVolume, k.wheels[0].pressurePSI));
        }
        System.out.println(String.format(Locale.ROOT,
                "settle: finite=%b comY=%.3f (was %.3f) maxSpeed=%.3f ms/tick=%.1f",
                k.finite(), comY(k), cy0, vAfterSettle, ms));

        // push the whole vehicle at 5 m/s
        for (int i = 0; i < k.n; i++) {
            k.vx[i] = 2.5f;
        }
        double cx0 = comX(k);
        for (int t = 0; t < 40; t++) {
            k.step(0.05, SUBSTEPS, snap);
        }
        double vx = 0.0;
        for (int i = 0; i < k.n; i++) {
            vx += k.mass[i] * k.vx[i];
        }
        vx /= b.mass;
        System.out.println(String.format(Locale.ROOT,
                "push: finite=%b dx=%.2f meanVx=%.2f (was 2.5) comY=%.3f maxSpeed=%.2f",
                k.finite(), comX(k) - cx0, vx, comY(k), k.maxSpeed()));

        boolean pass = k.finite() && Math.abs(comY(k) - cy0) < 0.12
                && comX(k) - cx0 > 0.5 && ms <= 60.0;
        System.out.println("CHASSIS " + (pass ? "OK" : "FAIL"));
    }

    private static double comX(BcKernel k) {
        double s = 0.0, m = 0.0;
        for (int i = 0; i < k.n; i++) {
            s += k.mass[i] * k.px[i];
            m += k.mass[i];
        }
        return s / m;
    }

    private static double comY(BcKernel k) {
        double s = 0.0, m = 0.0;
        for (int i = 0; i < k.n; i++) {
            s += k.mass[i] * k.py[i];
            m += k.mass[i];
        }
        return s / m;
    }

    // ------------------------------------------------------------------
    public static final class Builder {
        public final List<double[]> nodes = new ArrayList<>();
        public final List<int[]> beams = new ArrayList<>();
        final List<Float> beamSpring = new ArrayList<>();
        final List<Float> beamDamp = new ArrayList<>();
        final List<int[]> tris = new ArrayList<>();
        final List<Integer> wheelOf = new ArrayList<>();
        final List<int[]> wheelRanges = new ArrayList<>();
        public double mass = 0.0;

        public int addNode(double x, double y, double z, double m, int wheel) {
            this.nodes.add(new double[]{x, y, z, m});
            this.wheelOf.add(wheel);
            this.mass += m;
            return this.nodes.size() - 1;
        }

        public void addBeam(int a, int b, float k, float damp) {
            this.beams.add(new int[]{a, b});
            this.beamSpring.add(k);
            this.beamDamp.add(damp);
        }

        public int[] addChassis() {
            int[] id = new int[AX.length * AY.length * AZ.length];
            int p = 0;
            for (double x : AX) {
                for (double y : AY) {
                    for (double z : AZ) {
                        id[p++] = addNode(x, y, z, 1450.0 / 12.0, -1);
                    }
                }
            }
            for (int i = 0; i < id.length; i++) {
                for (int j = i + 1; j < id.length; j++) {
                    double[] a = this.nodes.get(id[i]);
                    double[] b = this.nodes.get(id[j]);
                    double d2 = (a[0] - b[0]) * (a[0] - b[0])
                            + (a[1] - b[1]) * (a[1] - b[1])
                            + (a[2] - b[2]) * (a[2] - b[2]);
                    if (d2 <= 3.0 * 3.0) {
                        addBeam(id[i], id[j], CHASSIS_K, 5000.0f);
                    }
                }
            }
            return id;
        }

        /** P4 pressure wheel centred at (cx, cy, cz), axis along z; hub linked to two chassis nodes. */
        public void addWheel(double cx, double cy, double cz, int[] chassis) {
            int w = this.wheelRanges.size();
            int ringL = this.nodes.size();
            for (int side = 0; side < 2; side++) {
                for (int i = 0; i < RAYS; i++) {
                    double a = 2.0 * Math.PI * i / RAYS;
                    double x = cx + WHEEL_R * Math.cos(a);
                    double y = cy + WHEEL_R * Math.sin(a);
                    double z = cz + (side == 0 ? -WHEEL_W : WHEEL_W) / 2.0;
                    addNode(x, y, z, 1.5, w);
                }
            }
            int cL = addNode(cx, cy, cz - WHEEL_W / 2.0, 5.0, w);
            int cR = addNode(cx, cy, cz + WHEEL_W / 2.0, 5.0, w);

            for (int i = 0; i < RAYS; i++) {
                int j = (i + 1) % RAYS;
                int l = ringL + i, r = ringL + RAYS + i;
                int lj = ringL + j, rj = ringL + RAYS + j;
                addBeam(l, lj, 1.5e6f, 100.0f);
                addBeam(r, rj, 1.5e6f, 100.0f);
                addBeam(l, r, 5.0e5f, 100.0f);
                addBeam(l, rj, 5.0e5f, 100.0f);
                addBeam(r, lj, 5.0e5f, 100.0f);
                // only 4 spokes per side: 16 stiff spokes on one hub node would
                // exceed the explicit stability limit (omega*dt > 2)
                if (i % 4 == 0) {
                    addBeam(cL, l, 5.0e5f, 500.0f);
                    addBeam(cR, r, 5.0e5f, 500.0f);
                }
            }
            addBeam(cL, cR, 2.0e6f, 500.0f);

            int triStart = this.tris.size();
            for (int i = 0; i < RAYS; i++) {
                int j = (i + 1) % RAYS;
                int l = ringL + i, r = ringL + RAYS + i;
                int lj = ringL + j, rj = ringL + RAYS + j;
                this.tris.add(new int[]{l, lj, rj});
                this.tris.add(new int[]{l, rj, r});
                this.tris.add(new int[]{cR, r, rj});
                this.tris.add(new int[]{cL, lj, l});
            }
            this.wheelRanges.add(new int[]{triStart, this.tris.size()});

            // suspension: each hub centre linked to the nearest chassis corner top/bottom
            int ix = cx > 0 ? 2 : 0;
            int iz = cz > 0 ? 1 : 0;
            int top = chassis[ix * 4 + 1 * 2 + iz];
            int bottom = chassis[ix * 4 + 0 * 2 + iz];
            addBeam(cL, bottom, SUSP_K, SUSP_DAMP);
            addBeam(cR, top, SUSP_K, SUSP_DAMP);
            // two more links per hub: one diagonal link let the axle tip over
            addBeam(cL, top, SUSP_K, SUSP_DAMP);
            addBeam(cR, bottom, SUSP_K, SUSP_DAMP);
        }

        public BcKernel build() {
            int n = this.nodes.size();
            int m = this.beams.size();
            BcKernel k = new BcKernel(n, m);
            for (int i = 0; i < n; i++) {
                double[] nd = this.nodes.get(i);
                k.px[i] = (float) nd[0];
                k.py[i] = (float) nd[1];
                k.pz[i] = (float) nd[2];
                k.mass[i] = (float) nd[3];
                k.invMass[i] = (float) (1.0 / nd[3]);
            }
            for (int i = 0; i < m; i++) {
                int a = this.beams.get(i)[0], bb = this.beams.get(i)[1];
                k.beamA[i] = a;
                k.beamB[i] = bb;
                double dx = k.px[bb] - k.px[a], dy = k.py[bb] - k.py[a], dz = k.pz[bb] - k.pz[a];
                k.rest[i] = (float) Math.sqrt(dx * dx + dy * dy + dz * dz);
                k.spring[i] = this.beamSpring.get(i);
                k.damp[i] = this.beamDamp.get(i);
                k.deform[i] = 1.0e9f;
                k.strength[i] = 2.0e9f;
            }
            k.triCount = this.tris.size();
            k.triA = new int[k.triCount];
            k.triB = new int[k.triCount];
            k.triC = new int[k.triCount];
            for (int i = 0; i < k.triCount; i++) {
                int[] t = this.tris.get(i);
                k.triA[i] = t[0];
                k.triB[i] = t[1];
                k.triC[i] = t[2];
            }
            k.nodeWheel = new int[n];
            for (int i = 0; i < n; i++) {
                k.nodeWheel[i] = this.wheelOf.get(i);
            }
            int wn = this.wheelRanges.size();
            k.wheels = new BcWheel[wn];
            for (int w = 0; w < wn; w++) {
                int[] range = this.wheelRanges.get(w);
                BcWheel wheel = new BcWheel();
                wheel.pressurePSI = 15.0f;
                wheel.triStart = range[0];
                wheel.triEnd = range[1];
                double volumeSum = 0.0;
                for (int i = range[0]; i < range[1]; i++) {
                    int a = k.triA[i], b = k.triB[i], c = k.triC[i];
                    double ax = k.px[a], ay = k.py[a], az = k.pz[a];
                    double abx = k.px[b] - ax, aby = k.py[b] - ay, abz = k.pz[b] - az;
                    double acx = k.px[c] - ax, acy = k.py[c] - ay, acz = k.pz[c] - az;
                    double nx = aby * acz - abz * acy;
                    double ny = abz * acx - abx * acz;
                    double nz = abx * acy - aby * acx;
                    volumeSum += ax * nx + ay * ny + az * nz;
                }
                wheel.normalSign = volumeSum < 0.0 ? -1.0f : 1.0f;
                wheel.initialVolume = (float) (Math.abs(volumeSum) / 6.0);
                wheel.prevVolume = wheel.initialVolume;
                k.wheels[w] = wheel;
            }
            return k;
        }
    }
}
