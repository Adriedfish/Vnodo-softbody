package com.bamng.core;

import com.antaurora.vettura.vehicle.physics.VehicleSpec;

import java.util.ArrayList;
import java.util.List;

/**
 * Builds the self-supporting Beamcraft-style vehicle (stiff chassis truss + 4
 * pressure wheels) from a Vettura {@link VehicleSpec}: wheelbase, track, tyre
 * radius and mass come from the spec instead of hard-coded T15 numbers.
 */
public final class BcVehicleFactory {
    private static final int RAYS = 16;

    private BcVehicleFactory() {
    }

    public static BcKernel build(VehicleSpec spec) {
        double mass = spec.mass;
        double r = spec.radius;
        double halfBase = spec.wheelbase * 0.5;
        double halfTrack = spec.track * 0.5;
        // Keep the load-bearing rail behind the tyre leading edge. The old
        // 0.55 m overhang stopped the frame almost flush with the T15 bumper,
        // before the deformable front structure could carry load.
        double lx = halfBase + r * 0.5;
        double zc = halfTrack + 0.08;
        double y0 = Math.max(0.4, r + 0.16);
        double y1 = y0 + 0.6;
        double[] ax = {-lx, 0.0, lx};
        double[] ay = {y0, y1};
        double[] az = {-zc, zc};

        Builder b = new Builder();
        int[] chassis = new int[12];
        int p = 0;
        // Spec mass includes the four 32-point tyres and their hubs.
        double unsprung = 4*(2*RAYS*1.5 + 2*5.0);
        double nodeMass = (mass > unsprung ? mass-unsprung : mass) / 12.0;
        for (double x : ax) {
            for (double y : ay) {
                for (double z : az) {
                    chassis[p++] = b.addNode(x, y, z, nodeMass, -1);
                }
            }
        }
        // truss: every pair within reach
        double reach = Math.sqrt((2 * lx) * (2 * lx) + (y1 - y0) * (y1 - y0) + 4 * zc * zc) + 0.1;
        for (int i = 0; i < chassis.length; i++) {
            for (int j = i + 1; j < chassis.length; j++) {
                double[] a = b.nodes.get(chassis[i]);
                double[] c = b.nodes.get(chassis[j]);
                double d2 = (a[0] - c[0]) * (a[0] - c[0]) + (a[1] - c[1]) * (a[1] - c[1])
                        + (a[2] - c[2]) * (a[2] - c[2]);
                if (d2 <= reach * reach) {
                    b.addBeam(chassis[i], chassis[j], 1.0e7f, 5000.0f);
                }
            }
        }
        double[][] wc = {{halfBase, halfTrack}, {halfBase, -halfTrack},
                {-halfBase, halfTrack}, {-halfBase, -halfTrack}};
        for (double[] w : wc) {
            addWheel(b, r, w[0], r + 0.02, w[1], chassis);
        }
        BcKernel k = b.build(r);
        k.aeroDrag = spec.drag;
        k.frameContact = new BcFrameContact();
        for (int i = 0; i < k.wheels.length; i++) {
            k.wheels[i].hub=chassis.length+i*(2*RAYS+2)+2*RAYS;
            k.wheels[i].brakeForce = spec.brakeForce * spec.brakeShare[i];
        }
        return k;
    }

    private static void addWheel(Builder b, double r, double cx, double cy, double cz, int[] chassis) {
        double width = 0.24;
        int w = b.wheelRanges.size();
        int ringL = b.nodes.size();
        for (int side = 0; side < 2; side++) {
            for (int i = 0; i < RAYS; i++) {
                double a = 2.0 * Math.PI * i / RAYS;
                b.addNode(cx + r * Math.cos(a), cy + r * Math.sin(a),
                        cz + (side == 0 ? -width : width) / 2.0, 1.5, w);
            }
        }
        int cL = b.addNode(cx, cy, cz - width / 2.0, 5.0, w);
        int cR = b.addNode(cx, cy, cz + width / 2.0, 5.0, w);
        for (int i = 0; i < RAYS; i++) {
            int j = (i + 1) % RAYS;
            int l = ringL + i, rr = ringL + RAYS + i;
            int lj = ringL + j, rj = ringL + RAYS + j;
            b.addBeam(l, lj, 1.5e6f, 30.0f);
            b.addBeam(rr, rj, 1.5e6f, 30.0f);
            b.addBeam(l, rr, 5.0e5f, 30.0f);
            b.addBeam(l, rj, 5.0e5f, 30.0f);
            b.addBeam(rr, lj, 5.0e5f, 30.0f);
            if (i % 2 == 0) {
                // 8 spokes per side (was 4): the wheel load has to reach the
                // contact nodes or the friction cap stays at node-weight scale
                b.addBeam(cL, l, 2.5e5f, 150.0f);
                b.addBeam(cR, rr, 2.5e5f, 150.0f);
                // Coplanar spokes have no first-order lateral stiffness.
                // Opposite-side spokes carry cornering load without locking spin.
                b.addBeam(cR, l, 2.5e5f, 150.0f);
                b.addBeam(cL, rr, 2.5e5f, 150.0f);
            }
        }
        b.addBeam(cL, cR, 2.0e6f, 500.0f);
        int triStart = b.tris.size();
        for (int i = 0; i < RAYS; i++) {
            int j = (i + 1) % RAYS;
            int l = ringL + i, rr = ringL + RAYS + i;
            int lj = ringL + j, rj = ringL + RAYS + j;
            b.tris.add(new int[]{l, lj, rj});
            b.tris.add(new int[]{l, rj, rr});
            b.tris.add(new int[]{cR, rr, rj});
            b.tris.add(new int[]{cL, lj, l});
        }
        b.wheelRanges.add(new int[]{triStart, b.tris.size()});
        int ix = cx > 0 ? 2 : 0;
        int iz = cz > 0 ? 1 : 0;
        int top = chassis[ix * 4 + 1 * 2 + iz];
        int bottom = chassis[ix * 4 + 0 * 2 + iz];
        int start = b.beams.size();
        b.addBeam(cL, bottom, 4.0e5f, 2.0e4f);
        b.addBeam(cR, top, 4.0e5f, 2.0e4f);
        b.addBeam(cL, top, 4.0e5f, 2.0e4f);
        b.addBeam(cR, bottom, 4.0e5f, 2.0e4f);
        // The four links above share a vertical line on the chassis. That
        // leaves a caster hinge: the whole axle can swing through 180 degrees.
        // Triangulate both ends against the other rail, never the spinning rim.
        int cross = chassis[ix * 4 + (1 - iz)];
        b.addBeam(cL, cross, 4.0e5f, 4000.0f);
        b.addBeam(cR, cross, 4.0e5f, 4000.0f);
        int middle = chassis[4 + iz];
        b.addBeam(cL, middle, 7.0e5f, 2500.0f);
        b.addBeam(cR, middle, 7.0e5f, 2500.0f);
        BcWheel.Link[] links = new BcWheel.Link[b.beams.size() - start];
        for (int i = start; i < b.beams.size(); i++) {
            int[] beam = b.beams.get(i);
            double[] mount = b.nodes.get(beam[1]);
            links[i-start] = new BcWheel.Link(i, cx - mount[0], cy - mount[1],
                    cz - mount[2], b.nodes.get(beam[0])[2] - cz);
        }
        b.wheelLinks.add(links);
    }

    private static final class Builder {
        final List<double[]> nodes = new ArrayList<>();
        final List<int[]> beams = new ArrayList<>();
        final List<Float> beamSpring = new ArrayList<>();
        final List<Float> beamDamp = new ArrayList<>();
        final List<int[]> tris = new ArrayList<>();
        final List<Integer> wheelOf = new ArrayList<>();
        final List<int[]> wheelRanges = new ArrayList<>();
        final List<BcWheel.Link[]> wheelLinks = new ArrayList<>();

        int addNode(double x, double y, double z, double m, int wheel) {
            this.nodes.add(new double[]{x, y, z, m});
            this.wheelOf.add(wheel);
            return this.nodes.size() - 1;
        }

        void addBeam(int a, int b, float k, float damp) {
            this.beams.add(new int[]{a, b});
            this.beamSpring.add(k);
            this.beamDamp.add(damp);
        }

        public int[] addChassis() {
            return null;
        }

        BcKernel build(double wheelRadius) {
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
                wheel.steeringLinks = this.wheelLinks.get(w);
                wheel.radius = wheelRadius;
                wheel.pressurePSI = 30.0f;
                wheel.triStart = range[0];
                wheel.triEnd = range[1];
                double volumeSum = 0.0;
                for (int i = range[0]; i < range[1]; i++) {
                    int a = k.triA[i], bb = k.triB[i], c = k.triC[i];
                    double ax = k.px[a], ay = k.py[a], az = k.pz[a];
                    double abx = k.px[bb] - ax, aby = k.py[bb] - ay, abz = k.pz[bb] - az;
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
