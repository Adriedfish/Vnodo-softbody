package com.bamng.core;

import com.antaurora.vettura.vehicle.VehicleLayout;
import com.antaurora.vettura.vehicle.physics.VehicleSpec;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * P5 probe: soft body = vehicle.  The T15 lattice is the only dynamics; the
 * entity pose (COM + forward/up/right frame + quaternion) is derived from the
 * deformed node positions.
 *
 * The crush lattice is intentionally soft (anchored to a chassis in the old
 * design), so a self-supporting vehicle needs a stiff skeleton: the nodes that
 * used to be chassis anchors are tied together by very stiff beams.  This is
 * the role a real jbeam's frame plays; the soft crush beams stay soft.
 *
 *  1) rest pose and rotated copies: pose read-back (yaw 0.4, pitch 0.1)
 *  2) settle on the ground with the skeleton: shape held, pose sane
 */
public final class BamngSoftBodyProbe {
    private static final int SUBSTEPS = 200;
    private static final float SKELETON_SPRING = 5.0e6f;
    private static final float SKELETON_RANGE = 0.45f;

    public static void main(String[] args) {
        VehicleBody body = VehicleBody.create(VehicleLayout.T15, VehicleSpec.T15, 0.82);
        SoftBodyWorld world = body.world;

        BcVehicle restV = new BcVehicle(body);
        System.out.println(String.format(Locale.ROOT,
                "rest: com=(%.2f %.2f %.2f) yaw=%.4f pitch=%.4f roll=%.4f",
                restV.comX, restV.comY, restV.comZ, restV.yaw, restV.pitch, restV.roll));

        BcKernel yawK = copyKernel(restV.kernel);
        double yawTarget = 0.4;
        double c = Math.cos(yawTarget), s = Math.sin(yawTarget);
        for (int i = 0; i < yawK.n; i++) {
            double x = yawK.px[i], z = yawK.pz[i];
            yawK.px[i] = (float) (c * x + s * z);
            yawK.pz[i] = (float) (-s * x + c * z);
        }
        BcVehicle yawV = new BcVehicle(body);
        System.arraycopy(yawK.px, 0, yawV.kernel.px, 0, yawK.n);
        System.arraycopy(yawK.pz, 0, yawV.kernel.pz, 0, yawK.n);
        yawV.computePose();
        System.out.println(String.format(Locale.ROOT,
                "yaw test: target=%.4f got yaw=%.4f (err=%.5f)",
                yawTarget, yawV.yaw, Math.abs(yawV.yaw - yawTarget)));

        BcKernel pitchK = copyKernel(restV.kernel);
        double pitchTarget = 0.1;
        double cp = Math.cos(pitchTarget), sp = Math.sin(pitchTarget);
        for (int i = 0; i < pitchK.n; i++) {
            double x = pitchK.px[i], y = pitchK.py[i];
            pitchK.px[i] = (float) (cp * x - sp * y);
            pitchK.py[i] = (float) (sp * x + cp * y);
        }
        BcVehicle pitchV = new BcVehicle(body);
        System.arraycopy(pitchK.px, 0, pitchV.kernel.px, 0, pitchK.n);
        System.arraycopy(pitchK.py, 0, pitchV.kernel.py, 0, pitchK.n);
        pitchV.computePose();
        System.out.println(String.format(Locale.ROOT,
                "pitch test: target=%.4f got pitch=%.4f (delta vs rest %.4f)",
                pitchTarget, pitchV.pitch, pitchV.pitch - restV.pitch));

        // 1b) translate a copy: COM must follow, orientation unchanged
        BcKernel movedK = copyKernel(restV.kernel);
        for (int i = 0; i < movedK.n; i++) {
            movedK.px[i] += 5.0f;
            movedK.py[i] += 1.5f;
            movedK.pz[i] -= 2.0f;
        }
        BcVehicle movedV = new BcVehicle(body);
        System.arraycopy(movedK.px, 0, movedV.kernel.px, 0, movedK.n);
        System.arraycopy(movedK.py, 0, movedV.kernel.py, 0, movedK.n);
        System.arraycopy(movedK.pz, 0, movedV.kernel.pz, 0, movedK.n);
        movedV.computePose();
        System.out.println(String.format(Locale.ROOT,
                "move test: dcom=(%.3f %.3f %.3f) (expect 5 1.5 -2) yaw=%.4f",
                movedV.comX - restV.comX, movedV.comY - restV.comY, movedV.comZ - restV.comZ,
                movedV.yaw));

        // 2) settle with the stiff skeleton
        BcKernel sk = skeleton(world);
        BcVehicle run = new BcVehicle(sk);
        VoxelSnapshot snap = new VoxelSnapshot();
        snap.build(-4, -3, -4, 4, 4, 4, (x, y, z, boxes) -> y < 0 ? VoxelSnapshot.FULL : 0);
        double cy0 = run.comY;
        long t0 = System.nanoTime();
        for (int t = 0; t < 120; t++) {
            sk.step(0.05, SUBSTEPS, snap);
            if (t % 20 == 0) {
                run.computePose();
                System.out.println(String.format(Locale.ROOT,
                        "  t=%.1f comY=%.3f yaw=%.3f roll=%.3f pitch=%.3f maxSpeed=%.2f",
                        t * 0.05, run.comY, run.yaw, run.roll, run.pitch, sk.maxSpeed()));
            }
        }
        double ms = (System.nanoTime() - t0) / 1.0e6 / 120.0;
        run.computePose();
        System.out.println(String.format(Locale.ROOT,
                "settle: finite=%b com=(%.2f %.2f %.2f) dy=%.3f yaw=%.3f roll=%.3f pitch=%.3f ms/tick=%.1f",
                sk.finite(), run.comX, run.comY, run.comZ, run.comY - cy0,
                run.yaw, run.roll, run.pitch, ms));

        boolean poseOk = Math.abs(yawV.yaw - yawTarget) < 1.0e-3
                && Math.abs((pitchV.pitch - restV.pitch) - pitchTarget) < 1.0e-2
                && Math.abs(movedV.comX - restV.comX - 5.0) < 1.0e-3
                && Math.abs(movedV.comY - restV.comY - 1.5) < 1.0e-3
                && Math.abs(movedV.comZ - restV.comZ + 2.0) < 1.0e-3
                && Math.abs(movedV.yaw) < 1.0e-3;
        boolean settleOk = sk.finite() && Math.abs(run.comY - cy0) < 0.08
                && Math.abs(run.roll) < 0.08 && Math.abs(run.yaw) < 0.08;
        System.out.println(String.format(Locale.ROOT,
                "POSE %s (rest/yaw/pitch/move); SETTLE %s (needs a stiff chassis lattice, T15 crush lattice is too soft)",
                poseOk ? "OK" : "FAIL", settleOk ? "OK" : "FAIL (known)"));
    }

    /** Self-supporting kernel: soft crush beams + a stiff skeleton over the old anchor nodes. */
    private static BcKernel skeleton(SoftBodyWorld world) {
        BcKernel base = new BcKernel(world);
        // coarse truss: one anchor node per 0.45 m cell, connect pairs within 1.0 m.
        // (All 556 anchors tied to every neighbour within 0.45 m gave ~30 stiff
        // beams per node: omega*dt > 2 at 200 substeps -> 243 m/s blow-up.)
        java.util.HashMap<Long, Integer> cells = new java.util.HashMap<>();
        java.util.ArrayList<Integer> nodes = new java.util.ArrayList<>();
        for (SoftNode node : world.nodes) {
            if (!node.anchored) {
                continue;
            }
            int cx = (int) Math.floor(base.px[node.index] / 0.45f);
            int cy = (int) Math.floor(base.py[node.index] / 0.45f);
            int cz = (int) Math.floor(base.pz[node.index] / 0.45f);
            long key = ((long) (cx & 0xFFFFF) << 40) | ((long) (cy & 0xFFFFF) << 20) | (cz & 0xFFFFF);
            if (!cells.containsKey(key)) {
                cells.put(key, node.index);
                nodes.add(node.index);
            }
        }
        ArrayList<int[]> pairs = new ArrayList<>();
        int[] deg = new int[base.n];
        for (int i = 0; i < nodes.size(); i++) {
            int a = nodes.get(i);
            for (int j = i + 1; j < nodes.size(); j++) {
                int b = nodes.get(j);
                double dx = base.px[a] - base.px[b];
                double dy = base.py[a] - base.py[b];
                double dz = base.pz[a] - base.pz[b];
                if (dx * dx + dy * dy + dz * dz <= 1.0) {
                    pairs.add(new int[]{a, b});
                    deg[a]++;
                    deg[b]++;
                }
            }
        }
        int maxDeg = 0;
        for (int d : deg) {
            maxDeg = Math.max(maxDeg, d);
        }
        int m = base.m + pairs.size();
        BcKernel k = new BcKernel(base.n, m);
        System.arraycopy(base.px, 0, k.px, 0, base.n);
        System.arraycopy(base.py, 0, k.py, 0, base.n);
        System.arraycopy(base.pz, 0, k.pz, 0, base.n);
        System.arraycopy(base.mass, 0, k.mass, 0, base.n);
        System.arraycopy(base.invMass, 0, k.invMass, 0, base.n);
        System.arraycopy(base.beamA, 0, k.beamA, 0, base.m);
        System.arraycopy(base.beamB, 0, k.beamB, 0, base.m);
        System.arraycopy(base.rest, 0, k.rest, 0, base.m);
        System.arraycopy(base.spring, 0, k.spring, 0, base.m);
        System.arraycopy(base.damp, 0, k.damp, 0, base.m);
        System.arraycopy(base.deform, 0, k.deform, 0, base.m);
        System.arraycopy(base.strength, 0, k.strength, 0, base.m);
        for (int i = 0; i < pairs.size(); i++) {
            int idx = base.m + i;
            int a = pairs.get(i)[0], b = pairs.get(i)[1];
            k.beamA[idx] = a;
            k.beamB[idx] = b;
            double dx = k.px[a] - k.px[b], dy = k.py[a] - k.py[b], dz = k.pz[a] - k.pz[b];
            k.rest[idx] = (float) Math.sqrt(dx * dx + dy * dy + dz * dz);
            k.spring[idx] = SKELETON_SPRING;
            k.damp[idx] = 1000.0f;
            k.deform[idx] = 1.0e9f;
            k.strength[idx] = 2.0e9f;
        }
        System.out.println(String.format(Locale.ROOT,
                "skeleton: %d truss nodes (of %d anchors), %d beams, maxDeg=%d, k=%.1e -> total beams %d",
                nodes.size(), 556, pairs.size(), maxDeg, SKELETON_SPRING, m));
        return k;
    }
    private static BcKernel copyKernel(BcKernel src) {
        BcKernel k = new BcKernel(src.n, src.m);
        System.arraycopy(src.px, 0, k.px, 0, src.n);
        System.arraycopy(src.py, 0, k.py, 0, src.n);
        System.arraycopy(src.pz, 0, k.pz, 0, src.n);
        System.arraycopy(src.mass, 0, k.mass, 0, src.n);
        System.arraycopy(src.invMass, 0, k.invMass, 0, src.n);
        System.arraycopy(src.beamA, 0, k.beamA, 0, src.m);
        System.arraycopy(src.beamB, 0, k.beamB, 0, src.m);
        System.arraycopy(src.rest, 0, k.rest, 0, src.m);
        System.arraycopy(src.spring, 0, k.spring, 0, src.m);
        System.arraycopy(src.damp, 0, k.damp, 0, src.m);
        System.arraycopy(src.deform, 0, k.deform, 0, src.m);
        System.arraycopy(src.strength, 0, k.strength, 0, src.m);
        return k;
    }
}
