package com.bamng.core;

import com.antaurora.vettura.vehicle.VehicleLayout;
import com.antaurora.vettura.vehicle.physics.VehicleSpec;
import org.joml.Quaternionf;
import org.joml.Vector3f;

import java.util.Locale;

/**
 * Headless replay of what SoftRuntime.init() + the first tick of
 * T15Linkage.updateWheelLocals() do to the shell, at the 18:40 spawn
 * (yaw -64.3, truck 12.72/-60.00/2.89), then one BcShell tick on the real
 * ground snapshot.  Reproduces the "groupBroken wheel_fl/fr/rl/rr on spawn"
 * log line without Minecraft:
 *
 *   init()  : node offset = roadWheel() ? rest.y : rest.y - baseY, rotated by yaw
 *   tick 1  : tire nodes' target = Vettura hub (spec.hubX/hubZ/hubY + travel)
 *             rotated by the same yaw quaternion
 *
 * Before the roadWheel/ crushScale fix this gives the 0.82 m target jump that
 * tore all four 9 kN wheel tethers; after it the tick must be clean.
 */
public final class BamngBcSpawnReplayProbe {
    public static void main(String[] args) {
        double yawDeg = -64.3;
        double truckX = 12.72, truckY = -60.00, truckZ = 2.89;
        VehicleBody body = VehicleBody.create(VehicleLayout.T15, VehicleSpec.T15, 0.82);
        SoftBodyWorld world = body.world;
        world.damageUpdateEnabled = false;
        VehicleSpec spec = VehicleSpec.T15;
        Quaternionf q = new Quaternionf().rotationY((float) Math.toRadians(180.0 - yawDeg));
        if (Boolean.getBoolean("spawnReplay.legacy")) {
            // Old behaviour: anchorTireNode had just renamed the tire nodes to
            // wheel_fl/... and roadWheel() said false for them.
            for (SoftTire tire : body.tires) {
                int[] ids = new int[tire.ring.length + 2];
                System.arraycopy(tire.ring, 0, ids, 0, tire.ring.length);
                ids[tire.ring.length] = tire.hubA;
                ids[tire.ring.length + 1] = tire.hubB;
                for (int idx : ids) {
                    SoftNode node = world.nodes.get(idx);
                    node.group0 = "body";
                    node.part = "body";
                }
            }
        }

        // SoftRuntime.init(): position / local / target from the yaw-only rest pose
        for (SoftNode node : world.nodes) {
            double bodyX = node.rest.z;
            double bodyY = node.roadWheel() ? node.rest.y : node.rest.y - body.baseY;
            double bodyZ = -node.rest.x;
            Vector3f r = q.transform(new Vector3f((float) bodyX, (float) bodyY, (float) bodyZ));
            node.position.set(truckX + r.x, truckY + r.y, truckZ + r.z);
            node.previous.set(node.position);
            node.localX = r.x;
            node.localY = r.y;
            node.localZ = r.z;
            node.targetX = truckX + r.x;
            node.targetY = truckY + r.y;
            node.targetZ = truckZ + r.z;
        }
        // first tick: T15Linkage.updateWheelLocals(), no steer, travel 0
        for (SoftTire tire : body.tires) {
            int w = tire.wheelIndex;
            double hubForward = -spec.hubZ[w];
            double hubLateral = spec.hubX[w];
            double hubUp = spec.hubY;
            int[] ids = new int[tire.ring.length + 2];
            System.arraycopy(tire.ring, 0, ids, 0, tire.ring.length);
            ids[tire.ring.length] = tire.hubA;
            ids[tire.ring.length + 1] = tire.hubB;
            for (int idx : ids) {
                SoftNode node = world.nodes.get(idx);
                double df = node.rest.x - tire.centerForward;
                double dr = node.rest.z - tire.centerLateral;
                double du = node.rest.y - tire.centerUp;
                double forward = hubForward + df;
                double lateral = hubLateral + dr;
                double up = hubUp + du;
                Vector3f out = new Vector3f((float) lateral, (float) up, (float) (-forward));
                q.transform(out);
                node.localX = out.x;
                node.localY = out.y;
                node.localZ = out.z;
                node.targetX = truckX + out.x;
                node.targetY = truckY + out.y;
                node.targetZ = truckZ + out.z;
            }
        }
        double maxJump = 0.0;
        for (SoftTire tire : body.tires) {
            int[] ids = new int[tire.ring.length + 2];
            System.arraycopy(tire.ring, 0, ids, 0, tire.ring.length);
            ids[tire.ring.length] = tire.hubA;
            ids[tire.ring.length + 1] = tire.hubB;
            for (int idx : ids) {
                SoftNode node = world.nodes.get(idx);
                double dx = node.targetX - node.position.x;
                double dy = node.targetY - node.position.y;
                double dz = node.targetZ - node.position.z;
                maxJump = Math.max(maxJump, Math.sqrt(dx * dx + dy * dy + dz * dz));
            }
        }
        System.out.println(String.format(Locale.ROOT,
                "init->first tick: max tire target jump = %.3f m (roadWheel() fix should make it ~0.0)", maxJump));

        BcShell shell = new BcShell(body);
        if (Boolean.getBoolean("spawnReplay.legacy")) {
            // Old BcShell also scaled the region=wheel tethers by crushScale.
            for (int i = 0; i < shell.kernel.m; i++) {
                if ("wheel".equals(world.beams.get(i).region)) {
                    shell.kernel.strength[i] *= 0.25f;
                    shell.kernel.deform[i] *= 0.25f;
                }
            }
        }
        for (int i = 0; i < shell.kernel.m; i++) {
            if ("wheel".equals(world.beams.get(i).region)) {
                System.out.println(String.format(Locale.ROOT, "tether %d kernel strength=%.0f deform=%.0f",
                        i, shell.kernel.strength[i], shell.kernel.deform[i]));
            }
        }
        VoxelSnapshot snap = new VoxelSnapshot();
        snap.build(12 - 4, -60 - 3, 2 - 4, 12 + 4, -60 + 3, 2 + 4,
                (x, y, z, boxes) -> y < -60 ? VoxelSnapshot.FULL : 0);
        for (int t = 0; t < 20; t++) {
            shell.shiftX = 0.0f;
            shell.shiftY = 0.0004f;
            shell.shiftZ = 0.0f;
            shell.step(0.05, 80, snap);
        }
        for (SoftTire tire : body.tires) { SoftNode hn = world.nodes.get(tire.hubA); System.out.println("tire hub anchored=" + hn.anchored + " anchorStiffness=" + hn.anchorStiffness + " anchorK=" + shell.anchorK[tire.hubA] + " group=" + hn.group0 + " posY=" + hn.position.y + " tgtY=" + hn.targetY + " kpy=" + shell.kernel.py[tire.hubA] + " invM=" + shell.kernel.invMass[tire.hubA]); }
        int broken = 0;
        for (SoftBeam b : world.beams) {
            if (b.broken) {
                broken++;
                if (broken <= 8) {
                    System.out.println(String.format(Locale.ROOT,
                            "  BROKEN region=%s groups=%s strength=%.0f", b.region, b.breakGroups,
                            b.beamStrength));
                }
            }
        }
        System.out.println(String.format(Locale.ROOT,
                "after 20 BcShell ticks: broken=%d brokenGroups=%s yieldBumps=%d lag=%.3f maxBeamForce=%.0f",
                broken, world.damage.brokenGroups(), shell.yieldBumps, shell.maxLag,
                shell.kernel.maxBeamForce));
        double worst = 0; SoftNode wn = null;
        for (SoftNode node : world.nodes) {
            if (!node.anchored) continue;
            double ex = node.position.x - (node.targetX + node.plasticX);
            double ey = node.position.y - (node.targetY + node.plasticY);
            double ez = node.position.z - (node.targetZ + node.plasticZ);
            double e = Math.sqrt(ex * ex + ey * ey + ez * ez);
            if (e > worst) { worst = e; wn = node; }
        }
        if (wn != null) {
            System.out.println("worst lag node: group=" + wn.group0 + " part=" + wn.part + " e=" + worst
                    + " mass=" + wn.mass + " k=" + wn.anchorStiffness);
        }
        System.out.println("SPAWN REPLAY " + (broken == 0 ? "OK" : "FAIL"));
    }
}
