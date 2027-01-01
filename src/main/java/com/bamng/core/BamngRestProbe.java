package com.bamng.core;

import com.antaurora.vettura.vehicle.VehicleLayout;
import com.antaurora.vettura.vehicle.physics.VehicleSpec;

import java.util.Locale;

/**
 * Parked-shell probe: how much does the lattice move while the truck stands
 * still?
 *
 * <p>The 19:39 game log reported node speeds of 1.1-2.0 m/s with the frame at
 * zero, which reads in-game as the shell twitching.  The frequency probe ruled
 * out member resonance (max 50.6 Hz), so this probe measures the steady state
 * directly and can be run with different switches to find the driver.</p>
 */
public final class BamngRestProbe {
    private static final double DT = 0.05;

    public static void main(String[] args) {
        VehicleBody body = VehicleBody.create(VehicleLayout.T15, VehicleSpec.T15, 0.82);
        SoftBodyWorld world = body.world;
        if (Boolean.getBoolean("vnodo.test.noPressure")) {
            world.pressureVolumes.clear();
        }
        if (Boolean.getBoolean("vnodo.test.noFriction")) {
            world.groundFriction = 0.0;
        }
        world.groundY = 0.0;
        world.groundFriction = 0.62;
        world.damageUpdateEnabled = Boolean.getBoolean("vnodo.test.crashWindow");
        // Client-faithful spawn pose: every anchor target starts at the node's
        // own rest position, exactly as BamngVetturaPhysicsClient sets it from
        // the truck pose.  Leaving the targets at the origin makes every anchor
        // spring pull its node toward world zero, so the probe then measures the
        // harness, not the lattice.  -Dvnodo.test.rawTargets=true restores the
        // historical origin-target behaviour for comparison.
        if (!Boolean.getBoolean("vnodo.test.rawTargets")) {
            for (SoftNode node : world.nodes) {
                node.targetX = node.position.x;
                node.targetY = node.position.y;
                node.targetZ = node.position.z;
            }
        }
        java.util.Map<String, double[]> ranges = new java.util.LinkedHashMap<>();
        for (SoftNode node : world.nodes) {
            String k = node.part == null ? "?" : node.part;
            double[] r = ranges.computeIfAbsent(k, x -> new double[] {1e9, -1e9, 0});
            r[0] = Math.min(r[0], node.position.y);
            r[1] = Math.max(r[1], node.position.y);
            r[2] += 1;
        }
        ranges.forEach((k, r) -> System.out.println(String.format(Locale.ROOT,
                "  part %-16s n=%2.0f  y %.2f .. %.2f", k, r[2], r[0], r[1])));
        int substeps = Math.max(1, Math.min(60, world.recommendedSubsteps(DT)));
        long t0 = System.nanoTime();
        for (int t = 0; t < 120; t++) {
            world.step(DT, substeps);
        }
        double msPerTick = (System.nanoTime() - t0) / 1.0e6 / 120.0;
        System.out.println(String.format(Locale.ROOT,
                "  cost %.2f ms/tick  beams=%d nodes=%d", msPerTick,
                world.beams.size(), world.nodes.size()));
        double maxSpeed = 0.0;
        SoftNode worst = null;
        for (SoftNode node : world.nodes) {
            double s = Math.sqrt(node.velocity.x * node.velocity.x
                    + node.velocity.y * node.velocity.y
                    + node.velocity.z * node.velocity.z);
            if (s > maxSpeed) {
                maxSpeed = s;
                worst = node;
            }
        }
        // A second look 20 ticks later: a decaying ring must fall, a limit cycle
        // holds the same number.
        for (int t = 0; t < 20; t++) {
            world.step(DT, substeps);
        }
        double maxSpeed2 = 0.0;
        for (SoftNode node : world.nodes) {
            double s = Math.sqrt(node.velocity.x * node.velocity.x
                    + node.velocity.y * node.velocity.y
                    + node.velocity.z * node.velocity.z);
            maxSpeed2 = Math.max(maxSpeed2, s);
        }
        System.out.println(String.format(Locale.ROOT,
                "parked  sub=%d  maxSpeed %.3f m/s  -> 20 ticks later %.3f m/s",
                substeps, maxSpeed, maxSpeed2));
        // Which subsystem is actually moving.  The shell and the tyre rings are
        // different questions: a quiet body with a buzzing tyre would still be
        // reported as "RINGING" by the single worst-node number.
        java.util.Map<String, Double> byGroup = new java.util.TreeMap<>();
        for (SoftNode node : world.nodes) {
            double s = Math.sqrt(node.velocity.x * node.velocity.x
                    + node.velocity.y * node.velocity.y
                    + node.velocity.z * node.velocity.z);
            String key = node.group0 == null ? "?" : node.group0;
            byGroup.merge(key, s, Math::max);
        }
        byGroup.forEach((group, speed) -> System.out.println(String.format(Locale.ROOT,
                "  group %-10s maxSpeed %.3f m/s", group, speed)));
        // Permanent set while standing still.  A parked truck must not acquire
        // plastic, whether or not a crash window happens to be open.
        SoftNode sink = null;
        double sinkD = -1.0;
        for (SoftNode node : world.nodes) {
            double d = Math.sqrt(node.plasticX * node.plasticX
                    + node.plasticY * node.plasticY + node.plasticZ * node.plasticZ);
            if (d > sinkD) {
                sinkD = d;
                sink = node;
            }
        }
        System.out.println(String.format(Locale.ROOT,
                "  plastic depth %.3f m  anchorSlides=%d  dentWrites=%d  foreignWrites=%d  worst=%s",
                world.plasticDepth(), world.dbgAnchorSlides, world.dbgPlasticDent, world.dbgPlasticForeign,
                sink == null ? "none"
                        : (String.format(Locale.ROOT, "#%d %s anch=%s y=%.2f p=(%.2f/%.2f/%.2f)",
                        sink.index, sink.part, sink.anchored, sink.position.y,
                        sink.plasticX, sink.plasticY, sink.plasticZ))));
        if (worst != null) {
            System.out.println(String.format(Locale.ROOT,
                    "  worst node #%d part=%s mass=%.2f y=%.2f",
                    worst.index, worst.part, worst.mass, worst.position.y));
        }
        System.out.println(maxSpeed < 0.20 ? "REST OK" : "REST RINGING");
    }
}
