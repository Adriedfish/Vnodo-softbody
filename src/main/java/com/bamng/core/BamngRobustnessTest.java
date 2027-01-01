package com.bamng.core;

import com.antaurora.vettura.vehicle.VehicleLayout;
import com.antaurora.vettura.vehicle.physics.VehicleSpec;

import java.util.Locale;

/**
 * Things that happen in a real session and must not corrupt the shell: a
 * teleport (death/respawn), a NaN sneaking into a node, a part torn off, and a
 * reload of the saved state.  Each is a cheap guard, but a single missed one
 * ends the session with a body that never settles again.
 */
public final class BamngRobustnessTest {
    public static void main(String[] args) {
        int failures = 0;
        failures += teleport();
        failures += nanRecovery();
        failures += detachedDebris();
        System.out.println(failures == 0
                ? "ROBUSTNESS OK" : "ROBUSTNESS FAIL cases=" + failures);
    }

    /** A 60 m teleport must not stretch the shell or leave energy behind. */
    private static int teleport() {
        SoftBodyWorld world = build();
        settle(world, 60);
        double before = maxDeviation(world);
        for (SoftNode node : world.nodes) {
            node.position.x += 60.0;
            node.previous.x += 60.0;
            node.targetX += 60.0;
            node.velocity.set(0.0, 0.0, 0.0);
        }
        settle(world, 40);
        double after = maxDeviation(world);
        double speed = maxSpeed(world);
        boolean ok = after < 0.25 && speed < 1.0;
        System.out.println(String.format(Locale.ROOT,
                "teleport        devBefore=%.3f devAfter=%.3f maxSpeed=%.3f %s",
                before, after, speed, ok ? "PASS" : "FAIL"));
        return ok ? 0 : 1;
    }

    /** A node with a non-finite position must be recovered, not propagated. */
    private static int nanRecovery() {
        SoftBodyWorld world = build();
        settle(world, 40);
        SoftNode victim = world.nodes.get(40);
        victim.position.x = Double.NaN;
        world.step(0.05, world.recommendedSubsteps(0.05));
        world.step(0.05, world.recommendedSubsteps(0.05));
        boolean finite = Double.isFinite(victim.position.x)
                && Double.isFinite(victim.position.y)
                && Double.isFinite(victim.position.z);
        settle(world, 40);
        double speed = maxSpeed(world);
        boolean ok = finite && speed < 2.0 && !world.hasNaN();
        System.out.println(String.format(Locale.ROOT,
                "nan recovery    finite=%b maxSpeed=%.3f nan=%b %s",
                finite, speed, world.hasNaN(), ok ? "PASS" : "FAIL"));
        return ok ? 0 : 1;
    }

    /** A detached node is debris: it must not reel back into the truck. */
    private static int detachedDebris() {
        SoftBodyWorld world = build();
        settle(world, 40);
        // A severed part is what the client sees: the anchor is released AND the
        // beams are gone.  Releasing only the anchor leaves the node tethered by
        // its beams, which is a dented panel, not debris.
        world.nodes.get(20).anchored = false;
        for (SoftBeam beam : world.beams) {
            if (beam.a == 20 || beam.b == 20) {
                beam.broken = true;
            }
        }
        SoftNode debris = world.nodes.get(20);
        double farX = debris.position.x + 12.0;
        debris.position.x = farX;
        debris.previous.x = farX;
        settle(world, 40);
        // Debris falls and slides, so "did not move" is the wrong test.  What
        // must hold is that it was not reeled back onto the truck.
        double centroid = 0.0;
        int count = 0;
        for (SoftNode node : world.nodes) {
            if (node.anchored) {
                centroid += node.position.x;
                count++;
            }
        }
        centroid /= Math.max(1, count);
        boolean stayed = Math.abs(debris.position.x - centroid) > 5.0;
        boolean othersSane = !world.hasNaN() && maxSpeed(world) < 5.0;
        boolean ok = stayed && othersSane;
        System.out.println(String.format(Locale.ROOT,
                "detached debris moved=%.2f m maxSpeed=%.3f %s",
                Math.abs(debris.position.x - farX), maxSpeed(world),
                ok ? "PASS" : "FAIL"));
        return ok ? 0 : 1;
    }

    private static SoftBodyWorld build() {
        VehicleBody body = VehicleBody.create(VehicleLayout.T15, VehicleSpec.T15, 0.82);
        SoftBodyWorld world = body.world;
        world.gravityScale = 1.0;
        world.groundY = 0.0;
        world.groundFriction = 0.62;
        for (SoftNode node : world.nodes) {
            node.targetX = node.position.x;
            node.targetY = node.position.y;
            node.targetZ = node.position.z;
        }
        return world;
    }

    private static void settle(SoftBodyWorld world, int ticks) {
        int substeps = Math.max(1, Math.min(60, world.recommendedSubsteps(0.05)));
        for (int t = 0; t < ticks; t++) {
            world.step(0.05, substeps);
        }
    }

    private static double maxDeviation(SoftBodyWorld world) {
        double max = 0.0;
        for (SoftNode node : world.nodes) {
            if (!node.anchored) {
                continue;
            }
            double dx = node.position.x - node.targetX;
            double dy = node.position.y - node.targetY;
            double dz = node.position.z - node.targetZ;
            max = Math.max(max, Math.sqrt(dx * dx + dy * dy + dz * dz));
        }
        return max;
    }

    private static double maxSpeed(SoftBodyWorld world) {
        double max = 0.0;
        for (SoftNode node : world.nodes) {
            max = Math.max(max, node.velocity.length());
        }
        return max;
    }
}
