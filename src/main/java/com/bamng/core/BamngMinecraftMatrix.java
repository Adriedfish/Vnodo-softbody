package com.bamng.core;

import com.antaurora.vettura.vehicle.VehicleLayout;
import com.antaurora.vettura.vehicle.physics.VehicleSpec;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Crash matrix under Minecraft conditions: 20 tps ticks, gravity on, a ground
 * plane at y=0, and barriers built out of one-metre block boxes -- the same
 * {@code addCollisionBox} path the client feeds from block collision shapes.
 *
 * <p>The earlier matrices ran in a vacuum with gravity off and one floating
 * box.  That answers "does the shell fold", but not "does it fold the way it
 * does in game", and it hid everything the ground does: tyre compression,
 * suspension load, friction, the truck resting on a surface before it is hit.
 *
 * <p>Every row is a full vehicle: settle on the ground for 40 ticks, then
 * drive into the barrier at speed for 60 ticks.  No rendering, one JVM.
 */
public final class BamngMinecraftMatrix {
    /** One experiment. */
    private record Case(String name, double speed, double offset, double wallBlocks,
                        double friction, double barrierGap) {
    }

    public static void main(String[] args) {
        List<Case> cases = new ArrayList<>();
        // Straight-on, the speed sweep.
        for (double kmh : new double[] {10, 20, 25, 40, 50, 70, 100, 130}) {
            cases.add(new Case("frontal " + (int) kmh + "km/h", kmh / 3.6, 0.0, 3, 0.62, 3.0));
        }
        // Offset, at two speeds.
        for (double off : new double[] {0.25, 0.50, 0.75}) {
            cases.add(new Case("offset " + (int) (off * 100) + "% 50km/h",
                    50 / 3.6, off, 3, 0.62, 3.0));
            cases.add(new Case("offset " + (int) (off * 100) + "% 100km/h",
                    100 / 3.6, off, 3, 0.62, 3.0));
        }
        // Barrier height: a kerb, a wall, a wall with an overhang.
        cases.add(new Case("kerb 0.5 block 50km/h", 50 / 3.6, 0.0, 1, 0.62, 3.0));
        cases.add(new Case("wall 1 block 50km/h", 50 / 3.6, 0.0, 1, 0.62, 3.0));
        cases.add(new Case("wall 2 blocks 50km/h", 50 / 3.6, 0.0, 2, 0.62, 3.0));
        cases.add(new Case("wall 4 blocks 50km/h", 50 / 3.6, 0.0, 4, 0.62, 3.0));
        // Ground material.
        cases.add(new Case("ice 50km/h", 50 / 3.6, 0.0, 3, 0.15, 3.0));
        cases.add(new Case("concrete 50km/h", 50 / 3.6, 0.0, 3, 0.90, 3.0));
        // Parking and post-hit behaviour.
        cases.add(new Case("parking 5km/h", 5 / 3.6, 0.0, 3, 0.62, 3.0));
        cases.add(new Case("parking 2km/h", 2 / 3.6, 0.0, 3, 0.62, 3.0));
        // Reverse into the barrier (the bed takes it).
        cases.add(new Case("reverse 25km/h", -25 / 3.6, 0.0, 3, 0.62, 3.0));
        cases.add(new Case("reverse 50km/h", -50 / 3.6, 0.0, 3, 0.62, 3.0));

        String only = System.getProperty("vnodo.mc.only");
        if (only != null && !only.isEmpty()) {
            List<Case> pick = new ArrayList<>();
            for (Case c : cases) {
                if (c.name.contains(only)) {
                    pick.add(c);
                }
            }
            cases = pick;
        }

        // Move the barrier away: -Dvnodo.mc.gap=100.  If the deformation does
        // not collapse to zero, the crush is not coming from the contact.
        String gapProp = System.getProperty("vnodo.mc.gap");
        if (gapProp != null && !gapProp.isEmpty()) {
            double gap = Double.parseDouble(gapProp);
            List<Case> moved = new ArrayList<>();
            for (Case c : cases) {
                moved.add(new Case(c.name + " gap" + (int) gap, c.speed, c.offset,
                        c.wallBlocks, c.friction, gap));
            }
            cases = moved;
        }

        System.out.println(String.format(Locale.ROOT,
                "%-24s %7s %7s %8s %6s %6s %8s %7s %7s %8s %6s",
                "scenario", "rail", "plastic", "short", "beam", "joint", "dv",
                "jitter", "dKE_kJ", "W/lost", "ms/t"));
        int ran = 0;
        for (Case c : cases) {
            try {
                System.out.println(run(c));
                ran++;
            } catch (RuntimeException e) {
                System.out.println(String.format(Locale.ROOT, "%-24s THREW %s", c.name, e));
            }
        }
        System.out.println("MC MATRIX DONE cases=" + ran);
    }

    private static String run(Case c) {
        VehicleBody body = VehicleBody.create(VehicleLayout.T15, VehicleSpec.T15, 0.82);
        SoftBodyWorld world = body.world;
        // Minecraft conditions: full gravity, ground at y=0, block friction.
        world.gravityScale = 1.0;
        world.groundY = 0.0;
        world.groundFriction = c.friction;
        world.damageUpdateEnabled = true;
        world.crashGateArmed = true;

        for (SoftNode node : world.nodes) {
            node.localX = node.position.x;
            node.localY = node.position.y - body.baseY;
            node.localZ = node.position.z;
            node.targetX = node.position.x;
            node.targetY = node.position.y;
            node.targetZ = node.position.z;
        }
        int substeps = Math.max(1, Math.min(60, world.recommendedSubsteps(0.05)));

        // Settle on the ground first: springs, tyre pressure and the anchors
        // need the same warm start the client gives them.
        for (int i = 0; i < 40; i++) {
            world.step(0.05, substeps);
        }
        double settledSpeed = 0.0;
        for (SoftNode node : world.nodes) {
            settledSpeed = Math.max(settledSpeed, node.velocity.length());
        }

        // The barrier: a stack of one-metre block boxes, exactly what the client
        // builds from Minecraft collision shapes.
        double front = -1.0e9;
        for (SoftNode node : world.nodes) {
            front = Math.max(front, node.position.x);
        }
        double wallX = front + c.barrierGap;
        double halfWidth = 0.9;
        double z0 = c.offset <= 0.0 ? -halfWidth
                : -halfWidth + 2.0 * halfWidth * c.offset;
        // Stack to the requested height, including a half slab.  Building whole
        // layers from y=0 made "kerb 0.5" and "wall 1" the same case, which is
        // why the height column looked immune: it was never actually varied.
        for (double y = 0.0; y < c.wallBlocks - 1.0e-9; y += 1.0) {
            world.addCollisionBox(wallX, y, z0,
                    wallX + 1.0, Math.min(c.wallBlocks, y + 1.0), halfWidth);
        }

        // Drive into it.
        for (SoftNode node : world.nodes) {
            node.velocity.x = c.speed;
        }
        BamngCrashFrame frame = new BamngCrashFrame(c.speed);
        SoftNode[] nodes = world.nodeArray();
        BamngCrashLedger ledger = new BamngCrashLedger();
        ledger.begin(world, frame.mass, frame.vx);
        double vBefore = meanVx(world);
        long t0 = System.nanoTime();
        for (int i = 0; i < 60; i++) {
            // Publish the frame velocity: the anchor damps relative to it, and
            // without this the mount brakes the shell as if the truck were
            // parked, so it never reaches the barrier at the stated speed.
            world.frameDriven = true;
            world.rigidVelX = frame.vx;
            frame.advance(world, 0.05);
            world.step(0.05, substeps);
            // Frame follows the shell.  Driving the frame at a constant speed
            // into the barrier was tried and rejected: with no rigid body to
            // stop it, the frame ploughs on and the shell is crushed to 2-18 m
            // of plastic (more work than the impact had energy).
            frame.followShell(nodes);
        }
        long nanos = System.nanoTime() - t0;
        ledger.end(world, frame.mass, frame.vx);
        double dv = vBefore - meanVx(world);

        int shortened = 0;
        double maxShorten = 0.0;
        for (SoftBeam beam : world.beams) {
            double delta = beam.originalRestLength - beam.restLength;
            if (delta > 0.004) {
                shortened++;
                maxShorten = Math.max(maxShorten, delta);
            }
        }
        int brokenJoints = 0;
        if (world.parts != null) {
            for (PartAssembly.Joint joint : world.parts.joints()) {
                if (joint.broken) {
                    brokenJoints++;
                }
            }
        }
        double jitter = 0.0;
        for (SoftNode node : world.nodes) {
            jitter = Math.max(jitter, node.velocity.length());
        }
        double rail = frontRail(world);
        return String.format(Locale.ROOT,
                "%-24s %7.3f %7.3f %4d/%-4.3f %6d %6d %8.2f %7.3f %8.1f %8.2f %6.0f",
                c.name, rail, world.plasticDepth(), shortened, maxShorten,
                world.damage.brokenBeamCount(), brokenJoints, dv, jitter,
                -ledger.lostKinetic() / 1000.0, ledger.plasticShare(),
                nanos / 1.0e6 / 60.0);
    }

    private static double meanVx(SoftBodyWorld world) {
        double p = 0.0;
        double m = 0.0;
        for (SoftNode node : world.nodes) {
            p += node.mass * node.velocity.x;
            m += node.mass;
        }
        return m > 0.0 ? p / m : 0.0;
    }

    private static double frontRail(SoftBodyWorld world) {
        if (world.parts == null) {
            return 0.0;
        }
        java.util.Set<Integer> front = new java.util.HashSet<>();
        for (String name : new String[] {"bumper_front", "engine_bay_front"}) {
            PartAssembly.Part part = world.parts.parts().get(name);
            if (part != null) {
                front.addAll(part.nodes);
            }
        }
        double rail = 0.0;
        for (SoftBeam beam : world.beams) {
            if (!front.contains(beam.a) && !front.contains(beam.b)) {
                continue;
            }
            rail = Math.max(rail, beam.originalRestLength - beam.restLength);
        }
        return rail;
    }
}
