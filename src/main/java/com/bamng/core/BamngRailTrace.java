package com.bamng.core;

import com.antaurora.vettura.vehicle.VehicleLayout;
import com.antaurora.vettura.vehicle.physics.VehicleSpec;

import java.util.Locale;

/**
 * Per-tick trace of one front rail member during a barrier hit.
 *
 * <p>Thirteen knobs changed nothing, which means the fold is being stopped by a
 * state flag rather than by a limit.  This prints the member's own state each
 * tick so the answer is read off, not guessed: is it allowed to go plastic, is
 * it folding, how much force does it see, and what does its rest length do.
 */
public final class BamngRailTrace {
    private static final double DT = 0.05;

    public static void main(String[] args) {
        double kmh = args.length > 0 ? Double.parseDouble(args[0]) : 100.0;
        double speed = kmh / 3.6;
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
        int substeps = Math.max(1, Math.min(60, world.recommendedSubsteps(DT)));
        for (int t = 0; t < 60; t++) {
            world.step(DT, substeps);
        }
        // Pick the longest front-rail member: that is the one that should fold
        // deepest if anything folds at all.
        SoftBeam rail = null;
        double best = -1.0;
        for (SoftBeam beam : world.beams) {
            String part = beam.a >= 0 ? world.nodes.get(beam.a).partName : null;
            if (part == null || !(part.startsWith("front") || part.startsWith("engine"))) {
                continue;
            }
            if (beam.originalRestLength > best) {
                best = beam.originalRestLength;
                rail = beam;
            }
        }
        if (rail == null) {
            System.out.println("no front rail found");
            return;
        }
        System.out.println(String.format(Locale.ROOT,
                "rail len=%.3f a=%d b=%d", best, rail.a, rail.b));
        double[] localX = new double[world.nodes.size()];
        double nose = -1.0e9;
        for (SoftNode node : world.nodes) {
            localX[node.index] = node.position.x;
            nose = Math.max(nose, node.position.x);
        }
        double wallX = nose + 10.0;
        for (double y = 0; y < 3.0; y += 1.0) {
            world.addCollisionBox(wallX, y, -1.0, wallX + 1.0, y + 1.0, 1.0);
        }
        double pose = 0.0;
        double v = speed;
        boolean stopped = false;
        int since = -1;
        double lastV = speed;
        System.out.println(String.format(Locale.ROOT,
                "%-6s %8s %9s %9s %8s %8s %7s %7s %8s",
                "tick", "rest", "shorten", "force", "yield", "work", "plastic", "fold", "speed"));
        double mass = 0.0;
        for (SoftNode node : world.nodes) {
            mass += node.mass;
        }
        double[] vxBefore2 = new double[world.nodes.size()];
        for (int tick = 0; tick < 80; tick++) {
            pose += v * DT;
            for (SoftNode node : world.nodes) {
                double oldTargetX = node.targetX;
                double oldPlasticX = node.plasticX;
                node.targetX = pose + localX[node.index];
                double followX = node.targetX - oldTargetX + node.plasticX - oldPlasticX;
                // A node that is pressed into a wall keeps its position: the
                // chassis behind it keeps advancing, which is what folds the
                // structure.  Teleporting it with the pose every tick is why
                // nothing ever compressed.
                boolean pressed = node.wallContactTick >= world.tickIndex() - 1;
                if (pressed) {
                    followX = 0.0;
                }
                node.position.x += followX;
                node.previous.x += followX;
            }
            // The frame loses speed at contact; that change is handed to the
            // shell as a deformation impulse (this is what the client does and
            // what gives an impact any inertia at all).
            for (SoftNode node : world.nodes) {
                vxBefore2[node.index] = node.velocity.x;
            }
            double decel = v - lastV;
            if (Math.abs(decel) > 1.0e-6) {
                for (SoftNode node : world.nodes) {
                    node.velocity.x -= decel;
                }
            }
            lastV = v;
            world.frameDriven = true;
            world.rigidVelX = v;
            world.step(DT, substeps);
            if (!stopped && maxX(world) >= wallX - 0.02) {
                stopped = true;
                world.crashGateArmed = true;
                world.damageUpdateEnabled = true;
                world.beginCrashEvent();
                since = 0;
            }
            if (stopped) {
                // The truck keeps pressing while the structure folds: the
                // chassis (behind the crush zone) has not reached the wall
                // yet.  Decelerate it by the reaction actually delivered to
                // the shell instead of stopping the pose dead at the bumper.
                // Reaction reported by the solver: the wall impulse that went
                // into the shell comes out of the frame.
                // contactImpulseX is the impulse the wall delivered to the
                // shell (negative x); the same impulse slows the truck.
                v += world.contactImpulseX / Math.max(1.0, mass);
                if (v < 0.0) {
                    v = 0.0;
                }
                if (v < 0.0) {
                    v = 0.0;
                }
            }
            if (since >= 0) {
                if (since < 12) {
                    System.out.println(String.format(Locale.ROOT,
                            "%-6d %8.3f %9.4f %9.0f %8d %8.0f %7b %7b %8.2f",
                            since, rail.restLength,
                            rail.originalRestLength - rail.restLength,
                            rail.lastForce, rail.yieldCount, rail.plasticWork,
                            rail.plasticEnabled, rail.foldEnabled, v));
                }
                since++;
            }
        }
        System.out.println(String.format(Locale.ROOT,
                "final rest=%.3f shorten=%.4f work=%.0f breaks=%d",
                rail.restLength, rail.originalRestLength - rail.restLength,
                rail.plasticWork, world.damage.brokenBeamCount()));
    }

    private static double maxX(SoftBodyWorld world) {
        double max = -Double.MAX_VALUE;
        for (SoftNode node : world.nodes) {
            max = Math.max(max, node.position.x);
        }
        return max;
    }
}
