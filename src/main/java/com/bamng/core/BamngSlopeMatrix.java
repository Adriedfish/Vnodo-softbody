package com.bamng.core;

import com.antaurora.vettura.vehicle.VehicleLayout;
import com.antaurora.vettura.vehicle.physics.VehicleSpec;

import java.util.Locale;

/**
 * Slope and tilt regression: the truck is driven up and down ramps built out of
 * one-metre blocks, the way Minecraft actually provides terrain, plus a side
 * tilt that puts a roll on the frame.
 *
 * <p>What each row answers: can it climb that step height at that speed, how far
 * does it get, what pitch/roll does the shell actually reach, and does any of it
 * dent or break the truck.  A slope is not a crash: {@code plastic} and
 * {@code broken} must stay zero unless the row is deliberately too steep.
 */
public final class BamngSlopeMatrix {
    private record Case(String name, double speed, double stepHeight, int steps,
                        boolean downhill, boolean sideTilt, int ticks) {
    }

    public static void main(String[] args) {
        Case[] cases = {
                // Gentle to steep, uphill.
                new Case("up 0.25 x12 (14deg)", 5.56, 0.25, 12, false, false, 260),
                new Case("up 0.50 x10 (26deg)", 5.56, 0.50, 10, false, false, 260),
                new Case("up 1.00 x5  (45deg)", 5.56, 1.00, 5, false, false, 260),
                new Case("up 1.00 x5  20km/h", 5.56 * 2, 1.00, 5, false, false, 260),
                new Case("up 1.50 x4  (56deg)", 5.56, 1.50, 4, false, false, 260),
                // Downhill.
                new Case("down 0.50 x10", 5.56, 0.50, 10, true, false, 260),
                new Case("down 1.00 x5", 5.56, 1.00, 5, true, false, 260),
                // Side tilt: a raised kerb along one side.
                new Case("tilt 0.50 side", 5.56, 0.50, 0, false, true, 200),
                new Case("tilt 1.00 side", 5.56, 1.00, 0, false, true, 200),
                // Reference: flat ground at the same speed.
                new Case("flat 20km/h ref", 5.56, 0.0, 0, false, false, 200),
        };
        System.out.println(String.format(Locale.ROOT,
                "%-22s %8s %7s %7s %7s %8s %7s",
                "scenario", "plastic", "broken", "pitch", "roll", "climb", "ms/t"));
        for (Case c : cases) {
            System.out.println(run(c));
        }
        System.out.println("SLOPE MATRIX DONE");
    }

    private static String run(Case c) {
        VehicleBody body = VehicleBody.create(VehicleLayout.T15, VehicleSpec.T15, 0.82);
        SoftBodyWorld world = body.world;
        world.gravityScale = 1.0;
        world.groundY = 0.0;
        world.groundFriction = 0.62;

        double cx = 0.0;
        double cz = 0.0;
        int anchored = 0;
        double front = -1.0e9;
        for (SoftNode node : world.nodes) {
            node.localX = node.position.x;
            node.localY = node.position.y - body.baseY;
            node.localZ = node.position.z;
            node.targetX = node.position.x;
            node.targetY = node.position.y;
            node.targetZ = node.position.z;
            if (node.anchored) {
                cx += node.position.x;
                cz += node.position.z;
                anchored++;
            }
            front = Math.max(front, node.position.x);
        }
        cx /= Math.max(1, anchored);
        cz /= Math.max(1, anchored);

        int substeps = Math.max(1, Math.min(60, world.recommendedSubsteps(0.05)));
        double dt = 0.05;

        // Terrain.
        if (c.sideTilt) {
            // A long kerb under one side of the truck.
            world.addCollisionBox(front - 8.0, 0.0, 0.30,
                    front + 40.0, c.stepHeight, 2.0);
        } else if (c.steps > 0) {
            for (int i = 0; i < c.steps; i++) {
                int index = c.downhill ? (c.steps - 1 - i) : i;
                double y0 = 0.0;
                double y1 = (index + 1) * c.stepHeight;
                double x0 = front + 2.0 + i * 1.0;
                world.addCollisionBox(x0, y0, -0.9, x0 + 1.0, y1, 0.9);
            }
        }

        for (int t = 0; t < 40; t++) {
            world.step(dt, substeps);
        }
        double startY = 0.0;
        int k = 0;
        for (SoftNode node : world.nodes) {
            if (node.anchored) {
                startY += node.position.y;
                k++;
            }
        }
        startY /= Math.max(1, k);

        // Baseline attitude: even on flat ground the shell is not level (hood
        // and bed sit at different heights), so pitch/roll are reported as the
        // change from rest.
        double[] rest = pitchRoll(world);
        double pitchMax = 0.0;
        double rollMax = 0.0;
        long t0 = System.nanoTime();
        for (int tick = 0; tick < c.ticks; tick++) {
            for (SoftNode node : world.nodes) {
                node.targetX += c.speed * dt;
                if (c.downhill) {
                    node.targetY -= c.speed * dt * 0.5;
                }
            }
            world.step(dt, substeps);
            double[] pr = pitchRoll(world);
            // Ignore the first few ticks: the launch transient swings the body
            // once and taking the max over every tick measured that spike, not
            // the steady attitude.
            if (tick >= 5) {
                pitchMax = Math.max(pitchMax, Math.abs(pr[0] - rest[0]));
                rollMax = Math.max(rollMax, Math.abs(pr[1] - rest[1]));
            }
            rollMax = Math.max(rollMax, Math.abs(pr[1] - rest[1]));
        }
        long nanos = System.nanoTime() - t0;

        double endY = 0.0;
        k = 0;
        double sink = 0.0;
        double jitter = 0.0;
        for (SoftNode node : world.nodes) {
            if (node.anchored) {
                endY += node.position.y;
                k++;
            }
            sink = Math.max(sink, world.groundY - node.position.y + 0.02);
            jitter = Math.max(jitter, node.velocity.length());
        }
        endY /= Math.max(1, k);
        double climb = endY - startY;

        String row = String.format(Locale.ROOT,
                "%-22s %8.3f %7d %7.1f %7.1f %8.2f %7.1f",
                c.name, world.plasticDepth(), world.damage.brokenBeamCount(),
                Math.toDegrees(pitchMax), Math.toDegrees(rollMax), climb,
                nanos / 1.0e6 / c.ticks);
        StringBuilder verdict = new StringBuilder();
        if (world.plasticDepth() > 0.005) {
            verdict.append(" DENTED");
        }
        if (world.damage.brokenBeamCount() > 0) {
            verdict.append(" BROKEN");
        }
        if (sink > 0.20) {
            verdict.append(" SANK");
        }
        // A flat road must not pitch the body: 7.5 deg on level ground is the
        // "nose dives / nose lifts" complaint, and it was passing silently
        // because the matrix only checked plastic and broken beams.
        if (c.name.contains("flat") && Math.toDegrees(pitchMax) > 2.0) {
            verdict.append(" PITCHED").append(String.format(Locale.ROOT, "(%.1f)",
                    Math.toDegrees(pitchMax)));
        }
        return verdict.length() == 0 ? row + "  OK" : row + "  FAIL:" + verdict;
    }

    /**
     * Pitch and roll from the shell itself: the slope between the mean height of
     * the front and rear node sets, and between left and right.
     */
    private static double[] pitchRoll(SoftBodyWorld world) {
        double fY = 0.0, fX = 0.0, rY = 0.0, rX = 0.0;
        double lY = 0.0, lZ = 0.0, gY = 0.0, gZ = 0.0;
        int fn = 0, rn = 0, ln = 0, gn = 0;
        double minX = 1.0e9, maxX = -1.0e9;
        for (SoftNode node : world.nodes) {
            minX = Math.min(minX, node.position.x);
            maxX = Math.max(maxX, node.position.x);
        }
        double mid = (minX + maxX) * 0.5;
        for (SoftNode node : world.nodes) {
            if (node.position.x > mid + 0.6) {
                fY += node.position.y;
                fX += node.position.x;
                fn++;
            } else if (node.position.x < mid - 0.6) {
                rY += node.position.y;
                rX += node.position.x;
                rn++;
            }
            if (node.position.z > 0.3) {
                lY += node.position.y;
                lZ += node.position.z;
                ln++;
            } else if (node.position.z < -0.3) {
                gY += node.position.y;
                gZ += node.position.z;
                gn++;
            }
        }
        double pitch = 0.0;
        if (fn > 0 && rn > 0) {
            double dx = fX / fn - rX / rn;
            double dy = fY / fn - rY / rn;
            if (Math.abs(dx) > 1.0e-6) {
                pitch = Math.atan2(dy, Math.abs(dx));
            }
        }
        double roll = 0.0;
        if (ln > 0 && gn > 0) {
            double dz = lZ / ln - gZ / gn;
            double dy = lY / ln - gY / gn;
            if (Math.abs(dz) > 1.0e-6) {
                roll = Math.atan2(dy, Math.abs(dz));
            }
        }
        return new double[] {pitch, roll};
    }
}
