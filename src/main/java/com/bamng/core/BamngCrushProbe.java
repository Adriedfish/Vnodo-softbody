package com.bamng.core;

import com.antaurora.vettura.vehicle.VehicleLayout;
import com.antaurora.vettura.vehicle.physics.VehicleSpec;

import java.util.Locale;

/**
 * Where does the crush resistance come from?
 *
 * <p>The realism table says the shell stops at about 0.2 m of permanent set at
 * every speed, so something is holding the front rigid once it touches a wall.
 * This probe runs the same barrier at two speeds and prints, per region, how much
 * the members shortened, how many yielded, how many broke, and how far the front
 * anchors are lagging.  Whatever number does NOT grow between the two runs is
 * the limiter.
 */
public final class BamngCrushProbe {
    private static final double DT = 0.05;

    public static void main(String[] args) {
        System.out.println(String.format(Locale.ROOT,
                "%-10s %8s %8s %8s %8s %8s %8s",
                "impact", "maxShort", "sumFront", "yielded", "broken", "anchorLag", "contactN"));
        for (double kmh : new double[] {40, 100}) {
            report(kmh);
        }
    }

    private static void report(double kmh) {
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
        double[] localX = new double[world.nodes.size()];
        double nose = -1.0e9;
        for (SoftNode node : world.nodes) {
            localX[node.index] = node.position.x;
            nose = Math.max(nose, node.position.x);
        }
        double wallX = nose + 10.0;
        for (double y = 0.0; y < 3.0; y += 1.0) {
            world.addCollisionBox(wallX, y, -1.0, wallX + 1.0, y + 1.0, 1.0);
        }
        double pose = 0.0;
        double v = speed;
        boolean stopped = false;
        double anchorLag = 0.0;
        double deepest = 0.0;
        for (int tick = 0; tick < 70; tick++) {
            if (stopped) {
                v = 0.0;
            }
            pose += v * DT;
            for (SoftNode node : world.nodes) {
                double oldTargetX = node.targetX;
                double oldPlasticX = node.plasticX;
                node.targetX = pose + localX[node.index];
                double followX = node.targetX - oldTargetX + node.plasticX - oldPlasticX;
                node.position.x += followX;
                node.previous.x += followX;
            }
            world.frameDriven = true;
            world.rigidVelX = v;
            world.step(DT, substeps);
            if (!stopped && maxX(world) >= wallX - 0.02) {
                stopped = true;
                world.crashGateArmed = true;
                world.damageUpdateEnabled = true;
            }
            if (stopped) {
                double lagSum = 0.0;
                int lagCount = 0;
                for (SoftNode node : world.nodes) {
                    if (node.anchored && node.position.x > 1.0) {
                        lagSum += Math.abs(node.position.x - node.targetX - node.plasticX);
                        lagCount++;
                    }
                }
                anchorLag = Math.max(anchorLag, lagCount > 0 ? lagSum / lagCount : 0.0);
                deepest = Math.max(deepest, wallX - maxX(world));
            }
        }
        double sumFront = 0.0;
        double maxShort = 0.0;
        String deepestPart = "?";
        double nodePlasticSum = 0.0;
        for (SoftNode n : world.nodes) {
            nodePlasticSum += Math.sqrt(n.plasticX * n.plasticX + n.plasticY * n.plasticY
                    + n.plasticZ * n.plasticZ);
        }
        int yielded = 0;
        int broken = 0;
        for (SoftBeam beam : world.beams) {
            double shorten = Math.max(0.0, beam.originalRestLength - beam.restLength);
            if (shorten > maxShort) {
                maxShort = shorten;
                deepestPart = beam.a >= 0 ? world.nodes.get(beam.a).partName : "?";
            }
            if (beam.yieldCount > 0) {
                yielded++;
            }
            if (beam.broken) {
                broken++;
            }
            String part = beam.a >= 0 ? world.nodes.get(beam.a).partName : null;
            if (part != null && (part.startsWith("front") || part.startsWith("bumper"))) {
                sumFront += shorten;
            }
        }
        System.out.println(String.format(Locale.ROOT,
                "%-10s %8.3f %8.3f %8d %8d %8.3f %8d",
                String.format(Locale.ROOT, "%.0f km/h", kmh),
                maxShort, sumFront, yielded, broken, anchorLag, world.lastStepBoxContacts));
        System.out.println("           deepest member part=" + deepestPart
                + " nodePlasticSum=" + String.format(Locale.ROOT, "%.3f", nodePlasticSum)
                + " plasticWork=" + String.format(Locale.ROOT, "%.0f", plasticWork(world)));
    }

    private static double plasticWork(SoftBodyWorld world) {
        double work = 0.0;
        for (SoftBeam beam : world.beams) {
            work += beam.plasticWork;
        }
        return work;
    }

    private static double maxX(SoftBodyWorld world) {
        double max = -Double.MAX_VALUE;
        for (SoftNode node : world.nodes) {
            max = Math.max(max, node.position.x);
        }
        return max;
    }
}
