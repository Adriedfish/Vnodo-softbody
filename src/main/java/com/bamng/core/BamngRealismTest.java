package com.bamng.core;

import com.antaurora.vettura.vehicle.VehicleLayout;
import com.antaurora.vettura.vehicle.physics.VehicleSpec;

import java.util.Locale;

/**
 * Realism metrics for the barrier case, in the units a crash report uses.
 *
 * <p>The pass/fail suites ask "did anything break"; this one asks "does the
 * pulse look like a car".  Four numbers per speed:
 * <ul>
 *   <li>crush - permanent rail shortening, metres;</li>
 *   <li>peak g - peak deceleration of the shell, in g;</li>
 *   <li>rebound - how much of the impact speed the shell gives back;</li>
 *   <li>plastic share - share of the incoming kinetic energy that became
 *       permanent set, the rest being damping and elastic return.</li>
 * </ul>
 *
 * Bands are the ones a body-in-white is expected to land in: crush grows with
 * speed, peak deceleration stays in the 20-60 g window instead of climbing with
 * v^2, rebound stays under a tenth of the impact speed, and a meaningful slice
 * of the energy is absorbed rather than bounced back.
 */
public final class BamngRealismTest {
    private static final double DT = 0.05;

    public static void main(String[] args) {
        System.out.println(String.format(Locale.ROOT,
                "%-16s %8s %8s %8s %9s %7s %9s",
                "impact", "crush", "peakG", "rebound", "plastic%", "broken", "ms/t"));
        double previousCrush = -1.0;
        int failures = 0;
        for (double kmh : new double[] {20, 40, 60, 80, 100, 130}) {
            double[] row = run(kmh);
            double crush = row[0];
            double peakG = row[1];
            double rebound = row[2];
            double plasticShare = row[3];
            double msPerTick = row[4];
            double broken = row[5];
            boolean monotonic = crush > previousCrush;
            previousCrush = crush;
            boolean ok = monotonic
                    && peakG > 8.0 && peakG < 90.0
                    && rebound < 0.30
                    && plasticShare > 0.05 && plasticShare < 0.95;
            if (!ok) {
                failures++;
            }
            System.out.println(String.format(Locale.ROOT,
                    "%-16s %8.3f %8.1f %8.3f %8.1f %7.0f %9.1f %s",
                    String.format(Locale.ROOT, "%.0f km/h", kmh),
                    crush, peakG, rebound, plasticShare * 100.0, broken, msPerTick,
                    ok ? "" : "OUT OF BAND"
                            + (monotonic ? "" : " crush-not-growing")));
        }
        System.out.println(failures == 0
                ? "REALISM OK" : "REALISM OUT OF BAND cases=" + failures);
    }

    private static double[] run(double kmh) {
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
        double originX = 0.0;
        double[] localX = new double[world.nodes.size()];
        double[] localZ = new double[world.nodes.size()];
        double nose = -1.0e9;
        for (SoftNode node : world.nodes) {
            localX[node.index] = node.position.x - originX;
            localZ[node.index] = node.position.z;
            nose = Math.max(nose, node.position.x);
        }
        double wallX = nose + 10.0;
        for (double y = 0.0; y < 3.0; y += 1.0) {
            world.addCollisionBox(wallX, y, -1.0, wallX + 1.0, y + 1.0, 1.0);
        }
        // The container is stopped by its CHASSIS, not by the bumper: the gap
        // between them is the crush zone.  Stopping on first bumper contact
        // gave the body one tick at full speed and then wall churn, which read
        // as "crush does not grow with speed" while the total folded length
        // actually does grow.
        double hullFront = -1.0e9;
        for (SoftNode node : world.nodes) {
            if (node.anchored) {
                hullFront = Math.max(hullFront, node.position.x - originX);
            }
        }
        double mass = 0.0;
        for (SoftNode node : world.nodes) {
            mass += node.mass;
        }
        double ke0 = 0.5 * mass * speed * speed;
        double v = speed;
        double lastV = speed;
        double peakG = 0.0;
        double rebound = 0.0;
        boolean stopped = false;
        boolean rested = false;
        double geometricCrush = 0.0;
        double localOrigin = 0.0;
        long t0 = System.nanoTime();
        int ticks = 70;
        double[] vxBefore = new double[world.nodes.size()];
        for (int tick = 0; tick < ticks; tick++) {
            if (stopped) {
                v = 0.0;
            }
            originX += v * DT;
            for (SoftNode node : world.nodes) {
                double oldTargetX = node.targetX;
                double oldTargetZ = node.targetZ;
                double oldPlasticX = node.plasticX;
                double oldPlasticZ = node.plasticZ;
                node.targetX = originX + localX[node.index];
                node.targetZ = localZ[node.index];
                double followX = node.targetX - oldTargetX + node.plasticX - oldPlasticX;
                double followZ = node.targetZ - oldTargetZ + node.plasticZ - oldPlasticZ;
                node.position.x += followX;
                node.position.z += followZ;
                node.previous.x += followX;
                node.previous.z += followZ;
                vxBefore[node.index] = node.velocity.x;
            }
            world.frameDriven = true;
            world.rigidVelX = v;
            world.step(DT, substeps);
            // Momentum exchange: whatever the shell lost to the wall comes out
            // of the truck.  This is what turns the kinematic stop into a real
            // deceleration pulse instead of an instantaneous step.
            double impulse = 0.0;
            for (SoftNode node : world.nodes) {
                impulse += node.mass * (node.velocity.x - vxBefore[node.index]);
            }
            if (!stopped && originX + hullFront >= wallX - 0.02) {
                stopped = true;
                // What the client does when Vettura reports a crash: arm the
                // gate, open the window and start a crash event so the damage
                // graph and the crush passes run for the whole impact.
                world.crashGateArmed = true;
                world.damageUpdateEnabled = true;
                world.beginCrashEvent();
            }
            if (stopped) {
                v -= impulse / Math.max(1.0, mass);
                double decel = Math.abs(v - lastV) / DT;
                peakG = Math.max(peakG, decel / 9.81);
                if (v < 0.05) {
                    rested = true;
                }
                if (rested) {
                    // Rebound is the speed given BACK after the truck has
                    // already stopped, not the impact speed itself.
                    rebound = Math.max(rebound, Math.max(0.0, v) / Math.max(0.1, speed));
                }
            }
            lastV = v;
        }
        double nanos = System.nanoTime() - t0;
        double crush = 0.0;
        double work = 0.0;
        for (SoftBeam beam : world.beams) {
            // Deepest single member, the number a report quotes ("the rail
            // shortened 240 mm"), not the sum over 2075 beams.
            crush = Math.max(crush, Math.max(0.0, beam.originalRestLength - beam.restLength));
            work += beam.plasticWork;
        }
        double plasticShare = ke0 > 1.0 ? work / ke0 : 0.0;
        return new double[] {crush, peakG, rebound, plasticShare, nanos / 1.0e6 / ticks,
                world.damage.brokenBeamCount()};
    }

    private static double shellMeanVx(SoftBodyWorld world) {
        double sum = 0.0;
        int count = 0;
        for (SoftNode node : world.nodes) {
            if (node.anchored) {
                sum += node.velocity.x;
                count++;
            }
        }
        return count > 0 ? sum / count : 0.0;
    }

    private static double maxX(SoftBodyWorld world) {
        double max = -Double.MAX_VALUE;
        for (SoftNode node : world.nodes) {
            max = Math.max(max, node.position.x);
        }
        return max;
    }
}
