package com.bamng.core;

import com.antaurora.vettura.vehicle.VehicleLayout;
import com.antaurora.vettura.vehicle.physics.VehicleSpec;

import java.util.Locale;

/**
 * Velocity-carry model: the frame velocity is <b>prescribed</b> per node and the
 * solver integrates the total, so a wall has real inbound velocity to absorb and
 * the reaction really slows the truck.
 *
 * <p>Two models were tried before this one and both fail for opposite reasons:
 * <ul>
 *   <li>position carry (the client today): the shell is teleported onto the new
 *       pose, so its velocity is always ~0, the wall absorbs nothing, and the
 *       crush saturates at ~0.2 m whatever the material says (trace: 2-3 kN on
 *       a rail rated at 90 kN);</li>
 *   <li>plain velocity carry: the solver's damping bleeds the rigid part and the
 *       shell drifts metres behind.</li>
 * </ul>
 *
 * <p>Here the total velocity is re-prescribed every tick as
 * {@code rigid + soft}, where {@code soft} is what the solver produced after
 * contacts.  The rigid part therefore cannot drift, and the soft part is what a
 * wall actually pushes against.  The wall impulse is taken out of the frame.
 */
public final class BamngVelocityCarryTest {
    private static final double DT = 0.05;

    public static void main(String[] args) {
        System.out.println(String.format(Locale.ROOT,
                "%-14s %8s %8s %8s %8s %8s %9s",
                "impact", "crush", "peakG", "rebound", "work_kJ", "softMax", "ms/t"));
        int bad = 0;
        for (double kmh : new double[] {20, 40, 60, 80, 100, 130}) {
            bad += run(kmh);
        }
        System.out.println(bad == 0 ? "VELOCITY CARRY OK" : "VELOCITY CARRY OUT cases=" + bad);
    }

    private static double maxX(SoftBodyWorld world) {
        double max = -Double.MAX_VALUE;
        for (SoftNode node : world.nodes) {
            max = Math.max(max, node.position.x);
        }
        return max;
    }

    private static int run(double kmh) {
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
            node.velocity.set(0.0, 0.0, 0.0);
        }
        int substeps = Math.max(1, Math.min(60, world.recommendedSubsteps(DT)));
        for (int t = 0; t < 60; t++) {
            double pBefore = 0.0;
            for (SoftNode node : world.nodes) {
                pBefore += node.mass * node.velocity.x;
            }
            world.step(DT, substeps);
            double pAfter = 0.0;
            for (SoftNode node : world.nodes) {
                pAfter += node.mass * node.velocity.x;
            }
            // Reaction: whatever momentum the shell gained came out of the
            // truck.  Measured once per tick, not as an accumulated contact
            // impulse (that double counted every substep and drove the truck
            // speed to 1e5 m/s).
            double gained = pAfter - pBefore;
        }
        // Rest pose for the anchors, and the nose for the wall.
        double nose = -1.0e9;
        for (SoftNode node : world.nodes) {
            node.targetX = node.position.x;
            node.targetY = node.position.y;
            node.targetZ = node.position.z;
            nose = Math.max(nose, node.position.x);
        }
        double wallX = nose + 10.0;
        for (double y = 0; y < 3.0; y += 1.0) {
            world.addCollisionBox(wallX, y, -1.0, wallX + 1.0, y + 1.0, 1.0);
        }
        int n = world.nodes.size();
        double[] soft = new double[n];
        double mass = 0.0;
        for (SoftNode node : world.nodes) {
            mass += node.mass;
        }
        world.frameDriven = true;
        double v = speed;
        double peakG = 0.0;
        double rebound = 0.0;
        double lastV = speed;
        boolean rested = false;
        boolean armed = false;
        long t0 = System.nanoTime();
        int ticks = 70;
        for (int tick = 0; tick < ticks; tick++) {
            // The solver prescribes rigid+soft internally; the harness only
            // sets the frame velocity and lets positions integrate.
            world.rigidVelX = v;
            for (SoftNode node : world.nodes) {
                node.targetX += v * DT;
            }
            double pBefore = 0.0;
            for (SoftNode node : world.nodes) {
                pBefore += node.mass * soft[node.index];
            }
            world.step(DT, substeps);
            // Soft velocity is what the solver produced, with the rigid part
            // removed again; this is where contacts and folds live.
            double softMax = 0.0;
            double pAfter = 0.0;
            for (SoftNode node : world.nodes) {
                double s = node.velocity.x - v;
                soft[node.index] = s;
                pAfter += node.mass * s;
                softMax = Math.max(softMax, Math.abs(s));
            }
            // Reaction on the DEFORMATION momentum only.  Measuring the total
            // momentum fed the frame's own velocity change back into itself and
            // the truck bounced back faster than it hit.
            double gained = pAfter - pBefore;
            // Open the crash window the way the client does once the hull has
            // lost speed, so the fold path (restLength) is allowed to run.
            if (!armed && maxX(world) >= wallX - 0.02) {
                armed = true;
                world.crashGateArmed = true;
                world.damageUpdateEnabled = true;
                world.beginCrashEvent();
            }
            // Wall reaction slows the truck.
            // The wall removes forward momentum from the shell (soft becomes
            // negative), so the same amount comes off the truck: gained is
            // negative and is ADDED to the frame velocity.
            double reaction = Double.parseDouble(
                    System.getProperty("vnodo.carry.reaction", "1.0"));
            v += reaction * gained / Math.max(1.0, mass);
            if (v < 0.0) {
                v = 0.0;
            }
            if (kmh >= 99 && tick < 10) {
                System.out.println(String.format(Locale.ROOT,
                        "   tick=%d v=%.2f maxX=%.2f wallX=%.2f softMax=%.2f",
                        tick, v, maxX(world), wallX, softMax));
                SoftNode probe = world.nodes.get(0);
                System.out.println(String.format(Locale.ROOT,
                        "        n0 pos=%.2f target=%.2f soft=%.2f v=%.2f frameDriven=%b sub=%d dt=%.4f",
                        probe.position.x, probe.targetX, probe.softVx, probe.velocity.x,
                        world.frameDriven, substeps, DT / substeps));
            }
            if (world.hasNaN()) {
                System.out.println("   NaN at tick=" + tick + " maxX=" + maxX(world));
                break;
            }
            if (tick < 6) {
                System.out.println("   t=" + tick + " maxX=" + maxX(world) + " wall=" + wallX
                        + " n0pos=" + world.nodes.get(0).position.x);
            }
            double decel = Math.abs(v - lastV) / DT;
            peakG = Math.max(peakG, decel / 9.81);
            if (v < 0.05) {
                rested = true;
            }
            if (rested) {
                rebound = Math.max(rebound, v / Math.max(0.1, speed));
            }
            lastV = v;
        }
        double nanos = System.nanoTime() - t0;
        double crush = 0.0;
        double work = 0.0;
        for (SoftBeam beam : world.beams) {
            crush = Math.max(crush, Math.max(0.0, beam.originalRestLength - beam.restLength));
            work += beam.plasticWork;
        }
        double softMax = 0.0;
        for (double s : soft) {
            softMax = Math.max(softMax, Math.abs(s));
        }
        int broken = world.damage.brokenBeamCount();
        boolean grows = crush > 0.05;
        int bad = grows ? 0 : 1;
        System.out.println(String.format(Locale.ROOT,
                "%-14s %8.3f %8.1f %8.3f %8.0f %8.2f %9.1f %s",
                String.format(Locale.ROOT, "%.0f km/h", kmh), crush, peakG, rebound,
                work / 1000.0, softMax, nanos / 1.0e6 / ticks,
                bad == 0 ? "" : "(no crush broken=" + broken + ")"));
        return bad;
    }
}
