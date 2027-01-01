package com.bamng.core;

import com.antaurora.vettura.vehicle.VehicleLayout;
import com.antaurora.vettura.vehicle.physics.VehicleSpec;

import java.util.Locale;

/**
 * Collision realism matrix, one process, no window, no GPU.
 *
 * <p>The visual check needs a client; the numbers do not.  Every scenario here
 * is the same code path the client runs ({@link SoftBodyWorld#step} with a real
 * collision box, real plastic flow, real beam failure and the real part graph),
 * driven from a fixed loop instead of from a keyboard.  That is what makes it
 * possible to find "the crush looks wrong" bugs on a machine that cannot open
 * two Minecraft windows at once: one row per scenario, printed side by side.
 *
 * <p>Rows are described by what the player perceives:
 * <ul>
 *   <li>{@code crush}   - how far the nose went in (m). Should grow with speed.</li>
 *   <li>{@code plastic} - permanent dent depth (m). Should be 0 at parking speed.</li>
 *   <li>{@code short}   - beams that lost length, and the worst one (m).</li>
 *   <li>{@code broken}  - beams and part joints that let go.</li>
 *   <li>{@code dv}      - body speed still left after the hit (m/s). A truck that
 *       loses 28 m/s in one tick is a wall, not a crash.</li>
 *   <li>{@code rebound} - how far the nose springs back past the crushed plane.</li>
 *   <li>{@code jitter}  - worst node speed after 20 settle ticks. Should be ~0.</li>
 *   <li>{@code nan}     - non-finite positions. Any number here is a bug.</li>
 * </ul>
 */
public final class BamngScenarioMatrix {
    /** One scenario: speed, where the wall face sits, and how long to run. */
    private record Case(String name, double speed, double wallX, double wallZ0,
                        double wallZ1, int ticks) {
    }

    public static void main(String[] args) {
        Case[] cases = {
                // speed = approach velocity along +X; wallX = wall face.
                new Case("100km/h 正面", 27.78, 3.30, -3.0, 3.0, 40),
                new Case("50km/h 正面", 13.89, 3.30, -3.0, 3.0, 40),
                new Case("25km/h 正面", 6.94, 3.30, -3.0, 3.0, 40),
                new Case("100km/h 25%偏置", 27.78, 3.30, 0.45, 3.0, 40),
                new Case("100km/h 50%偏置", 27.78, 3.30, -0.45, 3.0, 40),
                new Case("20km/h 贴墙挤压", 0.30, 3.30, -3.0, 3.0, 60),
        };

        // Wall extents can be forced from the command line so the same build can
        // answer "is the wall's Z range actually used?" without a recompile:
        //   -Dvnodo.matrix.z0=2.6 -Dvnodo.matrix.z1=2.7
        String z0 = System.getProperty("vnodo.matrix.z0");
        String z1 = System.getProperty("vnodo.matrix.z1");
        String wallX = System.getProperty("vnodo.matrix.wallx");
        if (z0 != null || z1 != null || wallX != null) {
            for (int i = 0; i < cases.length; i++) {
                Case c = cases[i];
                cases[i] = new Case(c.name, c.speed,
                        wallX == null ? c.wallX : Double.parseDouble(wallX),
                        z0 == null ? c.wallZ0 : Double.parseDouble(z0),
                        z1 == null ? c.wallZ1 : Double.parseDouble(z1),
                        c.ticks);
            }
        }

        // Run a single scenario: -Dvnodo.matrix.only=50
        String only = System.getProperty("vnodo.matrix.only");
        if (only != null && !only.isEmpty()) {
            java.util.List<Case> pick = new java.util.ArrayList<>();
            for (Case c : cases) {
                if (c.name.contains(only)) {
                    pick.add(c);
                }
            }
            cases = pick.toArray(new Case[0]);
        }

        System.out.println(String.format(Locale.ROOT,
                "%-18s %7s %7s %8s %7s %7s %9s %7s %7s %6s %7s %8s %6s",
                "scenario", "rail", "plastic", "short/max", "beam", "joint",
                "dv", "rebound", "jitter", "nan", "ms/tick", "dKE_kJ", "W/lost"));
        int failures = 0;
        for (Case c : cases) {
            String row;
            try {
                row = run(c);
            } catch (RuntimeException e) {
                row = String.format(Locale.ROOT, "%-18s THREW %s", c.name, e);
                failures++;
            }
            System.out.println(row);
        }
        System.out.println(failures == 0
                ? "MATRIX DONE (rows are data, read them; assertions are per-case)"
                : "MATRIX FAILED cases=" + failures);
    }

    private static String run(Case c) {
        VehicleBody body = VehicleBody.create(VehicleLayout.T15, VehicleSpec.T15, 0.82);
        SoftBodyWorld world = body.world;
        // No ground, no gravity: the barrier is the only thing in the world, so
        // the row is comparable between speeds instead of mixing in suspension
        // travel and road friction.
        world.gravityScale = 0.0;
        world.groundY = -100.0;

        double frontRest = -1.0e9;
        for (SoftNode node : world.nodes) {
            node.localX = node.position.x;
            node.localY = node.position.y - body.baseY;
            node.localZ = node.position.z;
            node.targetX = node.position.x;
            node.targetY = node.position.y;
            node.targetZ = node.position.z;
            // The whole truck travels, frame included.  Giving the velocity
            // only to the free nodes and leaving the anchors at their spawn
            // positions simulated a frame bolted to the ground with a shell
            // fired into it, and crushed the truck with no obstacle present.
            node.velocity.set(c.speed, 0.0, 0.0);
            frontRest = Math.max(frontRest, node.rest.x);        }
        world.addCollisionBox(c.wallX, 0.0, c.wallZ0, c.wallX + 0.60, 3.2, c.wallZ1);
        world.damageUpdateEnabled = true;
        world.crashGateArmed = true;

        // Use what the lattice actually asks for.  The floor of 48 overrode the
        // stability answer upward, so a parked truck paid for 48-60 substeps
        // when its stiffest beam needed fewer: that alone was ~1.2x the frame
        // cost for no benefit.
        int substeps = Math.max(1, Math.min(60, world.recommendedSubsteps(0.05)));
        double mass = 0.0;
        for (SoftNode node : world.nodes) {
            mass += node.mass;
        }
        double vBefore = meanVelocity(world, 0);
        double originBefore = anchoredCentreX(world);
        double frontBefore = noseReach(world, originBefore);

        // The truck is a 1.8 t rigid body carrying the shell, not a treadmill
        // moving anchor targets at constant speed.
        BamngCrashFrame frame = new BamngCrashFrame(c.speed);
        SoftNode[] simNodes = world.nodeArray();
        BamngCrashLedger ledger = new BamngCrashLedger();
        ledger.begin(world, frame.mass, frame.vx);
        long t0 = System.nanoTime();
        for (int i = 0; i < c.ticks; i++) {
            frame.advance(world, 0.05);
            world.step(0.05, substeps);
            frame.followShell(simNodes);
        }
        long simNanos = System.nanoTime() - t0;
        ledger.end(world, frame.mass, frame.vx);
        double msPerTick = simNanos / 1.0e6 / c.ticks;
        // Slam gate: a hit is over when the wall contact has been resolved, so
        // stop the approach and let it settle.  Rebound is measured here.
        double frontHit = noseReach(world, anchoredCentreX(world));
        double vAfterHit = meanVelocity(world, 0);
        for (SoftNode node : world.nodes) {
            node.velocity.scale(0.0);
        }
        for (int i = 0; i < 20; i++) {
            world.step(0.05, substeps);
        }
        double frontSettled = noseReach(world, anchoredCentreX(world));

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
        int nan = 0;
        for (SoftNode node : world.nodes) {
            double v = node.velocity.length();
            if (Double.isFinite(v)) {
                jitter = Math.max(jitter, v);
            } else {
                nan++;
            }
            if (!Double.isFinite(node.position.x) || !Double.isFinite(node.position.y)
                    || !Double.isFinite(node.position.z)) {
                nan++;
            }
        }
        double crush = frontBefore - frontSettled;
        // Crush as material, not as a bounding box.  The nose/ bbox reading
        // flipped sign whenever the frame recoiled relative to the shell, which
        // is why 50 km/h reported crush 0.000 next to 50 shortened beams.  The
        // front rails cannot lie: their rest length only shrinks when the
        // structure actually took a set.
        double frontRail = 0.0;
        double frontRailSum = 0.0;
        java.util.Set<Integer> frontNodes = frontNodeIndices(world);
        if (!frontNodes.isEmpty()) {
            for (SoftBeam beam : world.beams) {
                // A crush includes the cross-part members (engine bay to hood,
                // bay to windshield base).  Requiring both ends inside one part
                // reported 45 mm of crush on a hit that shortened 247 beams:
                // the rails that fold are the ones that leave the part.
                if (!frontNodes.contains(beam.a) && !frontNodes.contains(beam.b)) {
                    continue;
                }
                double delta = beam.originalRestLength - beam.restLength;
                if (delta > 0.0) {
                    frontRail = Math.max(frontRail, delta);
                    frontRailSum += delta;
                }
            }
        }
        double rebound = frontSettled - frontHit;
        double dv = vBefore - vAfterHit;
        if (Boolean.getBoolean("vnodo.matrix.debug")) {
            System.out.println(String.format(Locale.ROOT,
                    "  [dbg] %s nose %.3f -> %.3f (settled %.3f) origin %.3f -> %.3f",
                    c.name, frontBefore, frontHit, frontSettled,
                    originBefore, anchoredCentreX(world)));
        }

        String row = String.format(Locale.ROOT,
                "%-18s %7.3f %7.3f %4d/%-5.3f %7d %7d %9.2f %7.3f %7.3f %6d %7.1f %8.1f %6.2f",
                c.name, frontRail, world.plasticDepth(),
                shortened, maxShorten, world.damage.brokenBeamCount(), brokenJoints,
                dv, rebound, jitter, nan, msPerTick,
                -ledger.lostKinetic() / 1000.0, ledger.plasticShare());

        // The realism rules that hold for every row, independent of tuning.
        // Reported, not thrown: one bad scenario must not hide the other rows.
        StringBuilder verdict = new StringBuilder();
        if (nan > 0) {
            verdict.append(" NAN");
        }
        if (jitter > 0.05) {
            verdict.append(String.format(Locale.ROOT, " NOSETTLE(%.2fm/s)", jitter));
        }
        if (c.speed > 5.0 && frontRail < 0.02) {
            verdict.append(" NOCRUSH");
        }
        if (c.speed < 1.0 && world.plasticDepth() > 0.005) {
            verdict.append(String.format(Locale.ROOT, " PARKINGDENT(%.3f)", world.plasticDepth()));
        }
        if (c.speed > 20.0 && dv < 0.5 * c.speed) {
            verdict.append(String.format(Locale.ROOT, " LOWDV(%.1f/%.1f)", dv, c.speed));
        }
        return verdict.length() == 0 ? row + "  OK" : row + "  FAIL:" + verdict;
    }

    private static double meanVelocity(SoftBodyWorld world, int axis) {
        double sum = 0.0;
        double mass = 0.0;
        for (SoftNode node : world.nodes) {
            sum += node.mass * (axis == 0 ? node.velocity.x
                    : axis == 1 ? node.velocity.y : node.velocity.z);
            mass += node.mass;
        }
        return mass > 1.0e-9 ? sum / mass : 0.0;
    }

    /**
     * How far forward the crumple structure still reaches, in the body frame.
     * Measured on the front parts (bumper, engine bay) instead of "the furthest
     * node": a single hood node that springs outward sets the max and hides the
     * crush, which is why earlier rows read crush=0.000 next to plastic=0.060.
     */
    private static double noseReach(SoftBodyWorld world, double originX) {
        if (world.parts == null) {
            return maxX(world) - originX;
        }
        double reach = -1.0e9;
        for (String name : new String[] {"bumper_front", "engine_bay_front"}) {
            PartAssembly.Part part = world.parts.parts().get(name);
            if (part == null || part.nodes.isEmpty()) {
                continue;
            }
            part.refresh(world.nodeArray());
            reach = Math.max(reach, part.maxX - originX);
        }
        return reach < -1.0e8 ? maxX(world) - originX : reach;
    }

    /** Node indices that belong to the crush structure (bumper + engine bay). */
    private static java.util.Set<Integer> frontNodeIndices(SoftBodyWorld world) {
        java.util.Set<Integer> out = new java.util.HashSet<>();
        if (world.parts == null) {
            return out;
        }
        for (String name : new String[] {"bumper_front", "engine_bay_front"}) {
            PartAssembly.Part part = world.parts.parts().get(name);
            if (part != null) {
                out.addAll(part.nodes);
            }
        }
        return out;
    }

    private static double maxX(SoftBodyWorld world) {
        double max = -1.0e9;
        for (SoftNode node : world.nodes) {
            max = Math.max(max, node.position.x);
        }
        return max;
    }

    /**
     * Body frame reference.  Measuring the nose against world X makes every
     * crash look like zero crush, because the whole truck keeps flying: the
     * first version of this matrix reported crush=0.000 for a 100 km/h hit for
     * exactly that reason.  The frame/cab nodes are the part of the shell that
     * stays with the vehicle, so their mean X is the body origin.
     */
    private static double anchoredCentreX(SoftBodyWorld world) {
        double sum = 0.0;
        int count = 0;
        for (SoftNode node : world.nodes) {
            if (!node.anchored) {
                continue;
            }
            sum += node.position.x;
            count++;
        }
        if (count == 0) {
            return 0.0;
        }
        return sum / count;
    }
}
