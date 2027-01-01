package com.bamng.core.v2;

import com.bamng.core.VehicleBody;
import com.antaurora.vettura.vehicle.VehicleLayout;
import com.antaurora.vettura.vehicle.physics.VehicleSpec;

import java.util.Locale;

/**
 * Crash regression on the flat-array kernel, under Minecraft conditions
 * (20 tps, gravity, ground at y=0, one-metre block barriers).
 *
 * <p>Iteration target, in order: the barrier has to matter.  A half-slab, a
 * one-block wall, a two-block wall and a four-block wall must not produce the
 * same car; a 25%, 50% and 75% offset must not produce the same car; moving the
 * barrier out of reach must produce no damage at all.  Only after those hold is
 * the shape worth tuning.
 */
public final class Crash2 {
    private record Case(String name, double speed, double offset, double height, double gap) {
    }

    public static void main(String[] args) {
        Case[] cases = {
                new Case("no barrier", 13.89, 0.0, 3.0, 200.0),
                new Case("frontal 10", 2.78, 0.0, 3.0, 3.0),
                new Case("frontal 25", 6.94, 0.0, 3.0, 3.0),
                new Case("frontal 50", 13.89, 0.0, 3.0, 3.0),
                new Case("frontal 100", 27.78, 0.0, 3.0, 3.0),
                new Case("offset 25% 50", 13.89, 0.25, 3.0, 3.0),
                new Case("offset 50% 50", 13.89, 0.50, 3.0, 3.0),
                new Case("offset 75% 50", 13.89, 0.75, 3.0, 3.0),
                new Case("kerb 0.5 50", 13.89, 0.0, 0.5, 3.0),
                new Case("wall 1 50", 13.89, 0.0, 1.0, 3.0),
                new Case("wall 2 50", 13.89, 0.0, 2.0, 3.0),
                new Case("wall 4 50", 13.89, 0.0, 4.0, 3.0),
        };
        System.out.println(String.format(Locale.ROOT,
                "%-18s %8s %8s %8s %8s %8s %7s",
                "scenario", "plastic", "frontRail", "broken", "maxPen", "jitter", "ms/t"));
        for (Case c : cases) {
            System.out.println(run(c));
        }
        System.out.println("CRASH2 DONE");
    }

    private static String run(Case c) {
        VehicleBody vehicle = VehicleBody.create(VehicleLayout.T15, VehicleSpec.T15, 0.82);
        double anchorK = 2500.0;
        FromVettura flat = FromVettura.convert(vehicle, anchorK);
        BeamArray body = flat.body;

        if (System.getProperty("v2.dump") != null) {
            double minK = 1e18, maxK = 0, minM = 1e18, maxM = 0;
            int anchored = 0;
            int tyreCount = 0;
            for (int i = 0; i < body.nodeCount; i++) { if (body.tyre[i]) tyreCount++; }
            for (int i = 0; i < body.beamTally; i++) {
                minK = Math.min(minK, body.spring[i]);
                maxK = Math.max(maxK, body.spring[i]);
            }
            for (int i = 0; i < body.nodeCount; i++) {
                minM = Math.min(minM, body.mass[i]);
                maxM = Math.max(maxM, body.mass[i]);
                if (body.anchorK[i] > 0) anchored++;
            }
            System.out.printf("  [dump] tyre=%d beams=%d spring=[%.0f,%.0f] mass=[%.2f,%.2f] anchored=%d/%d deform0=%.0f strength0=%.0f%n",
                    tyreCount, body.beamTally, minK, maxK, minM, maxM, anchored, body.nodeCount,
                    body.yieldPos[0], body.strength[0]);
        }
        BlockContacts contacts = new BlockContacts();
        // Substep count from the lattice's own stiffness, not a fixed 40.
        // A quarter of the CFL step: the settle numbers only stopped exploding at
        // ~200 substeps, and this is where that comes from rather than a magic 40.
        int substeps = (int) Math.ceil(0.05 / (0.25 * body.stableStep(1.0)));
        substeps = Math.max(8, Math.min(400, substeps));
        String sub = System.getProperty("v2.substeps");
        if (sub != null) { substeps = Integer.parseInt(sub); }
        double dt = 0.05 / substeps;
        if (System.getProperty("v2.dump") != null) { System.out.println("  [dump] substeps=" + substeps); }

        String only = System.getProperty("v2.only");
        String bad = "";
        // Baseline rest lengths, so the report compares against the truck as
        // delivered instead of against the authored precompression.
        double[] rest0 = new double[body.beamTally];
        System.arraycopy(body.restLength, 0, rest0, 0, body.beamTally);
        // Settle on the ground first.
        for (int t = 0; t < 20; t++) {
            for (int s = 0; s < substeps; s++) {
                body.clearForces();
                body.solveBeams(dt);
                body.integrate(dt, -9.81, -100.0, 0.0);
                contacts.resolve(body, 0.02, 0.45, 0.03, 0.0, true, 0.0, dt);
            }
        }

        if (System.getProperty("v2.dump") != null) {
            double mf = 0, me = 0, mv = 0;
            for (int i = 0; i < body.beamTally; i++) {
                mf = Math.max(mf, Math.abs(body.lastForce[i]));
                int na = body.a[i], nb = body.b[i];
                double dx = body.x[nb] - body.x[na], dy = body.y[nb] - body.y[na], dz = body.z[nb] - body.z[na];
                me = Math.max(me, Math.abs(Math.sqrt(dx*dx+dy*dy+dz*dz) - body.restLength[i]));
            }
            for (int i = 0; i < body.nodeCount; i++) {
                mv = Math.max(mv, Math.sqrt(body.vx[i]*body.vx[i] + body.vy[i]*body.vy[i] + body.vz[i]*body.vz[i]));
            }
            int sh = 0;
            for (int i = 0; i < body.beamTally; i++) { if (rest0[i] - body.restLength[i] > 0.004) sh++; }
            System.out.printf("  [settle] maxForce=%.0f maxExt=%.4f maxV=%.3f shortened=%d yieldAt=%.0f%n", mf, me, mv, sh, body.yieldPos[0]);
        }
        // Barrier: blocks stacked to the requested height.  Building whole
        // layers from y=0 made a half slab, a one-block wall and a four-block
        // wall identical, because the nose always met layer zero first.
        double wallX = flat.frontX + c.gap;
        double half = 0.9;
        double z0 = c.offset <= 0.0 ? -half : -half + 2.0 * half * c.offset;
        for (double y = 0.0; y < c.height - 1.0e-9; y += 1.0) {
            contacts.addBox(wallX, y, z0, wallX + 1.0,
                    Math.min(c.height, y + 1.0), half);
        }
        contacts.buildGrid();

        // Drive.  No anchor rescaling: x1000 turned a 200 rad/s mount into a
        // 6300 rad/s one, which the substep cannot resolve and which blew up on
        // drive tick 14 in every case, barrier or not.
        for (int i = 0; i < body.nodeCount; i++) {
            body.vx[i] = c.speed;
        }
        int started = 0;
        double peakPenetration = 0.0;
        // The frame carries its own momentum: a barrier slows the truck by
        // slowing the shell, and the frame follows the shell.  Advancing the
        // targets at a constant speed forever meant the wall could never win --
        // the truck drove into it, deformed, and kept going at 14 m/s.
        double frameVx = c.speed;
        long t0 = System.nanoTime();
        for (int tick = 0; tick < 40; tick++) {
            body.armed = false;
            for (int i = 0; i < body.nodeCount; i++) {
                if (body.anchorK[i] > 0.0) {
                    body.tx[i] += frameVx * 0.05;
                }
            }
            for (int s = 0; s < substeps; s++) {
                body.clearForces();
                body.solveBeams(dt);
                body.integrate(dt, -9.81, -100.0, 0.55);
                // The ground does not disappear while driving; with groundPlane=false the
                // truck fell through the floor and every node ended in free fall,
                // which read as 55 m/s of "jitter".
                contacts.resolve(body, 0.02, 0.55, 0.03, 0.0, true, frameVx, dt);
            }
            double p = 0.0;
            double m = 0.0;
            for (int i = 0; i < body.nodeCount; i++) {
                p += body.mass[i] * body.vx[i];
                m += body.mass[i];
            }
            frameVx = m > 0.0 ? Math.max(0.0, p / m) : 0.0;
            if (frameVx < 0.3) {
                frameVx = 0.0;
            }
            if (System.getProperty("v2.dump") != null && tick < 4) {
                double mv = 0; for (int i = 0; i < body.nodeCount; i++) mv = Math.max(mv, Math.abs(body.vx[i]));
                double mx = -1e9; for (int i = 0; i < body.nodeCount; i++) mx = Math.max(mx, body.x[i]);
                System.out.printf("    tick=%d frameVx=%.2f maxVx=%.2f frontX=%.2f hits=%d%n", tick, frameVx, mv, mx, contacts.lastContacts);
            }
            peakPenetration = Math.max(peakPenetration, contacts.lastDepth);
            if (bad.isEmpty() && !finite(body)) { bad = "drive tick " + tick; }
        }
        // Settle with the truck stopped, so the residual speed is a property of
        // the car and not of whatever it was still rolling at.
        for (int tick = 0; tick < 20; tick++) {
            for (int s = 0; s < substeps; s++) {
                body.clearForces();
                body.solveBeams(dt);
                body.integrate(dt, -9.81, -100.0, 0.55);
                contacts.resolve(body, 0.02, 0.55, 0.03, 0.0, true, 0.0, dt);
            }
        }
        long nanos = System.nanoTime() - t0;
        if (System.getProperty("v2.dump") != null) {
            double mx = -1e9; for (int i = 0; i < body.nodeCount; i++) mx = Math.max(mx, body.x[i]);
            System.out.printf("  [end] frontX=%.2f wallX=%.2f frameVx=%.2f substeps=%d%n", mx, wallX, frameVx, substeps);
        }

        if (!bad.isEmpty()) { System.out.println("  [nan] " + c.name + " first at " + bad); }
        int broken = 0;
        double frontRail = 0.0;
        int shortened = 0;
        for (int i = 0; i < body.beamTally; i++) {
            if (body.broken[i]) {
                broken++;
            }
            double delta = rest0[i] - body.restLength[i];
            if (delta > 0.004) {
                shortened++;
                if (flat.frontNodes.contains(body.a[i]) || flat.frontNodes.contains(body.b[i])) {
                    frontRail = Math.max(frontRail, delta);
                }
            }
        }
        double plastic = 0.0;
        for (int i = 0; i < body.nodeCount; i++) {
            double d = Math.sqrt(body.plasticX[i] * body.plasticX[i]
                    + body.plasticY[i] * body.plasticY[i]
                    + body.plasticZ[i] * body.plasticZ[i]);
            plastic = Math.max(plastic, d);
        }
        double jitter = 0.0;
        int worstNode = -1;
        for (int i = 0; i < body.nodeCount; i++) {
            double v = Math.sqrt(body.vx[i] * body.vx[i]
                    + body.vy[i] * body.vy[i] + body.vz[i] * body.vz[i]);
            if (v > jitter) {
                jitter = v;
                worstNode = i;
            }
        }
        if (worstNode >= 0 && System.getProperty("v2.dump") != null) {
            String part = flat.partOf.getOrDefault(worstNode, "?");
            System.out.printf(Locale.ROOT,
                    "  [worst] %s node=%d part=%s v=%.1f pos=(%.2f,%.2f,%.2f) tyre=%b anchor=%.0f%n",
                    c.name, worstNode, part, jitter, body.x[worstNode], body.y[worstNode],
                    body.z[worstNode], body.tyre[worstNode], body.anchorK[worstNode]);
        }
        return String.format(Locale.ROOT,
                "%-18s %8.3f %8.3f %4d/%-3d %8.3f %8.3f %7.1f",
                c.name, plastic, frontRail, shortened, broken, peakPenetration,
                jitter, nanos / 1.0e6 / 40.0);
    }

    /** Any non-finite node position or velocity: the simulation has blown up. */
    private static boolean finite(BeamArray body) {
        for (int i = 0; i < body.nodeCount; i++) {
            if (!Double.isFinite(body.x[i]) || !Double.isFinite(body.y[i])
                    || !Double.isFinite(body.z[i]) || !Double.isFinite(body.vx[i])
                    || !Double.isFinite(body.vy[i]) || !Double.isFinite(body.vz[i])) {
                return false;
            }
        }
        return true;
    }
}
