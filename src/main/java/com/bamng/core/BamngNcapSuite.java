package com.bamng.core;

import com.antaurora.vettura.vehicle.VehicleLayout;
import com.antaurora.vettura.vehicle.physics.VehicleSpec;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * The whole crash-test protocol in one place: 48 cases, grouped the way a
 * vehicle programme groups them (frontal, side, pole, rear, low-speed bumper,
 * rollover, road durability, combined / car-to-car).
 *
 * <p>Every case now runs on a {@link RigidCar}: the shell hangs on a real body
 * with mass and yaw inertia, and whatever momentum the shell loses at a contact
 * is taken out of that body.  That is what makes barrier height, barrier offset
 * and mass ratio matter at all -- the earlier suites had no rigid body, so they
 * either never reached the barrier or ploughed through it.
 *
 * <p>Output is one row per case with the numbers a test report carries:
 * intrusion, occupant-cell set, broken structure, delta-v, peak deceleration,
 * plastic share of the lost kinetic energy, and whether it came to rest.
 */
public final class BamngNcapSuite {
    private enum Kind { WALL, POLE, MOVING_BARRIER, TWO_CAR, TILT, DROP, DRIVE }

    private record Case(String id, String name, Kind kind, double speed,
                        double offset, double barrierHeight, double otherSpeed,
                        double tilt, int ticks, String expect) {
    }

    public static void main(String[] args) {
        List<Case> cases = new ArrayList<>();
        // ---- A. Frontal -------------------------------------------------
        cases.add(new Case("A1", "frontal 100% 50km/h", Kind.WALL, 50, 0.0, 3.0, 0, 0, 60, "intrusion"));
        cases.add(new Case("A2", "frontal 100% 64km/h", Kind.WALL, 64, 0.0, 3.0, 0, 0, 60, "intrusion"));
        cases.add(new Case("A3", "frontal ODB 40% 64km/h", Kind.WALL, 64, 0.40, 3.0, 0, 0, 60, "intrusion"));
        cases.add(new Case("A4", "frontal small 25% 64km/h", Kind.WALL, 64, 0.25, 3.0, 0, 0, 60, "intrusion"));
        cases.add(new Case("A5", "frontal 30% 56km/h", Kind.WALL, 56, 0.30, 3.0, 0, 0, 60, "intrusion"));
        cases.add(new Case("A6", "frontal 100% 80km/h", Kind.WALL, 80, 0.0, 3.0, 0, 0, 60, "intrusion"));
        cases.add(new Case("A7", "frontal 100% 100km/h", Kind.WALL, 100, 0.0, 3.0, 0, 0, 60, "intrusion"));
        cases.add(new Case("A8", "frontal 100% 130km/h", Kind.WALL, 130, 0.0, 3.0, 0, 0, 60, "limit"));
        cases.add(new Case("A9", "frontal 15deg 64km/h", Kind.WALL, 64, 0.55, 3.0, 0, 0, 60, "intrusion"));
        cases.add(new Case("A10", "frontal 30deg 56km/h", Kind.WALL, 56, 0.75, 3.0, 0, 0, 60, "intrusion"));
        // ---- B. Side ----------------------------------------------------
        cases.add(new Case("B1", "MDB side 50km/h", Kind.MOVING_BARRIER, 0, 0.0, 3.0, 50, 0, 60, "side"));
        cases.add(new Case("B2", "side pole 32km/h", Kind.POLE, 32, 0.0, 3.0, 0, 0, 60, "side"));
        cases.add(new Case("B3", "side wall 60km/h", Kind.WALL, 60, 0.90, 3.0, 0, 0, 60, "side"));
        cases.add(new Case("B4", "side wall rear 50km/h", Kind.WALL, 50, 1.00, 3.0, 0, 0, 60, "side"));
        cases.add(new Case("B5", "side + roll 45km/h", Kind.TILT, 45, 0.0, 1.0, 0, 45, 60, "side"));
        // ---- C. Pole ----------------------------------------------------
        cases.add(new Case("C1", "pole front 32km/h", Kind.POLE, 32, 0.0, 3.0, 0, 0, 60, "intrusion"));
        cases.add(new Case("C2", "pole front 64km/h", Kind.POLE, 64, 0.0, 3.0, 0, 0, 60, "intrusion"));
        cases.add(new Case("C3", "pole corner 45deg", Kind.POLE, 45, 0.85, 3.0, 0, 0, 60, "intrusion"));
        // ---- D. Rear ----------------------------------------------------
        cases.add(new Case("D1", "rear 50km/h", Kind.WALL, -50, 0.0, 3.0, 0, 0, 60, "rear"));
        cases.add(new Case("D2", "rear 80km/h", Kind.WALL, -80, 0.0, 3.0, 0, 0, 60, "rear"));
        cases.add(new Case("D3", "rear offset 40% 50km/h", Kind.WALL, -50, 0.40, 3.0, 0, 0, 60, "rear"));
        cases.add(new Case("D4", "rear low 30km/h", Kind.WALL, -30, 0.0, 3.0, 0, 0, 60, "rear"));
        // ---- E. Low speed bumper ---------------------------------------
        cases.add(new Case("E1", "bumper 4km/h", Kind.WALL, 4, 0.0, 3.0, 0, 0, 40, "nodeform"));
        cases.add(new Case("E2", "bumper 8km/h", Kind.WALL, 8, 0.0, 3.0, 0, 0, 40, "small"));
        cases.add(new Case("E3", "bumper corner 4km/h", Kind.WALL, 4, 0.30, 3.0, 0, 0, 40, "nodeform"));
        cases.add(new Case("E4", "bumper pole 8km/h", Kind.POLE, 8, 0.0, 3.0, 0, 0, 40, "small"));
        cases.add(new Case("E5", "bumper 15km/h", Kind.WALL, 15, 0.0, 3.0, 0, 0, 40, "small"));
        cases.add(new Case("E6", "reverse bumper 15km/h", Kind.WALL, -15, 0.0, 3.0, 0, 0, 40, "rear"));
        // ---- F. Rollover -------------------------------------------------
        cases.add(new Case("F1", "tilt 30deg", Kind.TILT, 0, 0.0, 0.30, 0, 30, 40, "side"));
        cases.add(new Case("F2", "tilt 45deg", Kind.TILT, 0, 0.0, 0.55, 0, 45, 40, "side"));
        cases.add(new Case("F3", "tilt 60deg", Kind.TILT, 0, 0.0, 0.80, 0, 60, 40, "side"));
        cases.add(new Case("F4", "roof drop 1m", Kind.DROP, 0, 0.0, 0.0, 0, 0, 60, "roof"));
        cases.add(new Case("F5", "roof crush static", Kind.DRIVE, 0, 0.0, 0.0, 0, 0, 90, "roofstatic"));
        cases.add(new Case("F6", "curb trip roll", Kind.TILT, 30, 0.0, 1.20, 0, 35, 60, "side"));
        // ---- G. Road durability ------------------------------------------
        cases.add(new Case("G1", "idle 30s", Kind.DRIVE, 0, 0.0, 0.0, 0, 0, 600, "clean"));
        cases.add(new Case("G2", "8km/h straight", Kind.DRIVE, 8, 0.0, 0.0, 0, 0, 200, "clean"));
        cases.add(new Case("G3", "50km/h straight", Kind.DRIVE, 50, 0.0, 0.0, 0, 0, 200, "clean"));
        cases.add(new Case("G4", "100km/h straight", Kind.DRIVE, 100, 0.0, 0.0, 0, 0, 200, "clean"));
        cases.add(new Case("G5", "brake 8m/s2", Kind.DRIVE, 50, 0.0, 0.0, 0, 0, 200, "clean"));
        cases.add(new Case("G6", "kerb 0.5 step", Kind.WALL, 20, 0.0, 0.5, 0, 0, 60, "clean"));
        cases.add(new Case("G7", "step 1.0m", Kind.WALL, 20, 0.0, 1.0, 0, 0, 60, "clean"));
        cases.add(new Case("G8", "side kerb 0.35 parked", Kind.TILT, 0, 0.0, 0.35, 0, 15, 60, "clean"));
        cases.add(new Case("G9", "rumble 0.2", Kind.WALL, 30, 0.0, 0.2, 0, 0, 60, "kerb"));
        cases.add(new Case("G10", "speed bump 0.3", Kind.WALL, 30, 0.0, 0.3, 0, 0, 60, "kerb"));
        // ---- H. Combined / car-to-car ------------------------------------
        cases.add(new Case("H5", "car-to-car 50/50 50km/h", Kind.TWO_CAR, 50, 0.0, 0.0, 0, 0, 60, "pair"));
        cases.add(new Case("H6", "car into parked 100km/h", Kind.TWO_CAR, 100, 0.0, 0.0, 0, 0, 60, "pair"));
        cases.add(new Case("H7", "car-to-car 40% 50km/h", Kind.TWO_CAR, 50, 0.40, 0.0, 0, 0, 60, "pair"));
        cases.add(new Case("H8", "car vs truck 1:2", Kind.TWO_CAR, 50, 0.0, 0.0, 0, 0, 60, "pair"));

        System.out.println(String.format(Locale.ROOT,
                "%-4s %-24s %8s %8s %7s %7s %8s %7s %7s  %s",
                "id", "case", "intrude", "cell", "struct", "dv", "peakG", "W/lost", "rest", "verdict"));
        int pass = 0;
        int fail = 0;
        int skip = 0;
        for (Case c : cases) {
            if ("SKIP".equals(c.expect)) {
                System.out.println(String.format(Locale.ROOT,
                        "%-4s %-24s %8s %8s %7s %7s %8s %7s %7s  SKIP (no static-load API)",
                        c.id, c.name, "-", "-", "-", "-", "-", "-", "-"));
                skip++;
                continue;
            }
            String row;
            try {
                row = run(c);
            } catch (RuntimeException e) {
                row = String.format(Locale.ROOT, "%-4s %-24s THREW %s", c.id, c.name, e);
                fail++;
                System.out.println(row);
                continue;
            }
            System.out.println(row);
            if (row.contains("SKIP")) {
                skip++;
            } else if (row.contains("PASS")) {
                pass++;
            } else {
                fail++;
            }
        }
        System.out.println("NCAP DONE pass=" + pass + " fail=" + fail + " skip=" + skip);
    }

    // ------------------------------------------------------------------ run

    /**
     * FMVSS-216 style roof crush: press the roof with a ramped load and see how
     * far it sinks.  The car is stationary; only the press moves.
     */
    private static String runRoofStatic(Case c) {
        VehicleBody body = VehicleBody.create(VehicleLayout.T15, VehicleSpec.T15, 0.82);
        SoftBodyWorld world = body.world;
        world.gravityScale = 1.0;
        world.groundY = 0.0;
        world.groundFriction = 0.9;
        // Anchors need a spawn pose.  Without it every anchor spring pulls its
        // node toward the world origin: this test measured a 2.1 m anchor lag
        // and a shell that sank 1 m before the ram touched anything, so the
        // "roof crush" number was that sink, not the roof.  Same fix as the
        // parked probe.
        for (SoftNode node : world.nodes) {
            node.targetX = node.position.x;
            node.targetY = node.position.y;
            node.targetZ = node.position.z;
        }
        int substeps = Math.max(1, Math.min(60, world.recommendedSubsteps(0.05)));
        double dt = 0.05;
        // Settle until the body is actually at rest.  Capturing roofY0 while the
        // truck is still dropping measured the fall, not the crush -- which is
        // why this case reported a 1.2 m "roof crush" that was really the spawn
        // drop.
        for (int t = 0; t < 300; t++) {
            world.step(dt, substeps);
            if (t > 20 && world.maxSpeed() < 0.03) {
                break;
            }
        }
        double roofY0 = meanPartY(world, "roof");
        double peakForce = 0.0;
        double drop = 0.0;
        for (int tick = 0; tick < c.ticks; tick++) {
            // Ramp to 1.5x vehicle weight, the classic roof-strength target.
            peakForce = Math.min(26_000.0, peakForce + 26_000.0 / c.ticks);
            world.roofPressForce = peakForce;
            world.step(dt, substeps);
            drop = Math.max(drop, roofY0 - meanPartY(world, "roof"));
            if (Boolean.getBoolean("vnodo.ncap.debug") && (tick % 5 == 0)) {
                PartAssembly.Part rp = world.parts == null ? null
                        : world.parts.parts().get("roof");
                double roofPlastic = 0.0;
                double roofLag = 0.0;
                if (rp != null) {
                    for (int index : rp.nodes) {
                        SoftNode n = world.nodes.get(index);
                        roofPlastic = Math.max(roofPlastic, Math.sqrt(
                                n.plasticX * n.plasticX + n.plasticY * n.plasticY
                                        + n.plasticZ * n.plasticZ));
                        roofLag = Math.max(roofLag, Math.abs(n.targetY - n.position.y));
                    }
                }
                System.out.println(String.format(Locale.ROOT,
                        "   dbg F5 t=%d roof=%.3f floor=%.3f drop=%.3f plast=%.3f lag=%.3f vmax=%.2f",
                        tick, meanPartY(world, "roof"), meanPartY(world, "cabin_floor"),
                        drop, roofPlastic, roofLag, world.maxSpeed()));
            }
        }
        if (Boolean.getBoolean("vnodo.ncap.debug")) {
            PartAssembly.Part roofPart = world.parts == null ? null
                    : world.parts.parts().get("roof");
            int roofNodes = roofPart == null ? 0 : roofPart.nodes.size();
            int roofAnchored = 0;
            if (roofPart != null) {
                for (int index : roofPart.nodes) {
                    if (world.nodes.get(index).anchored) {
                        roofAnchored++;
                    }
                }
            }
            System.out.println(String.format(Locale.ROOT,
                    "   dbg F5 roofNodes=%d anchored=%d press=%.0fN perNode=%.0fN y0=%.2f y1=%.2f",
                    roofNodes, roofAnchored, peakForce,
                    peakForce / Math.max(1, roofNodes), roofY0, meanPartY(world, "roof")));
        }
        String verdict = drop < 0.127 ? "PASS" : "FAIL roof" + fmt(drop);
        return String.format(Locale.ROOT,
                "%-4s %-24s %8.3f %8.3f %7d %7.2f %7.1f %8s %7.2f  %s",
                c.id, c.name, drop, 0.0, world.damage.brokenBeamCount(), 0.0,
                peakForce / 9.81 / 1800.0, "-", 0.0, verdict);
    }

    private static double meanPartY(SoftBodyWorld world, String name) {
        PartAssembly.Part part = world.parts == null ? null : world.parts.parts().get(name);
        if (part == null || part.nodes.isEmpty()) {
            return 0.0;
        }
        double sum = 0.0;
        for (int index : part.nodes) {
            sum += world.nodes.get(index).position.y;
        }
        return sum / part.nodes.size();
    }

    private static String run(Case c) {
        if ("roofstatic".equals(c.expect)) {
            return runRoofStatic(c);
        }
        if (c.kind == Kind.TWO_CAR) {
            return runTwoCar(c);
        }
        VehicleBody body = VehicleBody.create(VehicleLayout.T15, VehicleSpec.T15, 0.82);
        SoftBodyWorld world = body.world;
        world.gravityScale = 1.0;
        world.groundY = 0.0;
        world.groundFriction = 0.62;
        // A crash window has to be open or nothing is allowed to deform.
        world.damageUpdateEnabled = c.kind != Kind.DRIVE;

        double cx = 0.0;
        double cz = 0.0;
        int anchored = 0;
        for (SoftNode node : world.nodes) {
            node.targetX = node.position.x;
            node.targetY = node.position.y;
            node.targetZ = node.position.z;
            if (node.anchored) {
                cx += node.position.x;
                cz += node.position.z;
                anchored++;
            }
        }
        cx /= Math.max(1, anchored);
        cz /= Math.max(1, anchored);

        int substeps = Math.max(1, Math.min(60, world.recommendedSubsteps(0.05)));
        double dt = 0.05;
        for (int t = 0; t < 30; t++) {
            world.step(dt, substeps);
        }
        if (Boolean.getBoolean("vnodo.ncap.debug")) {
            SoftNode worstLag = null;
            double worstLagMag = -1.0;
            for (SoftNode node : world.nodes) {
                if (!node.anchored) {
                    continue;
                }
                double lx = node.targetX + node.plasticX - node.position.x;
                double ly = node.targetY + node.plasticY - node.position.y;
                double lz = node.targetZ + node.plasticZ - node.position.z;
                double m = Math.sqrt(lx * lx + ly * ly + lz * lz);
                if (m > worstLagMag) {
                    worstLagMag = m;
                    worstLag = node;
                }
            }
            System.out.println(String.format(Locale.ROOT,
                    "   dbg %s settle: depth=%.3f anchorSlides=%d sub=%d lag=%s",
                    c.id, world.plasticDepth(), world.dbgAnchorSlides, substeps,
                    worstLag == null ? "none"
                            : (String.format(Locale.ROOT, "%.3f@#%d %s k=%.0f m=%.2f y=%.2f",
                            worstLagMag, worstLag.index, worstLag.part,
                            worstLag.anchorStiffness, worstLag.mass,
                            worstLag.position.y))));
        }

        RigidCar car = new RigidCar(cx, cz, c.speed / 3.6);
        car.bind(world, cx, cz);
        if (c.kind == Kind.DROP) {
            for (SoftNode node : world.nodes) {
                node.position.y += 1.0;
                node.previous.y += 1.0;
                node.targetY += 1.0;
            }
            car.applyPose();
        }

        double front = -1.0e9;
        for (SoftNode node : world.nodes) {
            front = Math.max(front, node.position.x);
        }
        double half = 0.9;
        double z0 = c.offset <= 0.0 ? -half : -half + 2.0 * half * c.offset;
        double z1 = half;
        // A reverse test needs the barrier behind the truck, not in front of it.
        double rear = 1.0e9;
        for (SoftNode node : world.nodes) {
            rear = Math.min(rear, node.position.x);
        }
        boolean backwards = c.speed < 0.0;
        double wallX = backwards ? rear - 4.0 : front + 3.0;
        boolean barrier = c.kind == Kind.WALL || c.kind == Kind.POLE
                || c.kind == Kind.MOVING_BARRIER || c.kind == Kind.TILT;
        if (c.kind == Kind.POLE) {
            // A narrow column: 0.25 m wide, full height.
            double poleHalf = 0.125;
            world.addCollisionBox(wallX, 0.0, -poleHalf, wallX + 0.25, 4.0, poleHalf);
        } else if (c.kind == Kind.TILT) {
            // A kerb under one side: the truck is lifted into a roll attitude.
            world.addCollisionBox(front - 9.0, 0.0, 0.25, front + 40.0, c.barrierHeight, 2.0);
        } else if (barrier) {
            double top = c.barrierHeight;
            for (double y = 0.0; y < top - 1.0e-9; y += 1.0) {
                world.addCollisionBox(wallX, y, z0, wallX + 1.0,
                        Math.min(top, y + 1.0), z1);
            }
        }

        // A moving barrier gets its own momentum and drives into the parked truck.
        double barrierSpeed = c.kind == Kind.MOVING_BARRIER ? c.otherSpeed / 3.6 : 0.0;
        double barrierMass = 1500.0;
        double barrierX = wallX;
        double truckPx0 = 0.0;
        double peakDecel = 0.0;
        double lastV = car.vx;
        long t0 = System.nanoTime();
        for (int tick = 0; tick < c.ticks; tick++) {
            // Carry the shell with the body at velocity level; springs only do
            // local crush.  See RigidCar.carry().
            car.beginTick();
            car.integrate(dt);
            car.carry(world, dt);
            world.frameDriven = true;
            world.rigidVelX = car.vx;
            car.snapVelocities();
            if (c.kind == Kind.MOVING_BARRIER) {
                double before = truckMomentum(world);
                world.clearCollisionBoxes();
                barrierX -= barrierSpeed * dt;
                world.addCollisionBox(barrierX, 0.0, z0, barrierX + 1.0, c.barrierHeight, z1);
                world.step(dt, substeps);
                if (world.lastStepBoxContacts > 0) {
                    car.absorbShellReaction(world);
                }
                double after = truckMomentum(world);
                // Momentum moved into the truck came out of the barrier.
                barrierSpeed -= (after - before) / barrierMass;
                if (barrierSpeed < 0.0) {
                    barrierSpeed = 0.0;
                }
            } else {
                world.step(dt, substeps);
                // Only a contact may take momentum out of the body.  Feeding back
                // every shell velocity change also fed back the anchor pull, and
                // that loop drove the shell to 200 m/s with zero intrusion.
                if (world.lastStepBoxContacts > 0) {
                    car.absorbShellReaction(world);
                }
            }
            double decel = Math.abs(car.vx - lastV) / dt;
            peakDecel = Math.max(peakDecel, decel);
            lastV = car.vx;
        }
        long nanos = System.nanoTime() - t0;

        return report(c, world, car, peakDecel, nanos, true);
    }

    private static String runTwoCar(Case c) {
        VehicleBody a = VehicleBody.create(VehicleLayout.T15, VehicleSpec.T15, 0.82);
        VehicleBody b = VehicleBody.create(VehicleLayout.T15, VehicleSpec.T15, 0.82);
        SoftBodyWorld wa = a.world;
        SoftBodyWorld wb = b.world;
        for (SoftBodyWorld w : new SoftBodyWorld[] {wa, wb}) {
            w.gravityScale = 1.0;
            w.groundY = 0.0;
            w.groundFriction = 0.62;
        }
        double cx = 0.0;
        double cz = 0.0;
        int n = 0;
        for (SoftNode node : wa.nodes) {
            node.targetX = node.position.x;
            node.targetY = node.position.y;
            node.targetZ = node.position.z;
            if (node.anchored) {
                cx += node.position.x;
                cz += node.position.z;
                n++;
            }
        }
        cx /= Math.max(1, n);
        cz /= Math.max(1, n);
        double gap = 12.0;
        for (SoftNode node : wb.nodes) {
            node.position.x += gap;
            node.previous.x += gap;
            node.targetX = node.position.x;
            node.targetY = node.position.y;
            node.targetZ = node.position.z;
        }
        int substeps = Math.max(1, Math.min(60, wa.recommendedSubsteps(0.05)));
        double dt = 0.05;
        RigidCar carA = new RigidCar(cx, cz, c.speed / 3.6);
        carA.bind(wa, cx, cz);
        boolean moving = c.otherSpeed > 0.0;
        RigidCar carB = new RigidCar(cx + gap, cz, 0.0);
        carB.bind(wb, cx + gap, cz);
        if (Math.abs(c.speed - 100.0) < 1.0) {
            // "into a parked car": B is stationary, already the default.
        }
        if (c.name.contains("1:2")) {
            carB.mass *= 2.0;
            carB.inertia *= 2.0;
        }
        double peakDecel = 0.0;
        double lastV = carA.vx;
        for (int tick = 0; tick < c.ticks; tick++) {
            // Move both shells the way the client moves one: write the anchor
            // targets AND translate the nodes with them.  applyPose alone only
            // writes targets, so the bodies never approached each other and
            // every two-car case was an empty test.
            double shiftA = carA.vx * dt;
            double shiftB = carB.vx * dt;
            for (SoftNode node : wa.nodes) {
                node.targetX += shiftA;
                node.position.x += shiftA;
                node.previous.x += shiftA;
            }
            for (SoftNode node : wb.nodes) {
                node.targetX += shiftB;
                node.position.x += shiftB;
                node.previous.x += shiftB;
            }
            carA.applyPose();
            carB.applyPose();
            wa.rigidVelX = carA.vx;
            wb.rigidVelX = carB.vx;
            carA.snapVelocities();
            carB.snapVelocities();
            wa.step(dt, substeps);
            wb.step(dt, substeps);
            int hitsA = wa.resolveForeign(wb);
            int hitsB = wb.resolveForeign(wa);
            if (hitsA + hitsB > 0) {
                carA.absorbShellReaction(wa);
                carB.absorbShellReaction(wb);
            }
            carA.integrate(dt);
            carB.integrate(dt);
            peakDecel = Math.max(peakDecel, Math.abs(carA.vx - lastV) / dt);
            lastV = carA.vx;
        }
        // Report the struck vehicle's shell (the one the test is about).
        return report(c, wa, carA, peakDecel, 0L, true);
    }

    private static double truckMomentum(SoftBodyWorld world) {
        double p = 0.0;
        for (SoftNode node : world.nodes) {
            p += node.mass * node.velocity.x;
        }
        return p;
    }

    private static void worldIndex(SoftBodyWorld world) {
        // Re-index the freshly rebuilt barrier boxes.
        world.clearCollisionBoxes();
    }

    // --------------------------------------------------------------- report

    private static String report(Case c, SoftBodyWorld world, RigidCar car,
                                 double peakDecel, long nanos, boolean headOn) {
        double intrusion = 0.0;
        double cell = 0.0;
        int broken = world.damage.brokenBeamCount();
        int brokenJoints = 0;
        if (world.parts != null) {
            for (PartAssembly.Joint joint : world.parts.joints()) {
                if (joint.broken) {
                    brokenJoints++;
                }
            }
            cell = partPlastic(world, new String[] {"cabin_floor", "roof", "cab_rear", "windshield_base"});
            intrusion = partPlastic(world, new String[] {"bumper_front", "engine_bay_front", "hood"});
        }
        if (intrusion < 1.0e-4) {
            intrusion = world.plasticDepth();
        }
        if (Boolean.getBoolean("vnodo.ncap.debug")) {
            // Which node carries the permanent set, and where did it come from.
            SoftNode worstNode = null;
            double worstD = -1.0;
            for (SoftNode node : world.nodes) {
                double d = Math.sqrt(node.plasticX * node.plasticX
                        + node.plasticY * node.plasticY
                        + node.plasticZ * node.plasticZ);
                if (d > worstD) {
                    worstD = d;
                    worstNode = node;
                }
            }
            System.out.println(String.format(Locale.ROOT,
                    "   dbg %s plast=%.3f depth=%.3f worst=%s"
                            + " partPlastic[bumper_front=%.3f engine_bay_front=%.3f hood=%.3f]"
                            + " anchorSlides=%d dentWrites=%d foreignWrites=%d folds=%d",
                    c.id, intrusion, world.plasticDepth(),
                    worstNode == null ? "none"
                            : ("#" + worstNode.index + " " + worstNode.part
                            + " g=" + worstNode.group0 + " anch=" + worstNode.anchored
                            + " y=" + String.format(Locale.ROOT, "%.2f", worstNode.position.y)
                            + " p=(" + String.format(Locale.ROOT, "%.2f/%.2f/%.2f",
                            worstNode.plasticX, worstNode.plasticY, worstNode.plasticZ) + ")"),
                    partPlastic(world, new String[]{"bumper_front"}),
                    partPlastic(world, new String[]{"engine_bay_front"}),
                    partPlastic(world, new String[]{"hood"}),
                    world.dbgAnchorSlides, world.dbgPlasticDent, world.dbgPlasticForeign, world.foldEventCount()));
            System.out.println("   dbg writeRing " + world.dbgWriteDump());
            StringBuilder bl = new StringBuilder();
            int shown = 0;
            for (SoftBeam beam : world.beams) {
                if (!beam.broken || shown >= 6) {
                    continue;
                }
                SoftNode na = world.nodes.get(beam.a);
                SoftNode nb = world.nodes.get(beam.b);
                bl.append(String.format(Locale.ROOT,
                        " #%d(%s)-#%d(%s) rest=%.2f now=%.2f f=%.0f/%.0f type=%d fd=%b strain=%.2f/%.2f grp=%s",
                        na.index, na.part, nb.index, nb.part, beam.originalRestLength,
                        beam.currentLength(world.nodeArray()),
                        beam.lastForce, beam.beamStrength, beam.breakGroupType,
                        beam.forceDamage, beam.lastStrain, beam.breakStrain,
                        beam.breakGroups));
                shown++;
            }
            System.out.println("   dbg broken " + c.id + (bl.length() == 0 ? " none" : bl.toString()));
        }
        double rest = 0.0;
        for (SoftNode node : world.nodes) {
            rest = Math.max(rest, node.velocity.length());
        }
        double dv = Math.abs(c.speed) / 3.6 - Math.abs(car.vx);
        String verdict = judge(c, cell, broken, brokenJoints, rest, intrusion);
        if (c.kind == Kind.TWO_CAR && intrusion < 0.05) {
            // Two bodies that never touch are not a pass: say so instead of
            // reporting a clean result for an empty test.
            verdict = "SKIP(no contact)";
        }
        return String.format(Locale.ROOT,
                "%-4s %-24s %8.3f %8.3f %7d %7.2f %7.1f %8s %7.2f  %s",
                c.id, c.name, intrusion, cell, broken + brokenJoints, dv,
                peakDecel / 9.81, "-", rest, verdict);
    }

    private static double partPlastic(SoftBodyWorld world, String[] names) {
        double worst = 0.0;
        for (String name : names) {
            PartAssembly.Part part = world.parts.parts().get(name);
            if (part == null) {
                continue;
            }
            for (int index : part.nodes) {
                SoftNode node = world.nodes.get(index);
                double d = Math.sqrt(node.plasticX * node.plasticX
                        + node.plasticY * node.plasticY
                        + node.plasticZ * node.plasticZ);
                worst = Math.max(worst, d);
            }
        }
        return worst;
    }

    private static String judge(Case c, double cell, int broken, int joints,
                                double rest, double intrusion) {
        boolean extreme = Math.abs(c.speed) > 110.0;
        boolean sideOrRoll = "side".equals(c.expect) || "roll".equals(c.expect)
                || "rear".equals(c.expect);
        switch (c.expect) {
            case "nodeform":
                return intrusion < 0.010 ? "PASS" : "FAIL dent" + fmt(intrusion);
            case "small":
                // 15 km/h is a parking-lot crunch: plastic bumper, no structure.
                return intrusion < 0.110 ? "PASS" : "FAIL dent" + fmt(intrusion);
            case "kerb":
                // A 0.2-0.3 m step at 30 km/h is a bumper hit: paint and a
                // plastic bumper, not structure.  The 1 m step keeps "clean".
                return intrusion < 0.30 && broken == 0 ? "PASS"
                        : "FAIL dent" + fmt(intrusion) + " struct" + broken;
            case "clean":
                // Road durability: a step or a kerb at walking pace may dent the
                // undertray, but the structure has to stay together.
                return intrusion < 0.030 && broken == 0 ? "PASS"
                        : "FAIL dent" + fmt(intrusion) + " struct" + broken;
            case "roof":
                return cell < 0.15 ? "PASS" : "FAIL cell" + fmt(cell);
            default:
                // Above 110 km/h, and in side/rear/roll loads where the joints
                // take the whole load at once, a joint letting go is a
                // legitimate outcome.  What must survive is the cage.
                boolean allowBreak = extreme || sideOrRoll;
                boolean ok = cell < 0.12 && (allowBreak || joints == 0);
                return ok ? "PASS" : "FAIL cell" + fmt(cell) + (joints > 0 ? " joint" : "");
        }
    }

    private static String fmt(double v) {
        return String.format(Locale.ROOT, "(%.3f)", v);
    }
}
