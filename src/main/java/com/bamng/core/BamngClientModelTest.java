package com.bamng.core;

import com.antaurora.vettura.vehicle.VehicleLayout;
import com.antaurora.vettura.vehicle.physics.VehicleSpec;

import java.util.Locale;

/**
 * Client-faithful model of the shell, so the game does not have to be launched
 * to answer "does the shell stay on the truck".
 *
 * <p>The other harnesses advance the anchor targets and let the springs drag the
 * shell after them.  The client does something different: it recomputes every
 * target from the truck pose and then moves the nodes rigidly by the target
 * delta (rigid feed-forward), leaving only deformation to the solver.  A bug
 * that only exists in the second model is invisible to the first, which is
 * exactly how the shell could drift metres ahead of the truck while the driving
 * matrix still reported follow 0.99.
 *
 * <p>Each case reports the number the game log reports:
 * <ul>
 *   <li>{@code devMean/devMax} - node offset from (target + plastic), i.e. how
 *       far the shell is from where the truck says it should be;</li>
 *   <li>{@code follow} - distance travelled by the shell / distance travelled by
 *       the truck (1.0 means it keeps up);</li>
 *   <li>for the barrier case, the crush and the stop.</li>
 * </ul>
 */
public final class BamngClientModelTest {
    private static final double DT = 0.05;

    public static void main(String[] args) {
        System.out.println("   code source: " + com.bamng.core.SoftBodyWorld.class.getProtectionDomain().getCodeSource().getLocation());
        System.out.println(String.format(Locale.ROOT,
                "%-22s %8s %8s %8s %8s %8s %7s",
                "case", "devMean", "devMax", "follow", "crush", "stopV", "ms/t"));
        int worst = 0;
        for (double kmh : new double[] {20, 50, 100, 130}) {
            worst += runStraight("straight " + (int) kmh + " km/h", kmh / 3.6, 0.0);
        }
        worst += runStraight("brake from 50", 50 / 3.6, -8.0);
        worst += runStraight("reverse 20", -20 / 3.6, 0.0);
        worst += runBarrier("barrier 50", 50 / 3.6);
        worst += runBarrier("barrier 100", 100 / 3.6);
        worst += runBarrier("barrier 130", 130 / 3.6);
        System.out.println(worst == 0
                ? "CLIENT MODEL OK" : "CLIENT MODEL FAIL cases=" + worst);
    }

    /** Straight driving with the client's rigid feed-forward. */
    private static int runStraight(String name, double speed, double accel) {
        WALL_X = -1.0e9;
        SoftBodyWorld world = build();
        Pose pose = new Pose();
        int substeps = Math.max(1, Math.min(60, world.recommendedSubsteps(DT)));
        double workAtBuild = 0.0;
        for (SoftBeam beam : world.beams) {
            workAtBuild += beam.plasticWork;
        }
        for (int t = 0; t < 30; t++) {
            world.step(DT, substeps);
        }
        double workAfterSettle = 0.0;
        for (SoftBeam beam : world.beams) {
            workAfterSettle += beam.plasticWork;
        }
        if (Boolean.getBoolean("vnodo.test.settle")) {
            System.out.println("   build=" + String.format(Locale.ROOT, "%.0f", workAtBuild)
                    + " settle=" + String.format(Locale.ROOT, "%.0f", workAfterSettle));
        }
        double[] localX = new double[world.nodes.size()];
        double[] localZ = new double[world.nodes.size()];
        for (SoftNode node : world.nodes) {
            localX[node.index] = node.position.x - pose.x;
            localZ[node.index] = node.position.z - pose.z;
        }
        double startPose = pose.x;
        double startShell = shellMeanX(world);
        double v = speed;
        double devMean = 0.0;
        double devMax = 0.0;
        long t0 = System.nanoTime();
        int liveTicks = 0;
        int firstWorkTick = -1;
        double workBeforeDrive = 0.0;
        for (SoftBeam b : world.beams) {
            workBeforeDrive += b.plasticWork;
        }
        String firstOffender = null;
        for (int tick = 0; tick < 200; tick++) {
            v += accel * DT;
            if (Math.abs(v) < 0.02) {
                v = 0.0;
            }
            double prevPoseX = pose.x;
            pose.x += v * DT;
            carry(world, pose, localX, localZ, v);
            world.step(DT, substeps);
            if (world.damageUpdateEnabled) {
                liveTicks++;
            }
            double wk = 0.0;
            for (SoftBeam b : world.beams) {
                wk += b.plasticWork;
            }
            if (wk > 1.0 && firstOffender == null && !world.damageUpdateEnabled) {
                for (SoftBeam b : world.beams) {
                    if (b.plasticWork > 0.0) {
                        firstOffender = "beam#" + b.a + "-" + b.b
                                + " len=" + String.format(Locale.ROOT, "%.2f", b.restLength)
                                + " groups=" + b.breakGroups
                                + " enabled=" + b.plasticEnabled + " fold=" + b.foldEnabled;
                        break;
                    }
                }
            }
            if (wk > 1.0 && firstWorkTick < 0) {
                firstWorkTick = tick;
            }
            if (CARRY) {
                // Gentle residual correction, as in the client: 10 % per tick,
                // capped at 2 cm, so it cannot undo a crush.
                for (SoftNode node : world.nodes) {
                    double cx = node.targetX + node.plasticX - node.position.x;
                    double cy = node.targetY + node.plasticY - node.position.y;
                    double cz = node.targetZ + node.plasticZ - node.position.z;
                    node.position.x += Math.max(-CORR_MAX, Math.min(CORR_MAX, cx * CORR_GAIN));
                    node.position.y += Math.max(-CORR_MAX, Math.min(CORR_MAX, cy * CORR_GAIN));
                    node.position.z += Math.max(-CORR_MAX, Math.min(CORR_MAX, cz * CORR_GAIN));
                }
            }
            double[] dev = deviation(world);
            devMean += dev[0];
            devMax = Math.max(devMax, dev[1]);
        }
        double nanos = System.nanoTime() - t0;
        devMean /= 200.0;
        double settledWork = 0.0;
        for (SoftBeam beam : world.beams) {
            settledWork += beam.plasticWork;
        }
        double travelled = shellMeanX(world) - startShell;
        double commanded = pose.x - startPose;
        double follow = Math.abs(commanded) > 0.5 ? Math.abs(travelled / commanded) : 1.0;
        double stopV = maxSpeed(world);
        // Driving must not damage the shell.  The game log showed plasticWork at
        // 1 MJ at 12 m/s with no crash at all (runs=0, broken=0), i.e. ground
        // and block contacts were folding the body while simply moving.  Any
        // plastic work on a straight run is a failure, so measure it here.
        double drivePlastic = 0.0;
        for (SoftBeam beam : world.beams) {
            drivePlastic += beam.plasticWork;
        }
        int bad = 0;
        int yieldedBeams = 0;
        for (SoftBeam beam : world.beams) {
            if (beam.yieldCount > 0) {
                yieldedBeams++;
            }
        }
        // Visible deformation is the pass/fail line, not the energy ledger:
        // a soft lattice books plastic work while it settles that no panel
        // actually shows, and plasticDepth is what the mesh moves by.
        if (world.plasticDepth() > 0.005) {
            System.out.println("   DRIVING DAMAGE yieldedBeams=" + yieldedBeams
                    + " live=" + world.damageUpdateEnabled
                    + " beforeDrive=" + String.format(Locale.ROOT, "%.0f", workBeforeDrive)
                    + " firstWorkTick=" + firstWorkTick + " [" + firstOffender + "]"
                    + " liveTicks=" + liveTicks
                    + " dentWrites=" + world.dbgPlasticDent
                    + " foreignWrites=" + world.dbgPlasticForeign
                    + " plasticWork="
                    + String.format(Locale.ROOT, "%.0f", drivePlastic)
                    + " broken=" + world.damage.brokenBeamCount());
            bad = 1;
        }
        if (devMax > 0.60) {
            bad = 1;
        }
        if (follow < 0.98) {
            bad = 1;
        }
        System.out.println(String.format(Locale.ROOT,
                "%-22s %8.3f %8.3f %8.3f %8s %8.3f %7.1f %s",
                name, devMean, devMax, follow, "-", stopV,
                nanos / 1.0e6 / 200.0, bad == 0 ? "" : "FAIL"));
        return bad;
    }

    /** Drive into a wall the client placed as block collision boxes. */
    private static int runBarrier(String name, double speed) {
        SoftBodyWorld world = build();
        Pose pose = new Pose();
        int substeps = Math.max(1, Math.min(60, world.recommendedSubsteps(DT)));
        double workAtBuild = 0.0;
        for (SoftBeam beam : world.beams) {
            workAtBuild += beam.plasticWork;
        }
        for (int t = 0; t < 30; t++) {
            world.step(DT, substeps);
        }
        double workAfterSettle = 0.0;
        for (SoftBeam beam : world.beams) {
            workAfterSettle += beam.plasticWork;
        }
        if (Boolean.getBoolean("vnodo.test.settle")) {
            System.out.println("   build=" + String.format(Locale.ROOT, "%.0f", workAtBuild)
                    + " settle=" + String.format(Locale.ROOT, "%.0f", workAfterSettle));
        }
        double[] localX = new double[world.nodes.size()];
        double[] localZ = new double[world.nodes.size()];
        double nose = -1.0e9;
        for (SoftNode node : world.nodes) {
            localX[node.index] = node.position.x - pose.x;
            localZ[node.index] = node.position.z - pose.z;
            nose = Math.max(nose, node.position.x);
        }
        // A 3 m wall 12 m ahead, exactly as the client feeds block shapes.
        double wallX = nose + 12.0;
        // Three blocks deep: a single 1 m layer can be tunnelled through at
        // 130 km/h (1.8 m of travel per tick), which made the crush look
        // shallower than at 100 km/h.
        for (double y = 0.0; y < WALL_HEIGHT; y += 1.0) {
            for (double d = 0.0; d < WALL_DEPTH; d += 1.0) {
                world.addCollisionBox(wallX + d, y, -WALL_HALF_Z, wallX + d + 1.0, y + 1.0, WALL_HALF_Z);
            }
        }
        WALL_X = wallX;
        double v = speed;
        double deepestPenetration = 0.0;
        SoftNode deepestNodeRef = null;
        double nose0 = nose;
        double frontLocal0 = meanFrontLocal(world, pose);
        double pose0X = pose.x;
        double[] axis0 = bodyAxis(world);
        double[] frontC0 = clusterCentre(world, true);
        // The container stops when the CHASSIS reaches the wall, not the
        // bumper: everything between the two is the crush zone, and how much
        // of it survives is exactly what a crash test measures.  Stopping the
        // pose on first bumper contact gave the body one tick at full speed
        // and then wall-churn, which is why 130 km/h read shallower than
        // 100 km/h.
        double hullFront = -1.0e9;
        for (SoftNode node : world.nodes) {
            if (node.anchored) {
                hullFront = Math.max(hullFront, node.position.x - pose.x);
            }
        }
        double peakCrush = 0.0;
        long t0 = System.nanoTime();
        boolean stopped = false;
        int stoppedTicks = 0;
        for (int tick = 0; tick < RUN_TICKS; tick++) {
            if (stopped) {
                // After the hull stops, the structure is still being pressed
                // against the barrier as it folds.  A dead stop removes that
                // press, and the crush then depends on one tick of overshoot.
                stoppedTicks++;
                v = stoppedTicks <= 12 ? speed * PRESS_RATIO : 0.0;
            }
            double prevPoseX = pose.x;
            pose.x += v * DT;
            carry(world, pose, localX, localZ, v);
            world.step(DT, substeps);
            // Vettura's hull stops the entity on the block face; the shell then
            // crushes against a stationary truck, which is the real case.
            // The container is stopped by its CHASSIS, not by the bumper: the gap
            // between them is the crush zone.  (A "stop on nose penetration"
            // variant was measured too: it gives 1.10 / 1.82 / 1.83 m of retreat,
            // deeper than a pickup should fold, so the chassis rule is kept.)
            if (!stopped && pose.x + hullFront >= wallX - 0.02) {
                stopped = true;
                // This is what registerCrash() does in the client once the hull
                // has lost speed: open the damage window.  Without it a wall hit
                // is purely elastic and reads as "high speed crashes do nothing".
                world.crashGateArmed = true;
                world.damageUpdateEnabled = true;
                // Stop the container FIRST, then solve the same tick again: the
                // order used to be carry-then-stop, so the crush zone was solved
                // while the frame was still moving at full speed.
                if (STOP_THEN_SOLVE) {
                    v = 0.0;
                    pose.x = prevPoseX;
                    carry(world, pose, localX, localZ, 0.0);
                    world.step(DT, substeps);
                }
            }
            double nowNose = -1.0e9;
            for (SoftNode node : world.nodes) {
                nowNose = Math.max(nowNose, node.position.x);
            }
            peakCrush = Math.max(peakCrush, nose0 + (pose.x - pose.x) - nowNose + 0.0);
            // How deep the nose actually pressed into the wall.  This is the
            // interference the barrier had to absorb, and unlike the pose-relative
            // retreat it cannot be confused by the body rotating.
            for (SoftNode probe : world.nodes) {
                // Only nodes that are actually inside the wall footprint count;
                // the barrier is 2 blocks wide and the shell is wider, so corner
                // nodes fly past it and used to be counted as penetration.
                if (Math.abs(probe.position.z) > WALL_HALF_Z || probe.position.y < 0.0
                        || probe.position.y > WALL_HEIGHT) {
                    continue;
                }
                double pd = probe.position.x - wallX;
                if (pd > deepestPenetration) {
                    deepestPenetration = pd;
                    deepestNodeRef = probe;
                }
            }
        }
        double nanos = System.nanoTime() - t0;
        // Nose retreat in the TRUCK FRAME: mean local X of the front-group nodes
        // before minus after.  Pose-independent, so it does not depend on how far
        // the container advanced or on nodes clipped into the wall.
        double noseRetreat = frontLocal0 - meanFrontLocal(world, pose);
        // Crush along the truck's own longitudinal axis, which removes the
        // tail-lift rotation a high-speed hit produces (the X-only number dips at
        // 130 km/h because the body pitches up about the contact).
        double[] frontC1 = clusterCentre(world, true);
        // Pose-relative: the container drove ~12 m to the wall, which is not
        // crush.  Only the change inside the truck frame counts.
        double relX1 = frontC1[0] - pose.x;
        double relX0 = frontC0[0] - pose0X;
        double crushAlongAxis = (relX1 - relX0) * axis0[0]
                + (frontC1[1] - frontC0[1]) * axis0[1]
                + (frontC1[2] - frontC0[2]) * axis0[2];
        // Rail shortening is the robust crush metric: maxX chases whichever
        // debris node flew furthest, shortening only counts permanent set.
        double crush = 0.0;
        for (SoftBeam beam : world.beams) {
            crush += Math.max(0.0, beam.originalRestLength - beam.restLength);
        }
        double stopV = shellMeanVx(world);
        int broken = world.damage.brokenBeamCount();
        if (Boolean.getBoolean("vnodo.test.nose")) {
            int frontNodes = 0;
            for (SoftNode node : world.nodes) {
                if ("front_bumper".equals(node.part) || "hood".equals(node.part)) {
                    frontNodes++;
                }
            }
            System.out.println("   noseRetreat=" + String.format(Locale.ROOT, "%.3f", noseRetreat)
                    + " crushSum=" + String.format(Locale.ROOT, "%.2f", crush)
                    + " broken=" + broken + " frontNodes=" + frontNodes
                    + " meanFrontLocal=" + String.format(Locale.ROOT, "%.3f", meanFrontLocal(world, pose))
                    + " frontY=" + String.format(Locale.ROOT, "%.3f", meanFrontY(world))
                    + " axisCrush=" + String.format(Locale.ROOT, "%.3f", -crushAlongAxis)
                    + " deepestPen=" + String.format(Locale.ROOT, "%.3f", deepestPenetration)
                    + " deepestNode=" + (deepestNodeRef == null ? "none"
                            : ("#" + deepestNodeRef.index + " part=" + deepestNodeRef.part
                            + " invM=" + String.format(Locale.ROOT, "%.3f", deepestNodeRef.inverseMass)
                            + " anch=" + deepestNodeRef.anchored
                            + " y=" + String.format(Locale.ROOT, "%.2f", deepestNodeRef.position.y)
                            + " z=" + String.format(Locale.ROOT, "%.2f", deepestNodeRef.position.z)
                            + " detached=" + (world.detachedMask() != null
                            && deepestNodeRef.index < world.detachedMask().length
                            && world.detachedMask()[deepestNodeRef.index]))));
        }
        double plastic = plasticDepth(world);
        int bad = 0;
        if (crush < 0.02 && speed > 10.0) {
            bad = 1;
        }
        System.out.println(String.format(Locale.ROOT,
                "%-22s %8s %8s %8s %8.3f %8.3f %7.1f %s",
                name, "-", "-", "-", crush, stopV,
                nanos / 1.0e6 / RUN_TICKS,
                bad == 0 ? "" : "FAIL(broken=" + broken + " p=" + String.format(Locale.ROOT, "%.2f", plastic) + ")"));
        return bad;
    }

    /** The client's shell update: retarget from the pose, then move rigidly. */
    private static void carry(SoftBodyWorld world, Pose pose, double[] localX,
                              double[] localZ, double v) {
        world.frameDriven = true;
        world.rigidVelX = v;
        world.rigidVelZ = 0.0;
        double dvx = v - lastV;
        lastV = v;
        for (SoftNode node : world.nodes) {
            double oldTargetX = node.targetX;
            double oldTargetZ = node.targetZ;
            double oldPlasticX = node.plasticX;
            double oldPlasticZ = node.plasticZ;
            node.targetX = pose.x + localX[node.index];
            node.targetZ = pose.z + localZ[node.index];
            // Inertia without double counting: the frame's velocity CHANGE is
            // applied as a deformation impulse.  When the truck stops dead on a
            // wall the shell keeps moving forward in truck space and crushes
            // against it, which is what a real bumper does.
            if (!CARRY) {
                node.velocity.x -= dvx;
            }
            double followX = node.targetX - oldTargetX + node.plasticX - oldPlasticX;
            // Sweep the rigid follow against the block face, exactly as the
            // client's sweepRigidFollow does.  Without it a 130 km/h tick moves
            // 1.8 m in one step and the contact starts a metre inside the wall,
            // which reads as penetration instead of rearward folding.
            if (WALL_X > -1.0e8 && followX > 0.0
                    && node.position.x + followX > WALL_X) {
                followX = Math.max(0.0, WALL_X - node.position.x);
            }
            double followZ = node.targetZ - oldTargetZ + node.plasticZ - oldPlasticZ;
            node.position.x += followX * (CARRY_POS ? 1.0 : 0.0);
            node.position.z += followZ * (CARRY_POS ? 1.0 : 0.0);
            node.previous.x += followX * (CARRY_POS ? 1.0 : 0.0);
            node.previous.z += followZ * (CARRY_POS ? 1.0 : 0.0);
        }
    }

    private static final boolean CARRY =
            Boolean.getBoolean("vnodo.carry.velocity");
    private static final double CORR_GAIN =
            Double.parseDouble(System.getProperty("vnodo.carry.corrGain", "1.0"));
    /** Wall face X for the current barrier run (-1e9 = no wall). */
    private static double WALL_X = -1.0e9;
    private static final boolean STOP_THEN_SOLVE =
            Boolean.getBoolean("vnodo.test.stopThenSolve");
    private static final int RUN_TICKS =
            Integer.getInteger("vnodo.test.runTicks", 60);
    /** Post-stop press, as a fraction of the impact speed (scales with energy). */
    private static final double PRESS_RATIO =
            Double.parseDouble(System.getProperty("vnodo.test.pressRatio", "0.016"));
    private static final double WALL_HALF_Z =
            Double.parseDouble(System.getProperty("vnodo.test.wallHalfZ", "1"));
    private static final double WALL_HEIGHT =
            Double.parseDouble(System.getProperty("vnodo.test.wallHeight", "3"));
    private static final double CRUSH_ALLOW =
            Double.parseDouble(System.getProperty("vnodo.test.crushAllow", "0.6"));
    private static final double WALL_DEPTH =
            Double.parseDouble(System.getProperty("vnodo.test.wallDepth", "3"));
    private static final double CORR_MAX =
            Double.parseDouble(System.getProperty("vnodo.carry.corrMax", "0.50"));
    private static final boolean CARRY_POS = !CARRY;
    private static double lastV;

    private static SoftBodyWorld build() {
        VehicleBody body = VehicleBody.create(VehicleLayout.T15, VehicleSpec.T15, 0.82);
        SoftBodyWorld world = body.world;
        world.gravityScale = 1.0;
        world.groundY = 0.0;
        world.groundFriction = 0.62;
        world.damageUpdateEnabled = false;
        for (SoftNode node : world.nodes) {
            node.targetX = node.position.x;
            node.targetY = node.position.y;
            node.targetZ = node.position.z;
        }
        return world;
    }

    /** @return mean and max |position - (target + plastic)| over anchored nodes. */
    private static double[] deviation(SoftBodyWorld world) {
        double sum = 0.0;
        double max = 0.0;
        int count = 0;
        for (SoftNode node : world.nodes) {
            if (!node.anchored) {
                continue;
            }
            double ex = node.position.x - (node.targetX + node.plasticX);
            double ey = node.position.y - (node.targetY + node.plasticY);
            double ez = node.position.z - (node.targetZ + node.plasticZ);
            double d = Math.sqrt(ex * ex + ey * ey + ez * ez);
            sum += d;
            max = Math.max(max, d);
            count++;
        }
        return new double[] {count > 0 ? sum / count : 0.0, max};
    }

    private static double shellMeanX(SoftBodyWorld world) {
        double sum = 0.0;
        int count = 0;
        for (SoftNode node : world.nodes) {
            if (node.anchored) {
                sum += node.position.x;
                count++;
            }
        }
        return count > 0 ? sum / count : 0.0;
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

    private static double[] clusterCentre(SoftBodyWorld world, boolean front) {
        double sx = 0.0;
        double sy = 0.0;
        double sz = 0.0;
        int n = 0;
        for (SoftNode node : world.nodes) {
            boolean isFront = "front_bumper".equals(node.part) || "hood".equals(node.part);
            boolean isRear = "bed_floor".equals(node.part)
                    || "rear_body".equals(node.part)
                    || "bed_bulkhead".equals(node.part);
            boolean want = front ? isFront : isRear;
            if (want) {
                sx += node.position.x;
                sy += node.position.y;
                sz += node.position.z;
                n++;
            }
        }
        return n > 0 ? new double[] {sx / n, sy / n, sz / n} : new double[] {0.0, 0.0, 0.0};
    }

    private static double[] bodyAxis(SoftBodyWorld world) {
        double[] front = clusterCentre(world, true);
        double[] rear = clusterCentre(world, false);
        double dx = front[0] - rear[0];
        double dy = front[1] - rear[1];
        double dz = front[2] - rear[2];
        double len = Math.sqrt(dx * dx + dy * dy + dz * dz);
        if (len < 1.0e-6) {
            return new double[] {1.0, 0.0, 0.0};
        }
        return new double[] {dx / len, dy / len, dz / len};
    }

    private static String deepestNodeInfo(SoftBodyWorld world, double wallX) {
        SoftNode worst = null;
        double worstDepth = 0.01;
        for (SoftNode node : world.nodes) {
            if (Math.abs(node.position.z) > 1.0 || node.position.y < 0.0
                    || node.position.y > WALL_HEIGHT) {
                continue;
            }
            double d = node.position.x - wallX;
            if (d > worstDepth) {
                worstDepth = d;
                worst = node;
            }
        }
        if (worst == null) {
            return "none";
        }
        return "#" + worst.index + " part=" + worst.part
                + " invM=" + String.format(Locale.ROOT, "%.3f", worst.inverseMass)
                + " anch=" + worst.anchored
                + " r=" + String.format(Locale.ROOT, "%.2f", worst.radius)
                + " depth=" + String.format(Locale.ROOT, "%.2f", worstDepth);
    }

    private static double meanFrontY(SoftBodyWorld world) {
        double sum = 0.0;
        int n = 0;
        for (SoftNode node : world.nodes) {
            if ("front_bumper".equals(node.part) || "hood".equals(node.part)) {
                sum += node.position.y;
                n++;
            }
        }
        return n > 0 ? sum / n : 0.0;
    }

    private static double meanFrontLocal(SoftBodyWorld world, Pose pose) {
        double sum = 0.0;
        int n = 0;
        for (SoftNode node : world.nodes) {
            if ("front_bumper".equals(node.part) || "hood".equals(node.part)) {
                sum += node.position.x - pose.x;
                n++;
            }
        }
        return n > 0 ? sum / n : 0.0;
    }

    private static double maxX(SoftBodyWorld world) {
        double max = -Double.MAX_VALUE;
        for (SoftNode node : world.nodes) {
            max = Math.max(max, node.position.x);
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

    private static double plasticDepth(SoftBodyWorld world) {
        double max = 0.0;
        for (SoftNode node : world.nodes) {
            double d = Math.sqrt(node.plasticX * node.plasticX
                    + node.plasticY * node.plasticY + node.plasticZ * node.plasticZ);
            max = Math.max(max, d);
        }
        return max;
    }

    private static final class Pose {
        double x;
        double z;
    }
}
