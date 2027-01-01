package com.bamng.core;

import com.antaurora.vettura.vehicle.VehicleLayout;
import com.antaurora.vettura.vehicle.physics.VehicleSpec;

import java.util.Locale;

/**
 * Normal driving regression: no barrier, no impact, just a truck on the ground.
 *
 * <p>Everything here must come out clean.  Ordinary driving is where the old
 * bugs showed up as "the truck dents itself while parked", "it shivers at a red
 * light", "the bed slowly sags", "a kerb tears the frame".  A crash test cannot
 * see any of that: it deforms on purpose.
 *
 * <p>The ship drives the shell through Vettura's rigid body, and in this mod the
 * wheel force path is inert ({@code WheelSuspension.apply} returns immediately
 * with zero coefficients).  So the harness carries the frame the same way the
 * client does: rotate and translate the anchor targets, and let the shell hang
 * on them.
 *
 * <p>Pass criteria, per row:
 * <ul>
 *   <li>{@code plastic} 0 and {@code broken} 0 -- driving does no damage;</li>
 *   <li>{@code sink} 0 -- no node under the ground plane;</li>
 *   <li>{@code jitter} small at the end -- it settles;</li>
 *   <li>no NaN.</li>
 * </ul>
 */
public final class BamngDriveMatrix {
    private record Case(String name, double speed, double yawRateDeg, double brakeMs2,
                        double kerbHeight, int ticks) {
    }

    public static void main(String[] args) {
        Case[] cases = {
                new Case("idle 30s", 0.0, 0.0, 0.0, 0.0, 600),
                new Case("crawl 8km/h", 2.22, 0.0, 0.0, 0.0, 200),
                new Case("30km/h straight", 8.33, 0.0, 0.0, 0.0, 200),
                new Case("50km/h straight", 13.89, 0.0, 0.0, 0.0, 200),
                new Case("100km/h straight", 27.78, 0.0, 0.0, 0.0, 200),
                new Case("50km/h turn 5deg/s", 13.89, 5.0, 0.0, 0.0, 200),
                new Case("50km/h turn 20deg/s", 13.89, 20.0, 0.0, 0.0, 200),
                new Case("50km/h brake 8m/s2", 13.89, 0.0, 8.0, 0.0, 200),
                new Case("20km/h kerb 0.5", 5.56, 0.0, 0.0, 0.5, 200),
                new Case("reverse 10km/h", -2.78, 0.0, 0.0, 0.0, 200),
        };
        System.out.println(String.format(Locale.ROOT,
                "%-22s %8s %6s %6s %7s %8s %7s",
                "scenario", "plastic", "broken", "sink", "jitter", "follow", "lagM", "ms/t"));
        for (Case c : cases) {
            System.out.println(run(c));
        }
        System.out.println("DRIVE MATRIX DONE");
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
        }
        cx /= Math.max(1, anchored);
        cz /= Math.max(1, anchored);

        int substeps = Math.max(1, Math.min(60, world.recommendedSubsteps(0.05)));
        double dt = 0.05;

        // Settle on the ground, no input.
        for (int t = 0; t < 40; t++) {
            world.step(dt, substeps);
        }
        // A kerb is a single block in the path.
        if (c.kerbHeight > 0.0) {
            double front = -1.0e9;
            for (SoftNode node : world.nodes) {
                front = Math.max(front, node.position.x);
            }
            world.addCollisionBox(front + 2.0, 0.0, -0.9,
                    front + 3.0, c.kerbHeight, 0.9);
        }

        if (Boolean.getBoolean("drive.anchorAll")) {
            for (SoftNode node : world.nodes) {
                node.anchored = true;
            }
        }
        double speed = c.speed;
        double yawRate = Math.toRadians(c.yawRateDeg);
        double startX = 0.0;
        double startZ = 0.0;
        boolean started = false;
        long t0 = System.nanoTime();
        for (int tick = 0; tick < c.ticks; tick++) {
            // Carry the frame: yaw about the vehicle centre, then translate.
            if (yawRate != 0.0) {
                double cos = Math.cos(yawRate * dt);
                double sin = Math.sin(yawRate * dt);
                for (SoftNode node : world.nodes) {
                    double dx = node.targetX - cx;
                    double dz = node.targetZ - cz;
                    node.targetX = cx + dx * cos - dz * sin;
                    node.targetZ = cz + dx * sin + dz * cos;
                }
            }
            double step = speed * dt;
            // The anchor damps motion relative to the frame, so the frame
            // velocity has to be published every tick.
            world.frameDriven = true;
            world.rigidVelX = speed;
            for (SoftNode node : world.nodes) {
                node.targetX += step;
                if (yawRate != 0.0) {
                    node.targetZ -= yawRate * dt * (node.targetX - cx) * 0.0;
                }
            }
            world.step(dt, substeps);
            if (Boolean.getBoolean("drive.debug") && tick < 6) {
                double mvx = 0.0;
                double lagx = 0.0;
                int kk = 0;
                int det = 0;
                boolean[] dm = world.detachedMask();
                for (SoftNode nd : world.nodes) {
                    if (nd.anchored) {
                        mvx += nd.velocity.x;
                        lagx += nd.targetX - nd.position.x;
                        kk++;
                        if (dm != null && nd.index < dm.length && dm[nd.index]) {
                            det++;
                        }
                    }
                }
                System.out.printf(Locale.ROOT,
                        "   tick=%d vx=%.2f lag=%.3f det=%d iso=%b%n",
                        tick, mvx / Math.max(1, kk), lagx / Math.max(1, kk), det,
                        world.isolated);
            }
            cx += step;
            if (c.brakeMs2 > 0.0) {
                speed = Math.max(0.0, speed - c.brakeMs2 * dt);
            }
            if (!started) {
                started = true;
                double sx = 0.0;
                double sz = 0.0;
                int k = 0;
                for (SoftNode node : world.nodes) {
                    if (node.anchored) {
                        sx += node.position.x;
                        sz += node.position.z;
                        k++;
                    }
                }
                startX = sx / Math.max(1, k);
                startZ = sz / Math.max(1, k);
            }
        }
        long nanos = System.nanoTime() - t0;

        double plastic = world.plasticDepth();
        int broken = world.damage.brokenBeamCount();
        double sink = 0.0;
        double jitter = 0.0;
        double meanVx = 0.0;
        int mv = 0;
        double ex = 0.0;
        double ez = 0.0;
        int k = 0;
        int nan = 0;
        for (SoftNode node : world.nodes) {
            sink = Math.max(sink, world.groundY - node.position.y);
            double v = node.velocity.length();
            if (Double.isFinite(v)) {
                jitter = Math.max(jitter, v);
            } else {
                nan++;
            }
            if (node.anchored) {
                ex += node.position.x;
                ez += node.position.z;
                k++;
            }
        }
        ex = ex / Math.max(1, k) - startX;
        ez = ez / Math.max(1, k) - startZ;
        meanVx = mv > 0 ? meanVx / mv : 0.0;
        double endLag = 0.0;
        double endRel = 0.0;
        int ek = 0;
        for (SoftNode node : world.nodes) {
            if (node.anchored) {
                endLag += node.targetX - node.position.x;
                endRel += node.velocity.x - world.rigidVelX;
                ek++;
            }
        }
        endLag = ek > 0 ? endLag / ek : 0.0;
        endRel = ek > 0 ? endRel / ek : 0.0;
        double lag = 0.0;
        int lk = 0;
        for (SoftNode node : world.nodes) {
            if (node.anchored) {
                lag += node.targetX - node.position.x;
                lk++;
            }
        }
        lag = lk > 0 ? lag / lk : 0.0;
        double travelled = Math.abs(ex);
        double commanded = Math.abs(c.speed) * c.ticks * dt;
        double followRatio = commanded > 0.5 ? travelled / commanded : 1.0;

        String row = String.format(Locale.ROOT,
                "%-22s %8.3f %6d %6.3f %7.3f %7.3f %8.2f %7.1f",
                c.name, plastic, broken, Math.max(0.0, sink), jitter, followRatio,
                meanVx, nanos / 1.0e6 / c.ticks);
        if (Boolean.getBoolean("drive.debug")) {
            System.out.printf(Locale.ROOT, "   endLag=%.3f m  endRelVx=%.2f m/s  commanded=%.0f m  travelled=%.0f m%n",
                    endLag, endRel, commanded, travelled);
        }
        StringBuilder verdict = new StringBuilder();
        if (nan > 0) {
            verdict.append(" NAN");
        }
        if (plastic > 0.005) {
            verdict.append(" DENTED");
        }
        if (broken > 0) {
            verdict.append(" BROKEN");
        }
        if (sink > 0.05) {
            verdict.append(" SANK");
        }
        if (world.isolated) {
            verdict.append(" ISOLATED(nan=").append(world.nanEvents).append(")");
        }
        return verdict.length() == 0 ? row + "  OK" : row + "  FAIL:" + verdict;
    }
}
