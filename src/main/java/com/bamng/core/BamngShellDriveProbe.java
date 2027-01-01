package com.bamng.core;

import com.antaurora.vettura.vehicle.VehicleLayout;
import com.antaurora.vettura.vehicle.physics.VehicleSpec;

import java.util.Locale;

/**
 * Acceptance probe for "shell drives itself": our own chassis (ShellVehicle)
 * drives a soft body whose anchors are all released (no Vettura rigid body,
 * no anchor pins).  Phases: straight, steer, brake, rollover, plus the tick
 * cost and integrity checks.
 *
 * <p>Each tick: chassis dynamics (slip-ratio tyres, spring-damper suspension,
 * pitch/roll) → write the pose into every shell node → soft solver step.</p>
 */
public final class BamngShellDriveProbe {
    private static final double DT = 0.05;

    public static void main(String[] args) {
        double throttle = Double.parseDouble(System.getProperty("vnodo.drive.throttle", "0.5"));
        double steer = Double.parseDouble(System.getProperty("vnodo.drive.steer", "0.03"));

        VehicleBody body = VehicleBody.create(VehicleLayout.T15, VehicleSpec.T15, 0.82);
        SoftBodyWorld world = body.world;
        world.groundY = 0.0;
        world.damageUpdateEnabled = false;
        // No Vettura, and no anchors either: the chassis pose below moves every
        // node rigidly, the beams hold the shape.
        int anchoredBefore = 0;
        for (SoftNode n : world.nodes) {
            if (n.anchored) {
                anchoredBefore++;
            }
            n.anchored = false;
            n.baseAnchored = false;
        }
        float[] localX = new float[world.nodes.size()];
        float[] localY = new float[world.nodes.size()];
        float[] localZ = new float[world.nodes.size()];
        for (SoftNode n : world.nodes) {
            localX[n.index] = (float) n.position.x;
            localY[n.index] = (float) n.position.y;
            localZ[n.index] = (float) n.position.z;
        }

        ShellVehicle car = new ShellVehicle(1450.0, 1.7, 1.7, 1.60, 0.75, 0.14);
        car.resetState();
        int substeps = Math.max(1, Math.min(60, world.recommendedSubsteps(DT)));

        // --- A: straight -----------------------------------------------------
        double x0 = car.x;
        double z0 = car.z;
        double vmax = 0.0;
        double yaw0 = car.yaw;
        double maxLag = 0.0;
        double maxPlastic = 0.0;
        double maxSpeed = 0.0;
        boolean monotonic = true;
        double lastX = car.x;
        long t0 = System.nanoTime();
        int ticks = 0;
        for (int t = 0; t < 120; t++) {
            car.throttle = throttle;
            car.steerInput = 0.0;
            car.brakeInput = 0.0;
            car.step(DT);
            applyPose(world, car, localX, localY, localZ);
            world.step(DT, substeps);
            double lag = trackingError(world);
            maxLag = Math.max(maxLag, lag);
            if (car.x < lastX - 1.0e-9) {
                monotonic = false;
            }
            lastX = car.x;
            vmax = Math.max(vmax, car.forwardSpeed());
            for (SoftNode n : world.nodes) {
                double s = Math.sqrt(n.velocity.x * n.velocity.x
                        + n.velocity.y * n.velocity.y + n.velocity.z * n.velocity.z);
                maxSpeed = Math.max(maxSpeed, s);
                maxPlastic = Math.max(maxPlastic, Math.abs(n.plasticX) + Math.abs(n.plasticY)
                        + Math.abs(n.plasticZ));
            }
            ticks++;
        }
        double ms = (System.nanoTime() - t0) / 1.0e6 / ticks;
        System.out.println(String.format(Locale.ROOT,
                "A straight: dx=%.2f m vmax=%.1f m/s yawDrift=%.2f deg monotonic=%b  lag=%.3f m  plastic=%.4f  %.2f ms/tick",
                car.x - x0, vmax, Math.toDegrees(car.yaw - yaw0), monotonic, maxLag, maxPlastic, ms));

        // --- B: steer --------------------------------------------------------
        double yawAfterA = car.yaw;
        double yawBefore = car.yaw;
        for (int t = 0; t < 60; t++) {
            car.throttle = throttle * 0.6;
            car.steerInput = steer;
            car.brakeInput = 0.0;
            car.step(DT);
            applyPose(world, car, localX, localY, localZ);
            world.step(DT, substeps);
            maxLag = Math.max(maxLag, trackingError(world));
        }
        double yawDelta = Math.toDegrees(car.yaw - yawBefore);
        System.out.println(String.format(Locale.ROOT,
                "B steer %.2f rad: yaw %.1f -> %.1f (delta %.1f deg) v=%.1f m/s  lag=%.3f m",
                steer, Math.toDegrees(yawBefore), Math.toDegrees(car.yaw), yawDelta,
                car.forwardSpeed(), maxLag));

        // --- C: brake (fresh chassis so the turn's yaw rate does not leak in) --
        ShellVehicle brakeCar = new ShellVehicle(1450.0, 1.7, 1.7, 1.60, 0.75, 0.14);
        brakeCar.resetState();
        for (int t = 0; t < 120; t++) {
            brakeCar.throttle = throttle;
            brakeCar.step(DT);
        }
        double speedBefore = brakeCar.forwardSpeed();
        int brakeTicks = 0;
        for (int t = 0; t < 200; t++) {
            brakeCar.throttle = 0.0;
            brakeCar.brakeInput = 1.0;
            brakeCar.step(DT);
            brakeTicks++;
            if (Math.hypot(brakeCar.vx, brakeCar.vz) < 0.05) {
                break;
            }
        }
        System.out.println(String.format(Locale.ROOT,
                "C brake: %.1f -> %.2f m/s in %.2f s (final pitch %.1f deg, roll %.1f deg)",
                speedBefore, brakeCar.forwardSpeed(), brakeTicks * DT,
                Math.toDegrees(brakeCar.pitch), Math.toDegrees(brakeCar.roll)));

        // --- D: rollover (tall CG truck, hard steer at speed) ----------------
        ShellVehicle roll = new ShellVehicle(1450.0, 1.7, 1.7, 1.45, 1.05, 0.14);
        roll.tyreMu = 1.05;
        roll.resetState();
        for (int t = 0; t < 120; t++) {
            roll.throttle = 1.0;
            roll.step(DT);
        }
        roll.throttle = 0.0;
        roll.steerInput = 0.30;
        int rollTick = -1;
        for (int t = 0; t < 60; t++) {
            roll.step(DT);
            if (roll.rollover) {
                rollTick = t;
                break;
            }
        }
        System.out.println(String.format(Locale.ROOT,
                "D rollover: v=%.1f m/s ay=%.1f g rollover=%b at tick %d (roll %.1f deg)",
                roll.forwardSpeed(), roll.lastAy / ShellVehicle.G, roll.rollover,
                rollTick, Math.toDegrees(roll.rollAngle)));

        int anchoredLeft = 0;
        int broken = 0;
        for (SoftNode n : world.nodes) {
            if (n.anchored) {
                anchoredLeft++;
            }
        }
        for (SoftBeam beam : world.beams) {
            if (beam.broken) {
                broken++;
            }
        }
        System.out.println(String.format(Locale.ROOT,
                "integrity: anchors released %d -> %d left, broken beams %d, max shell node speed %.1f m/s",
                anchoredBefore, anchoredLeft, broken, maxSpeed));
        boolean pass = monotonic && vmax > 20.0 && Math.abs(Math.toDegrees(yawAfterA - yaw0)) < 2.0
                && Math.abs(yawDelta) > 10.0 && brakeTicks * DT < 10.0
                && Math.hypot(brakeCar.vx, brakeCar.vz) < 0.1
                && roll.rollover && rollTick >= 0
                && anchoredLeft == 0 && broken == 0 && ms < 15.0;
        System.out.println(pass ? "SHELL DRIVE PASS" : "SHELL DRIVE FAIL");
    }

    /** Rigid pose apply with the chassis yaw (pitch/roll ignored in this probe). */
    private static void applyPose(SoftBodyWorld world, ShellVehicle car,
                                  float[] localX, float[] localY, float[] localZ) {
        double c = Math.cos(car.yaw);
        double s = Math.sin(car.yaw);
        for (SoftNode n : world.nodes) {
            double lx = localX[n.index];
            double lz = localZ[n.index];
            double tx = car.x + c * lx + s * lz;
            double tz = car.z - s * lx + c * lz;
            double ty = localY[n.index];
            n.position.x = tx;
            n.position.y = ty;
            n.position.z = tz;
            n.previous.x = tx;
            n.previous.y = ty;
            n.previous.z = tz;
            n.targetX = tx;
            n.targetY = ty;
            n.targetZ = tz;
        }
    }

    private static double trackingError(SoftBodyWorld world) {
        double err = 0.0;
        for (SoftNode n : world.nodes) {
            err = Math.max(err, Math.hypot(n.position.x - n.targetX, n.position.z - n.targetZ));
        }
        return err;
    }
}
