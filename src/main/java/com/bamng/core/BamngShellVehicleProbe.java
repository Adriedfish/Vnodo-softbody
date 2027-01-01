package com.bamng.core;

import java.util.Locale;

/**
 * Acceptance probe for our own rigid chassis (ShellVehicle, no Vettura):
 * straight acceleration, steering yaw, braking to a stop, rollover detection.
 */
public final class BamngShellVehicleProbe {
    private static final double DT = 0.05;

    public static void main(String[] args) {
        // T15-like numbers: 1450 kg, wheelbase 3.4 m, track 1.6 m, CG 0.75 m.
        ShellVehicle car = new ShellVehicle(1450.0, 1.7, 1.7, 1.60, 0.75, 0.14);
        car.resetState();
        double throttle = Double.parseDouble(System.getProperty("vnodo.car.throttle", "0.5"));
        double steer = Double.parseDouble(System.getProperty("vnodo.car.steer", "0.03"));

        // settle: no input, 2 seconds (suspension must come to rest)
        for (int t = 0; t < 40; t++) {
            car.throttle = 0.0;
            car.brakeInput = 0.0;
            car.steerInput = 0.0;
            car.step(DT);
        }
        // A: straight
        double x0 = car.x;
        double z0 = car.z;
        double vmax = 0.0;
        double[] dx = new double[4];
        long t0 = System.nanoTime();
        boolean monotonic = true;
        double lastX = car.x;
        for (int t = 0; t < 120; t++) {
            car.throttle = throttle;
            car.brakeInput = 0.0;
            car.steerInput = 0.0;
            car.step(DT);
            vmax = Math.max(vmax, car.forwardSpeed());
            if (car.x < lastX - 1.0e-9) {
                monotonic = false;
            }
            lastX = car.x;
            if ((t + 1) % 30 == 0) {
                dx[(t + 1) / 30 - 1] = car.x - x0;
            }
            if ((t + 1) % 30 == 0) {
                System.out.println(String.format(Locale.ROOT,
                        "  A t=%d pitch=%.2f roll=%.2f y=%.2f pitchRate=%.2f loads=%.0f %.0f %.0f %.0f",
                        t, Math.toDegrees(car.pitch), Math.toDegrees(car.roll), car.y, car.w.z,
                        car.wheels[0].load, car.wheels[1].load, car.wheels[2].load, car.wheels[3].load));
            }
        }
        double ms = (System.nanoTime() - t0) / 1.0e6 / 120.0;
        System.out.println(String.format(Locale.ROOT,
                "A straight: dx=%.2f m vmax=%.1f m/s yaw=%.2f deg monotonic=%b  %.3f ms/tick  sag=%.3f m",
                car.x - x0, vmax, Math.toDegrees(car.yaw), monotonic, ms, car.wheels[2].compression));
        System.out.println(String.format(Locale.ROOT,
                "  dx@0.25/0.5s..= %.2f %.2f %.2f %.2f  lateral=%.2f m  roll=%.1f deg",
                dx[0], dx[1], dx[2], dx[3], car.z - z0, Math.toDegrees(car.rollAngle)));

        System.out.println(String.format(Locale.ROOT,
                "  end A: yaw=%.1f pitch=%.1f roll=%.1f y=%.2f w=(%.2f %.2f %.2f) loads=%.0f %.0f %.0f %.0f",
                Math.toDegrees(car.yaw), Math.toDegrees(car.pitch), Math.toDegrees(car.roll), car.y,
                car.w.x, car.w.y, car.w.z,
                car.wheels[0].load, car.wheels[1].load, car.wheels[2].load, car.wheels[3].load));
        // B: steer
        double yaw0 = car.yaw;
        for (int t = 0; t < 60; t++) {
            car.throttle = throttle * 0.6;
            car.steerInput = steer;
            car.step(DT);
            if ((t + 1) % 15 == 0) {
                System.out.println(String.format(Locale.ROOT,
                        "  B t=%d yaw=%.1f yawRate=%.2f v=%.1f roll=%.1f pitch=%.1f loads=%.0f %.0f %.0f %.0f fa=%.2f",
                        t, Math.toDegrees(car.yaw), car.yawRate, car.forwardSpeed(),
                        Math.toDegrees(car.roll), Math.toDegrees(car.pitch),
                        car.wheels[0].load, car.wheels[1].load,
                        car.wheels[2].load, car.wheels[3].load, car.wheels[0].slipAngle));
            }
        }
        System.out.println(String.format(Locale.ROOT,
                "B steer %.2f rad: yaw %.1f -> %.1f (delta %.1f deg) v=%.1f m/s yawRate=%.2f",
                steer, Math.toDegrees(yaw0), Math.toDegrees(car.yaw),
                Math.toDegrees(car.yaw - yaw0), car.forwardSpeed(), car.yawRate));

        // C: brake
        // C: brake from straight (fresh car, so the steering test's yaw rate
        // does not leak in and forwardSpeed crossing zero does not read as a stop)
        ShellVehicle brakeCar = new ShellVehicle(1450.0, 1.7, 1.7, 1.60, 0.75, 0.14);
        brakeCar.resetState();
        for (int t = 0; t < 120; t++) {
            brakeCar.throttle = throttle;
            brakeCar.step(DT);
        }
        double brakeStartX = brakeCar.x;
        double brakeStartZ = brakeCar.z;
        double speedBefore = brakeCar.forwardSpeed();
        int brakeTicks = 0;
        for (int t = 0; t < 200; t++) {
            brakeCar.throttle = 0.0;
            brakeCar.steerInput = 0.0;
            brakeCar.brakeInput = 1.0;
            brakeCar.step(DT);
            brakeTicks++;
            if (Math.hypot(brakeCar.vx, brakeCar.vz) < 0.05) {
                break;
            }
        }
        double stopDist = Math.hypot(brakeCar.x - brakeStartX, brakeCar.z - brakeStartZ);
        System.out.println(String.format(Locale.ROOT,
                "C brake: %.1f -> %.2f m/s in %.2f s, distance %.2f m  pitch=%.1f roll=%.1f y=%.2f loads=%.0f %.0f %.0f %.0f",
                speedBefore, brakeCar.forwardSpeed(), brakeTicks * DT, stopDist,
                Math.toDegrees(brakeCar.pitch), Math.toDegrees(brakeCar.roll), brakeCar.y,
                brakeCar.wheels[0].load, brakeCar.wheels[1].load,
                brakeCar.wheels[2].load, brakeCar.wheels[3].load));

        // D: hard steer at speed -> rollover detection
        // A tall-CG truck (0.95 m) to show the rollover flag actually fires;
        // with cg 0.75 m and mu 0.9 the tyres saturate before the inside wheels lift.
        ShellVehicle roll = new ShellVehicle(1450.0, 1.7, 1.7, 1.45, 1.05, 0.14);
        roll.tyreMu = 1.05;
        roll.resetState();
        roll.throttle = 1.0;
        for (int t = 0; t < 120; t++) {
            roll.step(DT);
        }
        System.out.println(String.format(Locale.ROOT,
                "  D before steer: v=%.1f yaw=%.1f pitch=%.1f roll=%.1f y=%.2f",
                roll.forwardSpeed(), Math.toDegrees(roll.yaw), Math.toDegrees(roll.pitch),
                Math.toDegrees(roll.roll), roll.y));
        roll.steerInput = 0.30;
        int rollTick = -1;
        for (int t = 0; t < 60; t++) {
            roll.step(DT);
            if ((t + 1) % 10 == 0) {
                System.out.println(String.format(Locale.ROOT,
                        "  D t=%d v=%.1f yaw=%.1f roll=%.1f rollover=%b loads=%.0f %.0f %.0f %.0f",
                        t, roll.forwardSpeed(), Math.toDegrees(roll.yaw), Math.toDegrees(roll.roll),
                        roll.rollover, roll.wheels[0].load, roll.wheels[1].load,
                        roll.wheels[2].load, roll.wheels[3].load));
            }
            if (roll.rollover) {
                rollTick = t;
                break;
            }
        }
        System.out.println(String.format(Locale.ROOT,
                "D rollover: v=%.1f m/s ay=%.1f g rollover=%b at tick %d (roll %.1f deg)",
                roll.forwardSpeed(), roll.lastAy / ShellVehicle.G, roll.rollover,
                rollTick, Math.toDegrees(roll.rollAngle)));

        // E: drive into a wall box; the hull must stop the chassis (not pass through).
        ShellTestWorld wallWorld = new ShellTestWorld();
        wallWorld.addBox(30.0, 0.0, -8.0, 31.0, 2.5, 8.0);
        ShellVehicle crash = new ShellVehicle(1450.0, 1.7, 1.7, 1.60, 0.75, 0.14);
        crash.world = wallWorld;
        crash.hullPoints = hullPoints(2.7, -0.75, 1.15, 1.05);
        crash.resetState();
        double maxX = 0.0;
        int hitTick = -1;
        for (int t = 0; t < 120; t++) {
            crash.throttle = 0.6;
            crash.step(DT);
            maxX = Math.max(maxX, crash.x);
            if (hitTick < 0 && crash.x > 28.0) {
                hitTick = t;
            }
        }
        System.out.println(String.format(Locale.ROOT,
                "E wall: x=%.2f (max %.2f) v=%.1f m/s wallFace=30.0  hit-zone tick=%d",
                crash.x, maxX, crash.forwardSpeed(), hitTick));
    }

    /** Hull sample grid relative to the CG: 3 heights x 5 lengths x 3 sides. */
    private static double[] hullPoints(double halfLength, double bottomRel, double topRel,
                                       double halfWidth) {
        double[] xs = {-halfLength, -halfLength * 0.5, 0.0, halfLength * 0.5, halfLength};
        double[] ys = {bottomRel, topRel};
        double[] zs = {-halfWidth, 0.0, halfWidth};
        double[] out = new double[xs.length * ys.length * zs.length * 3];
        int k = 0;
        for (double y : ys) {
            for (double x : xs) {
                for (double z : zs) {
                    out[k++] = x;
                    out[k++] = y;
                    out[k++] = z;
                }
            }
        }
        return out;
    }
}
