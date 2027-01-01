package com.bamng.core;

import com.antaurora.vettura.vehicle.VehicleLayout;
import com.antaurora.vettura.vehicle.physics.VehicleSpec;

import java.util.Locale;

/**
 * Coupling probe: our own chassis (ShellVehicle) drives a free soft shell.
 *
 * <p>Each tick the chassis pose is applied to the shell the same way Vettura's
 * rigid body used to be: node targets = pose + yaw * local, and the shell is
 * moved with it (velocity carry off).  Measures whether the shell follows the
 * chassis without drifting, without plastic and at the old tick cost.</p>
 */
public final class BamngShellFollowProbe {
    private static final double DT = 0.05;

    public static void main(String[] args) {
        VehicleBody body = VehicleBody.create(VehicleLayout.T15, VehicleSpec.T15, 0.82);
        SoftBodyWorld world = body.world;
        world.groundY = 0.0;
        world.damageUpdateEnabled = false;

        float[] localX = new float[world.nodes.size()];
        float[] localZ = new float[world.nodes.size()];
        for (SoftNode n : world.nodes) {
            localX[n.index] = (float) n.position.x;
            localZ[n.index] = (float) n.position.z;
        }
        // Anchors stay as built (body anchored to the frame); no Vettura.

        ShellVehicle car = new ShellVehicle(1450.0, 1.7, 1.7, 1.60, 0.75, 0.14);
        car.resetState();
        double throttle = Double.parseDouble(System.getProperty("vnodo.car.throttle", "0.5"));
        double steer = Double.parseDouble(System.getProperty("vnodo.car.steer", "0.08"));
        int substeps = Math.max(1, Math.min(60, world.recommendedSubsteps(DT)));

        double maxLag = 0.0;
        double maxPlastic = 0.0;
        double maxSpeed = 0.0;
        int broken = 0;
        long t0 = System.nanoTime();
        int ticks = 0;

        for (int t = 0; t < 120; t++) {
            car.throttle = throttle;
            car.steerInput = 0.0;
            car.brakeInput = 0.0;
            car.step(DT);
            applyPose(world, car, localX, localZ);
            world.step(DT, substeps);
            maxLag = Math.max(maxLag, trackingError(world));
            for (SoftNode n : world.nodes) {
                double s = Math.sqrt(n.velocity.x * n.velocity.x
                        + n.velocity.y * n.velocity.y + n.velocity.z * n.velocity.z);
                maxSpeed = Math.max(maxSpeed, s);
                maxPlastic = Math.max(maxPlastic, Math.abs(n.plasticX) + Math.abs(n.plasticY)
                        + Math.abs(n.plasticZ));
            }
            ticks++;
        }
        double ms = (System.nanoTime() - t0) / 1.0e6 / Math.max(1, ticks);
        for (SoftBeam beam : world.beams) {
            if (beam.broken) {
                broken++;
            }
        }
        System.out.println(String.format(Locale.ROOT,
                "straight 6 s: car x=%.2f m v=%.1f m/s yaw=%.2f deg | shell maxLag=%.3f m maxPlastic=%.4f maxSpeed=%.1f broken=%d  %.2f ms/tick",
                car.x, car.forwardSpeed(), Math.toDegrees(car.yaw), maxLag, maxPlastic,
                maxSpeed, broken, ms));

        // Steer for 2 s and check the shell turns with the chassis.
        for (int t = 0; t < 40; t++) {
            car.throttle = throttle * 0.6;
            car.steerInput = steer;
            car.brakeInput = 0.0;
            car.step(DT);
            applyPose(world, car, localX, localZ);
            world.step(DT, substeps);
            maxLag = Math.max(maxLag, trackingError(world));
        }
        System.out.println(String.format(Locale.ROOT,
                "steer:      car x=%.2f z=%.2f yaw=%.1f deg v=%.1f | shell maxLag=%.3f m",
                car.x, car.z, Math.toDegrees(car.yaw), car.forwardSpeed(), maxLag));

        // Brake to a stop.
        int brakeTicks = 0;
        for (int t = 0; t < 200; t++) {
            car.throttle = 0.0;
            car.steerInput = 0.0;
            car.brakeInput = 1.0;
            car.step(DT);
            applyPose(world, car, localX, localZ);
            world.step(DT, substeps);
            brakeTicks++;
            if (Math.abs(car.forwardSpeed()) < 0.05) {
                break;
            }
        }
        System.out.println(String.format(Locale.ROOT,
                "brake:      stopped in %.2f s, final v=%.2f m/s",
                brakeTicks * DT, car.forwardSpeed()));
    }

    /** Largest |node - target| after a step: how far the anchors lag. */
    private static double trackingError(SoftBodyWorld world) {
        double err = 0.0;
        for (SoftNode n : world.nodes) {
            err = Math.max(err, Math.hypot(n.position.x - n.targetX, n.position.z - n.targetZ));
        }
        return err;
    }

    /** Move the shell with the chassis pose; returns the largest node lag. */
    private static double applyPose(SoftBodyWorld world, ShellVehicle car,
                                    float[] localX, float[] localZ) {
        double c = Math.cos(car.yaw);
        double s = Math.sin(car.yaw);
        double lag = 0.0;
        for (SoftNode n : world.nodes) {
            double lx = localX[n.index];
            double lz = localZ[n.index];
            double tx = car.x + c * lx + s * lz;
            double tz = car.z - s * lx + c * lz;
            double ty = n.position.y; // height not driven in this probe
            double dx = tx - n.position.x;
            double dz = tz - n.position.z;
            n.position.x = tx;
            n.position.z = tz;
            n.previous.x = tx;
            n.previous.z = tz;
            n.targetX = tx;
            n.targetY = ty;
            n.targetZ = tz;
            lag = Math.max(lag, Math.hypot(dx, dz));
        }
        return lag;
    }
}
