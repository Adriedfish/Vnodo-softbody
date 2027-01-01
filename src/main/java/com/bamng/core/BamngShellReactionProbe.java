package com.bamng.core;

import com.antaurora.vettura.vehicle.VehicleLayout;
import com.antaurora.vettura.vehicle.physics.VehicleSpec;

import java.util.Locale;

/**
 * Two-way coupling probe (patch version): the shell's wall contact impulses
 * are fed to our chassis at their centre of pressure.  Drives a chassis into a
 * wall with the soft shell attached; scale 0 = one-way (old), 1 = patch on.
 */
public final class BamngShellReactionProbe {
    private static final double DT = 0.05;

    public static void main(String[] args) {
        run(0.0);
        run(1.0);
    }

    private static void run(double scale) {
        VehicleBody body = VehicleBody.create(VehicleLayout.T15, VehicleSpec.T15, 0.82);
        SoftBodyWorld world = body.world;
        world.groundY = 0.0;
        world.damageUpdateEnabled = false;
        world.clearCollisionBoxes();
        world.addCollisionBox(30.0, 0.0, -8.0, 31.0, 3.0, 8.0);

        int n = world.nodes.size();
        float[] lx = new float[n];
        float[] ly = new float[n];
        float[] lz = new float[n];
        for (SoftNode node : world.nodes) {
            lx[node.index] = (float) node.position.x;
            ly[node.index] = (float) node.position.y;
            lz[node.index] = (float) node.position.z;
        }

        ShellVehicle car = ShellVehicle.fromSpec(VehicleSpec.T15);
        car.world = new ShellTestWorld().addBox(30.0, 0.0, -8.0, 31.0, 3.0, 8.0);
        car.resetState();
        int substeps = Math.max(1, Math.min(60, world.recommendedSubsteps(DT)));

        double maxX = 0.0;
        double maxImpulse = 0.0;
        double totalImpulse = 0.0;
        int impulseTicks = 0;
        for (int t = 0; t < 150; t++) {
            car.throttle = 0.5;
            car.step(DT);
            applyPose(world, car, lx, ly, lz);
            world.step(DT, substeps);
            double applied = VetturaBridge.applyShellContactImpulses(car, world, scale);
            if (applied > 0.0) {
                impulseTicks++;
                totalImpulse += applied;
                maxImpulse = Math.max(maxImpulse, applied);
            }
            maxX = Math.max(maxX, car.x);
        }
        System.out.println(String.format(Locale.ROOT,
                "reaction=%.1f  maxX=%.2f  finalX=%.2f  v=%.2f  impulseTicks=%d  totalImpulse=%.0f  maxImpulse=%.0f N s",
                scale, maxX, car.x, car.forwardSpeed(), impulseTicks, totalImpulse, maxImpulse));
    }

    private static void applyPose(SoftBodyWorld world, ShellVehicle car,
                                  float[] lx, float[] ly, float[] lz) {
        double c = Math.cos(car.yaw);
        double s = Math.sin(car.yaw);
        for (SoftNode node : world.nodes) {
            double x = lx[node.index];
            double z = lz[node.index];
            double tx = car.x + c * x + s * z;
            double tz = car.z - s * x + c * z;
            double ty = ly[node.index];
            node.position.x = tx;
            node.position.y = ty;
            node.position.z = tz;
            node.previous.x = tx;
            node.previous.y = ty;
            node.previous.z = tz;
            node.targetX = tx;
            node.targetY = ty;
            node.targetZ = tz;
        }
    }
}
