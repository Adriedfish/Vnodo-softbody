package com.bamng.core;

import com.antaurora.vettura.vehicle.VehicleLayout;
import com.antaurora.vettura.vehicle.physics.VehicleSpec;

import java.util.Locale;

/**
 * Headless check for the thing that is easy to misread as deformation:
 * Vettura's normal acceleration/braking pitch and roll.  A rigid pose
 * rotation must move the whole shell with the truck and leave the permanent
 * plastic field at zero.  If this fails, the shell is fighting its own target
 * and a normal nose-up/nose-down is being turned into damage.
 */
public final class BamngDrivePoseTest {
    private static final double PIVOT_Y = 0.82;

    public static void main(String[] args) {
        VehicleBody body = VehicleBody.create(VehicleLayout.T15, VehicleSpec.T15, PIVOT_Y);
        SoftBodyWorld world = body.world;
        world.gravityScale = 0.0;
        world.groundY = -100.0;
        world.damageUpdateEnabled = false;
        world.crashGateArmed = false;
        world.collisionBoxes.clear();

        for (SoftNode node : world.nodes) {
            node.velocity.set(0.0, 0.0, 0.0);
            node.targetX = node.position.x;
            node.targetY = node.position.y;
            node.targetZ = node.position.z;
        }

        System.out.printf(Locale.ROOT, "initialDrift=%.6f%n", world.maxDisplacementFromTargets());

        double maxSpeed = 0.0;
        double maxPlastic = 0.0;
        // Two full cycles of a 6 degree pitch plus a 3 degree roll.  This is
        // deliberately larger than normal road pitch so a small residual is
        // visible instead of being buried under the solver tolerance.
        for (int tick = 0; tick < 160; tick++) {
            double phase = tick * Math.PI / 40.0;
            double pitch = Math.toRadians(6.0) * Math.sin(phase);
            double roll = Math.toRadians(3.0) * Math.sin(phase * 0.5);
            rotatePose(world, pitch, roll);
            for (SoftNode node : world.nodes) {
                node.velocity.set(0.0, 0.0, 0.0);
            }
            world.step(0.05, Math.max(1, world.recommendedSubsteps(0.05)));
            maxSpeed = Math.max(maxSpeed, world.maxSpeed());
            maxPlastic = Math.max(maxPlastic, world.panelPlasticDepth());
            if (maxSpeed > 10.0 && tick < 3) {
                SoftNode worst = null;
                for (SoftNode node : world.nodes) {
                    if (node.velocity.length() > 10.0 && (worst == null
                            || node.velocity.length() > worst.velocity.length())) {
                        worst = node;
                    }
                }
                if (worst != null) {
                    System.out.printf(Locale.ROOT,
                            "pose spike tick=%d part=%s group=%s anchored=%s speed=%.3f pos=%.2f,%.2f,%.2f%n",
                            tick, worst.part, worst.group0, worst.anchored, worst.velocity.length(),
                            worst.position.x, worst.position.y, worst.position.z);
                }
            }
        }

        System.out.printf(Locale.ROOT,
                "DRIVE POSE OK ticks=160 maxSpeed=%.6f maxPlastic=%.9f broken=%d%n",
                maxSpeed, maxPlastic, world.damage.brokenBeamCount());

        check(maxPlastic < 0.002,
                "normal pitch/roll must not create permanent plastic, got " + maxPlastic);
        check(maxSpeed < 0.5,
                "normal pitch/roll must stay a rigid pose, maxSpeed=" + maxSpeed);
        check(!world.hasNaN(), "normal pitch/roll must stay finite");
        check(world.damage.brokenBeamCount() == 0,
                "normal pitch/roll must not break beams");
        System.out.println("BamngDrivePoseTest OK");
    }

    private static void rotatePose(SoftBodyWorld world, double pitch, double roll) {
        double cp = Math.cos(pitch);
        double sp = Math.sin(pitch);
        double cr = Math.cos(roll);
        double sr = Math.sin(roll);
        for (SoftNode node : world.nodes) {
            rotatePoint(node.position, cp, sp, cr, sr);
            rotatePoint(node.previous, cp, sp, cr, sr);
            double[] target = rotateValues(node.targetX, node.targetY, node.targetZ,
                    cp, sp, cr, sr);
            node.targetX = target[0];
            node.targetY = target[1];
            node.targetZ = target[2];
        }
    }

    private static void rotatePoint(Vec3 point, double cp, double sp,
                                    double cr, double sr) {
        double[] out = rotateValues(point.x, point.y, point.z, cp, sp, cr, sr);
        point.x = out[0];
        point.y = out[1];
        point.z = out[2];
    }

    private static double[] rotateValues(double x, double y, double z,
                                         double cp, double sp, double cr, double sr) {
        double localY = y - PIVOT_Y;
        double pitchY = localY * cp - z * sp;
        double pitchZ = localY * sp + z * cp;
        double rollX = x * cr - pitchY * sr;
        double rollY = x * sr + pitchY * cr;
        return new double[]{rollX, PIVOT_Y + rollY, pitchZ};
    }

    private static void check(boolean condition, String message) {
        if (!condition) {
            throw new AssertionError(message);
        }
    }
}
