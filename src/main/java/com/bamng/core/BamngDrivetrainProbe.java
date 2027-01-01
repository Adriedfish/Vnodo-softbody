package com.bamng.core;

import com.antaurora.vettura.vehicle.physics.Drivetrain;
import com.antaurora.vettura.vehicle.physics.VehicleInput;
import com.antaurora.vettura.vehicle.physics.VehicleSpec;

import java.util.Locale;

/**
 * Headless check of the drivetrain patch: the same call order OwnPhysics uses
 * (direction / controls / clutchTorque / wheelForce / engine / endTick) on
 * Vettura's own Drivetrain with the real T15 spec: hold ignition, pedal,
 * expect the engine to start, gears to engage and the wheel force to appear
 * and fade at the spec top speed.
 */
public final class BamngDrivetrainProbe {
    public static void main(String[] args) {
        VehicleSpec spec = VehicleSpec.T15;
        Drivetrain dt = new Drivetrain(spec);
        dt.autoShift = true;
        double fs = 0.0;
        double radius = spec.radius;
        int driven = 0;
        for (int i = 0; i < spec.wheels; i++) {
            if (spec.driven[i]) {
                driven++;
            }
        }
        boolean started = false;
        double peakForce = 0.0;
        int topGear = 0;
        double topSpeed = 0.0;
        for (int t = 0; t < 600; t++) {
            boolean key = t < 60;                 // hold ignition 3 s
            boolean pedal = t >= 50;              // then throttle
            VehicleInput in = new VehicleInput(pedal ? 1.0f : 0.0f, 0.0f, 0.0f, false, 0, false,
                    key || pedal, true, true);
            in = dt.direction(in, fs);
            dt.controls(in, fs, fs / radius);
            double ct = dt.clutchTorque(fs / radius, 0.05, fs);
            double drive = dt.wheelForce(ct);
            dt.engine(dt.clutchFor(drive), 0.05, fs);
            dt.endTick();
            fs += (driven > 0 ? drive / driven : drive) * 2.0 / spec.mass * 0.05;
            started |= dt.running;
            peakForce = Math.max(peakForce, drive);
            topGear = Math.max(topGear, dt.gear);
            topSpeed = Math.max(topSpeed, fs);
            if (t % 60 == 0) {
                System.out.println(String.format(Locale.ROOT,
                        "t=%d running=%b ign=%d rpm=%.0f gear=%d clutch=%.1f force=%.0f v=%.1f",
                        t, dt.running, dt.ignition, dt.rpm(), dt.gear, ct, drive, fs));
            }
        }
        boolean pass = started && topGear >= 2 && peakForce > 1000.0
                && topSpeed > 0.7 * topSpeed(spec);
        System.out.println(String.format(Locale.ROOT,
                "DRIVETRAIN %s started=%b topGear=%d peakForce=%.0f topSpeed=%.1f (spec %.1f)",
                pass ? "PASS" : "FAIL", started, topGear, peakForce, topSpeed, topSpeed(spec)));
    }

    private static double topSpeed(VehicleSpec spec) {
        return spec.topSpeed;
    }
}
