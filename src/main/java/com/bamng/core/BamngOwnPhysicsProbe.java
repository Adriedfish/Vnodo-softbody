package com.bamng.core;

import com.antaurora.vettura.vehicle.physics.VehicleSpec;
import org.joml.Quaterniond;
import org.joml.Vector3d;

import java.util.Locale;

/**
 * Headless check of the in-game own-physics path without Minecraft:
 * the T15 VehicleSpec is mapped by the same {@link ShellVehicle#fromSpec}
 * used by the game bridge, driven with throttle/steer/brake inputs, and the
 * pose written back the same way (q_v = q_o * rotateY(-90 deg)).
 */
public final class BamngOwnPhysicsProbe {
    private static final double DT = 0.05;

    public static void main(String[] args) {
        VehicleSpec spec = VehicleSpec.T15;
        System.out.println(String.format(Locale.ROOT,
                "spec: mass=%.0f com=(%.2f %.2f %.2f) hubY=%.2f radius=%.2f wheelbase=%.2f track=%.2f bump=%.2f droop=%.2f maxSteer=%.2f",
                spec.mass, spec.comX, spec.comY, spec.comZ, spec.hubY, spec.radius,
                spec.wheelbase, spec.track, spec.bump, spec.droop, spec.maxSteer));

        ShellVehicle car = ShellVehicle.fromSpec(spec);
        car.world = new ShellTestWorld();
        car.resetState();
        System.out.println(String.format(Locale.ROOT,
                "mapped: frontAxle=%.2f rearAxle=%.2f track=%.2f cg=%.2f driveTorque=%.0f spring=%.0f damping=%.0f driven=[%b %b %b %b] front=[%b %b %b %b]",
                car.frontAxle, car.rearAxle, car.track, car.cgHeight, car.driveTorque,
                car.suspensionStiffness, car.suspensionDamping,
                car.wheels[0].driven, car.wheels[1].driven, car.wheels[2].driven, car.wheels[3].driven,
                car.wheels[0].front, car.wheels[1].front, car.wheels[2].front, car.wheels[3].front));

        double hx0 = Double.MAX_VALUE, hx1 = -Double.MAX_VALUE, hy0 = Double.MAX_VALUE, hy1 = -Double.MAX_VALUE;
        if (car.hullPoints != null) {
            for (int i = 0; i + 2 < car.hullPoints.length; i += 3) {
                hx0 = Math.min(hx0, car.hullPoints[i]);
                hx1 = Math.max(hx1, car.hullPoints[i]);
                hy0 = Math.min(hy0, car.hullPoints[i + 1]);
                hy1 = Math.max(hy1, car.hullPoints[i + 1]);
            }
        }
        System.out.println(String.format(Locale.ROOT,
                "hull points: %d  x=[%.2f %.2f] y=[%.2f %.2f] (relative to CG)",
                car.hullPoints == null ? 0 : car.hullPoints.length / 3, hx0, hx1, hy0, hy1));

        // wall crash using the Vettura hull directly
        ShellVehicle crashCar = ShellVehicle.fromSpec(spec);
        ShellTestWorld wallWorld = new ShellTestWorld();
        wallWorld.addBox(30.0, 0.0, -8.0, 31.0, 3.0, 8.0);
        crashCar.world = wallWorld;
        crashCar.resetState();
        double maxX = 0.0;
        for (int t = 0; t < 120; t++) {
            crashCar.throttle = 0.6;
            crashCar.step(DT);
            maxX = Math.max(maxX, crashCar.x);
        }
        System.out.println(String.format(Locale.ROOT,
                "wall (spec hull): chassis maxX=%.2f  hull front=%.2f  v=%.1f m/s",
                maxX, maxX + hx1, crashCar.forwardSpeed()));

        // settle
        for (int t = 0; t < 40; t++) {
            car.step(DT);
        }
        double y = car.y;
        System.out.println(String.format(Locale.ROOT,
                "settle: y=%.3f pitch=%.2f roll=%.2f loads=%.0f %.0f %.0f %.0f",
                y, Math.toDegrees(car.pitch), Math.toDegrees(car.roll),
                car.wheels[0].load, car.wheels[1].load, car.wheels[2].load, car.wheels[3].load));

        double x0 = car.x;
        double z0 = car.z;
        double vmax = 0.0;
        for (int t = 0; t < 120; t++) {
            car.throttle = 0.5;
            car.brakeInput = 0.0;
            car.steerInput = 0.0;
            car.step(DT);
            vmax = Math.max(vmax, car.forwardSpeed());
        }
        System.out.println(String.format(Locale.ROOT,
                "straight 6 s: dx=%.2f lateral=%.2f vmax=%.1f m/s yaw=%.2f deg pitch=%.2f",
                car.x - x0, car.z - z0, vmax, Math.toDegrees(car.yaw), Math.toDegrees(car.pitch)));

        double yaw0 = car.yaw;
        for (int t = 0; t < 60; t++) {
            car.throttle = 0.3;
            car.steerInput = 0.03;
            car.step(DT);
        }
        System.out.println(String.format(Locale.ROOT,
                "steer 0.03 rad 3 s: yaw %.1f -> %.1f (delta %.1f deg) v=%.1f",
                Math.toDegrees(yaw0), Math.toDegrees(car.yaw),
                Math.toDegrees(car.yaw - yaw0), car.forwardSpeed()));

        double vBefore = car.forwardSpeed();
        for (int t = 0; t < 200; t++) {
            car.throttle = 0.0;
            car.steerInput = 0.0;
            car.brakeInput = 1.0;
            car.step(DT);
            if (Math.hypot(car.vx, car.vz) < 0.05) {
                break;
            }
        }
        System.out.println(String.format(Locale.ROOT,
                "brake: %.1f -> %.2f m/s", vBefore, car.forwardSpeed()));

        // Same write-back as the game bridge: q_v = q_o * Q_M, and Vettura's
        // forward (-Z_v) / lateral (+X_v) must match our forward / left.
        Quaterniond qM = new Quaterniond().rotateY(-Math.PI / 2.0);
        Quaterniond qo = new Quaterniond(car.q);
        Quaterniond qv = new Quaterniond(qo).mul(qM);
        Vector3d ourFwd = qo.transform(new Vector3d(1, 0, 0));
        Vector3d vFwd = qv.transform(new Vector3d(0, 0, -1));
        Vector3d ourLeft = qo.transform(new Vector3d(0, 0, 1));
        Vector3d vLat = qv.transform(new Vector3d(1, 0, 0));
        double errFwd = ourFwd.distance(vFwd);
        double errLat = ourLeft.distance(vLat);
        System.out.println(String.format(Locale.ROOT,
                "write-back: forward err=%.6f lateral err=%.6f yaw_v=%.1f deg",
                errFwd, errLat, vetturaYaw(qv)));
        System.out.println(errFwd < 1.0e-6 && errLat < 1.0e-6
                ? "OWN PHYSICS MAPPING OK" : "OWN PHYSICS MAPPING FAIL");

        // ---- full throttle for 30 s: must stay under the spec top speed -----
        ShellVehicle topCar = ShellVehicle.fromSpec(spec);
        topCar.world = new ShellTestWorld();
        topCar.resetState();
        double topV = 0.0;
        for (int t = 0; t < 600; t++) {
            topCar.throttle = 1.0;
            topCar.step(DT);
            topV = Math.max(topV, topCar.forwardSpeed());
        }
        System.out.println(String.format(Locale.ROOT,
                "full throttle 30 s: vmax=%.1f m/s  spec.topSpeed=%.1f m/s  final=%.1f m/s",
                topV, spec.topSpeed, topCar.forwardSpeed()));

        // ---- bridge loop against a real Vettura VehiclePhysics object ------
        // The game bridge writes com/q/v/w into this object every tick and
        // Vettura place()/network sync call origin()/yaw()/capture() on it.
        // Drive here with our chassis and check those consumers stay sane.
        com.antaurora.vettura.vehicle.physics.VehiclePhysics vp =
                new com.antaurora.vettura.vehicle.physics.VehiclePhysics(spec);
        vp.reset(0.0, 0.0, 0.0, 0.0f);
        ShellVehicle bridgeCar = VetturaBridge.create(vp);
        bridgeCar.world = new ShellTestWorld();
        double speedAt6 = 0.0;
        boolean finite = true;
        double maxOriginYErr = 0.0;
        for (int t = 0; t < 240; t++) {
            boolean throttleOn = t < 120;
            bridgeCar.throttle = throttleOn ? 0.5 : 0.0;
            bridgeCar.brakeInput = throttleOn ? 0.0 : 1.0;
            bridgeCar.steerInput = 0.0;
            bridgeCar.step(DT);
            VetturaBridge.writeBack(bridgeCar, vp);
            Vector3d origin = VetturaBridge.origin(vp);
            float yaw = VetturaBridge.yawDegrees(vp);
            if (!Double.isFinite(origin.x + origin.y + origin.z) || !Float.isFinite(yaw)
                    || !Double.isFinite(vp.forwardSpeed())) {
                finite = false;
            }
            maxOriginYErr = Math.max(maxOriginYErr, Math.abs(origin.y));
            if (t == 119) {
                speedAt6 = vp.forwardSpeed();
            }
        }
        com.antaurora.vettura.vehicle.physics.VehicleState state = vp.capture();
        System.out.println(String.format(Locale.ROOT,
                "bridge loop: finite=%b speed@6s=%.1f m/s final speed=%.2f m/s max|origin.y|=%.3f yaw=%.1f deg captureFinite=%b",
                finite, speedAt6, vp.forwardSpeed(), maxOriginYErr, yawDeg(vp), state.finite()));
        System.out.println(finite && state.finite() && speedAt6 > 5.0
                ? "CLIENT BRIDGE OK" : "CLIENT BRIDGE FAIL");
    }

    private static double yawDeg(com.antaurora.vettura.vehicle.physics.VehiclePhysics vp) {
        return vp.yaw();
    }

    /** Vettura's physics.yaw(): atan2(-forward.x, forward.z) on its -Z forward. */
    private static double vetturaYaw(Quaterniond qv) {
        Vector3d a = qv.transform(new Vector3d(0, 0, -1));
        return Math.toDegrees(Math.atan2(-a.x, a.z));
    }
}
