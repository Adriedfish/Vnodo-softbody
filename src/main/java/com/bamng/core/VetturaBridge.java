package com.bamng.core;

import com.antaurora.vettura.vehicle.physics.VehiclePhysics;
import org.joml.Quaterniond;
import org.joml.Vector3d;

/**
 * Bridge between our chassis and a Vettura {@link VehiclePhysics} object.
 *
 * <p>Used by the in-game OwnPhysics runtime and by the headless probe, so the
 * exact production mapping is what gets tested.  Coordinate mapping: Vettura
 * body forward = -Z, lateral = +X; ours forward = +X, left = +Z, so
 * ours = (-z_v, y_v, x_v) and q_v = q_o * rotateY(-90 deg).  Body inertia maps
 * ix_v = iz_o, iy_v = iy_o, iz_v = ix_o (done in ShellVehicle.fromSpec).</p>
 */
public final class VetturaBridge {
    // The client can simulate several pickups per tick. Associate each input
    // with the physics instance that was actually cancelled, and consume once.
    private static final java.util.Map<VehiclePhysics, com.antaurora.vettura.vehicle.physics.VehicleInput>
            INPUTS = java.util.Collections.synchronizedMap(new java.util.WeakHashMap<>());

    public static void recordInput(VehiclePhysics physics, com.antaurora.vettura.vehicle.physics.VehicleInput in) {
        INPUTS.put(physics, in);
    }

    public static com.antaurora.vettura.vehicle.physics.VehicleInput takeInput(VehiclePhysics physics) {
        return INPUTS.remove(physics);
    }
    private static final Quaterniond Q_M = new Quaterniond().rotateY(-Math.PI / 2.0);

    private VetturaBridge() {
    }

    /** Build our chassis from Vettura's spec and copy its current state in. */
    public static ShellVehicle create(VehiclePhysics physics) {
        ShellVehicle car = ShellVehicle.fromSpec(physics.spec);
        car.com.set(physics.com);
        car.q.set(new Quaterniond(physics.q).mul(new Quaterniond(Q_M).conjugate()));
        car.v.set(physics.v);
        car.w.set(physics.w);
        int n = Math.min(car.wheels.length, physics.spinRate.length);
        for (int i = 0; i < n; i++) {
            car.wheels[i].omega = physics.spinRate[i];
        }
        return car;
    }

    /**
     * Write our state back into Vettura's object: com, q, v, w, steering, wheel
     * spin/travel/contact and the hull (so Vettura's place()/network sync and
     * its damage hull work against our pose).
     */
    public static void writeBack(ShellVehicle car, VehiclePhysics physics) {
        double[] hull = physics.hull != null ? physics.hull : physics.spec.hull;
        car.setVetturaHull(hull, physics.spec.comX, physics.spec.comY, physics.spec.comZ);

        physics.com.set(car.com);
        physics.q.set(new Quaterniond(car.q).mul(Q_M));
        physics.v.set(car.v);
        physics.w.set(car.w);
        physics.asleep = false;
        physics.steer = car.steerInput;
        int n = Math.min(physics.spinRate.length, car.wheels.length);
        for (int i = 0; i < n; i++) {
            ShellVehicle.Wheel wh = car.wheels[i];
            physics.spinRate[i] = wh.omega;
            physics.spin[i] = (physics.spin[i] + wh.omega * 0.05) % (Math.PI * 2.0);
            physics.travel[i] = wh.compression + physics.spec.staticCompression[i];
            physics.contact[i] = wh.contact;
            physics.wheelSteer[i] = wh.front ? car.steerInput : 0.0;
        }
    }

    /**
     * Two-way shell -> chassis coupling: the soft solver's wall / vehicle
     * contact impulses of the last step are applied to our chassis at their
     * centre of pressure.  Returns the total impulse magnitude applied (N s).
     * Only closingSpeed >= 1 m/s contacts count (a resting shell reports tiny
     * solver impulses every tick).
     */
    public static double applyShellContactImpulses(ShellVehicle car, SoftBodyWorld soft,
                                                   double scale) {
        if (car == null || soft == null || scale <= 0.0) {
            return 0.0;
        }
        double total = 0.0;
        double jx = 0.0, jy = 0.0, jz = 0.0;
        double px = 0.0, py = 0.0, pz = 0.0;
        int contacts = soft.stepContactImpulseCount();
        for (int i = 0; i < contacts; i++) {
            SoftBodyWorld.ContactImpulse imp = soft.stepContactImpulse(i);
            if (imp.closingSpeed < 1.0 || !Double.isFinite(imp.jx + imp.jy + imp.jz)) {
                continue;
            }
            double j = Math.sqrt(imp.jx * imp.jx + imp.jy * imp.jy + imp.jz * imp.jz);
            if (j <= 1.0e-7) {
                continue;
            }
            total += j;
            jx += imp.jx;
            jy += imp.jy;
            jz += imp.jz;
            px += imp.x * j;
            py += imp.y * j;
            pz += imp.z * j;
        }
        int foreign = soft.stepForeignImpulseCount();
        for (int i = 0; i < foreign; i++) {
            SoftBodyWorld.ContactImpulse imp = soft.stepForeignImpulse(i);
            if (imp.nodeIndex < 0 || imp.closingSpeed < 1.0
                    || !Double.isFinite(imp.jx + imp.jy + imp.jz)) {
                continue;
            }
            double j = Math.sqrt(imp.jx * imp.jx + imp.jy * imp.jy + imp.jz * imp.jz);
            if (j <= 1.0e-7) {
                continue;
            }
            total += j;
            jx += imp.jx;
            jy += imp.jy;
            jz += imp.jz;
            px += imp.x * j;
            py += imp.y * j;
            pz += imp.z * j;
        }
        if (total <= 1.0e-6) {
            return 0.0;
        }
        double cx = px / total, cy = py / total, cz = pz / total;
        double rx = cx - car.com.x, ry = cy - car.com.y, rz = cz - car.com.z;
        car.applyImpulse(jx * scale, jy * scale, jz * scale,
                (ry * jz - rz * jy) * scale, (rz * jx - rx * jz) * scale,
                (rx * jy - ry * jx) * scale);
        return total * scale;
    }
    /** Entity origin Vettura derives from the written com/q. */
    public static Vector3d origin(VehiclePhysics physics) {
        return physics.origin(new Vector3d());
    }

    /** Vettura's yaw (degrees) from the written q. */
    public static float yawDegrees(VehiclePhysics physics) {
        return physics.yaw();
    }

    /**
     * P5 compatibility: write a soft-body vehicle (BcVehicle) pose/velocity into
     * Vettura's physics object so Vettura place()/network/damage keep working.
     * Same conventions as writeBack(ShellVehicle): world com/v, q * Q_M.
     */
    public static void writeBackSoft(BcVehicle vehicle, VehiclePhysics physics) {
        physics.com.set(vehicle.comX, vehicle.comY, vehicle.comZ);
        physics.q.set(new Quaterniond(vehicle.qx, vehicle.qy, vehicle.qz, vehicle.qw).mul(Q_M));
        physics.v.set(vehicle.vx, vehicle.vy, vehicle.vz);
        physics.asleep = false;
    }
}
