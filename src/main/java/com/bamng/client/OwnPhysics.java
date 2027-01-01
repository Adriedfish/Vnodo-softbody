package com.bamng.client;

import com.antaurora.vettura.vehicle.PickupTruckEntity;
import com.antaurora.vettura.vehicle.physics.VehiclePhysics;
import com.bamng.core.BcKernel;
import com.bamng.core.BcVehicle;
import com.bamng.core.ShellVehicle;
import com.bamng.core.VnodoConfig;
import com.bamng.core.VetturaBridge;
import org.joml.Vector3d;

import java.util.Collections;
import java.util.Set;
import java.util.WeakHashMap;

/**
 * Vnodo's own vehicle physics in the game: {@link ShellVehicle} replaces the
 * Vettura rigid body for a truck.
 *
 * <p>When a {@link VehiclePhysics} is owned, Vettura's {@code VehiclePhysics.tick}
 * is cancelled (see the mixin) and this class steps our chassis from the
 * driver's throttle/brake/steer, then writes the state back through
 * {@link VetturaBridge} so Vettura's own place() / network sync / hull damage
 * keep working against our pose.</p>
 */
public final class OwnPhysics {
    private static final Set<VehiclePhysics> OWNED =
            Collections.newSetFromMap(new WeakHashMap<>());
    /** 20 Hz tick, the same rate Vettura's VehiclePhysics uses. */
    public static final double DT = 0.05;

    /**
     * On by default (no JVM flag needed).  Switch it off in the Vnodo settings
     * screen or config/vnodo-client.properties (own_physics=false);
     * -Dvnodo.own.physics=false overrides.
     */
    public static boolean enabled() {
        String override = System.getProperty("vnodo.own.physics");
        if (override != null) {
            return !"false".equalsIgnoreCase(override);
        }
        // bc_physics is its own switch: it needs the own-physics step (the
        // BcVehicle truss is created inside OwnPhysics.create) even when the old
        // "自己的物理" toggle is off.
        return com.bamng.core.VnodoConfig.ownPhysics() || com.bamng.core.VnodoConfig.bcPhysics();
    }

    public static boolean owns(VehiclePhysics physics) {
        return OWNED.contains(physics);
    }

    public static void forget(VehiclePhysics physics) {
        OWNED.remove(physics);
        VetturaBridge.takeInput(physics);
    }

    private static final java.lang.reflect.Method PLACE_METHOD = findPlace("place");
    private static final java.lang.reflect.Method PLACE_PARTS = findPlace("placeParts");

    private static java.lang.reflect.Method findPlace(String name) {
        try {
            java.lang.reflect.Method m = PickupTruckEntity.class.getDeclaredMethod(name);
            m.setAccessible(true);
            return m;
        } catch (Throwable missing) {
            return null;
        }
    }

    /**
     * Put the entity at our pose right away, the way Vettura's own place()
     * does it (position, yaw, steering, wheel travel/spin, AND the orientation
     * quaternion the renderer/shell target pass read).  Calling setPos/setYRot
     * alone left the quaternion one tick behind, which at a 0.9 rad/s yaw rate
     * is a 2.6 degree twist per tick in the shell targets.
     */
    static void placeEntity(PickupTruckEntity truck, VehiclePhysics physics) {
        // ClientTick.END runs after vanilla has positioned the passengers.
        // Vettura positions each rider's EYE at a point in the truck frame.
        // Keep that exact point (including seat/door animation) on the new
        // pose. Repeating positionRider would also apply its yaw delta twice.
        var riders = truck.getPassengers();
        if (riders.isEmpty()) {
            placeTruck(truck, physics);
            return;
        }
        double[][] eyes = new double[riders.size()][];
        for (int i = 0; i < riders.size(); i++) {
            eyes[i] = truck.local(riders.get(i).getEyePosition());
        }
        placeTruck(truck, physics);
        for (int i = 0; i < riders.size(); i++) {
            var rider = riders.get(i);
            if (rider.getVehicle() != truck) continue;
            double[] local = eyes[i];
            var eye = truck.point(local[0], local[1], local[2]);
            // Leave the previous tick intact for the same interpolation as the truck.
            if (Double.isFinite(eye.x + eye.y + eye.z))
                rider.setPos(eye.x, eye.y - rider.getEyeHeight(), eye.z);
        }
    }

    private static void placeTruck(PickupTruckEntity truck, VehiclePhysics physics) {
        if (PLACE_METHOD != null) {
            try {
                PLACE_METHOD.invoke(truck);
                // Entity.tick positioned the multipart boxes on the old pose.
                if (PLACE_PARTS != null) PLACE_PARTS.invoke(truck);
                return;
            } catch (Throwable failed) {
                // fall through: still give the entity the right position/yaw
            }
        }
        Vector3d origin = VetturaBridge.origin(physics);
        if (Double.isFinite(origin.x + origin.y + origin.z)) {
            truck.setPos(origin.x, origin.y, origin.z);
            truck.setYRot(VetturaBridge.yawDegrees(physics));
        }
    }

    /**
     * Two-way coupling (patch): the shell's own wall / vehicle contact impulses
     * recorded by the soft solver this tick are applied to our chassis at their
     * centre of pressure (VetturaBridge.applyShellContactImpulses), so the shell
     * pressing on a wall pushes the truck away from it.
     */
    public void applyShellReaction(com.bamng.core.SoftBodyWorld soft) {
        if (soft == null) {
            return;
        }
        double scale = Double.parseDouble(System.getProperty("vnodo.shell.reaction", "1.0"));
        double applied = com.bamng.core.VetturaBridge.applyShellContactImpulses(
                this.car, soft, scale);
        if (applied > 0.0) {
            VnodoTrace.event("shell.reaction", "impulse=" + String.format(java.util.Locale.ROOT,
                    "%.1f N s (scale %.2f)", applied, scale));
        }
    }
    private final ShellVehicle car;
    /** P5 experimental soft-body vehicle (bc_physics=true). */
    private final Vector3d previousOrigin=new Vector3d();
    private BcInGame bcVehicle;

    public BcVehicle bcPose() {
        return this.bcVehicle == null ? null : this.bcVehicle.vehicle;
    }

    public BcKernel bcKernel() {
        return this.bcVehicle == null ? null : this.bcVehicle.kernel;
    }

    com.bamng.core.VoxelSnapshot snapshot() {
        return bcVehicle.snapshot;
    }

    private OwnPhysics(ShellVehicle car) {
        this.car = car;
    }

    /** Build from the Vettura vehicle physics and the truck's world. */
    public static OwnPhysics create(PickupTruckEntity truck, VehiclePhysics physics) {
        ShellVehicle car = VetturaBridge.create(physics);
        car.world = new MinecraftShellWorld(truck.level(), truck);
        OWNED.add(physics);
        OwnPhysics own = new OwnPhysics(car);
        if (VnodoConfig.bcPhysics()) {
            own.bcVehicle = BcInGame.create(truck, physics.spec);
        }
        return own;
    }

    /** One 20 Hz tick: inputs -> our chassis -> write back into Vettura's state. */
    public void step(PickupTruckEntity truck, VehiclePhysics physics,
                     float throttle, float brake, float steer, com.bamng.core.BcShell shell,
                     org.joml.Quaternionf spawn, org.joml.Quaternionf previous) {
        // Refuse to drive a truck whose physics was swapped underneath us.
        if (!OWNED.contains(physics)) {
            OWNED.add(physics);
        }
        // live toggle of the experimental bc_physics setting
        if (VnodoConfig.bcPhysics() && this.bcVehicle == null) {
            this.bcVehicle = BcInGame.create(truck, physics.spec);
        } else if (!VnodoConfig.bcPhysics() && this.bcVehicle != null) {
            this.bcVehicle = null;
        }
        this.car.brakeInput = brake;
        // The bridge's steer is left - right (left key = +1), while the chassis
        // (like Vettura's own VehicleInput.steer) is right-positive: +z is the
        // vehicle's right in our mapping (ours z = Vettura +X).  Negate it or
        // A/D would be swapped in the cab.
        this.car.steerInput = -steer * this.car.maxSteer;

        // --- Vettura drivetrain patch: engine / gearbox / ignition stay live.
        // Same call order VehiclePhysics uses.  The player starts the engine the
        // Vettura way (ignition key); while it runs the pedal drives rpm, gears
        // and the wheel force, and our chassis takes that force as its drive.
        com.antaurora.vettura.vehicle.physics.Drivetrain dt = physics.drivetrain;
        com.antaurora.vettura.vehicle.physics.VehicleInput vin = VetturaBridge.takeInput(physics);
        if (vin == null && net.minecraft.client.Minecraft.getInstance().player != null
                && net.minecraft.client.Minecraft.getInstance().player.getVehicle() == truck) {
            vin = PickupTruckEntity.clientInput != null ? PickupTruckEntity.clientInput.get() : null;
        }
        double drive = 0.0;
        double radius = this.car.wheels[0].radius;
        // in bc mode the rigid ShellVehicle is not stepped, so its speed is
        // stale: the drivetrain must see the soft-body vehicle speed instead
        double fs = this.bcVehicle != null
                ? this.bcVehicle.vehicle.speedForward : this.car.forwardSpeed();
        int drivenCount = 0;
        for (ShellVehicle.Wheel wh : this.car.wheels) {
            if (wh.driven) {
                drivenCount++;
            }
        }
        if (vin != null && dt != null) {
            vin = dt.direction(vin, fs);
            // The automatic reverse selector swaps the pedal meanings.
            // Applying the original S key as brake as well stalls reverse.
            if (bcVehicle != null) brake = vin.brake();
            double wheelSpeed = this.bcVehicle == null ? fs / radius
                    : bcVehicle.axleSpeed();
            int before = dt.gear;
            if (bcVehicle!=null) vin=bcVehicle.assist.shiftInput(dt,physics.spec,vin,fs,wheelSpeed);
            dt.controls(vin, fs, wheelSpeed);
            if (bcVehicle != null) BcInGame.holdUpshift(dt,before,physics.spec.shiftTime);
            double clutchTorque = dt.clutchTorque(wheelSpeed, DT, fs);
            drive = dt.wheelForce(clutchTorque);
            if (bcVehicle!=null) drive=bcVehicle.launch.apply(drive,fs,brake,
                    dt.running && dt.pedal>0 && drive*dt.gear>0);
            // The pedal is already inside `drive`: hand the chassis the force,
            // not the raw key state.
            this.car.throttle = 1.0;
            this.car.driveTorque = drivenCount > 0 ? drive * radius / drivenCount : 0.0;
            VnodoTrace.put("drive", String.format(java.util.Locale.ROOT,
                    "run=%b gear=%d rpm=%.0f F=%.0f ct=%.0f",
                    dt.running, dt.gear, dt.rpm(), drive, clutchTorque));
        } else {
            this.car.throttle = throttle;
        }
        if (this.bcVehicle != null) {
            // P5 experimental path: soft body = vehicle (truss + pressure wheels)
            VnodoTrace.stage("bc.step");
            // The entity can be interpolated by Vettura before ClientTick.END.
            // Keep the prior committed truss pose for interpolation, including
            // while parked, so the renderer and multipart boxes share a frame.
            VetturaBridge.writeBackSoft(bcVehicle.vehicle,physics);
            physics.origin(previousOrigin);
            this.bcVehicle.step(truck, physics, drive, brake, -steer,shell,spawn,previous);
            truck.xo=truck.xOld=previousOrigin.x;
            truck.yo=truck.yOld=previousOrigin.y;
            truck.zo=truck.zOld=previousOrigin.z;
            // keep the Vettura engine/gearbox state machine alive in bc mode
            // (the old path did this after its rigid step)
            if (vin != null && dt != null) {
                dt.engine(dt.clutchFor(drive), DT, fs);
                dt.endTick();
            }
            VnodoTrace.stage("own.place");
            placeEntity(truck, physics);
            if (truck.tickCount%20==0) {
                var origin=VetturaBridge.origin(physics);
                VnodoTrace.put("sync",String.format(java.util.Locale.ROOT,
                        "poseError=%.6f travel=%.4f/%.4f/%.4f/%.4f",
                        origin.distance(truck.getX(),truck.getY(),truck.getZ()),
                        physics.travel[0],physics.travel[1],physics.travel[2],physics.travel[3]));
            }
            VnodoTrace.put("bc", String.format(java.util.Locale.ROOT,
                    "com=%.2f/%.2f/%.2f vF=%.2f yaw=%.3f",
                    this.bcVehicle.vehicle.comX, this.bcVehicle.vehicle.comY,
                    this.bcVehicle.vehicle.comZ, this.bcVehicle.vehicle.speedForward,
                    this.bcVehicle.vehicle.yaw));
            return;
        }
        VnodoTrace.stage("own.step");
        this.car.step(DT);
        if (vin != null && dt != null) {
            dt.engine(dt.clutchFor(drive), DT, fs);
            dt.endTick();
        }
        VnodoTrace.stage("own.writeBack");
        VetturaBridge.writeBack(this.car, physics);
        VnodoTrace.stage("own.place");
        // Put the entity at the new pose right away so this same tick's shell
        // target pass sees the fresh position, yaw and orientation.
        placeEntity(truck, physics);
        VnodoTrace.put("own", String.format(java.util.Locale.ROOT,
                "com=%.2f/%.2f/%.2f v=%.1f/%.1f/%.1f yaw=%.1f pitch=%.1f roll=%.1f steer=%.2f loads=%.0f/%.0f/%.0f/%.0f",
                this.car.com.x, this.car.com.y, this.car.com.z,
                this.car.v.x, this.car.v.y, this.car.v.z,
                Math.toDegrees(this.car.yaw), Math.toDegrees(this.car.pitch),
                Math.toDegrees(this.car.roll), this.car.steerInput,
                this.car.wheels[0].load, this.car.wheels[1].load,
                this.car.wheels[2].load, this.car.wheels[3].load));
    }
}
