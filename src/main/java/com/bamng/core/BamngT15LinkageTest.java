package com.bamng.core;

import com.antaurora.vettura.vehicle.VehicleDamage;
import com.antaurora.vettura.vehicle.VehicleLayout;
import com.antaurora.vettura.vehicle.physics.VehicleSpec;

/**
 * Headless check for the T15-specific linkage names and geometry.  It does
 * not start Minecraft or Vettura's renderer; it only proves the shell owns
 * the same eight authored part names and that the tire centres use the
 * corrected forward/lateral axes.
 */
public final class BamngT15LinkageTest {
    private BamngT15LinkageTest() {
    }

    public static void main(String[] args) {
        VehicleBody body = VehicleBody.create(VehicleLayout.T15, VehicleSpec.T15, 0.82);
        if (!body.t15) {
            throw new IllegalStateException("T15 body was not marked as T15");
        }
        if (body.doors.size() != 2) {
            throw new IllegalStateException("expected two door leaves, got " + body.doors.size());
        }
        if (body.tires.size() != 4) {
            throw new IllegalStateException("expected four tires, got " + body.tires.size());
        }
        for (VehicleBody.DoorPanel door : body.doors) {
            if (door.nodes.length != 9 || door.hingeNodes.length != 3) {
                throw new IllegalStateException("door proxy shape is wrong for " + door.group);
            }
            if (!body.world.damage.parts.visible(door.group)) {
                throw new IllegalStateException("door group not registered: " + door.group);
            }
        }
        VehicleSpec spec = VehicleSpec.T15;
        for (SoftTire tire : body.tires) {
            int i = tire.wheelIndex;
            double expectedForward = -spec.hubZ[i];
            double expectedLateral = spec.hubX[i];
            if (Math.abs(tire.centerForward - expectedForward) > 1.0e-9
                    || Math.abs(tire.centerLateral - expectedLateral) > 1.0e-9) {
                throw new IllegalStateException("tire axis mismatch at wheel " + i
                        + " got (" + tire.centerForward + "," + tire.centerLateral
                        + ") expected (" + expectedForward + "," + expectedLateral + ")");
            }
            if (Math.abs(tire.centerUp - spec.hubY) > 1.0e-9) {
                throw new IllegalStateException("tire height mismatch at wheel " + i);
            }
        }
        if (T15Linkage.part("wheel_fl") != VehicleDamage.Part.WHEEL_FL
                || T15Linkage.part("door_r") != VehicleDamage.Part.DOOR_R
                || T15Linkage.part("hood") != VehicleDamage.Part.HOOD
                || T15Linkage.part("tailgate") != VehicleDamage.Part.TAILGATE) {
            throw new IllegalStateException("Vettura part name mapping is wrong");
        }
        body.world.damage.breakGroupHard("door_l");
        if (body.world.damage.parts.visible("door_l")) {
            throw new IllegalStateException("door_l did not detach");
        }
        body.world.damage.breakGroupHard("wheel_fl");
        if (body.world.damage.parts.visible("wheel_fl")) {
            throw new IllegalStateException("wheel_fl did not detach");
        }
        System.out.printf(java.util.Locale.ROOT,
                "T15 LINKAGE OK doors=%d nodes=%d beams=%d tires=%d%n",
                body.doors.size(), body.world.nodes.size(),
                body.world.beams.size(), body.tires.size());
    }
}
