package com.bamng.core;

import com.antaurora.vettura.vehicle.PickupTruckEntity;
import com.antaurora.vettura.vehicle.VehicleDamage;
import com.antaurora.vettura.vehicle.physics.VehicleSpec;
import org.joml.Quaternionfc;
import org.joml.Vector3f;

import java.util.List;
import java.util.Set;

/**
 * T15-specific part linkage.
 *
 * <p>Vettura owns the visible truck and its authored parts.  Vnodo owns the
 * deformable shell.  This class is the only place that knows both naming
 * systems: a Vnodo break group such as {@code wheel_fl} is also Vettura's
 * {@link VehicleDamage.Part#WHEEL_FL}.  It does not build a universal adapter;
 * it hard-codes the eight parts Vettura actually authored for T15.</p>
 */
public final class T15Linkage {
    public record PartLink(String group, VehicleDamage.Part part) {
    }

    public static final List<PartLink> PARTS = List.of(
            new PartLink("wheel_fl", VehicleDamage.Part.WHEEL_FL),
            new PartLink("wheel_fr", VehicleDamage.Part.WHEEL_FR),
            new PartLink("wheel_rl", VehicleDamage.Part.WHEEL_RL),
            new PartLink("wheel_rr", VehicleDamage.Part.WHEEL_RR),
            new PartLink("hood", VehicleDamage.Part.HOOD),
            new PartLink("tailgate", VehicleDamage.Part.TAILGATE),
            new PartLink("door_l", VehicleDamage.Part.DOOR_L),
            new PartLink("door_r", VehicleDamage.Part.DOOR_R)
    );

    private T15Linkage() {
    }

    public static VehicleDamage.Part part(String group) {
        for (PartLink link : PARTS) {
            if (link.group.equals(group)) {
                return link.part;
            }
        }
        return null;
    }

    /**
     * Put every tire node back under Vettura's real hub, including suspension
     * travel and front steer.  The offset is written as a spawn-frame local
     * vector, because the existing poseDelta path already rotates local
     * vectors by the truck's current complete orientation.
     */
    public static void updateWheelLocals(VehicleBody body, PickupTruckEntity truck,
                                         Quaternionfc spawnOrient) {
        if (body == null || !body.t15 || truck == null) {
            return;
        }
        VehicleSpec spec = truck.spec();
        Vector3f out = new Vector3f();
        for (SoftTire tire : body.tires) {
            int wheel = tire.wheelIndex;
            if (wheel < 0 || wheel >= spec.wheels) {
                continue;
            }
            double hubForward = -spec.hubZ[wheel];
            double hubLateral = spec.hubX[wheel];
            double hubUp = spec.hubY + truck.wheelTravel(wheel, 1.0F);
            double steer = spec.steered[wheel] ? truck.steerAngle(1.0F) : 0.0;
            double cos = Math.cos(steer);
            double sin = Math.sin(steer);
            for (int i = 0; i < tire.ring.length; i++) {
                updateTireNode(body, tire.ring[i], tire, hubForward, hubLateral,
                        hubUp, cos, sin, spawnOrient, out);
            }
            updateTireNode(body, tire.hubA, tire, hubForward, hubLateral,
                    hubUp, cos, sin, spawnOrient, out);
            updateTireNode(body, tire.hubB, tire, hubForward, hubLateral,
                    hubUp, cos, sin, spawnOrient, out);
        }
    }

    private static void updateTireNode(VehicleBody body, int index, SoftTire tire,
                                       double hubForward, double hubLateral, double hubUp,
                                       double cos, double sin,
                                       Quaternionfc spawnOrient, Vector3f out) {
        if (index < 0 || index >= body.world.nodes.size()) {
            return;
        }
        SoftNode node = body.world.nodes.get(index);
        // Authored offset inside the tire, in the same X=forward / Z=lateral
        // lattice frame as the tire itself.
        double df = node.rest.x - tire.centerForward;
        double dr = node.rest.z - tire.centerLateral;
        double du = node.rest.y - tire.centerUp;
        double steeredF = df * cos + dr * sin;
        double steeredR = -df * sin + dr * cos;
        double forward = hubForward + steeredF;
        double lateral = hubLateral + steeredR;
        double up = hubUp + du;
        // Vettura's model frame is X=lateral, Y=up, Z=-forward.  local is a
        // spawn-world offset, so rotate the model vector by spawnOrient once;
        // updateTargets() applies the live pose delta afterwards.
        out.set((float) lateral, (float) up, (float) (-forward));
        spawnOrient.transform(out);
        node.localX = out.x;
        node.localY = out.y;
        node.localZ = out.z;
    }

    /**
     * Reflect Vettura part loss into the soft shell.  Without this a detached
     * authored wheel still had a welded soft tire tether, and a removed door
     * still had its proxy mounted to the cab.
     */
    public static void syncVetturaLoss(VehicleBody body, PickupTruckEntity truck,
                                       Set<String> alreadySynced) {
        if (body == null || !body.t15 || truck == null) {
            return;
        }
        for (PartLink link : PARTS) {
            if (alreadySynced.contains(link.group)) {
                continue;
            }
            if (truck.damage().lost(link.part)) {
                body.world.damage.breakGroupHard(link.group);
                alreadySynced.add(link.group);
            }
        }
    }

    /**
     * A panel with surviving mounts remains attached. Explicit server
     * part loss still severs the remaining welds in syncVetturaLoss.
     */
    public static void onBeamBroken(VehicleBody body, SoftBeam beam) {
        if (body == null || !body.t15 || beam == null) {
            return;
        }
        if (body.isT15HoodMount(beam) && body.world.beams.stream()
                .noneMatch(other -> !other.broken && body.isT15HoodMount(other))) {
            body.world.damage.breakGroupHard("hood");
        }
        if (body.isT15Tailgate(beam) && body.world.beams.stream().noneMatch(other ->
                !other.broken && ("tailgate".equals(body.world.nodes.get(other.a).part)
                        != "tailgate".equals(body.world.nodes.get(other.b).part)))) {
            body.world.damage.breakGroupHard("tailgate");
        }
        // A severed wheel tether is a real part-loss event: ask the authored
        // VehicleDamage to drop that corner too, otherwise the wheel visibly
        // leaves the shell while Vettura still has it mounted.
        if (beam.breakGroups != null) {
            for (String group : beam.breakGroups) {
                if (group != null && group.startsWith("wheel")) {
                    body.world.damage.breakGroupHard(group);
                }
            }
        }
    }
}
