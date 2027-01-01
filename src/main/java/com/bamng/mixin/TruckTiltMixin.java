package com.bamng.mixin;

import com.antaurora.vettura.vehicle.PickupTruckEntity;
import com.antaurora.vettura.vehicle.VehicleLayout;
import com.bamng.client.BamngVetturaPhysicsClient;
import com.bamng.core.BcTiltBoxes;
import java.util.List;
import net.minecraft.world.phys.AABB;
import org.joml.Quaternionf;
import org.spongepowered.asm.mixin.*;
import org.spongepowered.asm.mixin.injection.*;
import org.spongepowered.asm.mixin.injection.callback.CallbackInfo;

@Mixin(value = PickupTruckEntity.class, remap = false)
public abstract class TruckTiltMixin {
    @Shadow private float boxYaw;
    @Unique private Quaternionf vnodo$pose;
    @Unique private int vnodo$boxSize;

    @Inject(method="refreshBoxes", at=@At("HEAD"), remap=false)
    private void vnodo$refresh(CallbackInfo ci) {
        PickupTruckEntity truck = (PickupTruckEntity)(Object)this;
        Quaternionf pose = null;
        if (BamngVetturaPhysicsClient.isActive(truck)) {
            Quaternionf q = truck.orientation(1, new Quaternionf()).normalize();
            if (q.isFinite()) pose = q;
        }
        // Refresh even on level ground and on stationary resolution changes.
        int size=com.bamng.core.VnodoConfig.boxMillimeters();
        if (size!=vnodo$boxSize || !java.util.Objects.equals(pose, vnodo$pose)) {
            vnodo$boxSize=size;
            vnodo$pose = pose;
            boxYaw = Float.NaN;
        }
    }

    @Inject(method="strip", at=@At("HEAD"), cancellable=true, remap=false)
    private void vnodo$strip(VehicleLayout.Box box, List<AABB> out, CallbackInfo ci) {
        if (vnodo$pose == null) return;
        PickupTruckEntity truck = (PickupTruckEntity)(Object)this;
        BcTiltBoxes.append(box, vnodo$pose, truck.getX(), truck.getY(), truck.getZ(), out);
        ci.cancel();
    }
}
