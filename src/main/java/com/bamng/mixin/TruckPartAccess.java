package com.bamng.mixin;

import com.antaurora.vettura.vehicle.PickupTruckEntity;
import org.spongepowered.asm.mixin.Mixin;
import org.spongepowered.asm.mixin.gen.Accessor;

/** Section center used by PickupTruckEntity.placeParts, before world transforms. */
@Mixin(value = PickupTruckEntity.Part.class, remap = false)
public interface TruckPartAccess {
    @Accessor(value = "forward", remap = false)
    double vnodo$forward();
}
