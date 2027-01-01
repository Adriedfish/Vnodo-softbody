package com.bamng.mixin;

import com.antaurora.vettura.client.vehicle.VehiclePartRenderer;
import com.bamng.client.BamngPickupRenderer;
import net.minecraft.client.renderer.entity.EntityRenderer;
import org.spongepowered.asm.mixin.Mixin;
import org.spongepowered.asm.mixin.injection.At;
import org.spongepowered.asm.mixin.injection.ModifyVariable;

/** LooseParts.render falls back to an instanceof PickupTruckRenderer check.
 * Only unwrap that local lookup, leaving the dispatcher and truck unchanged. */
@Mixin(VehiclePartRenderer.class)
public abstract class VehiclePartRendererMixin {
    @ModifyVariable(method = "render(Lcom/antaurora/vettura/vehicle/VehiclePartEntity;FF"
            + "Lcom/mojang/blaze3d/vertex/PoseStack;Lnet/minecraft/client/renderer/MultiBufferSource;I)V",
            at = @At("STORE"), ordinal = 0, remap = false, require = 0)
    private EntityRenderer<?> vnodo$unwrapLoosePart(EntityRenderer<?> renderer) {
        return renderer instanceof BamngPickupRenderer wrapped ? wrapped.loosePartRenderer() : renderer;
    }
}
