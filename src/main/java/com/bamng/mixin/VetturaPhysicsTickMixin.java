package com.bamng.mixin;

import com.antaurora.vettura.vehicle.physics.VehicleInput;
import com.antaurora.vettura.vehicle.physics.VehiclePhysics;
import com.antaurora.vettura.vehicle.physics.VehicleWorld;
import com.bamng.client.OwnPhysics;
import org.spongepowered.asm.mixin.Mixin;
import org.spongepowered.asm.mixin.injection.At;
import org.spongepowered.asm.mixin.injection.Inject;
import org.spongepowered.asm.mixin.injection.callback.CallbackInfo;

/**
 * Vnodo own-physics switch: while a truck's VehiclePhysics is owned by
 * {@link OwnPhysics}, Vettura's rigid-body step is skipped; OwnPhysics writes
 * com / q / v / w every tick, and Vettura's place() / network sync keep using
 * that state.
 */
@Mixin(value = VehiclePhysics.class, remap = false)
public abstract class VetturaPhysicsTickMixin {
    @Inject(method = "tick", at = @At("HEAD"), cancellable = true, remap = false)
    private void vnodo$ownPhysics(VehicleInput in, VehicleWorld world, CallbackInfo ci) {
        VehiclePhysics self = (VehiclePhysics) (Object) this;
        if (OwnPhysics.owns(self)) {
            self.hits.clear();
            com.bamng.core.VetturaBridge.recordInput(self, in);
            com.bamng.client.VnodoTrace.stage("vettura.tick.skip");
            ci.cancel();
        }
    }
}
