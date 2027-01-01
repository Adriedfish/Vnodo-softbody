package com.bamng.client;

import com.antaurora.vettura.vehicle.VehicleColliders;
import com.antaurora.vettura.vehicle.physics.LevelVehicleWorld;
import com.antaurora.vettura.vehicle.physics.VehicleWorld;
import com.bamng.core.ShellWorld;
import net.minecraft.world.level.Level;

/**
 * Minecraft adapter for {@link ShellWorld}, delegating to Vettura's own
 * {@link LevelVehicleWorld} so the wheel ground probe and the hull solid test
 * behave exactly like Vettura's: block collision shapes (including road-shape
 * slopes and the smooth height blend) and the other vehicles' colliders
 * (their collision boxes follow their own crush frame, i.e. their shell).
 * The vehicle itself is passed as {@code self} so its own boxes are skipped.
 */
public final class MinecraftShellWorld implements ShellWorld {
    private final LevelVehicleWorld inner;
    private final VehicleWorld.Ground groundOut = new VehicleWorld.Ground();
    private final VehicleWorld.Push pushOut = new VehicleWorld.Push();

    public MinecraftShellWorld(Level level, VehicleColliders.Collider self) {
        this.inner = new LevelVehicleWorld(level, self);
    }

    @Override
    public boolean ground(double x, double z, double yHint, double yTop, double yBottom, Ground out) {
        boolean answered = this.inner.ground(x, z, yHint, yTop, yBottom, this.groundOut);
        if (this.groundOut.found) {
            out.set(this.groundOut.height, this.groundOut.nx, this.groundOut.ny,
                    this.groundOut.nz, this.groundOut.grip);
        } else {
            out.none();
        }
        return answered;
    }

    @Override
    public boolean solid(double x, double y, double z, Push out) {
        this.pushOut.set(0.0, 1.0, 0.0, 0.0);
        if (!this.inner.solid(x, y, z, this.pushOut)) {
            return false;
        }
        out.set(this.pushOut.nx, this.pushOut.ny, this.pushOut.nz, this.pushOut.depth);
        out.mass = this.pushOut.mass;
        out.vx = this.pushOut.vx;
        out.vy = this.pushOut.vy;
        out.vz = this.pushOut.vz;
        out.other = this.pushOut.other;
        return true;
    }
}
