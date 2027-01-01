package com.bamng.core;

import com.antaurora.vettura.vehicle.VehicleLayout;
import com.antaurora.vettura.vehicle.physics.VehicleSpec;

import java.util.Locale;

/**
 * Spawn probe: VehicleBody's T15 shell on the real ground snapshot stepped by
 * BcShell with no motion at all.  The 18:40 in-game log showed groupBroken for
 * all four wheel groups within 0.1 s of spawn with brokenBeams=0 and only 4
 * broken beams, so this should reproduce which beams break.
 */
public final class BamngBcShellSpawnProbe {
    public static void main(String[] args) {
        VehicleBody body = VehicleBody.create(VehicleLayout.T15, VehicleSpec.T15, 0.82);
        SoftBodyWorld world = body.world;
        world.damageUpdateEnabled = false;
        for (SoftNode node : world.nodes) {
            node.targetX = node.position.x;
            node.targetY = node.position.y;
            node.targetZ = node.position.z;
        }
        BcShell shell = new BcShell(world);
        VoxelSnapshot snap = new VoxelSnapshot();
        snap.build(-5, -3, -5, 5, 3, 5, (x, y, z, boxes) -> y < 0 ? VoxelSnapshot.FULL : 0);
        for (int t = 0; t < 20; t++) {
            shell.shiftX = 0.0f;
            shell.shiftY = 0.0f;
            shell.shiftZ = 0.0f;
            shell.step(0.05, 80, snap);
            int broken = 0;
            for (SoftBeam b : world.beams) if (b.broken) broken++;
            System.out.println(String.format(Locale.ROOT,
                    "t=%d lag=%.4f maxV=%.2f broken=%d yieldBumps=%d kernelBroken=%d",
                    t, shell.maxLag, shell.maxSpeed, broken, shell.yieldBumps,
                    shell.kernel.brokenCount));
            if (broken > 0) break;
        }
        for (int i = 0; i < world.beams.size(); i++) {
            SoftBeam b = world.beams.get(i);
            if (b.broken) {
                SoftNode na = world.nodes.get(b.a), nb = world.nodes.get(b.b);
                System.out.println(String.format(Locale.ROOT,
                        "BROKEN beam=%d %d->%d groups=%s nodeGroups=%s/%s strength=%.0f deform=%.0f rest=%.3f",
                        i, b.a, b.b, b.breakGroups,
                        na.group0 + ":" + na.part, nb.group0 + ":" + nb.part,
                        b.beamStrength, b.beamDeform, b.restLength));
            }
        }
    }
}
