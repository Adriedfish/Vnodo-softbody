package com.bamng.core;

import com.antaurora.vettura.vehicle.VehicleLayout;
import com.antaurora.vettura.vehicle.physics.VehicleSpec;

import java.util.Locale;

/**
 * Reproduces the 18:40 spawn wheel-drop: Vettura's suspension travel moves the
 * tire targets (T15Linkage.updateWheelLocals) relative to the body, which
 * loads the 12 kN wheel tether.  BcShell's crushScale also scaled that tether
 * (x0.25 -> 3 kN), so the tether snapped on the first tick and its break
 * group (wheel_fl/fr/rl/rr) dropped all four wheels.
 *
 * Here the tire targets are moved 0.12 m up, in the same way updateWheelLocals
 * would at spawn, and BcShell is stepped with no motion and no ground.
 */
public final class BamngBcShellTetherProbe {
    public static void main(String[] args) {
        VehicleBody body = VehicleBody.create(VehicleLayout.T15, VehicleSpec.T15, 0.82);
        SoftBodyWorld world = body.world;
        world.damageUpdateEnabled = false;
        int rw = 0;
        boolean tireNodesLostWheelRole = false;
        for (SoftNode node : world.nodes) {
            if (node.roadWheel()) rw++;
        }
        for (SoftTire tire : body.tires) {
            if (!world.nodes.get(tire.hubA).roadWheel()
                    || !world.nodes.get(tire.ring[0]).roadWheel()) {
                tireNodesLostWheelRole = true;
            }
        }
        System.out.println(String.format(Locale.ROOT,
                "roadWheel nodes=%d tireNodesLostWheelRole=%b (init() relies on roadWheel to keep tyre nodes 0.82 m higher)",
                rw, tireNodesLostWheelRole));
        for (SoftNode node : world.nodes) {
            node.targetX = node.position.x;
            node.targetY = node.position.y;
            node.targetZ = node.position.z;
        }
        for (SoftTire tire : body.tires) {
            moveTarget(world, tire.hubA, Double.parseDouble(System.getProperty("tether.dy", "0.4")));
            moveTarget(world, tire.hubB, Double.parseDouble(System.getProperty("tether.dy", "0.4")));
            for (int i : tire.ring) moveTarget(world, i, Double.parseDouble(System.getProperty("tether.dy", "0.4")));
        }
        BcShell shell = new BcShell(world);
        for (int i = 0; i < world.beams.size(); i++) {
            SoftBeam b = world.beams.get(i);
            if ("wheel".equals(b.region)) {
                double dx = shell.kernel.px[b.b] - shell.kernel.px[b.a];
                double dy = shell.kernel.py[b.b] - shell.kernel.py[b.a];
                double dz = shell.kernel.pz[b.b] - shell.kernel.pz[b.a];
                System.out.println(String.format(Locale.ROOT,
                        "tether beam=%d %d->%d dist=%.3f rest=%.3f spring=%.0f strength=%.0f deform=%.0f",
                        i, b.a, b.b, Math.sqrt(dx * dx + dy * dy + dz * dz), shell.kernel.rest[i],
                        shell.kernel.spring[i], shell.kernel.strength[i], shell.kernel.deform[i]));
            }
        }
        for (int t = 0; t < 20; t++) {
            shell.shiftX = 0.0f;
            shell.shiftY = 0.0f;
            shell.shiftZ = 0.0f;
            shell.step(0.05, 80, null);
            if (t < 2 || shell.yieldBumps > 0) {
                System.out.println(String.format(Locale.ROOT,
                        "  t=%d lag=%.4f maxV=%.2f yieldBumps=%d kernelBroken=%d maxBeamForce=%.0f",
                        t, shell.maxLag, shell.maxSpeed, shell.yieldBumps,
                        shell.kernel.brokenCount, shell.kernel.maxBeamForce));
            }
        }
        int broken = 0;
        for (int i = 0; i < world.beams.size(); i++) {
            SoftBeam b = world.beams.get(i);
            if (b.broken) {
                broken++;
                if (broken <= 8) {
                    System.out.println(String.format(Locale.ROOT,
                            "BROKEN beam=%d %d->%d region=%s groups=%s strength=%.0f deform=%.0f rest=%.3f",
                            i, b.a, b.b, b.region, b.breakGroups, b.beamStrength, b.beamDeform,
                            b.restLength));
                }
            }
        }
        System.out.println(String.format(Locale.ROOT,
                "tether load: broken=%d brokenGroups=%s finite=%b",
                broken, world.damage.brokenGroups(), shell.kernel.finite()));
    }

    private static void moveTarget(SoftBodyWorld world, int index, double dy) {
        if (index < 0 || index >= world.nodes.size()) return;
        world.nodes.get(index).targetY += dy;
    }
}

