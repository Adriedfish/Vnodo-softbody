package com.bamng.core;

import com.antaurora.vettura.vehicle.VehicleLayout;
import com.antaurora.vettura.vehicle.physics.VehicleSpec;

import java.util.Locale;

/**
 * Where does plastic come from before the truck ever moves?
 *
 * <p>The client harness reported plastic work growing while "driving", but every
 * gate that should stop it was closed, so this probe prints the total after
 * construction and after each settle tick, and names the first beam that
 * carries any plastic at all.  No rendering, no Minecraft, one JVM.</p>
 */
public final class BamngSettleProbe {
    private static final double DT = 0.05;

    public static void main(String[] args) {
        VehicleBody body = VehicleBody.create(VehicleLayout.T15, VehicleSpec.T15, 0.82);
        SoftBodyWorld world = body.world;
        world.groundY = 0.0;
        world.groundFriction = 0.62;
        world.damageUpdateEnabled = false;
        int substeps = Math.max(1, Math.min(60, world.recommendedSubsteps(DT)));
        System.out.println("created            work=" + total(world) + " sub=" + substeps);
        for (int t = 0; t < 30; t++) {
            world.step(DT, substeps);
            if (t < 6 || t == 29) {
                System.out.println(String.format(Locale.ROOT,
                        "settle tick %-3d     work=%9.0f  yielded=%d  live=%b",
                        t, total(world), yielded(world), world.damageUpdateEnabled));
            }
        }
        System.out.println("after settle       work=" + total(world));
        String first = null;
        for (SoftBeam beam : world.beams) {
            if (beam.plasticWork > 0.0) {
                first = "beam " + beam.a + "-" + beam.b
                        + " len=" + String.format(Locale.ROOT, "%.3f", beam.restLength)
                        + " groups=" + beam.breakGroups
                        + " enabled=" + beam.plasticEnabled
                        + " fold=" + beam.foldEnabled
                        + " work=" + String.format(Locale.ROOT, "%.0f", beam.plasticWork);
                break;
            }
        }
        System.out.println("branch counters: fold=" + SoftBeam.diagFold
                + " flow=" + SoftBeam.diagFlow + " tension=" + SoftBeam.diagTension
                + " legacy=" + SoftBeam.diagLegacy);
        System.out.println("first plastic beam: " + first);
        System.out.println(String.format(Locale.ROOT,
                "plasticDepth=%.3f broken=%d", world.plasticDepth(),
                world.damage.brokenBeamCount()));
    }

    private static double total(SoftBodyWorld world) {
        double work = 0.0;
        for (SoftBeam beam : world.beams) {
            work += beam.plasticWork;
        }
        return work;
    }

    private static int yielded(SoftBodyWorld world) {
        int n = 0;
        for (SoftBeam beam : world.beams) {
            if (beam.yieldCount > 0) {
                n++;
            }
        }
        return n;
    }
}
