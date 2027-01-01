package com.bamng.core;

import java.util.Locale;

/** Compares the shipped lattice with the T15-profile lattice, head to head. */
public final class BamngLatticeCompare {
    private static final double DT = 0.05;

    public static void main(String[] args) {
        report("old (VehicleBody)", oldLattice());
        report("new (T15Lattice)", T15Lattice.build());
    }

    private static SoftBodyWorld oldLattice() {
        return VehicleBody.create(
                com.antaurora.vettura.vehicle.VehicleLayout.T15,
                com.antaurora.vettura.vehicle.physics.VehicleSpec.T15, 0.82).world;
    }

    private static void report(String name, SoftBodyWorld world) {
        java.util.Map<String, double[]> ranges = new java.util.LinkedHashMap<>();
        for (SoftNode node : world.nodes) {
            String k = node.part == null ? "?" : node.part;
            double[] r = ranges.computeIfAbsent(k, x -> new double[] {1e9, -1e9, 0});
            r[0] = Math.min(r[0], node.position.y);
            r[1] = Math.max(r[1], node.position.y);
            r[2] += 1;
        }
        double bumperMin = ranges.containsKey("front_bumper") ? ranges.get("front_bumper")[0] : -1;
        double bedMin = ranges.containsKey("bed_floor") ? ranges.get("bed_floor")[0] : -1;
        System.out.println(String.format(Locale.ROOT,
                "%-20s nodes=%4d beams=%5d  bumper.y=%.2f  bedFloor.y=%.2f",
                name, world.nodes.size(), world.beams.size(), bumperMin, bedMin));

        // Parked behaviour: the shell must go quiet.  Targets start at the rest
        // pose, as the client sets them at spawn; -Dvnodo.test.rawTargets=true
        // keeps the historical origin-targets behaviour.
        world.groundY = 0.0;
        world.groundFriction = 0.62;
        world.damageUpdateEnabled = false;
        if (!Boolean.getBoolean("vnodo.test.rawTargets")) {
            for (SoftNode node : world.nodes) {
                node.targetX = node.position.x;
                node.targetY = node.position.y;
                node.targetZ = node.position.z;
            }
        }
        int substeps = Math.max(1, Math.min(60, world.recommendedSubsteps(DT)));
        long t0 = System.nanoTime();
        for (int t = 0; t < 120; t++) {
            world.step(DT, substeps);
        }
        double msPerTick = (System.nanoTime() - t0) / 1.0e6 / 120.0;
        double maxSpeed = 0.0;
        for (SoftNode node : world.nodes) {
            double s = Math.sqrt(node.velocity.x * node.velocity.x
                    + node.velocity.y * node.velocity.y
                    + node.velocity.z * node.velocity.z);
            maxSpeed = Math.max(maxSpeed, s);
        }
        System.out.println(String.format(Locale.ROOT,
                "   parked maxSpeed %.3f m/s  %.2f ms/tick   %s", maxSpeed, msPerTick,
                maxSpeed < 0.20 ? "REST OK" : "REST RINGING"));
    }
}
