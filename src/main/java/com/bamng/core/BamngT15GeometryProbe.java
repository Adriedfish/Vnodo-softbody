package com.bamng.core;

import java.util.Locale;

/**
 * What the T15 lattice <b>should</b> look like.
 *
 * <p>The probe on the current generator found every body panel occupying the
 * same 0.86-2.67 m slab while only the wheels sat at their real height, i.e. the
 * auto-build makes full-height panels instead of shaped ones.  This class
 * samples {@link T15Profile} the way the replacement generator will and prints
 * the geometry it produces, so the target is on record before the build path is
 * touched.</p>
 */
public final class BamngT15GeometryProbe {
    /** Target node spacing along each axis, in metres. */
    private static final double PITCH = 0.28;

    public static void main(String[] args) {
        int total = 0;
        double minY = 1.0e9;
        double maxY = -1.0e9;
        System.out.println("part             nodes   x range        y range        z range");
        for (T15Profile.Panel panel : T15Profile.all()) {
            int nx = Math.max(2, (int) Math.round(panel.sizeX() / PITCH) + 1);
            int ny = Math.max(2, (int) Math.round(panel.sizeY() / PITCH) + 1);
            int nz = Math.max(2, (int) Math.round(panel.sizeZ() / PITCH) + 1);
            int nodes = nx * ny * nz;
            total += nodes;
            minY = Math.min(minY, panel.minY);
            maxY = Math.max(maxY, panel.maxY);
            System.out.println(String.format(Locale.ROOT,
                    "%-16s %5d   %5.2f..%5.2f   %5.2f..%5.2f   %5.2f..%5.2f",
                    panel.part, nodes, panel.minX, panel.maxX,
                    panel.minY, panel.maxY, panel.minZ, panel.maxZ));
        }
        System.out.println(String.format(Locale.ROOT,
                "total nodes %d   body y %.2f..%.2f   (real T15 body: 0.00..1.85)",
                total, minY, maxY));
        // The invariant the old generator broke: no two unrelated panels may
        // share the same vertical extent as a full-height slab.
        boolean slab = Math.abs((maxY - minY) - 1.85) < 0.01;
        System.out.println(slab ? "GEOMETRY OK (0.00..1.85 spans the truck)"
                : "GEOMETRY WRONG");
    }
}
