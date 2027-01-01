package com.bamng.core;

import java.util.ArrayList;
import java.util.List;

/**
 * Builds the T15 shell straight from {@link T15Profile}.
 *
 * <p>The old generator produced full-height slabs: every body panel occupied the
 * same 0.86-2.67 m band, so the bumper sat 0.86 m up and the bed floor shared a
 * volume with the cab.  Every material experiment ran on that shape, which is why
 * none of them changed the crush curve.  This builder samples the authored boxes
 * instead, so the bumper is at 0.00-0.62 and the bed floor at 0.00-0.76.</p>
 *
 * <p>It is deliberately separate from {@code VehicleBody}: the caller chooses
 * which lattice to use, so the old path keeps working while this one is
 * measured.</p>
 */
public final class T15Lattice {
    private T15Lattice() {
    }

    /** Node spacing along each axis, metres. */
    public static final double PITCH =
            Double.parseDouble(System.getProperty("vnodo.t15.pitch", "0.38"));
    /** Beams are made between nodes closer than this. */
    private static final double LINK = PITCH * 1.55;
    /** Total shell mass, distributed evenly over the nodes. */
    private static final double MASS = 1450.0;

    public static SoftBodyWorld build() {
        SoftBodyWorld world = new SoftBodyWorld();
        List<SoftNode> nodes = new ArrayList<>();

        for (T15Profile.Panel panel : T15Profile.all()) {
            int nx = Math.max(2, (int) Math.round(panel.sizeX() / PITCH) + 1);
            int ny = Math.max(2, (int) Math.round(panel.sizeY() / PITCH) + 1);
            int nz = Math.max(2, (int) Math.round(panel.sizeZ() / PITCH) + 1);
            for (int ix = 0; ix < nx; ix++) {
                for (int iy = 0; iy < ny; iy++) {
                    for (int iz = 0; iz < nz; iz++) {
                        double x = panel.minX + panel.sizeX() * ix / (nx - 1);
                        double y = panel.minY + panel.sizeY() * iy / (ny - 1);
                        double z = panel.minZ + panel.sizeZ() * iz / (nz - 1);
                        SoftNode node = new SoftNode(nodes.size());
                        node.position.set(x, y, z);
                        node.previous.set(node.position);
                        node.rest.set(node.position);
                        node.localX = x;
                        node.localY = y;
                        node.localZ = z;
                        node.part = panel.part;
                        node.group0 = groupOf(panel.part);
                        node.anchored = true;
                        node.baseAnchored = true;
                        node.anchorStiffness = T15Profile.anchorStiffness(panel.part);
                        node.anchorDamping = T15Profile.anchorDamping(panel.part);
                        node.anchorYieldForce = 14_000.0;
                        node.plasticLimit = 0.85;
                        nodes.add(node);
                    }
                }
            }
        }

        double perNode = MASS / Math.max(1, nodes.size());
        for (SoftNode node : nodes) {
            node.setMass(perNode);
            node.radius = 0.10;
            world.addNode(node);
        }

        // Proximity beams.  O(n^2) once at build time is fine (1349 nodes).
        int beams = 0;
        for (int i = 0; i < nodes.size(); i++) {
            SoftNode a = nodes.get(i);
            for (int j = i + 1; j < nodes.size(); j++) {
                SoftNode b = nodes.get(j);
                if (Math.abs(a.position.x - b.position.x) > LINK
                        || Math.abs(a.position.y - b.position.y) > LINK
                        || Math.abs(a.position.z - b.position.z) > LINK) {
                    continue;
                }
                double dx = a.position.x - b.position.x;
                double dy = a.position.y - b.position.y;
                double dz = a.position.z - b.position.z;
                double squared = dx * dx + dy * dy + dz * dz;
                if (squared > LINK * LINK) {
                    continue;
                }
                double length = Math.sqrt(squared);
                double stiffness = 0.5 * (T15Profile.anchorStiffness(a.part)
                        + T15Profile.anchorStiffness(b.part)) * 1.4;
                double limit = Math.min(T15Profile.deformLimit(a.part),
                        T15Profile.deformLimit(b.part));
                SoftBeam beam = new SoftBeam(i, j, length, 0.0, 0.0, 0.0);
                beam.beamSpring = stiffness;
                beam.beamSpringCompress = stiffness;
                beam.beamDamp = 0.6 * Math.sqrt(stiffness * perNode);
                beam.beamStrength = stiffness * 0.10;
                beam.beamDeform = stiffness * 0.02;
                beam.baseDeform = beam.beamDeform;
                beam.deformLimit = limit;
                beam.originalRestLength = length;
                world.beams.add(beam);
                beams++;
            }
        }
        return world;
    }

    private static String groupOf(String part) {
        if (T15Profile.isCrushZone(part)) {
            return "front";
        }
        if (part != null && part.startsWith("bed")) {
            return "bed";
        }
        if ("tailgate".equals(part)) {
            return "tailgate";
        }
        return "body";
    }
}
