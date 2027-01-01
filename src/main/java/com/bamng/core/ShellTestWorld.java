package com.bamng.core;

import java.util.ArrayList;
import java.util.List;

/**
 * Headless test world for {@link ShellVehicle}: flat ground plus axis-aligned
 * block boxes.  Used by the probes to exercise the wheel ground query and the
 * hull collision without Minecraft.
 */
public final class ShellTestWorld implements ShellWorld {
    public double groundY = 0.0;
    private final List<double[]> boxes = new ArrayList<>();

    /** Box: minX, minY, minZ, maxX, maxY, maxZ. */
    public ShellTestWorld addBox(double minX, double minY, double minZ,
                                 double maxX, double maxY, double maxZ) {
        boxes.add(new double[]{minX, minY, minZ, maxX, maxY, maxZ});
        return this;
    }

    @Override
    public boolean ground(double x, double z, double yHint, double yTop, double yBottom, Ground out) {
        double best = groundY;
        for (double[] b : boxes) {
            if (x >= b[0] && x <= b[3] && z >= b[2] && z <= b[5]
                    && b[4] <= yTop && b[4] > best) {
                best = b[4];
            }
        }
        out.set(best, 0.0, 1.0, 0.0, 1.0);
        return true;
    }

    @Override
    public boolean solid(double x, double y, double z, Push out) {
        for (double[] b : boxes) {
            if (x < b[0] || x > b[3] || y < b[1] || y > b[4] || z < b[2] || z > b[5]) {
                continue;
            }
            // Push out through the nearest face.
            double[] d = {x - b[0], b[3] - x, y - b[1], b[4] - y, z - b[2], b[5] - z};
            int face = 0;
            for (int i = 1; i < 6; i++) {
                if (d[i] < d[face]) {
                    face = i;
                }
            }
            double nx = 0.0, ny = 0.0, nz = 0.0;
            if (face == 0) {
                nx = -1.0;
            } else if (face == 1) {
                nx = 1.0;
            } else if (face == 2) {
                ny = -1.0;
            } else if (face == 3) {
                ny = 1.0;
            } else if (face == 4) {
                nz = -1.0;
            } else {
                nz = 1.0;
            }
            out.set(nx, ny, nz, d[face]);
            return true;
        }
        return false;
    }
}
