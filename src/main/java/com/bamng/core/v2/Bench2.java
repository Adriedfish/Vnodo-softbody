package com.bamng.core.v2;

import java.util.Locale;

/**
 * Cost of the flat-array lattice at the T15 scale: 350 nodes, ~2700 beams,
 * 40 substeps per 20-tps tick, exactly the loop shape the game runs.
 *
 * <p>This is the number the rewrite has to beat.  The shipped solver measures
 * 50-65 ms per tick for one truck on this machine; if the arrays do not come in
 * far under that, the rewrite has no reason to exist.
 */
public final class Bench2 {
    public static void main(String[] args) {
        BeamArray lattice = build(10, 5, 7, 0.25, 3.3);
        lattice.refreshValence();
        System.out.println("nodes=" + lattice.nodeCount + " beams=" + lattice.beamTally);

        int substeps = 40;
        int ticks = 200;
        // Warm up the JIT the same way a running game does.
        run(lattice, 20, substeps);
        long t0 = System.nanoTime();
        run(lattice, ticks, substeps);
        long nanos = System.nanoTime() - t0;
        double msPerTick = nanos / 1.0e6 / ticks;
        System.out.println(String.format(Locale.ROOT,
                "flat-array: %.2f ms/tick  (%.3f ms/substep, %d substeps)",
                msPerTick, msPerTick / substeps, substeps));
    }

    private static void run(BeamArray lattice, int ticks, int substeps) {
        double dt = 0.05 / substeps;
        for (int t = 0; t < ticks; t++) {
            for (int s = 0; s < substeps; s++) {
                lattice.clearForces();
                lattice.solveBeams(dt);
                lattice.integrate(dt, -9.81, -100.0, 0.6);
            }
        }
    }

    /** A box lattice roughly the size and stiffness of the T15 shell. */
    private static BeamArray build(int nx, int ny, int nz, double cell, double mass) {
        double[] spacing = {cell, cell * 0.6, cell * 0.7};
        int maxNodes = nx * ny * nz;
        BeamArray lattice = new BeamArray(maxNodes, maxNodes * 12);
        int[][][] id = new int[nx][ny][nz];
        for (int i = 0; i < nx; i++) {
            for (int j = 0; j < ny; j++) {
                for (int k = 0; k < nz; k++) {
                    id[i][j][k] = lattice.addNode(i * spacing[0], j * spacing[1] + 0.8,
                            k * spacing[2], mass);
                }
            }
        }
        int[] d = {-1, 0, 1};
        for (int i = 0; i < nx; i++) {
            for (int j = 0; j < ny; j++) {
                for (int k = 0; k < nz; k++) {
                    for (int di : d) {
                        for (int dj : d) {
                            for (int dk : d) {
                                if (di == 0 && dj == 0 && dk == 0) {
                                    continue;
                                }
                                int ii = i + di;
                                int jj = j + dj;
                                int kk = k + dk;
                                if (ii < 0 || jj < 0 || kk < 0 || ii >= nx || jj >= ny || kk >= nz) {
                                    continue;
                                }
                                // Each pair once: only forward neighbours.
                                if (di < 0 || (di == 0 && dj < 0) || (di == 0 && dj == 0 && dk < 0)) {
                                    continue;
                                }
                                // A beam belongs to one part of the material;
                                // 1.4 MN/m and 90 kN break are the shipped T15
                                // numbers for a body rail.
                                lattice.addBeam(id[i][j][k], id[ii][jj][kk],
                                        1_400_000.0, 400.0, 30_000.0, 90_000.0, 0.35);
                            }
                        }
                    }
                }
            }
        }
        for (int i = 0; i < 40 && i < lattice.nodeCount; i++) {
            lattice.anchorK[i] = 120.0;
        }
        return lattice;
    }
}
