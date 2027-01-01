package com.bamng.core.flat;

import java.util.Locale;
import java.util.Random;

/**
 * Cost of the faithful kernel at T15 scale: 2075 beams, 45 substeps per tick,
 * the same solve the object version runs.  Compare with the shipped solver's
 * 50-65 ms per tick for the same lattice on this machine.
 */
public final class KernelBench {
    public static void main(String[] args) {
        int beams = 2075;
        int substeps = 45;
        int ticks = 200;
        Random random = new Random(7);
        FlatBeamKernel[] kernels = new FlatBeamKernel[beams];
        double[] posA = new double[beams];
        double[] posB = new double[beams];
        double[] velA = new double[beams];
        double[] velB = new double[beams];
        double[] out = new double[2];
        for (int i = 0; i < beams; i++) {
            FlatBeamKernel kernel = new FlatBeamKernel();
            kernel.spring = 1.4e6;
            kernel.damp = 400.0;
            kernel.beamDeform = 30_000.0;
            kernel.beamStrength = 220_000.0;
            kernel.deformLimit = 0.35;
            kernel.plasticityRate = 0.40;
            kernel.restLength = 0.2 + random.nextDouble() * 0.3;
            kernel.originalRestLength = kernel.restLength;
            kernels[i] = kernel;
            posA[i] = 0.0;
            posB[i] = kernel.restLength;
            velA[i] = 5.0;
            velB[i] = -5.0;
        }
        run(kernels, posA, posB, velA, velB, out, 20, substeps);
        long t0 = System.nanoTime();
        run(kernels, posA, posB, velA, velB, out, ticks, substeps);
        double ms = (System.nanoTime() - t0) / 1.0e6 / ticks;
        System.out.println(String.format(Locale.ROOT,
                "flat kernel: beams=%d substeps=%d -> %.2f ms/tick", beams, substeps, ms));
    }

    private static void run(FlatBeamKernel[] kernels, double[] posA, double[] posB,
                            double[] velA, double[] velB, double[] out,
                            int ticks, int substeps) {
        for (int t = 0; t < ticks; t++) {
            for (int s = 0; s < substeps; s++) {
                for (int i = 0; i < kernels.length; i++) {
                    kernels[i].solveForce(posA[i], 0.0, 0.0, posB[i], 0.0, 0.0,
                            velA[i], 0.0, 0.0, velB[i], 0.0, 0.0, out);
                    // Fake integration: keeps the state moving so the yield
                    // branches are exercised, at a cost far below the solver's.
                    posB[i] += out[0] * 1.0e-9;
                }
            }
        }
    }
}
