package com.bamng.core.flat;

import com.bamng.core.SoftBeam;
import com.bamng.core.SoftNode;

import java.util.Locale;
import java.util.Random;

/**
 * Proves the flat kernel is the same physics as the object solver, not a lookalike.
 *
 * <p>Random beam states are pushed through both kernels and every observable is
 * compared bit-for-bit: force, rest length after yield, strength after tension
 * yield, plastic work, yield count, deformation flag.  A single differing bit
 * fails the run.
 *
 * <p>The state is axial (nodes on the X axis) because the flat kernel is the
 * axial solve only; that is the piece that runs 2075 times per substep, and it
 * is the piece the layout change is about.
 */
public final class EquivalenceTest {
    public static void main(String[] args) {
        Random random = new Random(0xC0FFEE);
        int trials = Integer.getInteger("flat.trials", 20000);
        int mismatches = 0;
        String firstMismatch = null;

        for (int t = 0; t < trials; t++) {
            double rest = 0.10 + random.nextDouble() * 0.90;
            double spring = 1.0e4 + random.nextDouble() * 9.9e5;
            double damp = random.nextDouble() * 1000.0;
            double deform = 1.0e4 + random.nextDouble() * 9.0e4;
            double strength = 2.0e4 + random.nextDouble() * 2.8e5;
            double deformLimit = 0.10 + random.nextDouble() * 0.40;
            double extension = -0.45 + random.nextDouble() * 0.90;
            double oy = -0.2 + random.nextDouble() * 0.4;
            double oz = -0.2 + random.nextDouble() * 0.4;
            double vy = -5.0 + random.nextDouble() * 10.0;
            double vz = -5.0 + random.nextDouble() * 10.0;
            double velA = -30.0 + random.nextDouble() * 60.0;
            double velB = -30.0 + random.nextDouble() * 60.0;

            // ---- object version -------------------------------------------
            SoftNode a = node(0.0, velA);
            SoftNode b = node(rest + extension, velB);
            SoftBeam beam = new SoftBeam(0, 1, rest, 1.0, 0.2, 0.85);
            beam.beamSpring = spring;
            beam.beamDamp = damp;
            beam.beamDeform = deform;
            beam.beamStrength = strength;
            beam.deformLimit = deformLimit;
            beam.foldStep = 0.0;
            double forceObject = beam.solveForce(new SoftNode[] {a, b});

            // ---- flat version ---------------------------------------------
            SoftNode fa = node(0.0, velA);
            SoftNode fb = node(rest + extension, velB);
            SoftBeam flatSource = new SoftBeam(0, 1, rest, 1.0, 0.2, 0.85);
            flatSource.beamSpring = spring;
            flatSource.beamDamp = damp;
            flatSource.beamDeform = deform;
            flatSource.beamStrength = strength;
            flatSource.deformLimit = deformLimit;
            flatSource.foldStep = 0.0;
            FlatBeamKernel flat = new FlatBeamKernel();
            flat.copyFrom(flatSource);
            double[] out = new double[6];
            double forceFlat = flat.solveForce(
                    fa.position.x, fa.position.y, fa.position.z,
                    fb.position.x, fb.position.y, fb.position.z,
                    fa.velocity.x, fa.velocity.y, fa.velocity.z,
                    fb.velocity.x, fb.velocity.y, fb.velocity.z, out);
            // The object solver pushes the same impulse onto both nodes; compare
            // those accumulators too, not just the scalar.
            boolean forceMatches = a.forceX == out[0] && a.forceY == out[1]
                    && a.forceZ == out[2] && b.forceX == out[3] && b.forceY == out[4]
                    && b.forceZ == out[5];

            boolean same = forceMatches && forceObject == forceFlat
                    && beam.restLength == flat.restLength
                    && beam.beamStrength == flat.beamStrength
                    && beam.plasticWork == flat.plasticWork
                    && beam.yieldCount == flat.yieldCount
                    && beam.deformed == flat.deformed
                    && beam.maxPosStress == flat.maxPosStress
                    && beam.maxNegStress == flat.maxNegStress;
            if (!same) {
                mismatches++;
                if (firstMismatch == null) {
                    firstMismatch = String.format(Locale.ROOT,
                            "trial %d rest=%.4f ext=%.4f force %.17g vs %.17g restLen %.17g vs %.17g",
                            t, rest, extension, forceObject, forceFlat,
                            beam.restLength, flat.restLength);
                }
            }
        }
        System.out.println(String.format(Locale.ROOT,
                "equivalence: %d trials, %d mismatches", trials, mismatches));
        if (firstMismatch != null) {
            System.out.println("first: " + firstMismatch);
            System.exit(1);
        }
        if (mismatches == 0) {
            System.out.println("FLAT KERNEL EQUIVALENT");
        }
    }

    private static SoftNode node(double x, double vx) {
        SoftNode node = new SoftNode(0);
        node.mass = 4.0;
        node.position.set(x, 0.0, 0.0);
        node.previous.set(x, 0.0, 0.0);
        node.velocity.set(vx, 0.0, 0.0);
        return node;
    }
}
