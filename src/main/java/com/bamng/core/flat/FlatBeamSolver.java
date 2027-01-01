package com.bamng.core.flat;

import com.bamng.core.SoftBeam;
import com.bamng.core.SoftNode;

import java.util.List;

/**
 * Runs the beam pass through {@link FlatBeamKernel} instead of walking
 * {@code SoftBeam} objects, and writes the result back into the same objects.
 *
 * <p>Writing back is deliberate for this stage: the rest of the world (damage
 * graph, snapshots, renderer skinning) still reads {@code SoftBeam}, so the only
 * thing that changes is how the per-beam arithmetic is laid out.  Once the world
 * level equivalence check is green, the write-back can be dropped and the state
 * stays in the arrays.
 *
 * <p>Enable with {@code -Dvnodo.flat.beams=true}.
 */
public final class FlatBeamSolver {
    private final FlatBeamKernel[] kernels;
    private final SoftBeam[] sources;
    private final int beamCount;
    /**
     * Last rest length this solver wrote back, per beam.  If the field holds
     * anything else, an outside writer (the wall dent pass) changed it and the
     * kernel has to adopt that value instead of overwriting it.
     */
    private final double[] lastWritten;

    public FlatBeamSolver(List<SoftBeam> beams) {
        this.beamCount = beams.size();
        this.kernels = new FlatBeamKernel[this.beamCount];
        this.sources = new SoftBeam[this.beamCount];
        this.lastWritten = new double[this.beamCount];
        for (int i = 0; i < this.beamCount; i++) {
            SoftBeam beam = beams.get(i);
            FlatBeamKernel kernel = new FlatBeamKernel();
            kernel.copyFrom(beam);
            this.sources[i] = beam;
            this.lastWritten[i] = beam.restLength;
            this.kernels[i] = kernel;
        }
    }

    /**
     * Pull the authored knobs off the objects once per tick.  Doing this inside
     * the substep loop meant 2075 beams x 45 substeps x 14 field writes, which
     * cost more than the layout saved (143 ms vs 106 ms per tick).
     */
    public void beginTick() {
        for (int i = 0; i < this.beamCount; i++) {
            FlatBeamKernel kernel = this.kernels[i];
            SoftBeam beam = this.sources[i];
            if (beam.broken) {
                continue;
            }
            if (beam.restLength != this.lastWritten[i]) {
                kernel.restLength = beam.restLength;
                this.lastWritten[i] = beam.restLength;
            }
            kernel.spring = beam.beamSpring;
            kernel.damp = beam.beamDamp;
            kernel.beamDeform = beam.beamDeform;
            kernel.deformLimit = beam.deformLimit;
            kernel.plasticityRate = beam.plasticityRate;
            kernel.crashSpringScale = beam.crashSpringScale;
            kernel.springCompress = beam.beamSpringCompress;
            kernel.plasticEnabled = beam.plasticEnabled;
            kernel.foldEnabled = beam.foldEnabled;
            kernel.foldStep = beam.foldStep;
            kernel.foldHardening = beam.foldHardening;
            kernel.precompression = beam.precompression;
            kernel.support = beam.support;
            kernel.plasticWorkLimit = beam.plasticWorkLimit;
        }
    }

    /**
     * One Jacobi force pass.  Identical order to the object loop: every beam
     * accumulates into its two nodes, none of them integrates.
     */
    public void solve(SoftNode[] nodes) {
        for (int i = 0; i < this.beamCount; i++) {
            FlatBeamKernel kernel = this.kernels[i];
            SoftBeam beam = this.sources[i];
            // Breakage belongs to the world damage pass, exactly as on the
            // object path; the kernel only produces force and plastic state.
            if (beam.broken) {
                continue;
            }

            SoftNode na = nodes[beam.a];
            SoftNode nb = nodes[beam.b];
            double force = kernel.solveForce(
                    na.position.x, na.position.y, na.position.z,
                    nb.position.x, nb.position.y, nb.position.z,
                    na.velocity.x, na.velocity.y, na.velocity.z,
                    nb.velocity.x, nb.velocity.y, nb.velocity.z,
                    FORCE);
            na.forceX += FORCE[0];
            na.forceY += FORCE[1];
            na.forceZ += FORCE[2];
            nb.forceX += FORCE[3];
            nb.forceY += FORCE[4];
            nb.forceZ += FORCE[5];

            // Mirror only what the damage pass reads every substep.  The rest
            // of the material state is written once per tick by endTick().
            beam.restLength = kernel.restLength;
            this.lastWritten[i] = kernel.restLength;
            beam.beamStrength = kernel.beamStrength;
            // Fold events are rare (one per buckling step) and their permanent
            // offset feeds the next substep, so they stay on the hot path.
            if (kernel.lastFoldStep > 0.0) {
                SoftBeam.applyFoldPlasticExternal(na, nb, kernel.lastFoldStep);
                kernel.lastFoldStep = 0.0;
            }
            beam.lastForce = force;
            if (force > this.lastBeamForce) {
                this.lastBeamForce = force;
            }
            beam.lastStrain = kernel.lastStrain;
            beam.lastForceValid = true;
        }
    }

    /**
     * Copy the rest of the material state back once per tick.  Everything here
     * is read by the damage graph, the snapshot writer or the renderer at the
     * end of a tick, never inside the substep loop.
     */
    public void endTick() {
        for (int i = 0; i < this.beamCount; i++) {
            FlatBeamKernel kernel = this.kernels[i];
            SoftBeam beam = this.sources[i];
            if (beam.broken) {
                continue;
            }
            beam.plasticWork = kernel.plasticWork;
            beam.plasticStrain = kernel.plasticStrain;
            beam.yieldCount = kernel.yieldCount;
            beam.deformed = kernel.deformed;
            beam.maxPosStress = kernel.maxPosStress;
            beam.maxNegStress = kernel.maxNegStress;
            beam.minmaxStress = kernel.minmaxStress;
            beam.foldAccum = kernel.foldAccum;
            beam.foldEvents = kernel.foldEvents;
        }
    }

    private static final double[] FORCE = new double[6];
    /** Largest |force| seen this pass, mirrored into the world audit. */
    public double lastBeamForce;
}
