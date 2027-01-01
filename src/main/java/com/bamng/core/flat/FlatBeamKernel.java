package com.bamng.core.flat;

import com.bamng.core.SoftBeam;
import com.bamng.core.SoftNode;

/**
 * Line-for-line translation of {@link SoftBeam#solveForce} onto plain arrays.
 *
 * <p>The point of this class is equivalence, not new physics.  Every constant,
 * every branch and every arithmetic operation is in the same order as the object
 * version, so the two must produce bit-identical results for the same state.
 * That is the entire argument for the layout change: the numbers stay, the
 * pointer chasing goes.
 *
 * <p>Once the kernel agrees bit-for-bit on randomised states, the world loop can
 * call it instead of walking {@code SoftBeam} objects, and the frame cost drops
 * by the factor the benchmark already showed (1.2 ms vs 50-65 ms per tick at
 * T15 scale).
 */
public final class FlatBeamKernel {
    // Beam material state, one entry per beam.
    public double spring;
    public double damp;
    public double restLength;
    public double originalRestLength;
    public double beamDeform;
    public double beamStrength;
    public double deformLimit;
    public double plasticityRate;
    public double precompression;
    public boolean support;
    public boolean broken;
    public boolean deformed;
    public double plasticStrain;
    public double plasticWork;
    public double plasticWorkLimit = Double.POSITIVE_INFINITY;
    public int yieldCount;
    public double maxPosStress = -1.0;
    public double maxNegStress = 1.0;
    public double minmaxStress = -1.0;
    public double lastForce;
    public double lastStrain;
    public boolean lastForceValid;
    public boolean plasticEnabled = true;
    public double foldStep = 0.0;
    public double foldHardening = 0.0;
    public double foldAccum = 0.0;
    public int foldEvents = 0;
    public boolean foldEnabled = true;
    public double springCompress = -1.0;
    public double crashSpringScale = 1.0;
    /**
     * Fold travel produced by the last solve, metres.  The kernel cannot touch
     * nodes, so the caller applies the same permanent offset the object
     * solver writes inside solveForce.
     */
    public double lastFoldStep;

    private double initialStrength = -1.0;
    private boolean stressLimitsReady;

    /** Copy every material field off the object version. */
    public void copyFrom(SoftBeam beam) {
        this.spring = beam.beamSpring;
        this.damp = beam.beamDamp;
        this.restLength = beam.restLength;
        this.originalRestLength = beam.originalRestLength;
        this.beamDeform = beam.beamDeform;
        this.beamStrength = beam.beamStrength;
        this.deformLimit = beam.deformLimit;
        this.plasticityRate = beam.plasticityRate;
        this.precompression = beam.precompression;
        this.support = beam.support;
        this.broken = beam.broken;
        this.deformed = beam.deformed;
        this.plasticStrain = beam.plasticStrain;
        this.plasticWork = beam.plasticWork;
        this.plasticWorkLimit = beam.plasticWorkLimit;
        this.yieldCount = beam.yieldCount;
        this.maxPosStress = beam.maxPosStress;
        this.maxNegStress = beam.maxNegStress;
        this.minmaxStress = beam.minmaxStress;
        this.plasticEnabled = beam.plasticEnabled;
        this.foldStep = beam.foldStep;
        this.foldHardening = beam.foldHardening;
        this.foldAccum = beam.foldAccum;
        this.foldEvents = beam.foldEvents;
        this.foldEnabled = beam.foldEnabled;
        this.springCompress = beam.beamSpringCompress;
        this.crashSpringScale = beam.crashSpringScale;
    }

    /**
     * Verbatim {@code SoftBeam.solveForce}.  Same order, same branches, same
     * constants.  Positions and velocities are passed as flat arrays; the four
     * force accumulators are returned in {@code outForce}.
     */
    public double solveForce(double ax, double ay, double az,
                             double bx, double by, double bz,
                             double vax, double vay, double vaz,
                             double vbx, double vby, double vbz,
                             double[] outForce) {
        this.lastForceValid = false;
        if (this.broken) {
            return 0.0;
        }
        double dx = bx - ax;
        double dy = by - ay;
        double dz = bz - az;
        double length = Math.sqrt(dx * dx + dy * dy + dz * dz);
        if (length < 1.0e-9) {
            return 0.0;
        }
        double ux = dx / length;
        double uy = dy / length;
        double uz = dz / length;
        double extension = length - this.restLength;
        ensureStressLimits();

        double k = this.spring;
        if (this.springCompress > 0.0 && extension < 0.0) {
            k = this.springCompress;
        }
        if (this.plasticEnabled && this.crashSpringScale > 0.0) {
            k *= this.crashSpringScale;
        }
        double springForce = k * extension;
        if (this.support) {
            springForce = Math.max(0.0, -springForce);
        }
        double vrel = (vbx - vax) * ux + (vby - vay) * uy + (vbz - vaz) * uz;
        double dampForce = this.damp * vrel;
        double force = springForce + dampForce + this.precompression;

        if (this.plasticEnabled && force < -this.maxPosStress && extension < 0.0) {
            double yieldLength = this.maxPosStress / Math.max(1.0e-9, k);
            double deform = extension + yieldLength * (1.0 - this.plasticityRate);
            double oldLength = this.restLength;
            double limit = this.originalRestLength * Math.max(0.0, this.deformLimit);
            double floor = Math.max(0.1, this.originalRestLength - limit);
            if (this.foldStep > 0.0) {
                if (this.foldEnabled && this.plasticWork < this.plasticWorkLimit) {
                    this.foldAccum += Math.abs(deform);
                    if (this.foldAccum + 1.0e-9 >= this.foldStep
                            && this.restLength > floor + 1.0e-9) {
                        double step = Math.min(this.foldStep, this.restLength - floor);
                        double nextLength = this.restLength - step;
                        double applied = nextLength - oldLength;
                        this.restLength = nextLength;
                        this.foldAccum = Math.max(0.0, this.foldAccum - this.foldStep);
                        this.foldEvents++;
                        this.maxPosStress = Math.min(this.beamStrength * 0.85,
                                this.maxPosStress + this.foldHardening);
                        force = 0.5 * (force - this.maxPosStress);
                        if (this.restLength > 0.0 && oldLength > this.restLength) {
                            this.maxPosStress = Math.min(this.beamStrength * 0.85,
                                    this.maxPosStress * oldLength / this.restLength);
                            this.minmaxStress = Math.min(this.maxPosStress,
                                    Math.min(-this.maxNegStress, this.beamStrength));
                        }
                        this.plasticStrain += Math.abs(applied);
                        this.plasticWork += Math.abs(this.maxPosStress) * Math.abs(applied);
                        this.lastFoldStep = step;
                        this.yieldCount++;
                        this.deformed = true;
                    }
                }
            } else if (this.plasticWork < this.plasticWorkLimit) {
                double nextLength = Math.max(floor, Math.max(0.1,
                        this.restLength + deform));
                double applied = nextLength - oldLength;
                this.restLength = nextLength;
                force = 0.5 * (force - this.maxPosStress);
                if (this.restLength > 0.0 && oldLength > this.restLength) {
                    this.maxPosStress *= oldLength / this.restLength;
                    this.minmaxStress = Math.min(this.maxPosStress,
                            Math.min(-this.maxNegStress, this.beamStrength));
                }
                this.plasticStrain += Math.abs(applied);
                this.plasticWork += Math.abs(this.maxPosStress) * Math.abs(applied);
                if (applied < 0.0) {
                    this.lastFoldStep = -applied;
                }
                this.yieldCount++;
                this.deformed = true;
            }
        } else if (force > -this.maxNegStress && extension > 0.0
                && this.plasticWork < this.plasticWorkLimit) {
            double maxTension = -this.maxNegStress;
            double yieldLength = maxTension / Math.max(1.0e-9, k);
            double deform = extension - yieldLength * (1.0 - this.plasticityRate);
            double oldLength = this.restLength;
            double limit = this.originalRestLength * Math.max(0.0, this.deformLimit);
            double ceiling = this.originalRestLength + limit;
            double nextLength = Math.min(ceiling, Math.max(0.1,
                    this.restLength + deform));
            double applied = nextLength - oldLength;
            this.restLength = nextLength;
            force = 0.5 * (force + maxTension);
            if (oldLength > 0.0 && this.restLength > oldLength) {
                this.maxNegStress *= this.restLength / oldLength;
                this.minmaxStress = Math.min(this.maxPosStress,
                        Math.min(-this.maxNegStress, this.beamStrength));
            }
            this.beamStrength -= applied * k;
            this.plasticStrain += Math.abs(applied);
            this.plasticWork += Math.abs(this.maxNegStress) * Math.abs(applied);
            this.yieldCount++;
            this.deformed = true;
        }

        double cap = Math.max(this.beamStrength * 4.0, 1_000_000.0);
        force = Math.max(-cap, Math.min(cap, force));

        this.lastForce = force;
        this.lastStrain = extension / Math.max(1.0e-6, this.restLength);
        this.lastForceValid = true;
        if (outForce != null) {
            outForce[0] = force * ux;
            outForce[1] = force * uy;
            outForce[2] = force * uz;
            outForce[3] = -force * ux;
            outForce[4] = -force * uy;
            outForce[5] = -force * uz;
        }
        return force;
    }

    private void ensureStressLimits() {
        if (this.stressLimitsReady) {
            return;
        }
        this.stressLimitsReady = true;
        if (this.maxPosStress <= 0.0) {
            this.maxPosStress = Math.max(1.0, this.beamDeform);
        }
        if (this.maxNegStress >= 0.0) {
            this.maxNegStress = -Math.max(1.0, this.beamDeform);
        }
        if (this.initialStrength < 0.0) {
            this.initialStrength = Math.max(1.0, this.beamStrength);
        }
        if (this.minmaxStress <= 0.0) {
            this.minmaxStress = Math.min(this.maxPosStress,
                    Math.min(-this.maxNegStress, this.initialStrength));
        }
    }

    /** Convenience for the equivalence test: run one object beam's kernel. */
    public static double objectForce(SoftBeam beam, SoftNode a, SoftNode b) {
        return beam.solveForce(new SoftNode[] {a, b});
    }
}
