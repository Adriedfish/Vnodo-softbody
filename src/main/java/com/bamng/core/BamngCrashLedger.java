package com.bamng.core;

/**
 * Book-keeping for one crashed vehicle: momentum in, momentum out, energy in,
 * energy out.  No solver code, no thresholds -- just numbers that must obey
 * physics if the deformation is real.
 *
 * <p>Why this exists: every "this looks fake" report so far turned out to be a
 * quantity that had no audit trail.  The crush was a speed formula, the sag was
 * a per-event constant multiplied by node valence, the wall plastic ignored how
 * far the wall actually travelled.  Individually each looked reasonable; the
 * sum was not.  This ledger makes the sum visible on one line, so a wrong
 * number has to come from a specific term instead of from "it feels off".
 *
 * <p>Invariants, for a crash in a world with no gravity and no ground:
 * <ul>
 *   <li>forward momentum never increases (a barrier cannot push a truck
 *       forward);</li>
 *   <li>kinetic energy never increases (no energy is created);</li>
 *   <li>plastic work is paid out of the kinetic energy that was lost, so it can
 *       never exceed it.</li>
 * </ul>
 */
public final class BamngCrashLedger {
    public double mass;
    public double kineticStart;
    public double kineticEnd;
    public double momentumStart;
    public double momentumEnd;
    /** Plastic work written by the beams during the audit window, joules. */
    public double plasticWork;

    private double beamWorkSnapshot;

    public void begin(SoftBodyWorld world, double frameMass, double frameVx) {
        this.mass = frameMass;
        double ke = 0.5 * frameMass * frameVx * frameVx;
        double p = frameMass * frameVx;
        for (SoftNode node : world.nodes) {
            this.mass += node.mass;
            double v = node.velocity.length();
            ke += 0.5 * node.mass * v * v;
            p += node.mass * node.velocity.x;
        }
        this.kineticStart = ke;
        this.momentumStart = p;
        this.beamWorkSnapshot = totalBeamWork(world);
    }

    public void end(SoftBodyWorld world, double frameMass, double frameVx) {
        double ke = 0.5 * frameMass * frameVx * frameVx;
        double p = frameMass * frameVx;
        for (SoftNode node : world.nodes) {
            double v = node.velocity.length();
            ke += 0.5 * node.mass * v * v;
            p += node.mass * node.velocity.x;
        }
        this.kineticEnd = ke;
        this.momentumEnd = p;
        this.plasticWork = totalBeamWork(world) - this.beamWorkSnapshot;
    }

    public double lostKinetic() {
        return this.kineticStart - this.kineticEnd;
    }

    public double lostMomentum() {
        return this.momentumStart - this.momentumEnd;
    }

    /** Plastic work as a fraction of the kinetic energy the crash removed. */
    public double plasticShare() {
        double lost = lostKinetic();
        if (lost <= 1.0e-9) {
            return 0.0;
        }
        return this.plasticWork / lost;
    }

    private static double totalBeamWork(SoftBodyWorld world) {
        double sum = 0.0;
        for (SoftBeam beam : world.beams) {
            if (Double.isFinite(beam.plasticWork)) {
                sum += beam.plasticWork;
            }
        }
        return sum;
    }
}
