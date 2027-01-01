package com.bamng.core.v2;

/**
 * Flat-array lattice: nodes and beams in primitive arrays instead of one object
 * per node and per beam.
 *
 * <p>Why this exists: the shipped solver is 350 {@code SoftNode} and 2717
 * {@code SoftBeam} objects walked once per substep, 40-60 substeps per tick.
 * Measured cost with the JIT warm is 50-65 ms per tick for one truck, and the
 * whole object graph is the reason -- every beam solve is a pointer chase into
 * two nodes plus a check that could have been a flag word.
 *
 * <p>The material model is the same one the game already has (BeamNG style):
 * axial spring + damper, separate compression/tension yield, permanent rest
 * length change, break at a force threshold.  Nothing here is a new idea about
 * cars; it is the same physics laid out so the CPU can stream through it.
 */
public final class BeamArray {
    // ---- node state, structure of arrays -------------------------------
    public int nodeCount;
    public double[] x, y, z;          // position
    public double[] px, py, pz;       // previous position (velocity carrier)
    public double[] vx, vy, vz;       // velocity
    public double[] fx, fy, fz;       // accumulated force
    public double[] invMass;
    public double[] mass;
    public double[] tx, ty, tz;       // anchor target
    public double[] anchorK;          // 0 = not anchored
    public double[] plasticX, plasticY, plasticZ;
    public double[] plasticLimit;
    public int[] valence;           // valence, divides a fold's offset
    /**
     * Node belongs to a tyre.  A tyre meets the ground with rolling contact, a
     * chassis rail does not: applying sliding friction to the body dragged the
     * truck along its own floor pan and sheared 1306 beams while it was simply
     * driving in a straight line.
     */
    public boolean[] tyre;
    /**
     * Plasticity is armed only by an impact.  A beam that is merely carrying
     * the truck (gravity, anchors, body mounts) must not creep: without this
     * gate 1287 beams took a permanent set while the truck stood still, because
     * the soft beams in the bed and sills are rated below their own weight load.
     */
    public boolean armed;

    // ---- beam state ----------------------------------------------------
    public int beamTally;
    public int[] a, b;
    public double[] restLength, originalLength;
    public double[] spring, damp;
    public double[] deformForce;      // permanent set above this force
    public double[] strength;         // break above this force
    public double[] deformLimit;      // max fraction of original length
    public double[] plasticWork;
    public double[] yieldPos, yieldNeg;
    public boolean[] broken;
    public double[] lastForce;

    public BeamArray(int maxNodes, int maxBeams) {
        this.x = new double[maxNodes];
        this.y = new double[maxNodes];
        this.z = new double[maxNodes];
        this.px = new double[maxNodes];
        this.py = new double[maxNodes];
        this.pz = new double[maxNodes];
        this.vx = new double[maxNodes];
        this.vy = new double[maxNodes];
        this.vz = new double[maxNodes];
        this.fx = new double[maxNodes];
        this.fy = new double[maxNodes];
        this.fz = new double[maxNodes];
        this.invMass = new double[maxNodes];
        this.mass = new double[maxNodes];
        this.tx = new double[maxNodes];
        this.ty = new double[maxNodes];
        this.tz = new double[maxNodes];
        this.anchorK = new double[maxNodes];
        this.plasticX = new double[maxNodes];
        this.plasticY = new double[maxNodes];
        this.plasticZ = new double[maxNodes];
        this.plasticLimit = new double[maxNodes];
        this.valence = new int[maxNodes];
        this.tyre = new boolean[maxNodes];

        this.a = new int[maxBeams];
        this.b = new int[maxBeams];
        this.restLength = new double[maxBeams];
        this.originalLength = new double[maxBeams];
        this.spring = new double[maxBeams];
        this.damp = new double[maxBeams];
        this.deformForce = new double[maxBeams];
        this.strength = new double[maxBeams];
        this.deformLimit = new double[maxBeams];
        this.plasticWork = new double[maxBeams];
        this.yieldPos = new double[maxBeams];
        this.yieldNeg = new double[maxBeams];
        this.broken = new boolean[maxBeams];
        this.lastForce = new double[maxBeams];
    }

    public int addNode(double nx, double ny, double nz, double m) {
        int i = this.nodeCount++;
        this.x[i] = nx; this.y[i] = ny; this.z[i] = nz;
        this.px[i] = nx; this.py[i] = ny; this.pz[i] = nz;
        this.mass[i] = m;
        this.invMass[i] = m > 0.0 ? 1.0 / m : 0.0;
        this.tx[i] = nx; this.ty[i] = ny; this.tz[i] = nz;
        this.plasticLimit[i] = Double.MAX_VALUE;
        this.valence[i] = 1;
        return i;
    }

    public int addBeam(int na, int nb, double spring, double damp,
                       double deformForce, double strength, double deformLimit) {
        int i = this.beamTally++;
        this.a[i] = na;
        this.b[i] = nb;
        double dx = this.x[nb] - this.x[na];
        double dy = this.y[nb] - this.y[na];
        double dz = this.z[nb] - this.z[na];
        double len = Math.sqrt(dx * dx + dy * dy + dz * dz);
        this.restLength[i] = len;
        this.originalLength[i] = len;
        this.spring[i] = spring;
        this.damp[i] = damp;
        this.deformForce[i] = deformForce;
        this.strength[i] = strength;
        this.deformLimit[i] = deformLimit;
        this.yieldPos[i] = deformForce;
        this.yieldNeg[i] = -deformForce;
        this.valence[na]++;
        this.valence[nb]++;
        return i;
    }

    public void refreshValence() {
        for (int i = 0; i < this.nodeCount; i++) {
            this.valence[i] = 0;
        }
        for (int i = 0; i < this.beamTally; i++) {
            this.valence[this.a[i]]++;
            this.valence[this.b[i]]++;
        }
        for (int i = 0; i < this.nodeCount; i++) {
            if (this.valence[i] < 1) {
                this.valence[i] = 1;
            }
        }
    }

    /**
     * One Jacobi force pass over every beam.  Axial spring + damper, ROR style
     * asymmetric yield (compression shortens the rest length and keeps the
     * break strength, tension also weakens the beam), then the break test.
     * Deformation comes from the beam's own force, never from a speed formula.
     */
    public void solveBeams(double h) {
        for (int i = 0; i < this.beamTally; i++) {
            if (this.broken[i]) {
                continue;
            }
            int na = this.a[i];
            int nb = this.b[i];
            double dx = this.x[nb] - this.x[na];
            double dy = this.y[nb] - this.y[na];
            double dz = this.z[nb] - this.z[na];
            double len2 = dx * dx + dy * dy + dz * dz;
            if (len2 < 1.0e-18) {
                continue;
            }
            double len = Math.sqrt(len2);
            double ux = dx / len;
            double uy = dy / len;
            double uz = dz / len;
            double extension = len - this.restLength[i];
            double force = this.spring[i] * extension
                    + this.damp[i] * ((this.vx[nb] - this.vx[na]) * ux
                    + (this.vy[nb] - this.vy[na]) * uy
                    + (this.vz[nb] - this.vz[na]) * uz);

            // Permanent set: compression past the deform force shortens L0.
            // The flow has to be a small fraction of the over-yield length per
            // substep; writing "the whole over-yield length" collapsed every
            // beam to its floor on the first frame, which read as 1415 of 1490
            // beams shortened with the truck standing still.
            if (this.armed && force < -this.yieldPos[i] && extension < 0.0) {
                double k = this.spring[i];
                double yieldLength = this.yieldPos[i] / Math.max(1.0e-9, k);
                double overYield = (-extension) - yieldLength;
                double floor = Math.max(0.1,
                        this.originalLength[i] * (1.0 - this.deformLimit[i]));
                // Rate limited: a beam takes a set over many substeps, it does not
                // collapse to its crush limit in one.  Without the rate cap
                // every beam in the truck hit its floor on the first frame.
                double rate = 0.02;
                double want = Math.min(overYield * rate,
                        Math.min(this.originalLength[i] * this.deformLimit[i] * rate,
                                this.restLength[i] - floor));
                if (want > 1.0e-7) {
                    this.restLength[i] -= want;
                    this.plasticWork[i] += this.yieldPos[i] * want;
                    writeFold(na, nb, ux, uy, uz, -want);
                    force = 0.5 * (force - this.yieldPos[i]);
                }
            } else if (force > -this.yieldNeg[i] && extension > 0.0) {
                this.strength[i] -= Math.abs(force) * 0.001;
            }

            this.lastForce[i] = force;
            // Breaking is a crash outcome too: a beam rated below its own
            // weight load would snap off a parked truck.  Same impact gate as
            // plastic flow.
            if (this.armed && Math.abs(force) > this.strength[i]) {
                this.broken[i] = true;
                continue;
            }
            this.fx[na] += force * ux;
            this.fy[na] += force * uy;
            this.fz[na] += force * uz;
            this.fx[nb] -= force * ux;
            this.fy[nb] -= force * uy;
            this.fz[nb] -= force * uz;
        }
    }

    /** A fold is permanent geometry: half of it on each end, shared by valence. */
    private void writeFold(int na, int nb, double ux, double uy, double uz, double step) {
        double half = step * 0.5;
        double wa = 1.0 / this.valence[na];
        double wb = 1.0 / this.valence[nb];
        addPlastic(na, ux * half * wa, uy * half * wa, uz * half * wa);
        addPlastic(nb, -ux * half * wb, -uy * half * wb, -uz * half * wb);
    }

    private void addPlastic(int i, double dx, double dy, double dz) {
        double nx = this.plasticX[i] + dx;
        double ny = this.plasticY[i] + dy;
        double nz = this.plasticZ[i] + dz;
        double limit = this.plasticLimit[i];
        if (limit > 0.0 && limit < Double.MAX_VALUE) {
            double d = Math.sqrt(nx * nx + ny * ny + nz * nz);
            if (d > limit && d > 1.0e-9) {
                double s = limit / d;
                nx *= s;
                ny *= s;
                nz *= s;
            }
        }
        this.plasticX[i] = nx;
        this.plasticY[i] = ny;
        this.plasticZ[i] = nz;
    }

    /**
     * Semi-implicit Euler for one substep.
     *
     * <p>Order matters: forces, then the anchor spring's acceleration, then one
     * position update.  The first version moved the position twice for anchored
     * nodes (once integrating velocity, once blending toward the target), which
     * is a velocity injection -- the parked truck reported 55 m/s of jitter.
     */
    public void integrate(double dt, double gravity, double groundY, double groundFriction) {
        for (int i = 0; i < this.nodeCount; i++) {
            double im = this.invMass[i];
            if (im <= 0.0) {
                continue;
            }
            this.vx[i] += this.fx[i] * im * dt;
            this.vy[i] += this.fy[i] * im * dt + gravity * dt;
            this.vz[i] += this.fz[i] * im * dt;

            // Runaway guard.  A stiff beam against a light node can hand out a
            // velocity the next substep cannot resolve; one NaN frame poisons
            // the whole audit.  60 m/s is twice what a panel reaches in a
            // 130 km/h barrier hit.
            double speed2 = this.vx[i] * this.vx[i] + this.vy[i] * this.vy[i]
                    + this.vz[i] * this.vz[i];
            if (speed2 > 3600.0) {
                double s = 60.0 / Math.sqrt(speed2);
                this.vx[i] *= s;
                this.vy[i] *= s;
                this.vz[i] *= s;
            }

            double k = this.anchorK[i];
            if (k > 0.0) {
                // Implicit damping.  Written explicitly, c*dt goes above 1 for a
                // 200 rad/s mount and the update flips sign every substep --
                // that is the NaN.  Dividing by (1 + c*dt) is stable for any dt.
                double c = 2.0 * Math.sqrt(k);
                double denom = 1.0 + c * dt;
                this.vx[i] = (this.vx[i] + k * (this.tx[i] - this.x[i]) * dt) / denom;
                this.vy[i] = (this.vy[i] + k * (this.ty[i] - this.y[i]) * dt) / denom;
                this.vz[i] = (this.vz[i] + k * (this.tz[i] - this.z[i]) * dt) / denom;
            }

            this.px[i] = this.x[i];
            this.py[i] = this.y[i];
            this.pz[i] = this.z[i];
            this.x[i] += this.vx[i] * dt;
            this.y[i] += this.vy[i] * dt;
            this.z[i] += this.vz[i] * dt;

            if (groundY > -50.0 && this.y[i] < groundY) {
                this.y[i] = groundY;
                if (this.vy[i] < 0.0) {
                    this.vy[i] = 0.0;
                }
                this.vx[i] *= (1.0 - groundFriction * dt * 10.0);
                this.vz[i] *= (1.0 - groundFriction * dt * 10.0);
            }
            this.fx[i] = 0.0;
            this.fy[i] = 0.0;
            this.fz[i] = 0.0;
        }
    }
    public void clearForces() {
        java.util.Arrays.fill(this.fx, 0, this.nodeCount, 0.0);
        java.util.Arrays.fill(this.fy, 0, this.nodeCount, 0.0);
        java.util.Arrays.fill(this.fz, 0, this.nodeCount, 0.0);
    }

    /**
     * Largest step semi-implicit Euler can take for this lattice: the stiffest
     * beam against the lightest of its two nodes.  The old solver hardcoded 40
     * substeps; a lattice that needs 90 and gets 40 explodes instead of
     * deforming, and that is what produced NaN velocities here.
     */
    public double stableStep(double safety) {
        double worst = 0.0;
        for (int i = 0; i < this.beamTally; i++) {
            if (this.broken[i]) {
                continue;
            }
            int na = this.a[i];
            int nb = this.b[i];
            double sum = 0.0;
            if (this.invMass[na] > 0.0) {
                sum += this.invMass[na];
            }
            if (this.invMass[nb] > 0.0) {
                sum += this.invMass[nb];
            }
            if (sum <= 0.0) {
                continue;
            }
            double omega = Math.sqrt(this.spring[i] * sum);
            if (omega > worst) {
                worst = omega;
            }
        }
        double omegaAnchor = 0.0;
        for (int i = 0; i < this.nodeCount; i++) {
            omegaAnchor = Math.max(omegaAnchor, Math.sqrt(Math.max(0.0, this.anchorK[i])));
        }
        double omega = Math.max(worst, omegaAnchor);
        return omega > 1.0e-9 ? safety * 2.0 / omega : 1.0e9;
    }
}
