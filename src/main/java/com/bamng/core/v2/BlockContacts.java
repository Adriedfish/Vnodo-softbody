package com.bamng.core.v2;

/**
 * Axis-aligned block contacts on a one-metre grid, the shape Minecraft actually
 * hands a vehicle: {@code addCollisionBox} per block, per collision shape.
 *
 * <p>Broadphase is a hash grid keyed by block coordinate, so a node only tests
 * the blocks it can reach.  Narrowphase is per node against the box it is
 * inside, resolved along the shallowest axis with restitution and Coulomb
 * friction -- the same order a rigid contact solvers uses, but for a soft node.
 *
 * <p>The point of keeping this separate from the beam kernel: a crash has to be
 * decided by *where* the truck touched something.  A barrier that stops the
 * whole nose and a kerb that stops 12 cm of it must produce different cars.
 */
public final class BlockContacts {
    private static final int CELL = 8;

    private double[] minX = new double[64];
    private double[] minY = new double[64];
    private double[] minZ = new double[64];
    private double[] maxX = new double[64];
    private double[] maxY = new double[64];
    private double[] maxZ = new double[64];
    private int boxCount;

    private int[] cellStart;
    private int[] cellItems;
    private int[] cellKey;
    private int cellMask = 4095;

    /** Hits resolved in the last substep, for the audit line. */
    public int lastContacts;
    /** Deepest penetration resolved in the last substep, metres. */
    public double lastDepth;

    public void clear() {
        this.boxCount = 0;
        this.lastContacts = 0;
        this.lastDepth = 0.0;
    }

    public void addBox(double x0, double y0, double z0, double x1, double y1, double z1) {
        if (this.boxCount == this.minX.length) {
            int n = this.boxCount * 2;
            this.minX = java.util.Arrays.copyOf(this.minX, n);
            this.minY = java.util.Arrays.copyOf(this.minY, n);
            this.minZ = java.util.Arrays.copyOf(this.minZ, n);
            this.maxX = java.util.Arrays.copyOf(this.maxX, n);
            this.maxY = java.util.Arrays.copyOf(this.maxY, n);
            this.maxZ = java.util.Arrays.copyOf(this.maxZ, n);
        }
        int i = this.boxCount++;
        this.minX[i] = Math.min(x0, x1);
        this.minY[i] = Math.min(y0, y1);
        this.minZ[i] = Math.min(z0, z1);
        this.maxX[i] = Math.max(x0, x1);
        this.maxY[i] = Math.max(y0, y1);
        this.maxZ[i] = Math.max(z0, z1);
    }

    /** Rebuild the broadphase grid.  Call once per tick, not per substep. */
    public void buildGrid() {
        int slots = this.cellMask + 1;
        if (this.cellStart == null) {
            this.cellStart = new int[slots + 1];
            this.cellKey = new int[slots];
            this.cellItems = new int[Math.max(1, this.boxCount)];
        } else if (this.cellItems.length < this.boxCount) {
            this.cellItems = new int[this.boxCount];
        }
        java.util.Arrays.fill(this.cellKey, Integer.MIN_VALUE);
        int[] counts = new int[slots];
        int entries = 0;
        for (int b = 0; b < this.boxCount; b++) {
            int[] r = cellRange(b);
            entries += (r[1] - r[0] + 1) * (r[3] - r[2] + 1) * (r[5] - r[4] + 1);
            for (int cx = r[0]; cx <= r[1]; cx++) {
                for (int cy = r[2]; cy <= r[3]; cy++) {
                    for (int cz = r[4]; cz <= r[5]; cz++) {
                        counts[hash(key(cx, cy, cz))]++;
                    }
                }
            }
        }
        // One slot per (box, cell) pair: a box spans many cells, so sizing this
        // by the number of boxes overflowed as soon as a wall existed.
        this.cellItems = new int[entries];
        this.cellStart[0] = 0;
        for (int i = 0; i < slots; i++) {
            this.cellStart[i + 1] = this.cellStart[i] + counts[i];
        }
        int[] cursor = java.util.Arrays.copyOf(this.cellStart, slots);
        for (int b = 0; b < this.boxCount; b++) {
            int[] r = cellRange(b);
            for (int cx = r[0]; cx <= r[1]; cx++) {
                for (int cy = r[2]; cy <= r[3]; cy++) {
                    for (int cz = r[4]; cz <= r[5]; cz++) {
                        int c = key(cx, cy, cz);
                        int h = hash(c);
                        this.cellKey[h] = c;
                        this.cellItems[cursor[h]++] = b;
                    }
                }
            }
        }
    }

    /** {cx0,cx1,cy0,cy1,cz0,cz1} for a box, padded by one block. */
    private int[] cellRange(int b) {
        return new int[] {
                (int) Math.floor(this.minX[b]) - 1, (int) Math.floor(this.maxX[b]) + 1,
                (int) Math.floor(this.minY[b]) - 1, (int) Math.floor(this.maxY[b]) + 1,
                (int) Math.floor(this.minZ[b]) - 1, (int) Math.floor(this.maxZ[b]) + 1};
    }

    private static int key(int cx, int cy, int cz) {
        return ((cx & 1023) << 20) | ((cy & 1023) << 10) | (cz & 1023);
    }

    private int hash(int cell) {
        int h = cell * 0x9E3779B9;
        return (h ^ (h >>> 16)) & this.cellMask;
    }

    /**
     * Push every node out of the blocks it is inside and take the impulse.
     * Nodes carried by the rigid frame (anchorK > 0) are pushed but never
     * braked by the ground: a truck body does not slide on its chassis rails,
     * it rolls on tyres.
     */
    public void resolve(BeamArray body, double restitution, double friction,
                        double rollingFriction, double groundY, boolean groundPlane,
                        double frameVx, double dt) {
        for (int i = 0; i < body.nodeCount; i++) {
            double nx = body.x[i];
            double ny = body.y[i];
            double nz = body.z[i];
            boolean carried = body.anchorK[i] > 0.0;

            // Ground: only the tyres touch the world floor.  A real truck's
            // floor pan sits 0.8 m up; touching every node with 0.55 sliding
            // friction meant the shell ground itself to a stop two metres short
            // of the barrier, which is why every crash case read zero damage.
            if (groundPlane && body.tyre[i] && ny < groundY) {
                body.y[i] = groundY;
                if (body.vy[i] < 0.0) {
                    body.vy[i] = -body.vy[i] * restitution;
                    if (Math.abs(body.vy[i]) < 0.05) {
                        body.vy[i] = 0.0;
                    }
                }
                if (!carried) {
                    // A tyre rolls, a rail slides.  Sliding friction on the
                    // body pan sheared 1306 beams while driving straight.
                    double mu = body.tyre[i] ? rollingFriction : friction;
                    // Coulomb, integrated over the substep.  Multiplying the
                    // velocity by (1 - mu) every substep is 45 applications per
                    // tick: a 3 % coefficient ate the whole truck in one tick
                    // and the barrier was never reached.
                    double dv = mu * 9.81 * dt;
                    if (Math.abs(body.vx[i]) <= dv) {
                        body.vx[i] = 0.0;
                    } else {
                        body.vx[i] -= Math.signum(body.vx[i]) * dv;
                    }
                    if (Math.abs(body.vz[i]) <= dv) {
                        body.vz[i] = 0.0;
                    } else {
                        body.vz[i] -= Math.signum(body.vz[i]) * dv;
                    }
                }
                this.lastContacts++;
            }

            if (this.boxCount == 0) {
                continue;
            }
            int h = hash(key((int) Math.floor(nx), (int) Math.floor(ny),
                    (int) Math.floor(nz)));
            if (this.cellStart[h] == this.cellStart[h + 1]) {
                continue;
            }
            for (int s = this.cellStart[h]; s < this.cellStart[h + 1]; s++) {
                int b = this.cellItems[s];
                if (nx < this.minX[b] || nx > this.maxX[b]
                        || ny < this.minY[b] || ny > this.maxY[b]
                        || nz < this.minZ[b] || nz > this.maxZ[b]) {
                    continue;
                }
                // Shallowest-axis separation: the face the node came through.
                double dx0 = nx - this.minX[b];
                double dx1 = this.maxX[b] - nx;
                double dy0 = ny - this.minY[b];
                double dy1 = this.maxY[b] - ny;
                double dz0 = nz - this.minZ[b];
                double dz1 = this.maxZ[b] - nz;
                double best = dx0;
                int axis = 0;
                int sign = -1;
                if (dx1 < best) { best = dx1; axis = 0; sign = 1; }
                if (dy0 < best) { best = dy0; axis = 1; sign = -1; }
                if (dy1 < best) { best = dy1; axis = 1; sign = 1; }
                if (dz0 < best) { best = dz0; axis = 2; sign = -1; }
                if (dz1 < best) { best = dz1; axis = 2; sign = 1; }

                double px = axis == 0 ? sign * best : 0.0;
                double py = axis == 1 ? sign * best : 0.0;
                double pz = axis == 2 ? sign * best : 0.0;
                body.x[i] += px;
                body.y[i] += py;
                body.z[i] += pz;
                this.lastDepth = Math.max(this.lastDepth, best);
                this.lastContacts++;

                // Velocity: reflect the normal component, damp the tangent.
                double vn = body.vx[i] * sign * (axis == 0 ? 1 : 0)
                        + body.vy[i] * sign * (axis == 1 ? 1 : 0)
                        + body.vz[i] * sign * (axis == 2 ? 1 : 0);
                if (vn < -3.0) {
                    body.armed = true;   // a real impact, not a lean
                }
                if (vn < 0.0) {
                    double j = -(1.0 + restitution) * vn;
                    if (axis == 0) { body.vx[i] += sign * j; }
                    if (axis == 1) { body.vy[i] += sign * j; }
                    if (axis == 2) { body.vz[i] += sign * j; }
                }
                if (!carried) {
                    double mu = body.tyre[i] ? rollingFriction : friction;
                    double tangential = 1.0 - mu;
                    if (axis != 0) { body.vx[i] *= tangential; }
                    if (axis != 1) { body.vy[i] *= tangential; }
                    if (axis != 2) { body.vz[i] *= tangential; }
                }
            }
        }
    }
}
