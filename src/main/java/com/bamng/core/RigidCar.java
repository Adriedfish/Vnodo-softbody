package com.bamng.core;

/**
 * A minimal 2-D rigid body (yaw plane) that carries a Vettura shell and takes
 * the reaction of whatever the shell hits.
 *
 * <p>Why the harness needs it: every barrier test up to now ran the shell only,
 * with the "frame" either following the shell or marching at constant speed.
 * Both are wrong in opposite directions.  Following the shell means the truck
 * never reaches the barrier (it drags itself to a stop first); marching at
 * constant speed means nothing ever stops the frame, so the shell is crushed to
 * 2-18 m of plastic -- more work than the impact carried.
 *
 * <p>A rigid body fixes both with one rule: the frame keeps its momentum, and
 * whatever momentum the shell loses at a contact comes out of the frame.  Mass
 * and yaw inertia are real numbers, so a heavy barrier pushes a light truck and
 * a light truck does not stop a heavy one.
 */
public final class RigidCar {
    public double x;
    public double z;
    public double yaw;
    public double vx;
    public double vz;
    public double yawRate;
    public double mass = 1800.0;
    /** Yaw inertia, kg m^2.  A pickup is roughly mass * (L^2 + W^2) / 12. */
    public double inertia = 3200.0;
    public double length = 5.0;
    public double width = 1.8;

    /** Local (spawn) coordinates of every node, filled by {@link #bind}. */
    private double[] localX;
    private double[] localY;
    private double[] localZ;
    private double[] prevVx;
    private double[] prevVz;
    private SoftNode[] nodes;

    public RigidCar(double x, double z, double vx) {
        this.x = x;
        this.z = z;
        this.vx = vx;
    }

    /** Capture the shell's rest pose and size the inertia from the layout. */
    public void bind(SoftBodyWorld world, double cx, double cz) {
        this.nodes = world.nodeArray();
        int n = this.nodes.length;
        this.localX = new double[n];
        this.localY = new double[n];
        this.localZ = new double[n];
        this.prevVx = new double[n];
        this.prevVz = new double[n];
        double m = 0.0;
        double lo = Double.MAX_VALUE;
        double hi = -Double.MAX_VALUE;
        double wide = 0.0;
        for (int i = 0; i < n; i++) {
            SoftNode node = this.nodes[i];
            this.localX[i] = node.position.x - cx;
            this.localY[i] = node.position.y;
            this.localZ[i] = node.position.z - cz;
            m += node.mass;
            lo = Math.min(lo, this.localX[i]);
            hi = Math.max(hi, this.localX[i]);
            wide = Math.max(wide, Math.abs(this.localZ[i]) * 2.0);
        }
        this.length = Math.max(1.0, hi - lo);
        this.width = Math.max(1.0, wide);
        this.mass = Math.max(400.0, m + 600.0);
        this.inertia = this.mass * (this.length * this.length + this.width * this.width) / 12.0;
        snapVelocities();
    }

    /** Pose at the start of the tick, for the rigid carry. */
    private double prevX;
    private double prevZ;
    private double prevYaw;

    /** Remember the pose before {@link #integrate}. */
    public void beginTick() {
        this.prevX = this.x;
        this.prevZ = this.z;
        this.prevYaw = this.yaw;
    }

    /**
     * Move the shell rigidly with the body: positions, previous positions, anchor
     * targets and velocities all take the same transform.
     *
     * <p>This is the piece that was missing.  Setting only the anchor targets and
     * letting springs drag the shell means every tick starts with a 0.7 m target
     * jump at 50 km/h; the anchor force is clamped, the shell overshoots, and the
     * loop winds up to 200 m/s with zero intrusion.  Carrying the shell instead
     * of pulling it leaves the springs with nothing to do but local crush.
     */
    public void carry(SoftBodyWorld world, double dt) {
        if (this.nodes == null) {
            return;
        }
        double dx = this.x - this.prevX;
        double dz = this.z - this.prevZ;
        double dyaw = this.yaw - this.prevYaw;
        double cos = Math.cos(dyaw);
        double sin = Math.sin(dyaw);
        double vx = dx / Math.max(1.0e-9, dt);
        double vz = dz / Math.max(1.0e-9, dt);
        double omega = dyaw / Math.max(1.0e-9, dt);
        for (int i = 0; i < this.nodes.length; i++) {
            SoftNode node = this.nodes[i];
            // Rotate about the new body centre.
            double rx = node.position.x - this.prevX;
            double rz = node.position.z - this.prevZ;
            double nx = this.x + rx * cos - rz * sin;
            double nz = this.z + rx * sin + rz * cos;
            double prx = node.previous.x - this.prevX;
            double prz = node.previous.z - this.prevZ;
            node.previous.x = this.x + prx * cos - prz * sin;
            node.previous.z = this.z + prx * sin + prz * cos;
            node.position.x = nx;
            node.position.z = nz;
            double trx = node.targetX - this.prevX;
            double trz = node.targetZ - this.prevZ;
            node.targetX = this.x + trx * cos - trz * sin;
            node.targetZ = this.z + trx * sin + trz * cos;
            // Velocity: rotate the existing one, then add the body motion at
            // this node's offset (omega x r).
            double rvx = node.velocity.x * cos - node.velocity.z * sin;
            double rvz = node.velocity.x * sin + node.velocity.z * cos;
            double ox = nx - this.x;
            double oz = nz - this.z;
            node.velocity.x = rvx + vx - omega * oz;
            node.velocity.z = rvz + vz + omega * ox;
            this.prevVx[i] = node.velocity.x;
            this.prevVz[i] = node.velocity.z;
        }
    }

    /** Place every anchor target from the current rigid pose. */
    public void applyPose() {
        double cos = Math.cos(this.yaw);
        double sin = Math.sin(this.yaw);
        for (int i = 0; i < this.nodes.length; i++) {
            SoftNode node = this.nodes[i];
            node.targetX = this.x + this.localX[i] * cos - this.localZ[i] * sin;
            node.targetY = this.localY[i];
            node.targetZ = this.z + this.localX[i] * sin + this.localZ[i] * cos;
        }
    }

    /** Record shell velocities before a step, so the reaction can be measured. */
    public void snapVelocities() {
        if (this.nodes == null) {
            return;
        }
        for (int i = 0; i < this.nodes.length; i++) {
            this.prevVx[i] = this.nodes[i].velocity.x;
            this.prevVz[i] = this.nodes[i].velocity.z;
        }
    }

    /**
     * Take out of the body whatever forward/lateral momentum the shell lost.
     * The torque arm is the node's offset from the body centre, so a corner hit
     * yaws the truck instead of only slowing it.
     */
    public void absorbShellReaction(SoftBodyWorld world) {
        if (this.nodes == null) {
            return;
        }
        double cos = Math.cos(this.yaw);
        double sin = Math.sin(this.yaw);
        double px = 0.0;
        double pz = 0.0;
        double torque = 0.0;
        for (int i = 0; i < this.nodes.length; i++) {
            SoftNode node = this.nodes[i];
            double dvx = node.velocity.x - this.prevVx[i];
            double dvz = node.velocity.z - this.prevVz[i];
            double jx = node.mass * dvx;
            double jz = node.mass * dvz;
            px += jx;
            pz += jz;
            double rx = this.x + this.localX[i] * cos - this.localZ[i] * sin - this.x;
            double rz = this.z + this.localX[i] * sin + this.localZ[i] * cos - this.z;
            torque += rx * jz - rz * jx;
        }
        this.vx += px / Math.max(1.0, this.mass);
        this.vz += pz / Math.max(1.0, this.mass);
        this.yawRate += torque / Math.max(1.0, this.inertia);
        // Structural damping of the yaw mode; a real chassis does not spin on
        // every speck of contact.
        this.yawRate *= 0.98;
    }

    /** Advance the pose by one tick. */
    public void integrate(double dt) {
        this.x += this.vx * dt;
        this.z += this.vz * dt;
        this.yaw += this.yawRate * dt;
        if (Math.abs(this.vx) < 0.02) {
            this.vx = 0.0;
        }
        if (Math.abs(this.vz) < 0.02) {
            this.vz = 0.0;
        }
        if (Math.abs(this.yawRate) < 1.0e-3) {
            this.yawRate = 0.0;
        }
    }
}
