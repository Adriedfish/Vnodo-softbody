package com.bamng.core;

/**
 * A point mass in the soft-body lattice.
 *
 * <p>Positions are world-space metres (Minecraft Y-up).  The local fields are
 * the node's rest offset in the truck frame, so the client can rebuild the
 * kinematic anchor target after the truck moves or yaws without translating
 * every node by hand.</p>
 */
public final class SoftNode {
    public final int index;
    public final Vec3 position = new Vec3();
    public final Vec3 previous = new Vec3();
    public final Vec3 rest = new Vec3();
    public final Vec3 velocity = new Vec3();

    /**
     * Deformation velocity, i.e. node velocity minus the frame velocity.
     * When the body is frame-driven the solver prescribes
     * {@code velocity = frameVelocity + softVelocity} at the start of every
     * substep and stores the remainder back here at the end.  That keeps the
     * rigid part from being eaten by damping (which made the shell drift) and
     * still leaves the wall a real inbound velocity to crush against.
     */
    /** Tick at which this node last resolved a wall contact (-1 = never). */
    public long wallContactTick = -1L;
    /**
     * Direction this node was travelling when it last hit a box (world axes).
     * A contact impulse zeroes the velocity, so the current velocity cannot be
     * used to decide which face to exit through; without this a node deeper than
     * half a block was pushed out of the FAR side.
     */
    public double inboundX, inboundY, inboundZ;
    public double softVx;
    public double softVy;
    public double softVz;

    /** Rest offset in the truck frame (x=forward, y=up, z=lateral). */
    public double localX;
    public double localY;
    public double localZ;

    /** Permanent crush offset accumulated from wall contacts. */
    public double plasticX;
    public double plasticY;
    public double plasticZ;
    /** Whole-vehicle plastic envelope assigned by VehicleBody. */
    public double plasticLimit = Double.MAX_VALUE;
    /**
     * How many beams end at this node.  A fold event used to write its full
     * offset on every node of the beam, so a node where ten rails meet received
     * ten times the drop as soon as those rails folded -- 0.81 m of permanent
     * sag on one barrier hit.  Each node now receives its share, 1/valence, so
     * the total follows the geometry instead of the edge count.  No ceiling is
     * involved: a node with one beam still takes the whole fold.
     */
    public int beamCount = 1;

    /**
     * Per-tick plastic budget.  The narrow phase can run twenty to thirty
     * substeps; without this a sustained wall touch kept adding five
     * centimetres on every substep and the nose buried itself in seconds.
     */
    public long plasticTick = Long.MIN_VALUE;
    public double plasticTickAmount;

    /** Set by the wall narrow phase when this node needs a permanent dent pass. */
    public boolean wallDented;
    public double wallImpactSpeed;
    /** World normal of the deepest wall overlap recorded this tick. */
    public double wallNormalX;
    public double wallNormalY;
    public double wallNormalZ;

    /** Last tick a foreign-body impact was converted into permanent damage. */
    public long foreignImpactTick = Long.MIN_VALUE;

    /** Current anchor target in world space. */
    public double targetX;
    public double targetY;
    public double targetZ;

    public double mass = 1.0;
    public double inverseMass = 1.0;
    public double radius = 0.04;
    public double friction = 0.62;
    public double restitution = 0.02;
    public boolean sleeping;
    public boolean pinned;
    public boolean fixed;

    /** First collision group, matching BeamNG's "only the first group" rule. */
    public String group0 = "body";
    public boolean collision = true;
    public boolean selfCollision = false;
    public boolean staticCollision = true;

    /** Chassis anchor.  Only the core body nodes are anchored; the crumple
     *  zone stays connected through beams and is free to deform. */
    public boolean anchored;
    /** Original authored anchor state, restored when the shell is repaired. */
    public boolean baseAnchored;
    public double anchorStiffness = 120_000.0;
    public double anchorDamping = 700.0;
    /** Plastic moment of the welded joint.  Past this force the joint yields
     *  instead of transmitting an unbounded spring load into a 4 kg node. */
    public double anchorYieldForce = Double.MAX_VALUE;

    /** Largest elastic offset measured during the current crash tick.  The
     *  anchor spring can already be pulling the panel back by the time the
     *  tick ends; baking only the endpoint would lose the crush peak. */
    public double anchorPeakX;
    public double anchorPeakY;
    public double anchorPeakZ;

    /** Logical vehicle part this node belongs to (cab, bed, tailgate...). */
    public String part = "body";
    /** Structural part assigned by PartAssembly (bumper, engine, cab, bed...). */
    public String partName = "";

    /** Contact de-duplication: the last collider this node wrote damage for,
     *  and the tick it happened.  A sliding node re-enters the same box every
     *  substep, and without this window each pass added a fresh dent even
     *  though the normal closing speed had already gone to zero. */
    public int lastBoxContactId;
    public long lastBoxContactTick = -1_000_000L;

    // Accumulated force for the current substep.
    public double forceX;
    public double forceY;
    public double forceZ;

    public SoftNode(int index) {
        this.index = index;
    }

    public void zeroForce() {
        forceX = 0.0;
        forceY = 0.0;
        forceZ = 0.0;
        this.peakForceSq = 0.0;
    }

    public void addForce(double x, double y, double z) {
        forceX += x;
        forceY += y;
        forceZ += z;
        // Diagnostic only: keep the largest single contribution this tick so a
        // runaway node can be traced to a spring instead of guessed at.
        double m2 = x * x + y * y + z * z;
        if (m2 > this.peakForceSq) {
            this.peakForceSq = m2;
        }
    }

    /** Largest single force contribution since the last {@link #clearPeakForce()}. */
    public double peakForceSq;

    public void clearPeakForce() {
        this.peakForceSq = 0.0;
    }

    public void setMass(double mass) {
        this.mass = Math.max(1.0e-6, mass);
        this.inverseMass = (pinned || fixed) ? 0.0 : 1.0 / this.mass;
    }

    public void pin() {
        pinned = true;
        inverseMass = 0.0;
        velocity.set(0.0, 0.0, 0.0);
    }

    public void setFixed(boolean value) {
        fixed = value;
        inverseMass = (pinned || fixed) ? 0.0 : 1.0 / mass;
        if (fixed) {
            velocity.set(0.0, 0.0, 0.0);
        }
    }

    /** Can this node take part in dynamic / self collision? */
    public boolean dynamicCollision() {
        return collision && !fixed;
    }

    /** Static collision is independent of {@link #collision}; fixed nodes can
     *  still collide with static geometry, matching the BeamNG switch matrix. */
    public boolean staticCollisionEnabled() {
        return staticCollision;
    }

    /** Dynamic collision switch (self/external), independent of static. */
    public boolean externalCollisionEnabled() {
        return collision && !fixed;
    }

    /**
     * A road wheel is identified by its structural group, not by the word
     * "tire" in a part name.  Future vehicle/tire packs can use their own part
     * labels as long as they set group0="wheel"; the bed-mounted spare uses
     * group0="bed" and must not be mistaken for a road wheel.  A part name
     * containing "spare" is always excluded, even if a third-party pack
     * accidentally puts it in the wheel group.
     */
    public boolean roadWheel() {
        if (this.part != null
                && this.part.toLowerCase(java.util.Locale.ROOT).contains("spare")) {
            return false;
        }
        // VehicleBody.anchorTireNode then re-tags the concrete corner
        // ("wheel_fl" ...), which is what the authored part-loss path looks
        // for.  Treat those corner labels as road wheels too: without this the
        // tire nodes stopped counting as roadWheel() right after they were
        // anchored, init() put them baseY (0.82 m) below their rest offset and
        // the first target pass snapped them back up, tearing all four wheel
        // tethers at spawn (groupBroken wheel_fl/fr/rl/rr, 18:40 log).
        String g = this.group0;
        return "wheel".equals(g) || "tire".equals(g) || (g != null && g.startsWith("wheel_"))
                || (this.part != null && (this.part.startsWith("tire")
                        || this.part.startsWith("wheel_")));
    }

    public double distanceSquaredTo(double x, double y, double z) {
        double dx = position.x - x;
        double dy = position.y - y;
        double dz = position.z - z;
        return dx * dx + dy * dy + dz * dz;
    }

    @Override
    public String toString() {
        return "node[" + index + "] " + position;
    }
}
