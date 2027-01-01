package com.bamng.core;

import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Map;

/**
 * Force-based soft-body world (M1–M4 core).
 *
 * <p>Step order follows the BeamNG blueprint:</p>
 * <ol>
 *   <li>clear force accumulators;</li>
 *   <li>gravity + chassis anchors + optional wheel forces;</li>
 *   <li>axial spring/damper forces (Jacobi, fixed order);</li>
 *   <li>semi-implicit Euler integration;</li>
 *   <li>damage / plastic flow / break propagation;</li>
 *   <li>ground and static-box collision projection + impulses;</li>
 *   <li>velocity damping and missive recovery.</li>
 * </ol>
 *
 * <p>Collisions are position projections plus impulses, never springs.  This
 * keeps the spring stiffness in its stable range while still stopping a node
 * that has already penetrated a wall.</p>
 */
public final class SoftBodyWorld {
    public static final double GRAVITY = -9.81;
    /** BeamNG's public 2.5 cm collision band. */
    public static final double CONTACT_THICKNESS = 0.025;
    /** 10 cm sleep / query radius in the public spec. */
    public static final double QUERY_RADIUS = 0.10;

    public final List<SoftNode> nodes = new ArrayList<>();
    public final List<SoftBeam> beams = new ArrayList<>();
    public final List<SoftTriangle> triangles = new ArrayList<>();
    private java.util.Map<Integer, java.util.List<SoftBeam>> beamIncidence;
    private int beamIncidenceSize = -1;
    public final List<WheelSuspension> wheels = new ArrayList<>();
    public final List<CollisionBox> collisionBoxes = new ArrayList<>();
    /** Broad phase for static Minecraft block boxes.  Narrow phase stays exact. */
    private static final double COLLISION_CELL = 1.0;
    private static final double COLLISION_PADDING = 0.25;
    private final Map<Long, List<CollisionBox>> collisionGrid = new HashMap<>();
    public final List<StaticMesh> staticMeshes = new ArrayList<>();
    public final DamageGraph damage = new DamageGraph();
    public final ContactPool contacts = new ContactPool();

    /**
     * One wall/block impulse accumulated over the last tick.  The soft shell
     * solves the contact locally; the client reads these and applies the same
     * impulse to Vettura at the actual contact point, so a crushed nose can
     * yaw/roll the truck instead of only denting the render mesh.
     */
    public static final class ContactImpulse {
        public double x;
        public double y;
        public double z;
        public double nx;
        public double ny;
        public double nz;
        public double jx;
        public double jy;
        public double jz;
        public double closingSpeed;
        public int nodeIndex;
        public boolean coupled;

        void set(double x, double y, double z,
                 double nx, double ny, double nz,
                 double jx, double jy, double jz,
                 double closingSpeed, int nodeIndex) {
            this.x = x;
            this.y = y;
            this.z = z;
            this.nx = nx;
            this.ny = ny;
            this.nz = nz;
            this.jx = jx;
            this.jy = jy;
            this.jz = jz;
            this.closingSpeed = closingSpeed;
            this.nodeIndex = nodeIndex;
            this.coupled = false;
        }
    }

    private final List<ContactImpulse> stepContactImpulses = new ArrayList<>();
    private int stepContactImpulseCount = 0;
    private final List<ContactImpulse> stepForeignImpulses = new ArrayList<>();
    private int stepForeignImpulseCount = 0;
    /** Updated with the same union-find used to release anchors.  The render
     *  field uses it to stop a detached cluster from stretching the body mesh
     *  into long black spikes; it is not a physics constraint. */
    private boolean[] detachedMask;

    public boolean[] detachedMask() {
        return this.detachedMask;
    }

    public int stepContactImpulseCount() {
        return this.stepContactImpulseCount;
    }

    public ContactImpulse stepContactImpulse(int index) {
        return this.stepContactImpulses.get(index);
    }

    public int stepForeignImpulseCount() {
        return this.stepForeignImpulseCount;
    }

    public ContactImpulse stepForeignImpulse(int index) {
        return this.stepForeignImpulses.get(index);
    }

    // BC advances outside SoftBodyWorld.step(). Start a new damage epoch
    // once per vehicle tick, never once per neighbour or per solver slice.
    private long foreignEpoch;
    public void clearForeignImpulses() {
        foreignEpoch++;
        this.stepForeignImpulseCount = 0;
    }

    private void recordContactImpulse(double x, double y, double z,
                                      double nx, double ny, double nz,
                                      double jx, double jy, double jz,
                                      double closingSpeed, int nodeIndex) {
        if (this.stepContactImpulseCount >= 4096) {
            return;
        }
        ContactImpulse impulse;
        if (this.stepContactImpulseCount == this.stepContactImpulses.size()) {
            impulse = new ContactImpulse();
            this.stepContactImpulses.add(impulse);
        } else {
            impulse = this.stepContactImpulses.get(this.stepContactImpulseCount);
        }
        impulse.set(x, y, z, nx, ny, nz, jx, jy, jz, closingSpeed, nodeIndex);
        this.stepContactImpulseCount++;
    }

    private void recordForeignImpulse(double x, double y, double z,
                                      double nx, double ny, double nz,
                                      double jx, double jy, double jz,
                                      double closingSpeed, int nodeIndex) {
        if (this.stepForeignImpulseCount >= 4096) {
            return;
        }
        ContactImpulse impulse;
        if (this.stepForeignImpulseCount == this.stepForeignImpulses.size()) {
            impulse = new ContactImpulse();
            this.stepForeignImpulses.add(impulse);
        } else {
            impulse = this.stepForeignImpulses.get(this.stepForeignImpulseCount);
        }
        impulse.set(x, y, z, nx, ny, nz, jx, jy, jz, closingSpeed, nodeIndex);
        this.stepForeignImpulseCount++;
    }

    /** D8: global body namespace.  Group/breakGroup names are local to this
     *  body; no numeric id is ever compared across bodies. */
    private static int NEXT_BODY_ID;
    public final int bodyId = NEXT_BODY_ID++;
    public final int generation = 1;
    private final java.util.Map<String, Integer> localGroups = new java.util.LinkedHashMap<>();
    private SoftNode[] nodeCache;
    private int recommendedCache = -1;
    private int recommendedBeamCount = -1;

    public int localGroup(String name) {
        return localGroups.computeIfAbsent(name, key -> localGroups.size());
    }

    public String namespace(String group) {
        return "body#" + bodyId + ":group:" + group;
    }

    public double groundY = 0.0;
    public double groundFriction = 0.62;
    public GroundMaterial groundMaterial = GroundMaterial.DEFAULT;

    /**
     * Per-tick heightmap patch under the truck.  A single {@link #groundY}
     * value is only correct on flat ground: on a slope the nose sits above
     * or below the centre sample, every node is projected against the wrong
     * plane, and the shell fights the terrain on each step.  The client
     * samples a coarse grid and {@link #groundAt} bilinearly interpolates it.
     */
    public double groundOriginX;
    public double groundOriginZ;
    public double groundStepX = 1.0;
    public double groundStepZ = 1.0;
    public int groundCols;
    public int groundRows;
    public double[] groundHeights = new double[0];

    /** Heightmap under a world position, falling back to the flat plane. */
    public double groundAt(double x, double z) {
        if (this.groundCols < 2 || this.groundRows < 2
                || this.groundHeights.length < this.groundCols * this.groundRows) {
            return this.groundY;
        }
        double fx = (x - this.groundOriginX) / this.groundStepX;
        double fz = (z - this.groundOriginZ) / this.groundStepZ;
        int ix = (int) Math.floor(fx);
        int iz = (int) Math.floor(fz);
        if (ix < 0) { ix = 0; }
        if (iz < 0) { iz = 0; }
        if (ix > this.groundCols - 2) { ix = this.groundCols - 2; }
        if (iz > this.groundRows - 2) { iz = this.groundRows - 2; }
        double tx = Math.max(0.0, Math.min(1.0, fx - ix));
        double tz = Math.max(0.0, Math.min(1.0, fz - iz));
        int i00 = iz * this.groundCols + ix;
        double h00 = this.groundHeights[i00];
        double h10 = this.groundHeights[i00 + 1];
        double h01 = this.groundHeights[i00 + this.groundCols];
        double h11 = this.groundHeights[i00 + this.groundCols + 1];
        double a = h00 + (h10 - h00) * tx;
        double b = h01 + (h11 - h01) * tx;
        return a + (b - a) * tz;
    }

    /** Scratch for the per-substep tunnel sweep; the solver is single-threaded. */
    private final double[] sweepStep = new double[3];
    public double gravityScale = 1.0;
    /** Authored part graph: joints between bumper/engine/cab/bed/chassis. */
    public PartAssembly parts;
    /**
     * Part joints are a crash-load path, not a resting constraint.  Enabled by
     * the client once a crash is registered, off for the settle and for
     * ordinary driving so the joints cannot fight the beam lattice at rest.
     */
    public boolean partsEnabled = false;
    /**
     * Route the beam force pass through the flat-array kernel.
     * -Dvnodo.flat.beams=true switches it on for the equivalence runs.
     */
    public static final boolean FLAT_BEAMS = Boolean.getBoolean("vnodo.flat.beams");
    private com.bamng.core.flat.FlatBeamSolver flatBeams;
    /** Beam count the current node valence was computed from. */
    private int valenceBeamCount = -1;
    /** Per-node sum of incident stiffness, for the implicit integrator. */
    private double[] stiffnessSum;
    private static final boolean IMPLICIT =
            !"false".equals(System.getProperty("vnodo.implicit", "true"));
    /** Substep length, for Coulomb friction. */
    private double substepDt = 0.00125;
    /** Velocity trace for -Dvnodo.traceNode=N (index of a node to watch). */
    private static final int TRACE_NODE = Integer.getInteger("vnodo.traceNode", -1);
    private static final boolean TRACE_ON = TRACE_NODE >= 0;
    private int traceCount;
    private void traceOne(String where, SoftNode node) {
        if (!TRACE_ON || this.traceCount > 400 || node.index != TRACE_NODE) {
            return;
        }
        System.out.printf(java.util.Locale.ROOT,
                "  [n] %-18s vx=%8.3f vy=%7.3f y=%6.3f%n",
                where, node.velocity.x, node.velocity.y, node.position.y);
        this.traceCount++;
    }

    private void traceVel(String where, SoftNode[] array, double h) {
        if (!TRACE_ON || this.traceCount > 40 || TRACE_NODE >= array.length) {
            return;
        }
        SoftNode n = array[TRACE_NODE];
        System.out.printf(java.util.Locale.ROOT, "  [v] %-14s vx=%.4f x=%.4f fx=%.1f%n",
                where, n.velocity.x, n.position.x, n.forceX);
        this.traceCount++;
    }
    /** Per-pass timings for -Dvnodo.profile=true. */
    public long profBeams, profAnchors, profContacts, profDamage;
    public long profGround, profBoxes, profTriangles, profTriPairs;
    /** Per-pass triangle AABBs reused by the pair prefilter. */
    private double[] pairBoxes;
    private Integer[] pairOrder;
    private int[] pairCand;
    private int[] pairMark;
    private int pairStamp;
    // Triangle broadphase: one-metre cells, rebuilt with the boxes.
    private int[] triCellStart = new int[2049];
    private int[] triCellKey = new int[2048];
    private int[] triCellItems = new int[0];
    /** Triangle self-collision counters: pairs examined and pairs that passed the box reject. */
    public long triPairTests, triPairBoxPass;
    public static final boolean PROFILE = Boolean.getBoolean("vnodo.profile");
    /**
     * Velocity carry (prescribe rigid+soft per substep).  Implemented but OFF:
     * the harness shows the soft term cancelling the prescribed rigid velocity
     * within a tick, so it needs the anchor and clamp paths reworked before it
     * can replace the position carry the client uses today.
     */
    private static final boolean VELOCITY_CARRY =
            Boolean.getBoolean("vnodo.carry.velocity");
    /** Impulse contact (wall takes the inbound velocity, reaction to the frame). */
    public static final boolean IMPULSE_CONTACT =
            !"false".equals(System.getProperty("vnodo.contact.impulse", "true"));
    /** Accumulated contact impulse for the current tick, world space. */
    public double contactImpulseX, contactImpulseY, contactImpulseZ;

    /** Penalty contact instead of position projection; see resolveBoxes. */
    private static final boolean COMPLIANT_CONTACT =
            Boolean.getBoolean("vnodo.contact.compliant");
    // ---- diagnostics counters (one log line per phase, see Diagnostics) ----
    public long dbgAnchorApplied, dbgAnchorSlides, dbgBeamYield, dbgBeamBroken;
    public long dbgGround, dbgBoxes, dbgTris, dbgPairs, dbgDamageRuns, dbgLeash;
    public double dbgAnchorMaxLag, dbgAnchorMaxForce, dbgMaxPen, dbgMaxSpeed;
    /** Which path writes plastic: wall dent vs foreign impact. */
    public long dbgPlasticDent, dbgPlasticForeign;
    /**
     * Ring buffer of the last permanent-set writes, so a "who dented this?"
     * question can be answered from the log instead of by bisecting knobs.
     * Read by BamngNcapSuite under -Dvnodo.ncap.debug.
     */
    private static final int WRITE_LOG = 6;
    public final long[] dbgWriteTick = new long[WRITE_LOG];
    public final int[] dbgWriteNode = new int[WRITE_LOG];
    public final double[] dbgWriteAmount = new double[WRITE_LOG];
    public final double[] dbgWriteDepth = new double[WRITE_LOG];
    public final double[] dbgWriteSpeed = new double[WRITE_LOG];
    private int dbgWritePos;
    /**
     * Largest permanent set one wall contact event may write into one node, in
     * metres (0 = uncapped, the shipped behaviour).  The panel lattice sets it:
     * with the authored geometry a contact tick buries a node by v*dt (7.8 cm at
     * 56 km/h) and the old rule wrote exactly that much per event, so 8 km/h
     * still added up to 0.85 m.  The cap is the panel's authored travel per
     * event, not a global ceiling: a high-speed hit still gets more events.
     */
    public double plasticEventCap = 0.0;

    private void recordPlasticWrite(SoftNode node, double amount, double speed, double depth) {
        int k = this.dbgWritePos % WRITE_LOG;
        this.dbgWriteTick[k] = this.frameCounter;
        this.dbgWriteNode[k] = node.index;
        this.dbgWriteAmount[k] = amount;
        this.dbgWriteDepth[k] = depth;
        this.dbgWriteSpeed[k] = speed;
        this.dbgWritePos++;
    }

    /** Last few wall-dent node writes, oldest first. */
    public String dbgWriteDump() {
        StringBuilder sb = new StringBuilder();
        for (int n = 0; n < WRITE_LOG; n++) {
            int k = (this.dbgWritePos + n) % WRITE_LOG;
            if (this.dbgWriteAmount[k] == 0.0) {
                continue;
            }
            sb.append(String.format("[t=%d #%d amt=%.4f pen=%.4f v=%.2f] ",
                    this.dbgWriteTick[k], this.dbgWriteNode[k],
                    this.dbgWriteAmount[k], this.dbgWriteDepth[k], this.dbgWriteSpeed[k]));
        }
        return sb.toString();
    }
    public double dbgCrushTarget, dbgCrushMeasured, dbgCrushServo;
    public long dbgClamps;
    /**
     * Speed (m/s) at which the authored 0.30 m crush floor is reached.  0 keeps
     * the legacy constant floor; the panel lattice sets it so a walking-pace
     * touch cannot crush 30 cm out of the nose.
     */
    public double crushTargetRefSpeed = 0.0;
    /**
     * Most substeps a caller is allowed to ask for.  The shipped lattice fits
     * in 8; a lattice with 5x the members needs more, and the cap is the only
     * place that knows the caller's budget.
     */
    public int substepCap = Integer.getInteger("vnodo.substeps.max", 0);
    private static final boolean WORST_NODE_LOG =
            Boolean.getBoolean("vnodo.log.worstNode");
    private static final boolean FRICTION_SLIP =
            !"false".equals(System.getProperty("vnodo.friction.slip", "true"));
    private static final boolean CRUSH_ZONE_OFF =
            Boolean.getBoolean("vnodo.crushzone.off");
    /** Adaptive substep count; see step(). */
    public static final boolean SUBSTEP_SCALING =
            !"false".equals(System.getProperty("vnodo.substeps.scale", "true"));
    /** Static crush load on the roof, newtons (FMVSS-216 style roof test). */
    public double roofPressForce = 0.0;
    /**
     * Experiment "shell drives itself": no rigid body, four tyre rings push on
     * the ground.  Total drive force in newtons, front wheel steer angle in
     * radians, and per-node wheel index (-1 = not a tyre node).  All three are
     * inert unless a caller sets them (the game keeps them at 0).
     */
    /**
     * Use impulse-based Coulomb friction on the ground (friction window scaled
     * by the normal impulse delivered).  Off by default: the shipped lattice
     * numbers were taken with the legacy mu*g*dt window.
     */
    public boolean impulseFriction = false;
    public double shellDriveForce = 0.0;
    /** Target rolling speed (m/s) for grounded tread nodes; 0 = off. */
    public double shellDriveSpeed = 0.0;
    /** Max acceleration the traction servo may add per second. */
    public double shellDriveAccel = 6.0;
    // ---- experiment "shell drives itself": per-wheel tyre model -------------
    /** Master switch: four wheels with their own spin state drive the shell. */
    public boolean shellWheelDrive = false;
    /** Apply the tyre force at the hub instead of the contact patch (A/B). */
    public boolean shellDriveApplyToHub = false;
    public double shellThrottle = 0.0;
    public double shellBrakeInput = 0.0;
    public double shellSteerInput = 0.0;
    // ---- "shell drives itself" wheel unit: hub + suspension + tyre ----------
    /**
     * True: each wheel is a hub carried by a spring-damper to a chassis mount
     * node; the tyre ring is only a ground-contact probe and the traction acts
     * on the hub (the previous model pushed the soft tread ring and the force
     * was absorbed as shear).
     */
    public boolean shellWheelSuspension = false;
    /** Chassis mount node per wheel (index into world.nodes); -1 = no wheel. */
    public int[] shellWheelMount = null;
    /** Suspension stiffness / damping per wheel (N/m, N s/m). */
    public double shellSuspStiffness = 34_000.0;
    public double shellSuspDamping = 3_000.0;
    /** Longitudinal/lateral location stiffness (control-arm surrogate). */
    public double shellSuspLocStiffness = 250_000.0;
    public double shellSuspLocDamping = 2_500.0;
    /** Suspension travel limit (m): dy is clamped to +-travel, beyond = bump stop. */
    public double shellSuspTravel = 0.25;
    private final double[] shellSuspRestX = new double[4];
    private final double[] shellSuspRestY = new double[4];
    private final double[] shellSuspRestZ = new double[4];
    private boolean shellSuspRestSet = false;
    /** Last suspension load per wheel (N) — diagnostic / normal load source. */
    public final double[] shellSuspLoad = new double[4];
    public final double[] shellSuspTravelLast = new double[4];
    /** Bump-stop stiffness (N/m), engaged when travel is exceeded. */
    public double shellSuspBumpStiffness = 400_000.0;
    public double shellWheelRadius = 0.360;
    public double shellWheelInertia = 1.4;
    /** N m per driven wheel at full throttle. */
    public double shellDriveTorque = 1600.0;
    /** N m per wheel at full brake. */
    public double shellBrakeTorque = 3000.0;
    public double shellTyreMu = 0.9;
    /** Longitudinal slip ratio -> fraction of mu*N (per unit slip). */
    public double shellTyreStiffness = 8.0;
    /** Lateral slip angle (rad) -> fraction of mu*N. */
    public double shellCornerStiffness = 6.0;
    public double[] shellWheelOmega = new double[4];
    /** Last longitudinal / lateral tyre force per wheel, newtons (diagnostic). */
    public final double[] shellWheelLastFx = new double[4];
    public final double[] shellWheelLastFy = new double[4];
    public final double[] shellWheelLastVLong = new double[4];
    public final double[] shellWheelLastVLat = new double[4];
    public final int[] shellWheelLastContacts = new int[4];
    public int shellWheelContactCount = 0;
    public double shellDriveSteer = 0.0;
    public int[] shellDriveWheel = null;
    private int shellDriveContacts = 0;
    private double shellDriveMassRatio = 1.0;
    private boolean[] shellDriveGrounded = new boolean[4];
    private int roofNodeCount = -1;
    public double globalDamping =
            Double.parseDouble(System.getProperty("vnodo.damping", "0.120"));
    /** Per-substep velocity factor derived from globalDamping once per tick. */
    private double substepDamping = 1.0;
    /** Ticks a (node, collider) pair is blocked from writing new damage. */
    public static final int CONTACT_COOLDOWN_TICKS = 8;
    /** Hard ceiling on a single node's acceleration, in m/s^2 (about 255 g). */
    /** Per-node acceleration ceiling.  Configurable for the anchor A/B runs. */
    public static final double MAX_NODE_ACCEL = Double.parseDouble(
            System.getProperty("vnodo.maxAccel", "2500"));
    /**
     * Driving ceiling.  The 2500 m/s^2 crash value throttled the frame
     * transmission while simply driving: the shell tracked 78 % of the
     * commanded speed and fell 9 m behind its own chassis in ten seconds.
     */
    public static final double MAX_NODE_ACCEL_DRIVE = Double.parseDouble(
            System.getProperty("vnodo.maxAccel.drive", "20000"));
    /** Ceiling on node speed, above anything a real barrier hit produces. */
    public static final double MAX_NODE_SPEED = 45.0;
    /** How many node force sums hit the acceleration ceiling this tick. */
    public int forceClampEvents;
    /** How many node velocities the numerical guard has rescaled this tick. */
    public int clampEvents;
    public double contactWarmStart = 0.5;
    /** F10: L2 body isolation, so one poisoned body cannot infect the world. */
    public boolean isolated;
    public int nanEvents;
    public int nanSubsteps;
    /** F7: last tick wall-clock cost, split into integration and narrow phase. */
    public long lastStepNanos;
    public long lastSubstepNanos;
    public double airDensity = 1.225;
    public double windX;
    public double windY;
    public double windZ;

    /** Kept for old callers; the force solver uses substeps, not PBD iterations. */
    public int constraintIterations = 4;
    public double throttle;
    public double brake;
    public double steer;

    /** Diagnostics. */
    public int lastSubsteps = 1;
    private int substepIndex;
    /**
     * Shell self collision is a stabiliser, not ground contact.  Running the
     * full 464-triangle narrow phase on every one of 80 substeps cost ~9M
     * closest-point tests per tick and was the main stutter source.  Static
     * ground/box contacts still run every substep.
     */
    private static final int TRIANGLE_COLLISION_STRIDE = 4;
    /**
     * Triangle-vs-triangle self-collision is only meaningful once the shell is
     * actually deforming.  Running it while cruising cost 7-80 ms of a 50 ms
     * tick (the profile in the 15:06 log shows pairs dominating every frame),
     * and found no contacts at all (triContacts=0).  Keep it inside the crash
     * window; -Dvnodo.pairs.crashOnly=false restores the old behaviour.
     */
    private static final boolean PAIRS_CRASH_ONLY =
            !"false".equals(System.getProperty("vnodo.pairs.crashOnly", "true"));
    public int lastContacts = 0;
    /** Wall/block contacts only; ground-plane contacts are excluded. */
    public int lastBoxContacts = 0;
    /**
     * Wall/block contacts accumulated over every substep of the last tick.
     * lastBoxContacts intentionally reflects only the final substep (HUD and
     * per-substep collision fast path); the client crash fallback needs the
     * whole tick or an early contact that clears by the last substep is lost.
     */
    public int lastStepBoxContacts = 0;
    /**
     * Front-only wall contacts accumulated over the tick.  A side scrape or
     * tail contact must not select the twenty-to-thirty-substep crash path.
     */
    public int lastStepFrontBoxContacts = 0;
    /** Final-substep front-only contacts, for the same fast path as above. */
    public int lastFrontBoxContacts = 0;
    /** Rear/tailgate-only wall contacts; reverse impacts use these. */
    public int lastStepRearBoxContacts = 0;
    public int lastRearBoxContacts = 0;
    /**
     * Tall, near-vertical box faces touched by the front/rear crush groups
     * during the last tick.  A terrain lip has a low top face and is excluded;
     * a wall remains tall above the contact node.  The client uses this to
     * recognise a real wall even when Vettura has already stopped the rigid
     * entity and the tick-to-tick speed drop is small.
     */
    public int lastStepFrontWallContacts = 0;
    public int lastStepRearWallContacts = 0;
    public double lastStepFrontWallImpact = 0.0;
    public double lastStepRearWallImpact = 0.0;
    /** Strongest wall contact normal for the last tick (world axes). */
    public double lastStepFrontWallNormalX = 0.0;
    public double lastStepFrontWallNormalZ = 0.0;
    public double lastStepRearWallNormalX = 0.0;
    public double lastStepRearWallNormalZ = 0.0;
    public double lastStepFrontWallSpeedLoss = 0.0;
    public double lastStepRearWallSpeedLoss = 0.0;
    /**
     * Rigid truck velocity in world axes, supplied by the client before the
     * step.  It is used to recognise that the shell reached a wall and to
     * size the crush target, not as an extra shell impulse: Vettura already
     * resolves the rigid hull against the block.
     */
    /** World position of the current impact, NaN when there is no live hit. */
    public double crashEpicentreX = Double.NaN;
    public double crashEpicentreZ = Double.NaN;
    /** Radius around the impact that is allowed to yield permanently. */
    public double crushRadius = 1.6;
    /** Set by the client / driving harness: the shell is being carried by a frame. */
    public boolean frameDriven = false;
    public double rigidVelX = 0.0;
    public double rigidVelY = 0.0;
    public double rigidVelZ = 0.0;
    public int lastFrontWallContacts = 0;
    public int lastRearWallContacts = 0;
    public double lastFrontWallImpact = 0.0;
    public double lastRearWallImpact = 0.0;
    public double lastFrontWallNormalX = 0.0;
    public double lastFrontWallNormalZ = 0.0;
    public double lastRearWallNormalX = 0.0;
    public double lastRearWallNormalZ = 0.0;
    public double lastFrontWallSpeedLoss = 0.0;
    public double lastRearWallSpeedLoss = 0.0;
    private long plasticTick = 0;
    private static final double PLASTIC_MIN_NORMAL_SPEED = 1.2;
    /** Whole-vehicle envelope, replaced by VehicleBody from layout size. */
    public double globalPlasticLimit = Double.POSITIVE_INFINITY;

    /**
     * Permanent plastic ceiling for the chassis/cab shell.  The crash ceilings
     * only bound the authored crush panels; body beams run the continuous
     * plasticity path, and before this cap a single impact could flow the cab
     * nodes all the way to the whole-vehicle envelope (3.1 m), which the
     * renderer draws as black spikes.  0.30 m is more than a 20 % cab collapse
     * and still keeps the shell a truck.
     */
    public double chassisPlasticLimit = 0.30;
    /** Local-space rest extents, used for layered force attenuation. */
    private double minRestX = Double.POSITIVE_INFINITY;
    private double maxRestX = -Double.POSITIVE_INFINITY;
    private static final double WALL_DENT_MIN_NORMAL_SPEED = 1.2;
    /** Number of static boxes handed to the exact narrow phase during the last tick. */
    public long lastBoxCandidates = 0;
    public double maxPenetration = 0.0;
    public double lastBeamForce = 0.0;
    /** Cached maximum plastic displacement on the authored crush panels. */
    public double panelPlasticDepth = 0.0;
    /** Front-only plastic depth, so backing into a wall cannot fold the nose. */
    public double panelFrontDepth = 0.0;
    public int degenerateTriangles = 0;
    public int lastTriangleContacts = 0;
    public boolean triangleCollision = true;
    /** Static bodies and tests keep damage live; the live client shell turns
     *  this off while it is merely driving so the 1912-beam damage scan is not
     *  run once per tick for a condition that cannot change until the shell
     *  actually touches something. */
    public boolean damageUpdateEnabled = false;

    /** Damage-window state from the previous tick, for the falling edge. */
    private boolean damageWindowWasOpen = false;
    /**
     * Set by the client before {@link #step}: the truck has finished spawning
     * and a tall wall contact is allowed to write plastic on its first tick,
     * even though the crash hot window has not opened yet.
     */
    public boolean crashGateArmed = false;
    /**
     * Speed the truck was actually carrying when it reached the wall, plus
     * the direction it was moving.  Vettura resolves its rigid hull against
     * the block before the soft step runs, so by the time a node touches the
     * wall the entity has already been stopped and {@link #rigidVel} carries
     * only the residual 2-3 m/s.  Judging the crush from that residual made a
     * 47 km/h hit register as a 3 m/s tap and produced a 5 cm dent.  The
     * client therefore hands the pre-hit speed in here; it is applied only
     * along the wall normal and only when a tall wall is actually touched.
     */
    public double crashApproachSpeed = 0.0;
    public double crashApproachDirX = 0.0;
    public double crashApproachDirZ = 0.0;
    private boolean wallContactThisStep = false;
    /**
     * Beam-level wall settlement is a one-shot per crash event.  The narrow
     * phase re-flags the same nodes every tick while the truck is resting on
     * the wall; without this guard a long contact kept shortening the same
     * beams until the 5 cm floor, even though the panel plastic was already
     * capped.
     */
    private boolean wallDentAppliedThisEvent = false;
    /** Node-level wall plastic is also one-shot per crash event.  The old path
     *  added the authored impact term on every substep while the truck was
     *  held against the wall, which turned a 14 m/s reverse hit into metres
     *  of permanent panel translation. */
    private boolean wallPlasticAppliedThisEvent = false;
    /** Tick of the last permanent-set write, for the crush re-apply interval. */
    private long wallPlasticTick = -1000L;
    /** Total permanent displacement allowed for foreign-body contacts per tick. */
    private double foreignDamageBudget = 0.25;
    /** Per-crash plastic ceiling for the authored front/rear panels.  The
     *  old solver added up to 6 cm per node per tick for as long as the
     *  crash window stayed open.  A truck resting against the wall after
     *  the first contact therefore accumulated 1.7 m of plastic and the
     *  front shell was translated into the cab.  These ceilings are set
     *  from the real crush target at crash registration. */
    public double frontPlasticLimit = Double.POSITIVE_INFINITY;
    public double rearPlasticLimit = Double.POSITIVE_INFINITY;
    /** C10: triangles with no collidable node within 10 cm for this many
     *  substeps stop participating in the narrow phase. */
    public int sleepFrames = 12;
    public int sleepingTriangles = 0;
    public final List<String> spawnContacts = new ArrayList<>();
    /** E1/E3: closed pressure chambers evaluated once per substep. */
    public final List<PressureVolume> pressureVolumes = new ArrayList<>();
    private long frameCounter = 0;
    private int substepCounter = 0;

    public void addNode(SoftNode node) {
        nodes.add(node);
        this.minRestX = Math.min(this.minRestX, node.rest.x);
        this.maxRestX = Math.max(this.maxRestX, node.rest.x);
        this.nodeCache = null;
    }

    public SoftNode[] nodeArray() {
        // The solver asks for this array several times per tick.  Rebuilding a
        // fresh 314-element array each call was avoidable garbage on the main
        // thread.
        SoftNode[] cache = this.nodeCache;
        if (cache == null || cache.length != nodes.size()) {
            cache = nodes.toArray(new SoftNode[0]);
            this.nodeCache = cache;
        }
        return cache;
    }

    /** Call once per client tick before {@link #step}.  The client rebuilds
     *  the nearby block colliders from Minecraft's collision shapes. */
    public void clearCollisionBoxes() {
        collisionBoxes.clear();
        collisionGrid.clear();
        maxPenetration = 0.0;
    }

    public void addCollisionBox(double minX, double minY, double minZ,
                                double maxX, double maxY, double maxZ) {
        if (maxX - minX < 1.0e-4 || maxY - minY < 1.0e-4 || maxZ - minZ < 1.0e-4) {
            return;
        }
        CollisionBox box = new CollisionBox(minX, minY, minZ, maxX, maxY, maxZ);
        collisionBoxes.add(box);
        indexCollisionBox(box);
    }

    /**
     * Move the rigid frame of the vehicle by (dx,dy,dz): the anchor targets     * travel with the body, so the shell is not strained by the frame's motion.
     *
     * <p>This is what the client gets for free from Vettura's rigid body: the
     * truck moves and every node's target moves with it, so only a wall can
     * compress the shell.  A headless harness that instead applies a velocity
     * to the free nodes while the anchors stay nailed to their spawn positions
     * is simulating a frame bolted to the ground and a shell fired at 28 m/s —
     * it crushes itself with no wall anywhere near it.  That artefact was
     * measured: with the barrier 100 m away the "100 km/h head-on" row still
     * shortened 85 beams and wrote 6 cm of plastic.
     */
    /**
     * Client crash response: write a bounded permanent dent around the impact
     * point without waiting for a block contact.
     *
     * <p>Why this exists: in game the shell is carried by Vettura's rigid truck.
     * Vettura's own hull stops at the block face, so the shell can arrive at the
     * wall with zero overlap and never register a contact — the reported
     * "collides, nothing happens".  The headless NCAP harness always puts the
     * wall beyond the nose, so it never saw this.  registerCrash() already knows
     * the impact point, the wall normal and the energy-scaled crush depth; this
     * applies that depth as permanent set to the panels facing the hit, capped
     * by each node's own plasticLimit, so the visible crush matches the impact
     * the truck actually took.</p>
     *
     * @return how many nodes took permanent set
     */
    public int applyCrashPulse(double hitX, double hitY, double hitZ,
                               double nx, double nz, double depth, boolean front) {
        if (depth <= 1.0e-4) {
            return 0;
        }
        double len = Math.sqrt(nx * nx + nz * nz);
        if (len < 1.0e-6) {
            return 0;
        }
        nx /= len;
        nz /= len;
        double radius = Double.parseDouble(
                System.getProperty("vnodo.crash.pulseRadius", "1.7"));
        double radiusSq = radius * radius;
        int written = 0;
        for (SoftNode node : nodes) {
            if (node.roadWheel() || node.fixed || node.pinned) {
                continue;
            }
            double dx = node.position.x - hitX;
            double dy = node.position.y - hitY;
            double dz = node.position.z - hitZ;
            double d2 = dx * dx + dy * dy + dz * dz;
            if (d2 > radiusSq) {
                continue;
            }
            // Only the face that met the wall takes the dent.
            if (dx * nx + dz * nz > 0.35) {
                continue;
            }
            double falloff = 1.0 - Math.sqrt(d2) / radius;
            double amount = depth * falloff * falloff;
            if (amount <= 1.0e-5) {
                continue;
            }
            // Never past the node's own panel envelope: this is the same ceiling
            // the solver uses, so a pulse cannot do what a contact cannot.
            double limit = Double.isFinite(node.plasticLimit) ? node.plasticLimit : depth;
            double current = Math.sqrt(node.plasticX * node.plasticX
                    + node.plasticY * node.plasticY + node.plasticZ * node.plasticZ);
            double room = Math.max(0.0, limit - current);
            amount = Math.min(amount, room);
            if (amount <= 1.0e-5) {
                continue;
            }
            node.plasticX += nx * amount;
            node.plasticZ += nz * amount;
            written++;
        }
        if (written > 0) {
            this.dbgCrashPulse += written;
            this.panelFrontDepth = Math.max(this.panelFrontDepth, depth);
            if (Boolean.getBoolean("vnodo.log.crash") || front) {
                // One line per pulse: enough to tell a missing crash from a
                // crash with no visible crush, without a debugger.
                org.slf4j.Logger log = null;
                try {
                    log = com.bamng.BamngMod.LOGGER;
                } catch (Throwable ignored) {
                    // headless
                }
                if (log != null) {
                    log.info("[VNODO] crash pulse depth={} nodes={}", depth, written);
                }
            }
        }
        return written;
    }

    public long dbgCrashPulse = 0L;

    public void advanceRigidFrame(double dx, double dy, double dz) {
        if (dx == 0.0 && dy == 0.0 && dz == 0.0) {
            return;
        }
        for (SoftNode node : this.nodes) {
            node.targetX += dx;
            node.targetY += dy;
            node.targetZ += dz;
            node.anchorPeakX += dx;
            node.anchorPeakY += dy;
            node.anchorPeakZ += dz;
        }
    }

    /**
     * Count how many beams meet at each node.  Called once after the lattice is
     * built; a fold event divides its permanent offset by this, so a shared
     * seam node does not collect one full fold per incident rail.
     */
    public void refreshBeamValence() {
        for (SoftNode node : this.nodes) {
            node.beamCount = 0;
        }
        for (SoftBeam beam : this.beams) {
            if (beam.a >= 0 && beam.a < this.nodes.size()) {
                this.nodes.get(beam.a).beamCount++;
            }
            if (beam.b >= 0 && beam.b < this.nodes.size()) {
                this.nodes.get(beam.b).beamCount++;
            }
        }
        for (SoftNode node : this.nodes) {
            if (node.beamCount < 1) {
                node.beamCount = 1;
            }
        }
        refreshStiffnessSum();
    }

    /**
     * Sum of the incident beam stiffness per node, used for the implicit
     * (mass-scaled) integrator.  Recomputed whenever the beam set changes;
     * a broken beam only ever removes stiffness, so the cached value stays a
     * safe upper bound in between.
     */
    public void refreshStiffnessSum() {
        int n = this.nodes.size();
        if (this.stiffnessSum == null || this.stiffnessSum.length != n) {
            this.stiffnessSum = new double[n];
        }
        java.util.Arrays.fill(this.stiffnessSum, 0.0);
        for (SoftBeam beam : this.beams) {
            if (beam.broken) {
                continue;
            }
            double k = Math.max(beam.beamSpring, beam.beamSpringCompress);
            if (beam.a >= 0 && beam.a < n) {
                this.stiffnessSum[beam.a] += k;
            }
            if (beam.b >= 0 && beam.b < n) {
                this.stiffnessSum[beam.b] += k;
            }
        }
        for (SoftNode node : this.nodes) {
            this.stiffnessSum[node.index] += node.anchorStiffness;
        }
    }

    /**
     * Minimum substeps needed for semi-implicit Euler given the stiffest beam.
     * The caller can override this but must not quietly run a step that is
     * outside the stability envelope.
     */
    private static final int FIXED_SUBSTEPS =
            Integer.getInteger("vnodo.substeps", 0);

    public int recommendedSubsteps(double dt) {
        if (FIXED_SUBSTEPS > 0) {
            return FIXED_SUBSTEPS;
        }
        // Beam stiffness and node masses do not change after construction;
        // broken beams only reduce the stiffness sum, so the first answer is
        // still a safe upper bound.  This used to be recomputed twice every
        // tick (two full 1912-beam passes) just to log the same number.
        if (this.recommendedCache > 0 && this.recommendedBeamCount == beams.size()) {
            return this.recommendedCache;
        }
        SoftNode[] array = nodeArray();
        double[] stiffnessSum = new double[array.length];
        for (SoftBeam beam : beams) {
            if (!beam.broken) {
                stiffnessSum[beam.a] += beam.beamSpring;
                stiffnessSum[beam.b] += beam.beamSpring;
            }
        }
        double minStable = Double.POSITIVE_INFINITY;
        for (int i = 0; i < array.length; i++) {
            if (stiffnessSum[i] <= 0.0 || array[i].mass <= 0.0 || array[i].inverseMass <= 0.0) {
                continue;
            }
            double omega = Math.sqrt(stiffnessSum[i] * array[i].inverseMass);
            if (omega > 1.0e-9) {
                minStable = Math.min(minStable, 2.0 / omega);
            }
        }
        int result;
        if (!Double.isFinite(minStable) || minStable > dt) {
            result = 1;
        } else {
            result = Math.max(1, (int) Math.ceil(dt / (0.5 * minStable)));
        }
        int cap = this.substepCap > 0 ? this.substepCap
                : Integer.getInteger("vnodo.substeps.max", 8);
        if (cap > 0 && result > cap) {
            result = cap;
        }
        this.recommendedCache = result;
        this.recommendedBeamCount = beams.size();
        return result;
    }

    public void step(double dt, int substeps) {
        // Crash frames get extra substeps: a 130 km/h tick moves 1.8 m, and at 8
        // substeps the contact is resolved 0.7 m inside the barrier (transient,
        // but it eats energy that should fold metal).  Doubling only while the
        // damage window is open keeps normal driving at the cheap rate.
        if (this.damageUpdateEnabled
                && !"false".equals(System.getProperty("vnodo.substeps.crashBoost", "false"))) {
            substeps = Math.min(24, substeps * 2);
        }
        if (substeps < 1) {
            throw new IllegalArgumentException("substeps must be >= 1");
        }
        if (isolated) {
            return;
        }
        // Beam valence is what divides a fold event's permanent offset, so it
        // has to be right before the first solve.  Recomputed whenever the beam
        // set changes (tires are added after the chassis).
        if (this.beams.size() != this.valenceBeamCount) {
            refreshBeamValence();
            this.valenceBeamCount = this.beams.size();
            // Beam set changed (tyres arrive after the chassis): rebuild the
            // flat kernel so both paths cover the same beams.
            this.flatBeams = FLAT_BEAMS
                    ? new com.bamng.core.flat.FlatBeamSolver(this.beams) : null;
        }
        long stepStart = System.nanoTime();
        // Substeps exist for stability at speed: a parked shell does not need
        // forty of them.  Scaling by how fast the shell is actually moving is
        // worth 2.5-4x on the client, where a tick already costs 12-23 ms of a
        // 50 ms budget.  -Dvnodo.substeps.scale=false restores the old count.
        if (SUBSTEP_SCALING && substeps >= 16) {
            double vmax2 = 0.0;
            SoftNode[] fast = nodeArray();
            for (SoftNode n : fast) {
                double v2 = n.velocity.x * n.velocity.x + n.velocity.y * n.velocity.y
                        + n.velocity.z * n.velocity.z;
                if (v2 > vmax2) {
                    vmax2 = v2;
                }
            }
            double vmax = Math.sqrt(vmax2);
            // Conservative on purpose.  A stiff probe (BamngBeamYieldTest) went
            // unstable at 44 m/s once the count dropped to half, so the parked
            // case keeps 75 % and slow rolling 90 %: the win that matters comes
            // from the self-collision gate, not from starving the integrator.
            if (vmax < 0.05) {
                substeps = Math.max(8, (int) Math.round(substeps * 0.75));
            } else if (vmax < 1.5) {
                substeps = Math.max(10, (int) Math.round(substeps * 0.9));
            }
        }
        if (WORST_NODE_LOG) {
            SoftNode worst = null;
            double best = 1.0;
            for (SoftNode n : nodeArray()) {
                double v = n.velocity.length();
                if (v > best) { best = v; worst = n; }
            }
            if (worst != null) {
                System.out.printf(java.util.Locale.ROOT,
                        "WORST t=%d node=%d v=%.2f pos=(%.3f,%.3f,%.3f) target=(%.3f,%.3f,%.3f) anchored=%b mass=%.2f%n",
                        this.frameCounter, worst.index, best,
                        worst.position.x, worst.position.y, worst.position.z,
                        worst.targetX, worst.targetY, worst.targetZ,
                        worst.anchored, worst.mass);
            }
        }
        lastSubstepNanos = 0L;
        lastBoxCandidates = 0L;
        this.clampEvents = 0;
        this.forceClampEvents = 0;
        this.dbgAnchorApplied = 0L;
        this.dbgAnchorSlides = 0L;
        this.dbgBeamYield = 0L;
        this.dbgBeamBroken = 0L;
        this.dbgGround = 0L;
        this.dbgBoxes = 0L;
        this.dbgTris = 0L;
        this.dbgPairs = 0L;
        this.dbgDamageRuns = 0L;
        this.dbgLeash = 0L;
        this.dbgAnchorMaxLag = 0.0;
        this.dbgAnchorMaxForce = 0.0;
        this.dbgMaxPen = 0.0;
        this.dbgMaxSpeed = 0.0;
        this.dbgClamps = 0L;
        this.contactImpulseX = 0.0;
        this.contactImpulseY = 0.0;
        this.contactImpulseZ = 0.0;
        this.profBeams = 0;
        this.profAnchors = 0;
        this.profContacts = 0;
        this.profDamage = 0;
        this.profGround = 0;
        this.profBoxes = 0;
        this.profTriangles = 0;
        this.profTriPairs = 0;
        this.triPairTests = 0;
        this.triPairBoxPass = 0;
        // globalDamping is a per-TICK fraction of velocity, not a per-substep
        // one.  With 48 substeps the old 1 - c*h form removed almost nothing
        // (c*h was 5e-5 per substep), which is why the shell rang for seconds
        // after a hit.  Convert once per tick so the value means what it says.
        double perTick = Math.max(0.0, Math.min(0.95, this.globalDamping));
        this.substepDamping = Math.pow(1.0 - perTick, 1.0 / substeps);
        // HUD penetration is a per-tick diagnostic.  It used to reset only
        // when the block collider was rebuilt (every 10 ticks while parked),
        // so a stale spawn penetration showed 5 m under a perfectly resting
        // truck.  Reset every step instead.
        maxPenetration = 0.0;
        lastStepBoxContacts = 0;
        lastStepFrontBoxContacts = 0;
        lastStepRearBoxContacts = 0;
        lastStepFrontWallContacts = 0;
        lastStepRearWallContacts = 0;
        lastStepFrontWallImpact = 0.0;
        lastStepRearWallImpact = 0.0;
        lastStepFrontWallNormalX = 0.0;
        lastStepFrontWallNormalZ = 0.0;
        lastStepRearWallNormalX = 0.0;
        lastStepRearWallNormalZ = 0.0;
        lastStepFrontWallSpeedLoss = 0.0;
        lastStepRearWallSpeedLoss = 0.0;
        this.stepContactImpulseCount = 0;
        plasticTick++;
        foreignEpoch++;
        this.foreignDamageBudget = 0.25;
        // Falling edge of the crash window: freeze the offset the anchored
        // cab/body actually reached.  Otherwise the anchor spring returns the
        // panel to its authored position the moment the window closes, which
        // is what made the in-session result look rubbery while a world reload
        // (rest shape + plastic only) looked correct.
        if (this.damageWindowWasOpen && !this.damageUpdateEnabled) {
            bakeAnchoredOffsets(1.0);
            // A closed window ends the current crush event.  The next wall
            // contact may settle beams again, but it must not inherit the
            // one-shot guard from the previous crash.
            this.wallDentAppliedThisEvent = false;
            this.wallPlasticAppliedThisEvent = false;
        }
        boolean hadWallContactLastStep = this.wallContactThisStep;
        if (this.damageUpdateEnabled && !this.damageWindowWasOpen) {
            // Rising edge is a new crash event even when the shell already
            // carries plastic from an earlier hit.  The old extra
            // panelPlasticDepth < 0.02 condition left the one-shot guards
            // latched after the first bump, so the next high-speed impact
            // could not write any new panel plastic or settle any beams.
            this.wallDentAppliedThisEvent = false;
            this.wallPlasticAppliedThisEvent = false;
        }
        if (!this.damageUpdateEnabled && !hadWallContactLastStep) {
            // A low-speed first touch that never opened a window is over.
            this.wallDentAppliedThisEvent = false;
            this.wallPlasticAppliedThisEvent = false;
        }
        this.damageWindowWasOpen = this.damageUpdateEnabled;
        lastSubsteps = substeps;
        wallContactThisStep = false;
        // Rest-length folding is permanent damage.  It is enabled only for
        // the crash window; ordinary driving compression must stay elastic.
        for (SoftBeam beam : beams) {
            beam.foldEnabled = this.damageUpdateEnabled;
            beam.plasticEnabled = this.damageUpdateEnabled;
        }
        double h = dt / substeps;
        this.substepDt = h;
        SoftNode[] array = nodeArray();
        if (FLAT_BEAMS && this.flatBeams != null) {
            this.flatBeams.beginTick();
        }
        for (int s = 0; s < substeps; s++) {
            long substepStart = System.nanoTime();
            substepCounter++;
            this.substepIndex = s;
            substep(array, h);
            lastSubstepNanos += System.nanoTime() - substepStart;
        }
        if (FLAT_BEAMS && this.flatBeams != null) {
            // Mirror the rest of the material state once per tick instead of
            // once per substep.  Per-substep mirroring cost more than the
            // layout saved (123 ms vs 116 ms per tick): the kernel was fast and
            // the write-back was the bottleneck.
            this.flatBeams.endTick();
        }
        if (PROFILE) {
            System.out.printf(java.util.Locale.ROOT,
                    "PROFILE beams=%.1f anchors=%.1f contacts=%.1f (ground %.1f boxes %.1f tri %.1f pairs %.1f) damage=%.1f ms/tick%n",
                    this.profBeams / 1.0e6, this.profAnchors / 1.0e6,
                    this.profContacts / 1.0e6, this.profGround / 1.0e6,
                    this.profBoxes / 1.0e6, this.profTriangles / 1.0e6,
                    this.profTriPairs / 1.0e6, this.profDamage / 1.0e6);
        }
        // A crash is not a spring-loaded toy.  The peak offset measured during
        // the substeps is baked here, after the anchor has already pulled part
        // of the way back.  Waiting for the falling edge alone only froze the
        // residual, so a deep cab crush could be most of the way home before
        // the bake ran and the shell visibly bounced.
        // Creep is 12% per confirmed tick; ordinary driving does not open the
        // window, so suspension travel stays elastic.
        if (this.damageUpdateEnabled
                && this.substepIndex == this.lastSubsteps - 1) {
            bakeAnchoredOffsets(0.12);
        }
        // Permanent beam dents are a per-tick settlement, not a per-substep
        // one.  Running applyWallDents inside every substep multiplied the
        // 0.12 m beam shortening by up to thirty and collapsed the whole front
        // clip during ordinary contact.
        applyWallPlastic(array);
        applyWallDents(array);
        relaxFoldSeams();
        capCrushPlastic();
        refreshDetachedAnchors();
        refreshPanelPlasticDepth();
        frameCounter++;
        lastStepNanos = System.nanoTime() - stepStart;
        logTick(dt, substeps);
        // The client body has triangleCollision disabled and aero disabled.
        // PressureVolume.step already refreshes the tyre triangles it uses on
        // every substep, so updating them again here would be a duplicate
        // ~112-triangle pass per tick.
        if (triangleCollision || airDensity > 0.0) {
            for (SoftTriangle triangle : triangles) {
                if (!triangle.broken) {
                    triangle.updateGeometry(array);
                }
            }
        }
        if (triangleCollision) {
            updateTriangleSleep(array);
        }
    }

    /**
     * Refresh cached triangle normals/areas from the current node positions.
     * The client disables triangle collision for the shell, so step()
     * skips this pass; vehicle-to-vehicle contacts still need the other body's
     * surface to follow its deformed nodes.
     */
    public void refreshTriangleGeometry() {
        SoftNode[] array = nodeArray();
        for (SoftTriangle triangle : triangles) {
            if (!triangle.broken) {
                triangle.updateGeometry(array);
            }
        }
    }

    /**
     * C10: sleep the triangle only when no collidable node is inside the
     * 10 cm query radius.  Nodes always integrate; only the triangle's
     * narrow-phase work is skipped, and any node entering wakes it.
     */
    private void updateTriangleSleep(SoftNode[] array) {
        int sleeping = 0;
        for (SoftTriangle triangle : triangles) {
            if (triangle.broken || !triangle.collision) {
                triangle.sleeping = false;
                continue;
            }
            SoftNode na = array[triangle.a];
            SoftNode nb = array[triangle.b];
            SoftNode nc = array[triangle.c];
            double minX = Math.min(na.position.x, Math.min(nb.position.x, nc.position.x));
            double minY = Math.min(na.position.y, Math.min(nb.position.y, nc.position.y));
            double minZ = Math.min(na.position.z, Math.min(nb.position.z, nc.position.z));
            double maxX = Math.max(na.position.x, Math.max(nb.position.x, nc.position.x));
            double maxY = Math.max(na.position.y, Math.max(nb.position.y, nc.position.y));
            double maxZ = Math.max(na.position.z, Math.max(nb.position.z, nc.position.z));
            boolean near = false;
            for (SoftNode node : array) {
                if (!node.externalCollisionEnabled() && !node.staticCollisionEnabled()) {
                    continue;
                }
                double qx = clamp(node.position.x, minX, maxX);
                double qy = clamp(node.position.y, minY, maxY);
                double qz = clamp(node.position.z, minZ, maxZ);
                double dx = node.position.x - qx;
                double dy = node.position.y - qy;
                double dz = node.position.z - qz;
                if (dx * dx + dy * dy + dz * dz <= QUERY_RADIUS * QUERY_RADIUS) {
                    near = true;
                    break;
                }
            }
            if (near) {
                triangle.activeFrame = (int) (frameCounter & 0x7fffffff);
                triangle.sleeping = false;
            } else if ((int) (frameCounter & 0x7fffffff) - triangle.activeFrame > sleepFrames) {
                triangle.sleeping = true;
            }
            if (triangle.sleeping) {
                sleeping++;
            }
        }
        sleepingTriangles = sleeping;
    }

    private void substep(SoftNode[] array, double h) {
        // Frame-driven carry: prescribe the rigid part of the velocity and let
        // the solver own only the remainder.
        //
        // Without this the rigid velocity is either killed by the substep
        // damping (shell drifts behind: 19 m in the 22:03 log) or, when the
        // shell is teleported onto the pose instead, the wall never sees any
        // inbound velocity at all and the crush saturates at 0.2 m no matter
        // what the material says (rail trace: 2-3 kN on a 90 kN member).
        if (this.frameDriven && VELOCITY_CARRY) {
            for (SoftNode node : array) {
                node.velocity.x = this.rigidVelX + node.softVx;
                node.velocity.y = this.rigidVelY + node.softVy;
                node.velocity.z = this.rigidVelZ + node.softVz;
            }
        }
        contacts.beginStep();
        int previousBoxContacts = lastBoxContacts;
        lastContacts = 0;
        lastBoxContacts = 0;
        lastFrontBoxContacts = 0;
        lastRearBoxContacts = 0;
        lastFrontWallContacts = 0;
        lastRearWallContacts = 0;
        lastFrontWallImpact = 0.0;
        lastRearWallImpact = 0.0;
        lastFrontWallNormalX = 0.0;
        lastFrontWallNormalZ = 0.0;
        lastRearWallNormalX = 0.0;
        lastRearWallNormalZ = 0.0;
        lastFrontWallSpeedLoss = 0.0;
        lastRearWallSpeedLoss = 0.0;
        if ((this.shellDriveForce != 0.0 || this.shellDriveSpeed > 0.0)
                && this.shellDriveWheel != null) {
            // Encoding: 0..3 = tyre ring of that wheel (needs ground contact),
            // 4..7 = hub (carries the drive whenever that wheel is grounded).
            int contacts = 0;
            boolean[] wheelGrounded = new boolean[4];
            for (SoftNode probe : array) {
                if (probe.index < this.shellDriveWheel.length
                        && this.shellDriveWheel[probe.index] >= 0
                        && this.shellDriveWheel[probe.index] < 4
                        && probe.position.y <= this.groundY + 0.12) {
                    wheelGrounded[this.shellDriveWheel[probe.index]] = true;
                }
            }
            for (SoftNode probe : array) {
                if (probe.index < this.shellDriveWheel.length) {
                    int w = this.shellDriveWheel[probe.index];
                    if (w >= 0 && wheelGrounded[w & 3]) {
                        contacts++;
                    }
                }
            }
            this.shellDriveContacts = contacts;
            this.shellDriveGrounded = wheelGrounded;
            double contactMass = 0.0;
            double totalMass = 0.0;
            for (SoftNode probe : array) {
                totalMass += probe.mass;
                if (probe.index < this.shellDriveWheel.length
                        && this.shellDriveWheel[probe.index] >= 0
                        && probe.position.y <= this.groundY + 0.12) {
                    contactMass += probe.mass;
                }
            }
            this.shellDriveMassRatio = contactMass > 1.0e-6
                    ? totalMass / contactMass : 1.0;
        }
        long profT0 = System.nanoTime();
        for (SoftNode node : array) {
            node.zeroForce();
            node.previous.set(node.position);
            if (!node.pinned && !node.fixed) {
                node.addForce(0.0, GRAVITY * node.mass * gravityScale, 0.0);
            }
            if (this.roofPressForce > 0.0 && node.partName != null
                    && node.partName.startsWith("roof")) {
                // roofPressForce is the TOTAL ram load (FMVSS-216: 1.5x vehicle
                // weight), so it is shared across the roof nodes.  Applying the
                // whole load to every node multiplied it by the node count.
                if (this.roofNodeCount <= 0) {
                    int count = 0;
                    for (SoftNode other : this.nodes) {
                        if (other.partName != null && other.partName.startsWith("roof")) {
                            count++;
                        }
                    }
                    this.roofNodeCount = Math.max(1, count);
                }
                node.addForce(0.0, -this.roofPressForce / this.roofNodeCount, 0.0);
            }
            if (this.shellDriveSpeed > 0.0 && this.shellDriveWheel != null
                    && node.index < this.shellDriveWheel.length) {
                int driveWheel = this.shellDriveWheel[node.index];
                if (driveWheel >= 0 && driveWheel < 4
                        && node.position.y <= this.groundY + 0.12) {
                    // Traction servo: the contact patch is driven toward the
                    // target rolling speed along the wheel direction, bounded by
                    // an acceleration limit.  The legacy ground friction damps
                    // every tangential velocity toward zero, which is a brake,
                    // not a tyre; this is the "tyre grips" model.
                    double dirX = 1.0;
                    double dirZ = 0.0;
                    if ((driveWheel & 3) < 2) {
                        dirX = Math.cos(this.shellDriveSteer);
                        dirZ = Math.sin(this.shellDriveSteer);
                    }
                    double cur = node.velocity.x * dirX + node.velocity.z * dirZ;
                    // The servo acts on the few kg of tread in contact; to make
                    // the whole truck accelerate at shellDriveAccel the patch
                    // impulse has to be scaled by total mass / contact mass.
                    double limit = this.shellDriveAccel * this.substepDt
                            * Math.max(1.0, this.shellDriveMassRatio);
                    double dv = Math.max(-limit,
                            Math.min(limit, this.shellDriveSpeed - cur));
                    node.velocity.x += dirX * dv;
                    node.velocity.z += dirZ * dv;
                }
            }
            if (this.shellDriveForce != 0.0 && this.shellDriveWheel != null
                    && node.index < this.shellDriveWheel.length) {
                int wheel = this.shellDriveWheel[node.index];
                if (wheel >= 0 && this.shellDriveGrounded[wheel & 3]
                        && this.shellDriveContacts > 0) {
                    double dirX = 1.0;
                    double dirZ = 0.0;
                    if ((wheel & 3) < 2) {
                        double c = Math.cos(this.shellDriveSteer);
                        double s = Math.sin(this.shellDriveSteer);
                        dirX = c;
                        dirZ = s;
                    }
                    double share = this.shellDriveForce / this.shellDriveContacts;
                    node.addForce(share * dirX, 0.0, share * dirZ);
                }
            }
            applyAnchor(node);
        }
        this.profAnchors += System.nanoTime() - profT0;

        traceVel("afterPrep", array, h);
        if (this.shellWheelSuspension) {
            applyShellWheelSuspension(array, h);
        } else if (this.shellWheelDrive) {
            applyShellWheelDrive(array, h);
        }
        for (WheelSuspension wheel : wheels) {
            wheel.apply(throttle, brake, steer);
        }

        applyAero(array);
        for (PressureVolume volume : pressureVolumes) {
            // The chassis volume is created with gauge 0 (a diagnostic closed
            // shell).  Running its 464-triangle volume/force pass every
            // substep only to add 0 N was measurable main-thread cost.
            if (volume.gaugePressure > 0.0) {
                volume.step(array);
            }
        }

        // Jacobi force pass, fixed array order for determinism.
        long profBeamT0 = System.nanoTime();
        if (FLAT_BEAMS && this.flatBeams != null) {
            this.flatBeams.lastBeamForce = 0.0;
            this.flatBeams.solve(array);
            lastBeamForce = this.flatBeams.lastBeamForce;
        } else {
            for (SoftBeam beam : beams) {
                if (!beam.broken) {
                    lastBeamForce = beam.solveForce(array);
                    if (beam.yieldCount > 0) {
                        this.dbgBeamYield++;
                    }
                    if (beam.broken) {
                        this.dbgBeamBroken++;
                    }
                }
            }
        }
        this.profBeams += System.nanoTime() - profBeamT0;
        traceVel("afterBeams", array, h);

        for (SoftNode node : array) {
            if (node.pinned || node.fixed) {
                node.velocity.set(0.0, 0.0, 0.0);
                node.previous.set(node.position);
                continue;
            }
            // Per-node acceleration ceiling.  A welded anchor plus a stiff beam
            // can sum to ~700 kN on a 5 kg node, which is 130000 m/s^2 and
            // launched the shell at 865 m/s in one tick.  Real crash pulses top
            // out around 150 g; 2500 m/s^2 leaves that intact and clips only
            // the numerically impossible sums.
            double fx = node.forceX;
            double fy = node.forceY;
            double fz = node.forceZ;
            double forceSq = fx * fx + fy * fy + fz * fz;
            // The ceiling exists to stop a folded mount from launching a 4 kg
            // node, i.e. it is a crash-window safety.  Applying the crash value
            // while simply driving throttled the frame transmission: the shell
            // tracked only 78 % of the commanded speed and lagged 9 m behind its
            // own chassis in ten seconds.  20000 m/s^2 outside a crash window
            // brings tracking to 99.9 % with no instability in the barrier runs.
            // The higher driving ceiling exists to carry the shell along at
            // speed.  When the frame is not actually moving (a settling body,
            // a hand-built stiffness test) it is pure instability: the lattice
            // probe rang at 16 m/s with it and 0.008 m/s without.
            double rigidSpeed = Math.abs(this.rigidVelX) + Math.abs(this.rigidVelZ);
            double ceiling = (this.damageUpdateEnabled || rigidSpeed < 0.5)
                    ? MAX_NODE_ACCEL : MAX_NODE_ACCEL_DRIVE;
            double cap = ceiling * Math.max(1.0e-3, node.mass);
            if (forceSq > cap * cap) {
                double scale = cap / Math.sqrt(forceSq);
                fx *= scale;
                fy *= scale;
                fz *= scale;
                this.forceClampEvents++;
            }
            double invMass = node.inverseMass;
            if (IMPLICIT && this.stiffnessSum != null
                    && node.index < this.stiffnessSum.length) {
                // Implicit (mass-scaled) integration.  The effective mass grows
                // with h^2 * k, which is unconditionally stable for a linear
                // spring; this is the piece that lets the substep count drop
                // from 40 to single digits without the lattice ringing.
                double mEff = node.mass + h * h * this.stiffnessSum[node.index];
                invMass = 1.0 / Math.max(1.0e-9, mEff);
            }
            node.velocity.x += fx * invMass * h;
            node.velocity.y += fy * invMass * h;
            node.velocity.z += fz * invMass * h;
            if (this.frameDriven && VELOCITY_CARRY && node.anchored) {
                // Mount as a velocity constraint: pull a fixed fraction of the
                // remaining gap closed this substep.  The contribution is
                // bounded so a folded panel cannot inject a metre-per-substep
                // correction.
                double ex = node.targetX + node.plasticX - node.position.x;
                double ey = node.targetY + node.plasticY - node.position.y;
                double ez = node.targetZ + node.plasticZ - node.position.z;
                double gain = Double.parseDouble(
                        System.getProperty("vnodo.carry.gain", "0.05")) / h;
                double cx = ex * gain;
                double cy = ey * gain;
                double cz = ez * gain;
                double c2 = cx * cx + cy * cy + cz * cz;
                double limit = 25.0;
                if (c2 > limit * limit) {
                    double k = limit / Math.sqrt(c2);
                    cx *= k;
                    cy *= k;
                    cz *= k;
                }
                node.velocity.x += cx;
                node.velocity.y += cy;
                node.velocity.z += cz;
            }
            if (this.frameDriven && VELOCITY_CARRY) {
                // Bound the deviation velocity inside the substep, not just at
                // the end of the tick.  Eight substeps of an unbounded anchor
                // spring is what pushed nodes to absurd coordinates and
                // exhausted the triangle grid's heap.
                double dxv = node.velocity.x - this.rigidVelX;
                double dyv = node.velocity.y - this.rigidVelY;
                double dzv = node.velocity.z - this.rigidVelZ;
                double d2v = dxv * dxv + dyv * dyv + dzv * dzv;
                double devCap = 20.0;
                if (d2v > devCap * devCap) {
                    double k = devCap / Math.sqrt(d2v);
                    node.velocity.x = this.rigidVelX + dxv * k;
                    node.velocity.y = this.rigidVelY + dyv * k;
                    node.velocity.z = this.rigidVelZ + dzv * k;
                }
            }
            // Hard ceiling on node speed.  The acceleration cap alone allows
            // 2500 m/s^2 over 48 substeps, which is 150 m/s and is exactly the
            // value the crash log pinned at for four seconds while the truck
            // flew to y=71.  A real panel does not exceed ~45 m/s (162 km/h)
            // even in a 100 km/h barrier hit, so this only clips the runaway.
            if (!node.anchored) {
                double speed2 = node.velocity.x * node.velocity.x
                        + node.velocity.y * node.velocity.y
                        + node.velocity.z * node.velocity.z;
                if (speed2 > MAX_NODE_SPEED * MAX_NODE_SPEED) {
                    double scale = MAX_NODE_SPEED / Math.sqrt(speed2);
                    node.velocity.x *= scale;
                    node.velocity.y *= scale;
                    node.velocity.z *= scale;
                }
            }
            if (node.anchored) {
                // Implicit anchor damping: the explicit form goes unstable
                // when c*h/m > 2, which is exactly what happened to the old
                // 700 N s/m anchor on a 5.8 kg node.
                double factor = 1.0 / (1.0 + node.anchorDamping * node.inverseMass * h);
                if (this.frameDriven && VELOCITY_CARRY) {
                    // Damp only the deviation velocity.  Applied to the total,
                    // this factor (0.62 per substep here) eats 98 % of the
                    // prescribed frame velocity every tick, which is why the
                    // shell never moved with velocity carry on.
                    node.velocity.x = this.rigidVelX
                            + (node.velocity.x - this.rigidVelX) * factor;
                    node.velocity.y = this.rigidVelY
                            + (node.velocity.y - this.rigidVelY) * factor;
                    node.velocity.z = this.rigidVelZ
                            + (node.velocity.z - this.rigidVelZ) * factor;
                } else {
                    node.velocity.x *= factor;
                    node.velocity.y *= factor;
                    node.velocity.z *= factor;
                }
            }
            double dbgSpeed = Math.sqrt(node.velocity.x * node.velocity.x
                    + node.velocity.y * node.velocity.y
                    + node.velocity.z * node.velocity.z);
            if (dbgSpeed > this.dbgMaxSpeed) {
                this.dbgMaxSpeed = dbgSpeed;
            }
            double stepX = node.velocity.x * h;
            double stepY = node.velocity.y * h;
            double stepZ = node.velocity.z * h;
            // Explicit integration can leap clean over a one-block wall: at
            // 28 m/s with six substeps a node travels 0.23 m per step, wider
            // than the 0.125 m blocks the client feeds in.  Sweep only the
            // fast nodes and stop them on the wall face instead, otherwise the
            // nose ends up inside the wall base with the engine under the road.
            if (!this.collisionBoxes.isEmpty() && node.staticCollisionEnabled()) {
                double travel = Math.sqrt(stepX * stepX + stepY * stepY + stepZ * stepZ);
                if (travel > 0.05) {
                    sweepRigidFollow(node, stepX, stepY, stepZ, this.sweepStep);
                    stepX = this.sweepStep[0];
                    stepY = this.sweepStep[1];
                    stepZ = this.sweepStep[2];
                }
            }
            node.position.x += stepX;
            node.position.y += stepY;
            node.position.z += stepZ;
        }

        // Damage keeps the original every-other-substep cadence so an impact
        // still breaks the same beams at the same time.  DamageGraph's cached
        // force/strain rejection makes the untouched-beam scan cheap; the
        // final substep is always included so a late collision cannot be
        // missed.
        if (this.damageUpdateEnabled
                && ((this.substepIndex & 1) == 0 || this.substepIndex == this.lastSubsteps - 1)) {
            long profDmgT0 = System.nanoTime();
            damage.update(array);
            this.dbgDamageRuns++;
            this.profDamage += System.nanoTime() - profDmgT0;
        }

        boolean collideTriangles = triangleCollision
                && (this.substepIndex % TRIANGLE_COLLISION_STRIDE == 0
                || this.substepIndex == this.lastSubsteps - 1);
        if (triangleCollision) {
            for (SoftTriangle triangle : triangles) {
                if (!triangle.broken) {
                    triangle.updateGeometry(array);
                }
            }
            if (collideTriangles) {
                lastTriangleContacts = 0;
            }
        }

        // Static collision resolution.  Two passes handle a node wedged into
        // a corner without introducing a new solver iteration.  The second
        // pass is only useful after the previous substep actually touched a
        // box; before first contact (or on open road) one pass is enough.
        traceVel("afterIntegrate", array, h);
        cacheTriangleBoxes(array);
        int collisionPasses = previousBoxContacts > 0 && !collisionBoxes.isEmpty() ? 2 : 1;
        long profContactT0 = System.nanoTime();
        for (int pass = 0; pass < collisionPasses; pass++) {
            for (SoftNode node : array) {
                if (node.pinned) {
                    continue;
                }
                if (node.staticCollisionEnabled()) {
                    long pg = System.nanoTime();
                    resolveGround(node);
                    this.dbgGround++;
                    this.profGround += System.nanoTime() - pg;
                    // collisionGrid.clear() leaves the grid map empty on open
                    // road.  Calling resolveBoxes() for 314 nodes every pass
                    // then only hashes each node into a missing bucket.
                    if (!collisionBoxes.isEmpty()) {
                        long pb = System.nanoTime();
                        resolveBoxes(node);
                        this.dbgBoxes++;
                        this.profBoxes += System.nanoTime() - pb;
                    }
                    if (!staticMeshes.isEmpty()) {
                        resolveStaticMeshes(node);
                    }
                }
                if (collideTriangles && node.externalCollisionEnabled()) {
                    long pt = System.nanoTime();
                    resolveTriangles(node, array);
                    this.dbgTris++;
                    this.profTriangles += System.nanoTime() - pt;
                }
            }
            if (collideTriangles && (this.damageUpdateEnabled || this.crashGateArmed
                    || !PAIRS_CRASH_ONLY)) {
                long ptt = System.nanoTime();
                resolveTrianglePairs(array);
                this.dbgPairs++;
                this.profTriPairs += System.nanoTime() - ptt;
            }
        }
        this.profContacts += System.nanoTime() - profContactT0;
        traceVel("afterContacts", array, h);
        if (this.frameDriven && VELOCITY_CARRY) {
            // Store what the solver produced, minus the rigid part.  Contacts
            // and folds land here, so the next substep starts from the deformed
            // state instead of from the prescribed frame velocity.
            for (SoftNode node : array) {
                double sx = node.velocity.x - this.rigidVelX;
                double sy = node.velocity.y - this.rigidVelY;
                double sz = node.velocity.z - this.rigidVelZ;
                // Bound the deviation velocity.  Uncapped it is a positive
                // feedback loop: contact injects velocity, the next substep
                // prescribes it back as a bigger soft term, and the body
                // reaches 1e5 m/s in a few ticks.
                double s2 = sx * sx + sy * sy + sz * sz;
                double softCap = Double.parseDouble(
                        System.getProperty("vnodo.carry.softcap", "25"));
                if (s2 > softCap * softCap) {
                    double k = softCap / Math.sqrt(s2);
                    sx *= k;
                    sy *= k;
                    sz *= k;
                }
                node.softVx = sx;
                node.softVy = sy;
                node.softVz = sz;
            }
        }

        // Wall hits need a permanent beam-level dent, not just a node target
        // offset.  Without this the live node is pushed out, the beams pull it
        // back to the old rest length, and the panel looks untouched.
        lastStepBoxContacts += lastBoxContacts;
        lastStepFrontBoxContacts += lastFrontBoxContacts;
        lastStepRearBoxContacts += lastRearBoxContacts;
        lastStepFrontWallContacts += lastFrontWallContacts;
        lastStepRearWallContacts += lastRearWallContacts;
        if (lastFrontWallImpact > lastStepFrontWallImpact) {
            lastStepFrontWallImpact = lastFrontWallImpact;
            lastStepFrontWallNormalX = lastFrontWallNormalX;
            lastStepFrontWallNormalZ = lastFrontWallNormalZ;
        }
        lastStepFrontWallSpeedLoss = Math.max(lastStepFrontWallSpeedLoss, lastFrontWallSpeedLoss);
        if (lastRearWallImpact > lastStepRearWallImpact) {
            lastStepRearWallImpact = lastRearWallImpact;
            lastStepRearWallNormalX = lastRearWallNormalX;
            lastStepRearWallNormalZ = lastRearWallNormalZ;
        }
        lastStepRearWallSpeedLoss = Math.max(lastStepRearWallSpeedLoss, lastRearWallSpeedLoss);
        // Fold events write node plastic directly; keep them under the same
        // crash target as wall contact plasticity.  The node count is small,
        // so this pass is cheap compared with the beam solve.
        capCrushPlastic();
        // Seam relaxation is a per-tick visual pass, not a per-substep one.
        // Running 40 diffusion passes per tick flattened the whole front into
        // one rigid block, which is the opposite of the desired banana fold.

        contacts.endStep();
        // The part graph is a crash load path, not a resting constraint.  It
        // runs only once damage updates are live (a crash has been registered),
        // which is exactly when a nose hit needs to push the engine into the
        // firewall.  Solving it at rest fights the beam lattice and shows up as
        // 1.1 m/s of shiver in the settle regression.
        if (this.parts != null) {
            this.partsEnabled = this.damageUpdateEnabled;
            if (this.partsEnabled) {
                this.parts.solve(array, h);
            }
        }
        if (nanSubsteps > 0) {
            nanSubsteps = 0;
            if (nanEvents >= 4) {
                isolated = true;
            }
        }
        for (SoftNode node : array) {
            if (node.pinned || node.fixed) {
                continue;
            }
            // Global damping acts on the residual after the anchors.  Skipping
            // anchored nodes entirely was the wrong fix: it stopped the cab
            // lagging, but it also left every anchored lattice undamped and a
            // stiffness probe that HEAD held at 0.000 m/s rang at 2.2 m/s for
            // ever.  Damp the motion RELATIVE to the frame instead, so the
            // carry is untouched and the ringing still dies.
            double damping = this.substepDamping;
            if (this.frameDriven && VELOCITY_CARRY) {
                // Damp the DEFORMATION part only.  Scaling the total velocity
                // also scaled the prescribed frame velocity, and the next
                // substep's "soft = total - rigid" then recorded a large
                // negative soft term that cancelled the carry (the shell sat
                // still in the harness).
                double rx = node.velocity.x - this.rigidVelX;
                double ry = node.velocity.y - this.rigidVelY;
                double rz = node.velocity.z - this.rigidVelZ;
                node.velocity.x = this.rigidVelX + rx * damping;
                node.velocity.y = this.rigidVelY + ry * damping;
                node.velocity.z = this.rigidVelZ + rz * damping;
            } else {
                node.velocity.scale(damping);
            }
            // Numerical guard, not a physical cap.  150 m/s is 540 km/h; no
            // contact on a truck reaches it, so anything above is a diverging
            // spring.  Scaling it down keeps one bad node from throwing the
            // whole shell out of the world while the F= probe records which
            // spring did it.
            double speedSq = node.velocity.lengthSquared();
            if (speedSq > 22500.0) {
                node.velocity.scale(150.0 / Math.sqrt(speedSq));
                this.clampEvents++;
                this.dbgClamps++;
            }
            if (!Double.isFinite(node.position.x) || !Double.isFinite(node.position.y)
                    || !Double.isFinite(node.position.z)) {
                recoverNode(node);
                nanEvents++;
                nanSubsteps++;
            }
        }
    }

    /**
     * E2: per-triangle drag/lift.  Only NORMAL triangles with non-zero
     * coefficients contribute, so this is inert until a definition opts in.
     */
    private void applyAero(SoftNode[] array) {
        // This client-side crush shell is not the authoritative vehicle
        // physics.  Aero was enabled for every shell triangle (464 of them,
        // each doing a sqrt and an asin per substep) even though the shell is
        // visually hidden under the authored truck.  VehicleBody disables it;
        // keep the early return here so an imported body cannot pay that cost.
        if (airDensity <= 0.0) {
            return;
        }
        for (SoftTriangle triangle : triangles) {
            if (triangle.broken || !triangle.aero || triangle.degenerate()) {
                continue;
            }
            if (triangle.dragCoef == 0.0 && triangle.liftCoef == 0.0) {
                continue;
            }
            SoftNode a = array[triangle.a];
            SoftNode b = array[triangle.b];
            SoftNode c = array[triangle.c];
            double vx = (a.velocity.x + b.velocity.x + c.velocity.x) / 3.0 - windX;
            double vy = (a.velocity.y + b.velocity.y + c.velocity.y) / 3.0 - windY;
            double vz = (a.velocity.z + b.velocity.z + c.velocity.z) / 3.0 - windZ;
            double speed2 = vx * vx + vy * vy + vz * vz;
            if (speed2 < 1.0e-9) {
                continue;
            }
            double speed = Math.sqrt(speed2);
            double q = 0.5 * airDensity * speed2;
            double area = triangle.area;
            double cd = triangle.dragCoef / 100.0;
            double cl = triangle.liftCoef / 100.0;
            double dot = (vx * triangle.nx + vy * triangle.ny + vz * triangle.nz) / speed;
            double aoa = Math.asin(Math.min(1.0, Math.abs(dot)));
            if (aoa > triangle.stallAngle) {
                cl = 0.0;
            }
            double fx = -vx / speed * q * area * cd;
            double fy = -vy / speed * q * area * cd;
            double fz = -vz / speed * q * area * cd;
            double nx = triangle.nx * q * area * cl / 3.0;
            double ny = triangle.ny * q * area * cl / 3.0;
            double nz = triangle.nz * q * area * cl / 3.0;
            a.addForce(fx / 3.0 + nx, fy / 3.0 + ny, fz / 3.0 + nz);
            b.addForce(fx / 3.0 + nx, fy / 3.0 + ny, fz / 3.0 + nz);
            c.addForce(fx / 3.0 + nx, fy / 3.0 + ny, fz / 3.0 + nz);
        }
    }

    private void applyAnchor(SoftNode node) {
        if (!node.anchored || node.pinned || node.fixed) {
            return;
        }
        if (this.frameDriven && VELOCITY_CARRY) {
            // In velocity carry the mount is a velocity constraint, not a
            // spring: a spring here feeds the prescribed frame velocity back
            // into the soft term and the whole body diverges within a few
            // substeps.  The correction is applied in the integrate loop
            // instead (see the anchored branch there).
            return;
        }
        // A detached cluster is debris: updateTargets() already stops moving
        // its rest target, so the anchor must stop pulling too.  Leaving the
        // spring live meant the target froze where the part came off while
        // the truck drove away, dx grew to metres, and 95 kN/m on a 4.35 kg
        // node launched it at ~3000 m/s.  The 2026-12-02 23:36 log is exactly
        // that: worst=bed/bed_floor, anchored, plastic pinned at 0.848.
        if (this.detachedMask != null && node.index < this.detachedMask.length
                && this.detachedMask[node.index]) {
            return;
        }
        // Plastic flow must move the rest target, otherwise the anchor
        // spring pulls the panel straight back out of the wall and the dent
        // disappears the moment contact ends.
        double tx = node.targetX + node.plasticX;
        double ty = node.targetY + node.plasticY;
        double tz = node.targetZ + node.plasticZ;
        // Keep the rest target out of solid blocks.  Vettura's hull sampling
        // is much coarser than this lattice, so the rigid body can legally
        // stop with a node target 10-15 cm inside a wall.  The anchor then
        // pulls the node through the wall on every substep while resolveBoxes
        // pushes it straight back.  That is the 2026-12-02 log: pen=0.137 and
        // maxV=5.63 at 23:02:11, twenty seconds before the truck hit a wall,
        // and pen frozen at 0.130 afterwards.  Project the target onto the
        // face for this substep only; permanent crush still comes from the
        // contact path, so a real fold is not erased.
        if (!this.collisionBoxes.isEmpty()) {
            List<CollisionBox> targetBoxes = this.collisionGrid.get(
                    collisionKey(tx, ty, tz));
            if (targetBoxes != null) {
                double targetGround = groundAt(tx, tz);
                for (CollisionBox box : targetBoxes) {
                    if (box.maxY <= targetGround + 0.20) {
                        continue;
                    }
                    if (tx > box.minX && tx < box.maxX
                            && ty > box.minY && ty < box.maxY
                            && tz > box.minZ && tz < box.maxZ) {
                        double toMinX = tx - box.minX;
                        double toMaxX = box.maxX - tx;
                        double toMinY = ty - box.minY;
                        double toMaxY = box.maxY - ty;
                        double toMinZ = tz - box.minZ;
                        double toMaxZ = box.maxZ - tz;
                        double best = toMinX;
                        int faceAxis = 0;
                        double faceSign = -1.0;
                        if (toMaxX < best) { best = toMaxX; faceAxis = 0; faceSign = 1.0; }
                        if (toMinY < best) { best = toMinY; faceAxis = 1; faceSign = -1.0; }
                        if (toMaxY < best) { best = toMaxY; faceAxis = 1; faceSign = 1.0; }
                        if (toMinZ < best) { best = toMinZ; faceAxis = 2; faceSign = -1.0; }
                        if (toMaxZ < best) { best = toMaxZ; faceAxis = 2; faceSign = 1.0; }
                        double push = best + node.radius + CONTACT_THICKNESS;
                        if (faceAxis == 0) {
                            tx += faceSign * push;
                        } else if (faceAxis == 1) {
                            ty += faceSign * push;
                        } else {
                            tz += faceSign * push;
                        }
                    }
                }
            }
        }
        double dx = tx - node.position.x;
        double dy = ty - node.position.y;
        double dz = tz - node.position.z;
        // Capture the deepest excursion of this crash tick, not just the
        // residual left when the tick boundary happens to land.  The anchor
        // spring is intentionally stiff, so a compressed cab can already be
        // on its way back by the end of the substep loop.
        if (this.damageUpdateEnabled) {
            double ox = -dx;
            double oy = -dy;
            double oz = -dz;
            double peakSq = node.anchorPeakX * node.anchorPeakX
                    + node.anchorPeakY * node.anchorPeakY
                    + node.anchorPeakZ * node.anchorPeakZ;
            double nowSq = ox * ox + oy * oy + oz * oz;
            if (nowSq > peakSq) {
                node.anchorPeakX = ox;
                node.anchorPeakY = oy;
                node.anchorPeakZ = oz;
            }
        }
        // Leash.  A node that is metres away from its own mount is not an
        // elastic state -- it is the shell having slipped its frame.  HEAD had
        // this snap at 0.8 m and removing it let the shell walk 19 m ahead of
        // the truck while driving (log 22:03: front_bumper bodyLocal
        // [-6.84,-18.72]), which is exactly "the truck is way ahead of me" and
        // why crashes stopped responding: the shell was nolonger near the wall.
        // 2.5 m: the shell is ~3.5 x 2 m, so a node that far from its own mount
        // has slipped its frame rather than stretched elastically.  Left at 0 the
        // game log showed nodes 31 m behind their targets (jammed in blocks
        // while the truck drove off), which renders as the shell smeared into a
        // tangle.  1.5 m was too tight and yanked the truck on every wall touch;
        // 2.5 m only catches a genuine slip.
        double leash = Double.parseDouble(System.getProperty("vnodo.anchor.leash", "2.5"));
        // A hard leash is a teleport and reads as "touching a wall yanks the
        // truck a whole metre".  Disabled by default; the per-tick deviation
        // clamp (clampShellDeviation) does the same job continuously.
        boolean carried = this.frameDriven && leash > 0.0;
        if (carried && dx * dx + dy * dy + dz * dz > leash * leash) {
            node.position.set(tx, ty, tz);
            node.previous.set(node.position);
            node.velocity.set(0.0, 0.0, 0.0);
            this.dbgLeash++;
            return;
        }
        double fx = node.anchorStiffness * dx;
        double fy = node.anchorStiffness * dy;
        double fz = node.anchorStiffness * dz;
        // Plastic moment of the welded joint.  A 3 m rest-offset otherwise
        // injects ~285 kN into a ~4 kg node and the explicit integrator
        // reaches thousands of m/s in one tick.  Past yield the joint
        // transfers a constant force, which is what a torn spot weld does,
        // instead of acting like a rigid catapult.
        double springMag = Math.sqrt(fx * fx + fy * fy + fz * fz);
        // The yield cap is a crash-window device: it stops a folded mount from
        // catapulting a 4 kg node.  Outside a crash it must not engage, because
        // ordinary driving needs more than 14 kN to hold the shell on its frame
        // at speed -- with the cap live, lag grew 0.1 m per tick and the truck
        // sat at 80 % of the commanded speed (follow 0.37 at 50 km/h).
        // Slide relief is needed whenever the mount is badly over its yield
        // point, not only inside a crash window: a hand-built lattice with
        // 900 kN/m beams holds every anchor at many times yield, and without
        // relief the spring rings at 16 m/s (HEAD, which slid unconditionally,
        // stayed at 0.008 m/s).  Ordinary driving only reaches centimetres of
        // lag, so a 0.5 m gate keeps the in-game "bed crushed to 0.848 while
        // driving" bug out while restoring the numerical relief.
        double lagMag = Math.sqrt(dx * dx + dy * dy + dz * dz);
        boolean slideAllowed = (this.damageUpdateEnabled
                || lagMag > Double.parseDouble(System.getProperty("vnodo.slide.lag", "0.5")))
                && this.insideCrushZone(node);
        if (slideAllowed && springMag > node.anchorYieldForce
                && springMag > 1.0e-9) {
            double inv = 1.0 / springMag;
            double ux = fx * inv;
            double uy = fy * inv;
            double uz = fz * inv;
            // Plastic hinge.  Capping the force at 14 kN still put 14 kN into
            // a ~4.35 kg lump: 14e3 / 4.35 * 1.04 ms = 3.35 m/s per substep,
            // and 48 substeps reached 2980 m/s in the 2026-12-02 log while the
            // truck itself sat at v=(0,0,0).  Yielding has to move the rest
            // target, not push with a constant force.  The target slides until
            // the elastic force is back at yield, which is what a torn spot
            // weld does: the panel keeps the dent and stops pulling.
            //
            // Slide only inside a crash window.  Anchor lag on ordinary
            // driving frequently exceeds the 14.7 cm yield offset, so an
            // unconditional slide walked every bed node to its plastic ceiling
            // (p=0.848 in the 23:36 log) with no impact at all.
            if (this.damageUpdateEnabled && this.insideCrushZone(node)) {
                double excess = (springMag - node.anchorYieldForce)
                        / Math.max(1.0e-9, node.anchorStiffness);
                node.plasticX -= ux * excess;
                node.plasticY -= uy * excess;
                node.plasticZ -= uz * excess;
                this.dbgAnchorSlides++;
            }
            // Unloading branch: once the node is already travelling with the
            // joint there is nothing left to pull against.  Keeping the
            // constant force there is what turned the shell into a catapult.
            double along = node.velocity.x * ux + node.velocity.y * uy
                    + node.velocity.z * uz;
            if (along > 0.0) {
                fx = 0.0;
                fy = 0.0;
                fz = 0.0;
            } else {
                fx = ux * node.anchorYieldForce;
                fy = uy * node.anchorYieldForce;
                fz = uz * node.anchorYieldForce;
            }
        }
        // Critical damping on the anchor spring.  Without it the cab is a
        // stiff undamped oscillator: the wall folds it down, the anchor
        // snaps it back, the wall hits it again, and the player sees the
        // panel bounce forever.  Damping is still physical; it is the
        // structural loss of the welded joint, not a position clamp.
        double damping = Math.max(node.anchorDamping,
                2.0 * Math.sqrt(Math.max(1.0, node.anchorStiffness)
                        * Math.max(0.05, node.mass)));
        // Damp the motion RELATIVE to the rigid frame.  Damping absolute
        // velocity turns the mount into a brake: at 20 km/h it pulled 8 kN,
        // past the 14 kN joint yield, so the anchor slid every tick and the
        // shell lagged the frame (follow ratio 0.28 at 30 km/h, 0.08 at
        // 100 km/h, 14 degrees of nose-down pitch on flat ground).
        // Main damping acts on the motion relative to the frame, so cruising
        // does not brake the shell.  A small absolute term is kept: without it
        // the bulk mode has nothing to settle against and the shell shook at
        // 15 m/s at 50 km/h.
        // A/B knob: -Dvnodo.anchor.damp=0.25 scales the mount damping.  The
        // equilibrium speed deficit of the shell is set by this coefficient
        // (force = c * deficit must balance the drag of the free crumple
        // section), so the default is only correct if the probe says so.
        double dampScale = Double.parseDouble(
                System.getProperty("vnodo.anchor.damp", "1.0"));
        // Deformation velocity only: the client already carries the shell, so a
        // damping term referenced to rigidVel pushed it a second time.
        double relX = node.velocity.x;
        double relY = node.velocity.y;
        double relZ = node.velocity.z;
        double absDamp = 0.20 * damping * dampScale;
        fx -= damping * dampScale * relX + absDamp * node.velocity.x;
        fy -= damping * dampScale * relY + absDamp * node.velocity.y;
        fz -= damping * dampScale * relZ + absDamp * node.velocity.z;
        this.dbgAnchorApplied++;
        // Only elastic lag counts.  A node held by a wall this tick is not
        // "lagging" -- it is jammed against geometry -- and detached clusters
        // are already skipped above.  The game log printed maxLag=30.95 m while
        // the truck sat still, which was jammed nodes plus debris, not the
        // shell stretching.
        if (node.wallContactTick != this.frameCounter) {
            this.dbgAnchorMaxLag = Math.max(this.dbgAnchorMaxLag,
                    Math.sqrt(dx * dx + dy * dy + dz * dz));
        }
        this.dbgAnchorMaxForce = Math.max(this.dbgAnchorMaxForce,
                Math.sqrt(fx * fx + fy * fy + fz * fz));
        // No displacement snap and no force cap.  The old .8 m teleport and
        // 8 kN ceiling made a deep cab fold look like it hit an invisible
        // rubber wall; the spring itself is the physical stop.
        node.addForce(fx, fy, fz);
    }

    /**
     * True when this node is close enough to the current impact to take
     * permanent set.  With no epicentre recorded the whole shell is allowed,
     * which keeps non-wall damage (fold plastic, ground digs) unchanged.
     */
    private boolean insideCrushZone(SoftNode node) {
        if (this.crashEpicentreX != this.crashEpicentreX) {
            return true;
        }
        double dx = node.position.x - this.crashEpicentreX;
        double dz = node.position.z - this.crashEpicentreZ;
        return dx * dx + dz * dz <= this.crushRadius * this.crushRadius;
    }

    /**
     * One line per phase group, printed at the end of a tick when any
     * -Dvnodo.log.* flag is on.  This is the "a log for every code path" entry
     * point: the counters live in the solver, the formatting lives here.
     */
    private void logTick(double dt, int substeps) {
        if (!Diagnostics.PERF && !Diagnostics.ANCHOR && !Diagnostics.BEAM
                && !Diagnostics.CONTACT && !Diagnostics.DAMAGE
                && Diagnostics.NODE < 0) {
            return;
        }
        if (!Diagnostics.due(this.frameCounter)) {
            return;
        }
        if (Diagnostics.PERF) {
            Diagnostics.log("perf", "tick=%d dt=%.3f sub=%d ms=%.2f beams=%.2f anchors=%.2f "
                            + "contacts=%.2f damage=%.2f",
                    this.frameCounter, dt, substeps, this.lastStepNanos / 1.0e6,
                    this.profBeams / 1.0e6, this.profAnchors / 1.0e6,
                    this.profContacts / 1.0e6, this.profDamage / 1.0e6);
        }
        if (Diagnostics.ANCHOR) {
            Diagnostics.log("anchor", "tick=%d applied=%d slides=%d maxLag=%.4f maxForce=%.0f "
                            + "rigidVel=(%.2f,%.2f)",
                    this.frameCounter, this.dbgAnchorApplied, this.dbgAnchorSlides,
                    this.dbgAnchorMaxLag, this.dbgAnchorMaxForce,
                    this.rigidVelX, this.rigidVelZ);
        }
        if (Diagnostics.BEAM) {
            Diagnostics.log("beam", "tick=%d yielded=%d broke=%d maxSpeed=%.3f clamp=%d "
                            + "forceClamp=%d",
                    this.frameCounter, this.dbgBeamYield, this.dbgBeamBroken,
                    this.dbgMaxSpeed, this.dbgClamps, this.forceClampEvents);
        }
        if (Diagnostics.CONTACT) {
            Diagnostics.log("contact", "tick=%d ground=%d boxes=%d tris=%d pairs=%d "
                            + "groundContacts=%d boxContacts=%d triContacts=%d",
                    this.frameCounter, this.dbgGround, this.dbgBoxes, this.dbgTris,
                    this.dbgPairs, this.lastContacts, this.lastStepBoxContacts,
                    this.lastTriangleContacts);
        }
        if (Diagnostics.DAMAGE) {
            double work = 0.0;
            for (SoftBeam beam : this.beams) {
                work += beam.plasticWork;
            }
            Diagnostics.log("damage", "tick=%d runs=%d broken=%d/%d plasticWork=%.0f live=%b "
                            + "gate=%b detached=%d",
                    this.frameCounter, this.dbgDamageRuns, this.damage.brokenBeamCount(),
                    this.beams.size(), work, this.damageUpdateEnabled,
                    this.crashGateArmed, this.detachedCount());
        }
        if (Diagnostics.NODE >= 0 && Diagnostics.NODE < this.nodes.size()) {
            SoftNode n = this.nodes.get(Diagnostics.NODE);
            Diagnostics.log("node", "tick=%d id=%d pos=(%.3f,%.3f,%.3f) vel=(%.3f,%.3f,%.3f) "
                            + "target=(%.3f,%.3f,%.3f) plastic=(%.5f,%.5f,%.5f) anchored=%b",
                    this.frameCounter, n.index, n.position.x, n.position.y, n.position.z,
                    n.velocity.x, n.velocity.y, n.velocity.z,
                    n.targetX, n.targetY, n.targetZ, n.plasticX, n.plasticY, n.plasticZ,
                    n.anchored);
        }
    }

    /** Anchored node count, for the client tick log. */
    /** Current tick counter, for callers that stamp per-tick contact state. */
    public long tickIndex() {
        return this.frameCounter;
    }

    public int anchoredCount() {
        int count = 0;
        for (SoftNode node : this.nodes) {
            if (node.anchored) {
                count++;
            }
        }
        return count;
    }

    /**
     * Keep the shell on its frame without teleporting it.
     *
     * <p>The rigid part of a node is the frame pose (target + plastic); only the
     * deviation from that is deformation.  Letting the deviation grow without
     * bound is what put the front bumper 18.7 m ahead of the truck and made a
     * wall touch "yank the truck a whole stretch".  Clamping the magnitude of
     * the deviation bounds the drift at <dev> while leaving the deformation
     * itself untouched, and unlike the old leash it moves only the excess, so
     * the correction shrinks continuously instead of jumping.
     */
    private void clampShellDeviation() {
        double dev = Double.parseDouble(System.getProperty("vnodo.shell.dev", "0.5"));
        if (dev <= 0.0) {
            return;
        }
        double dev2 = dev * dev;
        for (SoftNode node : this.nodes) {
            if (!node.anchored) {
                continue;
            }
            double bx = node.targetX + node.plasticX;
            double by = node.targetY + node.plasticY;
            double bz = node.targetZ + node.plasticZ;
            double ex = node.position.x - bx;
            double ey = node.position.y - by;
            double ez = node.position.z - bz;
            double e2 = ex * ex + ey * ey + ez * ez;
            if (e2 <= dev2) {
                continue;
            }
            double scale = dev / Math.sqrt(e2);
            node.position.x = bx + ex * scale;
            node.position.y = by + ey * scale;
            node.position.z = bz + ez * scale;
            this.dbgLeash++;
        }
    }

    private int detachedCount() {
        if (this.detachedMask == null) {
            return 0;
        }
        int count = 0;
        for (boolean detached : this.detachedMask) {
            if (detached) {
                count++;
            }
        }
        return count;
    }

    private void recoverNode(SoftNode node) {
        double x = node.targetX + node.plasticX;
        double y = node.targetY + node.plasticY;
        double z = node.targetZ + node.plasticZ;
        if (!Double.isFinite(x)) {
            x = 0.0;
        }
        if (!Double.isFinite(z)) {
            z = 0.0;
        }
        double floor = groundAt(x, z) + node.radius;
        if (!Double.isFinite(y) || y < floor - 4.0 || y > floor + 20.0) {
            y = floor;
        }
        node.position.set(x, y, z);
        node.velocity.set(0.0, 0.0, 0.0);
        node.previous.set(node.position);
    }

    private void resolveGround(SoftNode node) {
        if (node.inverseMass <= 0.0) {
            // Fixed/chassis anchor nodes do not get pushed by the heightmap.
            // Moving an infinite-mass node is a result clamp in disguise and
            // makes the authored cab geometry crawl.
            return;
        }
        double floor = groundAt(node.position.x, node.position.z) + node.radius;
        if (node.position.y < floor) {
            double penetration = floor - node.position.y;
            node.position.y = floor;
            double normalSpeed = Math.max(0.0, -node.velocity.y);
            if (node.velocity.y < 0.0) {
                node.velocity.y = 0.0;
            }
            if (penetration > maxPenetration) {
                maxPenetration = penetration;
            }
            if (this.impulseFriction) {
                applyTangentialFriction(node, Math.min(node.friction, groundFriction),
                        normalSpeed);
            } else {
                applyTangentialFriction(node, Math.min(node.friction, groundFriction));
            }
            lastContacts++;
        }
    }

    private void resolveBoxes(SoftNode node) {
        if (node.inverseMass <= 0.0) {
            // Same rule as the ground: a fixed node cannot be pushed by a
            // box.  The rigid hull handles collision for those nodes.
            return;
        }
        double r = node.radius + CONTACT_THICKNESS;
        List<CollisionBox> candidates = collisionGrid.get(collisionKey(node.position.x, node.position.y, node.position.z));
        if (candidates == null) {
            return;
        }
        lastBoxCandidates += candidates.size();
        double localGround = groundAt(node.position.x, node.position.z);
        for (CollisionBox box : candidates) {
            // Defense in depth: the client already excludes boxes at or below
            // the heightmap plane, but a stale/alternative collider must not
            // turn the road into 314 coplanar contacts again.
            // Compare against the heightmap under this node, not under the
            // truck centre: on a slope the centre sample is up to a block off
            // and every step of the hill read as a wall.
            // Steps up to 0.25 m are real curbs and slabs: the old 0.20 m
            // cut-off made a 0.2 m kerb invisible to the shell entirely.
            if (box.maxY <= localGround + 0.08) {
                continue;
            }
            if (node.position.x < box.minX - r || node.position.x > box.maxX + r
                    || node.position.y < box.minY - r || node.position.y > box.maxY + r
                    || node.position.z < box.minZ - r || node.position.z > box.maxZ + r) {
                continue;
            }

            double nx;
            double ny;
            double nz;
            double depth;
            boolean inside = node.position.x > box.minX && node.position.x < box.maxX
                    && node.position.y > box.minY && node.position.y < box.maxY
                    && node.position.z > box.minZ && node.position.z < box.maxZ;
            if (inside) {
                // A node inside the box used to be skipped unless it happened
                // to lie on the surface: the closest-point query returned the
                // face distance, which is larger than the contact radius for
                // any point in the interior.  A cab pushed into an overhang
                // could therefore pass through the block with no contact at
                // all, then spring back.  Push out through the nearest face.
                double toMinX = node.position.x - box.minX;
                double toMaxX = box.maxX - node.position.x;
                double toMinY = node.position.y - box.minY;
                double toMaxY = box.maxY - node.position.y;
                double toMinZ = node.position.z - box.minZ;
                double toMaxZ = box.maxZ - node.position.z;
                nx = -1.0;
                ny = 0.0;
                nz = 0.0;
                depth = toMinX;
                if (toMaxX < depth) { depth = toMaxX; nx = 1.0; ny = 0.0; nz = 0.0; }
                if (toMinY < depth) { depth = toMinY; nx = 0.0; ny = -1.0; nz = 0.0; }
                if (toMaxY < depth) { depth = toMaxY; nx = 0.0; ny = 1.0; nz = 0.0; }
                if (toMinZ < depth) { depth = toMinZ; nx = 0.0; ny = 0.0; nz = -1.0; }
                if (toMaxZ < depth) { depth = toMaxZ; nx = 0.0; ny = 0.0; nz = 1.0; }
                // Do not exit along the motion.  Picking the nearest face pushed a
                // node that was more than half a block deep out of the FAR side:
                // at 130 km/h the nose ended up 0.71 m inside the barrier instead
                // of being stopped by it, which read as "the wall lets the truck
                // through and the crush stops growing".  A face whose normal
                // points along the incoming velocity is the exit we came in
                // through, so it is only used when nothing else is available.
                double vx = node.velocity.x + this.rigidVelX;
                double vy = node.velocity.y + this.rigidVelY;
                double vz = node.velocity.z + this.rigidVelZ;
                double speed = Math.sqrt(vx * vx + vy * vy + vz * vz);
                if (speed > 0.05) {
                    double best = Double.MAX_VALUE;
                    double bx = nx;
                    double by = ny;
                    double bz = nz;
                    double[][] faces = {
                        {-1.0, 0.0, 0.0, toMinX}, {1.0, 0.0, 0.0, toMaxX},
                        {0.0, -1.0, 0.0, toMinY}, {0.0, 1.0, 0.0, toMaxY},
                        {0.0, 0.0, -1.0, toMinZ}, {0.0, 0.0, 1.0, toMaxZ},
                    };
                    for (double[] face : faces) {
                        double d = face[3];
                        double along = (face[0] * vx + face[1] * vy + face[2] * vz) / speed;
                        double score = d + (along > 0.25 ? 2.0 : 0.0);
                        if (score < best) {
                            best = score;
                            bx = face[0];
                            by = face[1];
                            bz = face[2];
                            depth = d;
                        }
                    }
                    nx = bx;
                    ny = by;
                    nz = bz;
                }
                // Anti-tunnelling: a node deeper than a quarter block can only have
                // got there by crossing the surface between substeps.  Undo the
                // crossing along the direction it came from; the nearest-face
                // projection would shove it out of the far side instead.
                if (depth > 0.25) {
                    double inLen = Math.sqrt(node.inboundX * node.inboundX
                            + node.inboundY * node.inboundY
                            + node.inboundZ * node.inboundZ);
                    if (inLen > 0.5) {
                        double back = Math.min(depth, 1.0);
                        node.position.x -= node.inboundX / inLen * back;
                        node.position.y -= node.inboundY / inLen * back;
                        node.position.z -= node.inboundZ / inLen * back;
                        node.velocity.x = 0.0;
                        node.velocity.y = 0.0;
                        node.velocity.z = 0.0;
                        depth = 0.0;
                    }
                }
                depth += r;
            } else {
                double qx = clamp(node.position.x, box.minX, box.maxX);
                double qy = clamp(node.position.y, box.minY, box.maxY);
                double qz = clamp(node.position.z, box.minZ, box.maxZ);
                double dx = node.position.x - qx;
                double dy = node.position.y - qy;
                double dz = node.position.z - qz;
                double d2 = dx * dx + dy * dy + dz * dz;
                if (d2 > 1.0e-12) {
                    double dist = Math.sqrt(d2);
                    if (dist >= r) {
                        continue;
                    }
                    nx = dx / dist;
                    ny = dy / dist;
                    nz = dz / dist;
                    depth = r - dist;
                } else {
                    // Exactly on the surface; use the nearest face.
                    double toMinX = node.position.x - box.minX;
                    double toMaxX = box.maxX - node.position.x;
                    double toMinY = node.position.y - box.minY;
                    double toMaxY = box.maxY - node.position.y;
                    double toMinZ = node.position.z - box.minZ;
                    double toMaxZ = box.maxZ - node.position.z;
                    nx = -1.0;
                    ny = 0.0;
                    nz = 0.0;
                    depth = toMinX;
                    if (toMaxX < depth) { depth = toMaxX; nx = 1.0; ny = 0.0; nz = 0.0; }
                    if (toMinY < depth) { depth = toMinY; nx = 0.0; ny = -1.0; nz = 0.0; }
                    if (toMaxY < depth) { depth = toMaxY; nx = 0.0; ny = 1.0; nz = 0.0; }
                    if (toMinZ < depth) { depth = toMinZ; nx = 0.0; ny = 0.0; nz = -1.0; }
                    if (toMaxZ < depth) { depth = toMaxZ; nx = 0.0; ny = 0.0; nz = 1.0; }
                    depth += r;
                }
            }

            // Velocity along the contact normal before the position is
            // corrected.  Keep the chassis-relative soft velocity separate:
            // Vettura already resolves the rigid hull against the block, so
            // feeding rigidVel back through this shell path applies the same
            // wall momentum a second time.  The old total also repeated on
            // every substep and every contact node; a 14 m/s reverse hit
            // accumulated >12 km/s of apparent speed loss and launched the
            // truck.  rigidVel still contributes to impactSpeed below for
            // damage detection, but never to the impulse sent back to the
            // rigid body.
            double vnBefore = node.velocity.x * nx + node.velocity.y * ny + node.velocity.z * nz;
            // Rigid follow moves the lattice with the truck but deliberately
            // leaves the soft velocity relative to the chassis.  For a wall
            // contact the missing component is the truck's own approach speed;
            // without it the first (and sometimes only) wall frame at high
            // speed had vnBefore≈0 and never armed crash plastic.
            double rigidClosing = -(this.rigidVelX * nx + this.rigidVelY * ny
                    + this.rigidVelZ * nz);
            // Vettura resolves its rigid hull against the block before this
            // step runs, so by the time the shell touches the wall the entity
            // has already stopped and rigidVel only carries the residual
            // 2-3 m/s.  Use the speed the truck actually arrived with, signed
            // along this contact normal, so a 47 km/h hit is not recorded as
            // a 3 m/s tap.
            double approachClosing = -(this.crashApproachDirX * nx
                    + this.crashApproachDirZ * nz) * this.crashApproachSpeed;
            double impactSpeed = Math.max(0.0, Math.max(-vnBefore,
                    Math.max(rigidClosing, approachClosing)));
            // There is no terrain material or height whitelist.  A face with a
            // mostly horizontal normal is a wall, whether it is one block
            // high, half a slab high or part of a multi-block barrier.  A top
            // face (ny≈+1) is ground and cannot be a wall.  A downward face
            // (ny < 0) is an overhang/ceiling pressing on the cab.
            boolean wallFace = Math.abs(ny) < 0.30 || ny < -0.30;
            // Permanent plastic is written only inside a crash window.  The
            // old "first wall touch" shortcut let any armed wall contact write
            // plastic before the client had confirmed that the rigid truck
            // actually lost speed; ordinary driving over a kerb therefore
            // accumulated 0.7-5 m of cab/bed plastic with no crash at all.
            // Permanent plastic must not depend on the client's crash status
            // machine having already latched.  crashHotTicks is only set AFTER
            // registerCrash() sees a speed loss, so the very first wall frame
            // ran with damageUpdateEnabled=false and produced no dent at all —
            // "hit something, no softbody".  crashGateArmed is the cheaper,
            // earlier signal: spawn settled, detection armed, not teleporting.
            // 3 m/s (11 km/h) plus real overlap keeps a parked lean out.
            boolean wallCrashContact = wallFace
                    && impactSpeed > 3.0
                    && (this.damageUpdateEnabled || this.crashGateArmed);
            if (wallCrashContact) {
                wallContactThisStep = true;
                // Remember where the hit happened: only the metal around it may
                // take permanent set.  Without this the mounts of the whole
                // shell slid, so one 63 km/h hit crushed the bed floor to
                // 0.85 m while the authored crash model asked for 0.11 m.
                if (depth > 0.015 && this.crashEpicentreX != this.crashEpicentreX) {
                    this.crashEpicentreX = node.position.x;
                    this.crashEpicentreZ = node.position.z;
                }
            }

            // Contact resolution.  The default is a position projection: the
            // node is placed exactly on the face, so the nose can never sink and
            // the crush saturates at whatever the first contact tick wrote.
            // A compliant contact (penalty force + damping) lets the nose sink
            // and fold, which is what a real rail does; off by default because
            // it changes every crash number.
            // Impulse contact: the wall takes the node's inbound normal velocity
            // and the equal reaction is handed back to the frame, which is the
            // only way a structure can be folded by a wall.  With a pure position
            // projection the node is placed on the face every substep, no force
            // ever reaches the members (trace: 2-3 kN on a rail rated at ~90 kN),
            // and the crush saturates no matter what the material says.
            if (IMPULSE_CONTACT && node.mass > 0.0) {
                double vn = node.velocity.x * nx + node.velocity.y * ny
                        + node.velocity.z * nz;
                if (vn < 0.0) {
                    double j = -vn * node.mass;
                    node.velocity.x += nx * (-vn);
                    node.velocity.y += ny * (-vn);
                    node.velocity.z += nz * (-vn);
                    node.inboundX = -nx;
                    node.inboundY = -ny;
                    node.inboundZ = -nz;
                    this.contactImpulseX += nx * j;
                    this.contactImpulseY += ny * j;
                    this.contactImpulseZ += nz * j;
                }
                // Remove only the deep part of the overlap; a node that is a few
                // millimetres in is what a compressed structure looks like.
                double excess = Math.max(0.0, depth - 0.03);
                node.position.x += nx * excess;
                node.position.y += ny * excess;
                node.position.z += nz * excess;
            } else if (COMPLIANT_CONTACT && node.mass > 0.0) {
                double k = Double.parseDouble(
                        System.getProperty("vnodo.contact.k", "4.0e5"));
                double c = Double.parseDouble(
                        System.getProperty("vnodo.contact.c", "6.0e3"));
                double vn = node.velocity.x * nx + node.velocity.y * ny
                        + node.velocity.z * nz;
                double force = k * depth - c * Math.max(0.0, -vn) * 0.0 + c * vn;
                if (force < 0.0) {
                    force = 0.0;
                }
                node.addForce(nx * force, ny * force, nz * force);
                // A sliver of projection keeps the node from tunnelling right
                // through a one-block wall between substeps.
                double sliver = Math.min(depth, 0.02);
                node.position.x += nx * sliver;
                node.position.y += ny * sliver;
                node.position.z += nz * sliver;
            } else {
                node.position.x += nx * depth;
                node.position.y += ny * depth;
                node.position.z += nz * depth;
            }
            if (depth > maxPenetration) {
                maxPenetration = depth;
            }
            // Stamp the node as pressed against a wall.  The carry must stop
            // moving a contacted node, otherwise the shell is teleported back
            // into the wall every tick and the structure between the wall and
            // the chassis can never be compressed (rail trace: 0.4-1.2 kN on a
            // member rated for 90 kN, so it never yielded).
            node.wallContactTick = this.frameCounter;

            double vn = node.velocity.x * nx + node.velocity.y * ny + node.velocity.z * nz;
            if (vn < 0.0) {
                node.velocity.x -= nx * vn;
                node.velocity.y -= ny * vn;
                node.velocity.z -= nz * vn;
            }
            applyTangentialFriction(node, Math.min(node.friction, groundFriction));

            // The wall reaction has just changed this node's velocity.  Record
            // only the chassis-relative momentum actually removed from the
            // soft node.  The rigid component was already resolved by
            // Vettura's hull, so adding it here double-counted the impact and
            // made hundreds of contact nodes push the truck back with the
            // same approach speed.
            if (wallFace && node.inverseMass > 0.0 && vnBefore < 0.0) {
                double jn = -node.mass * vnBefore;
                double jx = nx * jn;
                double jy = ny * jn;
                double jz = nz * jn;
                if (jn > 1.0e-7) {
                    double px = node.position.x - nx * node.radius;
                    double py = node.position.y - ny * node.radius;
                    double pz = node.position.z - nz * node.radius;
                    this.recordContactImpulse(px, py, pz, nx, ny, nz,
                            jx, jy, jz, impactSpeed, node.index);
                }
            }

            // A tall face with a mostly horizontal normal is a wall, not the
            // low top face of a terrain step.  Record its closing speed so the
            // client can accept a real wall hit even when Vettura has already
            // stopped the rigid entity and the per-tick speed drop is small.
            if (wallFace && impactSpeed > PLASTIC_MIN_NORMAL_SPEED) {
                double speedLoss = Math.max(0.0, impactSpeed - Math.max(0.0, vn));
                if (isFrontCrushGroup(node)) {
                    lastFrontWallContacts++;
                    if (impactSpeed > lastFrontWallImpact) {
                        lastFrontWallImpact = impactSpeed;
                        lastFrontWallNormalX = nx;
                        lastFrontWallNormalZ = nz;
                    }
                    lastFrontWallSpeedLoss = Math.max(lastFrontWallSpeedLoss, speedLoss);
                } else if (isRearCrushGroup(node)) {
                    lastRearWallContacts++;
                    if (impactSpeed > lastRearWallImpact) {
                        lastRearWallImpact = impactSpeed;
                        lastRearWallNormalX = nx;
                        lastRearWallNormalZ = nz;
                    }
                    lastRearWallSpeedLoss = Math.max(lastRearWallSpeedLoss, speedLoss);
                }
            }

            // Permanent plastic flow is front-crush only and is budgeted per
            // tick.  The old code added up to 0.05 m on every substep for any
            // node, including the tailgate; normal driving along a wall could
            // bury the nose and destroy the rear without a real impact.
            // Gate it on the confirmed crash window as well: spawn settling,
            // seat corrections and a parked truck leaning on a wall all
            // produce transient node speeds above 1.2 m/s.  Without this gate
            // the hood collected ~0.66 m of plastic before the player ever
            // drove, which is exactly the "hood already offset on mount" bug.
            // A wall contact is often resolved to only a few millimetres of
            // penetration in the first substep.  Requiring 12 mm there meant
            // the first real wall hit never wrote any plastic and the whole
            // impact returned as a rigid rebound.  Any positive wall overlap
            // is enough; the normal closing speed gates the amount.
            double depthForDamage = (wallCrashContact || (this.damageUpdateEnabled && wallFace))
                    ? 1.0e-6 : 0.012;
            // One dent per (node, collider) per cooldown window.  The key is the
            // box identity, not the normal: a sliding panel changes its normal
            // every substep, so a normal-keyed window never fires.
            int boxId = System.identityHashCode(box);
            boolean boxCooling = node.lastBoxContactId == boxId
                    && this.plasticTick - node.lastBoxContactTick < CONTACT_COOLDOWN_TICKS;
            if (depth > depthForDamage && impactSpeed > PLASTIC_MIN_NORMAL_SPEED
                    && !boxCooling
                    && (this.damageUpdateEnabled || wallCrashContact)) {
                if (isCrushPanel(node) && !this.wallPlasticAppliedThisEvent) {
                    // Collect the deepest overlap for this tick.  The actual
                    // permanent offset is written once after all substeps:
                    // adding it here once per contact substep was the source
                    // of the 11.9 m/23.8 m panel plastic measured on a single
                    // 14 m/s reverse impact.
                    if (node.plasticTick != plasticTick) {
                        node.plasticTick = plasticTick;
                        node.plasticTickAmount = 0.0;
                    }
                    if (depth > node.plasticTickAmount) {
                        node.plasticTickAmount = depth;
                        node.wallNormalX = nx;
                        node.wallNormalY = ny;
                        node.wallNormalZ = nz;
                    }
                }
                // Beam-level settlement is still allowed on any non-wheel
                // body part, but only once per tick and only with a genuine
                // normal impact speed.  A light scrape no longer shortens
                // every incident beam by 12 cm.
                if (wallFace && !node.roadWheel()) {
                    node.wallDented = true;
                    node.wallImpactSpeed = Math.max(node.wallImpactSpeed, impactSpeed);
                }
            }
            lastContacts++;
            lastBoxContacts++;
            node.lastBoxContactId = boxId;
            node.lastBoxContactTick = this.plasticTick;
            if (isFrontCrushGroup(node)) {
                lastFrontBoxContacts++;
            } else if (isRearCrushGroup(node)) {
                lastRearBoxContacts++;
            }
        }
    }

    /**
     * Sweep a rigid follow displacement against the block AABBs and stop it
     * at the first wall face it would cross.
     *
     * <p>The client moves every lattice node by the truck's per-tick shift.
     * At 100 km/h that is 1.4 blocks, which is wider than a one-block wall:
     * the old point test at the end of the move could skip a wall entirely,
     * so the high-speed nose never made contact and never crushed.  This
     * returns the allowed displacement; the node is expected to be moved by
     * the returned delta, not the original one.</p>
     */
    public double[] sweepRigidFollow(SoftNode node, double dx, double dy, double dz) {
        double[] out = new double[3];
        this.sweepRigidFollow(node, dx, dy, dz, out);
        return out;
    }

    /**
     * Allocation-free variant.  The client moves every node every tick, so the
     * array-returning form above created thousands of three-double arrays per
     * second purely as garbage.
     */
    public void sweepRigidFollow(SoftNode node, double dx, double dy, double dz, double[] out) {
        if (this.collisionBoxes.isEmpty()
                || Math.abs(dx) + Math.abs(dy) + Math.abs(dz) < 1.0e-6) {
            out[0] = dx;
            out[1] = dy;
            out[2] = dz;
            return;
        }
        double r = node.radius + CONTACT_THICKNESS;
        double bestT = 1.0;
        int bestAxis = -1;
        double localGround = groundAt(node.position.x, node.position.z);
        for (CollisionBox box : this.collisionBoxes) {
            // Steps up to 0.25 m are real curbs and slabs: the old 0.20 m
            // cut-off made a 0.2 m kerb invisible to the shell entirely.
            if (box.maxY <= localGround + 0.08) {
                continue;
            }
            double minX = box.minX - r;
            double maxX = box.maxX + r;
            double minY = box.minY - r;
            double maxY = box.maxY + r;
            double minZ = box.minZ - r;
            double maxZ = box.maxZ + r;
            // If the centre is already inside the actual box, feed-forward
            // must not push it across the far face before the narrow phase
            // runs.  The substep resolver owns penetration; translating the
            // node through the wall first produced metres of target lag.
            if (node.position.x > box.minX && node.position.x < box.maxX
                    && node.position.y > box.minY && node.position.y < box.maxY
                    && node.position.z > box.minZ && node.position.z < box.maxZ) {
                out[0] = 0.0;
                out[1] = 0.0;
                out[2] = 0.0;
                return;
            }
            double t0 = 0.0;
            double t1 = 1.0;
            int axis = -1;
            // Already inside the padded band around this box.  The swept test
            // below only ever reports an entry time t0 > 0, so a node that
            // starts inside the band fell through with bestAxis == -1 and was
            // translated the full step: it drove a contact thickness into the
            // block every substep, resolveBoxes pushed the 13 cm back out,
            // and the anchor read that excursion as real deformation.  That is
            // the "truck falls apart while driving" log: 23:02:11 shows
            // pen=0.137 and maxV=5.63 twenty seconds before the wall hit.
            // Stop the inward component only, so a node can still leave.
            if (node.position.x > minX && node.position.x < maxX
                    && node.position.y > minY && node.position.y < maxY
                    && node.position.z > minZ && node.position.z < maxZ) {
                double dMinX = node.position.x - minX;
                double dMaxX = maxX - node.position.x;
                double dMinY = node.position.y - minY;
                double dMaxY = maxY - node.position.y;
                double dMinZ = node.position.z - minZ;
                double dMaxZ = maxZ - node.position.z;
                double faceDist = dMinX;
                int faceAxis = 0;
                double faceSign = -1.0;
                if (dMaxX < faceDist) { faceDist = dMaxX; faceAxis = 0; faceSign = 1.0; }
                if (dMinY < faceDist) { faceDist = dMinY; faceAxis = 1; faceSign = -1.0; }
                if (dMaxY < faceDist) { faceDist = dMaxY; faceAxis = 1; faceSign = 1.0; }
                if (dMinZ < faceDist) { faceDist = dMinZ; faceAxis = 2; faceSign = -1.0; }
                if (dMaxZ < faceDist) { faceDist = dMaxZ; faceAxis = 2; faceSign = 1.0; }
                double move = faceAxis == 0 ? dx : faceAxis == 1 ? dy : dz;
                if (move * faceSign < 0.0) {
                    // The rigid feed-forward is about to be stopped by this
                    // face.  This is the ONLY wall evidence on many hits: the
                    // node never penetrates, so resolveBoxes() sees depth 0 and
                    // never writes wallDented, registerCrash() never latches,
                    // and the whole impact stays invisible.  Record the blocked
                    // closing speed here so the tick's dent pass has something
                    // to work with.
                    double blocked = Math.sqrt(dx * dx + dy * dy + dz * dz) / 0.05;
                    if (blocked > 3.0 && isCrushPanel(node)) {
                        node.wallDented = true;
                        node.wallImpactSpeed = Math.max(node.wallImpactSpeed, blocked);
                        node.wallNormalX = faceAxis == 0 ? faceSign : 0.0;
                        node.wallNormalY = faceAxis == 1 ? faceSign : 0.0;
                        node.wallNormalZ = faceAxis == 2 ? faceSign : 0.0;
                    }
                    out[0] = 0.0;
                    out[1] = 0.0;
                    out[2] = 0.0;
                    return;
                }
            }

            double tNear;
            double tFar;
            if (Math.abs(dx) < 1.0e-9) {
                if (node.position.x < minX || node.position.x > maxX) {
                    continue;
                }
            } else {
                tNear = (minX - node.position.x) / dx;
                tFar = (maxX - node.position.x) / dx;
                if (tNear > tFar) { double tmp = tNear; tNear = tFar; tFar = tmp; }
                if (tNear > t0) { t0 = tNear; axis = 0; }
                if (tFar < t1) { t1 = tFar; }
                if (t0 > t1) { continue; }
            }
            if (Math.abs(dy) < 1.0e-9) {
                if (node.position.y < minY || node.position.y > maxY) {
                    continue;
                }
            } else {
                tNear = (minY - node.position.y) / dy;
                tFar = (maxY - node.position.y) / dy;
                if (tNear > tFar) { double tmp = tNear; tNear = tFar; tFar = tmp; }
                if (tNear > t0) { t0 = tNear; axis = 1; }
                if (tFar < t1) { t1 = tFar; }
                if (t0 > t1) { continue; }
            }
            if (Math.abs(dz) < 1.0e-9) {
                if (node.position.z < minZ || node.position.z > maxZ) {
                    continue;
                }
            } else {
                tNear = (minZ - node.position.z) / dz;
                tFar = (maxZ - node.position.z) / dz;
                if (tNear > tFar) { double tmp = tNear; tNear = tFar; tFar = tmp; }
                if (tNear > t0) { t0 = tNear; axis = 2; }
                if (tFar < t1) { t1 = tFar; }
                if (t0 > t1) { continue; }
            }
            // t0==0 means the node already starts touching/inside the box;
            // the normal substep resolver owns that penetration.
            if (axis >= 0 && t0 > 1.0e-6 && t0 < bestT) {
                bestT = t0;
                bestAxis = axis;
            }
        }
        if (bestAxis < 0) {
            out[0] = dx;
            out[1] = dy;
            out[2] = dz;
            return;
        }
        // Stop inside the expanded face by a few millimetres.  resolveBoxes()
        // only counts a contact when the node centre is closer than radius +
        // thickness, and a one-micron overlap was eaten by the very first
        // solver correction: the node sat exactly on the boundary, dist >= r
        // failed, and the wall never registered.  Five millimetres is far
        // below anything visible but survives the solver's own displacement.
        double len = Math.sqrt(dx * dx + dy * dy + dz * dz);
        double pad = len > 1.0e-9 ? 0.005 / len : 0.0;
        double t = Math.min(1.0, Math.max(0.0, bestT + pad));
        out[0] = dx * t;
        out[1] = dy * t;
        out[2] = dz * t;
    }

    /** Insert each static box in every cell it can touch, with node-radius padding. */
    private void indexCollisionBox(CollisionBox box) {
        int minX = collisionCell(box.minX - COLLISION_PADDING);
        int minY = collisionCell(box.minY - COLLISION_PADDING);
        int minZ = collisionCell(box.minZ - COLLISION_PADDING);
        int maxX = collisionCell(box.maxX + COLLISION_PADDING);
        int maxY = collisionCell(box.maxY + COLLISION_PADDING);
        int maxZ = collisionCell(box.maxZ + COLLISION_PADDING);
        for (int x = minX; x <= maxX; x++) {
            for (int y = minY; y <= maxY; y++) {
                for (int z = minZ; z <= maxZ; z++) {
                    collisionGrid.computeIfAbsent(collisionKey(x, y, z), ignored -> new ArrayList<>()).add(box);
                }
            }
        }
    }

    private static int collisionCell(double value) {
        return (int) Math.floor(value / COLLISION_CELL);
    }

    private static long collisionKey(double x, double y, double z) {
        return collisionKey(collisionCell(x), collisionCell(y), collisionCell(z));
    }

    private static long collisionKey(int x, int y, int z) {
        return ((long) (x & 0x1fffff) << 42)
                | ((long) (y & 0x1fffff) << 21)
                | (z & 0x1fffff);
    }

    /**
     * Convert a wall contact into permanent lattice crush.  Only beams that
     * are already compressed at the contact are shortened, and only by a
     * fraction of that compression.  This is the difference between a rubber
     * ball that springs back and a steel panel that stays dented.
     */
    private static boolean isFrontCrushGroup(SoftNode node) {
        return "front".equals(node.group0);
    }

    private static boolean isRearCrushGroup(SoftNode node) {
        return "tailgate".equals(node.group0);
    }

    private static boolean isCrushPanel(SoftNode node) {
        // The cab and bed are structural panels too.  The old front/tailgate
        // whitelist meant a wall pressing on the roof or A-pillar only bent
        // elastic beams; when the wall let go, those beams pulled the cockpit
        // straight back to its authored shape.  Wheels are running gear, not
        // sheet metal, so they stay out of the permanent dent path.
        if (node.roadWheel()) {
            return false;
        }
        return "front".equals(node.group0)
                || "tailgate".equals(node.group0)
                || "body".equals(node.group0)
                || "bed".equals(node.group0)
                || "rear".equals(node.group0);
    }

    /**
     * Convert a fast foreign-soft-body overlap into a permanent local dent.
     * The wall path uses rest-length settlement; foreign bodies do not have
     * a wall normal/marker, so this writes a small node plastic offset and
     * shortens the incident beams inside the same per-beam deform limit.
     */
    private void applyForeignImpact(SoftNode node, double nx, double ny, double nz,
                                    double closingSpeed) {
        if (node == null || node.foreignImpactTick == foreignEpoch) {
            return;
        }
        if (node.roadWheel()) {
            return;
        }
        // Contact energy, not a scalar dent ceiling.  The old per-node 8 cm
        // cap and 0.25 m per-tick budget stopped a real overlap from denting
        // the second half of a panel.
        double amount = Math.max(0.0, (closingSpeed - 1.5) * 0.012);
        if (amount <= 1.0e-6) {
            return;
        }
        // A bumper retreats along the reaction impulse, away from its peer.
        node.plasticX += nx * amount;
        node.plasticY += ny * amount;
        node.plasticZ += nz * amount;
        this.dbgPlasticForeign++;
        node.foreignImpactTick = foreignEpoch;
        ensureBeamIncidence();
        java.util.List<SoftBeam> incident = beamIncidence.get(node.index);
        if (incident == null) {
            return;
        }
        for (SoftBeam beam : incident) {
            if (beam.broken) {
                continue;
            }
            // A member has a finite plastic energy budget; once it is spent the
            // beam stops absorbing and has to pass load on (or break).  Without
            // this the same bumper beam yielded forever.
            if (beam.plasticWork >= beam.plasticWorkLimit) {
                continue;
            }
            double deformLimit = Math.max(0.0, Math.min(1.0, beam.deformLimit));
            double floor = Math.max(0.05, beam.originalRestLength * (1.0 - deformLimit));
            double available = beam.restLength - floor;
            if (available <= 1.0e-9) {
                continue;
            }
            // 0.35 was an arbitrary share of the overlap.  Use the section's
            // own yield force against the remaining energy budget instead.
            double shorten = Math.min(amount * 0.35, available);
            double yieldForce = Math.max(1.0, Math.abs(beam.beamDeform));
            double affordable = Math.max(0.0,
                    (beam.plasticWorkLimit - beam.plasticWork) / yieldForce);
            shorten = Math.min(shorten, affordable);
            if (shorten <= 1.0e-9) {
                continue;
            }
            beam.restLength -= shorten;
            beam.plasticStrain += shorten;
            beam.plasticWork += yieldForce * shorten;
            beam.deformed = true;
            beam.yieldCount++;
        }
    }

    /**
     * Apply the wall plastic collected during all substeps of this tick.
     *
     * <p>The old path wrote {@code depth*0.5 + impactSpeed*0.02} inside the
     * per-node collision loop.  With 40 substeps and a crash approach speed
     * held for several ticks, a 14 m/s reverse hit produced 11.9 m of plastic
     * in the first tick and 23.8 m by the second.  Permanent crush is a
     * per-event material result, not a per-substep impulse, so this pass runs
     * once per crash event and uses the deepest overlap seen in the tick.</p>
     */
    /**
     * Recompute the panel depths from the actual plastic field.  Wall plastic,
     * foreign-body plastic, anchor bake and fold relaxation all mutate nodes
     * after the narrow phase; maintaining separate incremental counters meant
     * a vehicle-to-vehicle dent never reached the HUD/render depth even though
     * the mesh was visibly displaced.
     */
    private void refreshPanelPlasticDepth() {
        double all = 0.0;
        double front = 0.0;
        for (SoftNode node : this.nodes) {
            if (!isCrushPanel(node)) {
                continue;
            }
            if (this.detachedMask != null && node.index < this.detachedMask.length
                    && this.detachedMask[node.index]) {
                continue;
            }
            double d = Math.sqrt(node.plasticX * node.plasticX
                    + node.plasticY * node.plasticY
                    + node.plasticZ * node.plasticZ);
            if (!Double.isFinite(d)) {
                continue;
            }
            all = Math.max(all, d);
            if (isFrontCrushGroup(node)) {
                front = Math.max(front, d);
            }
        }
        this.panelPlasticDepth = all;
        this.panelFrontDepth = front;
    }

    /**
     * Client-confirmed crash event boundary.  A crash window can stay open
     * for several seconds; a second, harder contact in that window is a new
     * material event, not a repeat of the first one.  Clearing the one-shot
     * guards here lets the harder hit settle again while the per-event
     * guards still prevent per-substep accumulation.
     */
    public void beginCrashEvent() {
        this.wallDentAppliedThisEvent = false;
        this.wallPlasticAppliedThisEvent = false;
        this.wallContactThisStep = false;
    }

    /**
     * A/B switch for the one structural question that decides the whole crash
     * model: does the shell get its permanent shape from the beams (material
     * yielding under contact load), or from this method writing an offset
     * straight into the nodes?
     *
     * <p>Beam-only is the answer the design baseline asks for -- "delete the
     * result limits, let the material decide".  It is off by default until the
     * numbers are compared, because it changes what every crash looks like.
     * Turn it on with {@code -Dvnodo.crash.contactOnlyPlastic=true} and run the
     * scenario matrix: the ledger and the rails then describe a crash that came
     * out of the structure instead of out of a formula.
     */
    public static final boolean CONTACT_ONLY_PLASTIC =
            Boolean.getBoolean("vnodo.crash.contactOnlyPlastic");

    private void applyWallPlastic(SoftNode[] array) {
        if (CONTACT_ONLY_PLASTIC) {
            return;
        }
        // Crush keeps progressing while the wall pushes in.  This used to be a
        // one-shot latch (once per crash event), so a 130 km/h hit wrote the
        // set of the first contact tick and then nothing, and the crush table
        // read 0.2 m at every speed.  Re-applying on a tick interval keeps the
        // per-substep accumulation guard while letting a longer push write more.
        long reapply = Long.getLong("vnodo.crash.plasticReapply", 3L);
        if (reapply > 0 && this.plasticTick - this.wallPlasticTick < reapply) {
            return;
        }
        boolean applied = false;
        for (SoftNode node : array) {
            if (!isCrushPanel(node) || node.plasticTick != plasticTick) {
                continue;
            }
            double depth = Math.max(0.0, node.plasticTickAmount);
            double speed = node.wallImpactSpeed;
            if (!Double.isFinite(depth) || !Double.isFinite(speed)
                    || speed < WALL_DENT_MIN_NORMAL_SPEED) {
                continue;
            }
            // Crush follows contact, not a speed formula.  The previous version
            // set the target from 0.05 + 0.0008 v², so the dent a node received
            // depended on how fast the truck was going and not on how far the
            // wall actually pushed that node in: a barrier 100 m away produced
            // the same six centimetres as a barrier at the bumper.  Depth is
            // real penetration measured this event; the region limits decide
            // what the panel can absorb before it stops denting.
            double limit;
            if (isFrontCrushGroup(node)) {
                limit = this.frontPlasticLimit;
            } else if (isRearCrushGroup(node)) {
                limit = this.rearPlasticLimit;
            } else {
                limit = this.globalPlasticLimit;
            }
            // These ceilings default to +infinity and are only filled in by the
            // reset/crash-registration path.  A body built but not reset -- the
            // headless harness, a spawn path that skips the reset -- then dents
            // a panel by any amount at all: the new depth-driven rule wrote
            // 1.06 m of plastic into a 50 km/h hit.  Fall back to the authored
            // defaults (0.72 m front, 0.34 m rear) instead of "no limit".
            if (!Double.isFinite(limit) || limit <= 0.0) {
                limit = isFrontCrushGroup(node) ? 0.72
                        : (isRearCrushGroup(node) ? 0.34 : 0.30);
            }
            double current = Math.sqrt(node.plasticX * node.plasticX
                    + node.plasticY * node.plasticY
                    + node.plasticZ * node.plasticZ);
            double remaining = limit > 0.0 && Double.isFinite(limit)
                    ? Math.max(0.0, limit - current) : Double.POSITIVE_INFINITY;
            double amount = Math.min(depth, remaining);
            // Energy-scaled crush.  Penetration in one tick is a few millimetres
            // whatever the closing speed, so a depth-driven rule wrote the same
            // dent at 20 and 130 km/h and the plastic share of the impact energy
            // fell from 53 % to 7 %.  A panel that must absorb 0.5*m*v^2 at a
            // stiffness k collapses d = v*sqrt(m/k); that is the depth a real
            // front rail reaches, and it only applies on an actual wall contact
            // (this whole pass is gated on one).
            double panelStiffness = Double.parseDouble(
                    System.getProperty("vnodo.wall.k", "1.2e5"));
            if (panelStiffness > 0.0 && speed > 0.0) {
                double energyDepth = speed * Math.sqrt(node.mass / panelStiffness);
                amount = Math.max(amount, Math.min(remaining, energyDepth));
            }
            if (amount <= 1.0e-6) {
                continue;
            }
            double nx = node.wallNormalX;
            double ny = node.wallNormalY;
            double nz = node.wallNormalZ;
            double n = Math.sqrt(nx * nx + ny * ny + nz * nz);
            if (n < 1.0e-9) {
                continue;
            }
            if (this.plasticEventCap > 0.0) {
                amount = Math.min(amount, this.plasticEventCap);
            }
            node.plasticX += nx / n * amount;
            node.plasticY += ny / n * amount;
            node.plasticZ += nz / n * amount;
            this.dbgPlasticDent++;
            recordPlasticWrite(node, amount, speed, depth);
            double d = Math.sqrt(node.plasticX * node.plasticX
                    + node.plasticY * node.plasticY
                    + node.plasticZ * node.plasticZ);
            if (d > this.panelPlasticDepth) {
                this.panelPlasticDepth = d;
            }
            if (isFrontCrushGroup(node) && d > this.panelFrontDepth) {
                this.panelFrontDepth = d;
            }
            applied = true;
        }
        if (applied) {
            this.wallPlasticAppliedThisEvent = true;
        }
    }

    private void applyWallDents(SoftNode[] array) {
        if (this.wallDentAppliedThisEvent) {
            clearWallDentFlags(array);
            return;
        }
        ensureBeamIncidence();
        // Wall denting is part of damage settlement, not ordinary suspension
        // contact.  While the confirmed-crash window is closed, discard stale
        // per-node flags so a parked truck cannot keep shortening beams.
        if (!this.damageUpdateEnabled && !this.wallContactThisStep) {
            clearWallDentFlags(array);
            return;
        }
        boolean applied = false;
        for (SoftNode node : array) {
            if (!node.wallDented) {
                continue;
            }
            node.wallDented = false;
            double speed = node.wallImpactSpeed;
            node.wallImpactSpeed = 0.0;
            // A slow squeeze still has to dent: the client-side wall proxy
            // only carries a fraction of the entity's approach speed.
            if (speed < WALL_DENT_MIN_NORMAL_SPEED) {
                continue;
            }
            java.util.List<SoftBeam> incident = beamIncidence.get(node.index);
            if (incident == null) {
                continue;
            }
            // Layered force attenuation: the outermost panel receives the
            // full settlement, the next longitudinal layer receives less,
            // and the cab/frame only sees the residual.  This is a smooth
            // per-layer weight, not a per-panel hard ceiling.
            double span = Math.max(0.6, this.maxRestX - this.minRestX);
            double layer;
            if (isFrontCrushGroup(node)) {
                layer = Math.max(0.0, (this.maxRestX - node.rest.x) / span);
            } else {
                layer = Math.max(0.0, (node.rest.x - this.minRestX) / span);
            }
            double layerWeight = Math.max(0.0, 1.0 - layer * 2.2);
            double sag = 0.0;
            for (SoftBeam beam : incident) {
                if (beam.broken || beam.wallDentTick == this.plasticTick) {
                    continue;
                }
                double length = beam.currentLength(array);
                double compression = beam.restLength - length;
                if (compression <= 0.004) {
                    continue;
                }
                // applyPlasticFlow caps a beam at original*(1-deformLimit),
                // but this wall path used to ignore the field and shorten to
                // an absolute 5 cm.  Keep the authored floor and the absolute
                // 5 cm lower bound.
                double deformLimit = Math.max(0.0, Math.min(1.0, beam.deformLimit));
                double floor = Math.max(0.05, beam.originalRestLength * (1.0 - deformLimit));
                double available = beam.restLength - floor;
                if (available <= 1.0e-9) {
                    continue;
                }
                // Energy servo, computed where it is used so it cannot be
                // skipped by tick ordering.  A crash has a physical answer for how
                // deep the front should fold: 0.30 m at low speed, 0.80 m at
                // 130 km/h, linear in 0.5*m*v^2.  The local fold rate is scaled
                // towards that number, so the curve follows energy instead of the
                // tick grain.
                double crushGain = 1.0;
                if (this.damageUpdateEnabled) {
                    double shellMass = 0.0;
                    double offsetSum = 0.0;
                    int offsetCount = 0;
                    for (SoftNode probe : array) {
                        shellMass += probe.mass;
                        if (isFrontCrushGroup(probe) && probe.anchored) {
                            offsetSum += probe.position.x - probe.targetX;
                            offsetCount++;
                        }
                    }
                    double speed2 = Math.sqrt(this.rigidVelX * this.rigidVelX
                            + this.rigidVelZ * this.rigidVelZ);
                    double reference = 0.5 * shellMass * 36.1 * 36.1;
                    double fraction = reference > 1.0e-6
                            ? Math.min(1.0, 0.5 * shellMass * speed2 * speed2 / reference)
                            : 1.0;
                    double crushFloor = 0.30;
                    if (this.crushTargetRefSpeed > 0.0) {
                        // The authored 0.30 m crush floor is a depth the nose only
                        // reaches at real impact speed.  With the authored panel
                        // geometry an 8 km/h tap touches the barrier squarely and
                        // the constant floor crushed 0.85 m out of it, so the floor
                        // scales in with speed instead (0 = legacy constant).
                        crushFloor *= Math.min(1.0, speed2 / this.crushTargetRefSpeed);
                    }
                    double target = crushFloor + 0.50 * fraction;
                    double measured = offsetCount > 0 ? -offsetSum / offsetCount : 0.0;
                    crushGain = Math.max(0.2, Math.min(3.0, 1.0 + (target - measured) * 4.0));
                    this.dbgCrushTarget = target;
                    this.dbgCrushMeasured = measured;
                    this.dbgCrushServo = crushGain;
                }
                double crush = (0.008 + compression * 0.55) * layerWeight * crushGain;
                // Behind schedule: push the node back out of the wall so the
                // penetration cannot swallow the energy that should fold metal.
                // Measured before this: 130 km/h pressed 0.707 m into the barrier
                // while 100 km/h pressed 0.016 m, and that is exactly the energy
                // the servo could not spend.
                if (crushGain > 1.05) {
                    double push = Math.min(0.06, compression);
                    if (push > 1.0e-4) {
                        node.position.x += node.wallNormalX * push;
                        node.position.y += node.wallNormalY * push;
                        node.position.z += node.wallNormalZ * push;
                    }
                }
                crush = Math.min(crush, available);
                // Spend from this member's plastic energy budget.  The old
                // path only checked the geometric floor, so a beam that had
                // already absorbed a full crash still dented on the next one.
                double yieldForce = Math.max(1.0, Math.abs(beam.beamDeform));
                double affordable = Math.max(0.0,
                        (beam.plasticWorkLimit - beam.plasticWork) / yieldForce);
                crush = Math.min(crush, affordable);
                if (crush <= 1.0e-9) {
                    continue;
                }
                beam.restLength = Math.max(floor, beam.restLength - crush);
                beam.wallDentTick = this.plasticTick;
                beam.deformed = true;
                beam.plasticStrain += crush;
                beam.plasticWork += yieldForce * crush;
                sag += crush;
                applied = true;
            }
            // The wall-dent path must curve too.  Previously it only shortened
            // rest lengths, so the render read as a flat rearward shove.  Put
            // the permanent sag on the node itself; shared neighbours see the
            // same sign and the front becomes a continuous banana.
            double sagScale = Double.parseDouble(System.getProperty("vnodo.wall.sagScale", "1.0"));
            if (sag > 0.0 && sagScale > 0.0 && "front".equals(node.group0)) {
                node.plasticY -= sag * 0.45 * sagScale;
            } else if (sag > 0.0 && sagScale > 0.0 && ("tailgate".equals(node.group0)
                    || "rear".equals(node.group0))) {
                node.plasticY += sag * 0.35;
            }
        }
        if (applied) {
            this.wallDentAppliedThisEvent = true;
        }
    }

    private static void clearWallDentFlags(SoftNode[] array) {
        for (SoftNode node : array) {
            node.wallDented = false;
            node.wallImpactSpeed = 0.0;
            node.plasticTickAmount = 0.0;
            node.wallNormalX = 0.0;
            node.wallNormalY = 0.0;
            node.wallNormalZ = 0.0;
        }
    }

    private void ensureBeamIncidence() {
        if (beamIncidence != null && beamIncidenceSize == beams.size()) {
            return;
        }
        beamIncidence = new java.util.HashMap<>();
        for (SoftBeam beam : beams) {
            beamIncidence.computeIfAbsent(beam.a, ignored -> new java.util.ArrayList<>()).add(beam);
            beamIncidence.computeIfAbsent(beam.b, ignored -> new java.util.ArrayList<>()).add(beam);
        }
        beamIncidenceSize = beams.size();
    }

    /**
     * C4/C5 cross-body narrow phase.  Two soft bodies resolve one direction
     * at a time with mass-weighted reaction; group names are never compared
     * across body namespaces, so every foreign triangle is dynamic.
     */
    /** Total number of discrete buckle events across all beams. */
    public int foldEventCount() {
        int total = 0;
        for (SoftBeam beam : beams) {
            if (beam.foldStep > 0.0) {
                total += beam.foldEvents;
            }
        }
        return total;
    }

    /** Largest permanent plastic displacement currently stored on any node. */
    public double plasticDepth() {
        double max = 0.0;
        for (SoftNode node : nodes) {
            double d = Math.sqrt(node.plasticX * node.plasticX
                    + node.plasticY * node.plasticY
                    + node.plasticZ * node.plasticZ);
            max = Math.max(max, d);
        }
        return max;
    }

    /**
     * Plastic depth on the authored crush panels only.  The bed floor and
     * chassis anchors can accumulate large plastic offsets while the truck is
     * simply resting on the ground; feeding that value to the renderer made
     * an undamaged truck look permanently folded.  Only the front bumper /
     * hood and the tailgate are allowed to drive the visible fold.
     */
    public double panelPlasticDepth() {
        return this.panelPlasticDepth;
    }

    /** Plastic depth on the front crash panel only. */
    public double panelFrontDepth() {
        return this.panelFrontDepth;
    }

    /** Restore front/rear ceilings from a saved crash depth before capping. */
    public void restoreSavedCrushLimits(double frontDepth, double rearDepth) {
        double ceiling = this.globalPlasticLimit > 0.0
                ? this.globalPlasticLimit : Double.MAX_VALUE;
        double front = Double.isFinite(frontDepth) && frontDepth > 0.0
                ? Math.min(ceiling, frontDepth) : 0.0;
        double rear = Double.isFinite(rearDepth) && rearDepth > 0.0
                ? Math.min(ceiling, rearDepth) : 0.0;
        setCrushPlasticLimits(
                Math.max(this.frontPlasticLimit, front),
                Math.max(this.rearPlasticLimit, rear));
    }

    /** Set the permanent plastic ceiling for this crash event.  This is the
     *  same depth the authored skin uses, so the panel cannot be translated
     *  deeper than the visible crush. */
    public void setCrushPlasticLimits(double frontLimit, double rearLimit) {
        // Front and rear are separate physical structures.  Collapsing both
        // ceilings to the whole-vehicle envelope was the code path that let a
        // low-speed tail contact translate the entire tailgate by metres even
        // with the hardest profile selected.
        double ceiling = this.globalPlasticLimit > 0.0
                ? this.globalPlasticLimit : Double.MAX_VALUE;
        this.frontPlasticLimit = Math.max(0.0, Math.min(ceiling, frontLimit));
        this.rearPlasticLimit = Math.max(0.0, Math.min(ceiling, rearLimit));
        capCrushPlastic();
    }

    /** Release anchor springs on clusters that no longer connect to the
     *  chassis.  Without this a broken-off bed side or rear quarter still got
     *  pulled back to its spawn target and read as a ghost weld. */
    public void refreshDetachedAnchors() {
        if (this.nodes.isEmpty()) {
            return;
        }
        SoftNode[] all=nodeArray();
        int[] root=damage.connectedComponents(all);
        int main=damage.mainComponent(all,root);
        boolean[] mask=new boolean[all.length];
        boolean any=false;
        for(int i=0;i<all.length;i++) {
            if(root[i]==main) continue;
            any=mask[i]=true;
            all[i].anchored=false;
        }
        detachedMask=any ? mask : null;
        detachedRoots=any ? root : null;
        fragments=null;
        if(any) damage.publishDetachedParts(all,mask);
    }

    private int[] detachedRoots;
    private java.util.List<BcDebris> fragments;
    public java.util.List<BcDebris> debris() {
        if(fragments==null) fragments=BcDebris.collect(this);
        return fragments;
    }
    public int detachedRoot(int i) {
        return detachedMask!=null && detachedMask[i] ? detachedRoots[i] : -1;
    }

    /** Local lattice-cell bound, not a global crash-result clamp.  Shared
     *  beams used to add metres of plastic to one node; that offset then
     *  became an anchor catapult. */
    public void capCrushPlastic() {
        for (SoftNode node : this.nodes) {
            double limit = node.plasticLimit;
            if (!(limit > 0.0) || limit == Double.MAX_VALUE) {
                continue;
            }
            double x = node.plasticX;
            double y = node.plasticY;
            double z = node.plasticZ;
            double d2 = x * x + y * y + z * z;
            double limit2 = limit * limit;
            if (d2 <= limit2 || d2 <= 1.0e-18) {
                continue;
            }
            double scale = limit / Math.sqrt(d2);
            node.plasticX = x * scale;
            node.plasticY = y * scale;
            node.plasticZ = z * scale;
        }
    }

    /**
     * Legacy hook.  Anchor spring travel is elastic rigid-follow lag, not
     * permanent crush.  Baking it froze metres of target lag into plastic and
     * the next anchor tick catapulted the node (the 2630 m/s log).  Beam
     * plastic and wall dent settlement already own the permanent shape.
     */
    public void bakeAnchoredOffsets(double factor) {
        // Intentionally empty.
    }

    /**
     * One cheap smoothing pass over the authored front crush nodes.  A fold
     * event writes both endpoints directly; without relaxation, neighbouring
     * beams can leave one node behind and the seam reads as a knife cut.
     * Only the outer front layer is relaxed, so the chassis and collision
     * boxes keep their exact contact position.
     */
    private void relaxFoldSeams() {
        // Seam smoothing is part of the crash window.  Running it forever
        // after panelFrontDepth crossed 0.02 kept diffusing plastic, changing
        // the saved state hash and making the truck slowly soften while parked.
        if (!this.damageUpdateEnabled) {
            return;
        }
        if (this.panelFrontDepth < 0.02 || this.beamIncidence == null) {
            return;
        }
        for (SoftNode node : this.nodes) {
            if (!"front".equals(node.group0)) {
                continue;
            }
            java.util.List<SoftBeam> incident = this.beamIncidence.get(node.index);
            if (incident == null || incident.size() < 2) {
                continue;
            }
            double ax = 0.0, ay = 0.0, az = 0.0;
            int count = 0;
            for (SoftBeam beam : incident) {
                int other = beam.a == node.index ? beam.b : beam.a;
                if (other < 0 || other >= this.nodes.size()) {
                    continue;
                }
                SoftNode n = this.nodes.get(other);
                ax += n.plasticX;
                ay += n.plasticY;
                az += n.plasticZ;
                count++;
            }
            if (count == 0) {
                continue;
            }
            ax /= count;
            ay /= count;
            az /= count;
            double blend = 0.10;
            node.plasticX += (ax - node.plasticX) * blend;
            node.plasticY += (ay - node.plasticY) * blend;
            node.plasticZ += (az - node.plasticZ) * blend;
        }
    }

    /**
     * Edge-edge / triangle-pair pass.  Point-triangle catches a vertex inside
     * a face, but two shell panels can cross edge-to-edge with no vertex in
     * the band.  This pass closes that hole for the self-collision test body.
     */
    /**
     * Triangle AABBs, refreshed once per substep.  Both the node-vs-triangle
     * pass and the pair pass use them as a cheap superset reject; the
     * authoritative tests below still read live positions.
     */
    private void cacheTriangleBoxes(SoftNode[] array) {
        int count = this.triangles.size();
        if (this.pairBoxes == null || this.pairBoxes.length < count * 6) {
            this.pairBoxes = new double[count * 6];
        }
        double slack = CONTACT_THICKNESS + 0.10;
        for (int i = 0; i < count; i++) {
            SoftTriangle t = this.triangles.get(i);
            SoftNode a0 = array[t.a];
            SoftNode a1 = array[t.b];
            SoftNode a2 = array[t.c];
            double[] box = this.pairBoxes;
            box[i * 6] = Math.min(a0.position.x, Math.min(a1.position.x, a2.position.x)) - slack;
            box[i * 6 + 1] = Math.min(a0.position.y, Math.min(a1.position.y, a2.position.y)) - slack;
            box[i * 6 + 2] = Math.min(a0.position.z, Math.min(a1.position.z, a2.position.z)) - slack;
            box[i * 6 + 3] = Math.max(a0.position.x, Math.max(a1.position.x, a2.position.x)) + slack;
            box[i * 6 + 4] = Math.max(a0.position.y, Math.max(a1.position.y, a2.position.y)) + slack;
            box[i * 6 + 5] = Math.max(a0.position.z, Math.max(a1.position.z, a2.position.z)) + slack;
        }
        buildTriangleGrid(count);
    }

    private void buildTriangleGrid(int count) {
        // Guard against a diverged node.  One coordinate at 1e9 turns the cell
        // ranges into billions of probes, the entry count overflows, and the
        // allocation kills the game with an OutOfMemoryError instead of a
        // recoverable glitch.  Anything that far out is debris flying away, so
        // the self-collision surface is simply skipped this substep.
        for (int i = 0; i < count; i++) {
            double dx = Math.abs(this.pairBoxes[i * 6 + 3] - this.pairBoxes[i * 6]);
            double dy = Math.abs(this.pairBoxes[i * 6 + 4] - this.pairBoxes[i * 6 + 1]);
            double dz = Math.abs(this.pairBoxes[i * 6 + 5] - this.pairBoxes[i * 6 + 2]);
            if (!Double.isFinite(dx) || !Double.isFinite(dy) || !Double.isFinite(dz)
                    || dx > 64.0 || dy > 64.0 || dz > 64.0) {
                return;
            }
        }
        int slots = this.triCellKey.length;
        java.util.Arrays.fill(this.triCellKey, Integer.MIN_VALUE);
        int[] counts = new int[slots];
        int entries = 0;
        for (int i = 0; i < count; i++) {
            int[] r = triCellRange(this.pairBoxes, i);
            entries += (r[1] - r[0] + 1) * (r[3] - r[2] + 1) * (r[5] - r[4] + 1);
            if (entries > 8_000_000) {
                // Same guard, second line of defence: never allocate on a
                // runaway count.
                return;
            }
            for (int cx = r[0]; cx <= r[1]; cx++) {
                for (int cy = r[2]; cy <= r[3]; cy++) {
                    for (int cz = r[4]; cz <= r[5]; cz++) {
                        counts[triHash(triKey(cx, cy, cz))]++;
                    }
                }
            }
        }
        if (this.triCellItems.length < entries) {
            this.triCellItems = new int[Math.max(16, entries)];
        }
        this.triCellStart[0] = 0;
        for (int i = 0; i < slots; i++) {
            this.triCellStart[i + 1] = this.triCellStart[i] + counts[i];
        }
        int[] cursor = java.util.Arrays.copyOf(this.triCellStart, slots);
        for (int i = 0; i < count; i++) {
            int[] r = triCellRange(this.pairBoxes, i);
            for (int cx = r[0]; cx <= r[1]; cx++) {
                for (int cy = r[2]; cy <= r[3]; cy++) {
                    for (int cz = r[4]; cz <= r[5]; cz++) {
                        int c = triKey(cx, cy, cz);
                        int h = triHash(c);
                        this.triCellKey[h] = c;
                        this.triCellItems[cursor[h]++] = i;
                    }
                }
            }
        }
    }

    private static int[] triCellRange(double[] box, int i) {
        return new int[] {
                (int) Math.floor(box[i * 6]), (int) Math.floor(box[i * 6 + 3]),
                (int) Math.floor(box[i * 6 + 1]), (int) Math.floor(box[i * 6 + 4]),
                (int) Math.floor(box[i * 6 + 2]), (int) Math.floor(box[i * 6 + 5])};
    }

    private static int triKey(int cx, int cy, int cz) {
        return ((cx & 1023) << 20) | ((cy & 1023) << 10) | (cz & 1023);
    }

    private static int triHash(int cell) {
        int h = cell * 0x9E3779B9;
        return (h ^ (h >>> 16)) & 2047;
    }
    private void resolveTrianglePairs(SoftNode[] array) {
        Vec3 c1 = new Vec3();
        Vec3 c2 = new Vec3();
        int triangleCount = this.triangles.size();
        // Six doubles per triangle captured once per pass: the prefilter uses
        // these instead of six live min/max per pair.
        if (this.pairBoxes == null || this.pairBoxes.length < triangleCount * 6) {
            this.pairBoxes = new double[triangleCount * 6];
        }
        double[] box = this.pairBoxes;
        double slack = CONTACT_THICKNESS + 0.10;
        for (int i = 0; i < triangleCount; i++) {
            SoftTriangle t = this.triangles.get(i);
            SoftNode a0 = array[t.a];
            SoftNode a1 = array[t.b];
            SoftNode a2 = array[t.c];
            box[i * 6] = Math.min(a0.position.x, Math.min(a1.position.x, a2.position.x)) - slack;
            box[i * 6 + 1] = Math.min(a0.position.y, Math.min(a1.position.y, a2.position.y)) - slack;
            box[i * 6 + 2] = Math.min(a0.position.z, Math.min(a1.position.z, a2.position.z)) - slack;
            box[i * 6 + 3] = Math.max(a0.position.x, Math.max(a1.position.x, a2.position.x)) + slack;
            box[i * 6 + 4] = Math.max(a0.position.y, Math.max(a1.position.y, a2.position.y)) + slack;
            box[i * 6 + 5] = Math.max(a0.position.z, Math.max(a1.position.z, a2.position.z)) + slack;
        }
        // Reused every pair: allocating two int[3] inside the double loop
        // cost more than the distance test itself.
        int[] ea = new int[3];
        int[] eb = new int[3];
        int n = this.triangles.size();
        for (int i = 0; i < n; i++) {
            SoftTriangle ta = this.triangles.get(i);
            if (ta.broken || !ta.collision || ta.degenerate() || ta.sleeping) {
                continue;
            }
            String ga = ta.group(array);
            for (int j = i + 1; j < n; j++) {
                SoftTriangle tb = this.triangles.get(j);
                if (tb.broken || !tb.collision || tb.degenerate() || tb.sleeping) {
                    continue;
                }
                // Cheap prefilter with boxes captured at the start of the pass.
                // The authoritative test further down still uses live positions;
                // this one is a superset (half a metre of slack) so it can only
                // skip pairs that could not possibly touch during this pass.
                // Without it every pair paid two string compares and sameVertex
                // before anything rejected it: 107k pairs per pass.
                if (box[i * 6] > box[j * 6 + 3] || box[j * 6] > box[i * 6 + 3]
                        || box[i * 6 + 1] > box[j * 6 + 4] || box[j * 6 + 1] > box[i * 6 + 4]
                        || box[i * 6 + 2] > box[j * 6 + 5] || box[j * 6 + 2] > box[i * 6 + 5]) {
                    continue;
                }
                if (ga.equals(tb.group(array))) {
                    continue;
                }
                if (sameVertex(ta, tb)) {
                    continue;
                }
                SoftNode a0 = array[ta.a];
                SoftNode a1 = array[ta.b];
                SoftNode a2 = array[ta.c];
                SoftNode b0 = array[tb.a];
                SoftNode b1 = array[tb.b];
                SoftNode b2 = array[tb.c];
                // Box reject.  The contact threshold is CONTACT_THICKNESS,
                // so two triangles whose boxes are further apart than that
                // can never produce a hit; without this every one of the
                // ~107k pairs paid for nine segment-segment distances.
                // The boxes are read from the live positions, so a push-out
                // applied earlier in the same pass is already accounted for.
                double ax0 = Math.min(a0.position.x, Math.min(a1.position.x, a2.position.x)) - CONTACT_THICKNESS;
                double ay0 = Math.min(a0.position.y, Math.min(a1.position.y, a2.position.y)) - CONTACT_THICKNESS;
                double az0 = Math.min(a0.position.z, Math.min(a1.position.z, a2.position.z)) - CONTACT_THICKNESS;
                double ax1 = Math.max(a0.position.x, Math.max(a1.position.x, a2.position.x)) + CONTACT_THICKNESS;
                double ay1 = Math.max(a0.position.y, Math.max(a1.position.y, a2.position.y)) + CONTACT_THICKNESS;
                double az1 = Math.max(a0.position.z, Math.max(a1.position.z, a2.position.z)) + CONTACT_THICKNESS;
                double bx0 = Math.min(b0.position.x, Math.min(b1.position.x, b2.position.x));
                double by0 = Math.min(b0.position.y, Math.min(b1.position.y, b2.position.y));
                double bz0 = Math.min(b0.position.z, Math.min(b1.position.z, b2.position.z));
                double bx1 = Math.max(b0.position.x, Math.max(b1.position.x, b2.position.x));
                double by1 = Math.max(b0.position.y, Math.max(b1.position.y, b2.position.y));
                double bz1 = Math.max(b0.position.z, Math.max(b1.position.z, b2.position.z));
                if (ax1 < bx0 || bx1 < ax0 || ay1 < by0 || by1 < ay0
                        || az1 < bz0 || bz1 < az0) {
                    continue;
                }
                ea[0] = ta.a; ea[1] = ta.b; ea[2] = ta.c;
                eb[0] = tb.a; eb[1] = tb.b; eb[2] = tb.c;
                double best = CONTACT_THICKNESS;
                double bnx = 0.0, bny = 0.0, bnz = 0.0;
                boolean found = false;
                for (int p = 0; p < 3; p++) {
                    int p0 = ea[p];
                    int p1 = ea[(p + 1) % 3];
                    for (int q = 0; q < 3; q++) {
                        int q0 = eb[q];
                        int q1 = eb[(q + 1) % 3];
                        double d = TriangleCollision.segmentSegment(
                                array[p0].position.x, array[p0].position.y, array[p0].position.z,
                                array[p1].position.x, array[p1].position.y, array[p1].position.z,
                                array[q0].position.x, array[q0].position.y, array[q0].position.z,
                                array[q1].position.x, array[q1].position.y, array[q1].position.z,
                                c1, c2);
                        if (d < best) {
                            best = d;
                            double nx = c1.x - c2.x;
                            double ny = c1.y - c2.y;
                            double nz = c1.z - c2.z;
                            double len = Math.sqrt(nx * nx + ny * ny + nz * nz);
                            if (len < 1.0e-9) {
                                nx = ta.nx; ny = ta.ny; nz = ta.nz;
                            } else {
                                nx /= len; ny /= len; nz /= len;
                            }
                            bnx = nx; bny = ny; bnz = nz;
                            found = true;
                        }
                    }
                }
                if (!found) {
                    continue;
                }
                double depth = CONTACT_THICKNESS - best;
                double wA = a0.inverseMass + a1.inverseMass + a2.inverseMass;
                double wB = b0.inverseMass + b1.inverseMass + b2.inverseMass;
                double total = wA + wB;
                if (total < 1.0e-9) {
                    continue;
                }
                boolean hasA = wA > 1.0e-9;
                boolean hasB = wB > 1.0e-9;
                double pa = hasA ? depth * (wA / total) : 0.0;
                double pb = hasB ? depth * (wB / total) : 0.0;
                if (hasA) {
                    a0.position.x += bnx * pa * (a0.inverseMass / wA);
                    a0.position.y += bny * pa * (a0.inverseMass / wA);
                    a0.position.z += bnz * pa * (a0.inverseMass / wA);
                    a1.position.x += bnx * pa * (a1.inverseMass / wA);
                    a1.position.y += bny * pa * (a1.inverseMass / wA);
                    a1.position.z += bnz * pa * (a1.inverseMass / wA);
                    a2.position.x += bnx * pa * (a2.inverseMass / wA);
                    a2.position.y += bny * pa * (a2.inverseMass / wA);
                    a2.position.z += bnz * pa * (a2.inverseMass / wA);
                }
                if (hasB) {
                    b0.position.x -= bnx * pb * (b0.inverseMass / wB);
                    b0.position.y -= bny * pb * (b0.inverseMass / wB);
                    b0.position.z -= bnz * pb * (b0.inverseMass / wB);
                    b1.position.x -= bnx * pb * (b1.inverseMass / wB);
                    b1.position.y -= bny * pb * (b1.inverseMass / wB);
                    b1.position.z -= bnz * pb * (b1.inverseMass / wB);
                    b2.position.x -= bnx * pb * (b2.inverseMass / wB);
                    b2.position.y -= bny * pb * (b2.inverseMass / wB);
                    b2.position.z -= bnz * pb * (b2.inverseMass / wB);
                }
                // The triangle pair moved.  Later pairs in the same pass must
                // see the new centroid/normal, not the stale one.
                ta.updateGeometry(array);
                tb.updateGeometry(array);
                double vA = hasA
                        ? (a0.velocity.x + a1.velocity.x + a2.velocity.x) / 3.0 : 0.0;
                double vAy = hasA
                        ? (a0.velocity.y + a1.velocity.y + a2.velocity.y) / 3.0 : 0.0;
                double vAz = hasA
                        ? (a0.velocity.z + a1.velocity.z + a2.velocity.z) / 3.0 : 0.0;
                double vB = hasB
                        ? (b0.velocity.x + b1.velocity.x + b2.velocity.x) / 3.0 : 0.0;
                double vBy = hasB
                        ? (b0.velocity.y + b1.velocity.y + b2.velocity.y) / 3.0 : 0.0;
                double vBz = hasB
                        ? (b0.velocity.z + b1.velocity.z + b2.velocity.z) / 3.0 : 0.0;
                double vn = (vA - vB) * bnx + (vAy - vBy) * bny + (vAz - vBz) * bnz;
                if (vn < 0.0) {
                    // The contact velocity is the average of the three
                    // vertices.  Applying the same delta to every vertex and
                    // weighting it by wA/wB changes each triangle by three
                    // times the intended amount, so the pair invented
                    // momentum.  Use the average inverse mass and distribute
                    // the equal-and-opposite impulse by vertex inverse mass.
                    double wAEff = hasA ? 1.0 / 3.0 : 0.0;
                    double wBEff = hasB ? 1.0 / 3.0 : 0.0;
                    double totalEff = wAEff + wBEff;
                    if (totalEff > 1.0e-9) {
                        double jImp = -vn / totalEff;
                        if (hasA) {
                            double a0i = jImp * (a0.inverseMass * a0.inverseMass / wA);
                            double a1i = jImp * (a1.inverseMass * a1.inverseMass / wA);
                            double a2i = jImp * (a2.inverseMass * a2.inverseMass / wA);
                            a0.velocity.x += bnx * a0i; a0.velocity.y += bny * a0i; a0.velocity.z += bnz * a0i;
                            a1.velocity.x += bnx * a1i; a1.velocity.y += bny * a1i; a1.velocity.z += bnz * a1i;
                            a2.velocity.x += bnx * a2i; a2.velocity.y += bny * a2i; a2.velocity.z += bnz * a2i;
                        }
                        if (hasB) {
                            double b0i = jImp * (b0.inverseMass * b0.inverseMass / wB);
                            double b1i = jImp * (b1.inverseMass * b1.inverseMass / wB);
                            double b2i = jImp * (b2.inverseMass * b2.inverseMass / wB);
                            b0.velocity.x -= bnx * b0i; b0.velocity.y -= bny * b0i; b0.velocity.z -= bnz * b0i;
                            b1.velocity.x -= bnx * b1i; b1.velocity.y -= bny * b1i; b1.velocity.z -= bnz * b1i;
                            b2.velocity.x -= bnx * b2i; b2.velocity.y -= bny * b2i; b2.velocity.z -= bnz * b2i;
                        }
                    }
                }
                lastTriangleContacts++;
                // One edge contact per triangle pair is enough; all three
                // edges of the same pair would push the same nodes again.
                break;
            }
        }
    }

    private static boolean sameVertex(SoftTriangle a, SoftTriangle b) {
        return a.a == b.a || a.a == b.b || a.a == b.c
                || a.b == b.a || a.b == b.b || a.b == b.c
                || a.c == b.a || a.c == b.b || a.c == b.c;
    }

    /** Resolve gaps in the triangle mesh with actual swept node radii.
     * Called once per BC pair only if neither panel pass generated an impulse. */
    private static final class SweepPoint {
        SoftNode node,peer;
        double time,x,y,z;
    }
    private SweepPoint[] sweepPoints=new SweepPoint[0];

    double sweepForeignNodes(SoftBodyWorld other, BcVehicle va, BcVehicle vb) {
        double ux=va.vx-vb.vx, uy=va.vy-vb.vy, uz=va.vz-vb.vz;
        double relative=Math.sqrt(ux*ux+uy*uy+uz*uz);
        if (relative<1e-4) return 1;
        if(sweepPoints.length<nodes.size()) {
            sweepPoints=new SweepPoint[nodes.size()];
            for(int i=0;i<sweepPoints.length;i++) sweepPoints[i]=new SweepPoint();
        }
        double earliest=1;
        int found=0;
        boolean[] da=detachedMask(), db=other.detachedMask();
        SoftNode[] peers=other.nodeArray();
        double minX=Double.POSITIVE_INFINITY,minY=minX,minZ=minX;
        double maxX=-minX,maxY=maxX,maxZ=maxX;
        for (SoftNode b:peers) {
            if (db!=null && db[b.index]) continue;
            minX=Math.min(minX,Math.min(b.previous.x,b.position.x)-b.radius);
            minY=Math.min(minY,Math.min(b.previous.y,b.position.y)-b.radius);
            minZ=Math.min(minZ,Math.min(b.previous.z,b.position.z)-b.radius);
            maxX=Math.max(maxX,Math.max(b.previous.x,b.position.x)+b.radius);
            maxY=Math.max(maxY,Math.max(b.previous.y,b.position.y)+b.radius);
            maxZ=Math.max(maxZ,Math.max(b.previous.z,b.position.z)+b.radius);
        }
        for (SoftNode a:nodeArray()) {
            if ((da!=null && da[a.index]) || !a.externalCollisionEnabled()) continue;
            if (Math.max(a.previous.x,a.position.x)+a.radius<minX || Math.min(a.previous.x,a.position.x)-a.radius>maxX
                    || Math.max(a.previous.y,a.position.y)+a.radius<minY || Math.min(a.previous.y,a.position.y)-a.radius>maxY
                    || Math.max(a.previous.z,a.position.z)+a.radius<minZ || Math.min(a.previous.z,a.position.z)-a.radius>maxZ) continue;
            double first=2,nx=0,ny=0,nz=0;
            SoftNode target=null;
            for (SoftNode b:peers) {
                if ((db!=null && db[b.index]) || !b.externalCollisionEnabled()) continue;
                double x=a.previous.x-b.previous.x,y=a.previous.y-b.previous.y,z=a.previous.z-b.previous.z;
                double dx=a.position.x-b.position.x-x,dy=a.position.y-b.position.y-y,dz=a.position.z-b.position.z-z;
                double r=a.radius+b.radius;
                double c=x*x+y*y+z*z-r*r, dot=x*dx+y*dy+z*dz, len=dx*dx+dy*dy+dz*dz;
                if (c>0 && (dot>=0 || len<1e-12 || dot*dot<len*c)) continue;
                double t=c<=0 ? 0 : c/(-dot+Math.sqrt(dot*dot-len*c));
                if (t>1 || t>=first) continue;
                x+=t*dx; y+=t*dy; z+=t*dz;
                double norm=Math.sqrt(x*x+y*y+z*z);
                if (norm<1e-8 || ux*x+uy*y+uz*z>=0) continue;
                first=t; target=b; nx=x/norm; ny=y/norm; nz=z/norm;
            }
            if (target==null) continue;
            SweepPoint p=sweepPoints[found++];
            p.peer=target; p.time=first; p.x=nx; p.y=ny; p.z=nz; p.node=a;
            earliest=Math.min(earliest,first);
        }
        // Contacts further behind the first struck skin belong to a later
        // compression phase. Do not hit the engine or rear wheels in advance.
        double window=.12/(BcDrive.TICK*relative);
        for(int i=0;i<found;i++) {
            SweepPoint p=sweepPoints[i];
            if(p.time>earliest+window) continue;
            SoftNode a=p.node,b=p.peer;
            double first=p.time,nx=p.x,ny=p.y,nz=p.z;
            double closing=-((ux+a.velocity.x-b.velocity.x)*nx+(uy+a.velocity.y-b.velocity.y)*ny
                    +(uz+a.velocity.z-b.velocity.z)*nz);
            double inv=a.inverseMass+b.inverseMass;
            if (closing<=0 || inv<=0) continue;
            double j=closing/inv;
            a.velocity.x+=nx*j*a.inverseMass; a.velocity.y+=ny*j*a.inverseMass; a.velocity.z+=nz*j*a.inverseMass;
            b.velocity.x-=nx*j*b.inverseMass; b.velocity.y-=ny*j*b.inverseMass; b.velocity.z-=nz*j*b.inverseMass;
            double x=a.previous.x+first*(a.position.x-a.previous.x)-nx*a.radius;
            double y=a.previous.y+first*(a.position.y-a.previous.y)-ny*a.radius;
            double z=a.previous.z+first*(a.position.z-a.previous.z)-nz*a.radius;
            applyForeignImpact(a,nx,ny,nz,closing);
            other.applyForeignImpact(b,-nx,-ny,-nz,closing);
            recordForeignImpulse(x,y,z,nx,ny,nz,j*nx,j*ny,j*nz,closing,a.index);
            other.recordForeignImpulse(x,y,z,-nx,-ny,-nz,-j*nx,-j*ny,-j*nz,closing,b.index);
        }
        return earliest;
    }


    // One reusable swept envelope per shell. Rebuild after each pair since
    // contact projection can move vertices before the next neighbour.
    private final ForeignBounds foreignBounds=new ForeignBounds();
    private final double[] foreignWeights=new double[3];
    private static final class ForeignBounds {
        double x,y,z,X,Y,Z;
        void include(Vec3 p,double r) {
            x=Math.min(x,p.x-r); X=Math.max(X,p.x+r);
            y=Math.min(y,p.y-r); Y=Math.max(Y,p.y+r);
            z=Math.min(z,p.z-r); Z=Math.max(Z,p.z+r);
        }
        boolean misses(SoftNode n) {
            double r=n.radius+Math.max(CONTACT_THICKNESS,.015);
            return Math.min(n.position.x,n.previous.x)-r>X || Math.max(n.position.x,n.previous.x)+r<x
                || Math.min(n.position.z,n.previous.z)-r>Z || Math.max(n.position.z,n.previous.z)+r<z
                || Math.min(n.position.y,n.previous.y)-r>Y || Math.max(n.position.y,n.previous.y)+r<y;
        }
    }
    private ForeignBounds sweptBounds() {
        var b=foreignBounds;
        b.x=b.y=b.z=Double.POSITIVE_INFINITY;
        b.X=b.Y=b.Z=Double.NEGATIVE_INFINITY;
        boolean[] lost=detachedMask();
        for(SoftNode n:nodeArray()) {
            if(lost!=null && lost[n.index]) continue;
            double r=n.radius+Math.max(CONTACT_THICKNESS,.015);
            b.include(n.position,r); b.include(n.previous,r);
        }
        return b;
    }
    public boolean mayTouch(SoftBodyWorld other) {
        var a=sweptBounds(); var b=other.sweptBounds();
        return a.x<=b.X && a.X>=b.x && a.z<=b.Z && a.Z>=b.z && a.y<=b.Y && a.Y>=b.y;
    }

    public int resolveForeign(SoftBodyWorld other) {
        return resolveForeign(other, null, null);
    }

    public int resolveForeign(SoftBodyWorld other, BcVehicle vehicle, BcVehicle peer) {
        if (other == null || other == this) {
            return 0;
        }
        ForeignBounds envelope=other.sweptBounds();
        boolean[] lost=detachedMask(),peerLost=other.detachedMask();
        // The client shell runs with triangleCollision=false.  Its step() then
        // does not refresh triangle normals, so a deformed truck still presents
        // the spawn surface to another Vnodo body.  Refresh the foreign surface
        // before the narrow phase; this is a read-only geometric update.
        if (peer!=null || (!other.triangleCollision && other.airDensity <= 0.0)) {
            other.refreshTriangleGeometry();
        }
        SoftNode[] mine = nodeArray();
        SoftNode[] theirs = other.nodeArray();
        int hits = 0;
        Vec3 closest = new Vec3();
        Vec3 previousClosest = new Vec3();
        Vec3 sweptHit = new Vec3();
        Vec3 edgeA = new Vec3();
        Vec3 edgeB = new Vec3();
        // BC velocities are local to the moving truck. The legacy solver
        // already stores world velocities.
        double ux = (vehicle == null ? 0 : vehicle.vx) - (peer == null ? 0 : peer.vx);
        double uy = (vehicle == null ? 0 : vehicle.vy) - (peer == null ? 0 : peer.vy);
        double uz = (vehicle == null ? 0 : vehicle.vz) - (peer == null ? 0 : peer.vz);
        for (SoftNode node : mine) {
            if (!node.externalCollisionEnabled() || (lost!=null && lost[node.index]) || envelope.misses(node)) {
                continue;
            }
            for (SoftTriangle triangle : other.triangles) {
                if (triangle.broken || !triangle.collision || triangle.degenerate()
                        || (peerLost!=null && (peerLost[triangle.a] || peerLost[triangle.b] || peerLost[triangle.c]))) {
                    continue;
                }
                SoftNode a = theirs[triangle.a];
                SoftNode b = theirs[triangle.b];
                SoftNode c = theirs[triangle.c];
                // Express the segment start in the triangle's current frame.
                double startX = node.previous.x, startY = node.previous.y, startZ = node.previous.z;
                if (peer != null) {
                    startX += (a.position.x-a.previous.x + b.position.x-b.previous.x + c.position.x-c.previous.x)/3;
                    startY += (a.position.y-a.previous.y + b.position.y-b.previous.y + c.position.y-c.previous.y)/3;
                    startZ += (a.position.z-a.previous.z + b.position.z-b.previous.z + c.position.z-c.previous.z)/3;
                }
                // Reject disjoint swept boxes before both closest-point tests.
                double band=node.radius+Math.max(CONTACT_THICKNESS,0.015);
                if (Math.max(startX,node.position.x)+band<Math.min(a.position.x,Math.min(b.position.x,c.position.x))
                     || Math.min(startX,node.position.x)-band>Math.max(a.position.x,Math.max(b.position.x,c.position.x))
                     || Math.max(startZ,node.position.z)+band<Math.min(a.position.z,Math.min(b.position.z,c.position.z))
                     || Math.min(startZ,node.position.z)-band>Math.max(a.position.z,Math.max(b.position.z,c.position.z))
                     || Math.max(startY,node.position.y)+band<Math.min(a.position.y,Math.min(b.position.y,c.position.y))
                     || Math.min(startY,node.position.y)-band>Math.max(a.position.y,Math.max(b.position.y,c.position.y))) continue;
                double signed = TriangleCollision.signedDistance(
                        node.position.x, node.position.y, node.position.z,
                        a.position.x, a.position.y, a.position.z,
                        b.position.x, b.position.y, b.position.z,
                        c.position.x, c.position.y, c.position.z,
                        triangle.nx, triangle.ny, triangle.nz, closest);
                double d = Math.sqrt((node.position.x - closest.x) * (node.position.x - closest.x)
                        + (node.position.y - closest.y) * (node.position.y - closest.y)
                        + (node.position.z - closest.z) * (node.position.z - closest.z));
                double frontBand = node.radius + CONTACT_THICKNESS;
                double backBand = node.radius + 0.015;
                // This is a real point-to-triangle distance gate.  The old
                // implementation compared only the plane projection; a point
                // two metres outside the triangle edge could report a four
                // millimetre "contact" because its shadow touched the plane.
                double previousSigned = TriangleCollision.signedDistance(
                        startX, startY, startZ,
                        a.position.x, a.position.y, a.position.z,
                        b.position.x, b.position.y, b.position.z,
                        c.position.x, c.position.y, c.position.z,
                        triangle.nx, triangle.ny, triangle.nz, previousClosest);
                boolean crossed = previousSigned > 0.0 && signed < 0.0;
                double moveX = 0.0;
                double moveY = 0.0;
                double moveZ = 0.0;
                double nx = triangle.nx;
                double ny = triangle.ny;
                double nz = triangle.nz;
                boolean contact = false;
                boolean frontSide = true;
                boolean directPosition = false;
                if (crossed) {
                    // CCD: the node can move 2.8 m per client tick at 100
                    // km/h, so the end-of-step point can be one metre behind
                    // the opposite shell.  Sweep the path through the triangle
                    // face first, then through its edges if the face sweep
                    // misses a near-edge crossing.
                    double t = TriangleCollision.sweepPointTriangle(
                            startX, startY, startZ,
                            node.position.x, node.position.y, node.position.z,
                            a.position.x, a.position.y, a.position.z,
                            b.position.x, b.position.y, b.position.z,
                            c.position.x, c.position.y, c.position.z, sweptHit);
                    if (Double.isFinite(t)) {
                        double targetX = sweptHit.x + triangle.nx * frontBand;
                        double targetY = sweptHit.y + triangle.ny * frontBand;
                        double targetZ = sweptHit.z + triangle.nz * frontBand;
                        moveX = targetX - node.position.x;
                        moveY = targetY - node.position.y;
                        moveZ = targetZ - node.position.z;
                        contact = true;
                    } else {
                        // Edge sweep: closest approach between the node path
                        // and the three triangle edges.
                        double bestEdge = Double.POSITIVE_INFINITY;
                        for (int e=0;e<3;e++) {
                            Vec3 p=e==0?a.position:e==1?b.position:c.position;
                            Vec3 q=e==0?b.position:e==1?c.position:a.position;
                            double dist=TriangleCollision.segmentSegment(startX,startY,startZ,
                                    node.position.x,node.position.y,node.position.z,
                                    p.x,p.y,p.z,q.x,q.y,q.z,edgeA,edgeB);
                            if(dist<bestEdge) {
                                bestEdge=dist;
                                sweptHit.set(edgeB);
                            }
                        }
                        if(bestEdge<=frontBand) {
                            moveX=sweptHit.x+triangle.nx*frontBand-node.position.x;
                            moveY=sweptHit.y+triangle.ny*frontBand-node.position.y;
                            moveZ=sweptHit.z+triangle.nz*frontBand-node.position.z;
                            contact=true;
                        }
                    }
                    if (contact) {
                        // A swept contact is a front-face contact; do not use
                        // the thin back band, which would keep the node on the
                        // wrong side of a panel it already crossed.
                        closest.set(sweptHit);
                        frontSide = true;
                        directPosition = true;
                    }
                } else if (signed >= 0.0 && d <= frontBand) {
                    if (d > 1.0e-9) {
                        nx = (node.position.x - closest.x) / d;
                        ny = (node.position.y - closest.y) / d;
                        nz = (node.position.z - closest.z) / d;
                    }
                    double depth = frontBand - d;
                    moveX = nx * depth;
                    moveY = ny * depth;
                    moveZ = nz * depth;
                    contact = true;
                } else if (signed < 0.0 && signed > -backBand && d <= backBand) {
                    // Anti-clip: keep a node that only just crossed the face on
                    // the same side instead of flipping it through the panel.
                    double depth = -backBand - signed;
                    moveX = triangle.nx * depth;
                    moveY = triangle.ny * depth;
                    moveZ = triangle.nz * depth;
                    frontSide = false;
                    contact = true;
                } else {
                    continue;
                }
                if (!contact) continue;
                double wNode = node.inverseMass;
                // J M^-1 J^T at the material point. Use the same shape
                // functions for velocity, correction, normal and friction.
                TriangleCollision.barycentric(closest.x,closest.y,closest.z,
                        a.position.x,a.position.y,a.position.z,b.position.x,b.position.y,b.position.z,
                        c.position.x,c.position.y,c.position.z,foreignWeights);
                double wa=Math.max(0,foreignWeights[0]),wb=Math.max(0,foreignWeights[1]),wc=Math.max(0,foreignWeights[2]);
                double sum=wa+wb+wc;
                wa/=sum; wb/=sum; wc/=sum;
                double ma=wa*a.inverseMass,mb=wb*b.inverseMass,mc=wc*c.inverseMass;
                double wTri=wa*ma+wb*mb+wc*mc;
                double total = wNode + wTri;
                if (total < 1.0e-9) {
                    continue;
                }
                // Position correction is mass-weighted for ordinary contacts.
                // A swept contact is different: the node crossed the shell in
                // one tick, so leaving it mass-weighted in the middle of the
                // panel would still be a deep penetration.  Put that node on
                // the swept surface directly; the velocity impulse below
                // still exchanges equal-and-opposite momentum.
                if (directPosition) {
                    node.position.x += moveX;
                    node.position.y += moveY;
                    node.position.z += moveZ;
                } else {
                    node.position.x += moveX * (wNode / total);
                    node.position.y += moveY * (wNode / total);
                    node.position.z += moveZ * (wNode / total);
                }
                if (!directPosition && wTri > 1.0e-9) {
                    double shareA = ma / total;
                    double shareB = mb / total;
                    double shareC = mc / total;
                    a.position.x -= moveX * shareA;
                    a.position.y -= moveY * shareA;
                    a.position.z -= moveZ * shareA;
                    b.position.x -= moveX * shareB;
                    b.position.y -= moveY * shareB;
                    b.position.z -= moveZ * shareB;
                    c.position.x -= moveX * shareC;
                    c.position.y -= moveY * shareC;
                    c.position.z -= moveZ * shareC;
                }
                // The triangle just moved.  Refresh its plane before the next
                // node in this pass.
                if(!directPosition) {
                    envelope.include(a.position,0); envelope.include(b.position,0); envelope.include(c.position,0);
                    triangle.updateGeometry(theirs);
                }
                double triVx = wa*a.velocity.x+wb*b.velocity.x+wc*c.velocity.x - ux;
                double triVy = wa*a.velocity.y+wb*b.velocity.y+wc*c.velocity.y - uy;
                double triVz = wa*a.velocity.z+wb*b.velocity.z+wc*c.velocity.z - uz;
                double vn = (node.velocity.x - triVx) * nx
                        + (node.velocity.y - triVy) * ny
                        + (node.velocity.z - triVz) * nz;
                double closing = frontSide ? -vn : vn;
                double impulseSign = frontSide ? 1.0 : -1.0;
                if (closing > 0.0) {
                    double j = closing / total;
                    node.velocity.x += nx * j * wNode * impulseSign;
                    node.velocity.y += ny * j * wNode * impulseSign;
                    node.velocity.z += nz * j * wNode * impulseSign;
                    if (wTri > 1.0e-9) {
                        double shareA = j * ma;
                        double shareB = j * mb;
                        double shareC = j * mc;
                        a.velocity.x -= nx * shareA * impulseSign;
                        a.velocity.y -= ny * shareA * impulseSign;
                        a.velocity.z -= nz * shareA * impulseSign;
                        b.velocity.x -= nx * shareB * impulseSign;
                        b.velocity.y -= ny * shareB * impulseSign;
                        b.velocity.z -= nz * shareB * impulseSign;
                        c.velocity.x -= nx * shareC * impulseSign;
                        c.velocity.y -= ny * shareC * impulseSign;
                        c.velocity.z -= nz * shareC * impulseSign;
                    }
                    // Record both sides of the contact.  The scalar j is the
                    // total normal impulse; both bodies receive equal and
                    // opposite vectors.  The front-side direction is +n on
                    // the node and -n on the triangle; the back-side contact
                    // is the reverse.
                    double impulseX = nx * j * impulseSign;
                    double impulseY = ny * j * impulseSign;
                    double impulseZ = nz * j * impulseSign;
                    this.recordForeignImpulse(
                            closest.x, closest.y, closest.z,
                            nx, ny, nz, impulseX, impulseY, impulseZ, closing, node.index);
                    other.recordForeignImpulse(
                            closest.x, closest.y, closest.z,
                            -nx, -ny, -nz, -impulseX, -impulseY, -impulseZ, closing, a.index);
                    if (closing > 1.0) {
                        // The other shell must yield where it was struck too.
                        // Recording only "this" side made the second truck a
                        // rigid pusher with no permanent dent.
                        if(wa>0) other.applyForeignImpact(a, -nx*impulseSign, -ny*impulseSign, -nz*impulseSign, closing*Math.sqrt(wa));
                        if(wb>0) other.applyForeignImpact(b, -nx*impulseSign, -ny*impulseSign, -nz*impulseSign, closing*Math.sqrt(wb));
                        if(wc>0) other.applyForeignImpact(c, -nx*impulseSign, -ny*impulseSign, -nz*impulseSign, closing*Math.sqrt(wc));
                    }
                    if (closing > 1.0) {
                        applyForeignImpact(node, nx*impulseSign, ny*impulseSign, nz*impulseSign, closing);
                    }
                    // Coulomb friction in the contact plane.  The normal
                    // impulse alone let two shells slide through each other
                    // like ice; |Ft| <= mu*Fn is the physical bound.
                    double rvx = node.velocity.x - triVx;
                    double rvy = node.velocity.y - triVy;
                    double rvz = node.velocity.z - triVz;
                    double vnAfter = rvx * nx + rvy * ny + rvz * nz;
                    double tx = rvx - nx * vnAfter;
                    double ty = rvy - ny * vnAfter;
                    double tz = rvz - nz * vnAfter;
                    double tangentSpeed = Math.sqrt(tx * tx + ty * ty + tz * tz);
                    if (tangentSpeed > 1.0e-9) {
                        double inv = 1.0 / tangentSpeed;
                        double jt = Math.min(0.35 * j, tangentSpeed / total);
                        node.velocity.x -= tx * inv * jt * wNode;
                        node.velocity.y -= ty * inv * jt * wNode;
                        node.velocity.z -= tz * inv * jt * wNode;
                        if (wTri > 1.0e-9) {
                            double fA = jt * ma;
                            double fB = jt * mb;
                            double fC = jt * mc;
                            a.velocity.x += tx * inv * fA;
                            a.velocity.y += ty * inv * fA;
                            a.velocity.z += tz * inv * fA;
                            b.velocity.x += tx * inv * fB;
                            b.velocity.y += ty * inv * fB;
                            b.velocity.z += tz * inv * fB;
                            c.velocity.x += tx * inv * fC;
                            c.velocity.y += ty * inv * fC;
                            c.velocity.z += tz * inv * fC;
                        }
                    }
                }
                hits++;
            }
        }
        return hits;
    }

    private void resolveStaticMeshes(SoftNode node) {
        for (StaticMesh mesh : staticMeshes) {
            if (mesh.resolve(node, CONTACT_THICKNESS)) {
                lastContacts++;
                applyTangentialFriction(node, Math.min(node.friction, groundFriction));
            }
        }
    }

    /**
     * Experiment "shell drives itself": four wheels with their own spin state.
     *
     * <p>Mapping in {@link #shellDriveWheel}: 0..3 = tyre ring of that wheel,
     * 4..7 = hub of that wheel.  Per wheel, per substep: contact = ring nodes
     * within 0.12 m of the ground; normal load = total weight / 4 (static, no
     * load transfer yet); slip ratio kappa = (omega*r - v_long)/max(1,|v_long|)
     * gives the longitudinal force, slip angle gives the lateral force (front
     * wheels only), both capped by mu*N inside one friction circle.  Torque
     * = throttle*driveTorque - Fx*r - brakeTorque*sign(omega) integrates each
     * wheel's omega.  The force is applied at the contact patch, so the tyre
     * ring, the hub beams and the chassis all see the same load path.</p>
     */
    /**
     * When the implicit (mass-scaled) integrator is on, an external force on a
     * node is divided by m + h^2*sum(k), not by its real mass.  On the panel
     * lattice that effective mass is 20-40x the node's own mass, so a 6 kN tyre
     * force produced 1 m/s after six seconds.  An external drive force has to be
     * pre-scaled by that same factor to mean what it says.
     */
    private double shellForceScale(SoftNode node, double h) {
        if (!IMPLICIT || this.stiffnessSum == null
                || node.index >= this.stiffnessSum.length) {
            return 1.0;
        }
        double mEff = node.mass + h * h * this.stiffnessSum[node.index];
        return mEff / Math.max(1.0e-9, node.mass);
    }

    /**
     * "Shell drives itself" wheel unit: hub + spring-damper suspension + tyre.
     *
     * <p>Per wheel: the hub centre is the mean of the two hub nodes, the mount
     * is a chassis node.  A spring-damper along world Y carries the chassis
     * weight (travel clamped by a bump stop); stiff springs in X/Z keep the hub
     * under its mount (control-arm surrogate).  Normal load = current
     * suspension force, so traction is automatically limited by what the wheel
     * actually carries.  Traction (slip ratio) and lateral force (slip angle)
     * act on the HUB; the tyre ring is only used to detect ground contact.
     * Forces are pre-scaled by the implicit effective-mass ratio, as in
     * {@link #shellForceScale}.</p>
     */
    private void applyShellWheelSuspension(SoftNode[] array, double h) {
        if (this.shellDriveWheel == null || this.shellWheelMount == null) {
            return;
        }
        double radius = Math.max(0.1, this.shellWheelRadius);
        if (!this.shellSuspRestSet) {
            for (int w = 0; w < 4; w++) {
                double hx = 0.0, hy = 0.0, hz = 0.0;
                int hubCount = 0;
                for (SoftNode n : array) {
                    if (n.index < this.shellDriveWheel.length
                            && this.shellDriveWheel[n.index] == 4 + w) {
                        hx += n.position.x;
                        hy += n.position.y;
                        hz += n.position.z;
                        hubCount++;
                    }
                }
                int mountIndex = this.shellWheelMount[w];
                if (hubCount > 0 && mountIndex >= 0 && mountIndex < array.length) {
                    SoftNode mount = array[mountIndex];
                    this.shellSuspRestX[w] = hx / hubCount - mount.position.x;
                    this.shellSuspRestY[w] = hy / hubCount - mount.position.y;
                    this.shellSuspRestZ[w] = hz / hubCount - mount.position.z;
                }
            }
            this.shellSuspRestSet = true;
        }
        for (int w = 0; w < 4; w++) {
            int mountIndex = this.shellWheelMount[w];
            if (mountIndex < 0 || mountIndex >= array.length) {
                continue;
            }
            SoftNode mount = array[mountIndex];
            double hx = 0.0, hy = 0.0, hz = 0.0;
            double vx = 0.0, vy = 0.0, vz = 0.0;
            int hubCount = 0;
            int contactCount = 0;
            for (SoftNode n : array) {
                if (n.index >= this.shellDriveWheel.length) {
                    continue;
                }
                int code = this.shellDriveWheel[n.index];
                if (code == 4 + w) {
                    hx += n.position.x;
                    hy += n.position.y;
                    hz += n.position.z;
                    vx += n.velocity.x;
                    vy += n.velocity.y;
                    vz += n.velocity.z;
                    hubCount++;
                } else if (code == w && n.position.y <= this.groundY + 0.12) {
                    contactCount++;
                }
            }
            this.shellWheelLastContacts[w] = contactCount;
            if (hubCount == 0) {
                this.shellSuspLoad[w] = 0.0;
                continue;
            }
            hx /= hubCount;
            hy /= hubCount;
            hz /= hubCount;
            vx /= hubCount;
            vy /= hubCount;
            vz /= hubCount;
            double ddx = (hx - mount.position.x) - this.shellSuspRestX[w];
            double ddy = (hy - mount.position.y) - this.shellSuspRestY[w];
            double ddz = (hz - mount.position.z) - this.shellSuspRestZ[w];
            double rvx = vx - mount.velocity.x;
            double rvy = vy - mount.velocity.y;
            double rvz = vz - mount.velocity.z;
            // Vertical suspension: spring + damper + bump stop.
            double travel = Math.max(0.0, this.shellSuspTravel);
            double fVert = -this.shellSuspStiffness * ddy - this.shellSuspDamping * rvy;
            if (ddy > travel) {
                fVert -= this.shellSuspBumpStiffness * (ddy - travel);
            } else if (ddy < -travel) {
                fVert += this.shellSuspBumpStiffness * (-travel - ddy);
            }
            fVert = Math.max(-200_000.0, Math.min(200_000.0, fVert));
            double fLong = -this.shellSuspLocStiffness * ddx - this.shellSuspLocDamping * rvx;
            double fLat = -this.shellSuspLocStiffness * ddz - this.shellSuspLocDamping * rvz;
            // ddy > 0 means the hub moved up toward its mount (compression):
            // the spring then pushes the hub DOWN and the mount UP, so the load
            // the wheel carries is -fVert.
            double normalLoad = Math.max(0.0, -fVert);
            this.shellSuspLoad[w] = normalLoad;
            this.shellSuspTravelLast[w] = ddy;
            double hubShare = 1.0 / hubCount;
            for (SoftNode n : array) {
                if (n.index < this.shellDriveWheel.length
                        && this.shellDriveWheel[n.index] == 4 + w) {
                    double s = shellForceScale(n, h) * hubShare;
                    n.addForce(fLong * s, fVert * s, fLat * s);
                }
            }
            mount.addForce(-fLong * shellForceScale(mount, h),
                    -fVert * shellForceScale(mount, h),
                    -fLat * shellForceScale(mount, h));

            // Tyre: only when the ring touches the ground and the wheel is loaded.
            double omega = this.shellWheelOmega[w];
            double steer = w < 2 ? this.shellSteerInput : 0.0;
            double dirX = Math.cos(steer);
            double dirZ = Math.sin(steer);
            double latX = -dirZ;
            double latZ = dirX;
            double vLong = vx * dirX + vz * dirZ;
            double vLat = vx * latX + vz * latZ;
            this.shellWheelLastVLong[w] = vLong;
            this.shellWheelLastVLat[w] = vLat;
            double fx = 0.0;
            double fy = 0.0;
            if (contactCount > 0 && normalLoad > 1.0) {
                double maxF = this.shellTyreMu * normalLoad;
                double vRef = Math.max(1.0, Math.abs(vLong));
                double driveTorque = this.shellThrottle * this.shellDriveTorque
                        * (w >= 2 ? 1.0 : 0.35);
                double inertia = Math.max(0.1, this.shellWheelInertia);
                double kSlip = maxF * this.shellTyreStiffness * radius / vRef;
                double num = inertia / h * omega + driveTorque
                        + maxF * this.shellTyreStiffness * radius * vLong / vRef;
                double den = inertia / h + kSlip * radius;
                double omegaNext = num / den;
                double slip = (omegaNext * radius - vLong) / vRef;
                fx = Math.max(-1.0, Math.min(1.0, slip * this.shellTyreStiffness)) * maxF;
                double alpha = Math.atan2(vLat, Math.max(1.0, Math.abs(vLong)));
                double corner = w < 2 ? this.shellCornerStiffness : 3.0;
                double cornerScale = w < 2 ? 1.0 : 0.5;
                fy = -Math.max(-1.0, Math.min(1.0, alpha * corner)) * maxF * cornerScale;
                double mag = Math.sqrt(fx * fx + fy * fy);
                if (mag > maxF && mag > 1.0e-9) {
                    double k = maxF / mag;
                    fx *= k;
                    fy *= k;
                }
                if (this.shellBrakeInput > 0.0) {
                    double bt = this.shellBrakeInput * this.shellBrakeTorque;
                    double next = omega - Math.signum(omega) * bt / inertia * h;
                    if (omega != 0.0 && Math.signum(next) != Math.signum(omega)) {
                        next = 0.0;
                    }
                    omega = next;
                } else {
                    omega = omegaNext;
                }
            } else {
                omega *= Math.max(0.0, 1.0 - 5.0 * h);
            }
            this.shellWheelOmega[w] = omega;
            this.shellWheelLastFx[w] = fx;
            this.shellWheelLastFy[w] = fy;
            if (contactCount > 0 && normalLoad > 1.0) {
                double tx = dirX * fx + latX * fy;
                double tz = dirZ * fx + latZ * fy;
                for (SoftNode n : array) {
                    if (n.index < this.shellDriveWheel.length
                            && this.shellDriveWheel[n.index] == 4 + w) {
                        double s = shellForceScale(n, h) * hubShare;
                        n.addForce(tx * s, 0.0, tz * s);
                    }
                }
            }
        }
    }

    /**
     * "Shell drives itself": the original model.  Kept for comparison; it pushes
     * the soft tread ring (which absorbs the force as shear).  Prefer
     * {@link #shellWheelSuspension}.
     */
    private void applyShellWheelDrive(SoftNode[] array, double h) {
        if (this.shellDriveWheel == null) {
            return;
        }
        double radius = Math.max(0.1, this.shellWheelRadius);
        double totalMass = 0.0;
        for (SoftNode n : array) {
            totalMass += n.mass;
        }
        double normalLoad = totalMass * 9.81 * 0.25;
        int contacts = 0;
        for (int w = 0; w < 4; w++) {
            double hx = 0.0, hz = 0.0, vx = 0.0, vz = 0.0;
            int hubCount = 0;
            int contactCount = 0;
            for (SoftNode n : array) {
                if (n.index >= this.shellDriveWheel.length) {
                    continue;
                }
                int code = this.shellDriveWheel[n.index];
                if (code == 4 + w) {
                    hx += n.position.x;
                    hz += n.position.z;
                    vx += n.velocity.x;
                    vz += n.velocity.z;
                    hubCount++;
                } else if (code == w && n.position.y <= this.groundY + 0.12) {
                    contactCount++;
                }
            }
            contacts += contactCount;
            this.shellWheelLastContacts[w] = contactCount;
            if (hubCount == 0 || contactCount == 0) {
                // Airborne: no tyre force; spin decays a little.
                this.shellWheelOmega[w] *= Math.max(0.0, 1.0 - 0.05 * h);
                this.shellWheelLastFx[w] = 0.0;
                this.shellWheelLastFy[w] = 0.0;
                continue;
            }
            hx /= hubCount;
            hz /= hubCount;
            vx /= hubCount;
            vz /= hubCount;
            double theta = w < 2 ? this.shellSteerInput : 0.0;
            double dx = Math.cos(theta);
            double dz = Math.sin(theta);
            double lx = -dz;
            double lz = dx;
            double vLong = vx * dx + vz * dz;
            double vLat = vx * lx + vz * lz;
            this.shellWheelLastVLong[w] = vLong;
            this.shellWheelLastVLat[w] = vLat;
            double omega = this.shellWheelOmega[w];
            double vRef = Math.max(1.0, Math.abs(vLong));
            double maxF = this.shellTyreMu * normalLoad;
            double driveTorque = this.shellThrottle * this.shellDriveTorque
                    * (w >= 2 ? 1.0 : 0.35);
            double inertia = Math.max(0.1, this.shellWheelInertia);
            // Implicit update of the wheel spin: with a 1.4 kg m^2 wheel and
            // 1.6 kN m the explicit form oscillated (omega flipped sign every
            // substep, and the measured car crawled at 1.1 m/s).  Linearise the
            // slip force in omega and solve the one-step balance directly.
            double kSlip = this.shellTyreMu * normalLoad * this.shellTyreStiffness
                    * radius / vRef;
            double num = inertia / h * omega + driveTorque
                    + this.shellTyreMu * normalLoad * this.shellTyreStiffness
                            * radius * vLong / vRef;
            double den = inertia / h + kSlip * radius;
            double omegaNext = num / den;
            double slip = (omegaNext * radius - vLong) / vRef;
            double fx = Math.max(-1.0, Math.min(1.0, slip * this.shellTyreStiffness)) * maxF;
            double alpha = Math.atan2(vLat, Math.max(1.0, Math.abs(vLong)));
            double fy = w < 2
                    ? -Math.max(-1.0, Math.min(1.0, alpha * this.shellCornerStiffness))
                            * this.shellTyreMu * normalLoad
                    : -Math.max(-1.0, Math.min(1.0, alpha * 3.0)) * this.shellTyreMu * normalLoad * 0.5;
            double mag = Math.sqrt(fx * fx + fy * fy);
            if (mag > maxF && mag > 1.0e-9) {
                double k = maxF / mag;
                fx *= k;
                fy *= k;
            }
            if (this.shellBrakeInput > 0.0) {
                double bt = this.shellBrakeInput * this.shellBrakeTorque;
                double next = omega - Math.signum(omega) * bt / inertia * h;
                if (omega != 0.0 && Math.signum(next) != Math.signum(omega)) {
                    next = 0.0;
                }
                this.shellWheelOmega[w] = next;
            } else {
                this.shellWheelOmega[w] = omegaNext;
            }
            if (this.shellDriveApplyToHub) {
                // Apply at the hub (the axle) instead of the bottom tread node:
                // the tread ring is a soft spring network and absorbs a
                // tangential force as shear instead of passing it to the axle.
                int hubCount2 = 0;
                for (SoftNode n : array) {
                    if (n.index < this.shellDriveWheel.length
                            && this.shellDriveWheel[n.index] == 4 + w) {
                        hubCount2++;
                    }
                }
                double hubShare = 1.0 / Math.max(1, hubCount2);
                for (SoftNode n : array) {
                    if (n.index < this.shellDriveWheel.length
                            && this.shellDriveWheel[n.index] == 4 + w) {
                        double s = shellForceScale(n, h) * hubShare;
                        n.addForce((dx * fx + lx * fy) * s, 0.0,
                                (dz * fx + lz * fy) * s);
                    }
                }
            } else {
                this.shellWheelLastFx[w] = fx;
            this.shellWheelLastFy[w] = fy;
            double shareFx = fx / contactCount;
                double shareFy = fy / contactCount;
                for (SoftNode n : array) {
                    if (n.index >= this.shellDriveWheel.length) {
                        continue;
                    }
                    if (this.shellDriveWheel[n.index] == w && n.position.y <= this.groundY + 0.12) {
                        double s = shellForceScale(n, h);
                        n.addForce((dx * shareFx + lx * shareFy) * s, 0.0,
                                (dz * shareFx + lz * shareFy) * s);
                    }
                }
            }
        }
        this.shellWheelContactCount = contacts;
    }

    private void applyTangentialFriction(SoftNode node, double mu) {
        applyTangentialFriction(node, mu, 9.81 * this.substepDt);
    }

    /**
     * Coulomb friction against the NORMAL IMPULSE the contact just delivered
     * (normalSpeed = the speed the contact removed).  The legacy overload above
     * caps friction by mu*g*dt, i.e. by the node's own weight: a tyre node is a
     * 4 kg tread, so a 1450 kg truck could put at most ~24 N per contact into
     * the ground and the shell crawled at 0.5 m/s under a 6 kN drive.  Scaling
     * the friction window by the contact's own normal impulse is the standard
     * impulse-based Coulomb rule and lets the chassis weight reach the ground.
     */
    private void applyTangentialFriction(SoftNode node, double mu, double normalSpeed) {
        // Coulomb per substep, against SLIP (velocity relative to the rigid
        // frame), not a plain multiply.  The old form was
        //     v *= (1 - mu)
        // applied once per substep: with mu 0.62 that is a factor 0.38 forty-five
        // times per tick, i.e. 1e-19 of the original speed.  Any node touching
        // the ground stopped dead, so the shell could not be driven above a
        // crawl and the truck read as "grinding along the road".
        double dv = Math.min(1.0, Math.max(0.0, mu))
                * Math.max(9.81 * this.substepDt, normalSpeed);
        // Slip only exists while the shell is being carried.  Inside a crash
        // window the frame's own velocity must not be re-applied as shell
        // friction: the rigid hull already owns that contact, and the test that
        // guards it (rigid follow must not become shell impulse) caught exactly
        // that when the reference was unconditional.
        // Deformation-space friction: the frame velocity is already supplied by
        // the client's rigid carry, so using rigidVel here braked (or drove) the
        // shell relative to a motion it was already making.
        double refX = 0.0;
        double refZ = 0.0;
        double relX = node.velocity.x - refX;
        double relZ = node.velocity.z - refZ;
        // Static vs kinetic friction.  Below walking pace a real contact grabs;
        // Coulomb alone brakes only mu*g*dt per substep, which left a resting
        // lattice creeping at 2.2 m/s for ever.  HEAD's "v *= 1-mu" stopped it
        // dead but also stopped a truck at 50 km/h, so the strong capture is
        // limited to slow slip.
        if (relX * relX + relZ * relZ < 0.25) {
            double grab = Math.max(0.0, 1.0 - Math.min(1.0, mu * 0.5));
            node.velocity.x = refX + relX * grab;
            node.velocity.z = refZ + relZ * grab;
            return;
        }
        node.velocity.x -= clamp(relX, -dv, dv);
        node.velocity.z -= clamp(relZ, -dv, dv);
    }

    private static double clamp(double value, double min, double max) {
        return value < min ? min : Math.min(value, max);
    }

    /**
     * C1-C9: point-triangle contact with a 2.5 cm band, front-side anticlip,
     * CCD sweep, mass-weighted reaction and Coulomb friction.  Triangles in
     * the node's first group are exempt (BeamNG's first-group rule), and the
     * node's own adjacent triangles are skipped so the shell cannot fight
     * itself.
     */
    private void resolveTriangles(SoftNode node, SoftNode[] array) {
        Vec3 closest = new Vec3();
        Vec3 previousClosest = new Vec3();
        int cell = triKey((int) Math.floor(node.position.x), (int) Math.floor(node.position.y),
                (int) Math.floor(node.position.z));
        int bucket = triHash(cell);
        int from = this.triCellStart[bucket];
        int to = this.triCellStart[bucket + 1];
        for (int qi = from; qi < to; qi++) {
            int tk = this.triCellItems[qi];
            SoftTriangle triangle = triangles.get(tk);
            if (triangle.broken || !triangle.collision || triangle.degenerate()
                    || triangle.sleeping) {
                continue;
            }
            if (triangle.a == node.index || triangle.b == node.index || triangle.c == node.index) {
                continue;
            }
            // Cached AABB reject: most of the 464 triangles are metres away from
            // this node.  The live test further down stays authoritative.
            int ti = tk;
            double[] pbox = this.pairBoxes;
            if (pbox != null && ti >= 0 && ti * 6 + 5 < pbox.length
                    && (node.position.x < pbox[ti * 6] || node.position.x > pbox[ti * 6 + 3]
                    || node.position.y < pbox[ti * 6 + 1] || node.position.y > pbox[ti * 6 + 4]
                    || node.position.z < pbox[ti * 6 + 2] || node.position.z > pbox[ti * 6 + 5])) {
                continue;
            }
            if (triangle.group(array).equals(node.group0)) {
                continue;
            }
            // C4/C5 matrix: triangles in this single body are self-collision.
            // External bodies would use dynamicCollision(), but the shell has
            // no foreign triangles yet, so selfCollision is the deciding flag.
            if (!node.selfCollision) {
                continue;
            }

            SoftNode na = array[triangle.a];
            SoftNode nb = array[triangle.b];
            SoftNode nc = array[triangle.c];
            double minX = Math.min(na.position.x, Math.min(nb.position.x, nc.position.x));
            double minY = Math.min(na.position.y, Math.min(nb.position.y, nc.position.y));
            double minZ = Math.min(na.position.z, Math.min(nb.position.z, nc.position.z));
            double maxX = Math.max(na.position.x, Math.max(nb.position.x, nc.position.x));
            double maxY = Math.max(na.position.y, Math.max(nb.position.y, nc.position.y));
            double maxZ = Math.max(na.position.z, Math.max(nb.position.z, nc.position.z));
            double band = node.radius + CONTACT_THICKNESS;
            double segMinX = Math.min(node.position.x, node.previous.x);
            double segMinY = Math.min(node.position.y, node.previous.y);
            double segMinZ = Math.min(node.position.z, node.previous.z);
            double segMaxX = Math.max(node.position.x, node.previous.x);
            double segMaxY = Math.max(node.position.y, node.previous.y);
            double segMaxZ = Math.max(node.position.z, node.previous.z);
            if (segMaxX < minX - band || segMinX > maxX + band
                    || segMaxY < minY - band || segMinY > maxY + band
                    || segMaxZ < minZ - band || segMinZ > maxZ + band) {
                continue;
            }

            // C9: use the cached previous normal when it still agrees with
            // the current one, so a fast deforming triangle does not flip the
            // CCD crossing sign between two substeps.
            double ccdNx = triangle.nx;
            double ccdNy = triangle.ny;
            double ccdNz = triangle.nz;
            double lastLength = Math.sqrt(triangle.lastNx * triangle.lastNx
                    + triangle.lastNy * triangle.lastNy + triangle.lastNz * triangle.lastNz);
            if (lastLength > 1.0e-9) {
                double dot = (triangle.lastNx * triangle.nx
                        + triangle.lastNy * triangle.ny + triangle.lastNz * triangle.nz) / lastLength;
                if (dot > 0.2) {
                    ccdNx = triangle.lastNx / lastLength;
                    ccdNy = triangle.lastNy / lastLength;
                    ccdNz = triangle.lastNz / lastLength;
                }
            }
            double signed = TriangleCollision.signedDistance(
                    node.position.x, node.position.y, node.position.z,
                    na.position.x, na.position.y, na.position.z,
                    nb.position.x, nb.position.y, nb.position.z,
                    nc.position.x, nc.position.y, nc.position.z,
                    ccdNx, ccdNy, ccdNz, closest);
            double surfaceDist = Math.sqrt(
                    (node.position.x - closest.x) * (node.position.x - closest.x)
                    + (node.position.y - closest.y) * (node.position.y - closest.y)
                    + (node.position.z - closest.z) * (node.position.z - closest.z));

            // C13 bias selects the front/back band.  Default keeps the
            // public 2.5 cm front / 1.5 cm back split; oneWay modes disable
            // one side entirely.
            double frontT;
            double backT;
            switch (triangle.bias) {
                case 1 -> { frontT = 0.020; backT = 0.020; }
                case 2 -> { frontT = 0.035; backT = 0.008; }
                case 3 -> { frontT = 0.0; backT = 0.020; }
                case 4 -> { frontT = 0.025; backT = 0.0; }
                default -> { frontT = CONTACT_THICKNESS; backT = 0.015; }
            }
            double frontBand = node.radius + frontT;
            double backBand = node.radius + backT;
            if (frontT > 0.0 && signed > 0.0 && signed < frontBand
                    && surfaceDist <= frontBand) {
                pushTriangle(node, triangle, na, nb, nc, signed, frontBand);
            } else if (backT > 0.0 && signed < 0.0 && signed > -backBand
                    && surfaceDist <= backBand) {
                // Back side: keep the node inside rather than popping it out
                // through the front.  This is the anticlip half of C3.
                pushTriangle(node, triangle, na, nb, nc, signed, -backBand);
            }

            // Swept test: only when the previous position was in front and
            // the current one crossed the plane.
            double previousSigned = TriangleCollision.signedDistance(
                    node.previous.x, node.previous.y, node.previous.z,
                    na.position.x, na.position.y, na.position.z,
                    nb.position.x, nb.position.y, nb.position.z,
                    nc.position.x, nc.position.y, nc.position.z,
                    ccdNx, ccdNy, ccdNz, previousClosest);
            if (previousSigned > 0.0 && signed <= 0.0) {
                Vec3 hit = new Vec3();
                double t = TriangleCollision.sweepPointTriangle(
                        node.previous.x, node.previous.y, node.previous.z,
                        node.position.x, node.position.y, node.position.z,
                        na.position.x, na.position.y, na.position.z,
                        nb.position.x, nb.position.y, nb.position.z,
                        nc.position.x, nc.position.y, nc.position.z, hit);
                if (Double.isFinite(t)) {
                    node.position.set(hit.x + triangle.nx * band,
                            hit.y + triangle.ny * band,
                            hit.z + triangle.nz * band);
                    double vn = node.velocity.x * triangle.nx
                            + node.velocity.y * triangle.ny
                            + node.velocity.z * triangle.nz;
                    if (vn < 0.0) {
                        node.velocity.x -= triangle.nx * vn;
                        node.velocity.y -= triangle.ny * vn;
                        node.velocity.z -= triangle.nz * vn;
                    }
                    lastTriangleContacts++;
                }
            }
        }
    }

    private void pushTriangle(SoftNode node, SoftTriangle triangle, SoftNode na,
                              SoftNode nb, SoftNode nc, double signed, double target) {
        double depth = target - signed;
        ContactPool.Contact contact = contacts.touch(node.index, triangle.id);
        if (contact.age >= 2 && contact.normalImpulse > 0.0
                && contact.lastNx * triangle.nx + contact.lastNy * triangle.ny
                + contact.lastNz * triangle.nz > 0.95) {
            double warm = contact.normalImpulse * contactWarmStart;
            double wNode = node.inverseMass;
            double wTri = na.inverseMass + nb.inverseMass + nc.inverseMass;
            if (wNode + wTri > 1.0e-9) {
                node.velocity.x += triangle.nx * warm * wNode;
                node.velocity.y += triangle.ny * warm * wNode;
                node.velocity.z += triangle.nz * warm * wNode;
                double shareA = na.inverseMass / Math.max(1.0e-9, wTri);
                double shareB = nb.inverseMass / Math.max(1.0e-9, wTri);
                double shareC = nc.inverseMass / Math.max(1.0e-9, wTri);
                na.velocity.x -= triangle.nx * warm * shareA;
                na.velocity.y -= triangle.ny * warm * shareA;
                na.velocity.z -= triangle.nz * warm * shareA;
                nb.velocity.x -= triangle.nx * warm * shareB;
                nb.velocity.y -= triangle.ny * warm * shareB;
                nb.velocity.z -= triangle.nz * warm * shareB;
                nc.velocity.x -= triangle.nx * warm * shareC;
                nc.velocity.y -= triangle.ny * warm * shareC;
                nc.velocity.z -= triangle.nz * warm * shareC;
            }
        }
        contact.depth = depth;
        contact.lastNx = contact.nx;
        contact.lastNy = contact.ny;
        contact.lastNz = contact.nz;
        contact.nx = triangle.nx;
        contact.ny = triangle.ny;
        contact.nz = triangle.nz;
        if (depth > maxPenetration) {
            maxPenetration = depth;
        }
        node.position.x += triangle.nx * depth;
        node.position.y += triangle.ny * depth;
        node.position.z += triangle.nz * depth;

        double vn = node.velocity.x * triangle.nx + node.velocity.y * triangle.ny
                + node.velocity.z * triangle.nz;
        if (vn < 0.0) {
            double wNode = node.inverseMass;
            double wTri = na.inverseMass + nb.inverseMass + nc.inverseMass;
            if (wNode + wTri > 1.0e-9) {
                double impulse = -vn / (wNode + wTri);
                contact.normalImpulse += impulse;
                node.velocity.x += triangle.nx * impulse * wNode;
                node.velocity.y += triangle.ny * impulse * wNode;
                node.velocity.z += triangle.nz * impulse * wNode;
                double shareA = na.inverseMass / Math.max(1.0e-9, wTri);
                double shareB = nb.inverseMass / Math.max(1.0e-9, wTri);
                double shareC = nc.inverseMass / Math.max(1.0e-9, wTri);
                na.velocity.x -= triangle.nx * impulse * shareA;
                na.velocity.y -= triangle.ny * impulse * shareA;
                na.velocity.z -= triangle.nz * impulse * shareA;
                nb.velocity.x -= triangle.nx * impulse * shareB;
                nb.velocity.y -= triangle.ny * impulse * shareB;
                nb.velocity.z -= triangle.nz * impulse * shareB;
                nc.velocity.x -= triangle.nx * impulse * shareC;
                nc.velocity.y -= triangle.ny * impulse * shareC;
                nc.velocity.z -= triangle.nz * impulse * shareC;
            }
        }

        double vnAfter = node.velocity.x * triangle.nx + node.velocity.y * triangle.ny
                + node.velocity.z * triangle.nz;
        if (vnAfter > 0.0) {
            // Warm start + projection must not launch the node off the face.
            node.velocity.x -= triangle.nx * vnAfter;
            node.velocity.y -= triangle.ny * vnAfter;
            node.velocity.z -= triangle.nz * vnAfter;
        }
        applyCoulombFriction(node, triangle, vn);
        lastTriangleContacts++;
    }

    private void applyCoulombFriction(SoftNode node, SoftTriangle triangle, double vn) {
        double vx = node.velocity.x - triangle.nx * vn;
        double vy = node.velocity.y - triangle.ny * vn;
        double vz = node.velocity.z - triangle.nz * vn;
        double vt = Math.sqrt(vx * vx + vy * vy + vz * vz);
        if (vt < 1.0e-9) {
            return;
        }
        double maxDelta = Math.min(1.0, Math.max(0.0, node.friction)) * Math.abs(vn);
        double scale = Math.min(1.0, maxDelta / vt);
        node.velocity.x -= vx * scale;
        node.velocity.y -= vy * scale;
        node.velocity.z -= vz * scale;
    }

    /**
     * C14: load-time proximity report.  A node closer than 3 cm (soft parts
     * 3.5 cm) to a triangle is a spawn contact; this reports it and never
     * silently moves the model.  Call after all geometry is registered.
     */
    public int checkSpawnContacts(double softThreshold) {
        spawnContacts.clear();
        SoftNode[] array = nodeArray();
        // C14 filter: a node is legitimately coincident with its own 1-ring
        // shell, so skip triangles touching a beam neighbour.  Only foreign
        // parts that are not welded into the lattice are reported.
        java.util.Map<Integer, java.util.Set<Integer>> ring = new java.util.HashMap<>();
        for (SoftBeam beam : beams) {
            ring.computeIfAbsent(beam.a, key -> new java.util.HashSet<>()).add(beam.b);
            ring.computeIfAbsent(beam.b, key -> new java.util.HashSet<>()).add(beam.a);
        }
        for (SoftNode node : array) {
            java.util.Set<Integer> neighbours = ring.getOrDefault(node.index, java.util.Set.of());
            for (SoftTriangle triangle : triangles) {
                if (triangle.broken || triangle.degenerate()) {
                    continue;
                }
                if (triangle.a == node.index || triangle.b == node.index || triangle.c == node.index) {
                    continue;
                }
                if (neighbours.contains(triangle.a) || neighbours.contains(triangle.b)
                        || neighbours.contains(triangle.c)) {
                    continue;
                }
                Vec3 closest = new Vec3();
                double signed = TriangleCollision.signedDistance(
                        node.position.x, node.position.y, node.position.z,
                        array[triangle.a].position.x, array[triangle.a].position.y, array[triangle.a].position.z,
                        array[triangle.b].position.x, array[triangle.b].position.y, array[triangle.b].position.z,
                        array[triangle.c].position.x, array[triangle.c].position.y, array[triangle.c].position.z,
                        triangle.nx, triangle.ny, triangle.nz, closest);
                if (Math.abs(signed) < softThreshold) {
                    double surfaceDist = Math.sqrt(
                            (node.position.x - closest.x) * (node.position.x - closest.x)
                            + (node.position.y - closest.y) * (node.position.y - closest.y)
                            + (node.position.z - closest.z) * (node.position.z - closest.z));
                    if (surfaceDist < softThreshold) {
                        spawnContacts.add("node " + node.index + " tri " + triangle.id
                                + " s=" + String.format(java.util.Locale.ROOT, "%.4f", surfaceDist));
                    }
                }
            }
        }
        return spawnContacts.size();
    }

    /** D7: reset topology and all node kinematics to their target pose. */
    public void reset() {
        damage.reset();
        this.detachedMask = null;
        detachedRoots=null; fragments=null;
        for (SoftNode node : nodes) {
            node.plasticX = 0.0;
            node.plasticY = 0.0;
            node.plasticZ = 0.0;
            node.anchorPeakX = 0.0;
            node.anchorPeakY = 0.0;
            node.anchorPeakZ = 0.0;
            node.wallDented = false;
            node.wallImpactSpeed = 0.0;
            node.wallNormalX = 0.0;
            node.wallNormalY = 0.0;
            node.wallNormalZ = 0.0;
            node.foreignImpactTick = Long.MIN_VALUE;
            node.plasticTick = Long.MIN_VALUE;
            node.plasticTickAmount = 0.0;
            node.position.set(node.targetX, node.targetY, node.targetZ);
            node.previous.set(node.position);
            node.velocity.set(0.0, 0.0, 0.0);
            node.sleeping = false;
            node.anchored = node.baseAnchored;
        }
        for (SoftTriangle triangle : triangles) {
            triangle.updateGeometry(nodeArray());
        }
        maxPenetration = 0.0;
        lastContacts = 0;
        lastBoxContacts = 0;
        lastStepBoxContacts = 0;
        lastFrontBoxContacts = 0;
        lastStepFrontBoxContacts = 0;
        lastRearBoxContacts = 0;
        lastStepRearBoxContacts = 0;
        lastFrontWallContacts = 0;
        lastRearWallContacts = 0;
        lastStepFrontWallContacts = 0;
        lastStepRearWallContacts = 0;
        lastFrontWallImpact = 0.0;
        lastRearWallImpact = 0.0;
        lastStepFrontWallImpact = 0.0;
        lastStepRearWallImpact = 0.0;
        lastFrontWallNormalX = 0.0;
        lastFrontWallNormalZ = 0.0;
        lastRearWallNormalX = 0.0;
        lastRearWallNormalZ = 0.0;
        lastStepFrontWallNormalX = 0.0;
        lastStepFrontWallNormalZ = 0.0;
        lastStepRearWallNormalX = 0.0;
        lastStepRearWallNormalZ = 0.0;
        lastFrontWallSpeedLoss = 0.0;
        lastRearWallSpeedLoss = 0.0;
        lastStepFrontWallSpeedLoss = 0.0;
        lastStepRearWallSpeedLoss = 0.0;
        lastTriangleContacts = 0;
        this.panelPlasticDepth = 0.0;
        this.panelFrontDepth = 0.0;
        this.frontPlasticLimit = Math.min(this.globalPlasticLimit, 0.72);
        this.rearPlasticLimit = Math.min(this.globalPlasticLimit, 0.34);
        // A reset is also the repair path.  Leaving the F10 poison latch set
        // meant one four-NaN frame survived a full shell repair: reset()
        // restored the geometry, but step() kept returning immediately because
        // isolated was still true.  Clear both the latch and its counters so a
        // repaired body can actually simulate again.
        this.isolated = false;
        this.nanEvents = 0;
        this.nanSubsteps = 0;
        this.rigidVelX = 0.0;
        this.rigidVelY = 0.0;
        this.rigidVelZ = 0.0;
        // A fresh/reset world starts with damage settlement closed until the
        // client arms a confirmed crash window.
        this.damageUpdateEnabled = false;
        this.damageWindowWasOpen = false;
        this.crashGateArmed = false;
        this.wallContactThisStep = false;
        this.wallDentAppliedThisEvent = false;
        this.wallPlasticAppliedThisEvent = false;
    }

    /** Damage-only hash used by the save layer; ignores live motion. */
    public long damageStateHash() {
        long hash = 0x9E3779B97F4A7C15L;
        for (SoftNode node : nodes) {
            hash = mix(hash, Double.doubleToLongBits(node.plasticX));
            hash = mix(hash, Double.doubleToLongBits(node.plasticY));
            hash = mix(hash, Double.doubleToLongBits(node.plasticZ));
        }
        for (SoftBeam beam : beams) {
            hash = mix(hash, beam.broken ? 1L : 0L);
            hash = mix(hash, Double.doubleToLongBits(beam.restLength));
            hash = mix(hash, Double.doubleToLongBits(beam.plasticStrain));
            hash = mix(hash, Double.doubleToLongBits(beam.beamStrength));
            hash = mix(hash, Double.doubleToLongBits(beam.maxPosStress));
            hash = mix(hash, Double.doubleToLongBits(beam.maxNegStress));
            hash = mix(hash, Double.doubleToLongBits(beam.foldAccum));
            hash = mix(hash, beam.foldEvents);
            if (beam.tearDamage>0) hash=mix(hash,Float.floatToIntBits(beam.tearDamage));
            hash = mix(hash, beam.deformed ? 1L : 0L);
            hash = mix(hash, beam.yieldCount);
        }
        for (SoftTriangle triangle : triangles) {
            hash = mix(hash, triangle.broken ? 1L : 0L);
        }
        return hash;
    }

    /** F6: deterministic state hash over positions, velocities and topology. */
    public long stateHash() {
        long hash = 0x9E3779B97F4A7C15L;
        for (SoftNode node : nodes) {
            hash = mix(hash, Double.doubleToLongBits(node.position.x));
            hash = mix(hash, Double.doubleToLongBits(node.position.y));
            hash = mix(hash, Double.doubleToLongBits(node.position.z));
            hash = mix(hash, Double.doubleToLongBits(node.velocity.x));
            hash = mix(hash, Double.doubleToLongBits(node.velocity.y));
            hash = mix(hash, Double.doubleToLongBits(node.velocity.z));
            hash = mix(hash, Double.doubleToLongBits(node.plasticX));
            hash = mix(hash, Double.doubleToLongBits(node.plasticY));
            hash = mix(hash, Double.doubleToLongBits(node.plasticZ));
        }
        for (SoftBeam beam : beams) {
            hash = mix(hash, beam.broken ? 1L : 0L);
            hash = mix(hash, Double.doubleToLongBits(beam.restLength));
            hash = mix(hash, Double.doubleToLongBits(beam.plasticStrain));
            hash = mix(hash, Double.doubleToLongBits(beam.beamStrength));
            hash = mix(hash, Double.doubleToLongBits(beam.maxPosStress));
            hash = mix(hash, Double.doubleToLongBits(beam.maxNegStress));
            hash = mix(hash, Double.doubleToLongBits(beam.foldAccum));
            hash = mix(hash, beam.foldEvents);
        }
        for (SoftTriangle triangle : triangles) {
            hash = mix(hash, triangle.broken ? 1L : 0L);
        }
        return hash;
    }

    private static long mix(long hash, long value) {
        hash ^= value + 0x9E3779B97F4A7C15L + (hash << 6) + (hash >>> 2);
        return hash;
    }

    /** F4: return null when the core invariants hold, else the first failure. */
    public String validate() {
        for (SoftNode node : nodes) {
            if (!Double.isFinite(node.position.x) || !Double.isFinite(node.position.y)
                    || !Double.isFinite(node.position.z) || !Double.isFinite(node.velocity.x)
                    || !Double.isFinite(node.velocity.y) || !Double.isFinite(node.velocity.z)) {
                return "node " + node.index + " has non-finite state";
            }
            if (node.mass <= 0.0 || !Double.isFinite(node.mass)) {
                return "node " + node.index + " has invalid mass";
            }
        }
        for (SoftBeam beam : beams) {
            if (beam.a < 0 || beam.a >= nodes.size() || beam.b < 0 || beam.b >= nodes.size()) {
                return "beam index out of range";
            }
            if (beam.restLength < 0.0 || !Double.isFinite(beam.restLength)) {
                return "beam rest length invalid";
            }
        }
        for (SoftTriangle triangle : triangles) {
            if (triangle.a < 0 || triangle.a >= nodes.size()
                    || triangle.b < 0 || triangle.b >= nodes.size()
                    || triangle.c < 0 || triangle.c >= nodes.size()) {
                return "triangle index out of range";
            }
        }
        return null;
    }

    public double kineticEnergy() {
        double sum = 0.0;
        for (SoftNode node : nodes) {
            sum += 0.5 * node.mass * node.velocity.lengthSquared();
        }
        return sum;
    }

    public double maxSpeed() {
        double max = 0.0;
        int worst = -1;
        for (int i = 0; i < nodes.size(); i++) {
            SoftNode node = nodes.get(i);
            double v = node.velocity.length();
            if (v > max) {
                max = v;
                worst = i;
            }
        }
        this.worstNodeIndex = worst;
        return max;
    }

    /** Index of the node that produced the last {@link #maxSpeed()} value. */
    public int worstNodeIndex = -1;

    public Vec3 center() {
        Vec3 out = new Vec3();
        double total = 0.0;
        for (SoftNode node : nodes) {
            out.add(node.position.x * node.mass, node.position.y * node.mass, node.position.z * node.mass);
            total += node.mass;
        }
        if (total > 0.0) {
            out.scale(1.0 / total);
        }
        return out;
    }

    public double minY() {
        double min = Double.POSITIVE_INFINITY;
        for (SoftNode node : nodes) {
            min = Math.min(min, node.position.y);
        }
        return min;
    }

    public double maxDisplacementFromTargets() {
        double max = 0.0;
        for (SoftNode node : nodes) {
            double dx = node.position.x - node.targetX;
            double dy = node.position.y - node.targetY;
            double dz = node.position.z - node.targetZ;
            max = Math.max(max, Math.sqrt(dx * dx + dy * dy + dz * dz));
        }
        return max;
    }

    public boolean hasNaN() {
        for (SoftNode node : nodes) {
            if (!Double.isFinite(node.position.x)
                    || !Double.isFinite(node.position.y)
                    || !Double.isFinite(node.position.z)
                    || !Double.isFinite(node.velocity.x)
                    || !Double.isFinite(node.velocity.y)
                    || !Double.isFinite(node.velocity.z)) {
                return true;
            }
        }
        return false;
    }

    /** Immutable world-block collider.  Every face is resolved by contact
     *  geometry; there is no material or height whitelist. */
    public static final class CollisionBox {
        public final double minX;
        public final double minY;
        public final double minZ;
        public final double maxX;
        public final double maxY;
        public final double maxZ;

        public CollisionBox(double minX, double minY, double minZ,
                            double maxX, double maxY, double maxZ) {
            this.minX = minX;
            this.minY = minY;
            this.minZ = minZ;
            this.maxX = maxX;
            this.maxY = maxY;
            this.maxZ = maxZ;
        }
    }
}
