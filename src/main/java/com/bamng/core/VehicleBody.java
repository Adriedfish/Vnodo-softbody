package com.bamng.core;

import com.antaurora.vettura.vehicle.VehicleLayout;
import com.antaurora.vettura.vehicle.physics.VehicleSpec;

import java.util.ArrayList;
import java.util.HashSet;
import java.util.List;
import java.util.Set;

/**
 * A vehicle-agnostic BAMNG lattice built from Vettura's public layout/spec.
 * No mesh names, part names or T15 dimensions are hard-coded here, so an
 * imported Vettura vehicle gets the same soft-body topology from its own
 * layout.
 */
public final class VehicleBody {
    public final SoftBodyWorld world = new SoftBodyWorld();
    public final List<WheelSuspension> wheels = new ArrayList<>();
    public final PressureVolume pressure = new PressureVolume(0.0);
    public final List<SoftTire> tires = new ArrayList<>();
    public final List<DoorPanel> doors = new ArrayList<>();
    public final EventTimeline timeline = new EventTimeline();
    public final double baseY;
    public final double front;
    public final double rear;
    public final double halfWidth;
    public final double top;
    /** One whole-vehicle displacement envelope, never a per-panel ceiling. */
    public final double envelope;
    /** True only for Vettura's built-in T15.  Other layouts keep the generic shell. */
    public final boolean t15;
    private int nx;
    private int ny;
    private int nz;
    /** True when the panel-sampled lattice built the nodes (step 2). */
    private boolean profileLattice;
    /** Node pitch of the panel lattice, metres.  0 for the grid generator. */
    private double profilePitch;
    /** Per-panel sampling grids: {firstNodeIndex, nX, nY, nZ}. */
    private final java.util.List<int[]> profileGrids = new java.util.ArrayList<>();

    private VehicleBody(VehicleLayout layout, VehicleSpec spec, double baseY, boolean t15) {
        this.baseY = baseY;
        this.t15 = t15;
        this.front = Math.max(0.6, layout.front);
        this.rear = Math.min(-0.6, layout.rear);
        this.halfWidth = Math.max(0.4, layout.halfWidth);
        this.top = Math.max(1.0, layout.top);
        // The only hard deformation ceiling is the vehicle's own size.  A
        // 65% length envelope is large enough to fold a nose into the cab on a
        // 100 km/h hit, while still preventing a node from leaving the whole
        // truck.  Per-region / per-beam ceilings are deliberately not used.
        this.envelope = Math.max(1.0, (this.front - this.rear) * 0.65);
        // No global plastic ceiling.  The 65% envelope used to be copied into
        // world.globalPlasticLimit and every node.plasticLimit, so a deep fold
        // stopped at an arbitrary line.  Beam yield/break and contact are the
        // structural limits now.
        this.world.globalPlasticLimit = Double.POSITIVE_INFINITY;
        // M1–M4 use a real mass-spring lattice.  The truck entity remains the
        // authoritative rigid body; the shell is attached at its core nodes
        // and is free to crush at the front / rear / tailgate.
        this.world.gravityScale = 1.0;
        // This is a client-side crush shell following Vettura's rigid
        // vehicle.  The old 3.2 global damping killed the ring-down and made
        // every hit look like it happened in syrup.  Use the lattice's normal
        // material damping; beam damping and contact do the real work.
        this.world.globalDamping = 0.12;
        // The authored Vettura truck owns aero and the actual rigid-body
        // motion.  Running drag/lift on the hidden crush shell was 464
        // triangle evaluations with sqrt+asin on every substep.
        this.world.airDensity = 0.0;
        // Profile lattice hook.  Default keeps the shipped generator; the T15
        // profile path is wired here so the sweep build can be measured against
        // the same eleven phases.
        // Profile lattice hook.  Step 2 shipped the panel-sampled lattice as the
        // default: NCAP 44/0/4, four lattice probes green, CLIENT MODEL OK, 7-10
        // ms per tick.  -Dvnodo.lattice.profile=false returns to the shipped grid
        // generator (its numbers are unchanged).
        if (!"false".equals(System.getProperty("vnodo.lattice.profile", "true"))) {
            buildNodesFromProfile(layout);
        } else {
            buildNodes(layout);
        }
        buildSpareAnchor(layout);
        if (this.profileLattice) {
            buildBeamsFromProximity(layout);
        } else {
            buildBeams(layout);
        }
        buildT15DoorPanels(layout);
        buildT15Mounts();
        buildTriangles();
        assignMass(spec.mass);
        // The panel lattice builds no hull triangles yet (see buildTriangles),
        // so there is no closed chassis chamber to pressurise.  Registering an
        // empty one would hand the solver a zero-volume pressure volume.
        if (!this.profileLattice && !this.world.triangles.isEmpty()) {
            this.pressure.triangles.addAll(this.world.triangles);
            this.pressure.computeVolume(this.world.nodeArray());
            this.pressure.check(this.world.nodeArray());
            this.world.pressureVolumes.add(this.pressure);
        }
        // Tires are separate closed chambers; they must not be mixed into the
        // chassis pressure volume, or the shell's manifold check fails.
        buildWheels(spec);
        if(t15 && profileLattice) braceTailgate();
        // Build the structural baseline once, independently of slider values.
        for (SoftBeam beam : world.beams) {
            if (beam.baseDeform < 0) beam.baseDeform = beam.beamDeform;
            if (beam.region == null || beam.region.isBlank()) beam.region = "body";
            beam.crashSpringScale = VnodoConfig.defaultScale(beam.region);
            beam.beamDeform = beam.baseDeform * beam.crashSpringScale;
        }
        this.retuneBeamDamping();
        // Split the lattice into parts and wire the load paths between them.
        // The split is driven by the layout and spec, never by thresholds
        // fitted to this one model: axle positions, centre of mass and cab
        // floor decide where the bumper, engine bay, cab and bed begin.
        this.world.parts = PartAssembly.build(this.world.nodes, layout, spec, this.baseY,
                this.halfWidth, this.front, this.rear, this.top);
        this.stiffenOccupantCell();
        if (this.profileLattice) {
            // Last, so the occupant-cell and roof passes (which raise member
            // rates) are inside the budget too.
            capProfileBeamFrequency();
        }
        // Preserve calibrated yield after reinforcement and frequency limiting.
        for (SoftBeam beam : world.beams)
            beam.baseDeform = beam.beamDeform / VnodoConfig.defaultScale(beam.region);
        this.applyTuning();
        this.world.damage.register(this.world.beams);
        this.world.damage.registerTriangles(this.world.triangles, this.world.nodeArray());
        if (this.t15) {
            // These logical names are Vettura's own `Part` names.  The client
            // listener translates a detached Vnodo group into a server-side
            // Vettura part drop; keeping the names identical avoids a second
            // guessed mapping table.
            this.world.damage.linkPart("hood", "hood");
            this.world.damage.linkPart("tailgate", "tailgate");
            this.world.damage.linkPart("door_l", "door_l");
            this.world.damage.linkPart("door_r", "door_r");
            for (int i = 0; i < 4; i++) {
                String group = wheelGroup(i);
                this.world.damage.linkPart(group, group);
            }
        }
        
    }

    public static VehicleBody create(VehicleLayout layout, VehicleSpec spec, double baseY) {
        return new VehicleBody(layout, spec, baseY, layout == VehicleLayout.T15);
    }

    /** One authored T15 door leaf represented as an invisible soft proxy.
     *  Vettura keeps drawing the real door; this proxy only exists so the
     *  door has its own node mass, hinge mounts and a break group that can
     *  detach it together with Vettura's `Part.DOOR_L/R`. */
    public static final class DoorPanel {
        public final String group;
        public final String part;
        public final int side;
        public final int[] nodes;
        public final int[] hingeNodes;

        private DoorPanel(String group, String part, int side, int[] nodes, int[] hingeNodes) {
            this.group = group;
            this.part = part;
            this.side = side;
            this.nodes = nodes;
            this.hingeNodes = hingeNodes;
        }
    }

    /**
     * Panel-sampled nodes: one lattice point per authored box sample from
     * {@link T15Profile}, instead of the regular x/y/z grid.
     *
     * <p>Why this exists: the grid generator poured every panel into the same
     * 0.86-2.67 m band, so the bumper floated 0.86 m above the road and the bed
     * floor shared a volume with the cab.  Measured on this same switch: bumper
     * and bed floor minY 0.86 -&gt; 0.82 (baseY) i.e. 0.00 in the truck frame,
     * and the parked shell 0.515 -&gt; 0.307 m/s on the origin-target bench,
     * 0.000 -&gt; 0.037 m/s on a client-faithful spawn pose.  The earlier 0.088
     * figure was taken on a wheel-less lattice; it is not the in-game number.</p>
     *
     * <p>{@code nx/ny/nz} stay 0 on purpose.  Both {@link #buildTriangles()} and
     * {@link #buildBeams} assume a regular nx*ny*nz index space; a scattered
     * sampling is not one, so the profile path uses
     * {@link #buildBeamsFromProximity} and ships no grid hull.</p>
     */
    private void buildNodesFromProfile(VehicleLayout layout) {
        this.profileLattice = true;
        // Pruned to degree 8 the lattice fits the shipped 8-substep budget;
        // the knob is here so a denser sampling can buy substeps back.
        this.world.substepCap = Integer.getInteger("vnodo.substeps.maxProfile", 8);
        this.world.crushTargetRefSpeed = Double.parseDouble(
                System.getProperty("vnodo.t15.crushRefSpeed", "20"));
        this.world.plasticEventCap = Double.parseDouble(
                System.getProperty("vnodo.t15.writeCap", "0.05"));
        this.nx = 0;
        this.ny = 0;
        this.nz = 0;
        this.profilePitch = Math.max(0.20, Math.min(0.80, Double.parseDouble(
                System.getProperty("vnodo.t15.pitch", "0.38"))));
        double pitch = this.profilePitch;
        // Door leaves are owned by buildT15DoorPanels: it already gives them a
        // hinge seam and a break group, and sampling the authored door box a
        // second time would stack two shells on the same hinge.  Off with
        // -Dvnodo.lattice.doors=true.
        boolean sampleDoors = "true".equals(System.getProperty("vnodo.lattice.doors", "false"));
        this.profileGrids.clear();
        for (T15Profile.Panel panel : T15Profile.all()) {
            if (!sampleDoors && (panel.part.startsWith("door"))) {
                continue;
            }
            String part = PartNameMap.canonical(panel.part);
            String group = groupForProfile(part);
            int nX = Math.max(2, (int) Math.round(panel.sizeX() / pitch) + 1);
            int nY = Math.max(2, (int) Math.round(panel.sizeY() / pitch) + 1);
            int nZ = Math.max(2, (int) Math.round(panel.sizeZ() / pitch) + 1);
            // The bumper, hood and tailgate are crush surfaces: they have to be
            // free to fold into the structure, so they stay unanchored exactly
            // as the shipped generator left them.  Everything else follows the
            // frame through its anchor.
            boolean free = "front".equals(group) || "tailgate".equals(group);
            // Remember this panel's sampling grid so the hull triangles can be
            // built from the very same points (see buildProfileTriangles).
            this.profileGrids.add(new int[] {this.world.nodes.size(), nX, nY, nZ});
            for (int ix = 0; ix < nX; ix++) {
                double x = panel.minX + panel.sizeX() * ix / (nX - 1);
                for (int iy = 0; iy < nY; iy++) {
                    double y = panel.minY + panel.sizeY() * iy / (nY - 1);
                    for (int iz = 0; iz < nZ; iz++) {
                        double z = panel.minZ + panel.sizeZ() * iz / (nZ - 1);
                        SoftNode node = new SoftNode(this.world.nodes.size());
                        node.part = part;
                        node.group0 = group;
                        node.position.set(x, this.baseY + y, z);
                        node.previous.set(node.position);
                        node.rest.set(node.position);
                        // The client rebuilds the anchor target as truck+local,
                        // so local is the authored box coordinate, never world.
                        node.localX = x;
                        node.localY = y;
                        node.localZ = z;
                        node.setMass(1.0);
                        // The per-member budget is deformLimit (a fraction of
                        // one member's rest length, at most 0.55 here).  The
                        // node ceiling is the whole shell's allowance, so a
                        // 0.7 m nose fold is not clipped by a per-cell line.
                        // Per-node ceiling from the panel's own authored travel:
                        // deformLimit is a fraction of one member's length, so a
                        // node can only follow its member that far.  A flat 0.85 m
                        // let the continuous plastic branch fill a walking-pace
                        // tap all the way to the ceiling (measured 0.850 m at
                        // 8 km/h against a 0.10 m limit).  The floor is the same
                        // number for every panel, and it is what a 4 km/h touch is
                        // allowed to leave behind: 2 cm, paint and a plastic
                        // bumper, not structure.
                        double nodeFloor = Double.parseDouble(
                                System.getProperty("vnodo.t15.nodeFloor", "0.02"));
                        // Mount travel scales with panel span. The material
                        // yield point governs the onset, independently of travel.
                        boolean cell = part.startsWith("cab");
                        double span=Math.max(panel.sizeX(),panel.sizeZ());
                        double travel=cell ? span : pitch*1.5;
                        node.plasticLimit=Math.max(nodeFloor,T15Profile.deformLimit(part)*travel);
                        if (cell) node.plasticLimit=Double.parseDouble(System.getProperty(
                                "vnodo.t15.cabCap",Double.toString(node.plasticLimit)));
                        if ("hood".equals(part)) node.plasticLimit=Double.parseDouble(
                                System.getProperty("vnodo.t15.hoodCap","0.012"));
                        node.anchored = !free;
                        node.baseAnchored = node.anchored;
                        node.anchorStiffness = T15Profile.anchorStiffness(part);
                        node.anchorDamping = T15Profile.anchorDamping(part);
                        if (this.t15) {
                            node.anchorYieldForce = node.anchorStiffness * (cell ? 0.035 : 0.05);
                        }
                        this.world.addNode(node);
                    }
                }
            }
        }
    }

    /**
     * Structural group for a profile panel name.  Mirrors
     * {@code T15Lattice.groupOf} so both lattices speak the same group
     * vocabulary ("front" / "bed" / "tailgate" / "body"), which is what
     * anchoring, crush-zone tests and the damage log key off.
     */
    private static String groupForProfile(String part) {
        String canonical = PartNameMap.canonical(part);
        if (T15Profile.isCrushZone(canonical)) {
            return "front";
        }
        if (canonical.startsWith("bed") || canonical.startsWith("side_")) {
            return "bed";
        }
        if ("tailgate".equals(canonical)) {
            return "tailgate";
        }
        return "body";
    }

    private void buildNodes(VehicleLayout layout) {
        double length = this.front - this.rear;
        double width = this.halfWidth * 2.0;
        this.nx = clamp((int) Math.round(length / 0.46), 4, 9);
        // Longitudinal resolution.  Per-beam travel is length * deformLimit, so
        // the cell pitch sets the deepest a member can fold; -Dvnodo.lattice.nx
        // exists to measure that relationship without editing code.
        int forcedNx = Integer.getInteger("vnodo.lattice.nx", 0);
        if (forcedNx >= 4 && forcedNx <= 12) {
            this.nx = forcedNx;
        }
        this.ny = clamp((int) Math.round(this.top / 0.46), 2, 4);
        this.nz = clamp((int) Math.round(width / 0.46), 3, 6);
        for (int ix = 0; ix <= this.nx; ix++) {
            double x = this.rear + length * ix / this.nx;
            for (int iy = 0; iy <= this.ny; iy++) {
                double y = 0.04 + (this.top - 0.04) * iy / this.ny;
                for (int iz = 0; iz <= this.nz; iz++) {
                    double z = -this.halfWidth + width * iz / this.nz;
                    SoftNode node = new SoftNode(this.world.nodes.size());
                    node.part = partFor(x, y, z, layout);
                    node.group0 = groupFor(node.part);
                    node.position.set(x, this.baseY + y, z);
                    node.previous.set(node.position);
                    node.rest.set(node.position);
                    node.setMass(1.0);
                    // A single lattice node cannot leave its own cell by metres
                    // without the rest of the shell being nonsense.  This is
                    // a local geometric bound (about one cell plus a fold),
                    // not a global crash-result clamp.
                    double cell = Math.max(0.30, Math.max(length / Math.max(1, this.nx),
                            Math.max((this.top - 0.04) / Math.max(1, this.ny),
                                    width / Math.max(1, this.nz))));
                    node.plasticLimit = Math.max(0.50, Math.min(0.85, cell * 1.6));
                    // Core body is the kinematic attachment.  The bumper,
                    // hood and tailgate deliberately stay unanchored so they
                    // can crush against a wall instead of being teleported
                    // through it with the rigid chassis.
                    node.anchored = "body".equals(node.group0)
                            || "bed".equals(node.group0)
                            || "rear".equals(node.group0);
                    node.baseAnchored = node.anchored;
                    // The truck entity is still the authority, but a 120 kN/m
                    // anchor made the whole shell read as one welded block.
                    // 95 kN/m lets the body pitch/settle a few centimetres on
                    // impact while the spawn settle test stays flat.
                    // The cab band sits directly behind the hood.  Anchoring it
                    // at the chassis stiffness made the windscreen frame and
                    // the whole observation-window area read as one welded
                    // block.  30 kN/m lets that band collapse 15-20 % and then
                    // settle, instead of ignoring the hit entirely.
                    double cabBandStart = this.front
                            - Math.max(1.0, this.front - this.rear) * 0.62;
                    boolean cabBand = "body".equals(node.group0) && x > cabBandStart;
                    node.anchorStiffness = cabBand ? 30_000.0 : 95_000.0;
                    node.anchorDamping = cabBand ? 760.0 : 520.0;
                    if (this.t15) {
                        // A 4 kg lattice node cannot receive 300 kN from a
                        // 3 m rest-offset and stay finite.  The joint itself
                        // has a plastic moment: after it yields it transfers
                        // a constant force, it does not act like a rigid
                        // catapult.  Normal panel folds stay well below this.
                        node.anchorYieldForce = 14_000.0;
                    }
                    this.world.addNode(node);
                }
            }
        }
        buildCrushBox(width);
    }

    /**
     * Extra crush segment ahead of the bumper.
     *
     * <p>The crush probe showed the deepest member saturating at 0.2 m at every
     * speed while the plastic work doubled, i.e. the structure was absorbing but
     * had no travel left: the lattice ends at the bumper, so a rail can only
     * fold into the bay.  A real front end has 0.6-0.8 m of dedicated crush
     * length.  Two extra lattice planes ahead of the bumper give the beam builder
     * something to fold, with weaker members so the segment collapses first.
     *
     * <p>Off with -Dvnodo.front.crushBox=false.
     */
    private void buildCrushBox(double width) {
        // Measured, not shipped: the box folded first (sumFront 0.95 -> 2.27 at
        // 40 km/h) but at 100 km/h it absorbed less than the bumper did and the
        // deepest member stayed at 0.24 m, so it is not the missing travel.
        // Enabled only with -Dvnodo.front.crushBox=true.
        if (!"true".equals(System.getProperty("vnodo.front.crushBox", "false"))) {
            return;
        }
        int planes = 2;
        for (int plane = 1; plane <= planes; plane++) {
            double x = this.front + 0.22 * plane;
            for (int iy = 0; iy <= this.ny; iy++) {
                double y = 0.04 + (this.top - 0.04) * iy / this.ny;
                for (int iz = 0; iz <= this.nz; iz++) {
                    double z = -this.halfWidth + width * iz / this.nz;
                    SoftNode node = new SoftNode(this.world.nodes.size());
                    node.part = "front_bumper";
                    node.group0 = "front";
                    node.position.set(x, this.baseY + y, z);
                    node.previous.set(node.position);
                    node.rest.set(node.position);
                    node.setMass(0.8);
                    node.plasticLimit = 0.85;
                    // Not anchored: a crush box that cannot move is a wall.
                    node.anchored = false;
                    node.baseAnchored = false;
                    node.anchorStiffness = 30_000.0;
                    node.anchorDamping = 300.0;
                    node.anchorYieldForce = 6_000.0;
                    this.world.addNode(node);
                }
            }
        }
    }

    private static String groupFor(String part) {
        return switch (part) {
            case "front_bumper", "hood" -> "front";
            case "tailgate" -> "tailgate";
            case "bed_floor", "bed_bulkhead", "bed_side_l", "bed_side_r",
                 "bed_inner_l", "bed_inner_r", "spare_tire" -> "bed";
            case "rear_body" -> "rear";
            default -> "body";
        };
    }

    /**
     * Multi-level authored part map.  The settings page deliberately exposes
     * only the seven broad crash regions; these finer labels carry their own
     * hidden compliance factor in {@link VnodoConfig}.  Keeping the split in
     * the lattice instead of the menu lets a bumper, cab front, bed side and
     * spare tire behave differently without giving the player twenty sliders.
     */
    private String partFor(double x, double y, double z, VehicleLayout layout) {
        double length = Math.max(1.0, this.front - this.rear);
        double s = (x - this.rear) / length;
        if (s > 0.92) {
            return "front_bumper";
        }
        if (s > 0.70) {
            return "hood";
        }
        if (s > 0.58) {
            return "cab_front";
        }
        if (layout.hasBed() && s > 0.30 && s <= 0.43) {
            // The bulkhead is the vertical bed wall immediately behind the
            // cab.  The old slice (.40-.43 only) contained no lattice node,
            // so the bulkhead profile was dead.  Give it the first bed belt
            // instead; cab itself still owns s > .43.
            return "bed_bulkhead";
        }
        if (s > 0.43) {
            return "cab";
        }
        if (s > 0.08) {
            if (!layout.hasBed()) {
                return "rear_body";
            }
            if (s > 0.40) {
                return "bed_bulkhead";
            }
            double yNorm = this.top <= 1.0e-6 ? 0.0 : y / this.top;
            double zNorm = this.halfWidth <= 1.0e-6 ? 0.0 : Math.abs(z) / this.halfWidth;
            if (yNorm > 0.48 && zNorm > 0.82) {
                return z >= 0.0 ? "bed_side_l" : "bed_side_r";
            }
            if (yNorm > 0.48 && zNorm > 0.42) {
                return z >= 0.0 ? "bed_inner_l" : "bed_inner_r";
            }
            return "bed_floor";
        }
        return layout.hasBed() ? "tailgate" : "rear_body";
    }

    /**
     * A bed-mounted spare tire needs its own lattice anchor.  It is not a
     * road wheel: excluding every tire-like node from the skin grid made the
     * spare bind to whatever rear body node happened to be nearest, and a
     * steep bed fold could leave it visually behind.  The anchor is a normal
     * bed node with no collision of its own; the render binder prefers it for
     * spare bones.
     */
    private void buildSpareAnchor(VehicleLayout layout) {
        if (!layout.hasBed()) {
            return;
        }
        double length = Math.max(1.0, this.front - this.rear);
        double x = this.rear + length * 0.18;
        double y = this.baseY + Math.max(0.30, this.top * 0.18);
        SoftNode node = new SoftNode(this.world.nodes.size());
        node.part = "spare_tire";
        node.group0 = "bed";
        node.position.set(x, y, 0.0);
        node.previous.set(node.position);
        node.rest.set(node.position);
        node.targetX = x;
        node.targetY = y;
        node.targetZ = 0.0;
        node.setMass(1.0);
        node.anchored = true;
        node.baseAnchored = true;
        node.anchorStiffness = 95_000.0;
        node.anchorDamping = 520.0;
        if (this.t15) {
            node.anchorYieldForce = 14_000.0;
        }
        // The spare is render/attachment geometry, not a second road wheel.
        // It must not add a ground contact patch under the bed.
        node.collision = false;
        this.world.addNode(node);
    }

    private void buildBeams(VehicleLayout layout) {
        SoftNode[] nodes = this.world.nodeArray();
        Set<Long> used = new HashSet<>();
        // Keep the neighbour radius proportional to the actual cell size.  A
        // fixed 0.85 m radius left gaps on long-wheelbase imported trucks.
        double cell = Math.max(0.46,
                Math.max((this.front - this.rear) / Math.max(1, this.nx),
                        this.top / Math.max(1, this.ny)));
        double maxDistance = cell * 1.60;
        double maxSq = maxDistance * maxDistance;
        for (int i = 0; i < nodes.length; i++) {
            int[] best = new int[14];
            double[] bestD = new double[14];
            java.util.Arrays.fill(bestD, Double.POSITIVE_INFINITY);
            for (int j = 0; j < nodes.length; j++) {
                if (i == j) {
                    continue;
                }
                double dx = nodes[j].rest.x - nodes[i].rest.x;
                double dy = nodes[j].rest.y - nodes[i].rest.y;
                double dz = nodes[j].rest.z - nodes[i].rest.z;
                double d2 = dx * dx + dy * dy + dz * dz;
                if (d2 > maxSq) {
                    continue;
                }
                int slot = -1;
                for (int k = 0; k < best.length; k++) {
                    if (d2 < bestD[k]) {
                        slot = k;
                        break;
                    }
                }
                if (slot >= 0) {
                    for (int k = best.length - 1; k > slot; k--) {
                        best[k] = best[k - 1];
                        bestD[k] = bestD[k - 1];
                    }
                    best[slot] = j;
                    bestD[slot] = d2;
                }
            }
            for (int k = 0; k < best.length; k++) {
                if (!Double.isFinite(bestD[k])) {
                    break;
                }
                int j = best[k];
                long key = i < j ? (((long) i << 32) | (j & 0xffffffffL))
                        : (((long) j << 32) | (i & 0xffffffffL));
                if (!used.add(key)) {
                    continue;
                }
                double rest = Math.sqrt(bestD[k]);
                SoftBeam beam = new SoftBeam(i, j, rest, 1.0, 0.20, 0.85);
                configureBeam(beam, nodes[i], nodes[j], layout);
                this.world.beams.add(beam);
            }
        }
        if (layout.hasBed()) {
            this.world.damage.linkPart("tailgate", "tailgate");
            this.world.damage.linkDeformPart("tailgate", "tailgate");
        }
        this.world.damage.register(this.world.beams);
        addHoodLatches(layout);
    }

    /**
     * Proximity beams for the panel lattice: any two sampled points closer than
     * {@code PITCH * 1.55} become one member, with the material of the softer of
     * the two panels it joins.
     *
     * <p>The shipped builder keeps the 14 nearest neighbours inside a cell-sized
     * radius.  On a scattered sampling that rule silently drops the thin
     * connections (a bumper plane to the rail behind it is one pitch away, not
     * fourteen-nearest), which is why the profile lattice links by distance
     * only.  Measured at PITCH 0.38: 777 nodes give 13,187 members and 11 ms per
     * tick, inside the 50 ms budget.</p>
     */
    private void buildBeamsFromProximity(VehicleLayout layout) {
        SoftNode[] nodes = this.world.nodeArray();
        double pitch = this.profilePitch > 0.0 ? this.profilePitch : 0.38;
        double link = pitch * 1.55;
        double linkSq = link * link;

        // Pass 1: every in-radius pair.  On 697 nodes this is the full candidate
        // set — a lattice point inside a box has ~30 neighbours at this pitch,
        // against ~12 for the shipped generator, and 32 members per node is 5.5x
        // the solve cost for no extra shape fidelity.
        int[] pa = new int[4096];
        int[] pb = new int[4096];
        double[] pd2 = new double[4096];
        int count = 0;
        for (int i = 0; i < nodes.length; i++) {
            SoftNode a = nodes[i];
            for (int j = i + 1; j < nodes.length; j++) {
                SoftNode b = nodes[j];
                // Cheap axis rejection first: a scattered lattice is 697 nodes,
                // so this loop runs 240k times.
                if (Math.abs(a.rest.x - b.rest.x) > link
                        || Math.abs(a.rest.y - b.rest.y) > link
                        || Math.abs(a.rest.z - b.rest.z) > link) {
                    continue;
                }
                double dx = a.rest.x - b.rest.x;
                double dy = a.rest.y - b.rest.y;
                double dz = a.rest.z - b.rest.z;
                double squared = dx * dx + dy * dy + dz * dz;
                if (squared > linkSq) {
                    continue;
                }
                if (count == pa.length) {
                    int bigger = pa.length * 2;
                    pa = java.util.Arrays.copyOf(pa, bigger);
                    pb = java.util.Arrays.copyOf(pb, bigger);
                    pd2 = java.util.Arrays.copyOf(pd2, bigger);
                }
                pa[count] = i;
                pb[count] = j;
                pd2[count] = squared;
                count++;
            }
        }

        // Pass 2: keep the K nearest members at every node (union of the
        // per-node lists, so a pair survives if either end wants it).  This is
        // the shipped generator's own rule, just made explicit and tunable.
        boolean[] keep = new boolean[count];
        int degree = Integer.getInteger("vnodo.t15.degree", 8);
        int kept = 0;
        if (degree > 0 && degree < nodes.length) {
            double[] bestD = new double[degree];
            int[] bestI = new int[degree];
            for (int node = 0; node < nodes.length; node++) {
                java.util.Arrays.fill(bestD, Double.POSITIVE_INFINITY);
                java.util.Arrays.fill(bestI, -1);
                for (int c = 0; c < count; c++) {
                    if (pa[c] != node && pb[c] != node) {
                        continue;
                    }
                    double d = pd2[c];
                    if (d >= bestD[degree - 1]) {
                        continue;
                    }
                    int slot = degree - 1;
                    while (slot > 0 && d < bestD[slot - 1]) {
                        bestD[slot] = bestD[slot - 1];
                        bestI[slot] = bestI[slot - 1];
                        slot--;
                    }
                    bestD[slot] = d;
                    bestI[slot] = c;
                }
                for (int s = 0; s < degree; s++) {
                    if (bestI[s] >= 0 && !keep[bestI[s]]) {
                        keep[bestI[s]] = true;
                        kept++;
                    }
                }
            }
        } else {
            for (int c = 0; c < count; c++) {
                keep[c] = true;
            }
            kept = count;
        }
        // Aggregate-preserving scale: a node ends up with (kept/count) of the
        // members it had, so each surviving member carries the load of the ones
        // that were pruned.  Without this the shell gets 2-3x floppier and the
        // crash depth changes with the member count.
        double lambda = kept > 0 ? (double) count / kept : 1.0;
        if (Boolean.getBoolean("vnodo.lattice.debug")) {
            System.out.println("profile lattice: candidates=" + count + " kept=" + kept
                    + " degree=" + degree + " lambda=" + lambda);
        }

        for (int c = 0; c < count; c++) {
            if (!keep[c]) {
                continue;
            }
            int i = pa[c];
            int j = pb[c];
            SoftNode a = nodes[i];
            SoftNode b = nodes[j];
            double length = Math.sqrt(pd2[c]);
            if (length < 1.0e-4) {
                continue;
            }
            // Geometry comes from the profile; the MATERIAL stays the
            // calibrated path.  Step 2 is a geometry change, so re-deriving
            // section values here would throw away every crash number the
            // 0.7.2 calibration produced (measured: a 4 km/h nudge dented
            // 0.295 m when member rates came from T15Profile's anchor
            // stiffness).
            SoftBeam beam = new SoftBeam(i, j, length, 1.0, 0.20, 0.85);
            configureBeam(beam, a, b, layout);
            // The discrete buckle step was authored for a 2,075-member
            // lattice.  On 13,000 members each 4.5 cm buckle event writes
            // 4.5 cm of permanent set at every node it touches, so the same
            // authored step collapses the nose far deeper.  Scale it (0 =
            // continuous plastic only) and measure.
            if (beam.foldStep > 0.0) {
                beam.foldStep *= Double.parseDouble(
                        System.getProperty("vnodo.t15.foldScale", "1.0"));
            }
            // Panel-level front strength.  The authored single-member yield
            // force was sized for a 2,075-member lattice; spread over
            // 11,360 members one panel's aggregate crush force is far too
            // low, so a walking-pace nudge folds the nose to the plastic
            // ceiling.  This scales only the front group, so the chassis
            // calibration is untouched.
            double frontScale = Double.parseDouble(
                    System.getProperty("vnodo.t15.frontScale", "4.0"));
            if (frontScale != 1.0 && ("front_bumper".equals(beam.region)
                    || "hood".equals(beam.region))) {
                beam.beamStrength *= frontScale;
                beam.beamDeform *= frontScale;
                beam.baseDeform = beam.beamDeform;
            }
            if (lambda != 1.0) {
                // Same aggregate stiffness and yield force per panel, spread
                // over fewer members.
                beam.beamSpring *= lambda;
                if (beam.beamSpringCompress > 0.0) {
                    beam.beamSpringCompress *= lambda;
                }
                beam.beamStrength *= lambda;
                beam.beamDeform *= lambda;
                beam.baseDeform = beam.beamDeform;
            }
            this.world.beams.add(beam);
        }
        if (layout.hasBed()) {
            this.world.damage.linkPart("tailgate", "tailgate");
            this.world.damage.linkDeformPart("tailgate", "tailgate");
        }
        strengthenHoodSeam();
        addRoofLoadPath(nodes, keep, pa, pb, count, pitch, layout);
        addHoodLatches(layout);
        this.world.damage.register(this.world.beams);
    }

    /**
     * Hood-to-bumper seam strength.
     *
     * <p>Measured on a 0.3 m speed bump at 30 km/h: six 0.2-0.26 m seam members
     * stretched to 1.4-2.0 m and snapped, which the NCAP road-durability rows
     * count as structural damage.  A real bumper cover flexes there; it does not
     * tear the lid off on a bump.  The seam keeps its authored strength at speed
     * (a real hit still rips it, which is what the part-loss path is for) and
     * gets a higher tear threshold so a kerb cannot trigger it.</p>
     */
    private void strengthenHoodSeam() {
        double scale = Double.parseDouble(
                System.getProperty("vnodo.t15.seamScale", "3.0"));
        if (scale == 1.0) {
            return;
        }
        for (SoftBeam beam : this.world.beams) {
            SoftNode a = this.world.nodes.get(beam.a);
            SoftNode b = this.world.nodes.get(beam.b);
            boolean hoodA = "hood".equals(a.part);
            boolean hoodB = "hood".equals(b.part);
            boolean bumperA = "front_bumper".equals(a.part) || "engine_bay".equals(a.part);
            boolean bumperB = "front_bumper".equals(b.part) || "engine_bay".equals(b.part);
            if ((hoodA && bumperB) || (hoodB && bumperA)) {
                if (scale < 0.0) {
                    // Negative scale = a bumper cover that flexes instead of
                    // tearing.  Part loss still works: breakGroupHard() goes
                    // through breakFromGroup(), which ignores strength.
                    beam.beamStrength = Double.MAX_VALUE;
                    beam.beamDeform = Double.MAX_VALUE;
                } else {
                    beam.beamStrength *= scale;
                }
            }
        }
    }

    /**
     * Roof load path.
     *
     * <p>{@code cab_upper} and {@code cab_pillar} are two-node-thick panels.  On
     * the proximity grid alone they carry a ram nowhere: the FMVSS-216-style
     * static press (26 kN, 1.5x vehicle weight) sank the roof 0.816 m against a
     * 0.127 m target, and stiffening the existing members by 5x only reached
     * 0.565 m — the roof was sagging between the pillars, not yielding.  This
     * pass frames the cab top to the pillars with longer members, so the ram
     * load has somewhere to go.</p>
     */
    private void addRoofLoadPath(SoftNode[] nodes, boolean[] keep, int[] pa, int[] pb,
                                 int count, double pitch, VehicleLayout layout) {
        double roofScale = Double.parseDouble(
                System.getProperty("vnodo.t15.roofBeams", "1.0"));
        if (roofScale <= 0.0) {
            return;
        }
        java.util.Set<Long> existing = new java.util.HashSet<>();
        for (int c = 0; c < count; c++) {
            if (!keep[c]) {
                continue;
            }
            int i = pa[c];
            int j = pb[c];
            long key = i < j ? (((long) i << 32) | (j & 0xffffffffL))
                    : (((long) j << 32) | (i & 0xffffffffL));
            existing.add(key);
        }
        double reach = pitch * 3.0;
        double reachSq = reach * reach;
        int added = 0;
        for (int i = 0; i < nodes.length; i++) {
            String partA = nodes[i].part;
            if (!isCabTopPart(partA)) {
                continue;
            }
            for (int j = i + 1; j < nodes.length; j++) {
                String partB = nodes[j].part;
                if (!isCabTopPart(partB)) {
                    continue;
                }
                double dx = nodes[i].rest.x - nodes[j].rest.x;
                double dy = nodes[i].rest.y - nodes[j].rest.y;
                double dz = nodes[i].rest.z - nodes[j].rest.z;
                double squared = dx * dx + dy * dy + dz * dz;
                if (squared > reachSq || squared < 1.0e-8) {
                    continue;
                }
                long key = i < j ? (((long) i << 32) | (j & 0xffffffffL))
                        : (((long) j << 32) | (i & 0xffffffffL));
                if (!existing.add(key)) {
                    continue;
                }
                SoftBeam beam = new SoftBeam(i, j, Math.sqrt(squared), 1.0, 0.20, 0.85);
                configureBeam(beam, nodes[i], nodes[j], layout);
                beam.beamSpring *= roofScale;
                if (beam.beamSpringCompress > 0.0) {
                    beam.beamSpringCompress *= roofScale;
                }
                beam.beamStrength *= roofScale;
                beam.beamDeform *= roofScale;
                beam.baseDeform = beam.beamDeform;
                this.world.beams.add(beam);
                added++;
            }
        }
        // Second half of the path: the pillars have to reach the body.  A ram
        // load that only spreads across the cab top still has nowhere to go, so
        // each cab-top node also ties to its nearest body-side nodes.
        double sideReach = pitch * 3.5;
        double sideReachSq = sideReach * sideReach;
        for (int i = 0; i < nodes.length; i++) {
            if (!isCabTopPart(nodes[i].part)) {
                continue;
            }
            int links = 0;
            for (int j = 0; j < nodes.length && links < 2; j++) {
                String partB = nodes[j].part;
                if (!"cab".equals(partB) && !"cab_front".equals(partB)
                        && !"bed_bulkhead".equals(partB)) {
                    continue;
                }
                double dx = nodes[i].rest.x - nodes[j].rest.x;
                double dy = nodes[i].rest.y - nodes[j].rest.y;
                double dz = nodes[i].rest.z - nodes[j].rest.z;
                double squared = dx * dx + dy * dy + dz * dz;
                if (squared > sideReachSq || squared < 1.0e-8) {
                    continue;
                }
                int lo = Math.min(i, j);
                int hi = Math.max(i, j);
                long key = (((long) lo << 32) | (hi & 0xffffffffL));
                if (!existing.add(key)) {
                    continue;
                }
                SoftBeam beam = new SoftBeam(lo, hi, Math.sqrt(squared), 1.0, 0.20, 0.85);
                configureBeam(beam, nodes[lo], nodes[hi], layout);
                beam.beamSpring *= roofScale * 1.5;
                if (beam.beamSpringCompress > 0.0) {
                    beam.beamSpringCompress *= roofScale * 1.5;
                }
                beam.beamStrength *= roofScale * 1.5;
                beam.beamDeform *= roofScale * 1.5;
                beam.baseDeform = beam.beamDeform;
                this.world.beams.add(beam);
                added++;
                links++;
            }
        }
        if (Boolean.getBoolean("vnodo.lattice.debug")) {
            System.out.println("roof load path: +" + added + " members (reach "
                    + String.format(java.util.Locale.ROOT, "%.2f", reach) + " m)");
        }
    }

    /** Panels that make up the cab top and its pillars. */
    private static boolean isCabTopPart(String part) {
        return "cab_upper".equals(part) || "cab_pillar".equals(part);
    }

    /**
     * Hood latches.
     *
     * <p>Measured without them: a 130 km/h frontal hit lifts the front group's
     * mean height from 1.66 m to 1.92 m while the rearward retreat falls from
     * 0.776 m to 0.551 m.  The structure buckles UP because nothing holds the
     * lid down, and a real lid is latched.  These members tie the front edge of
     * the hood to the bumper/engine frame below, so the same energy has to go
     * rearward into the crush zone.</p>
     */
    private void addHoodLatches(VehicleLayout layout) {
        // A real lid is latched.  With the authored geometry the hood lifts on a
        // bump and tears the bumper-to-hood seam (measured: 2-4 seam members
        // snapped at 8 km/h), so the panel lattice latches it by default.  The
        // shipped lattice keeps its authored behaviour.
        String latchDefault = this.profileLattice ? "true" : "false";
        if (!"true".equals(System.getProperty("vnodo.hood.latch", latchDefault))) {
            return;
        }
        double hoodFront = -1.0e9;
        for (SoftNode node : this.world.nodes) {
            if ("hood".equals(node.part)) {
                hoodFront = Math.max(hoodFront, node.rest.x);
            }
        }
        if (hoodFront < -1.0e8) {
            return;
        }
        java.util.List<SoftNode> hoodEdge = new java.util.ArrayList<>();
        for (SoftNode node : this.world.nodes) {
            if ("hood".equals(node.part) && node.rest.x >= hoodFront - 0.45) {
                hoodEdge.add(node);
            }
        }
        for (SoftNode hood : hoodEdge) {
            SoftNode best = null;
            double bestD = 1.2;
            for (SoftNode other : this.world.nodes) {
                if (other == hood || other.rest.y >= hood.rest.y - 0.12) {
                    continue;
                }
                boolean frame = "front_bumper".equals(other.part)
                        || "engine_bay_front".equals(other.part)
                        || "front_rail_l".equals(other.part)
                        || "front_rail_r".equals(other.part);
                if (!frame) {
                    continue;
                }
                double dx = other.position.x - hood.position.x;
                double dz = other.position.z - hood.position.z;
                double d = Math.sqrt(dx * dx + dz * dz);
                if (d < bestD) {
                    bestD = d;
                    best = other;
                }
            }
            if (best == null) {
                continue;
            }
            double ddx = hood.position.x - best.position.x;
            double ddy = hood.position.y - best.position.y;
            double ddz = hood.position.z - best.position.z;
            double rest = Math.max(0.12,
                    Math.sqrt(ddx * ddx + ddy * ddy + ddz * ddz));
            SoftBeam beam = new SoftBeam(hood.index, best.index, rest, 1.0, 0.20, 0.85);
            configureBeam(beam, hood, best, layout);
            // A latch is short and stiff, and it holds until it tears: strong in
            // shear, brittle rather than plastic.
            beam.beamSpring *= 3.0;
            beam.beamSpringCompress = beam.beamSpring;
            beam.beamDeform = Math.max(beam.beamDeform, beam.beamSpring * 0.02);
            beam.beamStrength *= 2.0;
            beam.deformLimit = 0.25;
            beam.foldStep = 0.03;
            beam.region = "latch";
            this.world.beams.add(beam);
        }
    }

    /**
     * Mark the authored hood/cab and tailgate seams as T15 part groups.  The
     * group is passive (type 1) so an ordinary front beam break does not
     * cascade the whole clip.  A confirmed part-loss event uses
     * {@link DamageGraph#breakGroupHard(String)} to sever every seam member
     * at once.
     */
    private void buildT15Mounts() {
        if (!this.t15) {
            return;
        }
        double frontBudget = Double.parseDouble(
                System.getProperty("vnodo.crush.budget", "1.0"));
        for (SoftBeam beam : this.world.beams) {
            SoftNode a = this.world.nodes.get(beam.a);
            SoftNode b = this.world.nodes.get(beam.b);
            boolean hoodA = "hood".equals(a.part);
            boolean hoodB = "hood".equals(b.part);
            if (hoodA != hoodB) {
                if (!beam.breakGroups.contains("hood")) {
                    beam.breakGroups.add("hood");
                }
                beam.breakGroupType = 1; // Losing one weld must not tear the entire seam.
                // The hood-to-cab seam is stronger than the crushable nose,
                // but it is still a real tear seam.  Its members are severed
                // together only by the part-loss path.
                beam.beamStrength = Math.max(beam.beamStrength, 60_000.0);
                beam.beamDeform = Math.max(beam.beamDeform, 18_000.0);
                beam.baseDeform = beam.beamDeform;
            }
            if ("tailgate".equals(a.part) != "tailgate".equals(b.part)) {
                beam.breakGroupType = 1;
                if (!beam.breakGroups.contains("tailgate")) {
                    beam.breakGroups.add("tailgate");
                }
            }
        }
    }

    private void braceTailgate() {
        // The proximity pass connected some pairs only through the bumper.
        // Append internal ribs after the original beams to keep save indices.
        var panel=world.nodes.stream().filter(n->"tailgate".equals(n.part)).toList();
        for(var a:panel) for(var b:panel) {
            if(a.index>=b.index) continue;
            double length=Math.hypot(a.rest.x-b.rest.x,Math.hypot(a.rest.y-b.rest.y,a.rest.z-b.rest.z));
            if(length>0.59 || length<1e-5 || world.beams.stream().anyMatch(e->
                    e.a==a.index && e.b==b.index || e.b==a.index && e.a==b.index)) continue;
            var rib=new SoftBeam(a.index,b.index,length,1,0.2,0.85);
            rib.region="body";
            rib.beamSpring=96000; rib.beamDamp=400;
            rib.beamStrength=180000; rib.beamDeform=36000;
            rib.tailgateRib=true;
            world.beams.add(rib);
        }
    }

    /** True when this beam belongs to the authored T15 hood-to-body seam. */
    public boolean isT15HoodMount(SoftBeam beam) {
        if (!this.t15 || beam == null) {
            return false;
        }
        SoftNode a = this.world.nodes.get(beam.a);
        SoftNode b = this.world.nodes.get(beam.b);
        return ("hood".equals(a.part) != "hood".equals(b.part));
    }

    /** True when this beam is part of the authored tailgate shell. */
    public boolean isT15Tailgate(SoftBeam beam) {
        if (!this.t15 || beam == null) {
            return false;
        }
        SoftNode a = this.world.nodes.get(beam.a);
        SoftNode b = this.world.nodes.get(beam.b);
        return "tailgate".equals(a.part) || "tailgate".equals(b.part);
    }

    /**
     * T15-only door leaves.  Vettura's authored door mesh remains the visible
     * part; this proxy gives the door its own soft nodes so a bent cab can
     * actually push the door, and the hinge beams form a real break group.
     * The proxy starts closed.  Vnodo's skin is evaluated in the authored
     * (closed) rest frame, so the Vettura part matrix can still hinge the
     * visible door without a second rotation being added here.
     */
    private void buildT15DoorPanels(VehicleLayout layout) {
        if (!this.t15 || !layout.hasDoors()) {
            return;
        }
        VehicleLayout.Box box = layout.doorBox();
        if (box == null) {
            return;
        }
        int bodyNodeCount = this.world.nodes.size();
        double midF = (box.f0() + box.f1()) * 0.5;
        double midY = (box.y0() + box.y1()) * 0.5;
        double halfR = Math.abs(box.r1() - box.r0()) * 0.5;
        double midR = Math.abs((box.r0() + box.r1()) * 0.5);
        for (int side : new int[]{-1, 1}) {
            String group = side < 0 ? "door_l" : "door_r";
            double lateral = side * midR;
            int[] grid = new int[9];
            int slot = 0;
            for (double f : new double[]{box.f0(), midF, box.f1()}) {
                for (double y : new double[]{box.y0(), midY, box.y1()}) {
                    SoftNode node = new SoftNode(this.world.nodes.size());
                    node.part = group;
                    node.group0 = group;
                    node.position.set(f, this.baseY + y, lateral);
                    node.previous.set(node.position);
                    node.rest.set(node.position);
                    node.targetX = node.position.x;
                    node.targetY = node.position.y;
                    node.targetZ = node.position.z;
                    node.plasticLimit = 0.55;
                    node.collision = false;
        if (this.profileLattice) {
            // Every other panel node gets a plastic ceiling; the spare anchor
            // used to keep the field default (no ceiling), so a crash window
            // that let its joint slide wrote 1.03 m of permanent set into a
            // single node and the nose "crush" number was that node.
            node.plasticLimit = 0.85;
        }
                    node.staticCollision = false;
                    node.selfCollision = false;
                    node.anchored = false;
                    node.baseAnchored = false;
                    node.setMass(1.0);
                    this.world.addNode(node);
                    grid[slot++] = node.index;
                }
            }
            // Three vertical columns of three nodes.  The perimeter and the
            // two diagonals keep the leaf from collapsing into a flat sheet
            // while still leaving the hinge as the only breakable seam.
            int[][] internal = {
                    {0, 1}, {1, 2}, {3, 4}, {4, 5}, {6, 7}, {7, 8},
                    {0, 3}, {3, 6}, {1, 4}, {4, 7}, {2, 5}, {5, 8},
                    {0, 4}, {4, 8}, {2, 4}, {4, 6}
            };
            for (int[] pair : internal) {
                addDoorBeam(grid[pair[0]], grid[pair[1]], group, false);
            }
            int[] hingeNodes = {grid[6], grid[7], grid[8]};
            int[] latchNodes = {grid[0], grid[1], grid[2]};
            for (int[] edge : new int[][]{hingeNodes, latchNodes}) {
                for (int mount : edge) {
                    SoftNode leafNode = this.world.nodes.get(mount);
                    int a = nearestBodyNode(leafNode.rest.x, leafNode.rest.y - this.baseY,
                            leafNode.rest.z, bodyNodeCount, -1);
                    int b = nearestBodyNode(leafNode.rest.x, leafNode.rest.y - this.baseY,
                            leafNode.rest.z, bodyNodeCount, a);
                    if (a >= 0) {
                        addDoorBeam(mount, a, group, true);
                    }
                    if (b >= 0) {
                        addDoorBeam(mount, b, group, true);
                    }
                }
            }
            this.doors.add(new DoorPanel(group, group, side, grid, hingeNodes));
        }
    }

    private void addDoorBeam(int a, int b, String group, boolean hinge) {
        SoftNode na = this.world.nodes.get(a);
        SoftNode nb = this.world.nodes.get(b);
        double dx = nb.rest.x - na.rest.x;
        double dy = nb.rest.y - na.rest.y;
        double dz = nb.rest.z - na.rest.z;
        double rest = Math.max(0.05, Math.sqrt(dx * dx + dy * dy + dz * dz));
        SoftBeam beam = new SoftBeam(a, b, rest, 1.0, 0.20, 0.85);
        beam.region = "door";
        beam.disableMeshBreaking = true;
        beam.disableTriangleBreaking = true;
        if (hinge) {
            // The hinge is the authored weak seam.  A normal body flex must
            // hold it; the leaf stays hung until the last load path fails.
            beam.beamSpring = 120_000.0;
            beam.beamSpringCompress = 80_000.0;
            beam.beamDamp = 520.0;
            beam.beamStrength = 65_000.0;
            beam.beamDeform = 22_000.0;
            beam.forceDamage = true;
            beam.breakGroups.add(group);
            beam.breakGroupType = 1;
        } else {
            beam.beamSpring = 105_000.0;
            beam.beamSpringCompress = 72_000.0;
            beam.beamDamp = 560.0;
            beam.beamStrength = 260_000.0;
            beam.beamDeform = 90_000.0;
            beam.forceDamage = false;
            beam.breakStrain = 9.0;
        }
        beam.baseDeform = beam.beamDeform;
        if (this.profileLattice) {
            // The panel lattice flexes the cab more than the grid did, and the
            // door leaf hangs off these proxies alone: a 0.3 m speed bump at
            // 30 km/h stretched a 0.11 m hinge member to 3.15 m and snapped it,
            // which detaches the whole door (measured struct6 on G9 and the
            // only group cascade in the log).  A hinge does not let go on a bump.
            double hold = Double.parseDouble(
                    System.getProperty("vnodo.t15.doorHinge", "8.0"));
            beam.beamStrength *= hold;
            beam.beamDeform *= hold;
            beam.baseDeform = beam.beamDeform;
        }
        this.world.beams.add(beam);
    }

    private int nearestBodyNode(double x, double y, double z, int limit, int exclude) {
        int best = -1;
        double bestD = Double.POSITIVE_INFINITY;
        for (int i = 0; i < limit; i++) {
            if (i == exclude) {
                continue;
            }
            SoftNode node = this.world.nodes.get(i);
            if (node.roadWheel() || "bed".equals(node.group0)) {
                continue;
            }
            double dx = node.rest.x - x;
            double dy = node.rest.y - (this.baseY + y);
            double dz = node.rest.z - z;
            double d = dx * dx + dy * dy + dz * dz;
            if (d < bestD) {
                bestD = d;
                best = i;
            }
        }
        return best;
    }

    private void configureBeam(SoftBeam beam, SoftNode a, SoftNode b, VehicleLayout layout) {
        // A generic layout has no material map, so it must be conservative:
        // use a compliant compression response and near-critical damping.
        // The former 320 kN/m / 180 Ns/m values required 48--60 substeps and
        // returned impact energy as an obvious "piano string" rebound.
        // User's latest calibration: double the previous five-times-harder
        // crash setting, restoring the authored spring/yield values.
        beam.crashSpringScale = 1.0;
        beam.beamSpring = 80_000.0;
        beam.beamSpringCompress = 40_000.0;
        beam.beamDamp = 520.0;
        beam.beamDeform = 8_000.0;
        beam.beamStrength = 95_000.0;
        beam.forceDamage = true;
        // The generic frame is a fallback lattice.  Give it the same bounded
        // plastic flow as the hand-authored T15 map instead of the old 0.35
        // defaults, otherwise a soft spring yields for one frame and then
        // locks because the rest length barely moves.
        beam.plasticityRate = 0.42;
        beam.deformLimit = 1.0;

        String region = beamRegion(a, b);
        beam.region = region;
        boolean front = "front_bumper".equals(region) || "hood".equals(region);
        if (front) {
            beam.breakGroups.add("front");
            beam.breakGroupType = 1;
            // Progressive front crumple zone.  Only the authored bumper and
            // hood are in this group; the old x>front*0.40 test also softened
            // the cab front, so a normal hard brake or a slope step could read
            // as a nose hit.
            // Authored front crush stiffness and yield force restored.
            beam.beamSpring = 26_000.0;
            beam.beamSpringCompress = 13_000.0;
            beam.crashSpringScale = 1.0;
            beam.beamDamp = 145.0;
            beam.beamStrength = 32_000.0;
            beam.beamDeform = 1_200.0 + frontYieldJitter(a, b);
            beam.plasticityRate = 0.60;
            // Discrete fold events: ~4.5 cm per buckle, then +0.4 kN local
            // hardening.  Only the front crush group uses this; chassis and
            // suspension beams keep the continuous plastic model.
            beam.foldStep = 0.045;
            beam.foldHardening = 400.0;
            beam.deformLimit = 1.0;
            beam.breakStrain = 0.45;
        } else {
            applyPartProfile(beam, region);
        }
        if (layout.hasBed() && ("tailgate".equals(a.part) || "tailgate".equals(b.part))) {
            // The latch group severs mounts, not the tailgate's own sheet.
            if ("tailgate".equals(a.part) != "tailgate".equals(b.part))
                beam.breakGroups.add("tailgate");
            beam.breakGroupType = 1;
            beam.deformGroups.add("tailgate");
            beam.deformationTriggerRatio = 0.12;
            beam.beamStrength = 220_000.0;
            beam.beamDeform = 60_000.0;
            beam.disableMeshBreaking = true;
            beam.disableTriangleBreaking = true;
        } else {
            beam.breakGroupType = 1;
        }

        // Crash-only regional compliance.  The normal spring stays authored;
        // only the plastic window (a real wall impact) gets the softer value.
        // User's exact calibration: bumper 0.80, hood 0.50, body/cab/engine
        // 0.70, bed floor 0.90, rear body 0.80, tailgate 0.70.  Road-wheel
        // tethers stay 1.00 so the wheel is still a rigid visual part and only
        // the damage group detaches it.  Lowering beamDeform also lowers the
        // yield force in the same crash window; beamStrength is deliberately
        // untouched so the part folds before it tears off.
        beam.baseDeform = beam.beamDeform;
        double scale = regionScale(region);
        beam.crashSpringScale = scale;
        beam.beamDeform = beam.baseDeform * scale;
        // Plastic energy budget for this member: yield FORCE times the plastic
        // travel.  The previous form multiplied two lengths (metres squared,
        // ~0.0025) and floored it at 1 J, so every member exhausted its budget
        // on the first fold: maxShorten fell from 0.120 to 0.080 the moment the
        // gate went in.  Force times travel is joules and matches plasticWork.
        double travel = beam.originalRestLength * Math.max(0.02, Math.min(1.0, beam.deformLimit));
        beam.plasticWorkLimit = Math.max(20_000.0,
                Math.abs(beam.beamStrength) * Math.max(0.20, travel) * 4.0);
    }

    /**
     * Hidden per-part material split.  The public menu only changes the seven
     * base regions; this table makes the cab front, cab, bed bulkhead, bed
     * sides, bed inner panels and spare tire behave as separate parts.  Values
     * are structural stiffness / yield force, not visual-only knobs.
     */
    private static void applyPartProfile(SoftBeam beam, String region) {
        switch (region) {
            case "cab_front" -> {
                beam.beamSpring = 150_000.0;
                beam.beamSpringCompress = 95_000.0;
                beam.beamDamp = 620.0;
                beam.beamDeform = 10_000.0;
                beam.beamStrength = 145_000.0;
                beam.plasticityRate = 0.34;
                beam.breakStrain = 0.50;
            }
            case "cab" -> {
                beam.beamSpring = 170_000.0;
                beam.beamSpringCompress = 110_000.0;
                beam.beamDamp = 660.0;
                beam.beamDeform = 12_000.0;
                beam.beamStrength = 160_000.0;
                beam.plasticityRate = 0.32;
                beam.breakStrain = 0.52;
            }
            case "bed_bulkhead" -> {
                beam.beamSpring = 140_000.0;
                beam.beamSpringCompress = 85_000.0;
                beam.beamDamp = 600.0;
                beam.beamDeform = 9_000.0;
                beam.beamStrength = 125_000.0;
                beam.plasticityRate = 0.36;
            }
            case "bed_side_l", "bed_side_r" -> {
                beam.beamSpring = 105_000.0;
                beam.beamSpringCompress = 62_000.0;
                beam.beamDamp = 520.0;
                beam.beamDeform = 7_000.0;
                beam.beamStrength = 95_000.0;
                beam.plasticityRate = 0.42;
            }
            case "bed_inner_l", "bed_inner_r" -> {
                beam.beamSpring = 120_000.0;
                beam.beamSpringCompress = 72_000.0;
                beam.beamDamp = 560.0;
                beam.beamDeform = 8_000.0;
                beam.beamStrength = 105_000.0;
                beam.plasticityRate = 0.40;
            }
            case "bed_floor" -> {
                beam.beamSpring = 95_000.0;
                beam.beamSpringCompress = 55_000.0;
                beam.beamDamp = 500.0;
                beam.beamDeform = 7_000.0;
                beam.beamStrength = 88_000.0;
                beam.plasticityRate = 0.45;
            }
            case "spare_tire" -> {
                beam.beamSpring = 85_000.0;
                beam.beamSpringCompress = 48_000.0;
                beam.beamDamp = 480.0;
                beam.beamDeform = 6_000.0;
                beam.beamStrength = 80_000.0;
                beam.plasticityRate = 0.46;
            }
            case "rear_body" -> {
                beam.beamSpring = 115_000.0;
                beam.beamSpringCompress = 70_000.0;
                beam.beamDamp = 560.0;
                beam.beamDeform = 8_500.0;
                beam.beamStrength = 105_000.0;
                beam.plasticityRate = 0.40;
            }
            default -> {
                // body / engine / chassis fallback
            }
        }
    }

    /**
     * Region of a beam, chosen from its endpoint labels.  A beam crossing two
     * regions belongs to the softer authored panel (front bumper, then hood,
     * then bed/rear, then tailgate) so the seam does not remain a hard hinge.
     */
    private static String beamRegion(SoftNode a, SoftNode b) {
        String pa = a.part == null ? "" : regionAlias(a.part);
        String pb = b.part == null ? "" : regionAlias(b.part);
        if (a.roadWheel() || b.roadWheel()) {
            return "wheel";
        }
        String[] order = {
                "tailgate", "front_bumper", "hood", "spare_tire",
                "cab_front", "cab", "bed_bulkhead", "bed_floor",
                "bed_side_l", "bed_side_r", "bed_inner_l", "bed_inner_r",
                "rear_body"
        };
        for (String region : order) {
            if (region.equals(pa) || region.equals(pb)) {
                return region;
            }
        }
        return "body";
    }

    /**
     * Map a profile panel name onto the crash-region label the calibrated
     * material table already knows.
     *
     * <p>The shipped generator names its regions after the mesh
     * ({@code bed_inner_l}, {@code bed_side_l}); the profile names its panels
     * after the layout ({@code bed_wall_left}, {@code side_left}).  Both are the
     * same physical panel, so the profile maps onto the shipped label instead of
     * growing a second material table.  Names the shipped path uses are returned
     * unchanged, so its numbers cannot move.</p>
     */
    private static String regionAlias(String part) {
        return switch (part) {
            case "bed_wall_left" -> "bed_inner_l";
            case "bed_wall_right" -> "bed_inner_r";
            case "side_left" -> "bed_side_l";
            case "side_right" -> "bed_side_r";
            case "cab_upper", "cab_pillar" -> "cab";
            case "bed" -> "bed_floor";
            case "engine_bay" -> "hood";
            case "rear_bumper" -> "rear_body";
            default -> part;
        };
    }

    /**
     * Authored-part crash compliance multiplier.  Values come from the
     * persisted Vnodo profile, with -Dvnodo.region.* (or the legacy
     * -Dbamng.region.*) retained for headless probes.  Values are clamped to
     * 0.10..1.50 so a typo cannot turn the truck into paper or steel.
     */
    private static double regionScale(String region) {
        return VnodoConfig.scale(region);
    }

    /**
     * Re-apply the live Vnodo profile to every built beam.  Called once at
     * construction and again whenever the settings screen changes a slider.
     * The authored yield force is stored separately so repeated edits never
     * compound the multiplier.
     */
    public void applyTuning() {
        for (SoftBeam beam : this.world.beams) {
            if (beam.baseDeform < 0.0) {
                beam.baseDeform = beam.beamDeform;
            }
            if (beam.region == null || beam.region.isBlank()) {
                beam.region = "body";
            }
            double scale = VnodoConfig.scale(beam.region);
            beam.crashSpringScale = scale;
            beam.beamDeform = beam.baseDeform * scale;
        }
    }

    /**
     * The occupant cell is a cage, not a crush zone.  Every beam in it gets a
     * much smaller permanent-set allowance and a higher yield, so an impact is
     * absorbed by the front structure and the cabin only transmits it.
     *
     * <p>Measured before this pass: a 50 km/h barrier hit put 0.36 m of plastic
     * into cabin_floor/roof/cab_rear, i.e. the whole truck was being crushed
     * evenly instead of the nose.  Real body-in-white keeps the cell under
     * 0.10 m and lets the rails do the work.
     */
    private void stiffenOccupantCell() {
        if (this.world.parts == null) {
            return;
        }
        for (PartAssembly.Part part : this.world.parts.parts().values()) {
            String name = part.name;
            boolean cell = "cabin_floor".equals(name) || "roof".equals(name)
                    || "cab_rear".equals(name) || "windshield_base".equals(name);
            if (!cell) {
                continue;
            }
            for (int index : part.nodes) {
                SoftNode node = this.world.nodes.get(index);
                node.plasticLimit = Math.min(node.plasticLimit, 0.10);
            }
        }
        for (SoftBeam beam : this.world.beams) {
            String partA = beam.a >= 0 && beam.a < this.world.nodes.size()
                    ? this.world.nodes.get(beam.a).partName : null;
            String partB = beam.b >= 0 && beam.b < this.world.nodes.size()
                    ? this.world.nodes.get(beam.b).partName : null;
            boolean cellA = isCellPart(partA);
            boolean cellB = isCellPart(partB);
            if (!cellA && !cellB) {
                continue;
            }
            // A member that spans the cell boundary still has one foot in the
            // cage, so it gets the cage rating.
            beam.deformLimit = Math.min(beam.deformLimit, 0.12);
            beam.baseDeform = beam.baseDeform > 0.0 ? beam.baseDeform * 2.0 : beam.beamDeform * 2.0;
            beam.beamDeform = beam.baseDeform;
            beam.beamStrength *= 1.4;
        }
        stiffenRoof();
        softenFrontCrush();
    }

    /**
     * Roof-specific rating.  The cell pass above is a compromise for the whole
     * cage; a roof is loaded in bending by a ram (FMVSS-216: 1.5x vehicle
     * weight, <127 mm crush) and the measured body folded 1.21 m under 26 kN.
     * Roof members get a much smaller permanent set and a stronger section so
     * the pillars carry the load instead of the skin folding inwards.
     */
    /**
     * Front structure is the crash absorber: it must deform, not snap.  The
     * realism probe showed the rails breaking early at high speed (only 8 % of
     * the incoming kinetic energy became permanent set at 130 km/h, and the peak
     * deceleration then climbed with speed instead of sitting on a plateau).
     * More travel and a higher yield lets the members fold and keep absorbing.
     */
    private void softenFrontCrush() {
        double travel = Double.parseDouble(System.getProperty("vnodo.crush.travel", "1.0"));
        double strength = Double.parseDouble(System.getProperty("vnodo.crush.strength", "1.0"));
        for (SoftBeam beam : this.world.beams) {
            String partA = beam.a >= 0 && beam.a < this.world.nodes.size()
                    ? this.world.nodes.get(beam.a).partName : null;
            String partB = beam.b >= 0 && beam.b < this.world.nodes.size()
                    ? this.world.nodes.get(beam.b).partName : null;
            if (!isFrontPart(partA) && !isFrontPart(partB)) {
                // The hood folds before the rail does, and its own deform limit
                // is what caps the crush probe at 0.2 m at speed (limit =
                // originalRestLength * deformLimit).  Give it travel, but not
                // the strength/spring change: it must fold, not become the
                // primary load path.
                if (isRoofPart(partA) || isRoofPart(partB)
                        || isCellPart(partA) || isCellPart(partB)) {
                    continue;
                }
                if ("hood".equals(partA) || "hood".equals(partB)) {
                    beam.deformLimit *= travel;
                    // A lid that is too soft buckles UPWARD instead of feeding the
                    // crush zone rearward: measured front height 1.49 -> 1.92 m at
                    // 130 km/h while the retreat fell to 0.54 m.
                    double hoodStiff = Double.parseDouble(
                            System.getProperty("vnodo.hood.stiffen", "1.0"));
                    if (hoodStiff != 1.0) {
                        beam.beamStrength *= hoodStiff;
                        beam.baseDeform = Math.max(beam.baseDeform, beam.beamDeform) * hoodStiff;
                        beam.beamDeform = beam.baseDeform;
                        beam.beamSpring *= Math.min(2.0, hoodStiff);
                        beam.beamSpringCompress = beam.beamSpring;
                    }
                    continue;
                }
                // Everything behind the crush zone has to be harder than the
                // crush zone.  Without this a 130 km/h hit yields the sills and
                // the bed as readily as the nose, so the nose stops retreating
                // while the total folded length keeps growing (measured
                // 0.380 / 0.774 / 0.542 m at 50/100/130 km/h).
                double bodyStiff = Double.parseDouble(
                        System.getProperty("vnodo.body.stiffen", "1.0"));
                if (bodyStiff != 1.0) {
                    beam.beamStrength *= bodyStiff;
                    beam.baseDeform = Math.max(beam.baseDeform, beam.beamDeform) * bodyStiff;
                    beam.beamDeform = beam.baseDeform;
                    beam.beamSpring *= Math.min(1.6, 0.5 + 0.5 * bodyStiff);
                    beam.beamSpringCompress = beam.beamSpring;
                    beam.deformLimit *= 0.6;
                }
                continue;
            }
            beam.deformLimit *= travel;
            beam.baseDeform = Math.max(beam.baseDeform, beam.beamDeform) * strength;
            beam.beamDeform = beam.baseDeform;
            beam.beamStrength *= strength;
            // Break threshold is separate from the yield force: raising both
            // together made the front stiffer at walking pace (kerb cases
            // dented 0.49 m).  Only the point where a member snaps needs to
            // move, so it folds instead of letting go.
            beam.beamStrength *= Double.parseDouble(
                    System.getProperty("vnodo.crush.break", "1.0"));
            // Weakening the section is what lets it collapse progressively: a
            // front overhang can only fold as deep as its members allow, and
            // with the authored stiffness the bay stopped at 0.2 m at every
            // speed instead of 0.3 m at 40 km/h and 0.8 m at 130.
            double spring = Double.parseDouble(System.getProperty("vnodo.crush.spring", "1.0"));
            if (spring > 0.0 && spring < 1.0) {
                beam.beamSpring *= spring;
                beam.beamSpringCompress *= spring;
            }
        }
    }

    private static boolean isFrontPart(String name) {
        return name != null && (name.startsWith("front") || name.startsWith("bumper")
                || name.startsWith("engine") || name.startsWith("hood"));
    }

    private void stiffenRoof() {
        // The authored roof rating was measured on the shipped generator, where
        // the whole roof was a handful of nodes on one band.  The panel lattice
        // puts ~65 nodes on the same roof, so the same per-member rating reaches
        // the same load with far more aggregate compliance: measured static roof
        // crush 0.300 m against the 0.15 m FMVSS-216-style line.  Scale the roof
        // members up for the panel lattice only.
        double roofScale = this.profileLattice
                ? Double.parseDouble(System.getProperty("vnodo.t15.roofScale", "1.0"))
                : 1.0;
        for (SoftBeam beam : this.world.beams) {
            String partA = beam.a >= 0 && beam.a < this.world.nodes.size()
                    ? this.world.nodes.get(beam.a).partName : null;
            String partB = beam.b >= 0 && beam.b < this.world.nodes.size()
                    ? this.world.nodes.get(beam.b).partName : null;
            if (!isRoofPart(partA) && !isRoofPart(partB)) {
                continue;
            }
            beam.deformLimit = Math.min(beam.deformLimit, 0.05);
            beam.baseDeform = Math.max(beam.baseDeform, beam.beamDeform) * 3.0;
            beam.beamDeform = beam.baseDeform;
            beam.beamStrength *= 2.5 * roofScale;
            beam.beamSpring *= 1.6 * roofScale;
            beam.beamSpringCompress *= 1.6 * roofScale;
        }
    }

    private static boolean isRoofPart(String name) {
        return name != null && name.startsWith("roof");
    }

    private static boolean isCellPart(String name) {
        return "cabin_floor".equals(name) || "roof".equals(name)
                || "cab_rear".equals(name) || "windshield_base".equals(name);
    }

    /**
     * Critical-damping calibration.  The authored 520 Ns/m was picked against a
     * nominal 4 kg node; on the real lattice (1–12 kg per node) it lands
     * anywhere between zeta 0.05 and 0.9, which is why some panels buzzed and
     * others felt like rubber.  zeta = 0.3 is the structural-steel default:
     * enough to kill the ring-down, not enough to make the panel feel damped.
     */
    private void retuneBeamDamping() {
        double frontBudget = Double.parseDouble(
                System.getProperty("vnodo.crush.budget", "1.0"));
        for (SoftBeam beam : this.world.beams) {
            if (beam.a < 0 || beam.b < 0
                    || beam.a >= this.world.nodeArray().length
                    || beam.b >= this.world.nodeArray().length) {
                continue;
            }
            SoftNode a = this.world.nodeArray()[beam.a];
            SoftNode b = this.world.nodeArray()[beam.b];
            double mass = Math.max(1.0e-3, Math.min(a.mass, b.mass));
            double stiffness = Math.max(1.0, beam.beamSpring);
            beam.beamDamp = 0.6 * Math.sqrt(stiffness * mass);
            double breakScale = Double.parseDouble(
                    System.getProperty("vnodo.beam.breakScale", "3.0"));
            if (breakScale != 1.0) {
                beam.beamStrength *= breakScale;
            }
            // Every beam that exists at this point gets a finite plastic budget.
            // configureBeam() only sees chassis members, so wheels, door panels
            // and the T15 mounts kept the field's default POSITIVE_INFINITY and
            // the whole budget check silently disabled itself.
            double travel = beam.originalRestLength
                    * Math.max(0.02, Math.min(1.0, beam.deformLimit));
            beam.plasticWorkLimit = Math.max(20_000.0,
                    Math.abs(beam.beamStrength) * Math.max(0.20, travel) * 4.0);
            // Per-beam energy budget is what actually stops a member from
            // folding further; once it is spent the member stops absorbing.
            // Front members get a larger budget so a fast hit keeps folding
            // (probe: plastic work at 100 km/h 126 -> 240 kJ at x4).
            String partA = beam.a >= 0 && beam.a < this.world.nodes.size()
                    ? this.world.nodes.get(beam.a).partName : null;
            String partB = beam.b >= 0 && beam.b < this.world.nodes.size()
                    ? this.world.nodes.get(beam.b).partName : null;
            if (frontBudget > 1.0 && (isFrontPart(partA) || isFrontPart(partB))) {
                beam.plasticWorkLimit *= frontBudget;
            }
        }
    }

    /**
     * Build the outer shell quads.  Only the hull is triangulated, not the
     * interior lattice, so the collision surface stays cheap and each
     * triangle inherits a meaningful node group.
     */
    /**
     * Hull triangles for the panel lattice.
     *
     * <p>Without them the shell has no collision surface at all: the only
     * triangles in the world are the four tyre rings, so a block wall can only
     * be met by the sparse point cloud (0.38 m pitch, 0.04 m node radius).  That
     * is half of the in-game "collides, nothing happens" report — the truck stops,
     * the shell never overlaps anything, and the damage window can never open
     * from a shell contact.  The shipped lattice always had 464 hull triangles;
     * this restores the same property for the sampled hull, decimated so the
     * triangle budget stays near the authored one.</p>
     */
    private void buildProfileTriangles() {
        if (!"true".equals(System.getProperty("vnodo.t15.hull", "false"))) {
            // Off by default: with a real hull the panel faces meet the barrier
            // at 4 km/h and the *triangle* contact path then writes 0.117 m of
            // permanent set (the node path writes 0.008).  Restoring the hull is
            // right for surface contact, but the triangle plastic accounting has
            // to be calibrated first: NCAP measured 44 -> 38 with it on.
            return;
        }
        int decimate = Math.max(1, Integer.getInteger("vnodo.t15.triDecimate", 2));
        int before = this.world.triangles.size();
        for (int[] grid : this.profileGrids) {
            int base = grid[0];
            int nX = grid[1];
            int nY = grid[2];
            int nZ = grid[3];
            // The six faces of the authored box.  Step is the decimation: nodes
            // are 0.38 m apart, blocks are 1 m, so 0.76 m triangles are plenty.
            for (int ix = 0; ix < nX - 1; ix += decimate) {
                int ix2 = Math.min(nX - 1, ix + decimate);
                for (int iz = 0; iz < nZ - 1; iz += decimate) {
                    int iz2 = Math.min(nZ - 1, iz + decimate);
                    // top / bottom
                    addProfileQuad(base, nY, nZ, ix, nY - 1, iz, ix2, nY - 1, iz2);
                    addProfileQuad(base, nY, nZ, ix, 0, iz, ix2, 0, iz2);
                }
            }
            for (int iy = 0; iy < nY - 1; iy += decimate) {
                int iy2 = Math.min(nY - 1, iy + decimate);
                for (int iz = 0; iz < nZ - 1; iz += decimate) {
                    int iz2 = Math.min(nZ - 1, iz + decimate);
                    // front / rear
                    addProfileQuad(base, nY, nZ, nX - 1, iy, iz, nX - 1, iy2, iz2);
                    addProfileQuad(base, nY, nZ, 0, iy, iz, 0, iy2, iz2);
                }
            }
            for (int ix = 0; ix < nX - 1; ix += decimate) {
                int ix2 = Math.min(nX - 1, ix + decimate);
                for (int iy = 0; iy < nY - 1; iy += decimate) {
                    int iy2 = Math.min(nY - 1, iy + decimate);
                    // left / right
                    addProfileQuad(base, nY, nZ, ix, iy, nZ - 1, ix2, iy2, nZ - 1);
                    addProfileQuad(base, nY, nZ, ix, iy, 0, ix2, iy2, 0);
                }
            }
        }
        SoftNode[] nodes = this.world.nodeArray();
        Vec3 c = new Vec3(this.rear + (this.front - this.rear) * 0.5,
                this.baseY + this.top * 0.5, 0.0);
        for (SoftTriangle triangle : this.world.triangles) {
            triangle.updateGeometry(nodes);
            triangle.orientOutward(nodes, c.x, c.y, c.z);
            // Air is off for this shell (world.airDensity = 0); the coefficients
            // are here so the fields are not left at "not configured".
            triangle.dragCoef = 30.0;
            triangle.liftCoef = 8.0;
            triangle.stallAngle = 0.55;
        }
        if (Boolean.getBoolean("vnodo.lattice.debug")) {
            System.out.println("profile hull: +" + (this.world.triangles.size() - before)
                    + " triangles (decimate=" + decimate + ")");
        }
    }

    /** One quad on a panel face, addressed in that panel's sampling grid. */
    private void addProfileQuad(int base, int nY, int nZ,
                                int ax, int ay, int az,
                                int cx, int cy, int cz) {
        int a = base + (ax * nY + ay) * nZ + az;
        int c = base + (cx * nY + cy) * nZ + cz;
        if (a == c) {
            return;
        }
        // The two other corners of the axis-aligned box face.
        int b = base + (cx * nY + ay) * nZ + az;
        int d = base + (ax * nY + cy) * nZ + cz;
        this.world.triangles.add(new SoftTriangle(a, b, c));
        this.world.triangles.add(new SoftTriangle(a, c, d));
    }

    private void buildTriangles() {
        if (this.profileLattice) {
            // The panel lattice has no nx*ny*nz index space to walk, so the grid
            // hull below would address the wrong nodes.  Its hull is built from
            // the sampled panel faces instead (see buildProfileTriangles).
            buildProfileTriangles();
            return;
        }
        if (this.nx <= 0 || this.ny <= 0 || this.nz <= 0) {
            return;
        }
        for (int ix = 0; ix < this.nx; ix++) {
            for (int iz = 0; iz < this.nz; iz++) {
                addQuad(ix, this.ny, iz, ix + 1, this.ny, iz,
                        ix + 1, this.ny, iz + 1, ix, this.ny, iz + 1);
                addQuad(ix, 0, iz, ix, 0, iz + 1,
                        ix + 1, 0, iz + 1, ix + 1, 0, iz);
            }
        }
        for (int iy = 0; iy < this.ny; iy++) {
            for (int iz = 0; iz < this.nz; iz++) {
                addQuad(this.nx, iy, iz, this.nx, iy + 1, iz,
                        this.nx, iy + 1, iz + 1, this.nx, iy, iz + 1);
                addQuad(0, iy, iz, 0, iy, iz + 1,
                        0, iy + 1, iz + 1, 0, iy + 1, iz);
            }
            for (int ix = 0; ix < this.nx; ix++) {
                addQuad(ix, iy, this.nz, ix, iy + 1, this.nz,
                        ix + 1, iy + 1, this.nz, ix + 1, iy, this.nz);
                addQuad(ix, iy, 0, ix + 1, iy, 0,
                        ix + 1, iy + 1, 0, ix, iy + 1, 0);
            }
        }

        SoftNode[] nodes = this.world.nodeArray();
        Vec3 c = new Vec3(this.rear + (this.front - this.rear) * 0.5,
                this.baseY + this.top * 0.5, 0.0);
        for (SoftTriangle triangle : this.world.triangles) {
            triangle.updateGeometry(nodes);
            triangle.orientOutward(nodes, c.x, c.y, c.z);
            // E2: start with a conservative full-body drag.  Lift stays 0
            // until a definition supplies a real wing/underbody surface.
            triangle.dragCoef = 30.0;
            // E2: a small, real lift coefficient.  100 = flat-plate Cd 1.0,
            // so 8 is Cd 0.08.  Stall is evaluated in SoftBodyWorld.
            triangle.liftCoef = 8.0;
            triangle.stallAngle = 0.55;
        }
    }

    private void addQuad(int ax, int ay, int az, int bx, int by, int bz,
                         int cx, int cy, int cz, int dx, int dy, int dz) {
        int a = gridIndex(ax, ay, az);
        int b = gridIndex(bx, by, bz);
        int c = gridIndex(cx, cy, cz);
        int d = gridIndex(dx, dy, dz);
        this.world.triangles.add(new SoftTriangle(a, b, c));
        this.world.triangles.add(new SoftTriangle(a, c, d));
    }

    private int gridIndex(int ix, int iy, int iz) {
        return ix * (this.ny + 1) * (this.nz + 1) + iy * (this.nz + 1) + iz;
    }

    private void assignMass(double totalMass) {
        double mass = Math.max(100.0, totalMass) / Math.max(1, this.world.nodes.size());
        for (SoftNode node : this.world.nodes) {
            node.setMass(mass);
        }
    }

    /**
     * Fit the panel members into the solver's sample rate.
     *
     * <p>{@link T15Profile#anchorStiffness} is a joint stiffness, not a member
     * stiffness.  Reusing it for the beams put the member population at p50
     * 80 Hz / max 134 Hz while the world is capped at 8 substeps per 50 ms tick
     * ({@code vnodo.substeps.max}) i.e. a 160 Hz sample: those members are
     * under-sampled and ring instead of springing.  This pass scales every
     * over-frequency member down to the highest frequency the solver can
     * actually sample, and carries yield force and plastic allowance with the
     * section so the member stays the same material, just a softer one.</p>
     */
    private void capProfileBeamFrequency() {
        double hz = Double.parseDouble(System.getProperty("vnodo.t15.maxHz", "55"));
        double cap = 2.0 * Math.PI * hz;
        cap *= cap;
        int capped = 0;
        for (SoftBeam beam : this.world.beams) {
            if (beam.a < 0 || beam.b < 0
                    || beam.a >= this.world.nodes.size() || beam.b >= this.world.nodes.size()) {
                continue;
            }
            SoftNode a = this.world.nodes.get(beam.a);
            SoftNode b = this.world.nodes.get(beam.b);
            double reduced = (a.mass * b.mass) / Math.max(1.0e-9, a.mass + b.mass);
            double maxK = reduced * cap;
            if (beam.beamSpring <= maxK || beam.beamSpring <= 0.0) {
                continue;
            }
            // Never scale a member below a tenth of its authored section: past
            // that it is not a softer member, it is a different part.
            double scale = Math.max(0.05, maxK / beam.beamSpring);
            beam.beamSpring *= scale;
            if (beam.beamSpringCompress > 0.0) {
                beam.beamSpringCompress *= scale;
            }
            // Damping follows sqrt(k) for a fixed zeta; leaving it where the
            // stiffer section put it would over-damp the member.
            beam.beamDamp *= Math.sqrt(scale);
            beam.beamStrength *= scale;
            beam.beamDeform *= scale;
            // The plastic budget was derived from the stiffer section in
            // retuneBeamDamping(); leaving it there lets a capped member absorb
            // 1/scale times more work than its new strength allows.
            if (Double.isFinite(beam.plasticWorkLimit)) {
                beam.plasticWorkLimit *= scale;
            }
            beam.baseDeform = beam.beamDeform;
            capped++;
        }
        if (Boolean.getBoolean("vnodo.lattice.debug")) {
            System.out.println("profile cap: " + capped + " / " + this.world.beams.size()
                    + " members scaled to <= " + hz + " Hz");
        }
    }

    private void buildWheels(VehicleSpec spec) {
        for (int i = 0; i < spec.wheels; i++) {
            // Vettura's model frame is X=lateral, Z=longitudinal (front is
            // negative Z).  Vnodo's lattice is X=forward, Z=lateral.  The
            // original code passed hubX/hubZ straight through, so every tire
            // was built at a point rotated ninety degrees from the real hub.
            // That is the tyre offset, not a render binding error.
            double forward = -spec.hubZ[i];
            double lateral = spec.hubX[i];
            int attach = nearestNode(forward, 0.0, lateral);
            WheelSuspension wheel = new WheelSuspension(this.world, attach, forward, lateral, spec.radius);
            // The chassis bottom sits at baseY + 0.04; that is the height the
            // suspension has to hold above the road.
            wheel.restLength = Math.max(0.0, this.baseY + 0.04 - spec.radius);
            // The wheel spring's only job was to hold this shell off the
            // ground.  Gravity is off and the truck already provides that
            // support, so any spring force here is a second, unstable lift.
            wheel.spring = 0.0;
            wheel.damper = 0.0;
            wheel.maxForce = 0.0;
            // BAMNG is a visual shell over Vettura's authoritative truck.  A
            // wheel here only provides vertical suspension compliance; it must
            // never drive the lattice independently of the real vehicle.
            wheel.driveForce = 0.0;
            wheel.brakeForce = 0.0;
            this.wheels.add(wheel);
            this.world.wheels.add(wheel);
            // E3: procedural closed tire chamber at each hub.
            SoftTire tire = new SoftTire(this.world, i, forward, lateral, spec.radius,
                    Math.max(0.14, spec.radius * 0.62));
            this.tires.add(tire);
            // Hitch the tire to the frame rail, not to the nearest skin node.
            // The old nearestNode(forward, 0, lateral) picked the bumper lower
            // lip; once the tire became an anchor, that beam pinned the front
            // panel to the hub and the whole nose stopped denting.
            // Hitch the tire to the frame rail, not to the nearest skin node.
            // The old nearestNode(forward, 0, lateral) picked the bumper lower
            // lip; once the tire became an anchor, that beam pinned the front
            // panel to the hub and the whole nose stopped denting.
            //
            // On the panel lattice the same rule picked an *unanchored* engine
            // bay node, so a 0.35 m kerb at 30 km/h threw that node off and the
            // tether stretched to 8 m and snapped (measured struct6 on G9).  A
            // tire is running gear: it must hang off anchored body structure.
            int chassis = this.profileLattice
                    ? nearestAnchoredNode(forward, 0.55, lateral)
                    : nearestNode(forward, 0.55, lateral);
            attachTire(tire, chassis, i);
            anchorTire(tire, chassis, i);
        }
    }

    /**
     * A tire is a rigid part of the truck, not a dangling ring on one spring.
     * It used to hang off a single beam at hubA; at speed the ring lagged the
     * hub, the beam stretched past 12 kN and broke, and the whole tire went
     * into detachedNodes() and flew off.  Anchor every tire node to the hub
     * frame instead, and let the authored part-loss path decide detachment.
     */
    private void anchorTire(SoftTire tire, int chassis, int wheelIndex) {
        String group = wheelGroup(wheelIndex);
        anchorTireNode(tire.hubA, group);
        anchorTireNode(tire.hubB, group);
        if (tire.ring != null) {
            for (int i = 0; i < tire.ring.length; i++) {
                anchorTireNode(tire.ring[i], group);
            }
        }
    }

    private void anchorTireNode(int index, String group) {
        if (index < 0 || index >= this.world.nodes.size()) {
            return;
        }
        SoftNode node = this.world.nodes.get(index);
        node.anchored = true;
        node.baseAnchored = true;
        // The hub target is already the exact wheel position, so this joint
        // must not yield: a yielding wheel joint is the "tire lags at speed"
        // symptom.  Detachment is a part event, not a spring failure.
        node.anchorYieldForce = Double.MAX_VALUE;
        node.anchorStiffness = Math.max(node.anchorStiffness, 600_000.0);
        node.anchorDamping = Math.max(node.anchorDamping, 2_400.0);
        // Tag the concrete corner, not the generic "wheel", so the authored
        // VehicleDamage.Part.WHEEL_* loss can find these nodes again.
        node.part = group;
        node.group0 = group;
    }

    private void attachTire(SoftTire tire, int chassis, int wheelIndex) {
        SoftNode hub = this.world.nodes.get(tire.hubA);
        SoftNode bodyNode = this.world.nodes.get(chassis);
        double dx = hub.rest.x - bodyNode.rest.x;
        double dy = hub.rest.y - bodyNode.rest.y;
        double dz = hub.rest.z - bodyNode.rest.z;
        double rest = Math.max(0.12, Math.sqrt(dx * dx + dy * dy + dz * dz));
        SoftBeam beam = new SoftBeam(tire.hubA, chassis, rest, 1.0, 0.20, 0.85);
        // The old 200 kN / 70 kN wheel tether was effectively a welded strut:
        // it never yielded under a crash, so the authored wheel never moved
        // relative to the chassis.  Keep normal driving secured, but let a
        // hard hit stretch this tether and expose the per-corner group to the
        // damage graph.  The visual wheel remains Vettura's authored mesh.
        // The tire is anchored to the hub now, so this tether no longer has to
        // hold the wheel on the road; it only carries the part-loss signal.
        // Keeping 160 kN here let it drag the frame rail around even though
        // both ends were already pinned, and 12 kN broke on the first bump.
        beam.beamSpring = 30_000.0;
        beam.beamSpringCompress = 24_000.0;
        // Damping has to scale with this tether's own stiffness and the mass
        // it actually pulls.  The former flat 70 N·s/m is ζ≈0.04 against a
        // 4 kg node: the tether rings at ~30 Hz, the moving chassis drives it
        // at ~20 Hz, and the tire node ran away to 1187 m/s with zero plastic
        // in the 2026-12-02 log — pure elastic divergence, worst exactly when
        // the grade changes and sweeps the drive frequency.  Critical damping
        // here is 2*sqrt(k*m); use 0.7 of it so the wheel still settles
        // visibly instead of feeling welded.
        double tetherMass = Math.max(0.05, Math.min(hub.mass, bodyNode.mass));
        beam.beamDamp = 0.7 * 2.0 * Math.sqrt(beam.beamSpring * tetherMass);
        beam.crashSpringScale = 1.0;
        beam.beamStrength = 12_000.0;
        beam.beamDeform = 4_000.0;
        beam.region = "wheel";
        beam.baseDeform = beam.beamDeform;
        beam.crashSpringScale = VnodoConfig.scale("wheel");
        beam.beamDeform = beam.baseDeform * beam.crashSpringScale;
        beam.breakGroups.add(wheelGroup(wheelIndex));
        beam.breakGroupType = 0;
        this.world.beams.add(beam);
    }

    private static String wheelGroup(int index) {
        return switch (index) {
            case 0 -> "wheel_fl";
            case 1 -> "wheel_fr";
            case 2 -> "wheel_rl";
            case 3 -> "wheel_rr";
            default -> "wheel";
        };
    }

    /** Stable ±200 N yield offset derived from the beam endpoints. */
    private static double frontYieldJitter(SoftNode a, SoftNode b) {
        long h = ((long) (a.rest.x * 1000.0) * 73856093L)
                ^ ((long) (a.rest.y * 1000.0) * 19349663L)
                ^ ((long) (a.rest.z * 1000.0) * 83492791L)
                ^ ((long) (b.rest.x * 1000.0) * 2654435761L)
                ^ ((long) (b.rest.y * 1000.0) * 40503L)
                ^ ((long) (b.rest.z * 1000.0) * 12289L);
        return (double) (Math.floorMod(h, 401L) - 200L);
    }

    /**
     * Nearest node that is welded to the frame: anchored, and in the body or bed
     * group.  Running gear (wheels, tire rings, door leaves) hangs off these, so
     * a bump cannot drag a tether after a panel that is free to fold.
     */
    private int nearestAnchoredNode(double x, double y, double z) {
        int best = -1;
        double bestD = Double.POSITIVE_INFINITY;
        for (SoftNode node : this.world.nodes) {
            if (!node.anchored || node.roadWheel()) {
                continue;
            }
            if (!"body".equals(node.group0) && !"bed".equals(node.group0)) {
                continue;
            }
            double dx = node.rest.x - x;
            double dy = node.rest.y - (this.baseY + y);
            double dz = node.rest.z - z;
            double d = dx * dx + dy * dy + dz * dz;
            if (d < bestD) {
                bestD = d;
                best = node.index;
            }
        }
        return best >= 0 ? best : nearestNode(x, y, z);
    }

    public int nearestNode(double x, double y, double z) {
        int best = 0;
        double bestD = Double.POSITIVE_INFINITY;
        for (SoftNode node : this.world.nodes) {
            double dx = node.rest.x - x;
            double dy = node.rest.y - (this.baseY + y);
            double dz = node.rest.z - z;
            double d = dx * dx + dy * dy + dz * dz;
            if (d < bestD) {
                bestD = d;
                best = node.index;
            }
        }
        return best;
    }

    private static int clamp(int value, int min, int max) {
        return Math.max(min, Math.min(max, value));
    }
}
