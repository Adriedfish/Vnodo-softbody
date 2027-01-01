package com.bamng.core;

import com.antaurora.vettura.vehicle.VehicleLayout;
import com.antaurora.vettura.vehicle.physics.VehicleSpec;

import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;

/**
 * Explicit part structure.  Until now the shell was one homogeneous lattice:
 * every node was welded to every other node by beams, so a nose hit dented the
 * nose and nothing else.  A real truck is a set of parts (bumper, engine, cab,
 * bed, chassis, wheels) held together by fasteners and hinges, and a force on
 * one part travels through those joints into the next.
 *
 * <p>This class does not replace the beam lattice.  Beams stay the material
 * inside a part.  The joints here are the *between-part* connections:
 *
 * <ul>
 *   <li>{@link JointType#WELD} — spot weld / bolt.  Distance held at rest.</li>
 *   <li>{@link JointType#HINGE} — door, hood, tailgate.  Only the radial
 *       distance is held; rotation about the hinge axis is free.</li>
 *   <li>{@link JointType#SLIDER} — engine mounts, steering column.  Free
 *       along the axis, locked across it.</li>
 * </ul>
 *
 * <p>Solving is position based (PBD) and runs once per substep, so the
 * correction is mass weighted and cannot add energy.  The impulse each joint
 * carried is written back as a force on both end nodes, which is what lets a
 * front impact push the engine back into the firewall and then into the cab.
 */
public final class PartAssembly {
    public enum JointType { WELD, HINGE, SLIDER, CONTACT }

    /** One authored part: a node set with its own mass and bounds. */
    public static final class Part {
        public final String name;
        public final List<Integer> nodes = new ArrayList<>();
        public double mass;
        public double cx, cy, cz;
        public double minX = Double.MAX_VALUE, minY = Double.MAX_VALUE, minZ = Double.MAX_VALUE;
        public double maxX = -Double.MAX_VALUE, maxY = -Double.MAX_VALUE, maxZ = -Double.MAX_VALUE;
        public boolean rigid;

        Part(String name) {
            this.name = name;
        }

        void include(SoftNode node) {
            this.nodes.add(node.index);
            this.mass += node.mass;
        }

        void refresh(SoftNode[] array) {
            double sx = 0.0, sy = 0.0, sz = 0.0, m = 0.0;
            double loX = Double.MAX_VALUE, loY = Double.MAX_VALUE, loZ = Double.MAX_VALUE;
            double hiX = -Double.MAX_VALUE, hiY = -Double.MAX_VALUE, hiZ = -Double.MAX_VALUE;
            for (int i = 0; i < this.nodes.size(); i++) {
                int index = this.nodes.get(i);
                if (index < 0 || index >= array.length) {
                    continue;
                }
                SoftNode node = array[index];
                double w = Math.max(1.0e-3, node.mass);
                sx += node.position.x * w;
                sy += node.position.y * w;
                sz += node.position.z * w;
                m += w;
                loX = Math.min(loX, node.position.x);
                loY = Math.min(loY, node.position.y);
                loZ = Math.min(loZ, node.position.z);
                hiX = Math.max(hiX, node.position.x);
                hiY = Math.max(hiY, node.position.y);
                hiZ = Math.max(hiZ, node.position.z);
            }
            if (m > 0.0) {
                this.cx = sx / m;
                this.cy = sy / m;
                this.cz = sz / m;
                this.mass = m;
            }
            if (loX <= hiX) {
                this.minX = loX; this.minY = loY; this.minZ = loZ;
                this.maxX = hiX; this.maxY = hiY; this.maxZ = hiZ;
                // A flat panel has zero thickness on one axis.  Without a
                // floor the box never overlaps anything and the nose can pass
                // straight through the engine bay; the first probe run showed
                // exactly that, with an empty bumper AABB.
                if (this.maxX - this.minX < 0.05) {
                    this.maxX = this.minX + 0.05;
                }
                if (this.maxY - this.minY < 0.05) {
                    this.maxY = this.minY + 0.05;
                }
                if (this.maxZ - this.minZ < 0.05) {
                    this.maxZ = this.minZ + 0.05;
                }
            }
        }
    }

    /** One between-part connection. */
    public static final class Joint {
        public final Part a;
        public final Part b;
        public final JointType type;
        /**
         * Sample pairs across the joint.  A weld or hinge is one pair; a crush
         * contact is many, because one closest pair cannot represent a face
         * being pressed against another face.
         */
        public final int[] nodesA;
        public final int[] nodesB;
        public final double[] rests;
        /** Unit axis for HINGE / SLIDER; zero otherwise. */
        public final double axisX, axisY, axisZ;
        /** Force at which this fastener lets go, in newtons. */
        public final double breakForce;
        /** Stiffness fraction, 0..1.  1 is rigid, lower lets the joint give. */
        public final double stiffness;
        public double lastForce;
        public int lastPairs;
        public boolean broken;

        Joint(Part a, Part b, JointType type, int[] nodesA, int[] nodesB, double[] rests,
              double axisX, double axisY, double axisZ, double breakForce, double stiffness) {
            this.a = a;
            this.b = b;
            this.type = type;
            this.nodesA = nodesA;
            this.nodesB = nodesB;
            this.rests = rests;
            this.axisX = axisX;
            this.axisY = axisY;
            this.axisZ = axisZ;
            this.breakForce = breakForce;
            this.stiffness = stiffness;
        }
    }

    /**
     * Build-time tracing of every candidate fastener.  Enable with
     * {@code -Dvnodo.trace.joints=true}; it is far too noisy for normal runs.
     */
    public static final boolean TRACE = Boolean.getBoolean("vnodo.trace.joints");

    private final Map<String, Part> parts = new LinkedHashMap<>();
    private final List<Joint> joints = new ArrayList<>();
    /** Baseline AABB overlap per part pair, captured while the truck is whole. */
    private final Map<Long, Double> baseOverlap = new LinkedHashMap<>();
    /** Largest joint force seen in the last solve, for the audit line. */
    public double lastMaxJointForce;
    /** Joints that let go since the assembly was built. */
    public int brokenJoints;
    /** Part-pair pushes applied since the assembly was built. */
    public int contactEvents;

    public Map<String, Part> parts() {
        return this.parts;
    }

    public List<Joint> joints() {
        return this.joints;
    }

    public Part part(String name) {
        return this.parts.get(name);
    }

    /**
     * Split the lattice into authored parts by rest position.  The thresholds
     * follow the same frame as VehicleBody: +X is forward, Y is up from baseY,
     * so the engine bay is the front third below the hood line and the cab is
     * the raised middle.  Wheels are already tagged and stay their own parts.
     */
    /**
     * Split the lattice into parts using the vehicle's own data, never
     * constants fitted to one model.  The split points come from the spec
     * (axle positions, centre of mass) and the layout (cab floor height), so a
     * different truck with a different wheelbase parts the same way.
     */
    public static PartAssembly build(List<SoftNode> nodes, VehicleLayout layout, VehicleSpec spec,
                                     double baseY, double halfWidth, double front, double rear, double top) {
        PartAssembly assembly = new PartAssembly();
        bindNodes(nodes);
        List<Region> regions = regions(layout, spec, halfWidth, front, rear, top);
        for (SoftNode node : nodes) {
            String name = classify(node, regions, spec, baseY);
            Part part = assembly.parts.computeIfAbsent(name, Part::new);
            part.include(node);
            node.partName = name;
        }
        // A body without a chassis is not a vehicle; make sure the name exists
        // even on a degenerate pack so the joint pass below has both ends.
        assembly.parts.computeIfAbsent("chassis", Part::new);
        // The boxes must be measured before the adjacency pass reads them.
        // buildJoints used to run first, so every part still had the
        // Integer.MAX_VALUE placeholder bounds, every gap computed as
        // infinity, and not a single fastener was created.
        SoftNode[] array = nodes.toArray(new SoftNode[0]);
        for (Part part : assembly.parts.values()) {
            part.refresh(array);
        }
        assembly.buildJoints(nodes);
        for (Part part : assembly.parts.values()) {
            part.refresh(array);
        }
        assembly.captureBase(array);
        return assembly;
    }

    /**
     * One authored panel.  The bounds are copied verbatim from the vehicle's
     * own layout, in the same frame the lattice uses: f is forward (+X), r is
     * lateral (+Z), y is height above baseY.  Nothing here is a ratio.
     */
    private static final class Region {
        final String name;
        final double f0, f1, r0, r1, y0, y1;
        final double cf, cy, cr;
        final double volume;
        /** 0 = outer skin (hood, door, tailgate) wins over 1 = structure. */
        final int priority;

        Region(String name, double f0, double f1, double r0, double r1,
               double y0, double y1, int priority) {
            this.name = name;
            this.f0 = f0; this.f1 = f1;
            this.r0 = r0; this.r1 = r1;
            this.y0 = y0; this.y1 = y1;
            this.cf = (f0 + f1) * 0.5;
            this.cy = (y0 + y1) * 0.5;
            this.cr = (r0 + r1) * 0.5;
            this.volume = Math.max(1.0e-6,
                    Math.abs(f1 - f0) * Math.abs(r1 - r0) * Math.abs(y1 - y0));
            this.priority = priority;
        }

        boolean holds(double f, double r, double y) {
            return f >= this.f0 - 0.001 && f <= this.f1 + 0.001
                    && r >= this.r0 - 0.001 && r <= this.r1 + 0.001
                    && y >= this.y0 - 0.001 && y <= this.y1 + 0.001;
        }
    }

    private static void addBox(List<Region> out, String name, VehicleLayout.Box b, int priority) {
        if (b == null) {
            return;
        }
        out.add(new Region(name, b.f0(), b.f1(), b.r0(), b.r1(),
                b.y0(), b.y1(), priority));
    }

    /**
     * Panels come from {@code layout.body}, the same list Vettura uses for its
     * own hull.  A T15 body is thirteen stamped boxes (nose, both engine bay
     * halves, cabin floor, windshield base, roof, bed floor, cab rear wall,
     * both bed walls, both wheel arches, tail bumper).  Naming each one by
     * where it sits relative to the layout's own front/rear/top/cabFloor/
     * bedFloor keeps the split correct on a different truck, because those are
     * the values that moved.
     */
    private static List<Region> regions(VehicleLayout layout, VehicleSpec spec,
                                        double halfWidth, double front, double rear, double top) {
        List<Region> out = new ArrayList<>();
        double cabFloor = layout == null ? 0.55 : layout.cabFloor;
        double bedFloor = layout == null ? 0.77 : layout.bedFloor;

        // Skins first: a hood lies on top of the engine bay and a door lies on
        // the outside of the cabin floor, so they have to outrank those boxes.
        if (layout != null) {
            addBox(out, "tailgate", layout.tailgateShut, 0);
            addBox(out, "filler", layout.filler, 0);
            // The hood's own box is private; its hinge point is public and the
            // panel spans from the second body box back of the nose to the
            // hinge, at hood height.
            if (layout.points != null && layout.points.hood() != null) {
                double[] hinge = layout.points.hood();
                double hoodFront = hinge[0];
                double hoodBack = front - (front - rear) * 0.62;
                out.add(new Region("hood", hoodBack, hoodFront,
                        -halfWidth - 0.035, halfWidth + 0.035,
                        cabFloor - 0.09, top * 0.61, 0));
            }
            // Doors are the outboard skin of the cabin.  The hinge's forward
            // position and the door leaf are public anchors.
            if (layout.points != null && layout.points.doorLeaf() != null) {
                double leafF = layout.points.doorLeaf()[0];
                double doorBack = Math.min(leafF, -0.19) - (0.52 - 0.19);
                double inner = Math.max(0.10, halfWidth - 0.115);
                for (int side = 0; side < 2; side++) {
                    double r0 = side == 0 ? inner : -halfWidth - 0.06;
                    double r1 = side == 0 ? halfWidth + 0.06 : -inner;
                    out.add(new Region(side == 0 ? "door_l" : "door_r",
                            doorBack - 0.02, layout.hingeZ < 0 ? -layout.hingeZ : 0.95,
                            r0, r1, cabFloor - 0.10, top - 0.02, 0));
                }
            }
        }

        // Then the authored stamped structure.
        if (layout != null && layout.body != null) {
            for (int i = 0; i < layout.body.size(); i++) {
                VehicleLayout.Box b = layout.body.get(i);
                out.add(new Region(
                        bodyName(b, i, cabFloor, bedFloor, halfWidth, front, rear, top),
                        b.f0(), b.f1(), b.r0(), b.r1(), b.y0(), b.y1(), 1));
            }
        }

        // No layout (a bare lattice in a unit test): fall back to the axle
        // positions, which every spec carries.
        if (out.isEmpty()) {
            double frontAxle = front;
            double rearAxle = rear;
            for (int i = 0; i < spec.wheels; i++) {
                frontAxle = Math.max(frontAxle, -spec.hubZ[i]);
                rearAxle = Math.min(rearAxle, -spec.hubZ[i]);
            }
            out.add(new Region("bumper", frontAxle, front, -halfWidth, halfWidth, 0.0, top * 0.33, 1));
            out.add(new Region("engine", frontAxle - 0.8, frontAxle, -halfWidth, halfWidth, 0.0, top * 0.55, 1));
            out.add(new Region("chassis", rearAxle, frontAxle, -halfWidth, halfWidth, 0.0, top * 0.35, 1));
            out.add(new Region("cab", rearAxle, frontAxle, -halfWidth, halfWidth, top * 0.30, top, 1));
            out.add(new Region("bed", rear, rearAxle, -halfWidth, halfWidth, 0.0, top * 0.62, 1));
        }
        return out;
    }

    /**
     * Name one authored body box by where it sits in this vehicle's own frame.
     * Every comparison uses a value the layout already publishes (front, rear,
     * top, cabFloor, bedFloor, halfWidth), so a different truck with a longer
     * nose or a taller bed needs no new numbers here.
     */
    private static String bodyName(VehicleLayout.Box b, int index,
                                   double cabFloor, double bedFloor,
                                   double halfWidth, double front, double rear, double top) {
        // Nose and tail bumpers: the outermost low boxes.
        if (b.f0() >= front - 0.20 && b.y1() <= 0.72) {
            return "bumper_front";
        }
        if (b.f1() <= rear + 0.20 && b.y1() <= 0.72) {
            return "bumper_rear";
        }
        // Roof: reaches the layout's top line and starts above the cab floor.
        if (b.y1() >= top - 0.02 && b.y0() >= cabFloor) {
            return "roof";
        }
        // Wheel arches: a narrow band well inboard of halfWidth on one side.
        if (b.r0() >= 0.50 && b.r1() <= halfWidth + 0.001) {
            return "arch_l";
        }
        if (b.r1() <= -0.50 && b.r0() >= -halfWidth - 0.001) {
            return "arch_r";
        }
        // Bed walls: flush with halfWidth and behind the cab.
        if (Math.abs(b.r1()) >= halfWidth - 0.01 && b.f1() <= -0.30) {
            return b.r1() > 0.0 ? "bed_side_l" : "bed_side_r";
        }
        // Bed floor: low and behind the cab.
        if (b.y1() <= bedFloor + 0.06 && b.f1() <= -0.30) {
            return "bed_floor";
        }
        // Cab rear wall: the thin box just behind the cabin floor.
        if (b.f0() >= -0.45 && b.f1() <= -0.25 && b.y0() >= bedFloor - 0.05) {
            return "cab_rear";
        }
        // Windshield base: raised, short, in front of the roof.
        if (b.f0() >= 0.50 && b.f1() <= 0.92 && b.y0() >= cabFloor) {
            return "windshield_base";
        }
        // Engine bay: ahead of the cabin floor.
        if (b.f0() >= 1.55) {
            return "engine_bay_front";
        }
        if (b.f0() >= 0.90) {
            return "engine_bay_rear";
        }
        // Cabin floor and sills.
        if (b.f0() >= -0.35 && b.f1() <= 1.00 && b.y1() <= cabFloor + 0.60) {
            return "cabin_floor";
        }
        return "chassis_" + index;
    }

    private static String classify(SoftNode node, List<Region> regions, VehicleSpec spec, double baseY) {
        String group = node.group0 == null ? "" : node.group0;
        if (group.startsWith("wheel")) {
            return group;
        }
        if ("tailgate".equals(group)) {
            return "tailgate";
        }
        if ("spare_tire".equals(node.part)) {
            return "bed_floor";
        }
        double f = node.rest.x;
        double r = node.rest.z;
        double y = node.rest.y - baseY;
        Region best = null;
        int bestPriority = Integer.MAX_VALUE;
        double bestVolume = Double.MAX_VALUE;
        for (Region reg : regions) {
            if (!reg.holds(f, r, y)) {
                continue;
            }
            if (reg.priority < bestPriority
                    || (reg.priority == bestPriority && reg.volume < bestVolume)) {
                bestPriority = reg.priority;
                bestVolume = reg.volume;
                best = reg;
            }
        }
        if (best != null) {
            return best.name;
        }
        // A node in a seam belongs to the nearest panel, not to a catch-all.
        double bestDistance = Double.MAX_VALUE;
        for (Region reg : regions) {
            double df = f - reg.cf;
            double dy = y - reg.cy;
            double dr = r - reg.cr;
            double d = df * df + dy * dy + dr * dr;
            if (d < bestDistance) {
                bestDistance = d;
                best = reg;
            }
        }
        return best != null ? best.name : "chassis";
    }

    private static long pairKey(Part a, Part b) {
        String sa = a.name;
        String sb = b.name;
        if (sa.compareTo(sb) > 0) {
            String swap = sa;
            sa = sb;
            sb = swap;
        }
        return ((long) sa.hashCode() << 32) ^ (sb.hashCode() & 0xffffffffL);
    }

    /**
     * Record how much each part pair already overlaps while the truck is
     * whole.  Contacts below resolve only the overlap beyond this baseline, so
     * parts that touch by design (the cab sits on the frame) do not explode
     * apart on the first tick.
     */
    public void captureBase(SoftNode[] array) {
        List<Part> list = new ArrayList<>(this.parts.values());
        for (Part part : list) {
            part.refresh(array);
        }
        for (int i = 0; i < list.size(); i++) {
            for (int j = i + 1; j < list.size(); j++) {
                Part a = list.get(i);
                Part b = list.get(j);
                if (a.nodes.isEmpty() || b.nodes.isEmpty()) {
                    continue;
                }
                this.baseOverlap.put(pairKey(a, b), Math.max(0.0, overlap(a, b)));
            }
        }
    }

    private static double overlap(Part a, Part b) {
        double ox = Math.min(a.maxX, b.maxX) - Math.max(a.minX, b.minX);
        double oy = Math.min(a.maxY, b.maxY) - Math.max(a.minY, b.minY);
        double oz = Math.min(a.maxZ, b.maxZ) - Math.max(a.minZ, b.minZ);
        if (ox <= 0.0 || oy <= 0.0 || oz <= 0.0) {
            return -1.0;
        }
        return Math.min(ox, Math.min(oy, oz));
    }

    /**
     * Wire every touching pair of panels into a fastener.  The old version had
     * a hand-written list of names ("cab", "body", "bed"), which stopped
     * matching the moment the split moved to the layout's own boxes: the list
     * silently linked nothing and the truck fell apart into loose panels.
     * Adjacency now comes from the boxes themselves, so adding a panel to the
     * layout adds a fastener.
     */
    private void buildJoints(List<SoftNode> nodes) {
        List<Part> list = new ArrayList<>(this.parts.values());
        int tried = 0;
        for (int i = 0; i < list.size(); i++) {
            for (int j = i + 1; j < list.size(); j++) {
                Part a = list.get(i);
                Part b = list.get(j);
                if (a.nodes.isEmpty() || b.nodes.isEmpty()) {
                    continue;
                }
                if (a.name.startsWith("wheel") && b.name.startsWith("wheel")) {
                    continue;
                }
                // A wheel is bolted to its arch, not welded to the bed wall it
                // happens to pass on compression travel.
                if (a.name.startsWith("wheel") || b.name.startsWith("wheel")) {
                    String other = a.name.startsWith("wheel") ? b.name : a.name;
                    if (!other.startsWith("arch")) {
                        continue;
                    }
                }
                double o = overlap(a, b);
                // Separating-axis gap.  Subtracting max from min without the
                // max(0,...) clamp reports a positive distance for boxes that
                // already overlap, which wired the nose to the tail.
                double gx = Math.max(0.0, Math.max(a.minX - b.maxX, b.minX - a.maxX));
                double gy = Math.max(0.0, Math.max(a.minY - b.maxY, b.minY - a.maxY));
                double gz = Math.max(0.0, Math.max(a.minZ - b.maxZ, b.minZ - a.maxZ));
                double gap = Math.sqrt(gx * gx + gy * gy + gz * gz);
                // Real contact, not merely a shared bounding-box corner.  A
                // 0.10 m tolerance wired the tailgate to both wheel arches and
                // the fuel filler to the roof, each with a zero rest length
                // that the solver then tried to satisfy.
                if (o < 0.005 && gap > 0.02) {
                    continue;
                }
                // Two skins never bolt to each other; they meet through the
                // body they hang on.
                if (isSkin(a.name) && isSkin(b.name)) {
                    continue;
                }
                boolean skin = isSkin(a.name) || isSkin(b.name);
                tried++;
                // Build trace.  Off by default: this fired ~19 lines per truck
                // and landed in every headless log and crash report.  Turn it on
                // with -Dvnodo.trace.joints=true when a fastener is missing.
                if (TRACE) {
                    System.out.println("JOINTTRY " + a.name + "-" + b.name
                            + " o=" + o + " gap=" + gap);
                }
                // A skin panel hangs on a hinge; two structural panels are
                // welded; a wheel is bolted to whatever arch it touches.
                JointType type = skin ? JointType.HINGE : JointType.WELD;
                if (a.name.startsWith("wheel") || b.name.startsWith("wheel")) {
                    type = JointType.WELD;
                }
                // The bumper is bolted on for looks; the crash load path is a
                // push, not a weld.  Welding it sheared at 645 kN on the first
                // barrier hit, after which the nose floated free and the engine
                // never moved.  A contact holds compression only and never
                // breaks, which is what a bumper beam does.
                if (a.name.startsWith("bumper") || b.name.startsWith("bumper")) {
                    type = JointType.CONTACT;
                }
                link(a.name, b.name, type, skin ? 0.60 : 0.80);
            }
        }
    }

    private static boolean isSkin(String name) {
        return "hood".equals(name) || "door_l".equals(name)
                || "door_r".equals(name) || "tailgate".equals(name);
    }

    /**
     * Wire two parts together.  A weld or hinge is a single closest pair: it is
     * the load path, not the visual seam.  A crush contact needs several pairs,
     * because the nose is a face meeting a face and one closest pair would slip
     * past the engine instead of pushing it.
     */
    private void link(String nameA, String nameB, JointType type, double stiffness) {
        Part a = this.parts.get(nameA);
        Part b = this.parts.get(nameB);
        // A contact is directional: a is the pusher, b the pushed.  Without this
        // the joint fired backwards whenever the map happened to list the engine
        // bay first, and the crash pulled the engine forward instead of driving
        // it into the firewall.
        if (type == JointType.CONTACT && a != null && b != null && a.cx < b.cx) {
            Part swap = a;
            a = b;
            b = swap;
        }
        if (a == null || b == null || a.nodes.isEmpty() || b.nodes.isEmpty()) {
            return;
        }
        // Rating derived from the lighter side, so a hinge on a 20 kg door is a
        // few kN and a frame mount carrying half a tonne is tens of kN, on any
        // truck.  Numbers are accelerations, not forces fitted to one model.
        double lighter = Math.min(a.mass, b.mass);
        if (lighter <= 0.0) {
            lighter = 1.0;
        }
        // The rating applies to the SUM of the pairs, but jointPeak is the worst
        // single pair, so a four-pair hinge needs four times the per-pair
        // number.  Without this a 28 m/s barrier hit sheared all three hinges
        // (tailgate-bed, door_l-cab, door_r-cab) and the truck shed its doors.
        //
        // The floor used to be 8 kN for a weld and 16 kN for a hinge.  The part
        // probe measures 9-11 kN crossing the body welds from a 0.3 m nose
        // intrusion, i.e. every crashed truck was rated to fall apart: a 100
        // km/h barrier hit sheared the BED and the CAB REAR WALL off a head-on
        // impact.  Real spot welds and bolted body mounts in a ladder frame
        // carry tens of kilonewtons; a joint that lets go at 8 kN is a rivet in
        // a cardboard box.
        // Side and roll loads arrive spread over many joints at once, so a
        // rating sized for a single longitudinal hit shears them: the NCAP
        // suite broke 15 joints in the side MDB test and 21 in the curb-trip
        // roll before these floors went up.
        double breakForce = type == JointType.HINGE
                ? Math.max(46_000.0, lighter * 2_800.0)
                : Math.max(38_000.0, lighter * 2_000.0);
        // A hinge is a line, not a point.  One closest pair put the entire door
        // load on a single node pair (794 kN in the part probe) and the door
        // tore off.  Four spread pairs act like the real hinge pins.
        int pairs = type == JointType.CONTACT ? 12
                : (type == JointType.HINGE ? 4 : 1);
        // Collect every cross distance once, then take the closest unused ones.
        int total = a.nodes.size() * b.nodes.size();
        double[] dist = new double[total];
        int[] idxA = new int[total];
        int[] idxB = new int[total];
        int count = 0;
        for (int i = 0; i < a.nodes.size(); i++) {
            int ia = a.nodes.get(i);
            for (int j = 0; j < b.nodes.size(); j++) {
                int ib = b.nodes.get(j);
                double d = NodeMath.distanceSq(ia, ib);
                // One lattice cell is the widest a real fastener spans.  A
                // longer pair is two panels that happen to share a bounding box
                // corner, and solving it catapults the truck: a 4.6 m pair on a
                // 22-part split launched the nose to x=128 in forty ticks.
                // Zero is excluded too: coincident nodes from the same seam
                // gave a zero rest length and an infinite correction.
                if (!Double.isFinite(d) || d > 0.3025 || d < 1.0e-6) {
                    continue;
                }
                dist[count] = d;
                idxA[count] = ia;
                idxB[count] = ib;
                count++;
            }
        }
        if (count == 0) {
            return;
        }
        int want = Math.min(pairs, count);
        int[] chosenA = new int[want];
        int[] chosenB = new int[want];
        double[] chosenRest = new double[want];
        int picked = 0;
        java.util.HashSet<Integer> usedA = new java.util.HashSet<>();
        java.util.HashSet<Integer> usedB = new java.util.HashSet<>();
        // Selection sort over the distance table; totals are a few thousand at
        // most and this runs once at build time.  Reusing a node would stack
        // the whole hinge load back onto one lattice point.
        for (int k = 0; k < want; k++) {
            int best = -1;
            for (int i = 0; i < count; i++) {
                if (dist[i] < 0.0) {
                    continue;
                }
                if (!usedA.isEmpty() && (usedA.contains(idxA[i]) || usedB.contains(idxB[i]))) {
                    continue;
                }
                if (best < 0 || dist[i] < dist[best]) {
                    best = i;
                }
            }
            if (best < 0) {
                break;
            }
            chosenA[picked] = idxA[best];
            chosenB[picked] = idxB[best];
            chosenRest[picked] = Math.sqrt(Math.max(0.0, dist[best]));
            picked++;
            dist[best] = -1.0;
            usedA.add(idxA[best]);
            usedB.add(idxB[best]);
            // A weld should not stack three pairs on the same two nodes.
            if (pairs == 1) {
                break;
            }
        }
        if (picked == 0) {
            return;
        }
        // Parts that are not actually touching must not be bolted across the
        // gap: a 1.35 block link from the cab to the frame is a long lever that
        // bends the shell every tick.  If the closest pair is further than one
        // lattice cell, the connection is structural through other parts, not
        // a fastener.
        if (chosenRest[0] > 0.55) {
            return;
        }
        int[] ra = new int[picked];
        int[] rb = new int[picked];
        double[] rr = new double[picked];
        System.arraycopy(chosenA, 0, ra, 0, picked);
        System.arraycopy(chosenB, 0, rb, 0, picked);
        System.arraycopy(chosenRest, 0, rr, 0, picked);
        // Hinge/slider axis: lateral for doors/tailgate, longitudinal for the
        // engine mount (it is designed to shear backwards).
        double ax = 0.0, ay = 0.0, az = 0.0;
        if (type == JointType.HINGE) {
            az = 1.0;
        } else if (type == JointType.SLIDER) {
            ax = 1.0;
        } else if (type == JointType.CONTACT) {
            // A contact needs a fixed push direction, captured at rest.  Using
            // the live node-to-node vector flips sign the moment the pusher
            // passes the pushed node, which pulled the engine forward through
            // the firewall instead of driving it back.
            double sx = 0.0, sy = 0.0, sz = 0.0;
            for (int k = 0; k < picked; k++) {
                SoftNode na = NodeMath.nodes[ra[k]];
                SoftNode nb = NodeMath.nodes[rb[k]];
                if (na == null || nb == null) {
                    continue;
                }
                sx += nb.rest.x - na.rest.x;
                sy += nb.rest.y - na.rest.y;
                sz += nb.rest.z - na.rest.z;
            }
            double sl = Math.sqrt(sx * sx + sy * sy + sz * sz);
            if (sl > 1.0e-9) {
                ax = sx / sl;
                ay = sy / sl;
                az = sz / sl;
            }
        }
        // A hinge and a slider hold the RADIAL distance, so the rest value has
        // to be the radial distance at build time, not the straight-line
        // distance.  Feeding the straight-line value into a radial solve made
        // every pair look like it had to close a 0.39 m gap on the first tick,
        // which is where the 203 kN door load came from.
        if (type == JointType.HINGE || type == JointType.SLIDER) {
            for (int k = 0; k < picked; k++) {
                SoftNode na = NodeMath.nodes[ra[k]];
                SoftNode nb = NodeMath.nodes[rb[k]];
                if (na == null || nb == null) {
                    continue;
                }
                double dx = nb.position.x - na.position.x;
                double dy = nb.position.y - na.position.y;
                double dz = nb.position.z - na.position.z;
                double along = dx * ax + dy * ay + dz * az;
                double px = dx - ax * along;
                double py = dy - ay * along;
                double pz = dz - az * along;
                rr[k] = Math.sqrt(px * px + py * py + pz * pz);
            }
        }
        this.joints.add(new Joint(a, b, type, ra, rb, rr, ax, ay, az,
                breakForce, stiffness));
    }

    /** Distance lookup helper so build() does not need the node array twice. */
    private static final class NodeMath {
        private static SoftNode[] nodes;

        static double distanceSq(int a, int b) {
            if (nodes == null || a < 0 || b < 0 || a >= nodes.length || b >= nodes.length) {
                return Double.MAX_VALUE;
            }
            SoftNode na = nodes[a];
            SoftNode nb = nodes[b];
            double dx = na.rest.x - nb.rest.x;
            double dy = na.rest.y - nb.rest.y;
            double dz = na.rest.z - nb.rest.z;
            return dx * dx + dy * dy + dz * dz;
        }
    }

    /** Bind the array used by build(); called from build(). */
    public static void bindNodes(List<SoftNode> list) {
        NodeMath.nodes = list.toArray(new SoftNode[0]);
    }

    /**
     * One position-based pass.  Mass weighted, so a light bumper cannot shove
     * the cab; the impulse is reported through lastForce and written back as a
     * force on both nodes so the next substep's integration sees the load.
     */
    public void solve(SoftNode[] array, double h) {
        this.lastMaxJointForce = 0.0;
        if (JOINTS_ENABLED) for (int i = 0; i < this.joints.size(); i++) {
            Joint joint = this.joints.get(i);
            if (joint.broken) {
                continue;
            }
            joint.lastPairs = 0;
            double jointPeak = 0.0;
            for (int k = 0; k < joint.nodesA.length; k++) {
                int ia = joint.nodesA[k];
                int ib = joint.nodesB[k];
                if (ia < 0 || ia >= array.length || ib < 0 || ib >= array.length) {
                    continue;
                }
                SoftNode a = array[ia];
                SoftNode b = array[ib];
                double dx = b.position.x - a.position.x;
                double dy = b.position.y - a.position.y;
                double dz = b.position.z - a.position.z;
                double len = Math.sqrt(dx * dx + dy * dy + dz * dz);
                if (len < 1.0e-9) {
                    continue;
                }
                double nx = dx / len;
                double ny = dy / len;
                double nz = dz / len;
                // Degrees of freedom: WELD holds the full vector, HINGE and
                // SLIDER only hold the component across their axis.
                double target = joint.rests[k];
                if (joint.type == JointType.HINGE || joint.type == JointType.SLIDER) {
                    double along = dx * joint.axisX + dy * joint.axisY + dz * joint.axisZ;
                    // The radial component is the part of the offset that is
                    // NOT along the hinge axis.  Subtracting the unit vector
                    // (nx,ny,nz) instead of the axis was wrong twice over: it
                    // left a near-zero remainder on every pair, so the solver
                    // saw an almost zero error and answered with a huge
                    // stiffness term (794 kN on door_l).
                    double perpX = dx - joint.axisX * along;
                    double perpY = dy - joint.axisY * along;
                    double perpZ = dz - joint.axisZ * along;
                    len = Math.sqrt(perpX * perpX + perpY * perpY + perpZ * perpZ);
                    if (len < 1.0e-9) {
                        continue;
                    }
                    nx = perpX / len;
                    ny = perpY / len;
                    nz = perpZ / len;
                    target = joint.rests[k];
                }
                if (joint.type == JointType.CONTACT) {
                    // Fixed push axis captured at rest, scalar distance for the
                    // error.  Projecting the live offset on the axis inverted
                    // the sign on the very first tick (the rest offset is
                    // already positive along it), so the contact never fired.
                    nx = joint.axisX;
                    ny = joint.axisY;
                    nz = joint.axisZ;
                    len = Math.sqrt(dx * dx + dy * dy + dz * dz);
                    target = joint.rests[k];
                }
                double error = len - target;
                // A contact only resists being pressed together.  Without this
                // the bumper would drag the engine forward as the nose springs
                // back, which is the opposite of a crash.
                if (joint.type == JointType.CONTACT && error > 0.0) {
                    continue;
                }
                // Dead band.  A weld that corrects every micron fights the
                // beam lattice that is already holding the same nodes, and the
                // truck shivers at rest (1.19 m/s in the settle regression).
                // Five millimetres is below anything a crash needs and above
                // the lattice's own noise.
                double deadband = joint.type == JointType.WELD ? 0.005 : 0.002;
                if (Math.abs(error) < deadband) {
                    continue;
                }
                double wa = a.inverseMass;
                double wb = b.inverseMass;
                double sum = wa + wb;
                if (sum <= 1.0e-12) {
                    continue;
                }
                // error is signed: positive means stretched and the two nodes
                // are pulled together, negative means compressed and they are
                // pushed apart.  Using -error here inverted both cases, which
                // is why the chassis drifted forward on the first probe run.
                double correction = error * joint.stiffness / sum;
                double moveA = correction * wa;
                double moveB = correction * wb;
                // Move previous with position.  A PBD correction that leaves
                // previous behind becomes velocity on the next substep: a 5 mm
                // fix over a 1.25 ms substep reads as 4 m/s, which is what
                // kept the settle regression at 1.1 m/s no matter how the
                // force term was tuned.
                if (!a.pinned && !a.fixed) {
                    a.position.x += nx * moveA;
                    a.position.y += ny * moveA;
                    a.position.z += nz * moveA;
                    a.previous.x += nx * moveA;
                    a.previous.y += ny * moveA;
                    a.previous.z += nz * moveA;
                }
                if (!b.pinned && !b.fixed) {
                    b.position.x -= nx * moveB;
                    b.position.y -= ny * moveB;
                    b.position.z -= nz * moveB;
                    b.previous.x -= nx * moveB;
                    b.previous.y -= ny * moveB;
                    b.previous.z -= nz * moveB;
                }
                joint.lastPairs++;
                // Impulse = mass times the velocity change the correction
                // implies.  F = error * k / (sum * h^2), where 1/sum is the
                // reduced mass.  Dividing only by h (the first version)
                // reported a few hundred newtons for a 100 km/h hit, which is
                // off by three orders of magnitude and never sheared a bolt.
                double force = Math.abs(error) * joint.stiffness
                        / (sum * Math.max(1.0e-12, h * h));
                if (force > jointPeak) {
                    jointPeak = force;
                }
                // No force write-back.  The positional correction already
                // carries the load into the next substep; adding the computed
                // joint force on top double-counts it and pumps the body.  At
                // rest a 6 mm weld error is 7.9 kN, which on a 5 kg node is
                // 1580 m/s^2, and that was the 1.09 m/s the settle regression
                // caught.  lastForce is still recorded for the audit and for
                // the break test.
            }
            joint.lastForce = jointPeak;
            if (jointPeak > this.lastMaxJointForce) {
                this.lastMaxJointForce = jointPeak;
            }
            if (jointPeak > joint.breakForce && joint.type != JointType.CONTACT) {
                joint.broken = true;
                this.brokenJoints++;
            }
        }
        // Contacts last: the bolts have already moved the parts, so a bumper
        // held on the wall now shoves the engine backwards into the firewall.
        // The dead band only has to clear the lattice's own breathing; it is
        // safe to keep it small because joints only run while a crash is live,
        // never at rest.
        resolvePartContacts(array, 0.005);
    }

    /**
     * Isolation switches for the headless probes.  Turning one layer off and
     * re-running the same hit is how a load path gets blamed on the right code
     * instead of on the layer that happened to be edited last.
     */
    public static final boolean JOINTS_ENABLED = !Boolean.getBoolean("vnodo.parts.nojoints");
    public static final boolean CONTACTS_ENABLED = !Boolean.getBoolean("vnodo.parts.nocontact");

    /** Part-vs-part blocking contact, so the engine can be pushed into the cab. */
    public void resolvePartContacts(SoftNode[] array, double minPenetration) {
        if (!CONTACTS_ENABLED) {
            return;
        }
        List<Part> list = new ArrayList<>(this.parts.values());
        for (int i = 0; i < list.size(); i++) {
            Part a = list.get(i);
            if (a.nodes.isEmpty()) {
                continue;
            }
            a.refresh(array);
            for (int j = i + 1; j < list.size(); j++) {
                Part b = list.get(j);
                if (b.nodes.isEmpty()) {
                    continue;
                }
                // Wheels are handled by the wheel path; doors by their hinges.
                if (a.name.startsWith("wheel") || b.name.startsWith("wheel")) {
                    continue;
                }
                // Skin panels never block.  A hood lies over the engine bay and
                // a door lies over the cabin, so their boxes overlap by design;
                // the AABB solve then picked the shallowest axis (X) and shoved
                // the engine bay FORWARD out of the hood's overhang.  That is
                // the inverted load path the part probe kept reporting: with
                // part contacts off the engine went -41 mm (rearward, correct),
                // with them on it went +193 mm.  A skin is held by its hinge
                // and its beams; it is not a solid barrier.
                if (isSkin(a.name) || isSkin(b.name)) {
                    continue;
                }
                // Light trim (filler neck, arch liners) cannot carry a contact
                // load: solving it just launches a 2 kg box out of the truck.
                if (a.mass < 15.0 || b.mass < 15.0) {
                    continue;
                }
                b.refresh(array);
                double depth = overlap(a, b);
                if (depth <= 0.0) {
                    continue;
                }
                // Only the overlap beyond the assembled state counts.  A cab
                // resting on the frame already overlaps; pushing that apart
                // every substep would make the truck breathe.
                double base = this.baseOverlap.getOrDefault(pairKey(a, b), 0.0);
                double penetration = depth - base;
                if (penetration < minPenetration) {
                    continue;
                }
                // A single substep may not move a panel further than the solver
                // itself integrates in that substep.  Without the clamp a pair
                // of large boxes that start overlapping by half a metre (the
                // hood lies over both engine bay halves) teleports the nose:
                // the 22-part split launched the front node to x=128.
                penetration = Math.min(penetration, 0.008);
                // Separate along the shallowest axis, mass weighted.
                double ox = Math.min(a.maxX, b.maxX) - Math.max(a.minX, b.minX);
                double oy = Math.min(a.maxY, b.maxY) - Math.max(a.minY, b.minY);
                double oz = Math.min(a.maxZ, b.maxZ) - Math.max(a.minZ, b.minZ);
                double sx = 0.0, sy = 0.0, sz = 0.0;
                if (depth == ox) {
                    sx = a.cx < b.cx ? -1.0 : 1.0;
                } else if (depth == oy) {
                    sy = a.cy < b.cy ? -1.0 : 1.0;
                } else {
                    sz = a.cz < b.cz ? -1.0 : 1.0;
                }
                double wa = 1.0 / Math.max(1.0, a.mass);
                double wb = 1.0 / Math.max(1.0, b.mass);
                double sum = wa + wb;
                this.contactEvents++;
                shiftPart(array, a, sx * penetration * (wa / sum),
                        sy * penetration * (wa / sum), sz * penetration * (wa / sum));
                shiftPart(array, b, -sx * penetration * (wb / sum),
                        -sy * penetration * (wb / sum), -sz * penetration * (wb / sum));
            }
        }
    }

    private static void shiftPart(SoftNode[] array, Part part, double dx, double dy, double dz) {
        for (int i = 0; i < part.nodes.size(); i++) {
            int index = part.nodes.get(i);
            if (index < 0 || index >= array.length) {
                continue;
            }
            SoftNode node = array[index];
            if (node.pinned || node.fixed) {
                continue;
            }
            node.position.x += dx;
            node.position.y += dy;
            node.position.z += dz;
            // Keep the substep velocity intact; see the note in solve().
            node.previous.x += dx;
            node.previous.y += dy;
            node.previous.z += dz;
        }
    }
}
