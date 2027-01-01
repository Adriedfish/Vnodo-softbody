package com.bamng.core;

/**
 * Hard-coded cross-section of the Vettura T15 pickup.
 *
 * <p>The generic build derived every node position and every material value
 * from heuristics, which is why one uniform anchor stiffness (900 kN/m) made the
 * shell ring at 1.9 m/s while standing still, and why a slope read as a step.
 * This profile drops compatibility on purpose: it is only valid for T15, and it
 * takes its geometry straight from the vehicle layout that ships with Vettura
 * (decompiled 1.2.8, {@code VehicleLayout.t15()}).</p>
 *
 * <p>Axis convention is the same as the rest of the mod: x forward, y up,
 * z left.</p>
 */
public final class T15Profile {
    private T15Profile() {
    }

    /** One authored box of the body, with the part name the renderer uses. */
    public static final class Panel {
        public final String part;
        public final double minX;
        public final double maxX;
        public final double minZ;
        public final double maxZ;
        public final double minY;
        public final double maxY;

        public Panel(String part, double minX, double maxX,
                     double minZ, double maxZ, double minY, double maxY) {
            this.part = part;
            this.minX = minX;
            this.maxX = maxX;
            this.minZ = minZ;
            this.maxZ = maxZ;
            this.minY = minY;
            this.maxY = maxY;
        }

        public double sizeX() {
            return this.maxX - this.minX;
        }

        public double sizeZ() {
            return this.maxZ - this.minZ;
        }

        public double sizeY() {
            return this.maxY - this.minY;
        }
    }

    // ---- geometry, straight from VehicleLayout.t15() -----------------------

    public static final double HALF_WIDTH = 0.845;
    public static final double FRONT = 2.400;
    public static final double REAR = -2.370;
    public static final double TOP = 1.845;
    /** Hood slope: y drops this much per metre of x (0.95 -> 2.42). */
    public static final double HOOD_SLOPE = 0.389;
    /** Windscreen slope, same units. */
    public static final double GLASS_SLOPE = 0.733;
    public static final double CAB_FLOOR = 0.535;
    public static final double BED_FLOOR = 0.772;
    public static final double WHEEL_X = -0.370;
    public static final double WHEEL_Z = 0.400;
    public static final double RIM = 0.190;

    /**
     * The authored body, in the order the layout lists it.  These are the same
     * boxes Vettura uses for its own collision, so a node placed inside one is
     * guaranteed to be inside the truck's own hull.
     */
    public static final Panel[] BODY = {
        new Panel("front_bumper",   2.275, 2.400, -0.860, 0.860, 0.00, 0.62),
        new Panel("engine_bay",     1.650, 2.275, -HALF_WIDTH, HALF_WIDTH, 0.00, 1.03),
        new Panel("cab_front",      0.950, 1.650, -HALF_WIDTH, HALF_WIDTH, 0.00, 1.07),
        new Panel("cab",           -0.300, 0.950, -HALF_WIDTH, HALF_WIDTH, 0.00, 1.07),
        new Panel("cab_upper",      0.550, 0.800, -0.800, 0.800, 1.07, 1.500),
        new Panel("cab_pillar",    -0.300, 0.550, -0.800, 0.800, 1.07, 1.845),
        new Panel("bed_floor",     -2.255, -0.360, -HALF_WIDTH, HALF_WIDTH, 0.00, 0.760),
        new Panel("bed_bulkhead",  -0.400, -0.300, -HALF_WIDTH, HALF_WIDTH, 0.760, 1.110),
        new Panel("bed_wall_left", -2.255, -0.360, 0.757, HALF_WIDTH, 0.760, 1.110),
        new Panel("bed_wall_right", -2.255, -0.360, -HALF_WIDTH, -0.757, 0.760, 1.110),
        new Panel("side_left",     -1.740, -0.760, 0.560, 0.757, 0.760, 0.890),
        new Panel("side_right",    -1.740, -0.760, -0.757, -0.560, 0.760, 0.890),
        new Panel("rear_bumper",   -2.370, -2.255, -0.880, 0.880, 0.00, 0.58),
    };

    /** Detachable parts, each already an oriented box in the layout. */
    public static final Panel HOOD =
            new Panel("hood", 0.950, 2.420, -0.880, 0.880, 0.45, 1.12);
    public static final Panel DOOR_LEFT =
            new Panel("door_l", -0.190, 0.950, -0.900, -0.740, 0.46, 1.80);
    public static final Panel DOOR_RIGHT =
            new Panel("door_r", -0.190, 0.950, 0.740, 0.900, 0.46, 1.80);
    public static final Panel TAILGATE =
            new Panel("tailgate", -2.420, -2.180, -0.760, 0.760, 0.58, 1.13);
    public static final Panel BED =
            new Panel("bed", -2.220, -0.400, -0.760, 0.760, 0.74, 1.16);

    /**
     * Anchor stiffness by part family, in N/m.  One value for the whole truck
     * (900 kN/m) rang at 16 m/s; these are sized so that the static load of the
     * panel lands at 1-4 cm of lag, which is stiff without oscillating.
     */
    public static double anchorStiffness(String part) {
        if ("front_bumper".equals(part) || "engine_bay".equals(part)) {
            return 260_000.0;
        }
        if ("cab".equals(part) || "cab_front".equals(part)
                || "cab_upper".equals(part) || "cab_pillar".equals(part)) {
            return 320_000.0;
        }
        if ("bed_floor".equals(part) || "bed_wall_left".equals(part)
                || "bed_wall_right".equals(part) || "bed_bulkhead".equals(part)
                || "rear_bumper".equals(part) || "bed".equals(part)) {
            return 150_000.0;
        }
        if ("hood".equals(part) || "door_l".equals(part) || "door_r".equals(part)
                || "tailgate".equals(part)) {
            return 110_000.0;
        }
        return 200_000.0;
    }

    /** Anchor damping, N s/m.  Critical-ish for the stiffness above. */
    public static double anchorDamping(String part) {
        return 0.55 * Math.sqrt(anchorStiffness(part) * 5.0);
    }

    /** Per-part plastic travel limit, as a fraction of the member length. */
    public static double deformLimit(String part) {
        if ("front_bumper".equals(part) || "engine_bay".equals(part)) {
            return 0.55;
        }
        if ("hood".equals(part) || "door_l".equals(part) || "door_r".equals(part)) {
            return 0.35;
        }
        if ("cab".equals(part) || "cab_front".equals(part)
                || "cab_upper".equals(part) || "cab_pillar".equals(part)) {
            return 0.10;
        }
        return 0.25;
    }

    /** True for the parts that may crush: everything ahead of the cab. */
    public static boolean isCrushZone(String part) {
        return "front_bumper".equals(part) || "engine_bay".equals(part)
                || "hood".equals(part);
    }

    public static Panel[] all() {
        Panel[] all = new Panel[BODY.length + 5];
        System.arraycopy(BODY, 0, all, 0, BODY.length);
        all[BODY.length] = HOOD;
        all[BODY.length + 1] = DOOR_LEFT;
        all[BODY.length + 2] = DOOR_RIGHT;
        all[BODY.length + 3] = TAILGATE;
        all[BODY.length + 4] = BED;
        return all;
    }
}
