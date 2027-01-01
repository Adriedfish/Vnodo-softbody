package com.bamng.core;

import java.io.IOException;
import java.io.InputStream;
import java.io.OutputStream;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.Properties;
import java.util.logging.Level;
import java.util.logging.Logger;

/**
 * Persistent Vnodo client tuning.
 *
 * <p>The values are crash compliance multipliers for the authoring regions,
 * not a global "damage on/off" switch.  They are applied to every soft beam
 * at build time and can be re-applied live from the Vettura settings screen.
 * The file is intentionally plain properties so a pack author can ship a
 * default profile without a custom screen.</p>
 */
public final class VnodoConfig {
    public static final String[] REGIONS = {
            "front_bumper", "hood", "body", "bed_floor", "rear_body", "tailgate", "wheel"
    };
    public static final double[] DEFAULTS = {
            0.80, 0.50, 0.70, 0.90, 0.80, 0.70, 1.00
    };
    /**
     * Hidden sub-part multipliers.  These are intentionally not written to
     * the properties file or exposed as sliders; they refine the seven public
     * regions into cab front, cab, bed bulkhead, bed sides, bed inner panels
     * and the bed-mounted spare.  A side panel is slightly softer than the
     * bulkhead, the safety cage is stiffer, and the spare follows the bed.
     */
    private static final double DETAIL_CAB_FRONT = 1.12;
    private static final double DETAIL_CAB = 1.18;
    private static final double DETAIL_BED_BULKHEAD = 1.08;
    private static final double DETAIL_BED_SIDE = 0.96;
    private static final double DETAIL_BED_INNER = 1.02;
    private static final double DETAIL_SPARE = 0.85;

    private static final double[] SOFT = {
            0.55, 0.35, 0.50, 0.65, 0.55, 0.50, 1.00
    };
    private static final double[] HARD = {
            1.10, 0.80, 1.00, 1.20, 1.10, 1.00, 1.00
    };
    private static final Logger LOG = Logger.getLogger("vnodo");
    private static final VnodoConfig INSTANCE = new VnodoConfig();
    /**
     * Compile-time escape hatch for a deliberately locked demo build.
     * 0.7.1-beta leaves the profile editable; the old 0.7.0 hard lock is no
     * longer the release default.
     */
    public static final boolean PHYSICS_LOCKED = false;

    /** One-time migration marker for the old 0.7.0 hard-locked profile. */
    private static final int PROFILE_VERSION = 2;

    private final double[] scales = DEFAULTS.clone();
    private Path path = Path.of("config", "vnodo-client.properties");
    private boolean enabled = true;
    private boolean debugHud = true;
    private boolean verboseTrace = false;
    private boolean dirty;
    private String source = "vnodo";
    private int boxMillimeters=250;
    private String preset = "default";

    private VnodoConfig() {
    }

    public static VnodoConfig get() {
        return INSTANCE;
    }

    public static void setConfigPath(Path configPath) {
        if (configPath != null) {
            INSTANCE.path = configPath;
        }
    }

    public static void load() {
        INSTANCE.loadFromDisk();
    }

    public static void save() {
        INSTANCE.dirty = false;
        INSTANCE.saveToDisk();
    }

    /** Flush pending slider edits at most once per client tick. */
    public static void saveIfDirty() {
        if (INSTANCE.dirty) {
            INSTANCE.dirty = false;
            INSTANCE.saveToDisk();
        }
    }

    public static boolean enabled() {
        return INSTANCE.enabled;
    }

    public static void setEnabled(boolean value) {
        INSTANCE.enabled = value;
        INSTANCE.saveToDisk();
    }

    public static boolean ownPhysics() {
        return true;
    }

    public static boolean verboseTrace() {
        return INSTANCE.verboseTrace;
    }

    public static void setVerboseTrace(boolean value) {
        INSTANCE.verboseTrace = value;
        INSTANCE.saveToDisk();
    }

    /** Always use Bc when Vnodo takes control, including legacy profiles. */
    public static boolean bcPhysics() {
        return true;
    }

    public static boolean debugHud() {
        return INSTANCE.debugHud;
    }

    public static void setDebugHud(boolean value) {
        INSTANCE.debugHud = value;
        INSTANCE.saveToDisk();
    }

    public static String source() {
        return INSTANCE.source;
    }

    public static void setSource(String value) {
        INSTANCE.source = "vettura".equalsIgnoreCase(value) ? "vettura" : "vnodo";
        INSTANCE.saveToDisk();
    }

    public static int boxMillimeters() { return INSTANCE.boxMillimeters; }

    public static void cycleBoxSize() {
        INSTANCE.boxMillimeters=switch(INSTANCE.boxMillimeters) {
            case 500 -> 250;
            case 250 -> 125;
            default -> 500;
        };
        INSTANCE.dirty=true;
    }

    public static String preset() {
        return INSTANCE.preset;
    }

    public static void applyPreset(String value) {
        if (PHYSICS_LOCKED) {
            // Do not let a stale properties file or a soft/default button
            // silently re-enable the old paper shell.
            System.arraycopy(HARD, 0, INSTANCE.scales, 0, HARD.length);
            INSTANCE.preset = "hard";
            INSTANCE.saveToDisk();
            return;
        }
        switch (value == null ? "" : value) {
            case "soft" -> {
                System.arraycopy(SOFT, 0, INSTANCE.scales, 0, SOFT.length);
                INSTANCE.preset = "soft";
            }
            case "hard" -> {
                System.arraycopy(HARD, 0, INSTANCE.scales, 0, HARD.length);
                INSTANCE.preset = "hard";
            }
            default -> {
                System.arraycopy(DEFAULTS, 0, INSTANCE.scales, 0, DEFAULTS.length);
                INSTANCE.preset = "default";
            }
        }
        INSTANCE.saveToDisk();
    }

    static double defaultScale(String region) {
        int index = baseIndex(region);
        return index < 0 ? 1.0 : clamp(DEFAULTS[index] * detailFactor(region));
    }

    public static double scale(String region) {
        int index = baseIndex(region);
        if (index < 0) {
            return 1.0;
        }
        // Keep the old -D system-property escape hatch for headless probes.
        String override = System.getProperty("vnodo.region." + region);
        if (override == null && !REGIONS[index].equals(region)) {
            override = System.getProperty("vnodo.region." + REGIONS[index]);
        }
        if (override == null) {
            override = System.getProperty("bamng.region." + region);
        }
        if (override == null && !REGIONS[index].equals(region)) {
            override = System.getProperty("bamng.region." + REGIONS[index]);
        }
        if (override != null && !override.isBlank()) {
            try {
                return clamp(Double.parseDouble(override.trim()));
            } catch (NumberFormatException ignored) {
                // fall through to the persisted/locked value
            }
        }
        double base = PHYSICS_LOCKED ? HARD[index] : clamp(INSTANCE.scales[index]);
        return clamp(base * detailFactor(region));
    }

    /**
     * Public region backing a hidden sub-part.  The menu only edits the seven
     * entries in {@link #REGIONS}; this mapping keeps detailed lattice labels
     * tied to the player-visible slider they belong to.
     */
    public static String baseRegion(String region) {
        int index = baseIndex(region);
        return index < 0 ? "body" : REGIONS[index];
    }

    private static int baseIndex(String region) {
        return switch (region == null ? "" : region) {
            case "cab_front", "cab", "cab_upper", "cab_pillar", "engine_bay", "engine" -> indexOf("body");
            case "bed_bulkhead", "bed", "bed_wall_left", "bed_wall_right", "side_left", "side_right", "bed_side_l", "bed_side_r",
                 "bed_inner_l", "bed_inner_r", "spare_tire" -> indexOf("bed_floor");
            default -> indexOf(region);
        };
    }

    private static double detailFactor(String region) {
        return switch (region == null ? "" : region) {
            case "cab_front" -> DETAIL_CAB_FRONT;
            case "cab" -> DETAIL_CAB;
            case "bed_bulkhead" -> DETAIL_BED_BULKHEAD;
            case "bed_side_l", "bed_side_r" -> DETAIL_BED_SIDE;
            case "bed_inner_l", "bed_inner_r" -> DETAIL_BED_INNER;
            case "spare_tire" -> DETAIL_SPARE;
            default -> 1.0;
        };
    }

    public static double value(String region) {
        int index = indexOf(region);
        if (index < 0) {
            return 1.0;
        }
        return PHYSICS_LOCKED ? HARD[index] : clamp(INSTANCE.scales[index]);
    }

    public static void setValue(String region, double value) {
        if (PHYSICS_LOCKED) {
            // The settings screen still renders the row, but dragging it must
            // not create a second source of truth for crash stiffness.
            return;
        }
        int index = indexOf(region);
        if (index < 0) {
            return;
        }
        double next = clamp(value);
        if (Math.abs(next - INSTANCE.scales[index]) < 1.0e-4) {
            return;
        }
        INSTANCE.scales[index] = next;
        INSTANCE.preset = "custom";
        INSTANCE.dirty = true;
    }

    public static void reset() {
        // The 0.7.1 default is one step softer than the old hard lock.
        // "hard" remains selectable for players who want the tested stiff shell.
        System.arraycopy(DEFAULTS, 0, INSTANCE.scales, 0, DEFAULTS.length);
        INSTANCE.boxMillimeters=250;
        INSTANCE.enabled = true;
        INSTANCE.debugHud = true;
        INSTANCE.source = "vnodo";
        INSTANCE.preset = "default";
        INSTANCE.dirty = false;
        INSTANCE.saveToDisk();
    }

    public static double clamp(double value) {
        if (!Double.isFinite(value)) {
            return 1.0;
        }
        return Math.max(0.10, Math.min(1.50, value));
    }

    private static int indexOf(String region) {
        if (region == null) {
            return -1;
        }
        for (int i = 0; i < REGIONS.length; i++) {
            if (REGIONS[i].equals(region)) {
                return i;
            }
        }
        return -1;
    }

    private void loadFromDisk() {
        if (this.path == null || !Files.isRegularFile(this.path)) {
            return;
        }
        Properties properties = new Properties();
        try (InputStream in = Files.newInputStream(this.path)) {
            properties.load(in);
        } catch (IOException exception) {
            LOG.log(Level.WARNING, "Vnodo config read failed: " + this.path, exception);
            return;
        }
        int profileVersion = parseProfileVersion(properties.getProperty("profile_version"));
        this.enabled = Boolean.parseBoolean(properties.getProperty("enabled", "true"));
        this.debugHud = Boolean.parseBoolean(properties.getProperty("debug_hud", "true"));
        this.verboseTrace = Boolean.parseBoolean(properties.getProperty("verbose_trace", "false"));
        this.source = "vettura".equalsIgnoreCase(properties.getProperty("source", "vnodo"))
                ? "vettura" : "vnodo";
        this.boxMillimeters=switch(properties.getProperty("box_mm","250")) {
            case "125" -> 125;
            case "500" -> 500;
            default -> 250;
        };
        this.preset = properties.getProperty("preset", "default");
        for (int i = 0; i < REGIONS.length; i++) {
            String key = "region." + REGIONS[i];
            String raw = properties.getProperty(key);
            if (raw != null) {
                try {
                    this.scales[i] = clamp(Double.parseDouble(raw.trim()));
                } catch (NumberFormatException ignored) {
                    this.scales[i] = DEFAULTS[i];
                }
            }
        }
        if (PHYSICS_LOCKED) {
            System.arraycopy(HARD, 0, this.scales, 0, HARD.length);
            this.preset = "hard";
        }
        if (profileVersion < PROFILE_VERSION) {
            // 0.7.0 wrote a hard-locked config without a profile marker.
            // Migrate that exact profile once so existing players get the
            // new default instead of staying stuck on hard. A hand-edited
            // custom profile from before the lock is preserved.
            if (isHardLockedProfile()) {
                System.arraycopy(DEFAULTS, 0, this.scales, 0, DEFAULTS.length);
                this.preset = "default";
            }
            this.dirty = false;
            this.saveToDisk();
        }
    }

    private boolean isHardLockedProfile() {
        if (!"hard".equals(this.preset)) {
            return false;
        }
        for (int i = 0; i < REGIONS.length; i++) {
            if (Math.abs(this.scales[i] - HARD[i]) > 1.0e-4) {
                return false;
            }
        }
        return true;
    }

    private static int parseProfileVersion(String raw) {
        if (raw == null || raw.isBlank()) {
            return 0;
        }
        try {
            return Integer.parseInt(raw.trim());
        } catch (NumberFormatException ignored) {
            return 0;
        }
    }

    private void saveToDisk() {
        if (this.path == null) {
            return;
        }
        Properties properties = new Properties();
        properties.setProperty("profile_version", Integer.toString(PROFILE_VERSION));
        properties.setProperty("enabled", Boolean.toString(this.enabled));
        properties.setProperty("debug_hud", Boolean.toString(this.debugHud));
        properties.setProperty("own_physics", "true");
        properties.setProperty("bc_physics", "true");
        properties.setProperty("verbose_trace", Boolean.toString(this.verboseTrace));
        properties.setProperty("source", this.source);
        properties.setProperty("box_mm", Integer.toString(boxMillimeters));
        properties.setProperty("preset", this.preset);
        for (int i = 0; i < REGIONS.length; i++) {
            properties.setProperty("region." + REGIONS[i], Double.toString(clamp(this.scales[i])));
        }
        try {
            Path parent = this.path.getParent();
            if (parent != null) {
                Files.createDirectories(parent);
            }
            try (OutputStream out = Files.newOutputStream(this.path)) {
                properties.store(out, "Vnodo client tuning");
            }
        } catch (IOException exception) {
            LOG.log(Level.WARNING, "Vnodo config write failed: " + this.path, exception);
        }
    }
}
