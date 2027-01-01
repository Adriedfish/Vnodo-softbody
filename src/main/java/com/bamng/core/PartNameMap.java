package com.bamng.core;

import java.util.LinkedHashMap;
import java.util.Map;

/**
 * Canonical part names shared by both lattice builders.
 *
 * <p>The profile lattice names panels the way Vettura's layout does
 * ({@code engine_bay}, {@code bed_wall_left}), while the shipped generator names
 * them after the mesh ({@code engine_bay_front}, {@code bed_inner_l}).  Render
 * binding, part-loss groups, crush-zone tests and damage logs all key off these
 * strings, so switching the lattice without a mapping silently breaks parts.</p>
 *
 * <p>Every consumer should call {@link #canonical(String)} once and compare
 * against the canonical form only.</p>
 */
public final class PartNameMap {
    private static final Map<String, String> ALIASES = new LinkedHashMap<>();

    static {
        alias("engine_bay", "engine_bay_front");
        alias("bed_wall_left", "bed_inner_l", "bed_side_l");
        alias("bed_wall_right", "bed_inner_r", "bed_side_r");
        alias("bed_floor", "bed_floor_panel");
        alias("cab_pillar", "cab_pillar", "cab_rear");
        alias("cab_upper", "cab_upper", "cab_roof");
        alias("side_left", "side_left", "bed_outer_l");
        alias("side_right", "side_right", "bed_outer_r");
    }

    private PartNameMap() {
    }

    private static void alias(String canonical, String... others) {
        ALIASES.put(canonical, canonical);
        for (String other : others) {
            ALIASES.put(other, canonical);
        }
    }

    /** Canonical name for a part, or the input unchanged when it is unknown. */
    public static String canonical(String part) {
        if (part == null) {
            return null;
        }
        String mapped = ALIASES.get(part);
        return mapped != null ? mapped : part;
    }

    public static boolean same(String a, String b) {
        String ca = canonical(a);
        return ca != null && ca.equals(canonical(b));
    }

    /** True when both lattices name this part; used by the wiring probe. */
    public static boolean known(String part) {
        return ALIASES.containsKey(part);
    }

    public static int aliasCount() {
        return ALIASES.size();
    }
}
