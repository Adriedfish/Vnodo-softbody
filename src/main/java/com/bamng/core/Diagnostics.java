package com.bamng.core;

import java.util.Locale;

/**
 * One logging switchboard for the whole soft body.
 *
 * <p>Every phase of the solver and the client tick calls into this class, so a
 * single launch flag turns the entire pipeline into a trace.  Logging a line per
 * source line would freeze the client (the solver runs 45 substeps x 2075 beams
 * 20 times a second), so each call site logs either a per-tick summary or a
 * per-phase counter that is printed once at the end of the tick.
 *
 * <h2>Flags</h2>
 * <pre>
 * -Dvnodo.log.all=true        everything below
 * -Dvnodo.log.perf=true       phase timings
 * -Dvnodo.log.anchor=true     anchor spring / slide / plastic
 * -Dvnodo.log.beam=true       beam solve, yield, break
 * -Dvnodo.log.contact=true    ground / box / triangle / pair contacts
 * -Dvnodo.log.damage=true     damage graph, plastic work
 * -Dvnodo.log.part=true       part joints and detach
 * -Dvnodo.log.client=true     client tick, rigid velocity, shell offset
 * -Dvnodo.log.node=N          every phase for node N (very verbose)
 * -Dvnodo.log.every=N         print every N ticks (default 1)
 * </pre>
 */
public final class Diagnostics {
    public static final boolean ALL = Boolean.getBoolean("vnodo.log.all");
    public static final boolean PERF = ALL || Boolean.getBoolean("vnodo.log.perf");
    public static final boolean ANCHOR = ALL || Boolean.getBoolean("vnodo.log.anchor");
    public static final boolean BEAM = ALL || Boolean.getBoolean("vnodo.log.beam");
    public static final boolean CONTACT = ALL || Boolean.getBoolean("vnodo.log.contact");
    public static final boolean DAMAGE = ALL || Boolean.getBoolean("vnodo.log.damage");
    public static final boolean PART = ALL || Boolean.getBoolean("vnodo.log.part");
    public static final boolean CLIENT = ALL || Boolean.getBoolean("vnodo.log.client");
    public static final int NODE = Integer.getInteger("vnodo.log.node", -1);
    public static final int EVERY = Math.max(1, Integer.getInteger("vnodo.log.every", 1));

    private static final StringBuilder LINE = new StringBuilder(256);

    private Diagnostics() {
    }

    /** True when this tick should be printed. */
    public static boolean due(long tick) {
        return tick % EVERY == 0;
    }

    /** LOGGER is null in a headless harness, so fall back to stdout. */
    private static org.slf4j.Logger logger() {
        try {
            return com.bamng.BamngMod.LOGGER;
        } catch (Throwable ignored) {
            return null;
        }
    }

    public static void log(String category, String message) {
        org.slf4j.Logger logger = logger();
        if (logger != null) {
            logger.info("[VNODO][{}] {}", category, message);
        } else {
            System.out.println("[VNODO][" + category + "] " + message);
        }
    }

    public static void log(String category, String format, Object... args) {
        log(category, String.format(Locale.ROOT, format, args));
    }

    /** Accumulator used to build one summary line per phase. */
    public static final class Acc {
        private final StringBuilder sb = new StringBuilder(192);
        private boolean first = true;

        public Acc put(String key, Object value) {
            if (!first) {
                sb.append(' ');
            }
            sb.append(key).append('=').append(value);
            first = false;
            return this;
        }

        public Acc put(String key, double value, String fmt) {
            if (!first) {
                sb.append(' ');
            }
            sb.append(key).append('=').append(String.format(Locale.ROOT, fmt, value));
            first = false;
            return this;
        }

        public String build() {
            return sb.toString();
        }
    }

    public static Acc acc() {
        return new Acc();
    }
}
