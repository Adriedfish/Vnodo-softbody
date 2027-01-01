package com.bamng.client;

import java.io.PrintWriter;
import java.io.StringWriter;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.nio.file.StandardCopyOption;
import java.time.LocalDateTime;
import java.time.format.DateTimeFormatter;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Vnodo full trace: the most detailed log the mod can write, on by default.
 *
 * <p>One line per tick with (a) the ordered list of pipeline stages that ran
 * this tick, so "how far did the code get, and what already executed" is
 * readable from a single line, and (b) all key data of the tick (chassis,
 * Vettura physics, shell, wheel, inputs).  Events (attach, create, toggle,
 * mixin skip, exceptions) are written as they happen.  The file is
 * {@code logs/vnodo-full.log} in the game directory; at 16 MB it rotates to
 * {@code vnodo-full.prev.log}.</p>
 */
public final class VnodoTrace {
    private static final boolean ENABLED = !"false".equals(System.getProperty("vnodo.trace", "true"));
    private static final long ROTATE_BYTES = 16L * 1024L * 1024L;
    private static final DateTimeFormatter TIME = DateTimeFormatter.ofPattern("HH:mm:ss.SSS");

    private static PrintWriter writer;
    private static Path file;
    private static final long START_NANOS = System.nanoTime();
    private static final StringBuilder STAGES = new StringBuilder();
    private static final List<String> DATA = new ArrayList<>();
    private static final List<String> PREVIOUS_STAGES = new ArrayList<>();
    private static String previousLine = "";
    private static int tickNumber = -1;
    private static int lineCount;

    private VnodoTrace() {
    }

    public static boolean enabled() {
        return ENABLED;
    }

    private static synchronized void ensureOpen() {
        if (writer != null) {
            return;
        }
        try {
            Path dir = com.bamng.BamngMod.gameDirectory().resolve("logs");
            Files.createDirectories(dir);
            file = dir.resolve("vnodo-full.log");
            if (Files.exists(file) && Files.size(file) > ROTATE_BYTES) {
                Files.move(file, dir.resolve("vnodo-full.prev.log"),
                        StandardCopyOption.REPLACE_EXISTING);
            }
            writer = new PrintWriter(Files.newBufferedWriter(file, StandardCharsets.UTF_8));
            Runtime.getRuntime().addShutdownHook(new Thread(VnodoTrace::flush,"vnodo-trace-flush"));
            writer.println("# Vnodo full trace started " + LocalDateTime.now()
                    + "  vnodo=" + VnodoTrace.class.getPackage().getImplementationVersion()
                    + "  java=" + System.getProperty("java.version")
                    + "  os=" + System.getProperty("os.name"));
        } catch (Throwable failed) {
            writer = new PrintWriter(java.io.Writer.nullWriter());
        }
    }

    public static synchronized void beginTick(int tick) {
        if (!ENABLED) {
            return;
        }
        tickNumber = tick;
        STAGES.setLength(0);
        DATA.clear();
        PREVIOUS_STAGES.clear();
        if (previousLine != null && !previousLine.isEmpty()) {
            PREVIOUS_STAGES.add(previousLine);
        }
    }

    public static synchronized void stage(String name) {
        if (!ENABLED) {
            return;
        }
        if (STAGES.length() > 0) {
            STAGES.append(">");
        }
        STAGES.append(name);
    }

    public static synchronized void put(String key, Object value) {
        if (!ENABLED) {
            return;
        }
        if (value instanceof Double || value instanceof Float) {
            DATA.add(key + "=" + String.format(Locale.ROOT, "%.4f", ((Number) value).doubleValue()));
        } else {
            DATA.add(key + "=" + value);
        }
    }

    public static synchronized void endTick() {
        if (!ENABLED) {
            return;
        }
        ensureOpen();
        StringBuilder line = new StringBuilder(256);
        line.append(LocalDateTime.now().format(TIME)).append(" T").append(tickNumber)
                .append(" +").append(Math.round((System.nanoTime() - START_NANOS) / 1.0e6)).append("ms")
                .append(" stages=").append(STAGES)
                .append("  data=").append(String.join(" ", DATA));
        previousLine = line.toString();
        writer.println(line);
        if ((++lineCount & 7)==0) writer.flush();
    }

    public static synchronized void pair(int trucks,int candidates,int contacts,long micros) {
        if(ENABLED && writer!=null)
            writer.println(LocalDateTime.now().format(TIME)+" PAIR trucks="+trucks+" candidates="+candidates
                    +" impulses="+contacts+" us="+micros);
    }

    public static synchronized void event(String name, String detail) {
        if (!ENABLED) {
            return;
        }
        ensureOpen();
        writer.println(LocalDateTime.now().format(TIME) + " EVENT " + name
                + (detail == null || detail.isEmpty() ? "" : "  " + detail));
        writer.flush();
    }

    public static synchronized void error(String where, Throwable t) {
        ensureOpen();
        StringWriter sw = new StringWriter();
        t.printStackTrace(new PrintWriter(sw));
        writer.println(LocalDateTime.now().format(TIME) + " ERROR " + where);
        writer.println(sw);
        writer.flush();
    }

    public static synchronized void dumpConfig() {
        if (!ENABLED) {
            return;
        }
        ensureOpen();
        writer.println(LocalDateTime.now().format(TIME) + " CONFIG enabled=" + com.bamng.core.VnodoConfig.enabled()
                + " source=" + com.bamng.core.VnodoConfig.source()
                + " debugHud=" + com.bamng.core.VnodoConfig.debugHud()
                + " ownPhysics=" + com.bamng.core.VnodoConfig.ownPhysics()
                + " ownPhysicsEffective=" + OwnPhysics.enabled());
    }

    // ------------------------------------------------------------------
    // Verbose ("the most detailed log in the universe") - enabled by the
    // settings toggle / config verbose_trace=true.  Separate file
    // logs/vnodo-verbose.log, 32 MB rotation.
    // ------------------------------------------------------------------
    private static PrintWriter vWriter;
    private static Path vFile;

    public static boolean verboseEnabled() {
        return ENABLED && com.bamng.core.VnodoConfig.verboseTrace();
    }

    private static synchronized void ensureVerboseOpen() {
        if (vWriter != null) {
            return;
        }
        try {
            Path dir = com.bamng.BamngMod.gameDirectory().resolve("logs");
            Files.createDirectories(dir);
            vFile = dir.resolve("vnodo-verbose.log");
            if (Files.exists(vFile) && Files.size(vFile) > 32L * 1024L * 1024L) {
                Files.move(vFile, dir.resolve("vnodo-verbose.prev.log"),
                        StandardCopyOption.REPLACE_EXISTING);
            }
            vWriter = new PrintWriter(Files.newBufferedWriter(vFile, StandardCharsets.UTF_8), true);
            vWriter.println("# vnodo verbose trace started " + LocalDateTime.now());
        } catch (Throwable failed) {
            vWriter = new PrintWriter(java.io.Writer.nullWriter());
        }
    }

    public static synchronized void verbose(String text) {
        if (!verboseEnabled()) {
            return;
        }
        ensureVerboseOpen();
        vWriter.print(text);
        if (!text.endsWith("\n")) {
            vWriter.println();
        }
    }

    public static synchronized void flush() {
        if (writer != null) {
            writer.flush();
        }
    }
}
