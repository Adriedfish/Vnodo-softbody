package com.bamng.core;

import com.antaurora.vettura.vehicle.VehicleLayout;
import com.antaurora.vettura.vehicle.physics.VehicleSpec;

import java.util.Locale;

/**
 * Why does the shell twitch while the truck stands still?
 *
 * <p>The 19:39 game log showed node speeds of 1.1-2.0 m/s with the frame at
 * zero velocity.  A lattice rings when a member's own frequency sits near the
 * sample rate: an implicit integrator keeps it bounded but cannot hide the
 * motion.  This probe prints the frequency distribution of all members, the
 * count above 60 Hz (the 20 Hz tick with 8 substeps samples at 160 Hz, so 60 Hz
 * is already close), and which parts own them.</p>
 */
public final class BamngFrequencyProbe {
    /** Above this the member is expected to ring visibly. */
    private static final double LIMIT_HZ = 60.0;

    public static void main(String[] args) {
        VehicleBody body = VehicleBody.create(VehicleLayout.T15, VehicleSpec.T15, 0.82);
        SoftBodyWorld world = body.world;

        double[] freq = new double[world.beams.size()];
        int n = 0;
        double maxHz = 0.0;
        double sum = 0.0;
        int over = 0;
        java.util.Map<String, Integer> byPart = new java.util.LinkedHashMap<>();
        java.util.Map<String, Double> maxByPart = new java.util.LinkedHashMap<>();
        double minMass = Double.MAX_VALUE;
        double maxMass = 0.0;

        for (SoftNode node : world.nodes) {
            minMass = Math.min(minMass, node.mass);
            maxMass = Math.max(maxMass, node.mass);
        }

        for (SoftBeam beam : world.beams) {
            SoftNode a = world.nodes.get(beam.a);
            SoftNode b = world.nodes.get(beam.b);
            // Reduced mass: the lighter endpoint dominates the oscillation.
            double reduced = (a.mass * b.mass) / Math.max(1.0e-9, a.mass + b.mass);
            double omega = Math.sqrt(Math.abs(beam.beamSpring) / Math.max(1.0e-9, reduced));
            double hz = omega / (2.0 * Math.PI);
            freq[n++] = hz;
            sum += hz;
            maxHz = Math.max(maxHz, hz);
            String part = a.part != null ? a.part : b.part;
            if (part == null) {
                part = "?";
            }
            maxByPart.merge(part, hz, Math::max);
            if (hz > LIMIT_HZ) {
                over++;
                byPart.merge(part, 1, Integer::sum);
            }
        }

        java.util.Arrays.sort(freq, 0, n);
        System.out.println(String.format(Locale.ROOT,
                "beams=%d  nodeMass %.2f..%.2f kg", n, minMass, maxMass));
        System.out.println(String.format(Locale.ROOT,
                "freq Hz   p50=%.1f  p90=%.1f  p99=%.1f  max=%.1f  mean=%.1f",
                q(freq, n, 0.50), q(freq, n, 0.90), q(freq, n, 0.99), maxHz, sum / n));
        System.out.println(String.format(Locale.ROOT,
                "over %.0f Hz: %d / %d beams (%.1f%%)", LIMIT_HZ, over, n,
                100.0 * over / n));
        System.out.println("worst parts by max frequency:");
        maxByPart.entrySet().stream()
                .sorted((x, y) -> Double.compare(y.getValue(), x.getValue()))
                .limit(10)
                .forEach(e -> System.out.println(String.format(Locale.ROOT,
                        "   %-16s max %6.1f Hz   over-limit beams %d",
                        e.getKey(), e.getValue(),
                        byPart.getOrDefault(e.getKey(), 0))));
        System.out.println(over == 0 ? "FREQ OK" : "FREQ OVER");
    }

    private static double q(double[] sorted, int n, double p) {
        if (n == 0) {
            return 0.0;
        }
        int i = (int) Math.min(n - 1, Math.max(0, Math.round(p * (n - 1))));
        return sorted[i];
    }
}
