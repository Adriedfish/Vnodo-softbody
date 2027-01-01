package com.bamng.core;

import java.util.Locale;
import java.util.Random;

/**
 * Headless check for {@link BindingCodec}: a vertex binding must round-trip its
 * node indices exactly and its weights within the quantisation error, otherwise
 * the renderer silently moves meshes (the vertical squeeze showed up as "the
 * truck drifts ahead of me" before, and a bad weight sum looks identical).
 */
public final class BindingCodecTest {
    public static void main(String[] args) {
        Random random = new Random(20261211L);
        double worstSum = 0.0;
        double worstDelta = 0.0;
        int failures = 0;
        for (int i = 0; i < 100_000; i++) {
            int i0 = random.nextInt(542);
            int i1 = random.nextInt(542);
            int i2 = random.nextInt(542);
            int i3 = random.nextInt(542);
            double w0 = random.nextDouble();
            double w1 = random.nextDouble();
            double w2 = random.nextDouble();
            double w3 = random.nextDouble();
            long packed = BindingCodec.pack(i0, i1, i2, i3, w0, w1, w2, w3);
            if (packed < 0) {
                failures++;
                continue;
            }
            if (BindingCodec.index(packed, 0) != i0
                    || BindingCodec.index(packed, 1) != i1
                    || BindingCodec.index(packed, 2) != i2
                    || BindingCodec.index(packed, 3) != i3) {
                failures++;
                continue;
            }
            double[] w = BindingCodec.weights(packed);
            double sum = w[0] + w[1] + w[2] + w[3];
            worstSum = Math.max(worstSum, Math.abs(1.0 - sum));
            double total = w0 + w1 + w2 + w3;
            double d0 = Math.abs(w[0] - w0 / total);
            double d1 = Math.abs(w[1] - w1 / total);
            double d2 = Math.abs(w[2] - w2 / total);
            double d3 = Math.abs(w[3] - w3 / total);
            worstDelta = Math.max(worstDelta, Math.max(Math.max(d0, d1), Math.max(d2, d3)));
            if (Math.abs(1.0 - sum) > 1.0e-6 || worstDelta > 0.03) {
                failures++;
            }
        }
        // A single-bone binding must come out as a clean 1.0, which is the case
        // the spare-wheel and rigid-part paths use.
        long single = BindingCodec.pack(7, 0, 0, 0, 1.0, 0.0, 0.0, 0.0);
        double[] w = BindingCodec.weights(single);
        boolean singleOk = BindingCodec.index(single, 0) == 7 && Math.abs(w[0] - 1.0) < 1.0e-6;
        if (!singleOk) {
            failures++;
        }
        System.out.println(String.format(Locale.ROOT,
                "BINDING CODEC worstSumErr=%.2e worstWeightErr=%.3f single=%b failures=%d",
                worstSum, worstDelta, singleOk, failures));
        if (failures > 0) {
            throw new AssertionError("binding codec failures " + failures);
        }
    }
}
