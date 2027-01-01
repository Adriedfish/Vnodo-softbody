package com.bamng.core;

/**
 * Packing for the render binding: which lattice nodes a vertex is bound to and
 * with what weight.
 *
 * <p>The renderer needs this on the hot path (one lookup per vertex per frame),
 * so it lives in a long instead of an array.  Four bones do not fit in 64 bits
 * with 8-bit weights (4x10 index bits + 4x8 weight bits = 72), so the fourth
 * weight is implicit: the three stored weights are quantised to 7 bits and the
 * remainder belongs to bone three.  The error is at most 3/127 = 2.4 % of the
 * total, which is far below the visual threshold for a deforming panel.
 *
 * <p>Kept free of any Minecraft or client dependency so it can be unit tested
 * headlessly: {@link BindingCodecTest} round-trips a hundred thousand random
 * weight sets.
 */
public final class BindingCodec {
    /** Index field width: the T15 lattice has 542 nodes, so ten bits. */
    public static final int INDEX_BITS = 10;
    public static final int INDEX_MASK = (1 << INDEX_BITS) - 1;
    /** Weight field width; three stored, the fourth implied. */
    public static final int WEIGHT_BITS = 7;
    public static final int WEIGHT_MAX = (1 << WEIGHT_BITS) - 1;

    private BindingCodec() {
    }

    /**
     * @return packed binding, or -1 when there is nothing to bind (all weights
     *         zero).  Never returns 0 so the caller can use 0 as "not cached".
     */
    public static long pack(int i0, int i1, int i2, int i3,
                            double w0, double w1, double w2, double w3) {
        double total = w0 + w1 + w2 + w3;
        if (!(total > 1.0e-9)) {
            return -1L;
        }
        double n0 = w0 / total;
        double n1 = w1 / total;
        double n2 = w2 / total;
        int q0 = (int) Math.round(n0 * WEIGHT_MAX);
        int q1 = (int) Math.round(n1 * WEIGHT_MAX);
        int q2 = (int) Math.round(n2 * WEIGHT_MAX);
        // Independent rounding can push the stored three past the maximum,
        // which would give the implicit fourth a negative share.
        if (q0 + q1 + q2 > WEIGHT_MAX) {
            double scale = WEIGHT_MAX / (double) (q0 + q1 + q2);
            q0 = (int) Math.floor(q0 * scale);
            q1 = (int) Math.floor(q1 * scale);
            q2 = (int) Math.floor(q2 * scale);
        }
        long packed = (i0 & INDEX_MASK)
                | ((long) (i1 & INDEX_MASK) << 10)
                | ((long) (i2 & INDEX_MASK) << 20)
                | ((long) (i3 & INDEX_MASK) << 30)
                | ((long) q0 << 40)
                | ((long) q1 << 47)
                | ((long) q2 << 54);
        return packed == 0L ? -1L : packed;
    }

    public static int index(long packed, int slot) {
        return (int) ((packed >>> (INDEX_BITS * slot)) & INDEX_MASK);
    }

    /** Weights for bones 0..3, normalised to sum to 1. */
    public static double[] weights(long packed) {
        double[] out = new double[4];
        weights(packed,out);
        return out;
    }

    public static void weights(long packed, double[] out) {
        double w0 = (packed >>> 40) & WEIGHT_MAX;
        double w1 = (packed >>> 47) & WEIGHT_MAX;
        double w2 = (packed >>> 54) & WEIGHT_MAX;
        double w3 = Math.max(0.0, WEIGHT_MAX - w0 - w1 - w2);
        double total = w0 + w1 + w2 + w3;
        out[0]=w0/total; out[1]=w1/total; out[2]=w2/total; out[3]=w3/total;
    }
}
