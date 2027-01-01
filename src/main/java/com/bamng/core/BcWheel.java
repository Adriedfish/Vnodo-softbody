package com.bamng.core;

/**
 * P4: pressure wheel (ideal-gas inflation of a closed tire surface) plus the
 * Beamcraft-style wheel friction profile (load-sensitive + Stribeck).
 */
public final class BcWheel {
    // Rest geometry is expressed in the unrotated chassis frame. A steering
    // change must move the link targets, not preload the old straight axle.
    record Link(int beam, double dx, double dy, double dz, double offset) {}
    Link[] steeringLinks = new Link[0];
    private double steerAngle;

    public void steerBy(BcKernel k, double delta) {
        steerAngle += delta;
        double sin = Math.sin(steerAngle), cos = Math.cos(steerAngle);
        for (Link link : steeringLinks) {
            double x = link.dx + sin * link.offset;
            double z = link.dz + cos * link.offset;
            k.rest[link.beam] = (float) Math.sqrt(x*x + link.dy*link.dy + z*z);
        }
    }
    /** triangle range in the owning kernel's triangle list */
    public int triStart;
    public int triEnd;

    int hub=-1;
    public double radius = 0.36;
    public double brakeForce;
    public double width = 0.24;

    /** gauge pressure in PSI (Beamcraft's unit: 1 PSI = 6894.76 Pa) */
    public float pressurePSI = 30.0f;
    public float initialVolume = 1.0f;
    public float prevVolume = 1.0f;
    public float normalSign = 1.0f;
    public boolean deflated = false;

    // friction profile (Beamcraft wheel tire attributes)
    public float staticBase = 1.0f;
    public float slidingBase = 0.85f;
    public float noLoad = 1.0f;
    public float fullLoad = 0.6f;
    public float slope = 2.5e-5f;      // load sensitivity, per N
    public float treadCoef = 1.0f;
    public float stribeckVel = 1.0f;   // m/s
    public float stribeckExp = 2.0f;
}
