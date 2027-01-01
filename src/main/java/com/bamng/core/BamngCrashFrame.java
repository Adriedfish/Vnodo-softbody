package com.bamng.core;

/**
 * The truck's rigid frame for headless crash harnesses: a single mass with a
 * forward velocity that the barrier can slow down.
 *
 * <p>The client does not need this.  Vettura owns a real rigid body, the wall
 * collides with that body, and the soft shell is dragged along by its anchors.
 * A headless test that instead translates the anchor targets at a constant
 * speed is not a truck hitting a wall, it is a treadmill: at 28 m/s the whole
 * shell is yanked forward every tick, the front never gets to be the only part
 * that stops, and energy ends up shearing the tailgate off a head-on hit.
 *
 * <p>So the harness gets the missing piece: momentum.  Every tick the frame
 * advances, the shell is solved, and whatever forward momentum the contacts
 * removed from the shell is removed from the frame as well, divided by the
 * truck mass.  The frame therefore decelerates the way a 1.8 t pickup does
 * instead of stopping dead on the first contact frame.
 */
public final class BamngCrashFrame {
    /** Forward velocity of the rigid body, m/s. */
    public double vx;
    /** Mass carrying that velocity, kg.  A T15 pickup is about 1.8 t. */
    public double mass = 1800.0;

    public BamngCrashFrame(double vx) {
        this.vx = vx;
    }

    /** Move the body (and every anchor target with it) for one tick. */
    public void advance(SoftBodyWorld world, double dt) {
        if (this.vx == 0.0) {
            return;
        }
        world.advanceRigidFrame(this.vx * dt, 0.0, 0.0);
    }

    /**
     * Let the frame follow the shell's own bulk velocity.
     *
     * <p>Removing "the momentum the shell lost" from the frame double-counted
     * the barrier: the shell's loss already is the impulse, subtracting it from
     * the frame again left the truck ploughing into the wall with the nose
     * dragged 1.2 m past its rest plane.  The bulk velocity is self-consistent:
     * as more of the shell is stopped by the barrier, the frame slows, and the
     * part of the truck that has not been stopped yet is still moving.
     */
    public void followShell(SoftNode[] nodes) {
        double p = 0.0;
        double m = 0.0;
        for (SoftNode node : nodes) {
            p += node.mass * node.velocity.x;
            m += node.mass;
        }
        if (m <= 1.0e-9) {
            return;
        }
        double bulk = p / m;
        if (bulk < 0.0) {
            bulk = 0.0;
        }
        this.vx = bulk;
        if (this.vx < 0.2) {
            this.vx = 0.0;
        }
    }

    /** Snapshot of the forward velocities, taken before the step. */
    public static double[] snapshot(SoftNode[] nodes) {
        double[] out = new double[nodes.length];
        for (int i = 0; i < nodes.length; i++) {
            out[i] = nodes[i].velocity.x;
        }
        return out;
    }
}
