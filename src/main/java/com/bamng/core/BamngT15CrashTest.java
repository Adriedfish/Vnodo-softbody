package com.bamng.core;

import com.antaurora.vettura.vehicle.VehicleLayout;
import com.antaurora.vettura.vehicle.physics.VehicleSpec;

/** Barrier regression using the actual Vettura T15 layout and spec. */
public final class BamngT15CrashTest {
    /** Mean X of the anchored (frame) nodes: the body origin for measurements. */
    private static double frameOrigin(SoftBodyWorld world) {
        double sum = 0.0;
        int count = 0;
        for (SoftNode node : world.nodes) {
            if (node.anchored) {
                sum += node.position.x;
                count++;
            }
        }
        return count > 0 ? sum / count : 0.0;
    }

    public static void main(String[] args) {
        VehicleBody body = VehicleBody.create(VehicleLayout.T15, VehicleSpec.T15, 0.82);
        SoftBodyWorld world = body.world;
        world.gravityScale = 0.0;
        world.groundY = -100.0;

        // Mirror the runtime's init(): capture local coordinates and anchor
        // targets before imparting the approach velocity to the free crumple zone.
        for (SoftNode node : world.nodes) {
            node.localX = node.position.x;
            node.localY = node.position.y - body.baseY;
            node.localZ = node.position.z;
            node.targetX = node.position.x;
            node.targetY = node.position.y;
            node.targetZ = node.position.z;
            // The whole vehicle travels, frame included.  Velocities on the
            // free nodes only, with the anchors nailed to spawn, made the shell
            // crush itself against its own frame with no wall involved.
            node.velocity.set(28.0, 0.0, 0.0);
        }
        world.addCollisionBox(body.front + 0.10, 0.0, -3.0,
                body.front + 0.70, 3.2, 3.0);
        // This crash harness is the confirmed-impact window equivalent used
        // by the client.  Without arming it, the wall contact is treated as a
        // parked squeeze and intentionally writes no permanent plastic.
        world.damageUpdateEnabled = true;
        world.crashGateArmed = true;

        double originalFront = -1.0e9;
        for (SoftNode node : world.nodes) {
            originalFront = Math.max(originalFront, node.rest.x);
        }
        // The lattice's own stability answer, not a hardcoded floor.
        int substeps = Math.max(1, Math.min(60, world.recommendedSubsteps(0.05)));
        // 1.8 t rigid frame.  The barrier slows the frame through the momentum
        // the shell loses at the contacts, so the front stops while the rest of
        // the truck keeps its inertia -- which is what folds a nose instead of
        // yanking the whole body forward every tick.
        BamngCrashFrame frame = new BamngCrashFrame(28.0);
        SoftNode[] simNodes = world.nodeArray();
        boolean hashBeams = Boolean.getBoolean("vnodo.hashBeams");
        int dumpTick = Integer.getInteger("vnodo.dumpTick", -1);
        long t0 = System.nanoTime();
        for (int i = 0; i < 40; i++) {
            world.rigidVelX = frame.vx;
            frame.advance(world, 0.05);
            world.step(0.05, substeps);
            frame.followShell(simNodes);
            if (hashBeams) {
                // Per-tick fingerprint of the beam material state.  Two runs of
                // the same crash must produce the same line; the first line
                // that differs is the first tick the two solvers disagree.
                long h = 1L;
                // Node state goes into the same fingerprint.  Beam-level state
                // matched at tick 0 while the next tick diverged, so the only
                // place left for the difference to hide is the nodes.
                long nh = 1L;
                for (SoftNode node : world.nodes) {
                    nh = nh * 1000003L ^ Double.doubleToLongBits(node.position.x);
                    nh = nh * 1000003L ^ Double.doubleToLongBits(node.position.y);
                    nh = nh * 1000003L ^ Double.doubleToLongBits(node.position.z);
                    nh = nh * 1000003L ^ Double.doubleToLongBits(node.velocity.x);
                    nh = nh * 1000003L ^ Double.doubleToLongBits(node.velocity.y);
                    nh = nh * 1000003L ^ Double.doubleToLongBits(node.velocity.z);
                    nh = nh * 1000003L ^ Double.doubleToLongBits(node.plasticX);
                    nh = nh * 1000003L ^ Double.doubleToLongBits(node.plasticY);
                    nh = nh * 1000003L ^ Double.doubleToLongBits(node.plasticZ);
                    nh = nh * 1000003L ^ node.lastBoxContactTick;
                }
                int shortNow = 0;
                for (SoftBeam beam : world.beams) {
                    h = h * 1000003L ^ Double.doubleToLongBits(beam.restLength);
                    h = h * 1000003L ^ Double.doubleToLongBits(beam.beamStrength);
                    h = h * 1000003L ^ Double.doubleToLongBits(beam.plasticWork);
                    h = h * 1000003L ^ (beam.broken ? 1 : 0);
                    // Every scalar the solver reads or writes.  A field that is
                    // missing here is a field the divergence can hide in, and
                    // the first version of this probe hid in exactly that way.
                    h = h * 1000003L ^ Double.doubleToLongBits(beam.plasticWorkLimit);
                    h = h * 1000003L ^ Double.doubleToLongBits(beam.foldAccum);
                    h = h * 1000003L ^ beam.foldEvents;
                    h = h * 1000003L ^ Double.doubleToLongBits(beam.maxPosStress);
                    h = h * 1000003L ^ Double.doubleToLongBits(beam.maxNegStress);
                    h = h * 1000003L ^ Double.doubleToLongBits(beam.minmaxStress);
                    h = h * 1000003L ^ Double.doubleToLongBits(beam.plasticStrain);
                    h = h * 1000003L ^ beam.yieldCount;
                    h = h * 1000003L ^ (beam.deformed ? 1 : 0);
                    h = h * 1000003L ^ beam.wallDentTick;
                    if (beam.originalRestLength - beam.restLength > 0.004) {
                        shortNow++;
                    }
                }
                System.out.println("TICK " + i + " hash=" + Long.toHexString(h)
                        + " nodes=" + Long.toHexString(nh)
                        + " short=" + shortNow + " broken=" + world.damage.brokenBeamCount());
            }
            if (dumpTick == i) {
                for (int b = 0; b < world.beams.size(); b++) {
                    SoftBeam beam = world.beams.get(b);
                    System.out.printf(java.util.Locale.ROOT,
                            "BEAM %d rest=%.12f strength=%.6f work=%.6f lim=%.6f yielded=%d broken=%b pos=%.3f neg=%.3f minmax=%.3f deform=%.3f foldAcc=%.6f foldEv=%d strain=%.6f dent=%d def=%b%n",
                            b, beam.restLength, beam.beamStrength, beam.plasticWork,
                            beam.plasticWorkLimit, beam.yieldCount, beam.broken,
                            beam.maxPosStress, beam.maxNegStress, beam.minmaxStress,
                            beam.beamDeform, beam.foldAccum, beam.foldEvents,
                            beam.plasticStrain, beam.wallDentTick, beam.deformed);
                }
            }
        }

        long simNanos = System.nanoTime() - t0;
        int shortened = 0;
        double maxShorten = 0.0;
        for (SoftBeam beam : world.beams) {
            double delta = beam.originalRestLength - beam.restLength;
            if (delta > 0.004) {
                shortened++;
                maxShorten = Math.max(maxShorten, delta);
            }
        }
        double frontAfterHit = -1.0e9;
        for (SoftNode node : world.nodes) {
            frontAfterHit = Math.max(frontAfterHit, node.position.x);
            node.velocity.set(-3.0, 0.0, 0.0);
        }
        // Frame position at the end of the hit.  The settle phase must be
        // compared at the same frame position, otherwise the vehicle driving
        // forward during the hit reads as "the nose sprang back".
        double originAtHit = frameOrigin(world);
        for (int i = 0; i < 20; i++) {
            world.step(0.05, substeps);
        }
        double frontAfterBack = -1.0e9;
        double maxSag = 0.0;
        int sagNodes = 0;
        for (SoftNode node : world.nodes) {
            frontAfterBack = Math.max(frontAfterBack, node.position.x);
            if (Math.abs(node.plasticY) > 0.005) {
                sagNodes++;
                maxSag = Math.max(maxSag, Math.abs(node.plasticY));
            }
        }

        double noseAfterBack = frontAfterBack - frameOrigin(world);
        double noseAtHit = frontAfterHit - originAtHit;

        System.out.printf("T15 CRASH frontRest=%.3f hit=%.3f back=%.3f nose=%.3f (atHit %.3f) shortened=%d maxShorten=%.3f brokenBeams=%d plastic=%.3f sagNodes=%d maxSag=%.3f%n",
                originalFront, frontAfterHit, frontAfterBack, noseAfterBack, noseAtHit,
                shortened, maxShorten,
                world.damage.brokenBeamCount(), world.plasticDepth(), sagNodes, maxSag);
        if (sagNodes == 0 || maxSag < 0.005) {
            throw new AssertionError("front fold has no banana sag: " + sagNodes + " / " + maxSag);
        }
        if (shortened < 10) {
            throw new AssertionError("wall hit did not permanently crush enough beams: " + shortened);
        }
        if (maxShorten < 0.01) {
            throw new AssertionError("crush too small: " + maxShorten);
        }
        // Rebound means the nose travells FORWARD again during the settle pass
        // after all velocities were zeroed.  It must not.
        if (noseAfterBack > noseAtHit + 0.05) {
            throw new AssertionError("front sprang forward during settle: "
                    + noseAtHit + " -> " + noseAfterBack);
        }
        System.out.printf(java.util.Locale.ROOT, "T15 TIME %.2f ms/tick (40 ticks)%n", simNanos / 1.0e6 / 40.0);
        System.out.println("T15 CRASH OK");
        // Which seams actually sheared in a 28 m/s barrier hit.  A door hinge
        // in this list is the truck shedding a door, which the user reports as
        // "the door flew off"; a nose weld is a real tear.
        if (world.parts != null) {
            StringBuilder sheared = new StringBuilder();
            for (PartAssembly.Joint joint : world.parts.joints()) {
                if (joint.broken) {
                    if (sheared.length() > 0) {
                        sheared.append(' ');
                    }
                    sheared.append(joint.a.name).append('-').append(joint.b.name)
                            .append(':').append(joint.type);
                }
            }
            System.out.println("SHEARED " + (sheared.length() == 0 ? "(none)" : sheared));
        }
    }
}
