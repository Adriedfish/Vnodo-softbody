package com.bamng.core;

import com.antaurora.vettura.vehicle.VehicleLayout;
import com.antaurora.vettura.vehicle.physics.VehicleSpec;

/**
 * One-tick reproduction of the client's rigid feed-forward against a wall.
 * The crash regression drives nodes with velocity, which goes through
 * resolveBoxes and always produced plastic.  The runtime drives positions
 * instead, through updateTargets -> sweepRigidFollow, and that path could stop
 * the nose on the wall face without ever marking it.  This probe exercises the
 * runtime path so the two can be compared.
 */
public final class BamngSweepProbe {
    public static void main(String[] args) {
        VehicleBody body = VehicleBody.create(VehicleLayout.T15, VehicleSpec.T15, 0.82);
        SoftBodyWorld world = body.world;
        world.gravityScale = 0.0;
        world.groundY = -100.0;
        for (SoftNode node : world.nodes) {
            node.localX = node.position.x;
            node.localY = node.position.y - body.baseY;
            node.localZ = node.position.z;
            node.targetX = node.position.x;
            node.targetY = node.position.y;
            node.targetZ = node.position.z;
        }
        // Wall one block past the nose.
        world.addCollisionBox(body.front + 0.05, 0.0, -3.0,
                body.front + 0.65, 3.2, 3.0);
        world.damageUpdateEnabled = true;
        world.crashGateArmed = true;

        double[] out = new double[3];
        int blocked = 0;
        int dented = 0;
        for (SoftNode node : world.nodes) {
            if (node.anchored) {
                continue;
            }
            // 1.4 blocks in one tick is 28 m/s: a real 100 km/h wall frame.
            world.sweepRigidFollow(node, 1.4, 0.0, 0.0, out);
            node.position.x += out[0];
            node.position.y += out[1];
            node.position.z += out[2];
            node.previous.x = node.position.x;
            node.previous.y = node.position.y;
            node.previous.z = node.position.z;
            if (Math.abs(out[0]) + Math.abs(out[1]) + Math.abs(out[2]) < 1.0e-9) {
                blocked++;
            }
            if (node.wallDented) {
                dented++;
            }
        }

        int substeps = Math.max(48, Math.min(60, world.recommendedSubsteps(0.05)));
        world.step(0.05, substeps);

        double plastic = 0.0;
        double frontPlastic = 0.0;
        for (SoftNode node : world.nodes) {
            double p = Math.sqrt(node.plasticX * node.plasticX
                    + node.plasticY * node.plasticY
                    + node.plasticZ * node.plasticZ);
            plastic = Math.max(plastic, p);
            if ("front".equals(node.group0)) {
                frontPlastic = Math.max(frontPlastic, p);
            }
        }
        int shortened = 0;
        for (SoftBeam beam : world.beams) {
            if (beam.originalRestLength - beam.restLength > 0.004) {
                shortened++;
            }
        }
        double limit = 0.0;
        double work = 0.0;
        int infinite = 0;
        for (SoftBeam beam : world.beams) {
            if (!Double.isFinite(beam.plasticWorkLimit)) {
                infinite++;
            } else {
                limit += beam.plasticWorkLimit;
            }
            work += beam.plasticWork;
        }
        System.out.println("SWEEP blocked=" + blocked + " dented=" + dented
                + " plastic=" + String.format(java.util.Locale.ROOT, "%.4f", plastic)
                + " frontPlastic=" + String.format(java.util.Locale.ROOT, "%.4f", frontPlastic)
                + " shortened=" + shortened
                + " work=" + String.format(java.util.Locale.ROOT, "%.1f", work)
                + " limitSum=" + String.format(java.util.Locale.ROOT, "%.1f", limit)
                + " infiniteLimits=" + infinite);
        // Reproduce BamngRenderState.update's active() verdict from the same
        // nodes, because the render layer is where the crash went missing.
        double maxSq = 0.0;
        double bodyPlastic = 0.0;
        int moved = 0;
        for (SoftNode node : world.nodes) {
            double ddx = node.position.x - node.targetX;
            double ddy = node.position.y - node.targetY;
            double ddz = node.position.z - node.targetZ;
            double sq = ddx * ddx + ddy * ddy + ddz * ddz;
            maxSq = Math.max(maxSq, sq);
            if (sq > 1.0e-9) {
                moved++;
            }
            boolean inFront = "front".equals(node.group0);
            boolean inTail = "tailgate".equals(node.group0);
            if (!inFront && !inTail) {
                bodyPlastic += node.plasticX * node.plasticX
                        + node.plasticY * node.plasticY
                        + node.plasticZ * node.plasticZ;
            }
        }
        double bodyDepth = bodyPlastic > 0.0004
                ? Math.min(1.0, Math.sqrt(bodyPlastic)) : 0.0;
        System.out.println("SKIN movedNodes=" + moved
                + " maxSq=" + String.format(java.util.Locale.ROOT, "%.6f", maxSq)
                + " bodyDepth=" + String.format(java.util.Locale.ROOT, "%.4f", bodyDepth)
                + " active=" + (maxSq > 0.000025 || bodyDepth > 0.004));
    }
}
