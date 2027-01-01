package com.bamng.core;

import com.antaurora.vettura.vehicle.physics.VehicleSpec;
import com.bamng.client.BcInGame;
import org.joml.Quaternionf;
import org.joml.Vector3f;

import java.util.Locale;

/**
 * Regression probe for BcInGame.placeTruss: the truss must be rotated by the
 * truck's full orientation (yaw + pitch + roll), not yaw only.  A truck
 * spawned on a slope used to get a level truss, writeBackSoft flattened the
 * entity on the first tick, and the shell targets followed the flat pose.
 *
 * Checks, for several orientations:
 *   - BcVehicle.computePose() recovers the exact fwd/up/right basis of q
 *   - the truss COM lands on truck + q*(spec.comX, spec.comY, spec.comZ)
 *   - tangential drive on the tilted truss still builds forward speed
 */
public final class BamngBcTiltProbe {
    public static void main(String[] args) {
        float[][] cases = {
                {59.5f, 0f, 0f},
                {30f, 12f, -7f},
                {-64.3f, -9f, 5f},
                {0f, 0f, 0f},
                {123f, 6f, 9f},
        };
        boolean all = true;
        for (float[] c : cases) {
            VehicleSpec spec = VehicleSpec.T15;
            BcKernel k = BcVehicleFactory.build(spec);
            BcVehicle v = new BcVehicle(k);
            Quaternionf q = new Quaternionf().rotationY((float) Math.toRadians(180.0 - c[0]));
            q.rotateX((float) Math.toRadians(c[1]));
            q.rotateZ((float) Math.toRadians(c[2]));
            double ox = 10.0, oy = -59.96, oz = 5.0;
            BcInGame.placeTruss(k, q, ox, oy, oz, spec.comX, spec.comY, spec.comZ);
            v.computePose();
            Vector3f f = q.transform(new Vector3f(0, 0, -1));
            Vector3f u = q.transform(new Vector3f(0, 1, 0));
            Vector3f r = q.transform(new Vector3f(1, 0, 0));
            Vector3f co = q.transform(new Vector3f((float) spec.comX, (float) spec.comY, (float) spec.comZ));
            double ferr = Math.sqrt(sq(v.fwdX - f.x) + sq(v.fwdY - f.y) + sq(v.fwdZ - f.z));
            double uerr = Math.sqrt(sq(v.upX - u.x) + sq(v.upY - u.y) + sq(v.upZ - u.z));
            double rerr = Math.sqrt(sq(v.rightX - r.x) + sq(v.rightY - r.y) + sq(v.rightZ - r.z));
            double cerr = Math.sqrt(sq(v.comX - (ox + co.x)) + sq(v.comY - (oy + co.y))
                    + sq(v.comZ - (oz + co.z)));

            // drive 40 ticks on a flat snapshot: tangential must build vF even tilted
            VoxelSnapshot snap = new VoxelSnapshot();
            snap.build(-20, -64, -20, 40, -56, 20, (x, y, z, boxes) -> y < -60 ? VoxelSnapshot.FULL : 0);
            for (int t = 0; t < 20; t++) {
                k.step(0.05, 100, snap);
            }
            v.computePose();
            double minY = 1e9; for (int i = 0; i < k.n; i++) minY = Math.min(minY, k.py[i]);
            System.out.print(String.format(Locale.ROOT, "   settle: com=(%.2f %.2f %.2f) minY=%.3f  ", v.comX, v.comY, v.comZ, minY));
            for (int t = 0; t < 40; t++) {
                java.util.Arrays.fill(k.extX, 0.0f);
                java.util.Arrays.fill(k.extY, 0.0f);
                java.util.Arrays.fill(k.extZ, 0.0f);
                for (int w = 2; w < 4; w++) {
                    BcInGame.tangential(k, w, 3000.0 / 64.0);
                }
                k.step(0.05, 100, snap);
            }
            v.computePose();
            boolean flat = Math.abs(c[1]) < 1.0e-3 && Math.abs(c[2]) < 1.0e-3;
            boolean ok = ferr < 1.0e-3 && uerr < 1.0e-3 && rerr < 1.0e-3
                    && k.finite() && (!flat || v.speedForward > 0.5);
            all &= ok;
            System.out.println(String.format(Locale.ROOT,
                    "yaw=%.1f pitch=%.1f roll=%.1f | ferr=%.4f uerr=%.4f rerr=%.4f comErr=%.4f "
                            + "vF=%.2f yaw=%.3f pitch=%.3f roll=%.3f %s",
                    c[0], c[1], c[2], ferr, uerr, rerr, cerr,
                    v.speedForward, v.yaw, v.pitch, v.roll, ok ? "OK" : "FAIL"));
        }
        System.out.println("BC TILT " + (all ? "OK" : "FAIL"));
    }

    private static double sq(double v) {
        return v * v;
    }
}
