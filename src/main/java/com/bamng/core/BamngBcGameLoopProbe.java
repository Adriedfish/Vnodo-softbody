package com.bamng.core;

import com.antaurora.vettura.vehicle.VehicleLayout;
import com.antaurora.vettura.vehicle.physics.VehiclePhysics;
import com.antaurora.vettura.vehicle.physics.VehicleSpec;
import com.bamng.client.BcInGame;
import org.joml.Quaternionf;
import org.joml.Vector3d;
import org.joml.Vector3f;

import java.util.Locale;

/**
 * Headless replay of the in-game bc tick in the same order and with the same
 * math as BamngVetturaPhysicsClient.SoftRuntime.tick():
 *
 *   init       : SoftRuntime.init()  (yaw rest pose, roadWheel baseY rule)
 *   bc.step    : BcInGame.step       (snapshot, front steer, rear tangential drive,
 *                                      BcKernel.step, computePose, writeBackSoft, wheel spin)
 *   own.place  : VetturaBridge.origin(physics) + physics.yaw()  (truck.place())
 *   targets    : T15Linkage.updateWheelLocals + updateTargets
 *                (poseDelta, plastic rotation, rigid follow)
 *   bc.shell   : BcShell.step(0.05, 80, snap) with the shift of this tick
 *
 * This is the "simulate the real game" harness: every scenario runs 240+
 * ticks and reports broken beams / broken groups / anchored count / shell lag
 * / speed / yaw, so wheel-drop, drive and steer can be judged without launching
 * Minecraft.
 */
public final class BamngBcGameLoopProbe {
    private static final double DT = 0.05;
    private static final double GROUND = -60.0;

    public static void main(String[] args) {
        run("A spawn yaw -64.3: idle 20t, drive, steer at t=150, drive", -64.3, 20, 150);
        run("B spawn yaw 59.5: idle 20t, drive", 59.5, 20, -1);
        run("C spawn yaw 150: idle only", 150.0, -1, -1);
        run("D spawn yaw -29.2: drive from tick 0", -29.2, 0, -1);
    }

    /** driveFrom < 0 = never drive; steerAt < 0 = never steer (left key). */
    private static void run(String name, double yawDeg, int driveFrom, int steerAt) {
        VehicleSpec spec = VehicleSpec.T15;
        double truckX = 12.72, truckY = GROUND, truckZ = 2.89;

        VehicleBody body = VehicleBody.create(VehicleLayout.T15, spec, 0.82);
        SoftBodyWorld world = body.world;
        world.damageUpdateEnabled = false;
        Quaternionf spawnOrient = new Quaternionf().rotationY((float) Math.toRadians(180.0 - yawDeg));

        // SoftRuntime.init(): position / local / target from the rest pose
        for (SoftNode node : world.nodes) {
            double bodyX = node.rest.z;
            double bodyY = node.roadWheel() ? node.rest.y : node.rest.y - body.baseY;
            double bodyZ = -node.rest.x;
            Vector3f r = spawnOrient.transform(new Vector3f((float) bodyX, (float) bodyY, (float) bodyZ));
            node.position.set(truckX + r.x, truckY + r.y, truckZ + r.z);
            node.previous.set(node.position);
            node.localX = r.x; node.localY = r.y; node.localZ = r.z;
            node.targetX = truckX + r.x; node.targetY = truckY + r.y; node.targetZ = truckZ + r.z;
        }

        // OwnPhysics.create -> BcInGame.create
        BcKernel k = BcVehicleFactory.build(spec);
        BcVehicle v = new BcVehicle(k);
        BcInGame.placeTruss(k, spawnOrient, truckX, truckY, truckZ, spec.comX, spec.comY, spec.comZ);
        v.computePose();
        VehiclePhysics physics = new VehiclePhysics(spec);
        VetturaBridge.writeBackSoft(v, physics);
        for (int w = 0; w < 4; w++) physics.spinRate[w] = (float) -BcInGame.wheelOmega(k, w);

        BcShell shell = new BcShell(body);
        VoxelSnapshot trussSnap = new VoxelSnapshot();
        Quaternionf lastPlasticOrient = new Quaternionf(spawnOrient);
        double lastTX = truckX, lastTY = truckY, lastTZ = truckZ;
        double steerNow = 0.0;
        double maxLag = 0.0, maxVf = 0.0, yawAtSteer = 0.0;
        double yaw0 = v.yaw;
        int firstBreakTick = -1;
        int solves = 0;
        long nanos = 0;
        double motion = 0, peak = 0;
        java.util.Map<String,Integer> contacts = new java.util.TreeMap<>();

        for (int t = 0; t < 260; t++) {
            double steerInput = (steerAt >= 0 && t >= steerAt) ? 1.0 : 0.0;   // left key = +1
            double driveForce = (driveFrom >= 0 && t >= driveFrom) ? 3000.0 : 0.0;

            // ---- bc.step: BcInGame.step equivalent
            int cx = (int) Math.floor(v.comX), cy = (int) Math.floor(v.comY), cz = (int) Math.floor(v.comZ);
            buildSnap(trussSnap, cx, cy, cz);

            steerNow = BcInGame.steer(v, spec, steerNow, -steerInput);
            physics.steer = steerNow;

            BcInGame.advance(k, trussSnap, driveForce, 0);
            v.computePose();
            VetturaBridge.writeBackSoft(v, physics);
            for (int w = 0; w < 4; w++) physics.spinRate[w] = (float) -BcInGame.wheelOmega(k, w);

            // ---- own.place: truck.place() reads origin/yaw from the written physics
            Vector3d origin = VetturaBridge.origin(physics);
            truckX = origin.x; truckY = origin.y; truckZ = origin.z;

            // ---- targets: T15Linkage.updateWheelLocals + updateTargets
            updateWheelLocals(body, spec, spawnOrient, physics.steer);
            Quaternionf orient = new Quaternionf((float) physics.q.x, (float) physics.q.y,
                    (float) physics.q.z, (float) physics.q.w);
            long start = System.nanoTime();
            shell.carry(truckX, truckY, truckZ, orient, spawnOrient, lastPlasticOrient, trussSnap);

            // ---- bc.shell
            shell.shiftX = (float) (truckX - lastTX);
            shell.shiftY = (float) (truckY - lastTY);
            shell.shiftZ = (float) (truckZ - lastTZ);
            shell.step(DT, 80, trussSnap);
            shell.react(v, DT);
            if (t >= 20) {
                if (shell.contactPart != null) contacts.merge(shell.contactPart,1,Integer::sum);
                nanos += System.nanoTime() - start;
                motion += shell.rmsSpeed;
                peak = Math.max(peak,shell.maxSpeed);
                if (shell.solvedSubsteps > 0) solves++;
            }
            lastTX = truckX; lastTY = truckY; lastTZ = truckZ;

            maxLag = Math.max(maxLag, shell.maxLag);
            maxVf = Math.max(maxVf, v.speedForward);
            if (t == steerAt) yawAtSteer = v.yaw;
            if (firstBreakTick < 0 && countBroken(world) > 0) firstBreakTick = t;

            if (t % 20 == 0 || t == 259) {
                System.out.println(String.format(Locale.ROOT,
                        "  t=%3d com=(%.2f %.2f %.2f) v=(%.2f %.2f %.2f) fwd=(%.2f %.2f) yaw=%.3f vF=%.2f steer=%.2f lag=%.3f broken=%d anchored=%d",
                        t, v.comX, v.comY, v.comZ, v.vx, v.vy, v.vz, v.fwdX, v.fwdZ, v.yaw,
                        v.speedForward, physics.steer, shell.maxLag, countBroken(world),
                        world.anchoredCount()));
            }
        }

        int broken = countBroken(world);
        boolean wheelGroup = false;
        for (String g : world.damage.brokenGroups()) {
            if (g.startsWith("wheel")) wheelGroup = true;
        }
        System.out.printf(Locale.ROOT,"TIMING solves=%d/240 shellMeanMs=%.3f rms=%.4f peak=%.3f%n",
                solves,nanos/240e6,motion/240,peak);
        System.out.println("CHECK contacts=" + contacts);
        double steerDelta = steerAt < 0 ? 0 : Math.abs(Math.IEEEremainder(v.yaw - yawAtSteer, 2*Math.PI));
        boolean pass = broken == 0 && !wheelGroup && world.anchoredCount() == 556
                && world.damage.brokenGroups().isEmpty() && Double.isFinite(v.comX + v.comY + v.comZ)
                && (driveFrom < 0 || v.speedForward > 2.0)
                && (steerAt < 0 || steerDelta > 0.15);
        System.out.println(String.format(Locale.ROOT,
                "RESULT %s | %s | broken=%d firstBreakTick=%d groups=%s anchored=%d maxVf=%.2f steerDelta=%.3f maxLag=%.3f yaw0=%.3f yawEnd=%.3f",
                pass ? "OK" : "FAIL", name, broken, firstBreakTick, world.damage.brokenGroups(),
                world.anchoredCount(), maxVf, steerDelta, maxLag, yaw0, v.yaw));
    }

    private static int countBroken(SoftBodyWorld world) {
        int n = 0;
        for (SoftBeam b : world.beams) if (b.broken) n++;
        return n;
    }

    private static void buildSnap(VoxelSnapshot snap, int cx, int cy, int cz) {
        snap.clear();
        snap.build(cx - 4, cy - 3, cz - 4, cx + 4, cy + 3, cz + 4,
                (x, y, z, boxes) -> y < (int) GROUND ? VoxelSnapshot.FULL : 0);
    }

    /** Same math as T15Linkage.updateWheelLocals (travel 0 in bc mode, steer = physics.steer). */
    private static void updateWheelLocals(VehicleBody body, VehicleSpec spec, Quaternionf spawnOrient,
                                          double physicsSteer) {
        for (SoftTire tire : body.tires) {
            int wheel = tire.wheelIndex;
            double hubForward = -spec.hubZ[wheel];
            double hubLateral = spec.hubX[wheel];
            double hubUp = spec.hubY;
            double steer = spec.steered[wheel] ? physicsSteer : 0.0;
            double cos = Math.cos(steer), sin = Math.sin(steer);
            int[] ids = new int[tire.ring.length + 2];
            System.arraycopy(tire.ring, 0, ids, 0, tire.ring.length);
            ids[tire.ring.length] = tire.hubA;
            ids[tire.ring.length + 1] = tire.hubB;
            for (int idx : ids) {
                SoftNode node = body.world.nodes.get(idx);
                double df = node.rest.x - tire.centerForward;
                double dr = node.rest.z - tire.centerLateral;
                double du = node.rest.y - tire.centerUp;
                double sf = df * cos + dr * sin;
                double sr = -df * sin + dr * cos;
                double forward = hubForward + sf;
                double lateral = hubLateral + sr;
                double up = hubUp + du;
                Vector3f out = new Vector3f((float) lateral, (float) up, (float) (-forward));
                spawnOrient.transform(out);
                node.localX = out.x; node.localY = out.y; node.localZ = out.z;
            }
        }
    }

}
