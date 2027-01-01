package com.bamng.core;

import com.antaurora.vettura.vehicle.VehicleLayout;
import com.antaurora.vettura.vehicle.physics.VehicleSpec;
import org.joml.Quaternionf;
import org.joml.Vector3f;

/** Standalone regression checks, run on the official-mapped headless classpath. */
public final class BcRegression {
    private static void check(boolean condition, String message) {
        if (!condition) throw new AssertionError(message);
    }

    static VehicleBody spawn(Quaternionf pose) {
        VehicleBody b = VehicleBody.create(VehicleLayout.T15, VehicleSpec.T15, 0.82);
        Vector3f p = new Vector3f();
        for (SoftNode n : b.world.nodes) {
            pose.transform(p.set(n.rest.z, n.rest.y - (n.roadWheel() ? 0 : b.baseY), -n.rest.x));
            n.localX = n.targetX = p.x;
            n.localY = n.targetY = p.y;
            n.localZ = n.targetZ = p.z;
        }
        b.world.reset();
        return b;
    }

    public static void main(String[] args) {
        // Same low ledge in both horizontal directions below world Y=0.
        for (int axis : new int[]{1,3}) {
            VoxelSnapshot terrain = new VoxelSnapshot();
            terrain.cacheBlock(axis == 1 ? 1:0,-60,axis == 3 ? 1:0,VoxelSnapshot.BOXES,
                    new float[]{0,0,0,1,0.25f,1});
            BcKernel node = new BcKernel(1,0);
            node.entityY = -60;
            node.mass[0] = node.invMass[0] = 1;
            node.py[0] = 0.12f;
            node.px[0] = node.pz[0] = 0.99f;
            if (axis == 1) node.vx[0] = 2; else node.vz[0] = 2;
            node.substep(0.01f,terrain);
            check(node.py[0] > 0.25f && node.py[0] < 0.30f,"negative height ledge, axis=" + axis);
        }
        Quaternionf q = new Quaternionf().rotateY(0.7f).rotateX(0.27f).rotateZ(-0.1f);
        VehicleBody b = spawn(q);
        BcShell shell = new BcShell(b);
        VnodoCollisionField field = new VnodoCollisionField(b, VehicleLayout.T15);
        Quaternionf prev = new Quaternionf(q);
        int tethers = 0;
        for (int i=0; i<b.world.beams.size(); i++) {
            SoftBeam beam = b.world.beams.get(i);
            if (!"wheel".equals(beam.region)) continue;
            SoftNode a = b.world.nodes.get(beam.a), d = b.world.nodes.get(beam.b);
            double dx=a.targetX-d.targetX,dy=a.targetY-d.targetY,dz=a.targetZ-d.targetZ;
            check(Math.abs(Math.sqrt(dx*dx+dy*dy+dz*dz)-shell.kernel.rest[i]) < 0.00001, "spawn preload");
            tethers++;
        }
        check(tethers == 4, "missing tethers");
        SoftNode dent = b.world.nodes.get(0);
        Vector3f localDent = new Vector3f(0.04f,0.05f,-0.13f);
        Vector3f offset = q.transform(new Vector3f(localDent));
        dent.position.x += offset.x;
        dent.position.y += offset.y;
        dent.position.z += offset.z;
        Quaternionf turn = new Quaternionf().rotateZ(0.35f).rotateY(-1.6f);
        shell.carry(0,0,0,turn,q,prev,null);
        Vector3f recovered = new Quaternionf(turn).conjugate().transform(new Vector3f().set(
                dent.position.x-dent.targetX,dent.position.y-dent.targetY,dent.position.z-dent.targetZ));
        check(recovered.distance(localDent)<1e-5, "existing deformation sheared during rotation");
        dent.position.set(dent.targetX,dent.targetY,dent.targetZ);
        for (int i=0; i<360; i++) {
            Quaternionf next = new Quaternionf().rotateY((float)Math.toRadians(i)).rotateX(0.24f).rotateZ(-0.14f);
            shell.carry(i * 0.5, 0, -3, next, q, prev, null);
            field.update(next);
            check(!field.hasDeformation(), "rigid rotation changed hull at " + i);
        }
        System.out.println("CHECK 360 poses: no false hull deformation, four neutral tethers");

        SoftBeam passive = b.world.beams.stream().filter(m -> m.breakGroups.contains("tire")).findFirst().orElseThrow();
        b.world.damage.recordKernelBreak(passive);
        b.world.damage.finishKernelBreaks();
        check(b.world.damage.brokenBeamCount()==1 && b.world.damage.brokenGroups().isEmpty(), "passive cascade");
        SoftBeam tether = b.world.beams.stream().filter(m -> "wheel".equals(m.region)).findFirst().orElseThrow();
        b.world.damage.recordKernelBreak(tether);
        b.world.damage.finishKernelBreaks();
        check(b.world.damage.brokenGroups().size()==1 && b.world.damage.brokenGroups().contains(tether.breakGroups.get(0)),
                "active tether did not detach exactly one wheel");
        System.out.println("CHECK passive break stays local, active tether detaches one corner");

        VoxelSnapshot wall = new VoxelSnapshot();
        wall.build(3,-4,-5,3,5,5,(x,y,z,boxes)-> {
            boxes.add(new float[]{0,0,0,0.0625f,1,1});
            return VoxelSnapshot.BOXES;
        });
        var hit = new VoxelSnapshot.Hit();
        check(wall.sweep(4,0,0,-2,0,0,hit) && hit.axis==1 && Math.abs(hit.fraction-0.46875)<1e-6,"reverse thin wall");
        q.identity();
        prev.identity();
        b = spawn(q);
        shell = new BcShell(b);
        double step=1.5;
        double front = b.world.nodes.stream().mapToDouble(n -> n.position.x).max().orElseThrow();
        int slept = 0;
        for (int t=0; t<80; t++) {
            double x = 3 - front - 0.8 - (79-t)*step;
            shell.shiftX = (float)step;
            shell.carry(x, 0, 0, q, q, prev, wall);
            shell.step(0.05,80,wall);
            if (shell.solvedSubsteps == 0) slept++;
        }
        check(b.world.damage.brokenBeamCount()==0 && shell.kernel.finite(), "damage while cruising");
        BcVehicle v = new BcVehicle(BcVehicleFactory.build(VehicleSpec.T15));
        java.util.Arrays.fill(v.kernel.vx,30);
        v.computePose();
        shell.carry(3-front+0.7, 0, 0, q, q, prev, wall);
        check(b.world.nodes.stream().filter(n->!n.roadWheel()).allMatch(n->n.position.x<3),"wall tunneled");
        shell.step(0.05,80,wall);
        shell.react(v,0.05);
        System.out.printf("CHECK 108 km/h: slept=%d/80, wake=%d, vx=%.2f, lag=%.3f, breaks=%d%n",
                slept,shell.solvedSubsteps,v.vx,shell.maxLag,b.world.damage.brokenBeamCount());
        check(slept>0 && shell.solvedSubsteps==80 && v.vx<30 && v.vx>=0 && shell.kernel.finite(), "wall feedback");
        check(shell.maxLag>0.01 || b.world.damage.brokenBeamCount()>0, "no crush");
        System.out.println("BC REGRESSION OK");
    }
}
