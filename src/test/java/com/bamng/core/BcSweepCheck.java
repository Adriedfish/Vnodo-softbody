package com.bamng.core;

import com.antaurora.vettura.vehicle.physics.VehiclePhysics;
import com.antaurora.vettura.vehicle.physics.VehicleSpec;
import com.bamng.client.BcInGame;
import org.joml.Quaternionf;

public final class BcSweepCheck {
    public static void main(String[] args) {
        int failures=0;
        for(int axis=0;axis<3;axis++) for(int sign:new int[]{-1,1})
            for(int cell:new int[]{-7,0,5}) for(boolean thin:new boolean[]{true,false})
                for(boolean oblique:new boolean[]{false,true})
                    if(!cross(axis,sign,cell,thin,oblique)) failures++;
        System.out.println("Sweep crossings missed="+failures+"/72");
        launch();
        if(failures!=0) throw new AssertionError("Tunnelling");
    }

    static boolean cross(int axis,int sign,int cell,boolean thin,boolean oblique) {
        var snap=new VoxelSnapshot();
        float[] box={0,0,0,1,1,1};
        if(thin) { box[axis]=.499f; box[axis+3]=.501f; }
        snap.cacheBlock(cell,cell,cell,thin?VoxelSnapshot.BOXES:VoxelSnapshot.FULL,thin?box:null);
        var k=new BcKernel(1,0);
        k.invMass[0]=k.mass[0]=1;
        float[][] from={k.prevPx,k.prevPy,k.prevPz}, to={k.px,k.py,k.pz}, velocity={k.vx,k.vy,k.vz};
        for(int j=0;j<3;j++) {
            float d=j==axis ? sign*(thin?.009f:1.2f) : oblique?.003f:0;
            from[j][0]=cell+.5f-d;
            to[j][0]=cell+.5f+d;
            velocity[j][0]=2*d/.0005f;
        }
        k.solveEnvironment(snap,.0005f);
        return !snap.isSolid(k.px[0],k.py[0],k.pz[0]) && velocity[axis][0]==0
                && sign*(to[axis][0]-cell-.5)<0;
    }

    static void launch() {
        var spec=VehicleSpec.T15;
        var v=new BcVehicle(BcVehicleFactory.build(spec));
        var physics=new VehiclePhysics(spec);
        var q=new Quaternionf().rotationY((float)(-Math.PI/2));
        var prev=new Quaternionf(q);
        var shell=new BcShell(BcRegression.spawn(q));
        var snap=new VoxelSnapshot();
        snap.build(-6,-3,-6,12,3,6,(x,y,z,b)->y<0?1:0);
        BcInGame.placeVehicle(v,q,0,0,0,spec.comX,spec.comY,spec.comZ);
        var origin=new org.joml.Vector3d();
        boolean endurance=Boolean.getBoolean("vnodo.test.endurance");
        int start=endurance?36000:1400;
        double boxX=0,boxZ=0,boxError=0;
        double peak=0,parkedTravel=0,originError=0;
        double[] baseline=new double[4];
        var launch=new BcInGame.Launch();
        for(double force:new double[]{2397,5217,6880,6591,6574,6573}) {
            double applied=launch.apply(force,0,0,true);
            if (applied>peak+1200 || applied>force) throw new AssertionError("Launch force spike");
            peak=applied;
        }
        if(peak!=6573 || launch.apply(0,0,1,false)!=0) throw new AssertionError("Brake/release");
        peak=0;
        for(int tick=0;tick<start+30;tick++) {
            double drift=endurance?(tick%360)/359.0:tick/1395.0;
            if(tick>=start-4) drift=0;
            shell.simulation.tick(v,physics,snap,tick>=start?3000:0,0,
                origin.x-.59*drift,origin.y,origin.z+3.79*drift,q,prev);
            physics.origin(origin);
            BcInGame.writeWheels(v,physics,snap);
            if(tick==25) System.arraycopy(physics.travel,0,baseline,0,4);
            if(tick>=25 && tick<start && tick%10==5) {
                var out=new java.util.ArrayList<net.minecraft.world.phys.AABB>();
                var box=new com.antaurora.vettura.vehicle.VehicleLayout.Box(-2,2,-1,1,0,1);
                BcTiltBoxes.append(box,new Quaternionf(physics.q),origin.x,origin.y,origin.z,out);
                if(tick==25) {boxX=out.get(0).minX; boxZ=out.get(0).minZ;}
                boxError=Math.max(boxError,Math.hypot(out.get(0).minX-boxX,out.get(0).minZ-boxZ));
            }
            if(tick>25 && tick<start) {
                originError=Math.max(originError,Math.hypot(origin.x,origin.z));
                for(int w=0;w<4;w++) {
                    parkedTravel=Math.max(parkedTravel,Math.abs(physics.travel[w]-baseline[w]));
                    if(!physics.contact[w] || Math.abs(physics.spinRate[w])>1e-4)
                        throw new AssertionError("Unsettled wheel "+w+" tick="+tick);
                }
            }
            if(tick>=start-4 && tick<start) peak=Math.max(peak,shell.maxSpeed);
        }
        System.out.println("Parked wheel variation="+parkedTravel+" origin error="+originError);
        if(!(parkedTravel<1e-5 && originError<0.01)) throw new AssertionError("Parked drift");
        System.out.println("Parked ticks="+start+" max XZ box drift="+boxError);
        if(!(boxError<1e-5)) throw new AssertionError("Box drift");
        int broken=shell.world.damage.brokenBeamCount();
        System.out.println("Seat correction peak="+peak+" launch speed="+v.speedForward+" broken="+broken);
        if(!shell.kernel.finite() || peak>1 || broken!=0 || !(v.speedForward>1))
            throw new AssertionError("Launch damage");
    }
}
