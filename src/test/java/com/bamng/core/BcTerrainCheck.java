package com.bamng.core;

import com.antaurora.vettura.road.RoadShape;
import com.antaurora.vettura.vehicle.physics.VehiclePhysics;
import com.antaurora.vettura.vehicle.physics.VehicleSpec;
import com.bamng.client.BcInGame;
import org.joml.Quaternionf;
import org.joml.Vector3d;
import java.util.*;

public final class BcTerrainCheck {
    static int failures;
    public static void main(String[] args) {
        Locale.setDefault(Locale.ROOT);
        checkWallAfterSeam();
        for(int speed:new int[]{50,72}) {
            run("flat",speed,0,1);
            run("path",speed,0,1);
            run("strip",speed,0,-1);
            run("farm",speed,0,1);
            run("up",speed,2,1);
            run("down",speed,-2,-1);
            run("up-path",speed,2,-1);
            run("down-path",speed,-2,1);
        }
        if(failures!=0) throw new AssertionError("terrain failures="+failures);
    }

    static void checkWallAfterSeam() {
        var snap=new VoxelSnapshot();
        var hit=new VoxelSnapshot.Hit();
        snap.cacheBlock(0,-1,0,VoxelSnapshot.BOXES,new float[]{0,0,0,1,.9375f,1});
        snap.cacheBlock(1,-1,0,VoxelSnapshot.FULL,null);
        snap.cacheBlock(2,0,0,VoxelSnapshot.BOXES,new float[]{0,0,0,.03125f,1,1});
        if(snap.isSolid(.5,-.0625,.5) || snap.topAt(.5,-.07,.5)!=-.0625 ||
            !snap.sweep(.5,-.03,.5,2,0,0,hit) || !snap.groundSeam(hit,.5,-.03,.5,2,0,0))
            throw new AssertionError("Incorrect path surface");
        if(!snap.sweep(.5,.0001,.5,2,0,0,hit) || hit.axis!=1 || hit.fraction!=.75
                || snap.groundSeam(hit,.5,.0001,.5,2,0,0))
            throw new AssertionError("Missed thin wall behind path");
        snap.cacheBlock(1,0,0,VoxelSnapshot.FULL,null);
        if(!snap.sweep(.5,-.03,.5,2,0,0,hit) || snap.groundSeam(hit,.5,-.03,.5,2,0,0))
            throw new AssertionError("Stacked wall mistaken for a lip");
        System.out.println("PASS seam with thin and stacked walls");
    }

    static void run(String name,int kmh,int rise,int dir) {
        int floor=-60;
        var spec=VehicleSpec.T15;
        var v=new BcVehicle(BcVehicleFactory.build(spec));
        var k=v.kernel;
        var physics=new VehiclePhysics(spec);
        var q=new Quaternionf().rotationY((float)(-dir*Math.PI/2));
        var prev=new Quaternionf(q);
        var shell=new BcShell(BcRegression.spawn(q));
        var snap=new VoxelSnapshot();
        BcInGame.placeVehicle(v,q,0,floor,0,spec.comX,spec.comY,spec.comZ);
        for(var n:shell.world.nodes) {
            n.position.y+=floor; n.targetY+=floor; n.previous.set(n.position);
        }
        double speed=kmh/3.6;
        Arrays.fill(k.vx,(float)(dir*speed));
        for(int i=12;i<k.n;i+=34) for(int j=i;j<i+32;j++) {
            k.vx[j]+=dir*speed*(k.py[j]-k.py[i+32])/spec.radius;
            k.vy[j]-=dir*speed*(k.px[j]-k.px[i+32])/spec.radius;
        }
        for(int x=-10;x<=60;x++) for(int z=-6;z<=6;z++) {
            int bx=dir==1?x:-x-1;
            int low=Math.max(0,Math.min(16,x-6))*rise;
            int high=Math.max(0,Math.min(16,x-5))*rise;
            if(low!=high) {
                int base=Math.floorDiv(Math.min(low,high)-1,16);
                int a=((dir==1?low:high)-16*base)*16,b=((dir==1?high:low)-16*base)*16;
                snap.cacheRoad(bx,floor+base,z,new RoadShape[]{new RoadShape(new int[]{a,b,b,a},new float[0])},false);
            } else {
                boolean dip=x>=6 && x<18 && (name.equals("path") || name.equals("strip") && x%2==0 || name.equals("farm") && z>=0);
                if (name.endsWith("-path")) dip=(x>=1 && x<6) || (x>=22 && x<27);
                snap.cacheBlock(bx,floor+low/16-1,z,dip?VoxelSnapshot.BOXES:VoxelSnapshot.FULL,
                        dip?new float[]{0,0,0,1,15/16f,1}:null);
            }
        }
        var origin=new Vector3d(0,floor,0);
        double max=0,lowSpeed=speed,peak=0;
        int refined=0;
        long[] times=new long[85]; int count=0;
        while(count<times.length && dir*origin.x<31) {
            long start=System.nanoTime();
            shell.simulation.tick(v,physics,snap,0,0,origin.x,origin.y,origin.z,q,prev);
            times[count++]=System.nanoTime()-start;
            physics.origin(origin);
            double ground=floor+rise*Math.max(0,Math.min(16,dir*origin.x-6))/16;
            max=Math.max(max,origin.y-ground); peak=Math.max(peak,Math.abs(v.vy));
            lowSpeed=Math.min(lowSpeed,v.speedForward);
            if(shell.simulation.slices>1)refined++;
        }
        Arrays.sort(times,0,count);
        int broken=shell.world.damage.brokenBeamCount();
        boolean ok=k.finite() && shell.kernel.finite() && dir*origin.x>=31 && v.upY>.90 && broken==0 && max<.35 && lowSpeed>speed*.6 && Math.abs(origin.z)<1;
        System.out.printf("%s %s %d x=%.1f rise=%.3f vy=%.2f minV=%.2f broken=%d refined=%d p95=%.1fms max=%.1fms%n",ok?"PASS":"FAIL",name,kmh,dir*origin.x,max,peak,lowSpeed,broken,refined,times[(int)(count*.95)]/1e6,times[count-1]/1e6);
        if(!ok)failures++;
    }
}
