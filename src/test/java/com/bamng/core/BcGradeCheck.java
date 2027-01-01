package com.bamng.core;

import com.antaurora.vettura.road.RoadShape;
import com.antaurora.vettura.vehicle.physics.VehicleSpec;
import com.bamng.client.BcInGame;

public final class BcGradeCheck {
    public static void main(String[] args) {
        run(-8,3,0);
        run(2,7,5000);
        run(-16,8,0);
    }

    static void run(int rise,double speed,double drive) {
        double grade=rise/16.0, c=1/Math.sqrt(1+grade*grade), s=c*grade;
        var k=BcVehicleFactory.build(VehicleSpec.T15);
        var v=new BcVehicle(k);
        var snap=new VoxelSnapshot();
        for(int x=-6;x<60;x++){
            int by=Math.floorDiv(Math.min(rise*x,rise*(x+1))-1,16);
            int low=rise*x-16*by,high=low+rise;
            // The fixture uses sixteenths. Vettura 1.2.9 encodes one block as 256.
            low=low*RoadShape.ONE/16;
            high=high*RoadShape.ONE/16;
            RoadShape shape=new RoadShape(new int[]{low,high,high,low},new float[0]);
            for(int z=-6;z<=6;z++) snap.cacheRoad(x,by,z,new RoadShape[]{shape},false);
        }
        for(int i=0;i<k.n;i++){
            double x=k.px[i], y=k.py[i];
            double vx=speed,vy=0;
            if(i>=12 && (i-12)%34<32){
                int hub=12+(i-12)/34*34+32;
                vx+=speed*(y-k.py[hub])/VehicleSpec.T15.radius;
                vy-=speed*(x-k.px[hub])/VehicleSpec.T15.radius;
            }
            k.px[i]=(float)(x*c-y*s); k.py[i]=(float)(x*s+y*c);
            k.vx[i]=(float)(vx*c-vy*s); k.vy[i]=(float)(vx*s+vy*c);
        }
        double min=100, max=0;
        for(int t=0;t<45;t++){
            BcInGame.advance(k,snap,drive,0);
            v.computePose();
            min=Math.min(min,v.speedForward);
            max=Math.max(max,Math.abs(v.comY*c-v.comX*s-0.74));
        }
        System.out.printf("CHECK grade=%.3f x=%.2f z=%.3f min=%.2f end=%.2f heightError=%.3f contacts=%d%n",
                grade,v.comX,v.comZ,min,v.speedForward,max,k.roadHits);
        if(!k.finite() || min<speed*0.7 || max>0.16 || Math.abs(v.comZ)>0.5 || k.roadHits==0)
            throw new AssertionError("grade "+grade);
    }
}
