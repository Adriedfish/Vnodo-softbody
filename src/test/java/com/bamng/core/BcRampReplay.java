package com.bamng.core;
import com.antaurora.vettura.road.RoadShape;
import com.antaurora.vettura.vehicle.physics.VehicleSpec;
import com.antaurora.vettura.vehicle.physics.VehiclePhysics;
import com.bamng.client.BcInGame;
import org.joml.Quaternionf;

/** Rolling transition from a straight level approach into a curved road. */
public final class BcRampReplay {
    public static void main(String[] args) {
        run(-16,55);
        run(2,24);
    }
    static void run(int grade,int goal) {
        var snap=new VoxelSnapshot();
        int h=0;
        for(int x=-6;x<goal+10;x++){
            int rise=Integer.signum(grade)*Math.min(Math.abs(grade),Math.max(0,(x-3)/2));
            int by=Math.floorDiv(Math.min(h,h+rise)-1,16);
            int low=h-16*by,high=low+rise;
            // The fixture uses sixteenths. Vettura 1.2.9 encodes one block as 256.
            low=low*RoadShape.ONE/16;
            high=high*RoadShape.ONE/16;
            var shape=new RoadShape(new int[]{low,high,high,low},new float[0]);
            for(int z=-6;z<=6;z++) snap.cacheRoad(x,by,z,new RoadShape[]{shape},false);
            h+=rise;
        }
        var spec=VehicleSpec.T15;
        var k=BcVehicleFactory.build(spec);
        var v=new BcVehicle(k);
        var q=new Quaternionf().rotationY((float)(-Math.PI/2));
        var prev=new Quaternionf(q);
        var shell=new BcShell(BcRegression.spawn(q));
        var physics=new VehiclePhysics(spec);
        BcInGame.placeTruss(k,q,0,0,0,spec.comX,spec.comY,spec.comZ);
        double x=0,y=0,z=0,lag=0;
        for(int t=0;t<220 && x<goal;t++){
            shell.simulation.tick(v,physics,snap,grade>0?5500:(x<7?3500:0),0,x,y,z,q,prev);
            var p=VetturaBridge.origin(physics);
            x=p.x; y=p.y; z=p.z;
            lag=Math.max(lag,shell.maxLag);
            if(t%25==0) System.out.printf("t=%d xyz=%.2f %.2f %.2f v=%.2f pitch=%.2f lag=%.2f broken=%d%n",
                    t,x,y,z,v.speedForward,v.pitch,shell.maxLag,shell.world.damage.brokenBeamCount());
        }
        System.out.printf("CHECK ramp=%d x=%.2f y=%.2f z=%.2f speed=%.2f lag=%.3f broken=%d%n",
                grade,x,y,z,v.speedForward,lag,shell.world.damage.brokenBeamCount());
        if (!k.finite() || x<goal || Math.abs(z)>1.5 || shell.world.damage.brokenBeamCount()!=0
                || v.upY<0.45 || !shell.kernel.finite()) throw new AssertionError("ramp "+grade);
    }
}
