package com.bamng.core;

import com.antaurora.vettura.vehicle.physics.VehicleSpec;
import com.bamng.client.BcInGame;
import org.joml.Quaternionf;
import java.util.Locale;

/** Long straight at two headings. Distinguish hub steering, slip and pose errors. */
public final class BcRoadCheck {
    public static void main(String[] args) {
        for (double yaw : new double[]{59.5, -29.2}) run(yaw);
        run(-64.3);
    }

    private static void run(double yaw) {
        VehicleSpec spec = VehicleSpec.T15;
        BcKernel k = BcVehicleFactory.build(spec);
        BcVehicle v = new BcVehicle(k);
        BcInGame.placeTruss(k, new Quaternionf().rotationY((float)Math.toRadians(180-yaw)),
                12.72,-60,2.89,spec.comX,spec.comY,spec.comZ);
        v.computePose();
        double x=v.fwdX,z=v.fwdZ;
        VoxelSnapshot snap = new VoxelSnapshot();
        double steer=0;
        for (int t=0;t<260;t++) {
            snap.clear();
            int cx=(int)Math.floor(v.comX),cz=(int)Math.floor(v.comZ);
            snap.build(cx-4,-63,cz-4,cx+4,-57,cz+4,(i,j,l,b)->j < -60 ? 1 : 0);
            steer=BcInGame.steer(v,spec,steer,t>=150 && yaw< -60 ? -1:0);
            BcInGame.advance(k,snap,t>=20 ? 3000 : 0,0);
            v.computePose();
            if (!k.finite() || (t>=80 && (v.speedForward<2 || (yaw > -60 && v.vx*x+v.vz*z<3))))
                throw new AssertionError("lost drive at " + t + " yaw=" + yaw);
            for (int w=2;w<4;w++) {
                int a=12+w*34+32, b=a+1;
                if ((k.px[b]-k.px[a])*v.rightX+(k.pz[b]-k.pz[a])*v.rightZ <= 0)
                    throw new AssertionError("rear axle flipped at " + t);
            }
            if (t%20==0 || t==259 || yaw < -60 && t>=150 && t<180 && t%2==0) {
                System.out.printf(Locale.ROOT,"roll=%.2f steer=%.2f ",v.roll,steer);
                System.out.printf(Locale.ROOT,"t=%d v=%.2f fixed=%.2f heading=%.2f y=%.2f",
                        t,v.speedForward,v.vx*x+v.vz*z,x*v.fwdX+z*v.fwdZ,v.comY);
                for(int w=0;w<4;w++){
                    int a=12+w*34+32,b=a+1;
                    double dx=k.px[b]-k.px[a],dz=k.pz[b]-k.pz[a];
                    double hubYaw=Math.atan2(dx*v.fwdX+dz*v.fwdZ,dx*v.rightX+dz*v.rightZ);
                    System.out.printf(Locale.ROOT," w%d:%+.0fdeg/%.2f", w,Math.toDegrees(hubYaw),
                            -BcInGame.wheelOmega(k,w)*spec.radius);
                    System.out.printf(Locale.ROOT,"@%.2f",(k.py[a]+k.py[b])*0.5+60);
                }
                System.out.println();
            }
        }
        System.out.printf(Locale.ROOT,"CHECK yaw=%.1f end=%.2f%n",yaw,v.speedForward);
    }
}
