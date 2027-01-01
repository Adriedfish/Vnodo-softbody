package com.bamng.core;
import com.antaurora.vettura.vehicle.physics.VehicleSpec;
import com.bamng.client.BcInGame;
import org.joml.Quaternionf;
import java.util.Arrays;

public final class BcContactCheck {
    static double energy(BcKernel k) {
        double e=0;
        for(int i=0;i<k.n;i++) {
            double x=k.vx[i],y=k.vy[i],z=k.vz[i];
            e+=.5*k.mass[i]*(x*x+y*y+z*z);
        }
        return e;
    }
    static void conservation() {
        var body=BcRegression.spawn(new org.joml.Quaternionf());
        var shell=new BcShell(body);
        var k=shell.kernel;
        var path=new BcCrushContact(body.world);
        var hit=new BcFrameContact();
        boolean[] lost=new boolean[k.n];
        lost[0]=true;
        var rng=new java.util.Random(87361);
        for(int trial=0;trial<64;trial++) {
            double angle=trial*Math.PI/32;
            hit.normalX=Math.cos(angle);hit.normalZ=Math.sin(angle);
            hit.inX=-25*hit.normalX;hit.inZ=-25*hit.normalZ;
            hit.contactX=-2*hit.normalX;hit.contactZ=-2*hit.normalZ;
            double energy=0,px=0,pz=0,yaw=0;
            for(int i=0;i<k.n;i++){
                double x=k.vx[i]=rng.nextFloat()*4-2,z=k.vz[i]=rng.nextFloat()*4-2;
                energy+=0.5*k.mass[i]*(x*x+z*z);
                yaw+=k.mass[i]*(k.pz[i]*x-k.px[i]*z);
                px+=x*k.mass[i];pz+=z*k.mass[i];
            }
            float old=k.vx[0],oz=k.vz[0];
            double budget=trial==0?0:100000;
            double work=path.transfer(k,lost,hit,budget);
            for(int i=0;i<k.n;i++){
                double x=k.vx[i],z=k.vz[i];
                energy-=0.5*k.mass[i]*(x*x+z*z);
                yaw-=k.mass[i]*(k.pz[i]*x-k.px[i]*z);
                px-=x*k.mass[i];pz-=z*k.mass[i];
            }
            if (!(Math.abs(yaw)<0.01 && Math.abs(energy+work)<0.1 && Math.hypot(px,pz)<0.01 && work<=budget+1e-6
                    && (trial==0 ? work==0 : work>0) && old==k.vx[0] && oz==k.vz[0]))
                throw new AssertionError("impact transfer trial "+trial);
        }
        System.out.println("CHECK impulse and energy, 64 directions OK");
    }

    public static void main(String[] args) {
        conservation();
        var truss=BcVehicleFactory.build(VehicleSpec.T15);
        for(int i=-10;i<=10;i++) {
            Arrays.fill(truss.vx,20f);
            Arrays.fill(truss.vz,i*3f);
            Arrays.fill(truss.vy,0f);
            double z=i*.08;
            var hit=new BcImpact(truss,2,.6,z,-1,0,0);
            double before=energy(truss);
            double normalWork=hit.stopFrame(2,.6,z,-1,0);
            var after=new BcImpact(truss,2,.6,z,-1,0,0);
            if(!(Math.abs(after.speed)<1e-4 && before-energy(truss)>=normalWork-.2))
                throw new AssertionError("frame impulse "+i);
        }
        System.out.println("CHECK 21 offset frame impulses OK");
        VoxelSnapshot ground = new VoxelSnapshot();
        ground.build(-1,-1,-1,2,-1,1,(x,y,z,b)->1);
        if (ground.sweep(0.9,-0.001,0,0.2,0,0,new VoxelSnapshot.Hit()))
            throw new AssertionError("internal ground seam");
        var shell = new BcShell(BcRegression.spawn(new Quaternionf()));
        double[] upright = new double[6], side = new double[6];
        shell.sectionBounds(0,1,upright);
        shell.carry(10,2,0,new Quaternionf().rotateZ((float)Math.PI/2),
                new Quaternionf(),new Quaternionf(),null);
        if(!shell.sectionBounds(0,1,side) || Math.abs(side[0]-(10-upright[4]))>1e-4
                || Math.abs(side[4]-(2+upright[3]))>1e-4) throw new AssertionError("rolled box");
        System.out.println("CHECK rotated section and ground seam OK");
        wall(47/3.6,1);
        wall(30,0.0625f);
        pair(10,0);
        pair(10,10);
        double left=offset(-0.8), right=offset(0.8), center=offset(0);
        System.out.printf("CHECK angular momentum left=%.2f center=%.2f right=%.2f%n",left,center,right);
        if (!(left*right<0 && Math.abs(center)<1 && Math.abs(left+right)<1))
            throw new AssertionError("angular response");
    }
    static double offset(double z) {
        var v=new BcVehicle(BcVehicleFactory.build(VehicleSpec.T15));
        var k=v.kernel;
        Arrays.fill(k.vx,12);
        var hit=new BcImpact(k,v.comX+2,v.comY,v.comZ+z,-1,0,0);
        hit.stop(Double.POSITIVE_INFINITY);
        double spin=0,energy=0;
        for (int i=0;i<k.n;i++) {
            spin+=k.mass[i]*((k.pz[i]-v.comZ)*k.vx[i]-(k.px[i]-v.comX)*k.vz[i]);
            energy+=0.5*k.mass[i]*(k.vx[i]*k.vx[i]+k.vy[i]*k.vy[i]+k.vz[i]*k.vz[i]);
        }
        if(energy>0.5*v.totalMass*144 || !k.finite()) throw new AssertionError("energy gain");
        return spin;
    }
    static void wall(double speed,float width) {
        BcKernel k=BcVehicleFactory.build(VehicleSpec.T15);
        BcVehicle v=new BcVehicle(k);
        VoxelSnapshot snap=new VoxelSnapshot();
        snap.build(-8,-2,-6,8,5,6,(x,y,z,b)->{
            if(y<0) return 1;
            if(x!=5) return 0;
            b.add(new float[]{0,0,0,width,1,1});
            return 2;
        });
        BcInGame.placeTruss(k,new Quaternionf().rotationY((float)(-Math.PI/2)),0,0,0,0,0,0);
        for(int t=0;t<90;t++) BcInGame.advance(k,snap,0,0);
        v.computePose();
        System.out.printf("CHECK idle x=%.4f v=%.4f%n",v.comX,v.vx);
        if(Math.abs(v.comX)>0.001 || Math.abs(v.vx)>0.001) throw new AssertionError("spawn drift");
        Arrays.fill(k.vx,(float)speed);
        for(int i=12;i<k.n;i+=34) for(int j=i;j<i+32;j++){
            k.vx[j]+=speed*(k.py[j]-k.py[i+32])/VehicleSpec.T15.radius;
            k.vy[j]-=speed*(k.px[j]-k.px[i+32])/VehicleSpec.T15.radius;
        }
        double max=-10;
        for(int t=0;t<40;t++) {
            BcInGame.advance(k,snap,3000,0);
            for(int i=0;i<12;i++) max=Math.max(max,k.px[i]);
        }
        v.computePose();
        System.out.printf("CHECK wall v0=%.2f max=%.4f end=%.2f%n",speed,max,v.vx);
        if(!k.finite() || max>5.001) throw new AssertionError("frame inside wall");
    }
    static void pair(double speed,double other) {
        var a=BcRegression.spawn(new Quaternionf()).world;
        var b=BcRegression.spawn(new Quaternionf()).world;
        var va=new BcVehicle(BcVehicleFactory.build(VehicleSpec.T15));
        var vb=new BcVehicle(BcVehicleFactory.build(VehicleSpec.T15));
        Arrays.fill(va.kernel.vz,(float)-speed);
        Arrays.fill(vb.kernel.vz,(float)-other);
        double gap=a.nodes.stream().mapToDouble(n->n.position.z).max().orElseThrow()
                -a.nodes.stream().mapToDouble(n->n.position.z).min().orElseThrow()-0.25;
        var spec=VehicleSpec.T15;
        BcInGame.placeTruss(va.kernel,new Quaternionf(),0,0,gap,spec.comX,spec.comY,spec.comZ);
        BcInGame.placeTruss(vb.kernel,new Quaternionf(),0,0,0,spec.comX,spec.comY,spec.comZ);
        va.computePose();
        vb.computePose();
        for(var n:a.nodes){
            n.position.z+=gap;
            n.previous.set(n.position);
            n.previous.z+=speed*0.05;
        }
        for(var n:b.nodes){
            n.previous.set(n.position);
            n.previous.z+=other*0.05;
        }
        int hits=a.resolveForeign(b,va,vb);
        BcVehicle.couplePair(a,0,va,b,0,vb);
        System.out.printf("CHECK pair final speeds %.3f %.3f%n",-va.vz,-vb.vz);
        if (Math.abs(va.vz+vb.vz+speed+other)>0.001 || (speed>other && -vb.vz<2))
            throw new AssertionError("target did not receive momentum");
        double ja=0,jb=0;
        for(int i=0;i<a.stepForeignImpulseCount();i++) ja+=a.stepForeignImpulse(i).jz;
        for(int i=0;i<b.stepForeignImpulseCount();i++) jb+=b.stepForeignImpulse(i).jz;
        System.out.printf("CHECK pair %.1f triangles=%d impulses=%d J=%.2f/%.2f%n",speed-other,hits,a.stepForeignImpulseCount(),ja,jb);
        if(Math.abs(ja+jb)>0.001 || (speed>other ? ja<va.totalMass*2 : Math.abs(ja)>0.001))
            throw new AssertionError("relative contact");
    }
}
