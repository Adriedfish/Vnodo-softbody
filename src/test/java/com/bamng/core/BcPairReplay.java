package com.bamng.core;

import com.antaurora.vettura.vehicle.physics.VehicleSpec;
import com.antaurora.vettura.vehicle.physics.VehiclePhysics;
import com.bamng.client.BcInGame;
import org.joml.Quaternionf;
import java.util.Arrays;
import java.awt.*;
import java.awt.image.BufferedImage;

public final class BcPairReplay {
    static SoftNode point(SoftBodyWorld w,double x,double y,double z,double inv) {
        SoftNode n=new SoftNode(w.nodes.size());
        n.inverseMass=inv;
        n.position.set(x,y,z); n.previous.set(n.position);
        w.addNode(n);
        return n;
    }

    static void coupon(double x,double y) {
        var a=new SoftBodyWorld(); var b=new SoftBodyWorld();
        var n=point(a,x,y,.03,.5);
        var p=point(b,0,0,0,1); var q=point(b,1,0,0,.25); var r=point(b,0,1,0,.125);
        b.triangles.add(new SoftTriangle(0,1,2));
        b.triangleCollision=false; b.airDensity=0;
        double u=1-x-y, impulse=10/(.5+u*u+x*x*.25+y*y*.125);
        for(int i=1;i<=2;i++) {
            a.clearForeignImpulses(); b.clearForeignImpulses();
            for(var node:b.nodes){node.position.set(node.previous);node.velocity.set(0,0,0);}
            n.position.set(n.previous); n.velocity.set(1,0,-10);
            if(!a.mayTouch(b) || a.resolveForeign(b)!=1) throw new AssertionError("contact");
            double normal=n.velocity.z-u*p.velocity.z-x*q.velocity.z-y*r.velocity.z;
            if(Math.abs(normal)>1e-7 || Math.abs(a.stepForeignImpulse(0).jz-impulse)>1e-7
                    || Math.abs(n.plasticZ-i*.102)>1e-6 || p.plasticZ>=0
                    || Math.abs(2*n.velocity.x+p.velocity.x+4*q.velocity.x+8*r.velocity.x-2)>1e-7)
                throw new AssertionError("shape weights or repeated damage "+normal+" "+n.plasticZ);
        }
        System.out.printf("PASS patch %.3f %.3f J=%.3f repeat=2%n",x,y,impulse);
    }

    static class Truck {
        final VehicleSpec spec=VehicleSpec.T15;
        final BcVehicle v=new BcVehicle(BcVehicleFactory.build(spec));
        final VehiclePhysics physics=new VehiclePhysics(spec);
        final Quaternionf q,prev;
        final BcShell shell;
        final SoftBodyWorld w;
        Truck(double x,double z,double angle,double speed) {
            q=new Quaternionf().rotationY((float)(-Math.PI/2+angle));
            prev=new Quaternionf(q);
            var body=BcRegression.spawn(q); shell=new BcShell(body); w=body.world;
            for(var n:w.nodes) {
                n.targetX+=x; n.position.x+=x; n.targetZ+=z; n.position.z+=z;
                n.previous.set(n.position);
            }
            var k=v.kernel;
            BcInGame.placeTruss(k,q,x,0,z,spec.comX,spec.comY,spec.comZ);
            Arrays.fill(k.vx,(float)speed);
            for(int i=12;i<k.n;i+=34) for(int j=i;j<i+32;j++) {
                k.vx[j]+=speed*(k.py[j]-k.py[i+32])/spec.radius;
                k.vy[j]-=speed*(k.px[j]-k.px[i+32])/spec.radius;
            }
            v.computePose();
        }
        void advance(VoxelSnapshot road) {
            shell.simulation.tick(v,physics,road,0,0,0,0,0,q,prev);
            w.clearForeignImpulses();
            if(!v.kernel.finite() || !shell.kernel.finite()) throw new AssertionError("unstable");
        }
        void draw(Graphics2D g,Color col) {
            g.setColor(col);
            for(var b:w.beams) if(!b.broken) {
                var a=w.nodes.get(b.a).position; var c=w.nodes.get(b.b).position;
                g.drawLine((int)(182+a.x*23),(int)(87+a.z*23),(int)(182+c.x*23),(int)(87+c.z*23));
            }
        }
    }
    static int collide(Truck a,Truck b) {


        double before=BcContactCheck.energy(a.v.kernel)+BcContactCheck.energy(b.v.kernel);
        double x=a.v.vx+b.v.vx,y=a.v.vy+b.v.vy,z=a.v.vz+b.v.vz;
        BcVehicle.resolvePair(a.w,a.v,b.w,b.v);
        double after=BcContactCheck.energy(a.v.kernel)+BcContactCheck.energy(b.v.kernel);
        if(after>before+1 || Math.abs(a.v.vx+b.v.vx-x)+Math.abs(a.v.vy+b.v.vy-y)
                +Math.abs(a.v.vz+b.v.vz-z)>1e-4) throw new AssertionError("energy/momentum");
        return a.w.stepForeignImpulseCount();
    }
    static void replay(Graphics2D g,int row,String label,double angle,double offset,double other) {
        var road=new VoxelSnapshot();
        road.build(-12,-2,-10,22,5,10,(x,y,z,b)->y<0?1:0);
        var a=new Truck(-3.6,offset,0,64/3.6);
        var b=new Truck(3.6,0,angle,other);
        int count=0,first=-1,panelA=0,panelB=0;
        double peak=0;
        for(int i=0;i<16;i++) {
            a.advance(road);b.advance(road);
            int n=collide(a,b);
            if(n>0 && first<0) {
                first=i;
                if(!a.w.mayTouch(b.w) && !a.v.pairCorrected)throw new AssertionError("disjoint impulse");
                if(other<0 && (!"front_bumper".equals(a.w.nodes.get(a.w.stepForeignImpulse(0).nodeIndex).part)
                        || !"front_bumper".equals(b.w.nodes.get(b.w.stepForeignImpulse(0).nodeIndex).part)))
                    throw new AssertionError("missed bumpers");
            }
            if(i==first) System.out.printf("tick=%d n=%d v=%.2f/%.2f breaks=%d/%d first=%s/%s close=%.2f%n",i,n,a.v.vx,b.v.vx,a.shell.kernel.brokenCount,b.shell.kernel.brokenCount,a.w.nodes.get(a.w.stepForeignImpulse(0).nodeIndex).part,b.w.nodes.get(b.w.stepForeignImpulse(0).nodeIndex).part,a.w.stepForeignImpulse(0).closingSpeed);
            count+=n;
            peak=Math.max(peak,b.v.vx-other);
            if(i==0 || i==first || i==15) {
                int col=i==0?0:i==15?2:1;
                var d=(Graphics2D)g.create(col*390,row*172,389,170);
                d.setColor(new Color(0x132132));d.fillRect(0,0,389,170);
                d.setColor(Color.WHITE);d.drawString(label+"    "+(i+1)*50+" ms",12,19);
                d.translate(12-(int)Math.round(11.5*(a.v.comX+b.v.comX)),-(int)Math.round(11.5*(a.v.comZ+b.v.comZ)));
                a.draw(d,new Color(0x53d4e3));b.draw(d,new Color(0xffb464));d.dispose();
            }
        }
        for(var n:a.w.nodes)if(n.foreignImpactTick!=Long.MIN_VALUE)panelA++;
        for(var n:b.w.nodes)if(n.foreignImpactTick!=Long.MIN_VALUE)panelB++;
        System.out.printf("PAIR %s first=%d impulses=%d damaged=%d/%d targetDv=%.3f endX=%.2f/%.2f triangles=%d%n",
                label,first,count,panelA,panelB,peak,a.v.comX,b.v.comX,a.w.triangles.size());
        if(count==0 || peak<1 || panelA==0 || panelB==0 || (offset==0 && a.v.comX>b.v.comX))
            throw new AssertionError(label);
        if(other<0 && (Math.abs(panelA-panelB)>3 || Math.abs(a.v.comX+b.v.comX)>.15
                || Math.abs(a.v.vx)>2 || Math.abs(b.v.vx)>2))
            throw new AssertionError("asymmetric head-on or excess rebound");
    }
    public static void main(String[] args) throws Exception {
        coupon(.25,.25);coupon(.8,.1);coupon(1.0/3,1.0/3);
        var parked=new Truck(0,0,0,0);
        var neighbour=new Truck(0,3.6,0,0);
        if(parked.w.mayTouch(neighbour.w))throw new AssertionError("parked sweep");
        long[] times=new long[100];
        for(int i=0;i<120;i++) {
            long start=System.nanoTime();
            collide(parked,neighbour);
            if(i>=20)times[i-20]=System.nanoTime()-start;
        }
        Arrays.sort(times);
        System.out.printf("PARKED pair median=%.3fms p95=%.3fms max=%.3fms%n",times[49]/1e6,times[94]/1e6,times[99]/1e6);
        var img=new BufferedImage(1170,688,BufferedImage.TYPE_INT_RGB);
        var g=img.createGraphics(); g.setFont(new Font("SansSerif",Font.BOLD,14));
        replay(g,0,"Rear 64 / 0",0,0,0);
        replay(g,1,"Head-on 64 / 64",Math.PI,0,-64/3.6);
        replay(g,2,"Offset 64 / 0",Math.PI,1,0);
        replay(g,3,"Side 64 / 0",Math.PI/2,0,0);
        g.dispose();
        if(args.length>0)javax.imageio.ImageIO.write(img,"png",new java.io.File(args[0]));
    }
}
