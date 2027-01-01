package com.bamng.core;
import com.antaurora.vettura.vehicle.physics.VehicleSpec;
import com.antaurora.vettura.vehicle.physics.VehiclePhysics;
import com.bamng.client.BcInGame;
import org.joml.Quaternionf;

public final class BcWallReplay {
    public static void main(String[] args) {
        String profile=System.getProperty("vnodo.test.profile");
        if (profile!=null) {
            VnodoConfig.setConfigPath(java.nio.file.Path.of(profile));
            VnodoConfig.load();
            System.out.println("CHECK profile="+VnodoConfig.preset());
        }
        if(Boolean.getBoolean("vnodo.test.phase")) {
            int failures=0;
            for(double kmh:new double[]{100,140}) {
                double speed=kmh/3.6,min=Double.POSITIVE_INFINITY,max=0;
                for(int quarter=0;quarter<4;quarter++){
                    double start=-speed*0.05*quarter/4;
                    System.out.printf("PHASE kmh=%.0f start=%.4f%n",kmh,start);
                    try {
                        double d=run(speed,false,0,start);
                        min=Math.min(min,d); max=Math.max(max,d);
                    }
                    catch(AssertionError err){ System.out.println("FAIL "+err); failures++; }
                }
                System.out.printf("SPREAD %.0f km/h %.4f m%n",kmh,max-min);
                // Numerical regression budget, not a material calibration target.
                if(max-min>0.06) failures++;
            }
            if(failures>0) throw new AssertionError("phase failures "+failures);
            return;
        }
        if(Boolean.getBoolean("vnodo.test.matrix")) {
            int failures=0; double previous=Double.NaN;
            for (int kmh:new int[]{7,40,60,80,100,120,140,140}) {
                System.out.println("CASE kmh="+kmh);
                try {
                    double dent=run(kmh/3.6,false);
                    if(kmh==140 && Double.isFinite(previous) && Math.abs(previous-dent)>1e-5)
                        throw new AssertionError("repeatability");
                    if(kmh==140)previous=dent;
                }
                catch(AssertionError err){System.out.println("FAIL "+err); failures++;}
            }
            if(failures>0)throw new AssertionError("wall failures "+failures);
            return;
        }
        String kmh=System.getProperty("vnodo.test.kmh");
        if (kmh!=null) {
            double speed=Double.parseDouble(kmh)/3.6;
            if (!Double.isFinite(speed) || speed<=0) throw new IllegalArgumentException("invalid speed");
            run(speed,false);
            return;
        }
        double slow=run(2,false);
        double fast=run(14,false);
        run(14,true);
        run(10,false,Math.PI);
        run(10,false,Math.PI/2);
        run(10,false,-Math.PI/2);
        if(fast<=slow) throw new AssertionError("no additional permanent crush");
    }
    static void audit(VehicleBody body) {
        var parts=new java.util.TreeMap<String,java.util.List<Double>>();
        int near=0, flat=0,stretch=0;
        double max=0;
        var nodes=body.world.nodes;
        for(var a:nodes) {
            var p=a.position;
            double d=Math.sqrt(Math.pow(p.x-a.targetX,2)+Math.pow(p.y-a.targetY,2)+Math.pow(p.z-a.targetZ,2));
            parts.computeIfAbsent(a.roadWheel()?"wheels":a.part,key->new java.util.ArrayList<>()).add(d);
            if(a.roadWheel()) continue;
            for(int j=0;j<a.index;j++) {
                var b=nodes.get(j);
                if(b.roadWheel()) continue;
                double dist=Math.hypot(Math.hypot(p.x-b.position.x,p.y-b.position.y),p.z-b.position.z);
                double rest=Math.hypot(Math.hypot(a.rest.x-b.rest.x,a.rest.y-b.rest.y),a.rest.z-b.rest.z);
                if (dist<0.02 && rest>0.10) near++;
            }
        }
        parts.forEach((k,v)->{
            v.sort(null);
            System.out.printf("ZONE %s %d red=%d med=%.3f max=%.3f%n",k,v.size(),v.stream().filter(d->d>=0.15).count(),v.get(v.size()/2),v.get(v.size()-1));
        });
        for(var b:body.world.beams) if(!b.broken && !"wheel".equals(b.region) && b.originalRestLength>0) {
            double ratio=b.restLength/b.originalRestLength;
            if(ratio<0.1) flat++;
            if(ratio>1+b.deformLimit) stretch++;
            max=Math.max(max,ratio);
        }
        System.out.printf("nearPairs=%d flat=%d overlimit=%d maxRatio=%.2f%n",near,flat,stretch,max);
    }

    static double run(double speed,boolean offset) {
        return run(speed,offset,0);
    }
    static double run(double speed,boolean offset,double angle) {
        return run(speed,offset,angle,0);
    }
    static double run(double speed,boolean offset,double angle,double start) {
        var spec=VehicleSpec.T15;
        var k=BcVehicleFactory.build(spec);
        var v=new BcVehicle(k);
        var q=new Quaternionf().rotationY((float)(-Math.PI/2+angle));
        var prev=new Quaternionf(q);
        var body=BcRegression.spawn(q);
        var shell=new BcShell(body);
        var physics=new VehiclePhysics(spec);
        var snap=new VoxelSnapshot();
        snap.build(-6,-2,-8,9,6,8,(x,y,z,b)-> y<0 || (x==5 && (!offset || z>=0)) ? 1:0);
        BcInGame.placeTruss(k,q,start,0,0,spec.comX,spec.comY,spec.comZ);
        for (var node:body.world.nodes) {
            node.targetX+=start; node.position.x+=start; node.previous.x+=start;
        }
        java.util.Arrays.fill(k.vx,(float)speed);
        for(int i=12;i<k.n;i+=34) for(int j=i;j<i+32;j++){
            k.vx[j]+=speed*Math.cos(angle)*Math.cos(angle)*(k.py[j]-k.py[i+32])/spec.radius;
            k.vy[j]-=speed*(k.px[j]-k.px[i+32])/spec.radius;
        }
        double x=start,y=0,z=0,work=0,peak=0,maxLag=0;
        boolean reported=false;
        var peaks=new java.util.TreeMap<String,double[]>();
        double nosePeak=0,roofPeak=0,bedPeak=0;
        long maxStep=0;
        double intrusion=0,trussIn=0,firewall=0,railClosure=0;
        double maxDeficit=0,workAnchors=0,workBeams=0;
        int firstContact=-1;

        for(int t=0;t<55;t++){
            long begin=System.nanoTime();
            shell.simulation.tick(v,physics,snap,0,0,x,y,z,q,prev);
            maxStep=Math.max(maxStep,System.nanoTime()-begin);
            var p=VetturaBridge.origin(physics);
            if (angle==Math.PI && shell.plasticWork>50)
                System.out.printf("CHECK rear t=%d shift=%.3f speed=%.2f work=%.1f%n",t,shell.shiftX,v.vx,shell.plasticWork);
            if (!reported && Double.isFinite(shell.simulation.incoming)) {
                System.out.printf("CHECK loaded contact tick=%d pre-step frame=%.2f km/h%n",t,shell.simulation.incoming*3.6);
                reported=true;
            }
            double front=Double.POSITIVE_INFINITY,rear=Double.NEGATIVE_INFINITY;
            if(!Double.isFinite(shell.transferredWork) || shell.transferredWork<0 ||
                    shell.transferredWork>shell.availableWork+0.001) throw new AssertionError("external energy gain");
            if (shell.transferredWork>0)System.out.printf("ENERGY t=%d transmitted=%.2f available=%.2f%n",t,shell.transferredWork,shell.availableWork);
            workAnchors+=shell.mountWork;
            workBeams+=shell.beamWork;
            if((shell.plasticWork>0 || shell.transferredWork>0) && firstContact<0) firstContact=t;
            for (int j=0;j<k.n;j++) if(!offset && k.py[j]>=0 && k.py[j]<7)
                trussIn=Math.max(trussIn,k.px[j]-5);
            boolean[] mask=body.world.detachedMask();
            for (var a:body.world.nodes) {
                if (mask!=null && mask[a.index]) continue;
                double dx=a.position.x-a.targetX, dy=a.position.y-a.targetY, dz=a.position.z-a.targetZ;
                double dist=Math.sqrt(dx*dx+dy*dy+dz*dz);
                if (!Double.isFinite(dist)) throw new AssertionError("nonfinite node "+a.index);
                var row=peaks.computeIfAbsent(a.roadWheel()?"wheels":a.part,key->new double[9]);
                if(dist>row[0]){row[0]=dist;row[1]=t;row[2]=dx;row[3]=dy;row[4]=dz;row[5]=a.index;}
                double longitudinal=dx*v.fwdX+dy*v.fwdY+dz*v.fwdZ;
                if ("front_bumper".equals(a.part)) nosePeak=Math.max(nosePeak,-longitudinal);
                if ("cab_pillar".equals(a.part)) roofPeak=Math.max(roofPeak,-longitudinal);
                if ("bed_floor".equals(a.part)) bedPeak=Math.max(bedPeak,longitudinal);
                if ("cab_front".equals(a.part)) {
                    firewall=Math.max(firewall,-longitudinal);
                    if(a.rest.x>1.64)rear=Math.max(rear,a.rest.x+longitudinal);
                }
                if ("front_bumper".equals(a.part)) front=Math.min(front,a.rest.x+longitudinal);
                row[7]=Math.max(row[7],Math.abs(longitudinal));
                if(t==54){row[6]=Math.max(row[6],dist);row[8]=Math.max(row[8],Math.abs(longitudinal));}
                if(!offset && a.position.y>=0 && a.position.y<7 && a.position.x-5>intrusion+0.001)
                    System.out.printf("INSIDE %s t=%d xyz=%.4f %.4f %.4f solid=%b target=%.4f%n",a.part,t,a.position.x,a.position.y,a.position.z,snap.isSolid(a.position.x,a.position.y,a.position.z),a.targetX);
                if(!offset && a.position.y>=0 && a.position.y<7)
                    intrusion=Math.max(intrusion,a.position.x-5);
            }
            if(Boolean.getBoolean("vnodo.rows") && t<6)System.out.printf("LIMIT t=%d front=%.3f rear=%.3f%n",t,front,rear);
            maxDeficit=Math.max(maxDeficit,rear-front);
            if(t==54)railClosure=0.625-(front-rear);
            if(Boolean.getBoolean("vnodo.test.trace") && t<4)System.out.printf("WORK mount=%.1f beam=%.1f%n",shell.mountWork,shell.beamWork);
            if(Boolean.getBoolean("vnodo.test.trace") && t<4)System.out.printf("LOAD t=%d v=%.2f shift=%.2f pitch=%.3f max=%.2f%n",t,v.vx,shell.shiftX,v.pitch,shell.maxSpeed);
            if (Boolean.getBoolean("vnodo.test.trace") && (t<10 || t%10==0))
                System.out.printf("t%d p=%.2f/%.2f/%.2f yaw=%.3f pitch=%.3f roll=%.3f vx=%.2f vz=%.2f mx=%.1f shell=%.1f%n",
                        t,p.x,p.y,p.z,v.yaw,v.pitch,v.roll,v.vx,v.vz,k.maxSpeed(),shell.maxSpeed);
            if(Boolean.getBoolean("vnodo.test.trace") && speed<3 && (shell.plasticWork>0 || shell.beamWork>1))System.out.printf("LOW t=%d v=%.2f shell=%.1f beam=%.1f mount=%.1f%n",t,v.vx,shell.plasticWork,shell.beamWork,shell.mountWork);
            work+=shell.plasticWork;
            maxLag=Math.max(maxLag,shell.maxLag);
            x=p.x; y=p.y; z=p.z;
            peak=Math.max(peak,x);
        }
        peaks.forEach((name,r)->{
            if (java.util.Set.of("wheels","cab_front","bed_floor","rear_bumper","cab_pillar").contains(name))
                System.out.printf("PEAK %s node=%.0f t=%.0f xyz=%.3f/%.3f/%.3f end=%.3f axial=%.3f/%.3f%n",name,r[5],r[1],r[2],r[3],r[4],r[6],r[7],r[8]);
        });
        System.out.printf("PEAK shell=%.4f truss=%.4f firewallBack=%.4f crossed=%.4f finalClosure=%.4f anchorJ=%.1f beamJ=%.1f%n",
                intrusion,trussIn,firewall,maxDeficit,railClosure,workAnchors,workBeams);
        if ((speed==14 || System.getProperty("vnodo.test.kmh")!=null) && !offset && Boolean.getBoolean("vnodo.probe.nodes")) {
            var shot=new com.bamng.client.NodePreview(body,new Quaternionf().set(physics.q),x,y,z);
            try {
                var file=shot.save(java.nio.file.Path.of("build","node-preview"));
                var image=javax.imageio.ImageIO.read(file.toFile());
                if (image.getWidth()!=2048 || image.getHeight()!=1200 || shot.size()==0)
                    throw new AssertionError("invalid node image");
                if (shot.beamCount()<=0 || shot.beamCount()>body.world.beams.size()) throw new AssertionError("missing beams");
                System.out.println("CHECK nodes="+shot.size()+" beams="+shot.beamCount()+" "+file);
            } catch (java.io.IOException e) { throw new AssertionError(e); }
        }
        shell.folds.update(body.world,body.baseY);
        String image=System.getProperty("vnodo.sections");
        if (image!=null) BcMetalCheck.sections(body,shell,speed,image);
        long hardened=body.world.beams.stream().filter(b->b.foldEvents>0).count();
        System.out.printf("CHECK folds speed=%.1f angle=%.2f ridges=%d hardened=%d%n",
                speed,angle,shell.folds.count(),hardened);
        if (speed>=10 && shell.folds.count()==0) throw new AssertionError("missing folds");
        for(String part:new String[]{"engine_bay","cab_front","cab","bed_floor","hood"}) {
            double lo=Double.POSITIVE_INFINITY,hi=-lo;
            for(var n:body.world.nodes)if(part.equals(n.part)){
                lo=Math.min(lo,n.rest.x);hi=Math.max(hi,n.rest.x);
            }
            double back=0,front=0;int nb=0,nf=0;
            for(var n:body.world.nodes)if(part.equals(n.part)){
                double shift=(n.targetX-n.position.x)*v.fwdX+(n.targetY-n.position.y)*v.fwdY
                        +(n.targetZ-n.position.z)*v.fwdZ;
                if(n.rest.x==lo){back+=shift;nb++;}
                if(n.rest.x==hi){front+=shift;nf++;}
            }
            double lost=front/nf-back/nb;
            if(!Double.isFinite(lost)) throw new AssertionError("section geometry "+part);
            System.out.printf("MEASURE %s back=%.4f front=%.4f shortening=%.4f%n",part,back/nb,front/nf,lost);
        }
        double maxRelief=0;
        var point=new org.joml.Vector3f();
        var relief=new org.joml.Vector3f();
        var slope=new org.joml.Matrix3f();
        for (var b:body.world.beams) {
            var a=body.world.nodes.get(b.a).rest;
            var c=body.world.nodes.get(b.b).rest;
            point.set((a.z+c.z)/2,(a.y+c.y)/2-body.baseY,-(a.x+c.x)/2);
            relief.zero(); slope.identity();
            shell.folds.add(b.a,0.5,point,relief,slope);
            shell.folds.add(b.b,0.5,point,relief,slope);
            if (!relief.isFinite() || !slope.isFinite()) throw new AssertionError("fold geometry");
            if (relief.length()>maxRelief && Boolean.getBoolean("vnodo.test.detail"))
                System.out.printf("CREST %d/%d %s %s L=%.4f lost=%.4f work=%.2f%n",b.a,b.b,body.world.nodes.get(b.a).part,
                    body.world.nodes.get(b.b).part,b.originalRestLength,b.originalRestLength-b.restLength,b.plasticWork);
            maxRelief=Math.max(maxRelief,relief.length());
        }
        System.out.printf("CHECK sampled ridge max=%.4f%n",maxRelief);
        if (speed>=10 && maxRelief<0.001) throw new AssertionError("no visible relief");
        if (Boolean.getBoolean("vnodo.test.stats") || System.getProperty("vnodo.test.kmh")!=null) audit(body);
        double dent=0, drop=0, rise=0;
        // Free crush panels have no anchor offset. Measure the actual
        // residual shape in the current body frame after unloading.
        double weld=0,plastic=0;
        for(var n:shell.world.nodes) {
            if(n.roadWheel()) continue;
            if (angle!=0) {
                dent=Math.max(dent,n.targetX-n.position.x);
                continue;
            }
            if (n.rest.x<1.6) continue;
            double def=(n.targetX-n.position.x)*v.fwdX+(n.targetY-n.position.y)*v.fwdY
                    +(n.targetZ-n.position.z)*v.fwdZ;
            dent=Math.max(dent,def);
            drop=Math.max(drop,n.targetY-n.position.y);
            rise=Math.max(rise,n.position.y-n.targetY);
            weld=Math.max(weld,Math.abs(n.plasticX));
        }
        for(var beam:shell.world.beams) if(!beam.broken && !"wheel".equals(beam.region))
            plastic+=Math.abs(beam.restLength-beam.originalRestLength);
        System.out.printf("CHECK drop=%.3f rise=%.3f weld=%.4f beamRestChange=%.3f%n",drop,rise,weld,plastic);
        System.out.printf("CHECK wall=%.1f offset=%b peak=%.3f end=%.2f yaw=%.3f jointWork=%.0f dent=%.3f broken=%d lag=%.3f%n",
                speed,offset,peak,v.speedForward,v.yaw,work,dent,shell.world.damage.brokenBeamCount(),maxLag);
        if(!offset && angle==0) {
            System.out.printf(java.util.Locale.ROOT,"SET kmh=%.1f profile=%s nose=%.4f/%.4f post=%.4f/%.4f floor=%.4f/%.4f maxStep=%.2fms%n",
                speed*3.6,VnodoConfig.preset(),nosePeak,peaks.get("front_bumper")[8],roofPeak,
                peaks.get("cab_pillar")[8],bedPeak,peaks.get("bed_floor")[8],maxStep/1e6);
            if(Boolean.getBoolean("vnodo.rows")) for(var a:shell.world.nodes) {
                if(!(a.part.equals("cab_pillar") || a.part.equals("bed_floor") || a.part.equals("cab_upper")
                        || a.part.equals("bed_wall_left") || a.part.equals("bed_bulkhead")))continue;
                System.out.printf(java.util.Locale.ROOT,"ROW %s %.3f %.3f %.3f %.4f %.4f %.4f %.4f %.3f %b%n",
                        a.part,a.rest.x,a.rest.y,a.rest.z,a.position.x-a.targetX,a.position.y-a.targetY,
                        a.plasticX,a.plasticY,a.plasticLimit,a.anchored);
            }
        }
        if(firstContact<0 && angle==0 && speed>=10)throw new AssertionError("no impact");
        if (!offset && angle==0 && (intrusion>0.01 || trussIn>0.01))
            throw new AssertionError("penetration: "+intrusion+" / "+trussIn);
        if (!offset && angle==0 && speed>=38 && (maxDeficit>0.02 || firewall<0.05 || workAnchors<=0 || workBeams<=0))
            throw new AssertionError("lost load path or inversion");
        if (!offset && angle==0 && speed>=38) {
            var bed=peaks.get("bed_floor");
            if(bed[8]<0.01 || peaks.get("cab_front")[8]<0.05 || shell.world.damage.brokenBeamCount()==0)
                throw new AssertionError("high-energy residual damage lost");
        }
        if (angle!=0) {
            System.out.printf("CHECK direction=%.0f peak=%.3f vx=%.3f dent=%.3f%n",Math.toDegrees(angle),peak,v.vx,dent);
            if(!k.finite() || !shell.kernel.finite() || peak>=5 || Math.abs(v.vx)>=speed || work>0.5*v.totalMass*speed*speed)
                throw new AssertionError("rear or side wall");
            return dent;
        }
        if(!k.finite() || !shell.kernel.finite() || peak>5 || Math.abs(v.speedForward)>speed
                || work>0.5*v.totalMass*speed*speed || (speed<3 && dent>0.05)
                || (offset && Math.abs(v.yaw)<0.2) || (!offset && Math.abs(v.yaw)>0.2))
            throw new AssertionError("wall response");
        return dent;
    }
}
