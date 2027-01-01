package com.bamng.core;

import com.antaurora.vettura.vehicle.physics.VehiclePhysics;
import com.antaurora.vettura.vehicle.physics.VehicleSpec;
import com.bamng.client.BcInGame;
import org.joml.Quaternionf;
import java.nio.file.*;
import java.util.*;
import java.awt.*;
import java.awt.image.BufferedImage;
import javax.imageio.ImageIO;

/** Exercise the same tick as the client and inspect intermediate samples.
 * Fixed world axes, not auto-fit. The violet wheels come from the truss,
 * not the rigid wheel proxies in the surface mesh. */
public final class BcBarrierTest implements BcCoupledStep.Sample {
    final int height,offset,angle,wall;
    final double width,speed;
    final String name;
    final int row;
    int tick, contacts, samples, lastBroken;
    double deepest, centerMax=Double.NEGATIVE_INFINITY,first=-1;
    static final int W=496,H=220;
    static final boolean suite=Boolean.getBoolean("vnodo.test.crashSuite");
    static final int[] moments=suite ? new int[]{0,35,90,260} : new int[]{0,15,55,750};
    static BufferedImage sheet;
    static Graphics2D g;
    static final String[] failures=new String[16];
    static int failed;
    static final boolean compare=suite || Boolean.getBoolean("vnodo.test.offsets");
    double lastYaw,turn;
    int column;
    private boolean extended(){return suite && offset!=0 && speed>35;}
    private static final int[] rollMoments={0,225,1425,3900};
    BcBarrierTest(int row,String name,int angle,int offset,int height,int wall,double width,int kmh){
        this.row=row; this.name=name;this.angle=angle;this.offset=offset;
        this.height=height;this.wall=wall;this.width=width;speed=kmh/3.6;
    }
    private boolean blocked(double z) {return angle==75 ? z>=.30 && z<=.554 : offset==0 || offset*z>0;}
    public void accept(BcVehicle v,BcShell shell,double elapsed) {
        samples++;
        if(samples>1)turn+=Math.IEEEremainder(v.yaw-lastYaw,2*Math.PI);
        lastYaw=v.yaw;
        int broken=shell.world.damage.brokenBeamCount();
        if (broken>lastBroken) {
            System.out.printf(Locale.ROOT,"TEAR %s tick=%d elapsed=%.2f ms broken=%d%n",name,tick,1000*elapsed,broken);
            lastBroken=broken;
        }
        double time=tick*50+elapsed*1000;
        if (!v.kernel.finite() || !shell.kernel.finite()) throw new AssertionError("nonfinite");
        if (!(shell.transferredWork>=0 && shell.transferredWork<=shell.availableWork+1e-5))
            throw new AssertionError("energy budget");
        boolean[] mask=shell.world.detachedMask();
        if (blocked(v.comZ)) centerMax=Math.max(centerMax,v.comX-wall);
        double gap=1e9;
        for(var n:shell.world.nodes) {
            if(mask!=null && mask[n.index] || n.roadWheel()) continue;
            var p=n.position;
            if(!blocked(p.z) || p.y<height || p.y>=height+6)continue;
            gap=Math.min(gap,wall-p.x);
            if(angle==75) poleDepth(p.x,p.z);
            else if(offset==0 || p.x<wall+width)deepest=Math.max(deepest,p.x-wall);
        }
        var k=v.kernel;
        for(int i=0;i<k.n;i++) {
            if(!blocked(v.worldZ(i)) || v.worldY(i)<height || v.worldY(i)>=height+6)continue;
            if(angle==75) poleDepth(v.worldX(i),v.worldZ(i));
            else if(offset==0 || v.worldX(i)<wall+width)deepest=Math.max(deepest,v.worldX(i)-wall);
        }
        if(first<0 && (gap<=0.001 || shell.transferredWork>0 || shell.plasticWork>0))first=time;
        if(first>=0 && column<moments.length && time-first+1e-6>=(extended() ? rollMoments[column] : offset!=0 && column==3 ? (suite ? 225 : 180) : moments[column])) {
            draw(v,shell,time-first);
            column++;
        }
    }
    void poleDepth(double x,double z) {
        deepest=Math.max(deepest,Math.min(Math.min(x-wall,wall+width-x),Math.min(z-.30,.554-z)));
    }
    // Equal horizontal and vertical metres per pixel for each view.
    double viewZ,viewX;
    int scale(){return extended() ? 26 : angle==75 ? 30 : offset!=0 ? 35 : angle!=0 ? 32 : 70;}
    int px(double x){return (int)Math.round((extended() ? W/2 : angle==0 && offset==0 ? 417 : 300)+(x-viewX)*scale());}
    int py(double y,double z){return (int)Math.round(offset!=0 || angle!=0 ? 122-(z-viewZ)*scale() : 190-(y-height)*scale());}
    void draw(BcVehicle v,BcShell shell,double ms) {
        // Follow the rotating pickup during the long post-impact replay.
        // Keep the wall in world coordinates even when it leaves the frame.
        viewX=extended() ? v.comX : wall;
        viewZ=(angle==0 && offset==0) ? 0 : v.comZ;
        int left=column*W,top=52+row*H;
        g.translate(left,top); g.setClip(1,1,W-3,H-3);
        g.setColor(new Color(0x102032));g.fillRect(0,0,W,H);
        g.setColor(new Color(0x23374b));
        for(int x=px(wall);x>=0;x-=scale())g.drawLine(x,31,x,212);
        if(offset==0 && angle==0)g.drawLine(0,190,W,190);
        g.setColor(new Color(0x8997ab));
        int start=offset<0?py(0,0):29,end=offset>0?py(0,0):H;
        if(angle==75){start=py(0,.554);end=py(0,.30);}
        g.fillRect(px(wall),start,px(wall+width)-px(wall),end-start);
        g.setColor(new Color(100,187,219,57));
        boolean[] mask=shell.world.detachedMask();
        for(var b:shell.world.beams){
            if(b.broken || (mask!=null && (mask[b.a]||mask[b.b])))continue;
            var a=shell.world.nodes.get(b.a);var d=shell.world.nodes.get(b.b);
            if(a.roadWheel()||d.roadWheel())continue;
            var p=a.position;var q=d.position;
            g.drawLine(px(p.x),py(p.y,p.z),px(q.x),py(q.y,q.z));
        }
        for(var n:shell.world.nodes) {
            if(n.roadWheel() || (mask!=null && mask[n.index]))continue;
            var p=n.position;
            double delta=Math.hypot(p.x-n.targetX,Math.hypot(p.y-n.targetY,p.z-n.targetZ));
            g.setColor(new Color(delta>=0.15?0xff695c:delta>=0.05?0xffdc76:0x7ddeed));
            g.fillOval(px(p.x)-2,py(p.y,p.z)-2,4,4);
        }
        g.setColor(new Color(0xe798ff));
        var k=v.kernel;
        for(int i=12;i<k.n;i++)
            g.fillRect(px(v.worldX(i))-1,py(v.worldY(i),v.worldZ(i))-1,3,3);
        g.setColor(Color.WHITE);g.setFont(new Font("SansSerif",Font.BOLD,14));
        g.drawString(name,12,21);
        g.setFont(new Font("Monospaced",Font.PLAIN,13));
        g.drawString(String.format(Locale.ROOT,"+%5.1f ms     %3d broken",ms,shell.world.damage.brokenBeamCount()),226,21);
        g.setClip(null);g.translate(-left,-top);
    }
    void run() {
        var spec=VehicleSpec.T15;
        var physics=new VehiclePhysics(spec);
        var k=BcVehicleFactory.build(spec);var v=new BcVehicle(k);
        var q=new Quaternionf().rotationY((float)(-Math.PI/2+Math.toRadians(angle)));
        var prev=new Quaternionf(q);
        var shell=new BcShell(BcRegression.spawn(q));
        var snap=new VoxelSnapshot();
        double x=wall-5,y=height,z=0;
        if(angle==75) x=wall-1.18;
        if(compare && speed>15) z=-offset*.176;
        BcInGame.placeVehicle(v,q,x,y,z,spec.comX,spec.comY,spec.comZ);
        for(var n:shell.world.nodes){
            n.position.z+=z;n.targetZ+=z;n.position.x+=x;n.position.y+=y;n.targetX+=x;n.targetY+=y;
            n.previous.set(n.position);
        }
        Arrays.fill(k.vx,(float)speed);
        double cos=Math.cos(Math.toRadians(angle)),sin=Math.sin(Math.toRadians(angle));
        for(int i=12;i<k.n;i+=34) for(int j=i;j<i+32;j++){
            double rate=speed*cos/spec.radius;
            double tangential=rate*(k.py[j]-k.py[i+32]);
            k.vx[j]+=cos*tangential; k.vz[j]+=sin*tangential;
            k.vy[j]-=rate*((k.px[j]-k.px[i+32])*cos+(k.pz[j]-k.pz[i+32])*sin);
        }
        double exit=0;
        int earlyBroken=0;
        double maxTurn=0;
        for(tick=0;tick<(extended()?80:compare?30:42);tick++) {
            snap.clear();
            int cx=(int)Math.floor(x),cz=(int)Math.floor(z);
            snap.build(cx-5,height-3,cz-5,cx+7,height+6,cz+5,(a,b,d,boxes)->{
                if(b<height)return VoxelSnapshot.FULL;
                if(a!=wall || b>=height+6 || !blocked(d+0.5))return VoxelSnapshot.EMPTY;
                if(angle==75){
                    boxes.add(new float[]{0,0,.30f,.254f,1,.554f});
                    return VoxelSnapshot.BOXES;
                }
                if(width==1)return VoxelSnapshot.FULL;
                boxes.add(new float[]{0,0,0,(float)width,1,1});return VoxelSnapshot.BOXES;
            });
            shell.simulation.tick(v,physics,snap,!compare && tick>=27?-2600:0,0,x,y,z,q,prev,this);
            var origin=VetturaBridge.origin(physics);
            x=origin.x;y=origin.y;z=origin.z;
            if(tick==26) exit=x;
            if(extended()) {
                maxTurn=Math.max(maxTurn,Math.abs(Math.toDegrees(turn)));
                if(tick==29) earlyBroken=lastBroken;
                if(tick==29 || tick==79)
                    System.out.printf("ROLL %s t=%.1f yaw=%.1f up=%.3f kmh=%.2f broken=%d%n",
                            name,(tick+1)*0.05,Math.toDegrees(turn),v.upY,3.6*Math.hypot(v.vx,v.vz),lastBroken);
            }
            if(shell.simulation.slices>1)contacts++;
        }
        System.out.printf(Locale.ROOT,"BARRIER %s samples=%d refined=%d depth=%.9f center=%.3f reverse=%.3f broken=%d%n",
            name,samples,contacts,deepest,Double.isFinite(centerMax)?centerMax:Double.NaN,exit-x,shell.world.damage.brokenBeamCount());
        if(compare) {
            var seams=new java.util.TreeMap<String,Integer>();
            for(var b:shell.world.beams) if(b.broken)
                seams.merge(shell.world.nodes.get(b.a).part+"/"+shell.world.nodes.get(b.b).part,1,Integer::sum);
            System.out.printf("RESULT %s turn=%.1f speed=%.2f seams=%s%n",name,Math.toDegrees(turn),3.6*Math.hypot(v.vx,v.vz),seams);
            if(!Double.isFinite(turn) || (offset!=0 && turn*offset>=0))throw new AssertionError("offset yaw");
        }
        if(extended() && (maxTurn>=180 || lastBroken>earlyBroken+40))
            throw new AssertionError("excessive yaw or late roof collapse");
        if(suite && angle==0 && offset==0) cabin(v,shell);
        // Regression floors for this T15 fixture, not safety thresholds.
        if(compare && Math.round(speed*3.6)==64 && lastBroken<2)
            throw new AssertionError("single-link offset failure");
        if(suite && angle==0 && offset==0) for(String part:new String[]{"cab","cab_front","engine_bay","cab_pillar","cab_upper"}){
            double lo=99,hi=-99,front=0,back=0,top=-99;int fn=0,bn=0;
            for(var n:shell.world.nodes)if(part.equals(n.part)){lo=Math.min(lo,n.rest.x);hi=Math.max(hi,n.rest.x);top=Math.max(top,n.rest.y);}
            for(var n:shell.world.nodes)if(part.equals(n.part)){
                var p=n.position;double d=(n.targetX-p.x)*v.fwdX+(n.targetY-p.y)*v.fwdY+(n.targetZ-p.z)*v.fwdZ;
                if(n.rest.x==hi){front+=d;fn++;}if(n.rest.x==lo){back+=d;bn++;}
            }
            System.out.printf("CELL %d %s %.4f%n",row,part,front/fn-back/bn);
            if(part.equals("cab_pillar") || part.equals("cab_upper")) {
                double drop=0,leading=0,trailing=0;
                int nTop=0,nLead=0,nTrail=0;
                for(var n:shell.world.nodes) if(part.equals(n.part) && n.rest.y==top) {
                    double xShift=n.targetX-n.position.x,yShift=n.targetY-n.position.y,zShift=n.targetZ-n.position.z;
                    double d=xShift*v.fwdX+yShift*v.fwdY+zShift*v.fwdZ;
                    drop+=xShift*v.upX+yShift*v.upY+zShift*v.upZ;
                    nTop++;
                    if(n.rest.x==hi){leading+=d;nLead++;}
                    if(n.rest.x==lo){trailing+=d;nTrail++;}
                }
                double crush=leading/nLead-trailing/nTrail;
                System.out.printf("TOP %s %s axial=%.4f drop=%.4f%n",name,part,crush,drop/nTop);
                if(!Double.isFinite(crush+drop/nTop) || (speed>35 && !(front/fn-back/bn>0.01)))
                    throw new AssertionError("upper cab response");
            }
            if(speed>35 && part.equals("cab") && !(front/fn-back/bn>0.14))
                throw new AssertionError("insufficient longitudinal cab deformation");
        }
        if(column!=4 || centerMax>=0 || contacts==0 || deepest!=0.0)
            throw new AssertionError("missed or penetrated barrier");
        if(!compare && angle==0 && offset==0 && exit-x<0.05)throw new AssertionError("no reverse travel after crash");
    }
    // Local displacements relative to the instantaneous chassis pose.
    // Use the same outboard station on each side, not the worst node.
    private record Shift(double back,double down) {}
    private static Shift station(BcVehicle v,BcShell shell,String part,double x,int side) {
        SoftNode top=null;
        for(var n:shell.world.nodes) if(n.part.equals(part) && Math.abs(n.rest.x-x)<0.01
                && side*n.rest.z>0.70 && (top==null || n.rest.y>top.rest.y)) top=n;
        if(top==null || shell.world.detachedRoot(top.index)>=0)throw new AssertionError("missing station "+part);
        double dx=top.targetX-top.position.x,dy=top.targetY-top.position.y,dz=top.targetZ-top.position.z;
        return new Shift(dx*v.fwdX+dy*v.fwdY+dz*v.fwdZ,dx*v.upX+dy*v.upY+dz*v.upZ);
    }

    private void cabin(BcVehicle v,BcShell shell) {
        for(int side:new int[]{-1,1}){
            var foot=station(v,shell,"cab_front",0.95,side);
            var knee=station(v,shell,"cab_upper",0.80,side);
            var header=station(v,shell,"cab_pillar",0.55,side);
            var middle=station(v,shell,"cab_pillar",0.125,side);
            var rear=station(v,shell,"cab_pillar",-0.30,side);
            var seatBack=station(v,shell,"cab",-0.30,side);
            double t=0.43/0.775;
            double dx=knee.back-foot.back*(1-t)-header.back*t;
            double dy=knee.down-foot.down*(1-t)-header.down*t;
            double bend=(0.775*dx+0.40*dy)/Math.hypot(0.775,0.40);
            double sag=middle.down-(header.down+rear.down)/2;
            double intrusion=foot.back-seatBack.back;
            System.out.printf("CABIN %s side=%d bend=%.4f roofSag=%.4f cowlIntrusion=%.4f kneeBack=%.4f%n",
                    name,side,bend,sag,intrusion,knee.back);
            if(!Double.isFinite(bend+sag+intrusion) || (speed>35 && !(bend>0.004 && sag>0.010 && intrusion>0.05))
                    || (speed<15 && Math.abs(sag)>0.015)) throw new AssertionError("cab profile "+side);
        }
    }

    public static void main(String[] args)throws Exception{
        Locale.setDefault(Locale.ROOT);
        VnodoConfig.setConfigPath(Path.of(System.getProperty("vnodo.test.profile")));
        VnodoConfig.load();
        var cases=new BcBarrierTest[]{
            new BcBarrierTest(0,"140   FULL   SIDE",0,0,0,5,1,140),
            new BcBarrierTest(1,"140   62.5 mm   SIDE",0,0,-60,5,.0625,140),
            new BcBarrierTest(2,"100   LEFT   TOP",0,1,-60,5,1,100),
            new BcBarrierTest(3,"100   RIGHT   TOP",0,-1,-60,5,1,100),
            new BcBarrierTest(4,"80   +25 deg   TOP",25,0,0,5,1,80),
            new BcBarrierTest(5,"80   -25 deg   TOP",-25,0,0,5,1,80),
            new BcBarrierTest(6,"100   X=1024   SIDE",0,0,64,1024,.125,100),
            new BcBarrierTest(7,"100   X=-1M   SIDE",0,0,112,-1000000,.125,100),
            new BcBarrierTest(8,"50 RIGHT BROADSIDE",90,0,0,5,1,50),
            new BcBarrierTest(9,"50 LEFT BROADSIDE",-90,0,-60,5,.0625,50),
            new BcBarrierTest(10,"200 THIN WALL",0,0,0,5,.03125,200)
        };
        if(compare) cases=new BcBarrierTest[]{
            new BcBarrierTest(0,"50 LEFT 50%",0,1,0,5,1,50),
            new BcBarrierTest(1,"50 RIGHT 50%",0,-1,0,5,1,50),
            new BcBarrierTest(2,"64 LEFT 40%",0,1,0,5,1,64),
            new BcBarrierTest(3,"64 RIGHT 40%",0,-1,0,5,1,64),
            new BcBarrierTest(4,"140 LEFT 40%",0,1,0,5,1,140),
            new BcBarrierTest(5,"140 RIGHT 40%",0,-1,0,5,1,140)
        };
        if(suite) cases=new BcBarrierTest[]{
            new BcBarrierTest(0,"50 FULL SIDE",0,0,0,5,1,50),
            new BcBarrierTest(1,"50 LEFT 50%",0,1,0,5,1,50),
            new BcBarrierTest(2,"50 RIGHT 50%",0,-1,0,5,1,50),
            new BcBarrierTest(3,"64 LEFT 40%",0,1,0,5,1,64),
            new BcBarrierTest(4,"64 RIGHT 40%",0,-1,0,5,1,64),
            new BcBarrierTest(5,"32 POLE 75 deg",75,0,0,5,.254,32),
            new BcBarrierTest(6,"140 LEFT 40% EXTRA",0,1,0,5,1,140),
            new BcBarrierTest(7,"140 RIGHT 40% EXTRA",0,-1,0,5,1,140),
            new BcBarrierTest(8,"140 FULL EXTRA",0,0,0,5,1,140)
        };
        sheet=new BufferedImage(W*4,52+H*cases.length,BufferedImage.TYPE_INT_RGB);
        g=sheet.createGraphics();g.setRenderingHint(RenderingHints.KEY_ANTIALIASING,RenderingHints.VALUE_ANTIALIAS_ON);
        g.setColor(new Color(0x08111c));g.fillRect(0,0,sheet.getWidth(),sheet.getHeight());
        g.setColor(Color.WHITE);g.setFont(new Font("SansSerif",Font.BOLD,20));
        g.drawString("T15    /    BARRIER REPLAY     +X  →     km/h",16,33);
        g.setFont(new Font("SansSerif",Font.PLAIN,16));
        g.drawString("Node offset:   cyan < 5 cm      yellow 5–15 cm      red ≥ 15 cm       |       violet: tyre truss       |       grey: wall",620,33);
        for(var test:cases){
            try{test.run();}catch(AssertionError err){failures[failed++]=test.name+" "+err;}
        }
        g.dispose();
        ImageIO.write(sheet,"png",Path.of(System.getProperty("vnodo.sheet","build/barriers.png")).toFile());
        for(int i=0;i<failed;i++)System.out.println("FAIL "+failures[i]);
        if(failed>0)throw new AssertionError(failed+" barrier cases");
    }
}
