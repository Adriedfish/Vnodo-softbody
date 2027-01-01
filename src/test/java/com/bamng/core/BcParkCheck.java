package com.bamng.core;

import org.joml.Quaternionf;

public final class BcParkCheck {
    public static void main(String[] args) {
        var box=new com.antaurora.vettura.vehicle.VehicleLayout.Box(-2,2,-1,1,0,1);
        for(float pitch:new float[]{-0.5f,0.5f,0,1.57f}) {
            var pose=new Quaternionf().rotationYXZ(0.7f,pitch,0.3f);
            var out=new java.util.ArrayList<net.minecraft.world.phys.AABB>();
            BcTiltBoxes.append(box,pose,10,20,30,out);
            if (out.size()!=(pitch==1.57f ? 32 : 384)) throw new AssertionError("tilt subdivision "+out.size());
            for(int i=-2;i<=2;i+=4) for(int j=-1;j<=1;j+=2) for(int k=0;k<=1;k++){
                var p=pose.transform(new org.joml.Vector3f(j,k,-i));
                if(out.stream().noneMatch(a->a.inflate(1e-5).contains(10+p.x,20+p.y,30+p.z)))
                    throw new AssertionError("uncovered corner");
            }
        }
        var out=new java.util.ArrayList<net.minecraft.world.phys.AABB>();
        BcTiltBoxes.append(box,new Quaternionf(),0,0,0,out);
        if(out.size()!=1)throw new AssertionError("axis aligned split");
        var pose=new Quaternionf().rotationY(.72f);
        for(int size:new int[]{250,125,500}) {
            out.clear();
            if(VnodoConfig.boxMillimeters()!=size)throw new AssertionError("resolution");
            BcTiltBoxes.append(box,pose,0,0,0,out);
            int expected=Math.min(384,(4000/size)*(2000/size));
            if(out.size()!=expected)throw new AssertionError("yaw count "+out.size());
            for(int i=-40;i<=40;i++) for(int j=-20;j<=20;j++) {
                var p=pose.transform(new org.joml.Vector3f(j*.05f,.5f,i*.05f));
                boolean hit=false;
                for(var b:out) if(b.minX-1e-5<=p.x && b.maxX+1e-5>=p.x &&
                        b.minZ-1e-5<=p.z && b.maxZ+1e-5>=p.z && b.minY<=p.y && b.maxY>=p.y) {hit=true;break;}
                if(!hit)throw new AssertionError("hole "+p);
            }
            System.out.printf("PASS AABB %d mm cells=%d samples=3321%n",size,out.size());
            VnodoConfig.cycleBoxSize();
        }
        System.out.println("CHECK tilted box corners OK");
        for (String part:new String[]{"none","hood","door_l","wheel_fr"}) check(part);
    }
    private static void check(String part) {
        var q=new Quaternionf();
        var body=BcRegression.spawn(q);
        var shell=new BcShell(body);
        var snap=new VoxelSnapshot();
        snap.build(-5,-3,-5,5,3,5,(x,y,z,b)->y<0?1:0);
        var field = new VnodoCollisionField(body,com.antaurora.vettura.vehicle.VehicleLayout.T15);
        if (!part.equals("none")) {
            body.world.damage.breakGroupHard(part);
            body.world.refreshDetachedAnchors();
        }
        int slept=0,visible=0,detached=0;
        boolean[] mask=body.world.detachedMask();
        for (var n:body.world.nodes) {
            if (mask!=null && mask[n.index]) detached++;
            else if (n.part.equals(part)||n.group0.equals(part)) visible++;
        }
        for (var n:body.world.nodes) n.position.x=n.targetX+0.2;
        field.update(q);
        for (int j=1;j<field.field().length;j+=3)
            if (Math.abs(field.field()[j]-0.2)>1e-5) throw new AssertionError("stale cell "+j);
        for (var n:body.world.nodes) n.position.x=n.targetX;
        for (int tick=0;tick<90;tick++) {
            shell.carry(0,0,0,q,q,new Quaternionf(),snap);
            shell.step(0.05,80,snap);
            if (tick>=60 && shell.solvedSubsteps==0) slept++;
        }
        if (slept==0) throw new AssertionError("never settled "+part);
        shell.carry(0,0,0,q,q,new Quaternionf().rotationX(0.1f),snap);
        shell.step(0.05,80,snap);
        if (shell.solvedSubsteps==0) throw new AssertionError("did not wake "+part);
        System.out.printf("CHECK parked part=%s detached=%d visible=%d asleep=%d/30 speed=%.4f rms=%.4f hit=%s broken=%d%n",
                part,detached,visible,slept,shell.maxSpeed,shell.rmsSpeed,shell.contactPart,body.world.damage.brokenBeamCount());
    }
}
