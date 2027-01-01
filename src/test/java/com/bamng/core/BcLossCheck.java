package com.bamng.core;

public class BcLossCheck {
    private static double spread(BcDebris piece){
        if(!piece.update())throw new AssertionError("debris pose");
        double sum=0;
        for(var n:piece.nodes)sum+=piece.center.distanceSquared(n.position.x,n.position.y,n.position.z);
        return Math.sqrt(sum/piece.nodes.size());
    }
    private static void release(String part) {
        var q=new org.joml.Quaternionf();
        var body=BcRegression.spawn(q);
        var w=body.world;
        var shell=new BcShell(body);
        w.damage.addListener(new DamageGraph.Listener(){
            public void onBeamBroken(SoftBeam beam){T15Linkage.onBeamBroken(body,beam);}
        });
        var seam=w.beams.stream().filter(b->part.equals(w.nodes.get(b.a).part)
                !=part.equals(w.nodes.get(b.b).part)).toList();
        if(seam.isEmpty()) throw new AssertionError(part+" no seam");
        for(int i=0;i<seam.size()-1;i++) w.damage.recordKernelBreak(seam.get(i));
        w.damage.finishKernelBreaks();
        w.refreshDetachedAnchors();
        if(!w.debris().isEmpty() || !w.damage.parts.visible(part)) throw new AssertionError(part+" released early");
        w.damage.recordKernelBreak(seam.get(seam.size()-1));
        w.damage.finishKernelBreaks();
        w.refreshDetachedAnchors();
        var piece=w.debris().stream().filter(p->part.equals(p.part)).findFirst().orElseThrow(
                ()->new AssertionError(part+" not one intact island "+w.debris().size()));
        if(!part.equals("rear_bumper") && w.damage.parts.visible(part)) throw new AssertionError("missing loss event "+part);
        if(!piece.update() || piece.nodes.stream().anyMatch(n->n.anchored)) throw new AssertionError(part+" still welded");
        if(part.equals("rear_bumper") && piece.faces.isEmpty()) throw new AssertionError("missing bumper surface");
        // Release a metre above the floor, including parts which normally
        // start in contact. The chassis stays fixed while the fragment falls.
        for(var n:piece.nodes){n.position.y+=1.0;n.previous.set(n.position);}
        double start=piece.center.y+1.0;
        double radius=spread(piece);
        var snap=new VoxelSnapshot();
        snap.build(-6,-3,-6,6,5,6,(x,y,z,boxes)->y<0 ? VoxelSnapshot.FULL : VoxelSnapshot.EMPTY);
        var previous=new org.joml.Quaternionf(q);
        boolean touched=false;
        for(int j=0;j<80;j++) {
            shell.carry(0,0,0,q,q,previous,snap);
            shell.step(0.05,80,snap);
            double low=piece.nodes.stream().mapToDouble(n->n.position.y).min().orElseThrow();
            if(!Double.isFinite(low) || low< -0.02) throw new AssertionError(part+" floor penetration");
            if(low<0.005) touched=true;
            if(j==23) System.out.printf("DROP t=1.2 %s low=%.4f touched=%b%n",part,low,touched);
        }
        if(!piece.update()) throw new AssertionError("nonfinite debris");
        double bottom=piece.nodes.stream().mapToDouble(n->n.position.y).min().orElseThrow();
        System.out.printf("DROP %s count=%d start=%.3f end=%.3f bottom=%.4f%n",part,piece.nodes.size(),start,piece.center.y,bottom);
        if(!touched || bottom < -0.02 || bottom>0.08 || piece.center.y>=start-0.7)
            throw new AssertionError(part+" ground contact");
        if(!w.debris().contains(piece) || Math.abs(spread(piece)-radius)>0.05*radius)
            throw new AssertionError(part+" lost released shape");
        // Parent motion after release must not drag a grounded island.
        double px=piece.center.x;
        shell.carry(1,0,0,q,q,previous,snap);
        if(!piece.update() || Math.abs(piece.center.x-px)>1e-5)throw new AssertionError("dragged debris");
        w.reset();
        if(!w.debris().isEmpty() || w.detachedMask()!=null || w.nodes.stream().anyMatch(n->n.anchored!=n.baseAnchored))
            throw new AssertionError("repair "+part);
    }

    public static void main(String[] args) {
        for(String part:new String[]{"hood","door_l","door_r","tailgate","rear_bumper","wheel_fl"}) release(part);
        var b=BcRegression.spawn(new org.joml.Quaternionf());
        b.world.damage.addListener(new DamageGraph.Listener() {
            public void onBeamBroken(SoftBeam beam) { T15Linkage.onBeamBroken(b,beam); }
        });
        var mount=b.world.beams.stream().filter(b::isT15HoodMount).findFirst().orElseThrow();
        b.world.damage.recordKernelBreak(mount);
        b.world.damage.finishKernelBreaks();
        if (b.world.damage.brokenBeamCount()!=1 || !b.world.damage.parts.visible("hood"))
            throw new AssertionError("one weld cascaded");
        System.out.println("CHECK isolated weld OK");
        for(String name:new String[]{"hood","door_l","door_r"}) {
            b.world.damage.breakGroupHard(name);
            System.out.println("CHECK "+name+" "+b.world.damage.brokenGroups()+" "+b.world.damage.brokenBeamCount());
        }
    }
}
