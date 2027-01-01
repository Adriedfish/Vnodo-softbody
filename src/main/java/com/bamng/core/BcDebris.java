package com.bamng.core;

import java.util.*;
import org.joml.*;

/** Renderable islands, rebuilt only when the connection graph changes. */
public final class BcDebris {
    public final List<SoftNode> nodes=new ArrayList<>();
    public final List<SoftTriangle> faces=new ArrayList<>();
    public String part;
    private SoftNode a,b,d;
    private Quaterniond local;
    public final Vector3d center=new Vector3d();
    public final Quaterniond rotation=new Quaterniond();

    public static List<BcDebris> collect(SoftBodyWorld world) {
        if(world.detachedMask()==null) return List.of();
        Map<Integer,BcDebris> groups=new LinkedHashMap<>();
        for(var n:world.nodes){
            int root=world.detachedRoot(n.index);
            if(root>=0) groups.computeIfAbsent(root,k->new BcDebris()).nodes.add(n);
        }
        for(var face:world.triangles){
            int root=world.detachedRoot(face.a);
            if(root>=0 && root==world.detachedRoot(face.b) && root==world.detachedRoot(face.c)
                    && !face.broken) groups.get(root).faces.add(face);
        }
        for(var group:groups.values()) group.bind(world);
        return List.copyOf(groups.values());
    }

    private void bind(SoftBodyWorld world){
        if(faces.isEmpty() && nodes.size()>=3) gridFaces(world);
        a=nodes.get(0);
        part=a.part;
        // A partial panel must never draw the complete vehicle part.
        int count=0;
        for(var n:world.nodes) if(a.part.equals(n.part)) count++;
        if(count!=nodes.size() || nodes.stream().anyMatch(n->!a.part.equals(n.part))) part=null;
        double best=1e-10;
        for(var n:nodes){
            double len=offset(n,true).lengthSquared();
            if(len>best){best=len;b=n;}
        }
        if(b==null) return;
        best=1e-10;
        for(var n:nodes){
            double area=offset(b,true).cross(offset(n,true)).lengthSquared();
            if(area>best){best=area;d=n;}
        }
        if(d!=null) local=basis(true).conjugate();
    }

    // The profile lattice often has no collision triangles. Recover its
    // exterior panel quads, never bridge two parts or detached components.
    private void gridFaces(SoftBodyWorld world){
        record Key(String part, double x,double y,double z){}
        var grid=new HashMap<Key,SoftNode>();
        var axes=new HashMap<String,List<TreeSet<Double>>>();
        for(var n:nodes) {
            var p=n.rest;
            grid.put(new Key(n.part,p.x,p.y,p.z),n);
            var xyz=axes.computeIfAbsent(n.part,k->List.of(new TreeSet<>(),new TreeSet<>(),new TreeSet<>()));
            xyz.get(0).add(p.x);xyz.get(1).add(p.y);xyz.get(2).add(p.z);
        }
        for(var n:nodes) for(int i=0;i<3;i++){
            int j=(i+1)%3,k=(i+2)%3;
            double[] p={n.rest.x,n.rest.y,n.rest.z};
            var xyz=axes.get(n.part);
            if(p[i]!=xyz.get(i).first() && p[i]!=xyz.get(i).last()) continue;
            Double u=xyz.get(j).higher(p[j]),v=xyz.get(k).higher(p[k]);
            if(u==null || v==null || u-p[j]>0.9 || v-p[k]>0.9) continue;
            double prev=p[j];
            p[j]=u; var b=grid.get(new Key(n.part,p[0],p[1],p[2]));
            p[k]=v; var c=grid.get(new Key(n.part,p[0],p[1],p[2]));
            p[j]=prev; var d=grid.get(new Key(n.part,p[0],p[1],p[2]));
            if(b==null || c==null || d==null) continue;
            var first=new SoftTriangle(n.index,b.index,c.index);
            var second=new SoftTriangle(n.index,c.index,d.index);
            first.updateGeometry(world.nodeArray());second.updateGeometry(world.nodeArray());
            faces.add(first);faces.add(second);
        }
    }

    private Vector3d offset(SoftNode n,boolean rest){
        if(rest) return new Vector3d(n.rest.z-a.rest.z,n.rest.y-a.rest.y,a.rest.x-n.rest.x);
        return new Vector3d(n.position.x-a.position.x,n.position.y-a.position.y,n.position.z-a.position.z);
    }

    private Quaterniond basis(boolean rest){
        var x=offset(b,rest);
        var z=new Vector3d(x).cross(offset(d,rest));
        if(z.lengthSquared()<1e-12) return null;
        x.normalize();z.normalize();
        return new Quaterniond().setFromNormalized(new Matrix3d(x,new Vector3d(z).cross(x),z));
    }

    private Vector3d[] rest,previousError;
    private final Quaterniond fit=new Quaterniond(),increment=new Quaterniond();
    private final Vector3d[] cov={new Vector3d(),new Vector3d(),new Vector3d()};
    private final Vector3d[] axes={new Vector3d(),new Vector3d(),new Vector3d()};
    private final Vector3d shift=new Vector3d(),cross=new Vector3d(),goal=new Vector3d();

    // Sparse panel grids have unconstrained folding modes after the mounts
    // fail. Fit the shape at separation, including any permanent damage.
    // Only the non-rigid residual is damped. Translation and spin remain free.
    void support(BcKernel k,double dt) {
        if(nodes.size()<3)return;
        shift.zero();
        double mass=0;
        for(int n=0;n<nodes.size();n++){
            int i=nodes.get(n).index;
            double m=k.mass[i];
            shift.add(m*k.px[i],m*k.py[i],m*k.pz[i]);mass+=m;
        }
        if(mass<=0)return;
        shift.div(mass);
        if(rest==null){
            rest=new Vector3d[nodes.size()];previousError=new Vector3d[nodes.size()];
            for(int n=0;n<nodes.size();n++){
                int i=nodes.get(n).index;
                rest[n]=new Vector3d(k.px[i],k.py[i],k.pz[i]).sub(shift);
                previousError[n]=new Vector3d();
            }
        }
        for(var column:cov)column.zero();
        for(int n=0;n<nodes.size();n++){
            int i=nodes.get(n).index;
            goal.set(k.px[i],k.py[i],k.pz[i]).sub(shift).mul(k.mass[i]);
            cov[0].fma(rest[n].x,goal);
            cov[1].fma(rest[n].y,goal);
            cov[2].fma(rest[n].z,goal);
        }
        // Incremental polar rotation, with the preceding substep as seed.
        for(int iter=0;iter<5;iter++){
            fit.transformPositiveX(axes[0]);fit.transformPositiveY(axes[1]);fit.transformPositiveZ(axes[2]);
            cross.zero();
            double trace=0;
            for(int j=0;j<3;j++) {
                trace+=axes[j].dot(cov[j]);
                cross.add(axes[j].cross(cov[j],goal));
            }
            double angle=cross.length()/(java.lang.Math.abs(trace)+1e-12);
            if(angle<1e-8)break;
            cross.normalize();
            fit.premul(increment.rotationAxis(java.lang.Math.min(angle,0.25),cross.x,cross.y,cross.z)).normalize();
        }
        for(int n=0;n<nodes.size();n++){
            int i=nodes.get(n).index;
            fit.transform(rest[n],goal).add(shift).sub(k.px[i],k.py[i],k.pz[i]);
            var old=previousError[n];
            double stiffness=90000*k.mass[i],damping=240*k.mass[i]/dt;
            k.extX[i]+=stiffness*goal.x+damping*(goal.x-old.x);
            k.extY[i]+=stiffness*goal.y+damping*(goal.y-old.y);
            k.extZ[i]+=stiffness*goal.z+damping*(goal.z-old.z);
            old.set(goal);
        }
    }

    public boolean update(){
        center.zero();
        for(var n:nodes) center.add(n.position.x,n.position.y,n.position.z);
        center.div(nodes.size());
        if(local!=null){
            var pose=basis(false);
            if(pose!=null) rotation.set(pose).mul(local).normalize();
        }
        return center.isFinite() && rotation.isFinite();
    }
}
