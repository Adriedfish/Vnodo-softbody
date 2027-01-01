package com.bamng.core;

import java.util.ArrayList;
import org.joml.Vector3f;

/** Unilateral contact between folded layers. The T15 shell contains
 * overlapping authored panels, so do not repel all pairs of body nodes.
 * Only tie a sample to the next load-bearing cross section behind it.
 * There is no tensile reaction. Detached parts leave the contact graph.
 */
final class BcCrushContact {
    private record Pair(int outer,int inner,float gap,float radius2) {}
    private final Pair[] pairs;
    private final SoftBodyWorld body;
    private final double[] shape;
    private final VoxelSnapshot.Hit hit = new VoxelSnapshot.Hit();

    BcCrushContact(SoftBodyWorld world) {
        this.body=world;
        shape=new double[world.nodes.size()];
        var links=new ArrayList<Pair>();
        for (SoftNode a:world.nodes) {
            if (!"front_bumper".equals(a.part) && !"engine_bay".equals(a.part)) continue;
            SoftNode nearest=null;
            double best=Double.POSITIVE_INFINITY;
            for (SoftNode b:world.nodes) {
                if (!"engine_bay".equals(b.part) && !"cab_front".equals(b.part)) continue;
                double dx=a.rest.x-b.rest.x;
                if (dx<0.03 || dx>0.50) continue;
                double dy=a.rest.y-b.rest.y, dz=a.rest.z-b.rest.z;
                double d=dx*dx+dy*dy+dz*dz;
                if(d<best){nearest=b;best=d;}
            }
            if (nearest==null || best>0.36) continue;
            double length=a.rest.x-nearest.rest.x;
            double gap=Math.max(a.radius+nearest.radius,length*(1-T15Profile.deformLimit(a.part)));
            links.add(new Pair(a.index,nearest.index,(float)Math.min(length,gap),(float)(best+0.12)));
        }
        pairs=links.toArray(Pair[]::new);
    }

    /** Spread the frame reaction through the nearby mounts. Subtract the
     * mass-weighted mean to avoid braking the truck twice. Solve the kinetic
     * energy increment including pre-existing relative velocity. */
    double transfer(BcKernel k,boolean[] lost,BcFrameContact hit,double budget) {
        if (!(budget>0)) return 0;
        double m=0, weighted=0, nx=hit.normalX, nz=hit.normalZ;
        double nearest=Double.POSITIVE_INFINITY,center=0;
        for(int i=0;i<k.n;i++) {
            // Free panels already respond to their swept wall contacts.
            // Exclude them both from the mass average and the frame impulse.
            if (!body.nodes.get(i).anchored || k.carriedTire[i] || (lost!=null && lost[i]) || k.invMass[i]<=0) {
                shape[i]=Double.NaN;
                continue;
            }
            m+=k.mass[i];
            center+=k.mass[i]*((k.px[i]-hit.contactX)*nx+(k.pz[i]-hit.contactZ)*nz);
            double x=k.px[i]-hit.contactX,z=k.pz[i]-hit.contactZ;
            // Spread over the width of a rail pair rather than one vertex.
            double lateral=x*nz-z*nx;
            double cost=Math.max(0,x*nx+z*nz)+0.25*lateral*lateral;
            nearest=Math.min(nearest,cost);
            shape[i]=cost;
        }
        if(!Double.isFinite(nearest) || m<=0) return 0;
        // The chassis already receives the external yaw impulse. Remove
        // the rigid yaw component from the internal compression mode.
        double lateralSum=0, second=0, mixed=0;
        double span=Math.max(0.1,center/m-nearest);
        for(int i=0;i<k.n;i++) if(!Double.isNaN(shape[i])) {
            shape[i]=Math.max(0,1-Math.max(0,shape[i]-nearest)/span);
            weighted+=shape[i]*k.mass[i];
            double r=k.px[i]*nz-k.pz[i]*nx;
            lateralSum+=k.mass[i]*r;
            second+=k.mass[i]*r*r;
            mixed+=k.mass[i]*r*shape[i];
        }
        double mean=weighted/m, a=0,b=0;
        double variance=second-lateralSum*lateralSum/m;
        double rotation=variance>1e-9 ? (mixed-mean*lateralSum)/variance : 0;
        for(int i=0;i<k.n;i++) if(!Double.isNaN(shape[i])) {
            double s=shape[i]-=mean+rotation*(k.px[i]*nz-k.pz[i]*nx-lateralSum/m);
            a+=0.5*k.mass[i]*s*s;
            b+=k.mass[i]*s*(nx*k.vx[i]+nz*k.vz[i]);
        }
        if(a<1e-8) return 0;
        double scale=(Math.sqrt(b*b+4*a*budget)-b)/(2*a);
        // The integrated reaction cannot exceed the incoming normal impulse.
        double normal=Math.max(0,-hit.inX*nx-hit.inZ*nz);
        scale=Math.min(scale,normal*m/Math.max(1e-8,weighted));
        if(scale*(a*scale+b)<=0) return 0;
        for(int i=0;i<k.n;i++) if(!Double.isNaN(shape[i])) {
            k.vx[i]+=scale*shape[i]*nx;
            k.vz[i]+=scale*shape[i]*nz;
        }
        return scale*(a*scale+b);
    }

    void solve(BcKernel k,Vector3f axis,boolean[] lost,VoxelSnapshot snap) {
        float x=axis.x,y=axis.y,z=axis.z;
        for(Pair p:pairs) {
            int a=p.outer,b=p.inner;
            if(lost!=null && (lost[a] || lost[b])) continue;
            float dx=k.px[a]-k.px[b],dy=k.py[a]-k.py[b],dz=k.pz[a]-k.pz[b];
            float d=dx*x+dy*y+dz*z;
            if(d>=p.gap || dx*dx+dy*dy+dz*dz-d*d>p.radius2) continue;
            float wa=k.invMass[a],wb=k.invMass[b];
            if (wa+wb<=0) continue;
            float close=(k.vx[a]-k.vx[b])*x+(k.vy[a]-k.vy[b])*y+(k.vz[a]-k.vz[b])*z;
            float j=Math.max(0,-close)/(wa+wb);
            float outward=(p.gap-d)*wa/(wa+wb);
            outward=travel(k,a,snap,x,y,z,outward);
            float inward=travel(k,b,snap,-x,-y,-z,wb>0?p.gap-d-outward:0);
            k.px[a]+=x*outward; k.py[a]+=y*outward; k.pz[a]+=z*outward;
            k.px[b]-=x*inward; k.py[b]-=y*inward; k.pz[b]-=z*inward;
            k.vx[a]+=x*j*wa; k.vy[a]+=y*j*wa; k.vz[a]+=z*j*wa;
            k.vx[b]-=x*j*wb; k.vy[b]-=y*j*wb; k.vz[b]-=z*j*wb;
        }
    }

    private float travel(BcKernel k,int i,VoxelSnapshot snap,float x,float y,float z,float distance) {
        if(snap==null || distance<=0) return Math.max(0,distance);
        if(snap.sweep(k.px[i],k.py[i],k.pz[i],distance*x,distance*y,distance*z,hit))
            return (float)Math.max(0,distance*hit.fraction-0.0001);
        return distance;
    }
}
