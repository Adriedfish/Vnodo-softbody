package com.bamng.core;

/** Swept backstop on the load-bearing frame behind the crush lattice. */
public final class BcFrameContact {
    private final float[] x=new float[12], y=new float[12], z=new float[12];
    private final VoxelSnapshot.Hit hit=new VoxelSnapshot.Hit();
    private int quiet;
    private double xj,zj,wx,wy,wz,weight;
    private boolean responded;

    // Combine contacts within a force batch. Respond while the wheel and
    // rails are loading, before their stored spring energy launches the cab.
    void wall(double x,double y,double z,double jx,double jz) {
        if (responded) return;
        double w=Math.abs(jx)+Math.abs(jz);
        wx+=x*w; wy+=y*w; wz+=z*w; weight+=w;
        xj+=jx; zj+=jz;
    }

    public void resolveBatch(BcKernel k, VoxelSnapshot snap) {
        if (responded || weight<=0 || xj*xj+zj*zj<1e-10) return;
        double cx=wx/weight, cy=wy/weight, cz=wz/weight;
        // Individual tyre contacts already act on their own nodes. For the
        // frame reaction, sweep the nearby rails up to the tyre overhang.
        // Only rails that meet this same face share the stopping impulse.
        double norm=Math.hypot(xj,zj), nx=xj/norm, nz=zj/norm;
        double reach=k.wheels[0].radius;
        double mx=0,my=0,mz=0,total=0;
        double min=Double.POSITIVE_INFINITY,max=Double.NEGATIVE_INFINITY;
        double sx=0,sy=0,sz=0;
        // Integrate the supported length of each transverse member.
        // Using only its two ends puts every partial overlap on one rail.
        final int strips=16;
        for(int i=0;i<12;i+=2) for(int j=0;j<strips;j++) {
            double b=(j+0.5)/strips,a=1-b;
            double x=a*k.px[i]+b*k.px[i+1],z=a*k.pz[i]+b*k.pz[i+1];
            double gap=(cx-x)*nx+(cz-z)*nz;
            if (gap < -0.01 || gap>reach) continue;
            double rx=x+nx*gap, ry=a*k.py[i]+b*k.py[i+1], rz=z+nz*gap;
            if (!snap.isSolid(rx,ry,rz) || snap.road(rx,ry,rz,null)) continue;
            double w=(a*k.mass[i]+b*k.mass[i+1])*(1-Math.max(0,gap)/reach);
            double arm=rx*nz-rz*nx;
            min=Math.min(min,arm); max=Math.max(max,arm);
            sx+=w*arm*rx; sy+=w*arm*ry; sz+=w*arm*rz;
            mx+=rx*w; my+=ry*w; mz+=rz*w; total+=w;
        }
        if (total>0) {
            cx=mx/total; cy=my/total; cz=mz/total;
            // Resolve the normal load across the supported patch. Pressure
            // rises toward the loaded side and cannot pull on the free edge.
            double mass=0,center=0;
            for(int i=0;i<k.n;i++) {
                mass+=k.mass[i];
                center+=k.mass[i]*(k.px[i]*nz-k.pz[i]*nx);
            }
            double mean=cx*nz-cz*nx;
            double variance=(sx*nz-sz*nx)/total-mean*mean;
            if(variance>1e-9 && min<mean && mean<max) {
                double slope=Math.max(-1/(max-mean),Math.min(1/(mean-min),
                        (center/mass-mean)/variance));
                cx+=slope*(sx/total-mean*cx);
                cy+=slope*(sy/total-mean*cy);
                cz+=slope*(sz/total-mean*cz);
            }
        }
        var contact=new BcImpact(k,cx,cy,cz,-xj,0,-zj);
        if (Boolean.getBoolean("vnodo.test.trace") && contact.speed < -2)
            System.out.printf("batch %.3f/%.3f/%.3f J=%.1f/%.1f v=%.2f%n",cx,cy,cz,xj,zj,contact.speed);
        stop(contact,cx,cy,cz,-nx,-nz);
        responded=true;
    }

    double contactX,contactY,contactZ,normalX,normalZ,stopEnergy;
    private void stop(BcImpact contact,double px,double py,double pz,double nx,double nz) {
        if (!(contact.speed<0 && contact.inverseMass>0)) return;
        double work=contact.stopFrame(px,py,pz,nx,nz);
        // Use only the dominant impact. Secondary containment impulses must
        // not fund a second deformation at the same face.
        if (work>stopEnergy) {
            stopEnergy=work;
            stopTime=elapsed;
            contactX=px; contactY=py; contactZ=pz;
            double norm=Math.hypot(nx,nz);
            normalX=nx/norm; normalZ=nz/norm;
        }
    }

    // Elapsed truss integration time at the dominant contact.
    double elapsed,stopTime;
    double inX,inY,inZ;
    boolean hasSample;

    public void begin(BcKernel k) {
        double m=0, vx=0, vy=0, vz=0;
        for (int i=0;i<k.n;i++) {
            double mass=k.mass[i];
            m+=mass; vx+=mass*k.vx[i]; vy+=mass*k.vy[i]; vz+=mass*k.vz[i];
        }
        hasSample=m>0;
        if (hasSample) { inX=vx/m; inY=vy/m; inZ=vz/m; }
        stopEnergy=0;
        stopTime=elapsed=0;
        xj=zj=wx=wy=wz=weight=0;
        responded=false;
        System.arraycopy(k.px,0,x,0,12);
        System.arraycopy(k.py,0,y,0,12);
        System.arraycopy(k.pz,0,z,0,12);
    }

    public boolean resting(BcKernel k, VoxelSnapshot snap, double drive) {
        hasSample=false;
        double speed=k.maxSpeed();
        if (Math.abs(drive)>0.001 || speed>0.35) {
            quiet=0;
            return false;
        }
        double level=0;
        for (int w=0;w<4;w++) {
            int base=12+w*34, low=base;
            for (int i=base+1;i<base+32;i++) if (k.py[i]<k.py[low]) low=i;
            double bottom=k.py[low];
            if (w==0) level=bottom;
            double x=k.px[low], z=k.pz[low];
            if (Math.abs(level-bottom)>0.004 || !snap.isSolid(x,bottom-0.004,z)
                    || snap.isSolid(x,bottom+0.04,z)
                    || snap.road(x,bottom-0.004,z,null)) {
                quiet=0;
                return false;
            }
        }
        if (speed>0 && quiet<3) { quiet++; return false; }
        java.util.Arrays.fill(k.vx,0);
        java.util.Arrays.fill(k.vy,0);
        java.util.Arrays.fill(k.vz,0);
        return true;
    }

    public void finish(BcKernel k, VoxelSnapshot snap) {
        double cx=0, cz=0;
        double px=0,py=0,pz=0,weight=0;
        // Endpoints and midpoint of each cross-member.
        for (int i=0;i<12;i+=2) for (int s=0;s<=2;s++) {
            double a=0.5*s,b=1-a;
            double ox=x[i]*a+x[i+1]*b, oy=y[i]*a+y[i+1]*b, oz=z[i]*a+z[i+1]*b;
            double dx=k.px[i]*a+k.px[i+1]*b-ox, dy=k.py[i]*a+k.py[i+1]*b-oy,
                    dz=k.pz[i]*a+k.pz[i+1]*b-oz;
            if (!snap.sweep(ox,oy,oz,dx,dy,dz,hit) || (hit.axis!=1 && hit.axis!=3)) continue;
            double over=(hit.axis==1 ? dx : dz)*(1-hit.fraction);
            double w=Math.abs(over);
            px+=w*(ox+dx*hit.fraction); py+=w*(oy+dy*hit.fraction); pz+=w*(oz+dz*hit.fraction);
            weight+=w;
            if (hit.axis==1 && Math.abs(over)>Math.abs(cx)) cx=over;
            if (hit.axis==3 && Math.abs(over)>Math.abs(cz)) cz=over;
        }
        if (cx==0 && cz==0) return;
        stop(new BcImpact(k,px/weight,py/weight,pz/weight,-cx,0,-cz),
                px/weight,py/weight,pz/weight,-cx,-cz);
        for (int i=0;i<k.n;i++) {
            if (cx!=0) k.px[i]-=cx+Math.copySign(0.0001,cx);
            if (cz!=0) k.pz[i]-=cz+Math.copySign(0.0001,cz);
        }
    }
}
