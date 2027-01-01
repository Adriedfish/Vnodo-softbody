package com.bamng.core;

import org.joml.Matrix3d;
import org.joml.Vector3d;

/** Instantaneous response to an impulse at a world-space point. Uses the
 * current node masses and positions, including products of inertia. */
public final class BcImpact {
    private final BcKernel k;
    private final Vector3d origin=new Vector3d(), linear=new Vector3d(), angular=new Vector3d();
    public final double speed, inverseMass;

    public BcImpact(BcKernel k,double x,double y,double z,double nx,double ny,double nz) {
        this.k=k;
        double m=0;
        for (int i=0;i<k.n;i++) {
            m+=k.mass[i];
            origin.add((double)k.mass[i]*k.px[i],(double)k.mass[i]*k.py[i],(double)k.mass[i]*k.pz[i]);
        }
        origin.div(m);
        double xx=0,yy=0,zz=0,xy=0,xz=0,yz=0;
        for (int i=0;i<k.n;i++) {
            double a=k.px[i]-origin.x,b=k.py[i]-origin.y,c=k.pz[i]-origin.z,w=k.mass[i];
            xx+=w*(b*b+c*c); yy+=w*(c*c+a*a); zz+=w*(a*a+b*b);
            xy-=w*a*b; xz-=w*a*c; yz-=w*b*c;
        }
        var inertia=new Matrix3d(xx,xy,xz,xy,yy,yz,xz,yz,zz);
        linear.set(nx,ny,nz).normalize();
        var arm=new Vector3d(x,y,z).sub(origin).cross(linear);
        if (inertia.determinant()>1e-9) inertia.invert().transform(arm,angular);
        linear.div(m);
        inverseMass=1/m+arm.dot(angular);
        // Work conjugate velocity, including the angular component.
        double v=0;
        Vector3d dv=new Vector3d();
        for (int i=0;i<k.n;i++) {
            unit(i,dv);
            v+=k.mass[i]*dv.dot(k.vx[i],k.vy[i],k.vz[i]);
        }
        speed=v;
    }

    private void unit(int i,Vector3d dv) {
        dv.set(angular).cross(k.px[i]-origin.x,k.py[i]-origin.y,k.pz[i]-origin.z).add(linear);
    }

    public void apply(double j) {
        if (!Double.isFinite(j) || j==0) return;
        Vector3d dv=new Vector3d();
        for(int i=0;i<k.n;i++){
            unit(i,dv);
            k.vx[i]+=j*dv.x; k.vy[i]+=j*dv.y; k.vz[i]+=j*dv.z;
        }
    }

    // The skin supplies a bounded impulse, so solve friction against the
    // post-normal slip without increasing that measured normal impulse.
    void slide(double x,double y,double z,double nx,double nz,double normalJ) {
        if(normalJ<=0 || k.muS<=0)return;
        var t=new BcImpact(k,x,y,z,-nz,0,nx);
        double need=Math.abs(t.speed)/t.inverseMass;
        double jt=need<=k.muS*normalJ ? need : Math.min(need,k.muK*normalJ);
        t.apply(-Math.copySign(jt,t.speed));
    }

    /** Simultaneous horizontal contact. Return the normal-only share of
     * energy loss, excluding frictional heat from the crush budget. */
    double stopFrame(double x,double y,double z,double nx,double nz) {
        if (!(speed<0 && inverseMass>0)) return 0;
        double base=-speed/inverseMass;
        BcImpact tangent=new BcImpact(k,x,y,z,-nz,0,nx);
        Vector3d r=new Vector3d(x,y,z).sub(origin);
        double cross=new Vector3d(angular).cross(r).add(linear)
                .dot(new Vector3d(-nz,0,nx).normalize());
        double slip=tangent.speed+cross*base;
        double effective=tangent.inverseMass-cross*cross/inverseMass;
        double jt=0,jn=base;
        if (effective>1e-12 && Math.abs(slip)>1e-8) {
            jt=-slip/effective;
            jn=base-cross*jt/inverseMass;
            if (Math.abs(jt)>k.muS*jn) {
                double direction=-Math.copySign(k.muK,slip);
                double divisor=inverseMass+direction*cross;
                jn=divisor>1e-12 ? -speed/divisor : base;
                jt=divisor>1e-12 ? direction*jn : 0;
            }
        }
        apply(jn);
        if (jt!=0) tangent.apply(jt);
        return -0.5*speed*base;
    }

    public void stop(double limit) {
        if (speed<0) apply(Math.min(limit,-speed/inverseMass));
    }
}
