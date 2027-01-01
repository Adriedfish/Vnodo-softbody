package com.bamng.core;

import org.joml.Vector3f;
import java.util.Arrays;

/** Sub-grid plate buckling. Beam shortening supplies the lost chord length.
 * Folds live in the undeformed model frame, so camera motion and elastic
 * oscillation cannot move the crease across the panel. */
public final class PanelFolds {
    private static final class Ridge {
        double x,y,z,ux,uy,uz,nx,ny,nz,span,height,bias,hardening;
    }
    private final Ridge[] ridges;
    private final Ridge[] at,secondary;
    private final double[] compression;
    private int count;

    public PanelFolds(SoftBodyWorld world) {
        ridges=new Ridge[world.beams.size()];
        at=new Ridge[world.nodes.size()];
        secondary=new Ridge[at.length];
        compression=new double[at.length];
    }

    public int count() { return count; }

    static boolean sheet(SoftBodyWorld world,SoftBeam b) {
        if (b.originalRestLength<0.075 || b.originalRestLength>0.85
                || "wheel".equals(b.region) || "latch".equals(b.region)) return false;
        SoftNode a=world.nodes.get(b.a), c=world.nodes.get(b.b);
        return !a.roadWheel() && !c.roadWheel() && !"engine_bay".equals(a.part)
                && !"engine_bay".equals(c.part) && !"spare_tire".equals(a.part)
                && !"spare_tire".equals(c.part);
    }

    public void update(SoftBodyWorld world,double baseY) {
        Arrays.fill(at,null);
        Arrays.fill(secondary,null);
        count=0;
        boolean[] lost=world.detachedMask();
        // Neighbouring plastic strain decides where the hinge localizes.
        // Reversing an edge reverses the bias, preserving the physical crest.
        Arrays.fill(compression,0);
        for (SoftBeam b:world.beams) {
            if (b.broken || b.restLength>=b.originalRestLength ||
                    (lost!=null && (lost[b.a] || lost[b.b])) || !sheet(world,b)) continue;
            double strain=1-b.restLength/b.originalRestLength;
            compression[b.a]+=strain;
            compression[b.b]+=strain;
        }
        for (int i=0;i<ridges.length;i++) {
            SoftBeam b=world.beams.get(i);
            double length=b.originalRestLength;
            double shortened=length-b.restLength;
            if (b.broken || shortened<0.012 || shortened<length*0.04 || !sheet(world,b)
                    || (lost!=null && (lost[b.a] || lost[b.b]))) continue;
            SoftNode a=world.nodes.get(b.a), c=world.nodes.get(b.b);
            double x=(a.rest.z+c.rest.z)*0.5, y=(a.rest.y+c.rest.y)*0.5-baseY,
                    z=-(a.rest.x+c.rest.x)*0.5;
            // Principal panel normal: lid/roof/floor, side or end sheet.
            double nx=0,ny=0,nz=0;
            if ("hood".equals(a.part) || "hood".equals(c.part) || y>1.45
                    || "bed_floor".equals(a.part)) ny=1;
            else if (Math.abs(x)>0.64) nx=Math.signum(x);
            else if (Math.abs(z)>1.5) nz=Math.signum(z);
            else continue;
            double dx=c.rest.z-a.rest.z, dy=c.rest.y-a.rest.y, dz=a.rest.x-c.rest.x;
            double offset=dx*nx+dy*ny+dz*nz;
            dx-=nx*offset; dy-=ny*offset; dz-=nz*offset;
            double axis=Math.sqrt(dx*dx+dy*dy+dz*dz);
            if (axis<0.6*length) continue; // through-thickness brace
            Ridge r=ridges[i];
            if (r==null) ridges[i]=r=new Ridge();
            r.x=x; r.y=y; r.z=z;
            r.nx=nx; r.ny=ny; r.nz=nz;
            r.ux=dx/axis; r.uy=dy/axis; r.uz=dz/axis;
            r.span=Math.max(0.10,axis*0.55);
            double ca=compression[b.a],cb=compression[b.b];
            r.bias=0.45*(cb-ca)/(ca+cb+0.04);
            // One compact crest and two return valleys. Integral f = 0,
            // Integrated squared slopes are 512/77 and 8.64380 for the
            // broad and sharp modes. Convex mixing bounds both by 8.65.
            // With sqrt(1+s²)<=1+s²/2,
            // bound the two half-waves using their harmonic mean span.
            double effectiveSpan=r.span*(1-r.bias*r.bias);
            double excess=Math.max(0,shortened-Math.max(0.012,0.04*length))*axis/length;
            // A fresh crease shares shortening with the broad shell dent.
            // Ease into buckling over a tenth of the projected member length.
            // Both the arc-length bound and the normal-slope guard remain
            // upper bounds, without a constant-height plateau at large strain.
            double limit=Math.min(0.08,0.32*r.span*(1-Math.abs(r.bias)));
            double fraction=excess/(excess+0.10*axis);
            double rise=Math.sqrt(excess*effectiveSpan/8.65);
            double strain=Math.min(1,excess/(0.30*axis));
            r.hardening=strain*strain*(3-2*strain);
            r.height=limit*fraction*Math.tanh(rise/limit);
            if (r.height<0.001) continue;
            attach(b.a,r);
            attach(b.b,r);
            count++;
        }
    }

    private void attach(int i,Ridge r) {
        if(at[i]==null || at[i].height<r.height) {
            secondary[i]=at[i]; at[i]=r;
        } else if(secondary[i]==null || secondary[i].height<r.height) secondary[i]=r;
    }

    /** Accumulate through the existing skin weights, no per-vertex allocations. */
    public void add(int node,double weight,Vector3f rest,Vector3f delta,org.joml.Matrix3f jacobian) {
        Ridge r=at[node];
        if (r==null || weight<=0) return;
        // Share relief between the two dominant creases at a junction.
        // Equal heights can swap rank without flipping the visible fold.
        Ridge s=secondary[node];
        if(s!=null) {
            double share=s.height*s.height/(r.height*r.height+s.height*s.height);
            addRidge(s,weight*share,rest,delta,jacobian);
            weight*=1-share;
        }
        addRidge(r,weight,rest,delta,jacobian);
    }

    private static void addRidge(Ridge r,double weight,Vector3f rest,Vector3f delta,org.joml.Matrix3f jacobian) {
        double x=rest.x-r.x,y=rest.y-r.y,z=rest.z-r.z;
        double t=(x*r.ux+y*r.uy+z*r.uz)/r.span;
        if (Math.abs(t)>=1) return;
        double depth=x*r.nx+y*r.ny+z*r.nz;
        double radial=Math.max(0,x*x+y*y+z*z-t*t*r.span*r.span-depth*depth);
        double edge=1-radial/0.09-depth*depth/0.0324;
        if (edge<=0) return;
        double axial=t*r.span;
        double side=t<r.bias ? 1+r.bias : 1-r.bias;
        t=(t-r.bias)/side;
        double gain=weight*r.height*edge*edge;
        double u=t*t, q=1-u;
        // As plastic shortening grows, a broad wave localizes into a
        // steeper hinge with closer return valleys. Both modes have zero
        // signed area and zero edge slope, even with asymmetric half-spans.
        double sharp=r.hardening;
        double q2=q*q,q4=q2*q2,q8=q4*q4;
        double profile=q2*((1-sharp)*(1-7*u)+sharp*q8*(1-23*u));
        double h=gain*profile;
        delta.add((float)(h*r.nx),(float)(h*r.ny),(float)(h*r.nz));
        // Include lateral falloff. The signed height may vanish at a steep
        // crossing, so deriving the normal from the displacement is unsafe.
        double along=-2*t*q*((1-sharp)*(9-21*u)+sharp*q8*(33-253*u))*gain/(r.span*side);
        double taper=-4*weight*r.height*edge*profile;
        float gx=(float)(along*r.ux+taper*(x-axial*r.ux-depth*r.nx)/0.09);
        float gy=(float)(along*r.uy+taper*(y-axial*r.uy-depth*r.ny)/0.09);
        float gz=(float)(along*r.uz+taper*(z-axial*r.uz-depth*r.nz)/0.09);
        // Tangent gradient on the sheet, holding skin weights constant.
        if (r.nx!=0) {
            jacobian.m10+=r.nx*gy; jacobian.m20+=r.nx*gz;
        } else if (r.ny!=0) {
            jacobian.m01+=r.ny*gx; jacobian.m21+=r.ny*gz;
        } else {
            jacobian.m02+=r.nz*gx; jacobian.m12+=r.nz*gy;
        }
    }
}
