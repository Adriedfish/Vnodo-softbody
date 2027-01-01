package com.bamng.core;

import com.antaurora.vettura.vehicle.VehicleLayout;
import java.util.List;
import net.minecraft.world.phys.AABB;
import org.joml.Matrix3d;
import org.joml.Quaternionfc;

// Vettura local coordinates are (right, up, -forward).
public final class BcTiltBoxes {
    // Split only axes whose projection creates empty corners in a world AABB.
    // An axis-aligned box already fits exactly and needs no tessellation.
    private static int divisions(double span,double step,double x,double y,double z) {
        double major=Math.max(Math.abs(x),Math.max(Math.abs(y),Math.abs(z)));
        return major>.99999 ? 1 : Math.min(64,Math.max(1,(int)Math.ceil(span/step)));
    }

    public static void append(VehicleLayout.Box box, Quaternionfc q, double x, double y, double z, List<AABB> out) {
        Matrix3d m = new Matrix3d().set(q);
        double length = Math.abs(box.f1()-box.f0()), width = Math.abs(box.r1()-box.r0());
        double height=Math.abs(box.y1()-box.y0());
        double step=VnodoConfig.boxMillimeters()*.001;
        int nf=divisions(length,step,m.m20,m.m21,m.m22);
        int nr=divisions(width,step,m.m00,m.m01,m.m02);
        int nh=divisions(height,step,m.m10,m.m11,m.m12);
        // Bound allocations for a single large, rolled authored volume.
        // Always repartition the entire volume, never truncate the last row.
        while(nf*nr*nh>384) {
            if(nf>=nr && nf>=nh) nf--;
            else if(nr>=nh) nr--;
            else nh--;
        }
        double f=length/(2*nf),r=width/(2*nr),h=height/(2*nh);
        double dx = Math.abs(m.m00)*r + Math.abs(m.m10)*h + Math.abs(m.m20)*f;
        double dy = Math.abs(m.m01)*r + Math.abs(m.m11)*h + Math.abs(m.m21)*f;
        double dz = Math.abs(m.m02)*r + Math.abs(m.m12)*h + Math.abs(m.m22)*f;
        for (int i=0; i<nf; i++) for (int j=0; j<nr; j++) for(int k=0;k<nh;k++) {
            double up=Math.min(box.y0(),box.y1())+(2*k+1)*h;
            double right = Math.min(box.r0(),box.r1())+(2*j+1)*r;
            double forward = Math.min(box.f0(),box.f1())+(2*i+1)*f;
            double cx = x + m.m00*right + m.m10*up - m.m20*forward;
            double cy = y + m.m01*right + m.m11*up - m.m21*forward;
            double cz = z + m.m02*right + m.m12*up - m.m22*forward;
            out.add(new AABB(cx-dx,cy-dy,cz-dz,cx+dx,cy+dy,cz+dz));
        }
    }
}
