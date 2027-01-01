package com.bamng.core;

import java.awt.*;
import java.awt.image.BufferedImage;
import java.util.*;
import org.joml.Matrix3f;
import org.joml.Vector3f;

/** Material-coordinate cuts through the post-crash skin displacement field.
 * Fixed endpoint weights isolate the fold from binding and rigid movement. */
public final class BcMetalCheck {
    public static void main(String[] args) {
        // Prescribed displacements, zero inverse mass. Hold a coupon open,
        // unload into compression, then reload past the remaining capacity.
        var k=new BcKernel(2,1);
        k.beamB[0]=1; k.rest[0]=1; k.spring[0]=1000;
        k.deform[0]=100; k.strength[0]=1000;
        k.tensileLimit=new float[]{1.25f}; k.tearDamage=new float[1];
        k.maxRest=new float[]{1.15f}; k.minRest=new float[]{.85f}; k.workLeft=new float[]{0};
        k.px[1]=1.4f;
        for(int i=0;i<8;i++)k.substep(.000625f);
        float partial=k.tearDamage[0];
        if(k.broken[0] || Math.abs(partial-.5f)>.001)throw new AssertionError("premature failure");
        k.px[1]=.95f;
        for(int i=0;i<16;i++)k.substep(.000625f);
        if(k.tearDamage[0]!=partial)throw new AssertionError("unload");
        k.px[1]=1.4f;
        for(int i=0;i<9;i++)k.substep(.000625f);
        if(!k.broken[0])throw new AssertionError("failed to tear");
        var body=BcRegression.spawn(new org.joml.Quaternionf());
        var f=new PanelFolds(body.world);
        f.update(body.world,body.baseY);
        if(f.count()!=0)throw new AssertionError("pristine");
        int checked=0;
        for(var b:body.world.beams) {
            var a=body.world.nodes.get(b.a); var c=body.world.nodes.get(b.b);
            if(!"hood".equals(a.part)||!"hood".equals(c.part)||!PanelFolds.sheet(body.world,b))continue;
            double length=b.originalRestLength;
            b.restLength=length*.7;
            f.update(body.world,body.baseY);
            b.restLength=length;
            if(f.count()!=1)continue;
            var p=new Vector3f().set((a.rest.z+c.rest.z)/2,(a.rest.y+c.rest.y)/2-body.baseY,-(a.rest.x+c.rest.x)/2);
            var u=new Vector3f().set(c.rest.z-a.rest.z,0,a.rest.x-c.rest.x);
            double span=Math.max(.1,.55*u.length()),budget=(.3*length-Math.max(.012,.04*length))*u.length()/length;
            u.normalize();
            double prev=0,arc=0,area=0,min=0,max=0;
            var point=new Vector3f();
            for(int i=0;i<=1000;i++) {
                sample(f,b.a,b.b,point.set(p).fma((float)(span*(.002*i-1)),u));
                if(i>0)arc+=Math.hypot(.002*span,d.y-prev);
                prev=d.y; area+=d.y*.002*span;
                min=Math.min(min,d.y);max=Math.max(max,d.y);
            }
            if(arc-2*span>budget+1e-6 || Math.abs(area)>1e-6 || !(min<0 && max>0))
                throw new AssertionError("fold length or balance");
            if(++checked==12)break;
        }
        if(checked==0)throw new AssertionError("no hood sections");
        System.out.println("METAL OK sections="+checked+" partial="+partial);
    }

    private record Cut(int a,int b,String name,Vector3f center,Vector3f axis,Vector3f normal,float peak) {}
    private static final Vector3f d=new Vector3f();
    private static final Matrix3f j=new Matrix3f();

    private static void sample(PanelFolds f,int a,int b,Vector3f p) {
        d.zero(); j.identity();
        f.add(a,.5,p,d,j); f.add(b,.5,p,d,j);
        if (!d.isFinite() || !j.isFinite()) throw new AssertionError("nonfinite section");
    }

    static void sections(VehicleBody body,BcShell shell,double speed,String file) {
        var best=new TreeMap<String,Cut>();
        for(var beam:body.world.beams) {
            if (beam.broken || beam.restLength>=beam.originalRestLength || !PanelFolds.sheet(body.world,beam)) continue;
            var a=body.world.nodes.get(beam.a);var b=body.world.nodes.get(beam.b);
            if(!Objects.equals(a.part,b.part))continue;
            var p=new Vector3f().set((a.rest.z+b.rest.z)/2,(a.rest.y+b.rest.y)/2-body.baseY,-(a.rest.x+b.rest.x)/2);
            var u=new Vector3f().set(b.rest.z-a.rest.z,b.rest.y-a.rest.y,a.rest.x-b.rest.x);
            sample(shell.folds,beam.a,beam.b,p);
            int dim=d.maxComponent();
            float peak=Math.abs(d.get(dim));
            if(peak<.001 || best.containsKey(a.part) && best.get(a.part).peak>=peak)continue;
            var n=new Vector3f().setComponent(dim,1);
            u.setComponent(dim,0);
            if (u.length()<.04)continue;
            best.put(a.part,new Cut(beam.a,beam.b,a.part,p,u.normalize(),n,peak));
        }
        var rows=best.values().stream().sorted(Comparator.comparingDouble(Cut::peak).reversed()).limit(6).toList();
        if(rows.isEmpty()) throw new AssertionError("no compressed panel");
        var img=new BufferedImage(1080,82+rows.size()*135,BufferedImage.TYPE_INT_RGB);
        var g=img.createGraphics();
        g.setRenderingHint(RenderingHints.KEY_ANTIALIASING,RenderingHints.VALUE_ANTIALIAS_ON);
        g.setColor(new Color(0x0c1824));g.fillRect(0,0,1080,img.getHeight());
        g.setFont(new Font("SansSerif",Font.BOLD,22));g.setColor(Color.WHITE);
        g.drawString(String.format(Locale.ROOT,"T15    /    %.0f km/h    /    permanent fold sections",3.6*speed),24,34);
        g.setFont(new Font("SansSerif",Font.PLAIN,15));
        g.drawString("Model axes   /   fixed 50:50 beam weights   /   horizontal grid 100 mm   /   vertical grid 40 mm   /   relief only",24,61);
        int y=147;float error=0;
        for(var r:rows) {
            g.setColor(new Color(0x24394a));
            for(int x=238;x<=1038;x+=100)g.drawLine(x,y-60,x,y+60);
            for(int k=-1;k<=1;k++)g.drawLine(238,y+40*k,1038,y+40*k);
            int py=y;float low=0,high=0;
            Vector3f p=new Vector3f(),v=new Vector3f();
            for(int i=-400;i<=400;i++) {
                p.set(r.center).fma(i*.001f,r.axis);
                sample(shell.folds,r.a,r.b,p);
                float h=d.dot(r.normal);
                low=Math.min(low,h);high=Math.max(high,h);
                float slope=j.transform(r.axis,v).sub(r.axis).dot(r.normal);
                sample(shell.folds,r.a,r.b,p.fma(.0001f,r.axis));
                float right=d.dot(r.normal);
                sample(shell.folds,r.a,r.b,p.fma(-.0002f,r.axis));
                float left=d.dot(r.normal);
                error=Math.max(error,Math.abs(slope-(right-left)/.0002f));
                int cy=y-Math.round(h*1000);
                g.setColor(h>=0?new Color(0x4bd8cb):new Color(0xffac66));
                if(i>-400)g.drawLine(637+i,py,638+i,cy);
                py=cy;
            }
            g.setColor(Color.WHITE);g.drawString(r.name+"   "+ "XYZ".charAt(r.normal.maxComponent()),24,y-13);
            g.drawString(String.format(Locale.ROOT,"%+.1f .. %+.1f mm",low*1000,high*1000),24,y+12);
            System.out.printf(Locale.ROOT,"SECTION %s nodes=%d/%d min=%.5f max=%.5f%n",r.name,r.a,r.b,low,high);
            y+=135;
        }
        g.dispose();
        System.out.println("SECTION max derivative error="+error);
        if(!(error<.01f))throw new AssertionError("section gradient");
        try {javax.imageio.ImageIO.write(img,"png",new java.io.File(file));}
        catch(java.io.IOException e){throw new java.io.UncheckedIOException(e);}
    }
}
