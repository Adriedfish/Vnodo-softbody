package com.bamng.core;

import com.google.gson.*;
import java.util.*;
import java.io.*;
import java.awt.*;
import java.awt.image.BufferedImage;
import java.util.zip.ZipFile;
import javax.imageio.ImageIO;
import org.joml.Matrix3f;
import org.joml.Vector3f;

/** CPU-only reporting skin. Load the user's installed dependency at test
 * time; no mesh assets in the jar. Inverse-distance interpolation is for
 * visualization only and does not feed the solver. */
class BcHeatSurface {
    static final int W=1800,H=1080;
    final BufferedImage image=new BufferedImage(W,H,BufferedImage.TYPE_INT_ARGB);
    final double[] depth=new double[W*H];
    final SoftNode[] nodes;
    final BcHeatHistory.Point[] points;
    final BcPairReplay.Truck truck;
    final double[] dist=new double[6];
    final int[] ids=new int[6];
    final Vector3f rest=new Vector3f(),fold=new Vector3f();
    final Matrix3f slope=new Matrix3f();
    final int[] palette=new int[1025];
    record Vertex(double x,double y,double z,double s){}

    BcHeatSurface(BcPairReplay.Truck truck,BcHeatHistory.Snapshot frame) {
        this.truck=truck;
        nodes=truck.w.nodeArray(); points=frame.pts();
        Arrays.fill(depth,Double.NEGATIVE_INFINITY);
        for(int i=0;i<=1024;i++)palette[i]=BcHeatHistory.heat(i*.1/1024).getRGB();
    }
    static JsonObject json(ZipFile z,String name)throws IOException {
        try(var stream=z.getInputStream(z.getEntry("assets/vettura/"+name));
            var reader=new InputStreamReader(stream,java.nio.charset.StandardCharsets.UTF_8)){
            return JsonParser.parseReader(reader).getAsJsonObject();
        }
    }
    Vertex project(double x,double y,double z,double strain) {
        double f=x-truck.v.comX,r=z-truck.v.comZ;
        return new Vertex(895+298*(-.8660254*f+.5*r),806-298*(.907*y-.2105*f-.3646*r),
                .4535*f+.421*y+.7855*r,strain);
    }
    Vertex bind(double right,double up,double forward,String bone) {
        Arrays.fill(dist,Double.POSITIVE_INFINITY);
        for(var n:nodes) {
            if(n.roadWheel() || points[n.index].lost())continue;
            // BcRegression.spawn has already rotated the authored frame
            // into the replay axes (+X forward, +Z right).
            double x=n.localX-forward,y=n.localY-up,z=n.localZ-right;
            double d=x*x+y*y+z*z;
            if(bone.equals(n.part))d*=.33;
            if(d>=dist[5])continue;
            int k=5;
            while(k>0 && d<dist[k-1]){dist[k]=dist[k-1];ids[k]=ids[k-1];k--;}
            dist[k]=d;ids[k]=n.index;
        }
        double sum=0,x=0,y=0,z=0,s=0;
        for(int i=0;i<6;i++){dist[i]=1/(.005+dist[i]);dist[i]*=dist[i];sum+=dist[i];}
        rest.set(right,up,-forward);fold.zero();slope.identity();
        for(int i=0;i<6;i++) {
            double weight=dist[i]/sum;
            var n=nodes[ids[i]];
            var p=points[n.index];
            x+=weight*(p.x()+forward-n.localX);
            y+=weight*(p.y()+up-n.localY);
            z+=weight*(p.z()+right-n.localZ);
            s+=weight*p.strain();
            truck.shell.folds.add(n.index,weight,rest,fold,slope);
        }
        return project(x-fold.z,y+fold.y,z+fold.x,s);
    }
    boolean material(String name){return !name.contains("glass");}
    void mesh(ZipFile z,String suffix,int wheel)throws IOException {
        String name="pickup_t15"+suffix;
        var pivots=new HashMap<String,JsonArray>();
        for(var entry:json(z,"geo/"+name+".geo.json").getAsJsonArray("minecraft:geometry").get(0)
                .getAsJsonObject().getAsJsonArray("bones")) {
            var b=entry.getAsJsonObject();
            pivots.put(b.get("name").getAsString(),b.getAsJsonArray("pivot"));
        }
        for(var entry:json(z,"meshes/"+name+".vxmesh.json").getAsJsonArray("parts")) {
            var p=entry.getAsJsonObject();
            String bone=p.get("bone").getAsString();
            if(!material(p.get("name").getAsString()))continue;
            var pivot=pivots.get(bone);
            var vertices=p.getAsJsonArray("vertices");
            Vertex[] mapped=new Vertex[vertices.size()];
            for(int i=0;i<mapped.length;i++){
                var q=vertices.get(i).getAsJsonArray();
                double r=q.get(0).getAsDouble()-pivot.get(0).getAsDouble()/16;
                double u=q.get(1).getAsDouble()+pivot.get(1).getAsDouble()/16;
                double f=-q.get(2).getAsDouble()-pivot.get(2).getAsDouble()/16;
                if(wheel<0)mapped[i]=bind(r,u,f,bone);
                else {
                    int h=12+34*wheel+32;
                    var v=truck.v;
                    mapped[i]=project((v.worldX(h)+v.worldX(h+1))*.5+f,
                            (v.worldY(h)+v.worldY(h+1))*.5+u,(v.worldZ(h)+v.worldZ(h+1))*.5+r,-1);
                }
            }
            for(var element:p.getAsJsonArray("faces")) {
                var f=element.getAsJsonArray();
                for(int i=2;i<f.size();i++)draw(mapped[f.get(0).getAsInt()],mapped[f.get(i-1).getAsInt()],mapped[f.get(i).getAsInt()]);
            }
        }
    }
    int shade(double strain,double light,double nx,double ny,double nz){
        int rgb=strain<0?0x6b7786:palette[Math.min(1024,(int)(strain*10240))];
        double gain=.42+.58*light;
        return ((int)(gain*(rgb>>16&255))<<16)|((int)(gain*(rgb>>8&255))<<8)|(int)(gain*(rgb&255));
    }
    void draw(Vertex a,Vertex b,Vertex c) {
        double x=b.x-a.x,y=b.y-a.y,z=298*(b.z-a.z),p=c.x-a.x,q=c.y-a.y,r=298*(c.z-a.z);
        double det=x*q-y*p;
        if(Math.abs(det)<.001)return;
        double nx=y*r-z*q,ny=z*p-x*r;
        double light=Math.abs((-.32*nx-.64*ny+.69*det)/Math.sqrt(nx*nx+ny*ny+det*det));
        int x1=Math.max(0,(int)Math.floor(Math.min(a.x,Math.min(b.x,c.x))));
        int y1=Math.max(0,(int)Math.floor(Math.min(a.y,Math.min(b.y,c.y))));
        int x2=Math.min(W-1,(int)Math.ceil(Math.max(a.x,Math.max(b.x,c.x))));
        int y2=Math.min(H-1,(int)Math.ceil(Math.max(a.y,Math.max(b.y,c.y))));
        for(int j=y1;j<=y2;j++)for(int i=x1;i<=x2;i++) {
            double u=((i-a.x)*q-(j-a.y)*p)/det,v=((j-a.y)*x-(i-a.x)*y)/det,w=1-u-v;
            if(Math.min(w,Math.min(u,v))< -1e-7)continue;
            double d=w*a.z+u*b.z+v*c.z;
            int k=j*W+i;
            if(d<=depth[k])continue;
            depth[k]=d;
            double strain=w*a.s+u*b.s+v*c.s;
            image.setRGB(i,j,0xff000000|shade(strain,light,nx,ny,det));
        }
    }
    void save(String file)throws Exception {
        truck.shell.folds.update(truck.w,truck.w.nodes.get(0).rest.y-truck.w.nodes.get(0).localY);
        Graphics2D g=image.createGraphics();
        g.setRenderingHint(RenderingHints.KEY_ANTIALIASING,RenderingHints.VALUE_ANTIALIAS_ON);
        g.setPaint(new GradientPaint(0,0,new Color(0xfafcff),0,H,new Color(0xdce7f0)));g.fillRect(0,0,W,H);
        try(var z=new ZipFile("libs/vettura-forge-1.20.1-1.2.9.jar")){
            for(var suffix:new String[]{"","_front","_chassis","_engine","_cab"})mesh(z,suffix,-1);
            for(int i=0;i<4;i++)mesh(z,"_wheel",i);
        }
        BcHeatHistory.text(g,55,61,34,BcHeatHistory.INK,"T15    /    140 km/h    /    Permanent deformation");
        BcHeatHistory.text(g,56,100,22,BcHeatHistory.MUTE,"Full overlap    •    Soft    •    30 s after contact    •    Interpolated skin");
        for(int i=0;i<540;i++){g.setColor(BcHeatHistory.heat(i/5400.0));g.drawLine(1185+i,44,1185+i,65);}
        for(int i=0;i<6;i++)BcHeatHistory.text(g,1175+106*i,95,19,BcHeatHistory.INK,(i*2)+(i==5?"%+":"%"));
        BcHeatHistory.text(g,55,1042,19,BcHeatHistory.MUTE,"Absolute permanent beam strain    /    length weighted    •    wheels excluded    •    glass hidden    •    diagnostic projection");
        g.dispose();
        ImageIO.write(image,"png",new File(file));
    }
}
