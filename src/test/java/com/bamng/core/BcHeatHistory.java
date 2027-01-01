package com.bamng.core;

import java.awt.*;
import java.awt.image.BufferedImage;
import java.nio.file.*;
import java.util.*;
import java.util.List;
import javax.imageio.ImageIO;

/** Optional software-only report. Coordinates and permanent strain are sampled
 * from the same coupled simulation; no frame interpolation or assigned damage. */
public final class BcHeatHistory {
    static final int[] MARKS={0,20,60,100,200,500,3000,30000};
    record Point(double x,double y,double z,double strain,boolean wheel,boolean lost){}
    record Snapshot(int ms,int broken,Point[] pts,int[][] edges){}
    record Face(int a,int b,int c){}
    final List<Face> faces=new ArrayList<>();
    final List<Snapshot> frames=new ArrayList<>();
    final List<double[]> series=new ArrayList<>();
    double start=-1,peak;
    int tick;
    final BitSet failed=new BitSet();

    // Reconstruct boundary triangles only on complete Cartesian panel grids.
    // This is a reporting mesh, never inserted into the collision solver.
    void surface(SoftBodyWorld w) {
        Map<String,List<SoftNode>> parts=new TreeMap<>();
        for(var n:w.nodes) if(!n.roadWheel()) parts.computeIfAbsent(n.part,p->new ArrayList<>()).add(n);
        for(var nodes:parts.values()) {
            var xs=new TreeSet<Double>();var ys=new TreeSet<Double>();var zs=new TreeSet<Double>();
            for(var n:nodes){xs.add(n.rest.x);ys.add(n.rest.y);zs.add(n.rest.z);}
            int nx=xs.size(),ny=ys.size(),nz=zs.size();
            if(nx*ny*nz!=nodes.size() || nx<2 || ny<2 || nz<2)continue;
            int[] ids=new int[nodes.size()];
            for(var n:nodes) ids[(xs.headSet(n.rest.x).size()*ny+ys.headSet(n.rest.y).size())*nz+zs.headSet(n.rest.z).size()]=n.index;
            for(int i=0;i<nx;i++)for(int j=0;j<ny;j++)for(int k=0;k<nz;k++){
                int p=(i*ny+j)*nz+k;
                if((i==0||i==nx-1)&&j+1<ny&&k+1<nz)quad(ids,p,nz,1);
                if((j==0||j==ny-1)&&i+1<nx&&k+1<nz)quad(ids,p,ny*nz,1);
                if((k==0||k==nz-1)&&i+1<nx&&j+1<ny)quad(ids,p,ny*nz,nz);
            }
        }
    }
    void quad(int[] ids,int p,int u,int v) {
        faces.add(new Face(ids[p],ids[p+u],ids[p+v]));
        faces.add(new Face(ids[p+u+v],ids[p+v],ids[p+u]));
    }
    void sample(BcVehicle v,BcShell shell,double time) {
        var w=shell.world;
        double now=50*tick+time*1000;
        if(start<0 && shell.contactPart!=null)start=now;
        if(start<0)return;
        int ms=(int)Math.round(now-start);
        double nose=0,post=0,bed=0,roof=0;
        boolean[] lost=w.detachedMask();
        for(var n:w.nodes) {
            if(lost!=null && lost[n.index])continue;
            double x=n.targetX-n.position.x,y=n.targetY-n.position.y,z=n.targetZ-n.position.z;
            double delta=x*v.fwdX+y*v.fwdY+z*v.fwdZ;
            switch(n.part) {
                case "front_bumper" -> nose=Math.max(nose,delta);
                case "cab_pillar" -> {
                    post=Math.max(post,delta);
                    roof=Math.max(roof,x*v.upX+y*v.upY+z*v.upZ);
                }
                case "bed_floor" -> bed=Math.max(bed,-delta);
            }
        }
        peak=Math.max(peak,nose);
        int broken=w.damage.brokenBeamCount();
        if(broken!=failed.cardinality()) for(int i=0;i<w.beams.size();i++) {
            var beam=w.beams.get(i);
            if(!beam.broken || failed.get(i))continue;
            failed.set(i);
            System.out.printf(Locale.ROOT,"FRACTURE %.2fms beam=%d %s/%s%n",now-start,i,
                    w.nodes.get(beam.a).part,w.nodes.get(beam.b).part);
        }
        if(!Double.isFinite(nose+post+bed+roof+v.vx))throw new AssertionError("nonfinite history");
        series.add(new double[]{now-start,nose,post,bed,roof,broken,v.vx});
        // Use the closest measured slice to each target. Keep the actual
        // timestamp in the legend, with no invented intermediate states.
        if(frames.size()>=MARKS.length)return;
        int target=MARKS[frames.size()];
        boolean tickEnd=Math.abs(time-.05)<1e-6;
        if(ms<target && !(tickEnd && target-(now-start)<25 && ms>=80 && target<3000))return;
        double[] set=new double[w.nodes.size()],len=set.clone();
        int[][] edges=new int[broken+16][];
        int count=0;
        for(var b:w.beams) {
            if(b.broken) {
                if(count==edges.length)edges=Arrays.copyOf(edges,count*2);
                edges[count++]=new int[]{b.a,b.b};
            } else if(!"wheel".equals(b.region)) {
                double d=Math.abs(b.restLength-b.originalRestLength);
                set[b.a]+=d; set[b.b]+=d;
                len[b.a]+=b.originalRestLength; len[b.b]+=b.originalRestLength;
            }
        }
        Point[] pts=new Point[set.length];
        for(var n:w.nodes) {
            int i=n.index;
            pts[i]=new Point(n.position.x,n.position.y,n.position.z,set[i]/Math.max(len[i],1e-8),
                    n.roadWheel(),lost!=null&&lost[i]);
        }
        frames.add(new Snapshot(ms,broken,pts,Arrays.copyOf(edges,count)));
        System.out.printf(Locale.ROOT,"HISTORY %dms nose=%.3f post=%.3f bed=%.3f drop=%.3f broken=%d vx=%.3f%n",
                ms,nose,post,bed,roof,broken,v.vx);
    }

    static final Color INK=new Color(0x112a43),MUTE=new Color(0x4c6479);
    static final int[] palette={0x194fa4,0x00b9e5,0x12c990,0xe4dc43,0xff772c,0xd51638};
    static Color heat(double s) {
        double u=Math.min(5,Math.max(0,s*50));
        int i=Math.min(4,(int)u);
        Color a=new Color(palette[i]),b=new Color(palette[i+1]);
        double f=u-i;
        return new Color((int)(a.getRed()*(1-f)+b.getRed()*f),(int)(a.getGreen()*(1-f)+b.getGreen()*f),(int)(a.getBlue()*(1-f)+b.getBlue()*f));
    }
    static void text(Graphics2D g,int x,int y,int size,Color color,String s) {
        g.setColor(color);g.setFont(new Font("SansSerif",size>=18?Font.BOLD:Font.PLAIN,size));g.drawString(s,x,y);
    }
    void draw(Graphics2D dest,Snapshot snap,int x,int y,int width,int height,boolean iso) {
        var g=(Graphics2D)dest.create(x,y,width,height);
        g.setColor(Color.WHITE);g.fillRect(0,0,width,height);
        int n=snap.pts.length;
        int[] u=new int[n],v=new int[n];double[] depth=new double[n];
        double scale=width/(iso?6.45:5.75);
        for(int i=0;i<n;i++){
            var p=snap.pts[i];double a=5-p.x;
            u[i]=(int)(width*.085+scale*(iso?.89*a+.45*p.z:a));
            v[i]=(int)(height*.84-scale*(iso?.92*p.y+.19*a-.38*p.z:p.y));
            depth[i]=iso?-.41*a+.81*p.z+.42*p.y:p.z;
        }
        g.setColor(new Color(0xe6edf3));g.fillRect(0,0,(int)(width*.085),height);
        g.setColor(new Color(0xa4b7c4));g.drawLine((int)(width*.085),0,(int)(width*.085),height);
        var sorted=new ArrayList<>(faces);
        sorted.sort(Comparator.comparingDouble(f->depth[f.a]+depth[f.b]+depth[f.c]));
        for(var f:sorted) {
            int a=f.a,b=f.b,c=f.c;
            if(snap.pts[a].lost || snap.pts[b].lost || snap.pts[c].lost)continue;
            int[] xs={u[a],u[b],u[c]},ys={v[a],v[b],v[c]};
            g.setColor(heat((snap.pts[a].strain+snap.pts[b].strain+snap.pts[c].strain)/3));
            g.fillPolygon(xs,ys,3);
            g.setColor(new Color(15,46,78,70));g.drawPolygon(xs,ys,3);
        }
        for(int i=0;i<n;i++) {
            var p=snap.pts[i];if(p.lost || depth[i]<0 && !iso)continue;
            g.setColor(p.wheel?INK:heat(p.strain));
            int r=iso?4:2;g.fillOval(u[i]-r,v[i]-r,2*r,2*r);
        }
        g.setColor(new Color(0x7c1644));g.setStroke(new BasicStroke(1.6f));
        for(var edge:snap.edges) {
            int a=edge[0],b=edge[1];
            int mx=(u[a]+u[b])/2,my=(v[a]+v[b])/2;
            g.drawLine(mx-3,my-3,mx+3,my+3);g.drawLine(mx-3,my+3,mx+3,my-3);
        }
        text(g,12,24,18,INK,snap.ms+" ms");
        text(g,width-115,24,14,MUTE,snap.broken+" broken");
        g.dispose();
    }
    void save(String out) throws Exception {
        var image=new BufferedImage(1600,1160,BufferedImage.TYPE_INT_RGB);
        var g=image.createGraphics();
        g.setRenderingHint(RenderingHints.KEY_ANTIALIASING,RenderingHints.VALUE_ANTIALIAS_ON);
        g.setColor(new Color(0xeff4f8));g.fillRect(0,0,1600,1160);
        text(g,30,43,28,INK,"T15   /   140 km/h    •    Full overlap    /    Soft");
        text(g,30,71,16,MUTE,"Length-weighted absolute permanent strain in surviving beams   •   X = broken beam midpoint   •   t = first recorded contact");
        draw(g,frames.get(7),30,95,860,475,true);
        text(g,925,127,20,INK,"Permanent strain   /   panel grid");
        for(int i=0;i<600;i++){g.setColor(heat(i/6000.0));g.drawLine(930+i,148,930+i,168);}
        for(int i=0;i<=5;i++)text(g,926+119*i,191,15,INK,(i*2)+(i==5?"%+":"%"));
        text(g,925,234,20,INK,"Local displacement   /   mm");
        Color[] colors={new Color(0xd33840),new Color(0x194fa4),new Color(0x008671)};
        String[] labels={"Bumper","Pillar","Bed floor"};
        for(int j=0;j<3;j++)text(g,1005+j*173,262,16,colors[j],labels[j]);
        double height=Math.ceil(peak*5)/5;
        for(int i=0;i<=4;i++){
            int y=504-i*54;
            g.setColor(new Color(0xc0ceda));g.drawLine(985,y,1535,y);
            text(g,924,y+5,14,MUTE,""+Math.round(height*250*i));
        }
        for(int i=0;i<=5;i++)text(g,979+i*110,530,14,MUTE,""+(i*100));
        text(g,1510,553,14,MUTE,"ms");
        g.setStroke(new BasicStroke(3));
        for(int j=1;j<=3;j++){
            int x=-1,y=-1;g.setColor(colors[j-1]);
            for(double[] a:series) {
                if(a[0]>500)break;
                int xx=985+(int)(1.1*a[0]),yy=504-(int)(216*a[j]/height);
                if(x>=0)g.drawLine(x,y,xx,yy);
                x=xx;y=yy;
            }
        }
        for(int i=0;i<8;i++)draw(g,frames.get(i),30+388*(i%4),595+254*(i/4),376,241,false);
        text(g,30,1135,15,MUTE,"Vnodo    /    T15 lattice projection    •    world wall at left    •    timing rounded to nearest ms    •    displacement relative to moving frame");
        g.dispose();
        ImageIO.write(image,"png",Path.of(out+".png").toFile());
        try(var w=Files.newBufferedWriter(Path.of(out+".csv"))) {
            w.write("ms,nose_m,pillar_m,bed_m,roof_drop_m,broken,vx_m_s\n");
            for(var a:series)w.write(String.format(Locale.ROOT,"%.2f,%.7f,%.7f,%.7f,%.7f,%.0f,%.7f%n",a[0],a[1],a[2],a[3],a[4],a[5],a[6]));
        }
    }

    public static void main(String[] args)throws Exception {
        VnodoConfig.setConfigPath(Path.of("tools/soft.properties"));VnodoConfig.load();
        var road=new VoxelSnapshot();
        road.build(-6,-2,-8,9,6,8,(x,y,z,b)->y<0||x==5?1:0);
        var truck=new BcPairReplay.Truck(0,0,0,140/3.6);
        var history=new BcHeatHistory();
        history.surface(truck.w);
        if(history.faces.isEmpty())throw new AssertionError("empty panel mesh");
        for(int i=0;i<620 && history.frames.size()<MARKS.length;i++) {
            history.tick=i;
            truck.shell.simulation.tick(truck.v,truck.physics,road,0,0,0,0,0,truck.q,truck.prev,history::sample);
            if(!truck.v.kernel.finite()||!truck.shell.kernel.finite())throw new AssertionError("nonfinite");
        }
        if(history.frames.size()!=MARKS.length)throw new AssertionError("missing contact frames");
        history.save(args[0]);
        new BcHeatSurface(truck,history.frames.get(7)).save(args[0]+"-surface.png");
        double[] end=history.series.get(history.series.size()-1);
        double drift=0;
        for(var a:history.series)if(a[0]>=3000) {
            for(int i=1;i<=4;i++)drift=Math.max(drift,Math.abs(end[i]-a[i]));
            if(a[5]!=end[5])throw new AssertionError("delayed fracture");
        }
        System.out.printf(Locale.ROOT,"HISTORY max drift after 3s %.6f m, nose peak %.4f remaining %.4f%n",drift,history.peak,end[1]);
        if(drift>.01 || end[1]/history.peak<.65 || end[1]<.60 || end[4]<.04) throw new AssertionError("late recovery or drift");
    }
}
