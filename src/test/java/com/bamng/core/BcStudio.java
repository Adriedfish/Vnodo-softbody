package com.bamng.core;

import java.awt.*;
import java.awt.image.BufferedImage;

import java.nio.file.*;
import java.util.Locale;
import java.util.zip.ZipFile;
import javax.imageio.ImageIO;

/** Offline photographic plate, same node interpolation and folds as BcHeatSurface. */
public final class BcStudio extends BcHeatSurface {
    String part;
    BcStudio(BcPairReplay.Truck t,BcHeatHistory.Snapshot frame){super(t,frame);}
    @Override boolean material(String name){part=name;return true;}
    @Override Vertex project(double x,double y,double z,double strain){
        double f=x-truck.v.comX,r=z-truck.v.comZ;
        double h=.67*f+.7424*r;
        double k=10/(10-h*.956-.292*(y-1));
        return new Vertex(929+298*k*(-.7424*f+.67*r),465-298*k*(.956*(y-1)-.292*h),
                k*(.956*h+.292*(y-1)),strain);
    }
    static int channel(double n){return Math.min(255,Math.max(0,(int)n));}
    @Override int shade(double strain,double light,double x,double y,double z){
        double l=Math.copySign(1/Math.sqrt(x*x+y*y+z*z),z);
        x*=l;y*=l;z*=l;
        double top=Math.max(0,-y*.956+z*.292);
        double side=Math.max(0,.68*x-.56*y+.47*z);
        double strip=Math.exp(-Math.pow((top-.995)*42,2));
        double rim=Math.exp(-Math.pow((top-.67)*16,2));
        double gain=.38+.64*side+.17*light;
        int rgb=0x242528;
        double shine=4*top;
        if(part.contains("paint")){
            rgb=0xac2c30;shine=9*side+99*strip+36*rim+12*Math.pow(1-z,3);
            gain*=1-.5*strip;
        }else if(part.contains("glass")||part.contains("mirror")){rgb=0x222428;shine=10*top;}
        else if(part.contains("chrome")||part.contains("wheel_wheel")){rgb=0x949599;shine=60*top;}
        else if(part.contains("lamp_low")||part.contains("lamp_high")){rgb=0xffffff;shine=125;}
        else if(part.contains("amber")||part.contains("park")){rgb=0xf6921b;}
        else if(part.contains("steel"))rgb=0x626267;
        else if(part.contains("tire"))rgb=0x303031;
        else if(part.contains("rubber")||part.contains("trim"))rgb=0x141416;
        return channel((rgb>>16)*gain+shine)<<16|channel((rgb>>8&255)*gain+shine)<<8|channel((rgb&255)*gain+shine);
    }
    static Graphics2D graphics(BufferedImage b){
        Graphics2D g=b.createGraphics();
        g.setRenderingHint(RenderingHints.KEY_ANTIALIASING,RenderingHints.VALUE_ANTIALIAS_ON);
        g.setRenderingHint(RenderingHints.KEY_INTERPOLATION,RenderingHints.VALUE_INTERPOLATION_BICUBIC);
        return g;
    }
    void plate(Path dir,boolean banner)throws Exception{
        int w=banner?1680:1024,h=banner?840:1024;
        BufferedImage b=new BufferedImage(w,h,BufferedImage.TYPE_INT_RGB);
        Graphics2D g=graphics(b);
        g.setPaint(new GradientPaint(0,0,new Color(banner?0x1e2023:0x303338),0,h,new Color(0x101013)));
        g.fillRect(0,0,w,h);
        int cx=banner?1180:512,cy=banner?410:512;
        g.translate(cx,cy);
        double scale=banner?.575:.665;
        g.scale(scale,scale);
        g.setPaint(new RadialGradientPaint(0,0,1050,new float[]{0,.7f,1},new Color[]{Color.BLACK,new Color(0,0,0,175),new Color(0,0,0,0)}));
        g.rotate(-.19);g.scale(1,.38);g.translate(0,640);g.fillRect(-1100,-1100,2200,2200);
        g.translate(0,-640);g.scale(1,1/.38);g.rotate(.19);
        for(int i=-10;i<=10;i++){
            g.setComposite(AlphaComposite.SrcOver.derive(.004f));
            g.drawImage(image,-900+i*4,1130+i*6,1800,-1080,null);
        }
        g.setComposite(AlphaComposite.SrcOver);
        g.drawImage(image,-900,-540,null);
        g.dispose();
        if(banner){
            g=graphics(b);
            g.setColor(Color.WHITE);g.setFont(new Font("Arial",Font.PLAIN,113));
            g.drawString("V N O D O",98,432);
            g.setColor(new Color(0xff595d));g.setFont(new Font("Arial",Font.BOLD,27));
            g.drawString("S O F T   B O D Y   P H Y S I C S",104,506);
            g.setColor(new Color(0xb7b8bb));g.setFont(new Font("Arial",Font.PLAIN,22));
            g.drawString("0.72beta     /     T15     /     50 km/h",104,566);
            g.dispose();
        }
        ImageIO.write(b,"png",dir.resolve(banner?"preview.png":"cover.png").toFile());
    }
    public static void main(String[] args)throws Exception{
        Path dir=Files.createDirectories(Path.of(args[0]));
        VnodoConfig.setConfigPath(Path.of("tools/soft.properties"));VnodoConfig.load();
        var road=new VoxelSnapshot();
        road.build(-6,-2,-8,9,6,8,(x,y,z,b)->y<0||x==5?1:0);
        var t=new BcPairReplay.Truck(0,0,0,50/3.6);
        var history=new BcHeatHistory();
        history.surface(t.w);
        for(int i=0;i<100 && history.frames.size()<7;i++){
            history.tick=i;
            t.shell.simulation.tick(t.v,t.physics,road,0,0,0,0,0,t.q,t.prev,history::sample);
            if(!t.v.kernel.finite()||!t.shell.kernel.finite())throw new AssertionError();
        }
        var frame=history.frames.get(6);
        var studio=new BcStudio(t,frame);
        t.shell.folds.update(t.w,t.w.nodes.get(0).rest.y-t.w.nodes.get(0).localY);
        try(var z=new ZipFile("libs/vettura-forge-1.20.1-1.2.9.jar")){
            for(var suffix:new String[]{"","_front","_chassis","_engine","_cab"})studio.mesh(z,suffix,-1);
            for(int i=0;i<4;i++)studio.mesh(z,"_wheel",i);
        }
        for(int i=0;i<studio.depth.length;i++)if(!Double.isFinite(studio.depth[i]))studio.image.setRGB(i%W,i/W,0);
        studio.plate(dir,false);studio.plate(dir,true);
        try(var out=Files.newBufferedWriter(dir.resolve("50kmh.csv"))){
            out.write("ms,nose_m,pillar_m,bed_m,roof_drop_m,broken,vx_m_s\n");
            for(var a:history.series)out.write(String.format(Locale.ROOT,"%.2f,%.7f,%.7f,%.7f,%.7f,%.0f,%.7f%n",a[0],a[1],a[2],a[3],a[4],a[5],a[6]));
        }
    }
}
