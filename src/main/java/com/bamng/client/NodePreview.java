package com.bamng.client;

import com.bamng.core.VehicleBody;
import org.joml.Quaternionf;
import org.joml.Vector3d;

import javax.imageio.ImageIO;
import java.awt.BasicStroke;
import java.awt.Color;
import java.awt.RenderingHints;
import java.awt.image.BufferedImage;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.time.LocalDateTime;
import java.time.format.DateTimeFormatter;
import java.util.ArrayList;
import java.util.Comparator;
import java.util.List;

/** A detached snapshot. The PNG worker never reads game or solver objects. */
public final class NodePreview {
    private record Point(double x, double y, double z, double shift) {}
    private record Beam(int a, int b, boolean broken) {}
    private final List<Point> points = new ArrayList<>();
    private final List<Beam> beams = new ArrayList<>();
    private static final int W=1024, H=600;

    public NodePreview(VehicleBody body, Quaternionf pose, double x, double y, double z) {
        var inverse = new Quaternionf(pose).normalize().conjugate();
        var p = new Vector3d();
        boolean[] detached = body.world.detachedMask();
        int[] map = new int[body.world.nodes.size()];
        java.util.Arrays.fill(map,-1);
        for (var n : body.world.nodes) {

            var v=n.position;
            inverse.transform(p.set(v.x-x,v.y-y,v.z-z));
            double shift=p.distance(inverse.transform(new Vector3d(n.targetX-x,n.targetY-y,n.targetZ-z)));
            if (Double.isFinite(p.x+p.y+p.z+shift)) {
                map[n.index]=points.size();
                points.add(new Point(p.x,p.y,p.z,shift));
            }
        }
        if (points.isEmpty()) throw new IllegalStateException("No finite shell nodes");
        for (var beam:body.world.beams) {
            int a=map[beam.a], b=map[beam.b];
            if (a>=0 && b>=0 && (detached==null || body.world.detachedRoot(beam.a)==body.world.detachedRoot(beam.b))) beams.add(new Beam(a,b,beam.broken));
        }
    }

    public int size() { return points.size(); }
    public int beamCount() { return beams.size(); }

    public Path save(Path dir) throws IOException {
        BufferedImage image = new BufferedImage(2*W,2*H,BufferedImage.TYPE_INT_RGB);
        var g=image.createGraphics();
        try {
            g.setColor(new Color(0x09131F));
            g.fillRect(0,0,2*W,2*H);
            g.setRenderingHint(RenderingHints.KEY_ANTIALIASING,RenderingHints.VALUE_ANTIALIAS_ON);
            for (int view=0;view<4;view++) {
                List<Point> projected=new ArrayList<>(points.size());
                double x0=Double.POSITIVE_INFINITY, y0=x0, x1=-x0, y1=-x0;
                for (Point p:points) {
                    // Model +X right, +Y up, -Z forward. Nose left in side and plan views.
                    double depth=0.8*p.x-0.6*p.z;
                    Point q=switch(view) {
                        case 0 -> new Point(0.6*p.x+0.8*p.z,0.8660254*p.y-0.5*depth,
                                0.5*p.y+0.8660254*depth,p.shift);
                        case 1 -> new Point(p.z,p.y,p.x,p.shift);
                        case 2 -> new Point(p.z,-p.x,p.y,p.shift);
                        default -> new Point(-p.x,p.y,-p.z,p.shift);
                    };
                    projected.add(q);
                    x0=Math.min(x0,q.x); y0=Math.min(y0,q.y);
                    x1=Math.max(x1,q.x); y1=Math.max(y1,q.y);
                }
                double scale=Math.min((W-104)/Math.max(0.01,x1-x0),(H-96)/Math.max(0.01,y1-y0));
                // Draw using snapshot indices before depth sorting the dots.
                int[] xs=new int[projected.size()], ys=new int[projected.size()];
                for (int i=0;i<projected.size();i++) {
                    Point q=projected.get(i);
                    xs[i]=(view%2)*W+W/2+(int)Math.round((q.x-(x0+x1)/2)*scale);
                    ys[i]=(view/2)*H+H/2-(int)Math.round((q.y-(y0+y1)/2)*scale);
                }
                g.setStroke(new BasicStroke(1.1f));
                g.setColor(new Color(90,174,214,62));
                for (Beam b:beams) if (!b.broken)
                    g.drawLine(xs[b.a],ys[b.a],xs[b.b],ys[b.b]);
                g.setStroke(new BasicStroke(1.8f,BasicStroke.CAP_BUTT,BasicStroke.JOIN_ROUND,
                        10,new float[]{5,5},0));
                g.setColor(new Color(255,65,76,195));
                for (Beam b:beams) if (b.broken)
                    g.drawLine(xs[b.a],ys[b.a],xs[b.b],ys[b.b]);
                projected.sort(Comparator.comparingDouble(Point::z));
                for (Point q:projected) {
                    int u=(view%2)*W+W/2+(int)Math.round((q.x-(x0+x1)/2)*scale);
                    int v=(view/2)*H+H/2-(int)Math.round((q.y-(y0+y1)/2)*scale);
                    g.setColor(new Color(q.shift>=0.15 ? 0xFF644A : q.shift>=0.05 ? 0xFFC35B : 0x64DFF1));
                    g.fillOval(u-4,v-4,8,8);
                }
            }
        } finally { g.dispose(); }
        Files.createDirectories(dir);
        String stamp=LocalDateTime.now().format(DateTimeFormatter.ofPattern("yyyyMMdd-HHmmss"));
        Path file=Files.createTempFile(dir,"nodes-"+stamp+"-",".png");
        try (var out=Files.newOutputStream(file)) {
            if (!ImageIO.write(image,"png",out)) throw new IOException("PNG writer missing");
        }
        return file;
    }
}
