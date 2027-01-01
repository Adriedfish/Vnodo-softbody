package com.bamng.core;

import java.util.ArrayList;
import com.antaurora.vettura.road.RoadShape;

/**
 * P2: per-tick block collision snapshot (Beamcraft's VoxelSnapshot idea, our
 * own code).  Every tick the client fills it once for the blocks around each
 * vehicle; the 2000 Hz substeps then query {@link #isSolid} instead of going
 * back to the Minecraft world.
 *
 * <p>Each cached block is one of: EMPTY, FULL (unit cube) or BOXES (the block's
 * collision shape boxes, block-local 0..1).  Keys are block positions.  The
 * map is an open-addressing long table (no boxing): a tick does up to 78000
 * =isSolid queries at 100 substeps.</p>
 */
public final class VoxelSnapshot {
    public static final byte EMPTY = 0;
    public static final byte FULL = 1;
    public static final byte BOXES = 2;
    private static final byte ROAD = 3;
    private boolean roads, partialBoxes;
    // Upper bound in world coordinates. Most shell nodes never reach a
    // terrain-only snapshot. Avoid hashing them on every integration step.
    private double ceiling=Double.NEGATIVE_INFINITY;
    // Hash collisions only raise the bound. They cannot hide an obstacle.
    private final double[] columnTop=new double[256];
    private static int column(int x,int z) {return (x&15)|((z&15)<<4);}
    private void include(int x,int z,double top) {
        int idx=column(x,z);
        columnTop[idx]=Math.max(columnTop[idx],top);
        ceiling=Math.max(ceiling,top);
    }
    boolean above(double y) { return y+oy>ceiling; }
    // Cache entries always use world block coordinates. Only the active
    // integration call can query them through a translated integer grid.
    private int ox,oy,oz;
    void localTo(BcVehicle v){
        ox=v.baseX;oy=v.baseY;oz=v.baseZ;
    }
    void worldSpace(){ox=oy=oz=0;}
    private record Road(RoadShape[] layers, boolean base) {
        RoadShape at(double x,double z) {
            for (RoadShape s:layers) if (s.keeps(x,z)) return s;
            return base ? RoadShape.FLAT_FULL : null;
        }
    }

    public int cacheRoad(int x,int y,int z,RoadShape[] layers,boolean base) {
        if (size*2>=keys.length) grow();
        put(key(x,y,z),ROAD,new Road(layers,base));
        roads=true;
        double top=base?1:0;
        for (RoadShape s:layers)
            top=Math.max(top,Math.max(Math.max(s.height(0,0),s.height(1,0)),Math.max(s.height(0,1),s.height(1,1))));
        include(x,z,y+top);
        return ROAD;
    }

    public static final class Surface {
        public double height,nx,ny,nz;
    }

    // RoadShape can rise to two blocks. Sample its real top and bottom
    // without converting a Vettura ramp into vertical voxel columns.
    public boolean road(double x,double y,double z,Surface out) {
        if (!roads) return false;
        int i=(int)Math.floor(x), j=(int)Math.floor(y), l=(int)Math.floor(z);
        double u=x-i,v=z-l;
        for (int by=j;by>=j-1;by--) {
            long key=key(i+ox,by+oy,l+oz);
            int slot=mix(key)&mask;
            while(keys[slot]!=EMPTY_KEY && keys[slot]!=key) slot=(slot+1)&mask;
            if (states[slot]!=ROAD) continue;
            RoadShape s=((Road)boxes[slot]).at(u,v);
            if (s==null) continue;
            double h=by+s.height(u,v);
            if (y>=h || y<by+s.bottom(u,v)) continue;
            if (out!=null) {
                double a=s.height(0,0), b=s.height(1,0), c=s.height(1,1), d=s.height(0,1);
                double sx=u>=v?b-a:c-d, sz=u>=v?c-b:d-a;
                double inv=1/Math.sqrt(1+sx*sx+sz*sz);
                out.height=h;
                out.nx=-sx*inv; out.ny=inv; out.nz=-sz*inv;
            }
            return true;
        }
        return false;
    }

    /** Block source used while filling the snapshot (Minecraft BlockState in game, a lambda in probes). */
    public interface Source {
        /**
         * @return EMPTY / FULL / BOXES; for BOXES append 6 floats per box
         *         (local x0,y0,z0,x1,y1,z1, all in 0..1) to {@code boxes}.
         */
        int block(int x, int y, int z, ArrayList<float[]> boxes);
    }

    private static final long EMPTY_KEY = Long.MIN_VALUE;

    private long[] keys = new long[2048];
    private byte[] states = new byte[2048];
    private Object[] boxes = new Object[2048];
    private int mask = 2047;
    private int size;
    private final ArrayList<float[]> scratch = new ArrayList<>();
    private int queried;

    public VoxelSnapshot() {
        java.util.Arrays.fill(columnTop,Double.NEGATIVE_INFINITY);
        java.util.Arrays.fill(this.keys, EMPTY_KEY);
    }

    public static long key(int x, int y, int z) {
        return ((long) (x & 0x1FFFFFF) << 37) | ((long) (y & 0x7FF) << 26) | (z & 0x3FFFFFF);
    }

    private static int mix(long k) {
        k ^= k >>> 33;
        k *= 0xff51afd7ed558ccdL;
        k ^= k >>> 33;
        return (int) k;
    }

    public void clear() {
        roads=false; partialBoxes=false; ceiling=Double.NEGATIVE_INFINITY;
        java.util.Arrays.fill(columnTop,Double.NEGATIVE_INFINITY);
        java.util.Arrays.fill(this.keys, EMPTY_KEY);
        java.util.Arrays.fill(this.states, EMPTY);
        java.util.Arrays.fill(this.boxes, null);
        this.size = 0;
        this.queried = 0;
    }

    public int cellCount() {
        return this.size;
    }

    public int queried() {
        return this.queried;
    }

    private void grow() {
        long[] oldKeys = this.keys;
        byte[] oldStates = this.states;
        Object[] oldBoxes = this.boxes;
        int cap = oldKeys.length * 2;
        this.keys = new long[cap];
        this.states = new byte[cap];
        this.boxes = new Object[cap];
        java.util.Arrays.fill(this.keys, EMPTY_KEY);
        this.mask = cap - 1;
        this.size = 0;
        for (int i = 0; i < oldKeys.length; i++) {
            if (oldKeys[i] != EMPTY_KEY) {
                this.put(oldKeys[i], oldStates[i], oldBoxes[i]);
            }
        }
    }

    private void put(long k, byte state, Object boxList) {
        int slot = mix(k) & this.mask;
        while (this.keys[slot] != EMPTY_KEY && this.keys[slot] != k) {
            slot = (slot + 1) & this.mask;
        }
        if (this.keys[slot] == EMPTY_KEY) {
            this.keys[slot] = k;
            this.size++;
        }
        if (state==BOXES) partialBoxes=true;
        this.states[slot] = state;
        this.boxes[slot] = boxList;
    }

    public boolean hasCache(int x, int y, int z) {
        long k = key(x, y, z);
        int slot = mix(k) & this.mask;
        while (this.keys[slot] != EMPTY_KEY) {
            if (this.keys[slot] == k) {
                return true;
            }
            slot = (slot + 1) & this.mask;
        }
        return false;
    }

    public void cacheBlock(int x, int y, int z, int state, float[] boxes) {
        if (this.size * 2 >= this.keys.length) {
            this.grow();
        }
        if (state==FULL) include(x,z,y+1.0);
        if (state==BOXES && boxes!=null)
            for(int n=4;n<boxes.length;n+=6) include(x,z,y+(double)boxes[n]);
        this.put(key(x, y, z), (byte) state, boxes);
    }

    /** Fill every block in the inclusive box that is not cached yet. */
    public void build(int minX, int minY, int minZ, int maxX, int maxY, int maxZ, Source source) {
        for (int x = minX; x <= maxX; x++) {
            for (int y = minY; y <= maxY; y++) {
                for (int z = minZ; z <= maxZ; z++) {
                    if (hasCache(x, y, z)) {
                        continue;
                    }
                    this.scratch.clear();
                    int state = source.block(x, y, z, this.scratch);
                    if (state==ROAD) continue;
                    float[] flat = null;
                    if (state == BOXES && !this.scratch.isEmpty()) {
                        flat = new float[this.scratch.size() * 6];
                        int p = 0;
                        for (float[] b : this.scratch) {
                            System.arraycopy(b, 0, flat, p, 6);
                            p += 6;
                        }
                    } else if (state != FULL) {
                        state = EMPTY;
                    }
                    cacheBlock(x, y, z, state, flat);
                }
            }
        }
    }

    /** Is the world point inside any cached solid block? */
    public boolean isSolid(double x, double y, double z) {
        if (above(y)) return false;
        int bx = (int) Math.floor(x);
        int bz = (int) Math.floor(z);
        if (y+oy>columnTop[column(bx+ox,bz+oz)]) return false;
        if (roads && road(x,y,z,null)) return true;
        int by = (int) Math.floor(y);
        long k = key(bx+ox, by+oy, bz+oz);
        int slot = mix(k) & this.mask;
        this.queried++;
        while (this.keys[slot] != EMPTY_KEY) {
            if (this.keys[slot] == k) {
                byte state = this.states[slot];
                if (state == EMPTY || state==ROAD) {
                    return false;
                }
                if (state == FULL) {
                    return true;
                }
                float[] b = (float[]) this.boxes[slot];
                if (b == null) {
                    return false;
                }
                float lx = (float) (x - bx);
                float ly = (float) (y - by);
                float lz = (float) (z - bz);
                for (int i = 0; i + 5 < b.length; i += 6) {
                    if (lx >= b[i] && lx <= b[i + 3] && ly >= b[i + 1] && ly < b[i + 4]
                            && lz >= b[i + 2] && lz <= b[i + 5]) {
                        return true;
                    }
                }
                return false;
            }
            slot = (slot + 1) & this.mask;
        }
        return false;
    }

    // Actual upper face of the box containing a tread point. A path or
    // farmland ends at 15/16, even though its voxel ends at the next integer.
    double topAt(double x,double y,double z) {
        int i=(int)Math.floor(x),j=(int)Math.floor(y),l=(int)Math.floor(z);
        if (!partialBoxes) return j+1.0;
        long k=key(i+ox,j+oy,l+oz);
        int slot=mix(k)&mask;
        while(keys[slot]!=EMPTY_KEY && keys[slot]!=k) slot=(slot+1)&mask;
        if (states[slot]!=BOXES) return j+1.0;
        float[] b=(float[])boxes[slot];
        float u=(float)(x-i),v=(float)(y-j),w=(float)(z-l);
        double top=Double.NaN;
        for(int n=0;b!=null && n+5<b.length;n+=6) {
            if (u<b[n] || u>b[n+3] || v<b[n+1] || v>b[n+4] || w<b[n+2] || w>b[n+5]) continue;
            if (!(top>=j+(double)b[n+4])) top=j+(double)b[n+4];
        }
        return top;
    }

    // Only a supported, exposed tread-height seam can be ridden over.
    // A thin barrier, isolated ledge or stacked wall remains a side hit.
    boolean groundSeam(Hit hit,double x,double y,double z,double dx,double dy,double dz) {
        if ((hit.axis!=1 && hit.axis!=3) || !hit.fullFootprint) return false;
        double h=hit.top;
        if(h-(y+dy*hit.fraction)>0.063) return false;
        double u=x+dx*hit.fraction, w=z+dz*hit.fraction;
        double a=hit.axis==1?Math.copySign(0.0001,dx):0;
        double b=hit.axis==3?Math.copySign(0.0001,dz):0;
        return isSolid(u-a,h-0.063,w-b) && !isSolid(u-a,h+0.0001,w-b)
                && !isSolid(u+a,h+0.0001,w+b);
    }

    /** First entering face of a carried point, including thin shapes and
     * one-block walls crossed entirely within a tick. Reuse one per shell. */
    public static final class Hit {
        double top;
        boolean fullFootprint;
        public double nx,ny,nz;
        private void road(Road road,int i,int j,int l,double x,double y,double z,
                          double dx,double dy,double dz) {
            for (RoadShape s:road.layers) {
                double a=s.height(0,0), b=s.height(1,0), c=s.height(1,1), d=s.height(0,1);
                for (int side=0;side<2;side++) {
                    double sx=side==0?b-a:c-d, sz=side==0?c-b:d-a;
                    double closing=sx*dx+sz*dz-dy;
                    if (closing<=1e-10) continue;
                    double t=(y-j-a-sx*(x-i)-sz*(z-l))/closing;
                    if (t<0 || t>fraction) continue;
                    double u=x+dx*t-i,v=z+dz*t-l;
                    if (u<0 || u>1 || v<0 || v>1 || (side==0?u<v:u>v)
                            || road.at(u,v)!=s || s.height(u,v)<=s.bottom(u,v)) continue;
                    fraction=t; axis=4;
                    ny=1/Math.sqrt(1+sx*sx+sz*sz);
                    nx=-sx*ny; nz=-sz*ny;
                }
            }
        }
        public int axis;
        public double fraction;

        private void box(double x, double y, double z, double dx, double dy, double dz,
                         double x0, double y0, double z0, double x1, double y1, double z1) {
            if ((dx == 0 && (x < x0 || x >= x1)) || (dy == 0 && (y < y0 || y >= y1))
                    || (dz == 0 && (z < z0 || z >= z1))) return;
            double ax = dx == 0 ? Double.NEGATIVE_INFINITY : ((dx > 0 ? x0 : x1) - x) / dx;
            double ay = dy == 0 ? Double.NEGATIVE_INFINITY : ((dy > 0 ? y0 : y1) - y) / dy;
            double az = dz == 0 ? Double.NEGATIVE_INFINITY : ((dz > 0 ? z0 : z1) - z) / dz;
            double enter = Math.max(ax, Math.max(ay, az));
            if (enter < 0 || enter > fraction) return;
            if ((dx != 0 && ((dx > 0 ? x1 : x0) - x) / dx <= enter)
                    || (dy != 0 && ((dy > 0 ? y1 : y0) - y) / dy <= enter)
                    || (dz != 0 && ((dz > 0 ? z1 : z0) - z) / dz <= enter)) return;
            fraction = enter;
            top=y1;
            fullFootprint=(x1-x0==1.0 && z1-z0==1.0 && y1-y0>=0.9375);
            axis = enter == ay ? 2 : enter == ax ? 1 : 3;
        }
    }

    // With free endpoints in one cell, only sub-block shapes can intervene.
    boolean needsSweep(double x,double y,double z,double u,double v,double w) {
        if (Math.floor(x)!=Math.floor(u) || Math.floor(y)!=Math.floor(v) || Math.floor(z)!=Math.floor(w)) return true;
        if (!partialBoxes) return false;
        long k=key((int)Math.floor(x)+ox,(int)Math.floor(y)+oy,(int)Math.floor(z)+oz);
        int slot=mix(k)&mask;
        while(keys[slot]!=EMPTY_KEY && keys[slot]!=k) slot=(slot+1)&mask;
        return states[slot]==BOXES;
    }

    public boolean sweep(double x, double y, double z, double dx, double dy, double dz, Hit hit) {
        hit.fraction = 1;
        hit.axis = 0;
        if (above(y) && above(y+dy)) return false;
        int x0 = (int)Math.floor(x), x1 = (int)Math.floor(x + dx);
        int y0 = (int)Math.floor(y), y1 = (int)Math.floor(y + dy);
        int z0 = (int)Math.floor(z), z1 = (int)Math.floor(z + dz);
        if (x0==x1 && z0==z1 && Math.min(y,y+dy)+oy>columnTop[column(x0+ox,z0+oz)]) return false;
        // Teleports and detached debris must not turn into a world-sized scan.
        if (!(Math.abs(dx) <= 8 && Math.abs(dy) <= 8 && Math.abs(dz) <= 8)
                || Math.abs(x) > 3.1e7 || Math.abs(z) > 3.1e7 || Math.abs(y) > 3.1e7) return false;
        for (int i=Math.min(x0,x1); i<=Math.max(x0,x1); i++)
            for (int j=Math.min(y0,y1)-(roads?1:0); j<=Math.max(y0,y1); j++)
                for (int l=Math.min(z0,z1); l<=Math.max(z0,z1); l++) {
                    long key = key(i+ox,j+oy,l+oz);
                    int slot = mix(key) & mask;
                    while (keys[slot] != EMPTY_KEY && keys[slot] != key) slot = (slot+1) & mask;
                    if (states[slot]==ROAD) {
                        hit.road((Road)boxes[slot],i,j,l,x,y,z,dx,dy,dz);
                    } else if (states[slot] == FULL) {
                        hit.box(x,y,z,dx,dy,dz,i,j,l,i+1,j+1,l+1);
                    } else if (states[slot] == BOXES) {
                        float[] b = (float[])boxes[slot];
                        if (b == null) continue;
                        for (int n=0;n+5<b.length;n+=6)
                            hit.box(x,y,z,dx,dy,dz,i+(double)b[n],j+(double)b[n+1],l+(double)b[n+2],
                                    i+(double)b[n+3],j+(double)b[n+4],l+(double)b[n+5]);
                    }
                }
        // A carried point starting inside a solid belongs to depenetration.
        // Crossing an internal seam between two neighbouring boxes is not
        // another wall strike (especially common on a stepped descent).
        return hit.axis != 0 && !isSolid(x,y,z);
    }
}
