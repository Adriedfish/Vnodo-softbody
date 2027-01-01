package com.bamng.core;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;

/**
 * P3: multi-vehicle stepping with Beamcraft-style soft-body contacts.
 *
 * <p>Order per 20 Hz tick (per substep of 0.5 ms, 100 substeps = 2000 Hz):
 * every vehicle integrates its beams; every 10th substep a sweep-and-prune
 * broadphase finds node-vs-triangle pairs of different vehicles, the contacts
 * are coloured into batches (no node appears twice in one batch), and each
 * substep resolves the cached contacts with PBD (position push + normal
 * impulse + Coulomb friction).  Environment (block) collision runs after.</p>
 */
public final class BcWorld {
    public final List<BcKernel> vehicles = new ArrayList<>();

    private static final float THICKNESS = 0.01f;
    private static final float MAX_PUSH = 0.1f;
    private static final int MAX_BATCHES = 16;
    private static final int MAX_CONTACTS = 16384;
    private static final int BROADPHASE_EVERY = 10;

    // proxies: nodes and triangles of all vehicles, sorted by minX
    private static final class Proxy {
        boolean triangle;
        BcKernel veh;
        int vi;
        int index;          // node index or triangle index
        float minX, maxX, minY, maxY, minZ, maxZ;
    }

    private final Proxy[] proxies = new Proxy[20000];
    private int proxyCount;
    private final int[] order = new int[20000];
    private Proxy[] sorted = new Proxy[20000];

    // contacts (parallel arrays)
    private final BcKernel[] cNodeVeh = new BcKernel[MAX_CONTACTS];
    private final int[] cNode = new int[MAX_CONTACTS];
    private final BcKernel[] cTriVeh = new BcKernel[MAX_CONTACTS];
    private final int[] cA = new int[MAX_CONTACTS];
    private final int[] cB = new int[MAX_CONTACTS];
    private final int[] cC = new int[MAX_CONTACTS];
    private int contactCount;

    private final int[][] batches = new int[MAX_BATCHES][MAX_CONTACTS];
    private final int[] batchSize = new int[MAX_BATCHES];
    private int batchCount;
    private final int[] lastBatch = new int[65536];
    private final java.util.HashMap<Long, Integer> vehicleIndex = new java.util.HashMap<>();

    public int lastCandidates;
    public long buildNs;
    public long sortNs;
    public long resolveNs;
    public int lastContacts;
    public int lastBatchCount;

    // --- triangles come from VehicleBody's triangle list, kept per vehicle ---
    private final List<int[]> triangles = new ArrayList<>();

    public void add(BcKernel kernel, int[] triA, int[] triB, int[] triC) {
        this.vehicles.add(kernel);
        int n = triA == null ? 0 : triA.length;
        int[] t = new int[n * 3];
        for (int i = 0; i < n; i++) {
            t[i * 3] = triA[i];
            t[i * 3 + 1] = triB[i];
            t[i * 3 + 2] = triC[i];
        }
        this.triangles.add(t);
    }

    public void step(double dt, int substeps, VoxelSnapshot snap) {
        float h = (float) (dt / substeps);
        for (int s = 0; s < substeps; s++) {
            for (BcKernel v : this.vehicles) {
                v.substep(h);
            }
            if (s % BROADPHASE_EVERY == 0) {
                buildContacts();
            }
            resolveContacts(h);
            if (snap != null) {
                for (BcKernel v : this.vehicles) {
                    v.solveEnvironment(snap, h);
                }
            }
        }
    }

    // ------------------------------------------------------------------
    // broadphase: sweep and prune over node AABBs and triangle AABBs
    // ------------------------------------------------------------------
    private void buildContacts() {
        long t0 = System.nanoTime();
        this.proxyCount = 0;
        for (int vi = 0; vi < this.vehicles.size(); vi++) {
            BcKernel v = this.vehicles.get(vi);
            for (int i = 0; i < v.n; i++) {
                Proxy p = proxy();
                p.triangle = false;
                p.veh = v;
                p.vi = vi;
                p.index = i;
                p.minX = v.px[i] - 0.01f;
                p.maxX = v.px[i] + 0.01f;
                p.minY = v.py[i] - 0.01f;
                p.maxY = v.py[i] + 0.01f;
                p.minZ = v.pz[i] - 0.01f;
                p.maxZ = v.pz[i] + 0.01f;
            }
            int[] tri = this.triangles.get(vi);
            for (int t = 0; t < tri.length; t += 3) {
                int a = tri[t], b = tri[t + 1], c = tri[t + 2];
                Proxy p = proxy();
                p.triangle = true;
                p.veh = v;
                p.vi = vi;
                p.index = t / 3;
                p.minX = Math.min(v.px[a], Math.min(v.px[b], v.px[c])) - 0.01f;
                p.maxX = Math.max(v.px[a], Math.max(v.px[b], v.px[c])) + 0.01f;
                p.minY = Math.min(v.py[a], Math.min(v.py[b], v.py[c])) - 0.01f;
                p.maxY = Math.max(v.py[a], Math.max(v.py[b], v.py[c])) + 0.01f;
                p.minZ = Math.min(v.pz[a], Math.min(v.pz[b], v.pz[c])) - 0.01f;
                p.maxZ = Math.max(v.pz[a], Math.max(v.pz[b], v.pz[c])) + 0.01f;
            }
        }
        long ts = System.nanoTime();
        Arrays.sort(this.proxies, 0, this.proxyCount,
                (x, y) -> Float.compare(x.minX, y.minX));
        this.sortNs += System.nanoTime() - ts;
        this.contactCount = 0;
        int candidates = 0;
        for (int i = 0; i < this.proxyCount; i++) {
            Proxy a = this.proxies[i];
            for (int j = i + 1; j < this.proxyCount; j++) {
                Proxy b = this.proxies[j];
                if (b.minX > a.maxX) {
                    break;
                }
                if (a.triangle == b.triangle || a.veh == b.veh) {
                    continue;
                }
                if (b.minY > a.maxY || a.minY > b.maxY || b.minZ > a.maxZ
                        || a.minZ > b.maxZ) {
                    continue;
                }
                candidates++;
                Proxy node = a.triangle ? b : a;
                Proxy tri = a.triangle ? a : b;
                if (narrow(node, tri)) {
                    if (this.contactCount < MAX_CONTACTS) {
                        addContact(node, tri);
                    }
                }
            }
        }
        this.lastCandidates = candidates;
        this.lastContacts = this.contactCount;
        colorBatches();
        this.buildNs += System.nanoTime() - t0;
    }

    private Proxy proxy() {
        if (this.proxyCount == this.proxies.length) {
            throw new IllegalStateException("too many proxies");
        }
        Proxy p = this.proxies[this.proxyCount];
        if (p == null) {
            p = new Proxy();
            this.proxies[this.proxyCount] = p;
        }
        this.proxyCount++;
        return p;
    }

    /** Narrow phase: is the node within THICKNESS of the triangle (plane + barycentric)? */
    private boolean narrow(Proxy nodeP, Proxy triP) {
        BcKernel v = nodeP.veh;
        int ni = nodeP.index;
        BcKernel t = triP.veh;
        int[] tri = this.triangles.get(triP.vi);
        int a = tri[triP.index * 3], b = tri[triP.index * 3 + 1], c = tri[triP.index * 3 + 2];
        return nearTriangle(v.px[ni], v.py[ni], v.pz[ni], t, a, b, c);
    }

    private static boolean nearTriangle(double px, double py, double pz, BcKernel t,
                                        int a, int b, int c) {
        double ax = t.px[a], ay = t.py[a], az = t.pz[a];
        double abx = t.px[b] - ax, aby = t.py[b] - ay, abz = t.pz[b] - az;
        double acx = t.px[c] - ax, acy = t.py[c] - ay, acz = t.pz[c] - az;
        double nx = aby * acz - abz * acy;
        double ny = abz * acx - abx * acz;
        double nz = abx * acy - aby * acx;
        double len = Math.sqrt(nx * nx + ny * ny + nz * nz);
        if (len < 1.0e-8) {
            return false;
        }
        nx /= len;
        ny /= len;
        nz /= len;
        double d = (px - ax) * nx + (py - ay) * ny + (pz - az) * nz;
        if (Math.abs(d) > 0.05) {
            return false;
        }
        double d00 = abx * abx + aby * aby + abz * abz;
        double d11 = acx * acx + acy * acy + acz * acz;
        double d01 = abx * acx + aby * acy + abz * acz;
        double denom = d00 * d11 - d01 * d01;
        if (denom < 1.0e-10) {
            return false;
        }
        double apx = px - (ax + nx * d);
        double apy = py - (ay + ny * d);
        double apz = pz - (az + nz * d);
        double d20 = apx * abx + apy * aby + apz * abz;
        double d21 = apx * acx + apy * acy + apz * acz;
        double wB = (d11 * d20 - d01 * d21) / denom;
        double wC = (d00 * d21 - d01 * d20) / denom;
        double wA = 1.0 - wB - wC;
        return wA >= -0.01 && wB >= -0.01 && wC >= -0.01;
    }

    private void addContact(Proxy node, Proxy tri) {
        int idx = this.contactCount++;
        this.cNodeVeh[idx] = node.veh;
        this.cNode[idx] = node.index;
        this.cTriVeh[idx] = tri.veh;
        int[] t = this.triangles.get(tri.vi);
        this.cA[idx] = t[tri.index * 3];
        this.cB[idx] = t[tri.index * 3 + 1];
        this.cC[idx] = t[tri.index * 3 + 2];
    }

    // ------------------------------------------------------------------
    // contact colouring: a node may appear in only one contact per batch
    // ------------------------------------------------------------------
    private void colorBatches() {
        Arrays.fill(this.batchSize, 0);
        Arrays.fill(this.lastBatch, -1);
        this.batchCount = 0;
        for (int i = 0; i < this.contactCount; i++) {
            int nodeV = this.vehicles.indexOf(this.cNodeVeh[i]);
            int triV = this.vehicles.indexOf(this.cTriVeh[i]);
            int k0 = key(nodeV, this.cNode[i]);
            int k1 = key(triV, this.cA[i]);
            int k2 = key(triV, this.cB[i]);
            int k3 = key(triV, this.cC[i]);
            int max = Math.max(Math.max(this.lastBatch[k0], this.lastBatch[k1]),
                    Math.max(this.lastBatch[k2], this.lastBatch[k3]));
            int batch = Math.min(MAX_BATCHES - 1, max + 1);
            this.batches[batch][this.batchSize[batch]++] = i;
            this.lastBatch[k0] = batch;
            this.lastBatch[k1] = batch;
            this.lastBatch[k2] = batch;
            this.lastBatch[k3] = batch;
            if (batch + 1 > this.batchCount) {
                this.batchCount = batch + 1;
            }
        }
        this.lastBatchCount = this.batchCount;
    }

    private static int key(int vehicleIndex, int nodeIndex) {
        int k = vehicleIndex * 4096 + nodeIndex;
        return k & 65535;
    }

    // ------------------------------------------------------------------
    // PBD solve
    // ------------------------------------------------------------------
    private void resolveContacts(float dt) {
        long tr = System.nanoTime();
        for (int b = 0; b < this.batchCount; b++) {
            int size = this.batchSize[b];
            for (int k = 0; k < size; k++) {
                resolveOne(this.batches[b][k]);
            }
        }
        this.resolveNs += System.nanoTime() - tr;
    }

    private void resolveOne(int ci) {
        BcKernel nv = this.cNodeVeh[ci];
        int ni = this.cNode[ci];
        BcKernel tv = this.cTriVeh[ci];
        int a = this.cA[ci], bb = this.cB[ci], cc = this.cC[ci];
        double ax = tv.px[a], ay = tv.py[a], az = tv.pz[a];
        double abx = tv.px[bb] - ax, aby = tv.py[bb] - ay, abz = tv.pz[bb] - az;
        double acx = tv.px[cc] - ax, acy = tv.py[cc] - ay, acz = tv.pz[cc] - az;
        double nx = aby * acz - abz * acy;
        double ny = abz * acx - abx * acz;
        double nz = abx * acy - aby * acx;
        double nLen = Math.sqrt(nx * nx + ny * ny + nz * nz);
        if (nLen < 1.0e-8) {
            return;
        }
        nx /= nLen;
        ny /= nLen;
        nz /= nLen;
        double px = nv.px[ni], py = nv.py[ni], pz = nv.pz[ni];
        double dist = (px - ax) * nx + (py - ay) * ny + (pz - az) * nz;
        if (Math.abs(dist) >= THICKNESS) {
            return;
        }
        double side = dist >= 0.0 ? 1.0 : -1.0;
        double effNx = nx * side, effNy = ny * side, effNz = nz * side;
        double d00 = abx * abx + aby * aby + abz * abz;
        double d11 = acx * acx + acy * acy + acz * acz;
        double d01 = abx * acx + aby * acy + abz * acz;
        double denom = d00 * d11 - d01 * d01;
        if (denom < 1.0e-10) {
            return;
        }
        double apx = px - ax - nx * dist;
        double apy = py - ay - ny * dist;
        double apz = pz - az - nz * dist;
        double d20 = apx * abx + apy * aby + apz * abz;
        double d21 = apx * acx + apy * acy + apz * acz;
        double wB = (d11 * d20 - d01 * d21) / denom;
        double wC = (d00 * d21 - d01 * d20) / denom;
        double wA = 1.0 - wB - wC;
        if (wA < -0.01 || wB < -0.01 || wC < -0.01) {
            return;
        }
        double wN = nv.invMass[ni];
        double wAt = tv.invMass[a], wBt = tv.invMass[bb], wCt = tv.invMass[cc];
        double wTotal = wN + wA * wA * wAt + wB * wB * wBt + wC * wC * wCt;
        if (wTotal < 1.0e-8) {
            return;
        }
        double penetration = THICKNESS - Math.abs(dist);
        double push = Math.min(penetration, MAX_PUSH);
        double posImpulse = push / wTotal;
        // positions
        nv.px[ni] += (float) (effNx * posImpulse * wN);
        nv.py[ni] += (float) (effNy * posImpulse * wN);
        nv.pz[ni] += (float) (effNz * posImpulse * wN);
        tv.px[a] -= (float) (effNx * posImpulse * wA * wAt);
        tv.py[a] -= (float) (effNy * posImpulse * wA * wAt);
        tv.pz[a] -= (float) (effNz * posImpulse * wA * wAt);
        tv.px[bb] -= (float) (effNx * posImpulse * wB * wBt);
        tv.py[bb] -= (float) (effNy * posImpulse * wB * wBt);
        tv.pz[bb] -= (float) (effNz * posImpulse * wB * wBt);
        tv.px[cc] -= (float) (effNx * posImpulse * wC * wCt);
        tv.py[cc] -= (float) (effNy * posImpulse * wC * wCt);
        tv.pz[cc] -= (float) (effNz * posImpulse * wC * wCt);

        // normal impulse (only when closing)
        double tVx = wA * tv.vx[a] + wB * tv.vx[bb] + wC * tv.vx[cc];
        double tVy = wA * tv.vy[a] + wB * tv.vy[bb] + wC * tv.vy[cc];
        double tVz = wA * tv.vz[a] + wB * tv.vz[bb] + wC * tv.vz[cc];
        double relVx = nv.vx[ni] - tVx, relVy = nv.vy[ni] - tVy, relVz = nv.vz[ni] - tVz;
        double approach = relVx * effNx + relVy * effNy + relVz * effNz;
        if (approach < 0.0) {
            double jn = -approach / wTotal;
            double dvx = jn * effNx, dvy = jn * effNy, dvz = jn * effNz;
            nv.vx[ni] += (float) (dvx * wN);
            nv.vy[ni] += (float) (dvy * wN);
            nv.vz[ni] += (float) (dvz * wN);
            tv.vx[a] -= (float) (dvx * wA * wAt);
            tv.vy[a] -= (float) (dvy * wA * wAt);
            tv.vz[a] -= (float) (dvz * wA * wAt);
            tv.vx[bb] -= (float) (dvx * wB * wBt);
            tv.vy[bb] -= (float) (dvy * wB * wBt);
            tv.vz[bb] -= (float) (dvz * wB * wBt);
            tv.vx[cc] -= (float) (dvx * wC * wCt);
            tv.vy[cc] -= (float) (dvy * wC * wCt);
            tv.vz[cc] -= (float) (dvz * wC * wCt);
            // tangential friction
            double vtVx = relVx - approach * effNx;
            double vtVy = relVy - approach * effNy;
            double vtVz = relVz - approach * effNz;
            double vtLen = Math.sqrt(vtVx * vtVx + vtVy * vtVy + vtVz * vtVz);
            if (vtLen > 1.0e-8) {
                double jtReq = vtLen / wTotal;
                double mu = 0.9;
                double jt = Math.min(jtReq, mu * jn);
                double tx = -vtVx / vtLen * jt;
                double ty = -vtVy / vtLen * jt;
                double tz = -vtVz / vtLen * jt;
                nv.vx[ni] += (float) (tx * wN);
                nv.vy[ni] += (float) (ty * wN);
                nv.vz[ni] += (float) (tz * wN);
                tv.vx[a] -= (float) (tx * wA * wAt);
                tv.vy[a] -= (float) (ty * wA * wAt);
                tv.vz[a] -= (float) (tz * wA * wAt);
                tv.vx[bb] -= (float) (tx * wB * wBt);
                tv.vy[bb] -= (float) (ty * wB * wBt);
                tv.vz[bb] -= (float) (tz * wB * wBt);
                tv.vx[cc] -= (float) (tx * wC * wCt);
                tv.vy[cc] -= (float) (ty * wC * wCt);
                tv.vz[cc] -= (float) (tz * wC * wCt);
            }
        }
    }
}
