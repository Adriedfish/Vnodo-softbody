package com.bamng.client;

import com.antaurora.vettura.vehicle.PickupTruckEntity;
import com.bamng.core.SoftNode;
import org.joml.Vector3f;

import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.WeakHashMap;

/**
 * Per-truck per-vertex skin field.
 *
 * <p>Every BAMNG node has a rest offset relative to the truck.  Each client
 * tick we rotate the node displacement into the full model frame. The
 * renderer applies it without round-tripping through float world positions.
 * Nothing here assumes a mesh name, a
 * vehicle type, or a Vextris bone layout.</p>
 */
public final class BamngRenderState {
    private static final Map<PickupTruckEntity, Skin> SKINS = new WeakHashMap<>();
    private static long appliedVertices;
    private static double appliedMaxSq;
    private static double lastFrontDepth = -1.0;
    private static double lastRearDepth = -1.0;

    private BamngRenderState() {
    }

    /** Called once after the lattice has settled; records the undeformed pose. */
    public static void capture(PickupTruckEntity truck, List<SoftNode> nodes,
                               double truckX, double truckY, double truckZ, float truckYaw) {
        if (nodes.size() > 1024) {
            throw new IllegalArgumentException("BAMNG skin supports at most 1024 nodes, got " + nodes.size());
        }
        Skin skin = new Skin(nodes.size());
        skin.originX = truckX;
        skin.originY = truckY;
        skin.originZ = truckZ;
        // Vettura renders the mesh through rotationY(180 - entityYaw), and
        // the soft-node init uses the same rotation.  Store the node rest
        // offsets in that authored model frame: front z is negative, cab z is
        // near zero.  Keeping the old entity-yaw frame made every front vertex
        // bind to the tailgate nodes.
        skin.yaw = 180.0F - truckYaw;
        var inverse = truck.orientation(1.0F, new org.joml.Quaternionf()).normalize().conjugate();
        var local = new org.joml.Vector3f();
        int rigidCount = 0;
        for (int i = 0; i < nodes.size(); i++) {
            SoftNode node = nodes.get(i);
            // Inverse of the model pose above.  The grid, the authored mesh
            // and these rest offsets are all in the same model frame.
            // Capture the authored, undeformed target, not the live node.
            // After a crash settle the live position already contains the
            // permanent plastic offset; using it as "rest" cancelled the very
            // dent the skin was supposed to show (cab/roof folds survived,
            // nose folds disappeared).
            inverse.transform(local.set(node.targetX - truckX, node.targetY - truckY, node.targetZ - truckZ));
            skin.restX[i] = local.x;
            skin.restY[i] = local.y;
            skin.restZ[i] = local.z;
            skin.rigid[i] = node.roadWheel();
            skin.front[i] = "front".equals(node.group0);
            if ("spare_tire".equals(node.part)) {
                skin.spareIndex = i;
            }
            if (skin.rigid[i]) {
                rigidCount++;
            }
        }
        skin.rigidCountValue = rigidCount;
        skin.rebuildGrid();
        SKINS.put(truck, skin);
        double minRx = 1e9, maxRx = -1e9, minRy = 1e9, maxRy = -1e9, minRz = 1e9, maxRz = -1e9;
        for (int i = 0; i < nodes.size(); i++) {
            minRx = Math.min(minRx, skin.restX[i]); maxRx = Math.max(maxRx, skin.restX[i]);
            minRy = Math.min(minRy, skin.restY[i]); maxRy = Math.max(maxRy, skin.restY[i]);
            minRz = Math.min(minRz, skin.restZ[i]); maxRz = Math.max(maxRz, skin.restZ[i]);
        }
        skin.restMinZ = minRz;
        skin.restMaxZ = maxRz;
        com.bamng.BamngMod.LOGGER.info("BAMNG skin rest bounds x={}..{} y={}..{} z={}..{}",
                String.format(java.util.Locale.ROOT, "%.2f", minRx), String.format(java.util.Locale.ROOT, "%.2f", maxRx),
                String.format(java.util.Locale.ROOT, "%.2f", minRy), String.format(java.util.Locale.ROOT, "%.2f", maxRy),
                String.format(java.util.Locale.ROOT, "%.2f", minRz), String.format(java.util.Locale.ROOT, "%.2f", maxRz));
    }

    /** Called every client tick; stores current node displacement. */
    public static void update(PickupTruckEntity truck, List<SoftNode> nodes, double worldDent,
                              double truckX, double truckY, double truckZ, float truckYaw) {
        update(truck, nodes, null, worldDent, truckX, truckY, truckZ, truckYaw);
    }

    public static void update(PickupTruckEntity truck, List<SoftNode> nodes,
                              boolean[] detachedMask, double worldDent,
                              double truckX, double truckY, double truckZ, float truckYaw) {
        Skin skin = SKINS.get(truck);
        if (skin == null || skin.size != nodes.size()) {
            capture(truck, nodes, truckX, truckY, truckZ, truckYaw);
            skin = SKINS.get(truck);
            if (skin == null) {
                return;
            }
        }
        skin.originX = truckX;
        skin.originY = truckY;
        skin.originZ = truckZ;
        skin.yaw = 180.0F - truckYaw;
        skin.detached = detachedMask;
        // HUD near-distance stats describe this frame's skin queries, not the
        // lifetime average since the skin was built.
        skin.resetQueryStats();
        // Every entry is overwritten below, including detached nodes.
        skin.frontMaxSq = 0.0;
        skin.smoothedMaxSq = 0.0;
        skin.frontSmoothMaxSq = 0.0;
        skin.frontSmoothZ = 0.0;
        skin.maxDelta = 0.0;
        // The body field is permanent plastic outside the authored nose and
        // tailgate groups.  Sample it before the fast exit so a side/cab hit
        // can start the CPU skin even when frontDepth/rearDepth are still zero.
        double bodyPlastic = 0.0;
        double anyPlastic = 0.0;
        double plasticDent=0;
        for (int i = 0; i < nodes.size(); i++) {
            SoftNode node = nodes.get(i);
            double p2 = node.plasticX * node.plasticX
                    + node.plasticY * node.plasticY
                    + node.plasticZ * node.plasticZ;
            if (p2>plasticDent && ("front".equals(node.group0) || "tailgate".equals(node.group0))) {
                plasticDent=p2;
                skin.dentLocalX=node.localX;
                skin.dentLocalY=node.localY;
                skin.dentLocalZ=node.localZ;
            }
            if (p2 > anyPlastic) {
                anyPlastic = p2;
            }
            if (skin.rigid[i] || "front".equals(node.group0) || "tailgate".equals(node.group0)) {
                continue;
            }
            if (p2 > bodyPlastic) {
                bodyPlastic = p2;
            }
        }
        // The node field itself is the render signal.  frontDepth/rearDepth
        // used to gate this pass and then add an authored fold on top; that
        // double-counted the deformation and let a scalar dent hide a rigid
        // lattice.  Keep the pass alive whenever any node has real plastic.
        skin.fieldActive = anyPlastic > 0.0004;
        skin.bodyDepth = bodyPlastic > 0.0004
                ? Math.min(1.0, Math.sqrt(bodyPlastic)) : 0.0;
        // Always rebuild the displacement field.  The old early return was
        // gated on plastic/frontDepth and missed purely elastic node motion;
        // the per-vertex skin is still gated by Skin.active() after smoothing,
        // so an undamaged truck does not pay the Vextris path.
        var inverse = truck.orientation(1.0F, new org.joml.Quaternionf()).normalize().conjugate();
        var local = new org.joml.Vector3f();
        double maxSq = 0.0;
        skin.frontMaxSq = 0.0;
        for (int i = 0; i < nodes.size(); i++) {
            SoftNode node = nodes.get(i);
            // Rest pose of this node in world space.  updateTargets() already
            // rotates the undeformed anchor by the truck's complete pose
            // (yaw + pitch + roll), so node.target is the rest frame of this
            // tick.  Rebuilding it with the yaw-only captured rest (the old
            // code) mismatched the real frame on every slope: all nodes got a
            // spurious elastic delta equal to the pitch/roll offset and the
            // skinned panels sheared while climbing or turning on a grade.
            double restX = node.targetX;
            double restY = node.targetY;
            double restZ = node.targetZ;
            // Render the actual lattice position, not target + plastic.  The
            // plastic field is a permanent rest-shape offset used by the
            // anchor and the HUD; the live position is where the solver
            // actually put the node.  Using target + plastic let a 1.2 m
            // scalar dent draw while the physical front layer had moved only
            // 3 cm, which is exactly the "fake" mismatch this pass is fixing.
            double dentX = node.position.x;
            double dentY = node.position.y;
            double dentZ = node.position.z;
            double dx = dentX - restX;
            double dy = dentY - restY;
            double dz = dentZ - restZ;
            double d2 = dx * dx + dy * dy + dz * dz;
            if (skin.rigid[i]) {
                // Wheels are drawn through their own unskinned geometry; their
                // lattice deltas include the spinning rigid transform and used
                // to leak a 1.4 m outlier into the body skin.
                dx = dy = dz = 0.0;
                d2 = 0.0;
            } else if (detachedMask != null && i < detachedMask.length
                    && detachedMask[i]) {
                // Independent debris has its own world-space draw pass.
                dx = dy = dz = 0.0;
                d2 = 0.0;
            }
            inverse.transform(local.set(dx, dy, dz));
            skin.dx[i] = local.x;
            skin.dy[i] = local.y;
            skin.dz[i] = local.z;
            if (d2 > maxSq) {
                maxSq = d2;
            }
            if (skin.front[i] && d2 > skin.frontMaxSq) {
                skin.frontMaxSq = d2;
            }
        }
        // Diffuse the displacement over neighbouring lattice nodes.  Plastic
        // flow is concentrated on a few nodes; raw nearest-node binding then
        // tears adjacent triangles apart (the body disappears into culled
        // fragments).  Two smoothing passes keep the mesh closed while a
        // 0.25 m dent still spans several nodes.
        skin.smoothDisplacements();
        skin.maxDelta = Math.sqrt(maxSq);
        // No fallback to the all-node raw field: that field is contaminated
        // by bed/chassis ground contacts and is not a crash signal.
        skin.dentDepth = plasticDent > 0.0004
                ? Math.min(1.0, Math.sqrt(plasticDent)) : 0.0;
        // Vettura's own deformation state is the authoritative damage signal.
        // The imported mesh can have a stale/empty node plastic field after a
        // spawn, so use the vehicle damage value as a render fallback too.
        if (worldDent > 0.02) {
            skin.dentDepth = Math.max(skin.dentDepth, Math.min(10.0, worldDent));
            skin.dentLocalZ = skin.restMinZ;
        }
        // frontDepth is supplied separately by the physics runtime (front
        // panel plastic + crash proxy).  Do not copy the all-panel dentDepth
        // here: a tailgate-only dent would otherwise fold the nose too.
        skin.frontDepth = 0.0;
        skin.rearDepth = 0.0;
        if (skin.dentDepth > 0.004) {
            skin.maxDelta = Math.max(skin.maxDelta, skin.dentDepth);
        }
        if (skin.bodyDepth > 0.004) {
            skin.maxDelta = Math.max(skin.maxDelta, skin.bodyDepth);
        }
    }

    public static long appliedVertices() {
        return appliedVertices;
    }

    public static double appliedMax() {
        return Math.sqrt(appliedMaxSq);
    }

    public static double lastFrontDepth() {
        return lastFrontDepth;
    }

    public static double lastRearDepth() {
        return lastRearDepth;
    }

    public static void resetAppliedStats() {
        appliedVertices = 0L;
        appliedMaxSq = 0.0;
    }

    /** Record the total authored-mesh displacement for the HUD/proof counter. */
    static void noteVisualDelta(double dx, double dy, double dz) {
        double d2 = dx * dx + dy * dy + dz * dz;
        if (d2 > 1.0e-10) {
            appliedVertices++;
            if (d2 > appliedMaxSq) {
                appliedMaxSq = d2;
            }
        }
    }

    public static Skin skinFor(PickupTruckEntity truck) {
        return SKINS.get(truck);
    }

    /** Front-only crush depth; leaves the rear fold out of the nose geometry. */
    public static void setFrontDepth(PickupTruckEntity truck, double frontDepth) {
        Skin skin = SKINS.get(truck);
        if (skin != null && Double.isFinite(frontDepth)) {
            // Do not latch.  The old Math.max kept the first stray contact
            // forever and then a real crash could not change the visual.
            // A real crash keeps frontCrashDepth at its impact value, so the
            // fold remains permanent; a transient false positive can now
            // decay back to zero.
            skin.frontDepth = Math.max(0.0, frontDepth);
            lastFrontDepth = skin.frontDepth;
        }
    }

    /** Tailgate-only crush depth; reverse impacts use the rear fold. */
    public static void setRearDepth(PickupTruckEntity truck, double rearDepth) {
        Skin skin = SKINS.get(truck);
        if (skin != null && Double.isFinite(rearDepth)) {
            skin.rearDepth = Math.max(0.0, rearDepth);
            lastRearDepth = skin.rearDepth;
        }
    }

    public static void reset(PickupTruckEntity truck) {
        SKINS.remove(truck);
        lastFrontDepth = -1.0;
        lastRearDepth = -1.0;
    }

    public static final class Skin {
        private final int size;
        private final double[] restX;
        private final double[] restY;
        private final double[] restZ;
        private final boolean[] rigid;
        private final boolean[] front;
        private boolean[] detached;
        private final double[] dx;
        private final double[] dy;
        private final double[] dz;
        private double[] smoothX;
        private double[] smoothY;
        private double[] smoothZ;
        /** Per-node neighbour lists, built once at capture.  The per-tick
         *  smooth used to do 27 HashMap<Long,...> lookups and box every key
         *  for all 314 nodes; this turns it into a flat int walk. */
        private int[][] smoothNeighbors;
        private final Map<Long, List<Integer>> grid = new HashMap<>();
        /** Rest-position keyed weight cache.  Stable across frames, so a
         *  vertex is searched once instead of once per Vextris buffer. */
        private final LongLongCache weightCache = new LongLongCache();
        private final double[] weightsScratch = new double[4];
        private final int[] bestIndexScratch = {-1, -1, -1, -1};
        private final double[] bestDistScratch = {Double.MAX_VALUE, Double.MAX_VALUE,
                Double.MAX_VALUE, Double.MAX_VALUE};
        /**
         * Bones per vertex.  3 is the historical path (packed as 3x10 index bits
         * + 3x8 weight bits).  4 packs through {@link com.bamng.core.BindingCodec}
         * with an implicit fourth weight; it is selectable with
         * -Dvnodo.bind.bones=4 and defaults to 3 until it has been seen in game.
         */
        private static final int BONES =
                Math.max(3, Math.min(4, Integer.getInteger("vnodo.bind.bones", 3)));

        /** Sorted top-N nearest-node insert, N = {@link #BONES}. */
        private void consider(int[] bestIndex, double[] bestDist, double d2, int index) {
            for (int slot = 0; slot < BONES; slot++) {
                if (d2 < bestDist[slot]) {
                    for (int shift = BONES - 1; shift > slot; shift--) {
                        bestDist[shift] = bestDist[shift - 1];
                        bestIndex[shift] = bestIndex[shift - 1];
                    }
                    bestDist[slot] = d2;
                    bestIndex[slot] = index;
                    return;
                }
            }
        }
        private double originX;
        private double originY;
        private double originZ;
        private float yaw;
        private double maxDelta;
        private int rigidCountValue;
        private int spareIndex = -1;
        private static final double CELL = 0.8;

        private Skin(int size) {
            this.size = size;
            this.restX = new double[size];
            this.restY = new double[size];
            this.restZ = new double[size];
            this.rigid = new boolean[size];
            this.front = new boolean[size];
            this.dx = new double[size];
            this.dy = new double[size];
            this.dz = new double[size];
        }

        private void rebuildGrid() {
            this.grid.clear();
            for (int i = 0; i < this.size; i++) {
                // Grid lives in the truck's rest frame.  Rebuilding it every
                // tick used to allocate one ArrayList per occupied cell and
                // evaluate two trig functions per node; neither is needed
                // when the lookup position is converted to local space.
                long key = key(this.restX[i], this.restY[i], this.restZ[i]);
                this.grid.computeIfAbsent(key, ignored -> new ArrayList<>()).add(i);
            }
            rebuildSmoothNeighbors();
        }

        private void rebuildSmoothNeighbors() {
            int n = this.size;
            int[][] all = new int[n][];
            for (int i = 0; i < n; i++) {
                int cx = cell(this.restX[i]);
                int cy = cell(this.restY[i]);
                int cz = cell(this.restZ[i]);
                List<Integer> found = new ArrayList<>();
                for (int ix = cx - 1; ix <= cx + 1; ix++) {
                    for (int iy = cy - 1; iy <= cy + 1; iy++) {
                        for (int iz = cz - 1; iz <= cz + 1; iz++) {
                            List<Integer> bucket = this.grid.get(key(ix, iy, iz));
                            if (bucket == null) {
                                continue;
                            }
                            for (int j : bucket) {
                                // Grid cells are 0.8 m. Averaging every entry in 27
                                // cells spread a corner strike across the entire hood.
                                double x=restX[i]-restX[j], y=restY[i]-restY[j], z=restZ[i]-restZ[j];
                                if (!rigid[j] && x*x+y*y+z*z <= 0.45*0.45) found.add(j);
                            }
                        }
                    }
                }
                int count = found.size();
                int[] neighbors = new int[count];
                for (int k = 0; k < count; k++) {
                    neighbors[k] = found.get(k);
                }
                all[i] = neighbors;
            }
            this.smoothNeighbors = all;
        }

        double smoothedMaxSq;
        /** Largest raw displacement on a front-group node. */
        double frontMaxSq;
        /** Largest front displacement after the diffuse pass actually used by
         *  the vertex skin.  Subtracting the raw peak from the authored nose
         *  fold under-crushed the mesh whenever smoothing diluted the peak. */
        double frontSmoothMaxSq;
        /** Largest rearward (-Z) front travel after smoothing.  This is the
         *  amount the vertex skin already moved the nose, so the authored fold
         *  only has to supply the remainder. */
        double frontSmoothZ;
        double dentDepth;
        /** True when any lattice node carries real plastic displacement. */
        boolean fieldActive;
        /** Front-only crush depth used by the authored nose fold. */
        double frontDepth;
        /** Tailgate-only crush depth used by the rear fold. */
        double rearDepth;
        /**
         * Permanent plastic outside the nose/tailgate groups.  This is what
         * lets the cab, doors, bed sides and frame rails visibly yield when
         * the whole body is softened instead of only the front clip.
         */
        double bodyDepth;
        double dentLocalX;
        double dentLocalY;
        double dentLocalZ;
        double dentDirX;
        double dentDirY;
        double dentDirZ;
        double restMinZ = -2.5;
        double restMaxZ = 2.5;
        long skinQueries;
        double nearSum;
        double nearMax;

        public double nearAvg() { return this.skinQueries == 0 ? -1.0 : this.nearSum / this.skinQueries; }
        public double nearMax() { return this.nearMax; }
        void resetQueryStats() {
            this.skinQueries = 0L;
            this.nearSum = 0.0;
            this.nearMax = 0.0;
        }
        /** Actual front displacement after smoothing, along the authored -Z
         *  crush axis.  Do not use the full 3D displacement length here: side
         *  sway of a front node would otherwise be mistaken for nose travel and
         *  cancel the fold. */
        public double frontSkinDepth() {
            return Math.max(0.0, this.frontSmoothZ);
        }
        public float yaw() { return this.yaw; }
        public double originX() { return this.originX; }
        public double originY() { return this.originY; }
        public double originZ() { return this.originZ; }

        public int nodeCount() {
            return this.size;
        }

        public int rigidCount() {
            return this.rigidCountValue;
        }

        public boolean active() {
            // The lattice field is the only deformation source.  frontDepth
            // remains as a HUD/diagnostic value, but it must not keep an empty
            // authored nose fold alive.
            return this.fieldActive || this.bodyDepth > 0.004 || elasticVisible
                    || (folds!=null && folds.count()>0);
        }

        /** True when the lattice, rather than the damage fallback, has a usable displacement field. */
        public boolean hasFieldDeformation() {
            return this.smoothedMaxSq > 0.000025;
        }

        public boolean hasFrontField() {
            return this.frontMaxSq > 0.000025;
        }

        public double delta() {
            return this.maxDelta;
        }

        public double dentDepth() {
            return this.dentDepth;
        }

        public double frontDepth() {
            return this.frontDepth;
        }

        public double rearDepth() {
            return this.rearDepth;
        }

        public double bodyDepth() {
            return this.bodyDepth;
        }

        private void smoothDisplacements() {
            int n = this.size;
            double[] sx = this.smoothX;
            double[] sy = this.smoothY;
            double[] sz = this.smoothZ;
            if (sx == null || sx.length != n) {
                sx = new double[n];
                sy = new double[n];
                sz = new double[n];
                this.smoothX = sx;
                this.smoothY = sy;
                this.smoothZ = sz;
            }
            for (int i = 0; i < n; i++) {
                if (this.detached != null && i < this.detached.length && this.detached[i]) {
                    // Debris must not be pulled back into the body field by
                    // its surviving edge neighbours.
                    sx[i] = 0.0; sy[i] = 0.0; sz[i] = 0.0;
                    continue;
                }
                int[][] neighbors = this.smoothNeighbors;
                int[] row = neighbors == null ? null : neighbors[i];
                double tx = 0.0, ty = 0.0, tz = 0.0;
                int count = 0;
                if (row != null) {
                    for (int j : row) {
                        if (this.detached != null && j < this.detached.length && this.detached[j]) {
                            continue;
                        }
                        tx += this.dx[j]; ty += this.dy[j]; tz += this.dz[j];
                        count++;
                    }
                }
                if (count > 0) {
                    sx[i] = 0.35*dx[i]+0.65*tx/count;
                    sy[i] = 0.35*dy[i]+0.65*ty/count;
                    sz[i] = 0.35*dz[i]+0.65*tz/count;
                } else {
                    sx[i] = this.dx[i]; sy[i] = this.dy[i]; sz[i] = this.dz[i];
                }
            }
            System.arraycopy(sx, 0, this.dx, 0, n);
            System.arraycopy(sy, 0, this.dy, 0, n);
            System.arraycopy(sz, 0, this.dz, 0, n);
            double maxSq2 = 0.0;
            double frontMaxSq2 = 0.0;
            double frontZ = 0.0;
            for (int i = 0; i < n; i++) {
                double d2 = this.dx[i] * this.dx[i] + this.dy[i] * this.dy[i] + this.dz[i] * this.dz[i];
                if (d2 > maxSq2) maxSq2 = d2;
                if (this.front[i]) {
                    if (d2 > frontMaxSq2) frontMaxSq2 = d2;
                    // Project the smoothed travel onto the authored +Z axis.
                    // The front shell is authored at negative z, so rearward
                    // crush is positive model z.  Lateral sway must not cancel
                    // the authored nose fold; only rearward travel counts.
                    double localDz = this.dz[i];
                    if (localDz > 0.0) {
                        frontZ = Math.max(frontZ, localDz);
                    }
                }
            }
            this.smoothedMaxSq = maxSq2;
            // Ignore small suspension motion on intact panels. Hysteresis
            // avoids switching GPU/CPU paths on every tick near the threshold.
            elasticVisible = maxSq2 > (elasticVisible ? 0.015*0.015 : 0.025*0.025);
            this.frontSmoothMaxSq = frontMaxSq2;
            this.frontSmoothZ = frontZ;
        }

        private boolean elasticVisible;
        com.bamng.core.PanelFolds folds;

        /** Both the vertex and the cached displacements are model-local. */
        public void applyLocal(Vector3f world, long vertexKey, Vector3f relief, org.joml.Matrix3f slope) {
            if (!active()) {
                return;
            }
            if (BamngRenderHooks.isSpareBone() && spareIndex>=0) {
                world.add((float)dx[spareIndex],(float)dy[spareIndex],(float)dz[spareIndex]);
                return;
            }
            long packed = this.weightCache.get(vertexKey);
            if (packed == 0L) {
                packed = this.packWeights(world);
                this.weightCache.put(vertexKey, packed);
            }
            if (packed < 0L) {
                return;
            }
            if (BONES >= 4) {
                double[] w=weightsScratch;
                com.bamng.core.BindingCodec.weights(packed,w);
                int a0 = com.bamng.core.BindingCodec.index(packed, 0);
                int a1 = com.bamng.core.BindingCodec.index(packed, 1);
                int a2 = com.bamng.core.BindingCodec.index(packed, 2);
                int a3 = com.bamng.core.BindingCodec.index(packed, 3);
                if (folds!=null && folds.count()>0) {
                    folds.add(a0,w[0],world,relief,slope);
                    folds.add(a1,w[1],world,relief,slope);
                    folds.add(a2,w[2],world,relief,slope);
                    folds.add(a3,w[3],world,relief,slope);
                }
                world.x += (float) (this.dx[a0] * w[0] + this.dx[a1] * w[1]
                        + this.dx[a2] * w[2] + this.dx[a3] * w[3]);
                world.y += (float) (this.dy[a0] * w[0] + this.dy[a1] * w[1]
                        + this.dy[a2] * w[2] + this.dy[a3] * w[3]);
                world.z += (float) (this.dz[a0] * w[0] + this.dz[a1] * w[1]
                        + this.dz[a2] * w[2] + this.dz[a3] * w[3]);
                return;
            }
            // The T15 lattice contains 542 nodes.  Nine-bit indices silently
            // wrapped nodes 512..541 onto unrelated nodes, so use ten bits
            // per index.  Three 10-bit indices + three 8-bit weights fit in
            // the low 54 bits of a signed long.
            int i0 = (int) (packed & 0x3FFL);
            int i1 = (int) ((packed >>> 10) & 0x3FFL);
            int i2 = (int) ((packed >>> 20) & 0x3FFL);
            double w0 = ((packed >>> 30) & 0xFFL) / 255.0;
            double w1 = ((packed >>> 38) & 0xFFL) / 255.0;
            double w2 = ((packed >>> 46) & 0xFFL) / 255.0;
            if (folds!=null && folds.count()>0) {
                folds.add(i0,w0,world,relief,slope);
                folds.add(i1,w1,world,relief,slope);
                folds.add(i2,w2,world,relief,slope);
            }
            world.x += (float) (this.dx[i0] * w0 + this.dx[i1] * w1 + this.dx[i2] * w2);
            world.y += (float) (this.dy[i0] * w0 + this.dy[i1] * w1 + this.dy[i2] * w2);
            world.z += (float) (this.dz[i0] * w0 + this.dz[i1] * w1 + this.dz[i2] * w2);
        }

        /** Pack three nearest nodes and their normalized weights into one long. */
        private long packWeights(Vector3f world) {
            double lx = world.x, ly = world.y, lz = world.z;
            int cx = cell(lx);
            int cy = cell(ly);
            int cz = cell(lz);
            int[] bestIndex = this.bestIndexScratch;
            double[] bestDist = this.bestDistScratch;
            java.util.Arrays.fill(bestIndex,-1);
            java.util.Arrays.fill(bestDist,Double.MAX_VALUE);
            int radius = 0;
            while (true) {
                for (int ix = cx - radius; ix <= cx + radius; ix++) {
                    for (int iy = cy - radius; iy <= cy + radius; iy++) {
                        for (int iz = cz - radius; iz <= cz + radius; iz++) {
                            if (radius>0 && Math.abs(ix-cx)<radius && Math.abs(iy-cy)<radius
                                    && Math.abs(iz-cz)<radius) continue;
                            List<Integer> bucket = this.grid.get(key(ix, iy, iz));
                            if (bucket == null) {
                                continue;
                            }
                            for (int index : bucket) {
                                if (this.rigid[index]) {
                                    // Wheels/tires carry their own rigid
                                    // transform.  Letting a body vertex bind
                                    // to one leaks the wheel spin into the
                                    // front shell.
                                    continue;
                                }
                                // Bind vertices to the rest shell.  Binding to
                                // already-displaced nodes makes weights jump as
                                // the panel folds, which is both expensive and
                                // visually produces texture swimming.
                                double vx = lx - this.restX[index];
                                double vy = ly - this.restY[index];
                                double vz = lz - this.restZ[index];
                                double d2 = vx * vx + vy * vy + vz * vz;
                                if (d2 > 2.8 * 2.8) {
                                    continue;
                                }
                                consider(bestIndex, bestDist, d2, index);
                            }
                        }
                    }
                }
                if (bestIndex[0] >= 0 || radius == 3) {
                    break;
                }
                radius++;
            }
            this.skinQueries++;
            if (bestIndex[0] >= 0) {
                double nearest = Math.sqrt(bestDist[0]);
                this.nearSum += nearest;
                this.nearMax = Math.max(this.nearMax, nearest);
            }
            if (bestIndex[0] < 0) {
                // Auto-cover the whole authored shell: engine internals, spare
                // wheel, interior trim and other pieces can sit farther than
                // the normal 2.8 m neighbourhood from a lattice node.  Instead
                // of leaving them rigid/unskinned, bind them to the nearest
                // non-wheel lattice node anywhere inside the truck.  The truck
                // mesh is the only source here, so this is not a scene-wide
                // nearest-point query.
                for (int index = 0; index < this.size; index++) {
                    if (this.rigid[index]) {
                        continue;
                    }
                    double vx = lx - this.restX[index];
                    double vy = ly - this.restY[index];
                    double vz = lz - this.restZ[index];
                    double d2 = vx * vx + vy * vy + vz * vz;
                    consider(bestIndex, bestDist, d2, index);
                }
            }
            if (bestIndex[0] < 0) {
                return -1L;
            }
            if (BONES >= 4) {
                // Four-bone path: inverse-distance weights for four nodes, packed
                // by BindingCodec (4x10 index bits + 3x7 weight bits, the fourth
                // weight implied).  The codec is unit-tested headlessly.
                double b0 = 1.0 / (0.035 + bestDist[0]);
                double b1 = bestIndex[1] < 0 ? 0.0 : 1.0 / (0.035 + bestDist[1]);
                double b2 = bestIndex[2] < 0 ? 0.0 : 1.0 / (0.035 + bestDist[2]);
                double b3 = bestIndex[3] < 0 ? 0.0 : 1.0 / (0.035 + bestDist[3]);
                return com.bamng.core.BindingCodec.pack(
                        bestIndex[0],
                        Math.max(0, bestIndex[1]),
                        Math.max(0, bestIndex[2]),
                        Math.max(0, bestIndex[3]),
                        b0, b1, b2, b3);
            }
            double w0 = 1.0 / (0.035 + bestDist[0]);
            double w1 = bestIndex[1] < 0 ? 0.0 : 1.0 / (0.035 + bestDist[1]);
            double w2 = bestIndex[2] < 0 ? 0.0 : 1.0 / (0.035 + bestDist[2]);
            double total = w0 + w1 + w2;
            if (total <= 1.0e-9) {
                return -1L;
            }
            int q0 = (int) Math.round(w0 / total * 255.0);
            int q1 = (int) Math.round(w1 / total * 255.0);
            // Rounding q0 and q1 independently can make their sum exceed
            // 255, which would give q2 a negative target and over-weight the
            // vertex.  Renormalize the first two before deriving q2.
            if (q0 + q1 > 255) {
                double scale = 255.0 / (q0 + q1);
                q0 = (int) Math.floor(q0 * scale);
                q1 = (int) Math.floor(q1 * scale);
            }
            int q2 = Math.max(0, 255 - q0 - q1);
            long packed = (bestIndex[0] & 0x3FFL)
                    | ((long) (bestIndex[1] < 0 ? 0 : bestIndex[1] & 0x3FF) << 10)
                    | ((long) (bestIndex[2] < 0 ? 0 : bestIndex[2] & 0x3FF) << 20)
                    | ((long) q0 << 30)
                    | ((long) q1 << 38)
                    | ((long) q2 << 46);
            return packed == 0L ? -1L : packed;
        }

        private static long key(double x, double y, double z) {
            return key(cell(x), cell(y), cell(z));
        }

        /** Stable render-time identity for a vertex, quantized to 4 mm. */
        static long vertexKey(double x, double y, double z) {
            long ix = (long) Math.floor(x * 256.0);
            long iy = (long) Math.floor(y * 256.0);
            long iz = (long) Math.floor(z * 256.0);
            return ((ix & 0x1FFFFFL) << 42)
                    | ((iy & 0x1FFFFFL) << 21)
                    | (iz & 0x1FFFFFL);
        }

        /** Open-addressed long -> long map, so the per-vertex path never boxes. */
        private static final class LongLongCache {
            private long[] keys = new long[1 << 14];
            private long[] values = new long[1 << 14];
            private boolean[] used = new boolean[1 << 14];
            private int size;
            private int mask = this.keys.length - 1;

            long get(long key) {
                int i = hash(key) & this.mask;
                while (this.used[i]) {
                    if (this.keys[i] == key) {
                        return this.values[i];
                    }
                    i = (i + 1) & this.mask;
                }
                return 0L;
            }

            void put(long key, long value) {
                if (this.size * 2 >= this.keys.length) {
                    grow();
                }
                int i = hash(key) & this.mask;
                while (this.used[i]) {
                    if (this.keys[i] == key) {
                        this.values[i] = value;
                        return;
                    }
                    i = (i + 1) & this.mask;
                }
                this.used[i] = true;
                this.keys[i] = key;
                this.values[i] = value;
                this.size++;
            }

            private void grow() {
                long[] oldKeys = this.keys;
                long[] oldValues = this.values;
                boolean[] oldUsed = this.used;
                int capacity = oldKeys.length << 1;
                this.keys = new long[capacity];
                this.values = new long[capacity];
                this.used = new boolean[capacity];
                this.mask = capacity - 1;
                this.size = 0;
                for (int i = 0; i < oldKeys.length; i++) {
                    if (oldUsed[i]) {
                        put(oldKeys[i], oldValues[i]);
                    }
                }
            }

            private static int hash(long value) {
                value ^= value >>> 33;
                value *= 0xff51afd7ed558ccdL;
                value ^= value >>> 33;
                value *= 0xc4ceb9fe1a85ec53L;
                value ^= value >>> 33;
                return (int) value;
            }
        }

        private static long key(int x, int y, int z) {
            return ((long) (x & 0x1fffff) << 42)
                    | ((long) (y & 0x1fffff) << 21)
                    | (z & 0x1fffff);
        }

        private static int cell(double value) {
            return (int) Math.floor(value / CELL);
        }
    }
}
