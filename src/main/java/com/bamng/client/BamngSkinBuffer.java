package com.bamng.client;

import com.mojang.blaze3d.vertex.PoseStack;
import com.mojang.blaze3d.vertex.VertexConsumer;
import net.minecraft.client.renderer.MultiBufferSource;
import net.minecraft.client.renderer.RenderType;

import org.joml.Matrix4f;
import org.joml.Vector3f;

/**
 * Wraps Vettura's original MultiBufferSource and deforms every emitted vertex
 * in the authored model space.
 *
 * <p>Vextris' {@code MeshRenderer.write} transforms the part vertices through
 * the live {@link PoseStack} before it calls {@link VertexConsumer#vertex}.
 * The old buffer assumed the incoming x/y/z were 1/16-block model-local
 * coordinates; in reality they were already entity/world-space.  It then
 * divided the folded result by 16 and wrote that back, which collapsed the
 * front shell into a tiny patch (visually a black, missing or torn nose).
 * This buffer now inverts the exact PoseStack matrix for the current part,
 * skins/folds in model-local block units, and transforms the result back
 * through the same matrix.</p>
 */
public final class BamngSkinBuffer implements MultiBufferSource {
    private final MultiBufferSource delegate;
    private final BamngRenderState.Skin skin;
    private final PoseStack pose;
    private static long bufferCalls;
    private static long vertexCalls;

    public static long bufferCalls() { return bufferCalls; }
    public static long vertexCalls() { return vertexCalls; }
    public static void resetCounters() { bufferCalls = 0; vertexCalls = 0; }

    public BamngSkinBuffer(MultiBufferSource delegate, BamngRenderState.Skin skin,
                           com.antaurora.vettura.vehicle.PickupTruckEntity truck,
                           PoseStack pose) {
        this.delegate = delegate;
        this.skin = skin;
        this.pose = pose;
    }

    @Override
    public VertexConsumer getBuffer(RenderType type) {
        bufferCalls++;
        // RenderType identifies a material/texture, not a Vextris mesh. Use
        // the geometry path captured at Vettura's byGeometry call instead;
        // otherwise wheels/interior can accidentally inherit body weights.
        if (!BamngRenderHooks.shouldSkin()) {
            return this.delegate.getBuffer(type);
        }
        return new SkinVertexConsumer(this.delegate.getBuffer(type), this.skin, this.pose);
    }

    private static final class SkinVertexConsumer implements VertexConsumer {
        private final VertexConsumer delegate;
        private final BamngRenderState.Skin skin;
        private final PoseStack pose;
        private final Vector3f relief=new Vector3f(), normal=new Vector3f();
        private final org.joml.Matrix3f slope=new org.joml.Matrix3f(), part=new org.joml.Matrix3f();
        private final Vector3f point = new Vector3f();
        private final Vector3f local = new Vector3f();
        private final Matrix4f matrix = new Matrix4f();
        private final Matrix4f inverse = new Matrix4f();
        private int matrixGeneration = -1;
        private boolean hasMatrix;
        private boolean invertible;


        private SkinVertexConsumer(VertexConsumer delegate, BamngRenderState.Skin skin,
                                  PoseStack pose) {
            this.delegate = delegate;
            this.skin = skin;
            this.pose = pose;
        }

        /** Cache the exact part matrix that Vextris wrote the vertices through. */
        private void ensureMatrix() {
            int generation = BamngRenderHooks.bonePivotGeneration();
            if (this.hasMatrix && generation == this.matrixGeneration) {
                return;
            }
            Matrix4f current = this.pose.last().pose();
            this.matrix.set(current);
            this.part.set(current);
            this.invertible = Math.abs(current.determinant()) > 1.0e-9;
            if (this.invertible) {
                this.inverse.set(current).invert();
            }
            this.matrixGeneration = generation;
            this.hasMatrix = true;
        }

        @Override
        public VertexConsumer vertex(double x, double y, double z) {
            relief.zero();
            slope.identity();
            vertexCalls++;
            BamngRenderStats.vertex();
            if (BamngRenderHooks.rigidBone() || !skin.active()) {
                delegate.vertex((float)x,(float)y,(float)z);
                return this;
            }
            ensureMatrix();
            if (!this.invertible) {
                this.delegate.vertex((float) x, (float) y, (float) z);
                return this;
            }
            // Undo the exact matrix Vextris used for this part.  The result is
            // the authored model space in blocks (the T15 front shell spans
            // z=-2.39..0.07, x=+/-0.89), not 1/16-block units.
            this.local.set((float) x, (float) y, (float) z);
            this.inverse.transformPosition(this.local);
            // Vextris stores vertices in bone-pivot-local blocks.  The pose
            // that was inverted above also contains the bone pivot translation,
            // so adding the current pivot restores full authored model space.
            // The body bone pivot is zero; hood/tailgate/wipers are not.
            double px = BamngRenderHooks.bonePivotX();
            double py = BamngRenderHooks.bonePivotY();
            double pz = BamngRenderHooks.bonePivotZ();
            double rx = this.local.x + px;
            double ry = this.local.y + py;
            double rz = this.local.z + pz;

            // One local displacement field for all impact directions.
            point.set((float)rx,(float)ry,(float)rz);
            skin.applyLocal(point, BamngRenderState.Skin.vertexKey(rx,ry,rz),relief,slope);
            point.add(relief);
            double lx=point.x, ly=point.y, lz=point.z;
            double vx = lx - rx;
            double vy = ly - ry;
            double vz = lz - rz;
            BamngRenderState.noteVisualDelta(vx, vy, vz);

            // Transform the corrected model-space position back through the
            // same part matrix Vextris would have used.  The pivot is part of
            // that matrix already: subtract it here so the hood does not
            // receive a second pivot translation and float away from the cab.
            this.local.set((float) (lx - px), (float) (ly - py), (float) (lz - pz));
            this.matrix.transformPosition(this.local);
            this.delegate.vertex(this.local.x, this.local.y, this.local.z);
            return this;
        }

        @Override
        public VertexConsumer color(int red, int green, int blue, int alpha) {
            this.delegate.color(red, green, blue, alpha);
            return this;
        }

        @Override
        public VertexConsumer uv(float u, float v) {
            this.delegate.uv(u, v);
            return this;
        }

        @Override
        public VertexConsumer overlayCoords(int u, int v) {
            this.delegate.overlayCoords(u, v);
            return this;
        }

        @Override
        public VertexConsumer uv2(int u, int v) {
            this.delegate.uv2(u, v);
            return this;
        }

        @Override
        public VertexConsumer normal(float x, float y, float z) {
            if ((slope.m01!=0 || slope.m02!=0 || slope.m10!=0 || slope.m12!=0 ||
                    slope.m20!=0 || slope.m21!=0) && slope.determinant()>1e-5f) {
                // Undo the part normal transform, apply J^-T, return to view space.
                part.transformTranspose(x,y,z,normal);
                slope.cofactor().transform(normal);
                pose.last().normal().transform(normal);
                if (normal.lengthSquared()>1e-10f && normal.isFinite()) {
                    normal.normalize();
                    delegate.normal(normal.x,normal.y,normal.z);
                    return this;
                }
            }
            delegate.normal(x,y,z);
            return this;
        }

        @Override
        public void defaultColor(int red, int green, int blue, int alpha) {
            this.delegate.defaultColor(red, green, blue, alpha);
        }

        @Override
        public void unsetDefaultColor() {
            this.delegate.unsetDefaultColor();
        }

        @Override
        public void endVertex() {
            this.delegate.endVertex();
        }

    }
}
