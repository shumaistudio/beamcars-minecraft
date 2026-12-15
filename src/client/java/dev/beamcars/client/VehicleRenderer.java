package dev.beamcars.client;

import com.mojang.blaze3d.vertex.PoseStack;
import com.mojang.blaze3d.vertex.VertexConsumer;
import dev.beamcars.entity.VehicleEntity;
import dev.beamcars.net.StatePayload;
import dev.beamcars.physics.VehicleBuilder;
import net.minecraft.client.renderer.SubmitNodeCollector;
import net.minecraft.client.renderer.entity.EntityRenderer;
import net.minecraft.client.renderer.entity.EntityRendererProvider;
import net.minecraft.client.renderer.rendertype.RenderTypes;
import net.minecraft.client.renderer.state.CameraRenderState;
import net.minecraft.client.renderer.texture.OverlayTexture;
import net.minecraft.resources.Identifier;

public class VehicleRenderer extends EntityRenderer<VehicleEntity, VehicleRenderState> {
    private static final Identifier TEXTURE = Identifier.fromNamespaceAndPath("beamcars", "textures/entity/vehicle.png");

    public VehicleRenderer(EntityRendererProvider.Context ctx) {
        super(ctx);
    }

    @Override
    public VehicleRenderState createRenderState() { return new VehicleRenderState(); }

    @Override
    public void extractRenderState(VehicleEntity e, VehicleRenderState s, float pt) {
        super.extractRenderState(e, s, pt);
        s.vtype = e.vtype();
        s.light = s.lightCoords;
        if (!e.hasSnapshot || e.curX == null) { s.valid = false; return; }
        VehicleBuilder.Built B = VehicleBuilder.get(e.def());
        int n = e.curX.length;
        if (n != B.n) { s.valid = false; return; }
        if (s.rx.length != n) { s.rx = new double[n]; s.ry = new double[n]; s.rz = new double[n]; }
        for (int i = 0; i < n; i++) {
            s.rx[i] = lerp(e.prevX[i], e.curX[i], pt) - s.x;
            s.ry[i] = lerp(e.prevY[i], e.curY[i], pt) - s.y;
            s.rz[i] = lerp(e.prevZ[i], e.curZ[i], pt) - s.z;
        }
        for (int i = 0; i < 4; i++) s.spin[i] = e.prevSpin[i] + (e.curSpin[i] - e.prevSpin[i]) * pt;
        s.steer = e.prevSteer + (e.curSteer - e.prevSteer) * pt;
        s.braking = (e.flagsC & StatePayload.F_BRAKE) != 0;
        s.reverse = (e.flagsC & StatePayload.F_REVERSE) != 0;
        s.damage = e.damagePct / 100f;
        s.partMask = e.partsC;
        s.orphan = e.orphanC;
        s.frame.compute(e.def(), B, s.rx, s.ry, s.rz);
        s.valid = true;
    }

    private static double lerp(double a, double b, double t) { return a + (b - a) * t; }

    @Override
    public void submit(VehicleRenderState s, PoseStack pose, SubmitNodeCollector queue, CameraRenderState cam) {
        super.submit(s, pose, queue, cam);
        if (!s.valid) return;
        VehicleMesh mesh = VehicleMesh.get(s.vtype);
        // 不透明パスと半透明(ガラス)パスを分けて頂点を溜める
        final VertexList body = new VertexList(), glass = new VertexList();
        mesh.emit(s, body, glass);
        // 描画順を明示: 不透明(order 0) → 半透明ガラス(order 1)。順序が不定だとガラスが先に深度を書いて車体が窓越しに消える
        queue.order(0).submitCustomGeometry(pose, RenderTypes.entityCutoutNoCull(TEXTURE), (p, vc) -> body.flush(p, vc));
        if (glass.count > 0) queue.order(1).submitCustomGeometry(pose, RenderTypes.entityTranslucent(TEXTURE), (p, vc) -> glass.flush(p, vc));
    }

    /** 頂点の一時バッファ。コマンド実行時にVertexConsumerへ流す。 */
    private static final class VertexList implements MeshSink {
        float[] d = new float[8 * 4096];
        int[] c = new int[2 * 4096];
        int count;

        @Override
        public void vertex(float x, float y, float z, float nx, float ny, float nz, int argb, int light) {
            if ((count + 1) * 8 > d.length) { d = java.util.Arrays.copyOf(d, d.length * 2); c = java.util.Arrays.copyOf(c, c.length * 2); }
            int o = count * 8;
            d[o] = x; d[o + 1] = y; d[o + 2] = z; d[o + 3] = nx; d[o + 4] = ny; d[o + 5] = nz;
            c[count * 2] = argb; c[count * 2 + 1] = light;
            count++;
        }

        void flush(PoseStack.Pose pose, VertexConsumer vc) {
            for (int i = 0; i < count; i++) {
                int o = i * 8;
                vc.addVertex(pose, d[o], d[o + 1], d[o + 2])
                    .setColor(c[i * 2])
                    .setUv(0.5f, 0.5f)
                    .setOverlay(OverlayTexture.NO_OVERLAY)
                    .setLight(c[i * 2 + 1])
                    .setNormal(pose, d[o + 3], d[o + 4], d[o + 5]);
            }
        }
    }
}
