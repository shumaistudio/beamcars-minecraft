package dev.beamcars.client;

import dev.beamcars.physics.VehicleFrame;
import net.minecraft.client.renderer.entity.state.EntityRenderState;

public class VehicleRenderState extends EntityRenderState {
    public int vtype;
    public boolean valid;
    public double[] rx = new double[0], ry = new double[0], rz = new double[0]; // 描画原点相対のノード位置
    public final float[] spin = new float[4];
    public float steer;
    public boolean braking, reverse;
    public float damage;     // 0..1
    public final VehicleFrame frame = new VehicleFrame();
    public int light;
    public int partMask;
    public boolean[] orphan;   // 千切れた塊のノード
}
