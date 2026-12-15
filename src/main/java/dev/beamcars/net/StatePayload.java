package dev.beamcars.net;

import net.minecraft.network.RegistryFriendlyByteBuf;
import net.minecraft.network.codec.StreamCodec;
import net.minecraft.network.protocol.common.custom.CustomPacketPayload;
import net.minecraft.resources.Identifier;

/**
 * S2C: 車両の全ノード位置(アンカー相対, 1/2048 m)・車輪状態・エンジン状態。
 * nodes は 3*n 個の short。
 */
public record StatePayload(int entityId, long tick, int parts, int vtype, double ax, double ay, double az, short[] nodes,
                           float[] spin, float steer, short rpm, byte gear, byte slip, byte flags, short speed, byte damage, int debris, int[] farIdx, float[] farRel, byte engine, byte[] orphan)
        implements CustomPacketPayload {
    public static final int F_BRAKE = 1, F_REVERSE = 2, F_THROTTLE = 4, F_ASLEEP = 8, F_HANDBRAKE = 16;
    public static final double SCALE = 2048.0;
    public static final Type<StatePayload> TYPE = new Type<>(Identifier.fromNamespaceAndPath("beamcars", "state"));
    public static final StreamCodec<RegistryFriendlyByteBuf, StatePayload> CODEC = StreamCodec.of(StatePayload::write, StatePayload::read);

    private static void write(RegistryFriendlyByteBuf b, StatePayload p) {
        b.writeVarInt(p.entityId); b.writeLong(p.tick); b.writeInt(p.parts); b.writeByte(p.vtype);
        b.writeDouble(p.ax); b.writeDouble(p.ay); b.writeDouble(p.az);
        b.writeVarInt(p.nodes.length);
        for (short s : p.nodes) b.writeShort(s);
        for (int i = 0; i < 4; i++) b.writeFloat(p.spin[i]);
        b.writeFloat(p.steer); b.writeShort(p.rpm); b.writeByte(p.gear); b.writeByte(p.slip); b.writeByte(p.flags);
        b.writeShort(p.speed); b.writeByte(p.damage); b.writeInt(p.debris);
        b.writeVarInt(p.farIdx.length);
        for (int i = 0; i < p.farIdx.length; i++) { b.writeVarInt(p.farIdx[i]); b.writeFloat(p.farRel[3 * i]); b.writeFloat(p.farRel[3 * i + 1]); b.writeFloat(p.farRel[3 * i + 2]); }
        b.writeByte(p.engine); b.writeVarInt(p.orphan.length); for (byte o : p.orphan) b.writeByte(o);
    }

    private static StatePayload read(RegistryFriendlyByteBuf b) {
        int id = b.readVarInt(); long tick = b.readLong(); int parts = b.readInt(); int t = b.readByte();
        double ax = b.readDouble(), ay = b.readDouble(), az = b.readDouble();
        int n = b.readVarInt();
        if (n < 0 || n > 3 * 512) throw new IllegalStateException("bad node count");
        short[] nodes = new short[n];
        for (int i = 0; i < n; i++) nodes[i] = b.readShort();
        float[] spin = new float[4];
        for (int i = 0; i < 4; i++) spin[i] = b.readFloat();
        float steer = b.readFloat(); short rpm = b.readShort(); byte gear = b.readByte(); byte slip = b.readByte(); byte flags = b.readByte();
        short speed = b.readShort(); byte dmg = b.readByte(); int debris = b.readInt();
        int fc = b.readVarInt();
        if (fc < 0 || fc > 512) throw new IllegalStateException("bad far count");
        int[] fi = new int[fc]; float[] fr = new float[3 * fc];
        for (int i = 0; i < fc; i++) { fi[i] = b.readVarInt(); fr[3 * i] = b.readFloat(); fr[3 * i + 1] = b.readFloat(); fr[3 * i + 2] = b.readFloat(); }
        byte eng = b.readByte(); int oc = b.readVarInt();
        if (oc < 0 || oc > 128) throw new IllegalStateException("bad orphan size");
        byte[] orphan = new byte[oc];
        for (int i = 0; i < oc; i++) orphan[i] = b.readByte();
        return new StatePayload(id, tick, parts, t, ax, ay, az, nodes, spin, steer, rpm, gear, slip, flags, speed, dmg, debris, fi, fr, eng, orphan);
    }

    @Override
    public Type<? extends CustomPacketPayload> type() { return TYPE; }
}
