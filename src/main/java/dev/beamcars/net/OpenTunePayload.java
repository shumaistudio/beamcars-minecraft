package dev.beamcars.net;

import net.minecraft.network.RegistryFriendlyByteBuf;
import net.minecraft.network.codec.StreamCodec;
import net.minecraft.network.protocol.common.custom.CustomPacketPayload;
import net.minecraft.resources.Identifier;

/** S2C: レンチで車を右クリックしたとき、調整画面を開かせる */
public record OpenTunePayload(int entityId, int defEngine, String vehicleId, TuneData data) implements CustomPacketPayload {
    public static final Type<OpenTunePayload> TYPE = new Type<>(Identifier.fromNamespaceAndPath("beamcars", "open_tune"));
    public static final StreamCodec<RegistryFriendlyByteBuf, OpenTunePayload> CODEC = StreamCodec.of(
        (buf, p) -> { buf.writeVarInt(p.entityId); buf.writeVarInt(p.defEngine); buf.writeUtf(p.vehicleId); p.data.write(buf); },
        buf -> new OpenTunePayload(buf.readVarInt(), buf.readVarInt(), buf.readUtf(), TuneData.read(buf)));

    @Override
    public Type<? extends CustomPacketPayload> type() { return TYPE; }
}
