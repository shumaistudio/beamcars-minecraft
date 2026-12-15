package dev.beamcars.net;

import net.minecraft.network.RegistryFriendlyByteBuf;
import net.minecraft.network.codec.StreamCodec;
import net.minecraft.network.protocol.common.custom.CustomPacketPayload;
import net.minecraft.resources.Identifier;

/** C2S: レンチ画面での設定変更 */
public record TunePayload(int entityId, TuneData data) implements CustomPacketPayload {
    public static final Type<TunePayload> TYPE = new Type<>(Identifier.fromNamespaceAndPath("beamcars", "tune"));
    public static final StreamCodec<RegistryFriendlyByteBuf, TunePayload> CODEC = StreamCodec.of(
        (buf, p) -> { buf.writeVarInt(p.entityId); p.data.write(buf); },
        buf -> new TunePayload(buf.readVarInt(), TuneData.read(buf)));

    @Override
    public Type<? extends CustomPacketPayload> type() { return TYPE; }
}
