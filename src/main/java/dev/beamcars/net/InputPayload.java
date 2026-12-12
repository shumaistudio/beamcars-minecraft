package dev.beamcars.net;

import net.minecraft.network.RegistryFriendlyByteBuf;
import net.minecraft.network.codec.StreamCodec;
import net.minecraft.network.protocol.common.custom.CustomPacketPayload;
import net.minecraft.resources.Identifier;

/** C2S: 運転入力。forward/back は 0..100, steer は -100..100。 */
public record InputPayload(byte forward, byte back, byte steer, boolean handbrake) implements CustomPacketPayload {
    public static final Type<InputPayload> TYPE = new Type<>(Identifier.fromNamespaceAndPath("beamcars", "input"));
    public static final StreamCodec<RegistryFriendlyByteBuf, InputPayload> CODEC = StreamCodec.of(
        (buf, p) -> { buf.writeByte(p.forward); buf.writeByte(p.back); buf.writeByte(p.steer); buf.writeBoolean(p.handbrake); },
        buf -> new InputPayload(buf.readByte(), buf.readByte(), buf.readByte(), buf.readBoolean()));

    @Override
    public Type<? extends CustomPacketPayload> type() { return TYPE; }
}
