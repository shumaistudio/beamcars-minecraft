package dev.beamcars.client;

import dev.beamcars.Config;
import dev.beamcars.ModEntities;
import dev.beamcars.entity.VehicleEntity;
import dev.beamcars.net.InputPayload;
import dev.beamcars.net.StatePayload;
import net.fabricmc.api.ClientModInitializer;
import net.fabricmc.fabric.api.client.event.lifecycle.v1.ClientTickEvents;
import net.fabricmc.fabric.api.client.networking.v1.ClientPlayNetworking;
import net.fabricmc.fabric.api.client.rendering.v1.EntityRendererRegistry;
import net.minecraft.client.Minecraft;
import net.minecraft.world.entity.Entity;

public class BeamCarsClient implements ClientModInitializer {
    @Override
    public void onInitializeClient() {
        EntityRendererRegistry.register(ModEntities.VEHICLE, VehicleRenderer::new);

        ClientPlayNetworking.registerGlobalReceiver(StatePayload.TYPE, (payload, context) -> {
            var level = context.client().level;
            if (level == null) return;
            Entity e = level.getEntity(payload.entityId());
            if (e instanceof VehicleEntity v) v.acceptState(payload);
        });

        ClientPlayNetworking.registerGlobalReceiver(dev.beamcars.net.OpenTunePayload.TYPE, (payload, context) -> context.client().setScreen(new TuneScreen(payload)));

        if (Config.sounds) VehicleEntity.CLIENT_ON_FIRST_TICK = VehicleSoundInstance::startFor;

        // 運転入力: W=アクセル S=ブレーキ/後退 A/D=ステア Space=サイドブレーキ
        ClientTickEvents.END_CLIENT_TICK.register(client -> {
            var p = client.player;
            if (p == null || client.getConnection() == null) return;
            if (p.getVehicle() instanceof VehicleEntity v && v.getFirstPassenger() == p) {
                var o = client.options;
                int f = o.keyUp.isDown() ? 100 : 0;
                int b = o.keyDown.isDown() ? 100 : 0;
                int s = (o.keyRight.isDown() ? 100 : 0) - (o.keyLeft.isDown() ? 100 : 0);
                ClientPlayNetworking.send(new InputPayload((byte) f, (byte) b, (byte) s, o.keyJump.isDown()));
            }
        });
    }
}
