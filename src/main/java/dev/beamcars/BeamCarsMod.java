package dev.beamcars;

import dev.beamcars.command.BeamCarsCommand;
import dev.beamcars.entity.VehicleEntity;
import dev.beamcars.net.InputPayload;
import dev.beamcars.net.StatePayload;
import net.fabricmc.api.ModInitializer;
import net.fabricmc.fabric.api.command.v2.CommandRegistrationCallback;
import net.fabricmc.fabric.api.itemgroup.v1.ItemGroupEvents;
import net.fabricmc.fabric.api.networking.v1.PayloadTypeRegistry;
import net.fabricmc.fabric.api.networking.v1.ServerPlayNetworking;
import net.minecraft.world.item.CreativeModeTabs;
import org.slf4j.Logger;
import org.slf4j.LoggerFactory;

public class BeamCarsMod implements ModInitializer {
    public static final String MOD_ID = "beamcars";
    public static final Logger LOGGER = LoggerFactory.getLogger(MOD_ID);

    @Override
    public void onInitialize() {
        Config.load();
        ModSounds.init();
        ModEntities.init();
        ModItems.init();

        PayloadTypeRegistry.playS2C().register(StatePayload.TYPE, StatePayload.CODEC);
        PayloadTypeRegistry.playC2S().register(InputPayload.TYPE, InputPayload.CODEC);
        PayloadTypeRegistry.playS2C().register(dev.beamcars.net.OpenTunePayload.TYPE, dev.beamcars.net.OpenTunePayload.CODEC);
        PayloadTypeRegistry.playC2S().register(dev.beamcars.net.TunePayload.TYPE, dev.beamcars.net.TunePayload.CODEC);
        ServerPlayNetworking.registerGlobalReceiver(dev.beamcars.net.TunePayload.TYPE, (payload, context) -> {
            var player = context.player();
            boolean wrench = player.getMainHandItem().is(ModItems.WRENCH) || player.getOffhandItem().is(ModItems.WRENCH);
            if (wrench && player.level().getEntity(payload.entityId()) instanceof VehicleEntity v && v.distanceToSqr(player) < 144.0) {
                v.applyTune(payload.data());
            }
        });

        ServerPlayNetworking.registerGlobalReceiver(InputPayload.TYPE, (payload, context) -> {
            var player = context.player();
            if (player.getVehicle() instanceof VehicleEntity v && v.getFirstPassenger() == player) {
                v.setInput(payload.forward() / 100.0, payload.back() / 100.0, payload.steer() / 100.0, payload.handbrake());
            }
        });

        ItemGroupEvents.modifyEntriesEvent(CreativeModeTabs.TOOLS_AND_UTILITIES).register(entries -> {
            entries.accept(ModItems.SEDAN);
            entries.accept(ModItems.GT);
            entries.accept(ModItems.AE86);
            entries.accept(ModItems.WRENCH);
        });

        CommandRegistrationCallback.EVENT.register((dispatcher, registryAccess, environment) -> BeamCarsCommand.register(dispatcher));
        LOGGER.info("BeamCars loaded: soft-body vehicles ready");
    }
}
