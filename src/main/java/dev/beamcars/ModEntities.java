package dev.beamcars;

import dev.beamcars.entity.VehicleEntity;
import net.minecraft.core.Registry;
import net.minecraft.core.registries.BuiltInRegistries;
import net.minecraft.core.registries.Registries;
import net.minecraft.resources.Identifier;
import net.minecraft.resources.ResourceKey;
import net.minecraft.world.entity.EntityType;
import net.minecraft.world.entity.MobCategory;

public final class ModEntities {
    private ModEntities() {}
    public static final ResourceKey<EntityType<?>> VEHICLE_KEY = ResourceKey.create(Registries.ENTITY_TYPE, Identifier.fromNamespaceAndPath(BeamCarsMod.MOD_ID, "vehicle"));
    public static final EntityType<VehicleEntity> VEHICLE = Registry.register(BuiltInRegistries.ENTITY_TYPE, VEHICLE_KEY,
        EntityType.Builder.<VehicleEntity>of(VehicleEntity::new, MobCategory.MISC).sized(2.0f, 1.6f).clientTrackingRange(12).updateInterval(1).build(VEHICLE_KEY));
    public static void init() {}
}
