package dev.beamcars;

import dev.beamcars.item.VehicleItem;
import net.minecraft.core.Registry;
import net.minecraft.core.registries.BuiltInRegistries;
import net.minecraft.core.registries.Registries;
import net.minecraft.resources.Identifier;
import net.minecraft.resources.ResourceKey;
import net.minecraft.world.item.Item;

public final class ModItems {
    private ModItems() {}
    public static final Item SEDAN = reg("sedan", 0);
    public static final Item GT = reg("gt", 1);
    public static final Item AE86 = reg("ae86", 2);
    public static final Item WRENCH = regPlain("wrench");

    private static Item reg(String name, int type) {
        Identifier id = Identifier.fromNamespaceAndPath(BeamCarsMod.MOD_ID, name);
        ResourceKey<Item> key = ResourceKey.create(Registries.ITEM, id);
        return Registry.register(BuiltInRegistries.ITEM, key, new VehicleItem(type, new Item.Properties().setId(key).stacksTo(1)));
    }

    private static Item regPlain(String name) {
        Identifier id = Identifier.fromNamespaceAndPath(BeamCarsMod.MOD_ID, name);
        ResourceKey<Item> key = ResourceKey.create(Registries.ITEM, id);
        return Registry.register(BuiltInRegistries.ITEM, key, new Item(new Item.Properties().setId(key).stacksTo(1)));
    }

    public static Item byType(int t) { return t == 1 ? GT : (t == 2 ? AE86 : SEDAN); }
    public static void init() {}
}
