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
    public static final Item TRUCK = reg("truck", 1);
    public static final Item GT = reg("gt", 2);
    public static final Item AE86 = reg("ae86", 3);

    private static Item reg(String name, int type) {
        Identifier id = Identifier.fromNamespaceAndPath(BeamCarsMod.MOD_ID, name);
        ResourceKey<Item> key = ResourceKey.create(Registries.ITEM, id);
        return Registry.register(BuiltInRegistries.ITEM, key, new VehicleItem(type, new Item.Properties().setId(key).stacksTo(1)));
    }

    public static Item byType(int t) { return t == 1 ? TRUCK : (t == 2 ? GT : (t == 3 ? AE86 : SEDAN)); }
    public static void init() {}
}
