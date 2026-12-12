package dev.beamcars;

import net.minecraft.core.Registry;
import net.minecraft.core.registries.BuiltInRegistries;
import net.minecraft.resources.Identifier;
import net.minecraft.sounds.SoundEvent;

public final class ModSounds {
    private ModSounds() {}
    public static final SoundEvent ENGINE = reg("engine");
    public static final SoundEvent SKID = reg("skid");
    public static final SoundEvent CRASH_SMALL = reg("crash_small");
    public static final SoundEvent CRASH_BIG = reg("crash_big");

    private static SoundEvent reg(String name) {
        Identifier id = Identifier.fromNamespaceAndPath(BeamCarsMod.MOD_ID, name);
        return Registry.register(BuiltInRegistries.SOUND_EVENT, id, SoundEvent.createVariableRangeEvent(id));
    }
    public static void init() {}
}
