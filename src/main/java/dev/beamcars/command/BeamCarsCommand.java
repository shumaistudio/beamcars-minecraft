package dev.beamcars.command;

import com.mojang.brigadier.CommandDispatcher;
import com.mojang.brigadier.exceptions.CommandSyntaxException;
import dev.beamcars.ModEntities;
import dev.beamcars.entity.VehicleEntity;
import dev.beamcars.physics.VehicleDefs;
import net.minecraft.commands.CommandSourceStack;
import net.minecraft.commands.Commands;
import net.minecraft.network.chat.Component;
import net.minecraft.server.level.ServerLevel;
import net.minecraft.server.level.ServerPlayer;
import net.minecraft.world.phys.Vec3;

import java.util.Comparator;
import java.util.List;

/** /beamcars spawn <sedan|truck|gt> | repair | remove | info */
public final class BeamCarsCommand {
    private BeamCarsCommand() {}

    public static void register(CommandDispatcher<CommandSourceStack> d) {
        var spawn = Commands.literal("spawn");
        for (var def : VehicleDefs.ALL) {
            final int t = def.typeId;
            spawn.then(Commands.literal(def.id).executes(c -> spawn(c.getSource(), t)));
        }
        d.register(Commands.literal("beamcars")
            .then(spawn)
            .then(Commands.literal("repair").executes(c -> nearest(c.getSource(), false)))
            .then(Commands.literal("remove").executes(c -> nearest(c.getSource(), true)))
            .then(Commands.literal("info").executes(c -> info(c.getSource()))));
    }

    private static int spawn(CommandSourceStack src, int type) throws CommandSyntaxException {
        ServerPlayer p = src.getPlayerOrException();
        ServerLevel level = src.getLevel();
        Vec3 look = p.getLookAngle();
        double x = p.getX() + look.x * 5, z = p.getZ() + look.z * 5;
        if (VehicleEntity.tooCloseToOtherVehicle(level, x, p.getY(), z)) {
            src.sendFailure(Component.translatable("message.beamcars.too_close"));
            return 0;
        }
        VehicleEntity e = new VehicleEntity(ModEntities.VEHICLE, level);
        e.setup(type, x, p.getY() + 0.1, z, p.getYRot());
        level.addFreshEntity(e);
        src.sendSuccess(() -> Component.literal("Spawned " + VehicleDefs.byId(type).id), false);
        return 1;
    }

    private static VehicleEntity find(CommandSourceStack src) throws CommandSyntaxException {
        ServerPlayer p = src.getPlayerOrException();
        List<VehicleEntity> list = src.getLevel().getEntitiesOfClass(VehicleEntity.class, p.getBoundingBox().inflate(10));
        return list.stream().min(Comparator.comparingDouble(e -> e.distanceToSqr(p))).orElse(null);
    }

    private static int nearest(CommandSourceStack src, boolean remove) throws CommandSyntaxException {
        VehicleEntity v = find(src);
        if (v == null) { src.sendFailure(Component.literal("No vehicle within 10 blocks")); return 0; }
        if (remove) v.discard(); else v.repair();
        src.sendSuccess(() -> Component.literal(remove ? "Vehicle removed" : "Vehicle repaired"), false);
        return 1;
    }

    private static int info(CommandSourceStack src) throws CommandSyntaxException {
        VehicleEntity v = find(src);
        if (v == null || v.physics() == null) { src.sendFailure(Component.literal("No vehicle nearby")); return 0; }
        var p = v.physics();
        src.sendSuccess(() -> Component.literal(String.format("%s: nodes=%d beams=%d broken=%d damage=%.0f%% speed=%.0f km/h gear=%d",
            p.def.id, p.n, p.m, p.brokenCount(), p.damageRatio() * 100, p.speedKmh(), p.gear)), false);
        return 1;
    }
}
