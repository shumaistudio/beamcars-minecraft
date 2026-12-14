package dev.beamcars.item;

import dev.beamcars.ModEntities;
import dev.beamcars.entity.VehicleEntity;
import net.minecraft.world.InteractionResult;
import net.minecraft.world.entity.player.Player;
import net.minecraft.world.item.Item;
import net.minecraft.world.item.context.UseOnContext;
import net.minecraft.world.level.Level;
import net.minecraft.world.phys.Vec3;

/** 地面に右クリックで車を設置する。 */
public class VehicleItem extends Item {
    private final int vtype;

    public VehicleItem(int vtype, Properties props) {
        super(props);
        this.vtype = vtype;
    }

    @Override
    public InteractionResult useOn(UseOnContext ctx) {
        Level level = ctx.getLevel();
        if (level.isClientSide()) return InteractionResult.SUCCESS;
        Player pl = ctx.getPlayer();
        Vec3 hit = ctx.getClickLocation();
        double gy = ctx.getClickedFace() == net.minecraft.core.Direction.UP ? hit.y : ctx.getClickedPos().getY() + 1.0;
        if (VehicleEntity.tooCloseToOtherVehicle(level, hit.x, gy, hit.z)) {
            if (pl != null) pl.displayClientMessage(net.minecraft.network.chat.Component.translatable("message.beamcars.too_close"), true);
            return InteractionResult.FAIL;
        }
        VehicleEntity e = new VehicleEntity(ModEntities.VEHICLE, level);
        e.setup(vtype, hit.x, gy + 0.02, hit.z, pl != null ? pl.getYRot() : 0f);
        level.addFreshEntity(e);
        if (pl == null || !pl.getAbilities().instabuild) ctx.getItemInHand().shrink(1);
        return InteractionResult.SUCCESS;
    }
}
