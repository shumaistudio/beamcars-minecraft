package dev.beamcars.world;

import dev.beamcars.physics.BoxSet;
import dev.beamcars.physics.CollisionWorld;
import net.minecraft.core.BlockPos;
import net.minecraft.tags.BlockTags;
import net.minecraft.tags.FluidTags;
import net.minecraft.util.Mth;
import net.minecraft.world.level.Level;
import net.minecraft.world.level.block.state.BlockState;
import net.minecraft.world.level.material.FluidState;
import net.minecraft.world.phys.shapes.Shapes;
import net.minecraft.world.phys.shapes.VoxelShape;

/** ワールドのブロック衝突形状を物理エンジン用のBoxSetへ変換する。 */
public final class LevelCollision implements CollisionWorld {
    private final Level level;
    private final BlockPos.MutableBlockPos mp = new BlockPos.MutableBlockPos();

    public LevelCollision(Level level) { this.level = level; }

    @Override
    public boolean gather(BoxSet out, double minX, double minY, double minZ, double maxX, double maxY, double maxZ) {
        out.clear();
        int minBuild = level.dimensionType().minY();
        int maxBuild = minBuild + level.dimensionType().height() - 1;
        int x0 = Mth.floor(minX), x1 = Mth.floor(maxX), z0 = Mth.floor(minZ), z1 = Mth.floor(maxZ);
        int y0 = Math.max(minBuild, Mth.floor(minY)), y1 = Math.min(maxBuild, Mth.floor(maxY));
        for (int cx = x0 >> 4; cx <= x1 >> 4; cx++) {
            for (int cz = z0 >> 4; cz <= z1 >> 4; cz++) {
                if (!level.hasChunkAt(mp.set(cx << 4, 64, cz << 4))) return false;
            }
        }
        for (int x = x0; x <= x1; x++) {
            for (int z = z0; z <= z1; z++) {
                for (int y = y0; y <= y1; y++) {
                    mp.set(x, y, z);
                    BlockState s = level.getBlockState(mp);
                    if (s.isAir()) continue;
                    FluidState f = s.getFluidState();
                    if (!f.isEmpty() && f.is(FluidTags.WATER)) {
                        out.addWater(x, y, z, x + 1, y + f.getHeight(level, mp), z + 1);
                    }
                    VoxelShape sh = s.getCollisionShape(level, mp);
                    if (sh.isEmpty()) continue;
                    final float grip = gripOf(s);
                    final boolean free = level.getBlockState(mp.set(x, y + 1, z)).getCollisionShape(level, mp).isEmpty();
                    final double bx = x, by = y, bz = z;
                    if (sh == Shapes.block()) {
                        out.add(bx, by, bz, bx + 1, by + 1, bz + 1, grip, free);
                    } else {
                        sh.forAllBoxes((a, b, c, d, e, g) -> out.add(bx + a, by + b, bz + c, bx + d, by + e, bz + g, grip, free));
                    }
                }
            }
        }
        return true;
    }

    /** 路面グリップ係数 (1.0 = 舗装路相当) */
    private static float gripOf(BlockState s) {
        if (s.is(BlockTags.ICE)) return 0.12f;
        if (s.is(BlockTags.SNOW)) return 0.45f;
        if (s.is(BlockTags.SAND)) return 0.55f;
        if (s.is(BlockTags.DIRT)) return 0.68f;
        return 1.0f;
    }
}
