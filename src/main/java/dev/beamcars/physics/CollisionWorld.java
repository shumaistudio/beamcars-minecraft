package dev.beamcars.physics;

/** ワールドから衝突ボックスを集める抽象。Mod側(LevelCollision)とテスト用の両方で実装する。 */
public interface CollisionWorld {
    /** 指定範囲の衝突ボックスをoutへ詰める。チャンク未ロード等で物理を回せない場合はfalse。 */
    boolean gather(BoxSet out, double minX, double minY, double minZ, double maxX, double maxY, double maxZ);
}
