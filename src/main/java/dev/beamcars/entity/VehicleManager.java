package dev.beamcars.entity;

import dev.beamcars.physics.VehiclePhysics;
import net.minecraft.server.level.ServerLevel;

import java.util.ArrayList;
import java.util.List;
import java.util.Map;
import java.util.WeakHashMap;

/**
 * 同一ワールドの全車両を同じサブステップで同時に進め、車両同士の接触力を計算する。
 * 各車両エンティティのtickから呼ばれるが、1ゲームtickにつき1回しか実行されない。
 */
public final class VehicleManager {
    private VehicleManager() {}

    private static final class State { final List<VehicleEntity> list = new ArrayList<>(); long last = -1; }
    private static final Map<ServerLevel, State> STATE = new WeakHashMap<>();

    public static void register(ServerLevel level, VehicleEntity e) {
        State st = STATE.computeIfAbsent(level, k -> new State());
        if (!st.list.contains(e)) st.list.add(e);
    }

    public static void tick(ServerLevel level) {
        State st = STATE.get(level);
        if (st == null) return;
        long gt = level.getGameTime();
        if (st.last == gt) return;
        st.last = gt;
        st.list.removeIf(e -> e.isRemoved() || e.level() != level);
        List<VehicleEntity> vs = st.list;

        // 走行中の車が近づいたら、眠っている車を起こす
        for (int i = 0; i < vs.size(); i++) {
            for (int j = i + 1; j < vs.size(); j++) {
                VehicleEntity a = vs.get(i), b = vs.get(j);
                VehiclePhysics pa = a.physics(), pb = b.physics();
                if (pa == null || pb == null) continue;
                if (!a.getBoundingBox().inflate(1.0).intersects(b.getBoundingBox())) continue;
                if (pa.asleep && !pb.asleep && Math.abs(pb.speedFwd) > 0.3) pa.wake();
                else if (pb.asleep && !pa.asleep && Math.abs(pa.speedFwd) > 0.3) pb.wake();
            }
        }

        List<VehiclePhysics> run = new ArrayList<>();
        for (VehicleEntity e : vs) if (e.beginForManager()) run.add(e.physics());
        if (run.isEmpty()) return;

        int subs = run.get(0).substeps;
        for (VehiclePhysics p : run) subs = Math.max(subs, p.substeps);
        double dt = VehiclePhysics.TICK / subs;
        for (VehiclePhysics p : run) p.substeps = subs;
        for (int s = 0; s < subs; s++) {
            for (VehiclePhysics p : run) { p.prepSub(s); p.substepForces(dt); }
            for (int i = 0; i < run.size(); i++) for (int j = i + 1; j < run.size(); j++) VehiclePhysics.collide(run.get(i), run.get(j));
            for (VehiclePhysics p : run) p.integrateStep(dt);
        }
        for (VehiclePhysics p : run) p.endTick();
    }
}
