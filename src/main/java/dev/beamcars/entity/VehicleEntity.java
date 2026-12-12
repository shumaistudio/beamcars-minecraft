package dev.beamcars.entity;

import dev.beamcars.BeamCarsMod;
import dev.beamcars.Config;
import dev.beamcars.ModItems;
import dev.beamcars.ModSounds;
import dev.beamcars.net.StatePayload;
import dev.beamcars.physics.Inputs;
import dev.beamcars.physics.VehicleBuilder;
import dev.beamcars.physics.VehicleDef;
import dev.beamcars.physics.VehicleDefs;
import dev.beamcars.physics.VehicleFrame;
import dev.beamcars.physics.VehiclePhysics;
import dev.beamcars.world.LevelCollision;
import net.fabricmc.fabric.api.networking.v1.PlayerLookup;
import net.fabricmc.fabric.api.networking.v1.ServerPlayNetworking;
import net.minecraft.core.particles.ParticleTypes;
import net.minecraft.network.syncher.EntityDataAccessor;
import net.minecraft.network.syncher.EntityDataSerializers;
import net.minecraft.network.syncher.SynchedEntityData;
import net.minecraft.server.level.ServerLevel;
import net.minecraft.server.level.ServerPlayer;
import net.minecraft.sounds.SoundSource;
import net.minecraft.util.Mth;
import net.minecraft.world.InteractionHand;
import net.minecraft.world.InteractionResult;
import net.minecraft.world.damagesource.DamageSource;
import net.minecraft.world.entity.Entity;
import net.minecraft.world.entity.EntityType;
import net.minecraft.world.entity.LivingEntity;
import net.minecraft.world.entity.player.Player;
import net.minecraft.world.item.ItemStack;
import net.minecraft.world.item.Items;
import net.minecraft.world.level.Level;
import net.minecraft.world.level.storage.ValueInput;
import net.minecraft.world.level.storage.ValueOutput;
import net.minecraft.world.phys.AABB;
import net.minecraft.world.phys.Vec3;

import java.util.function.Consumer;

/**
 * ノード&ビーム車両。物理はサーバ側で実行し、全ノード位置を毎ティック配信する。
 * クライアントは受信した2つのスナップショットを補間して変形メッシュを描画する。
 */
public class VehicleEntity extends Entity {
    private static final EntityDataAccessor<Integer> DATA_TYPE = SynchedEntityData.defineId(VehicleEntity.class, EntityDataSerializers.INT);

    /** クライアント初期化側がエンジン音などを仕込むためのフック */
    public static Consumer<VehicleEntity> CLIENT_ON_FIRST_TICK = e -> {};

    // ---- サーバ ----
    private VehiclePhysics physics;
    private LevelCollision collision;
    private final Inputs inputs = new Inputs();
    private int inputAge = 100;
    private String pendingState = "";
    private double spawnYawRad;
    private boolean spawnPending = true;
    private int syncTimer;
    private int crashCooldown;

    // ---- 共有 ----
    private final VehicleFrame frame = new VehicleFrame();
    private boolean frameValid;
    private final double[] tmp = new double[3];

    // ---- クライアント スナップショット ----
    public double[] prevX, prevY, prevZ, curX, curY, curZ;
    public float[] prevSpin = new float[4], curSpin = new float[4];
    public float prevSteer, curSteer;
    public int rpm, gearC, speedKmh, damagePct;
    public byte flagsC, slipC;
    public boolean hasSnapshot;
    private boolean clientStarted;

    public VehicleEntity(EntityType<? extends VehicleEntity> type, Level level) {
        super(type, level);
        this.setNoGravity(true);
    }

    // =========================================================== 設定
    public void setup(int vtype, double x, double groundY, double z, float yawDeg) {
        this.entityData.set(DATA_TYPE, vtype);
        this.spawnYawRad = Math.toRadians(yawDeg);
        this.setPos(x, groundY, z);
        this.setYRot(yawDeg);
    }

    public int vtype() { return this.entityData.get(DATA_TYPE); }
    public VehicleDef def() { return VehicleDefs.byId(vtype()); }
    public VehicleFrame frame() { return frame; }
    public boolean frameValid() { return frameValid; }
    public VehiclePhysics physics() { return physics; }

    @Override
    protected void defineSynchedData(SynchedEntityData.Builder builder) {
        builder.define(DATA_TYPE, 0);
    }

    @Override
    protected void readAdditionalSaveData(ValueInput in) {
        this.entityData.set(DATA_TYPE, in.getIntOr("Type", 0));
        this.pendingState = in.getStringOr("State", "");
        this.spawnYawRad = Math.toRadians(in.getFloatOr("SpawnYaw", 0f));
    }

    @Override
    protected void addAdditionalSaveData(ValueOutput out) {
        out.putInt("Type", vtype());
        out.putFloat("SpawnYaw", (float) Math.toDegrees(spawnYawRad));
        if (physics != null) out.putString("State", physics.serialize());
    }

    // =========================================================== 入力
    public void setInput(double f, double b, double s, boolean hb) {
        inputs.set(f, b, s, hb, true);
        inputAge = 0;
    }

    // =========================================================== tick
    @Override
    public void tick() {
        super.tick();
        if (level().isClientSide()) clientTick(); else serverTick();
    }

    private void ensurePhysics() {
        if (physics != null) return;
        physics = new VehiclePhysics(def(), getX(), getY(), getZ(), spawnYawRad);
        physics.substeps = Config.substeps;
        collision = new LevelCollision(level());
        if (!pendingState.isEmpty()) {
            if (!physics.deserialize(pendingState)) physics.resetTo(getX(), getY(), getZ(), spawnYawRad);
            pendingState = "";
        }
    }

    private void serverTick() {
        ServerLevel sl = (ServerLevel) level();
        ensurePhysics();
        physics.substeps = Config.substeps;
        inputAge++;
        Entity first = getFirstPassenger();
        Player driver = first instanceof Player p ? p : null;
        if (driver == null || inputAge > 6) inputs.set(0, 0, 0, false, driver != null);
        if (crashCooldown > 0) crashCooldown--;

        boolean stepped = physics.step(inputs, collision);
        if (physics.invalid) {
            physics.resetTo(physics.cgX, Math.max(physics.cgY - 0.6, sl.dimensionType().minY()), physics.cgZ, physics.yawRad());
        }
        syncFromPhysics();
        if (stepped) {
            effects(sl, driver);
            runOver(sl, driver);
            hudFor(driver);
        }
        syncTimer++;
        if (stepped || syncTimer >= 20) { syncTimer = 0; broadcast(); }
        updatePassengers();
    }

    private void syncFromPhysics() {
        VehiclePhysics p = physics;
        frame.compute(def(), p.B, p.px, p.py, p.pz);
        frameValid = true;
        this.setPos(p.cgX, p.cgY, p.cgZ);
        double minX = 1e18, minY = 1e18, minZ = 1e18, maxX = -1e18, maxY = -1e18, maxZ = -1e18;
        for (int i = 0; i < p.n; i++) {
            if (p.px[i] < minX) minX = p.px[i]; if (p.px[i] > maxX) maxX = p.px[i];
            if (p.py[i] < minY) minY = p.py[i]; if (p.py[i] > maxY) maxY = p.py[i];
            if (p.pz[i] < minZ) minZ = p.pz[i]; if (p.pz[i] > maxZ) maxZ = p.pz[i];
        }
        this.setBoundingBox(new AABB(minX - 0.1, minY - 0.1, minZ - 0.1, maxX + 0.1, maxY + 0.1, maxZ + 0.1));
        this.setYRot((float) Math.toDegrees(p.yawRad()));
    }

    private void updatePassengers() {
        for (Entity e : getPassengers()) positionRider(e);
    }

    private void effects(ServerLevel sl, Player driver) {
        VehiclePhysics p = physics;
        double g = p.impactAccel / 9.81;
        if (g > 7 && crashCooldown == 0) {
            crashCooldown = 6;
            float vol = (float) Mth.clamp(0.4 + g / 30.0, 0.4, 2.0);
            boolean big = g > 22;
            if (Config.sounds) {
                sl.playSound(null, p.cgX, p.cgY, p.cgZ, big ? ModSounds.CRASH_BIG : ModSounds.CRASH_SMALL, SoundSource.NEUTRAL, vol * 2.0f, 0.85f + sl.getRandom().nextFloat() * 0.3f);
            }
            sl.sendParticles(ParticleTypes.CRIT, p.cgX, p.cgY + 0.4, p.cgZ, (int) Math.min(30, g), 0.8, 0.4, 0.8, 0.4);
            if (big) sl.sendParticles(ParticleTypes.POOF, p.cgX, p.cgY + 0.4, p.cgZ, 8, 0.8, 0.3, 0.8, 0.02);
            if (driver != null && Config.crashDamage > 0 && g > 16) {
                float dmg = (float) ((g - 14) * 0.55 * Config.crashDamage);
                for (Entity e : getPassengers()) if (e instanceof LivingEntity le) le.hurtServer(sl, sl.damageSources().generic(), Math.min(dmg, 40f));
            }
        }
        if (p.scrape > 0.25) {
            sl.sendParticles(ParticleTypes.CRIT, p.scrapeX, p.scrapeY, p.scrapeZ, 2, 0.05, 0.05, 0.05, 0.25);
        }
        if (Math.abs(p.speedFwd) > 3) {
            for (int w = 0; w < 4; w++) {
                if (p.wheelContact[w] && p.wheelSlip[w] > 1.35) {
                    int h = p.B.hub[w];
                    sl.sendParticles(ParticleTypes.CLOUD, p.px[h], p.py[h] - p.def.wheelR + 0.1, p.pz[h], 1, 0.08, 0.02, 0.08, 0.01);
                }
            }
        }
    }

    private void runOver(ServerLevel sl, Player driver) {
        VehiclePhysics p = physics;
        double sp = Math.abs(p.speedFwd);
        if (sp < 4.0 || Config.runOverDamage <= 0) return;
        AABB box = getBoundingBox();
        for (LivingEntity e : sl.getEntitiesOfClass(LivingEntity.class, box)) {
            if (hasPassenger(e) || e.isSpectator()) continue;
            boolean near = false;
            for (int i = 0; i < p.n; i++) {
                if (p.B.kind[i] != VehicleBuilder.KIND_HULL) continue;
                double dx = p.px[i] - e.getX(), dz = p.pz[i] - e.getZ(), dy = p.py[i] - (e.getY() + e.getBbHeight() * 0.5);
                if (dx * dx + dz * dz < 0.55 * 0.55 && Math.abs(dy) < e.getBbHeight() * 0.6 + 0.3) { near = true; break; }
            }
            if (!near) continue;
            float dmg = (float) ((sp - 3.0) * 1.6 * Config.runOverDamage);
            e.hurtServer(sl, sl.damageSources().generic(), dmg);
            Vec3 dir = new Vec3(p.cgVX, 0, p.cgVZ).normalize();
            e.setDeltaMovement(dir.x * 0.9 + e.getDeltaMovement().x, 0.35, dir.z * 0.9 + e.getDeltaMovement().z);
            e.hurtMarked = true;
        }
    }

    private void hudFor(Player driver) {
        if (!(driver instanceof ServerPlayer sp) || (tickCount % 3) != 0) return;
        VehiclePhysics p = physics;
        String g = p.gear < 0 ? "R" : (p.gear == 0 ? "N" : Integer.toString(p.gear));
        int dmg = (int) Math.round(p.damageRatio() * 100);
        sp.displayClientMessage(net.minecraft.network.chat.Component.literal(
            String.format("%3.0f km/h   Gear %s   %4.0f rpm   Damage %d%%", p.speedKmh(), g, p.rpm, dmg)), true);
    }

    private void broadcast() {
        StatePayload pl = buildState();
        for (ServerPlayer sp : PlayerLookup.tracking(this)) ServerPlayNetworking.send(sp, pl);
    }

    private StatePayload buildState() {
        VehiclePhysics p = physics;
        short[] nodes = new short[p.n * 3];
        for (int i = 0; i < p.n; i++) {
            nodes[3 * i] = q(p.px[i] - p.cgX); nodes[3 * i + 1] = q(p.py[i] - p.cgY); nodes[3 * i + 2] = q(p.pz[i] - p.cgZ);
        }
        float[] spin = new float[4];
        for (int i = 0; i < 4; i++) spin[i] = (float) p.wSpin[i];
        int flags = 0;
        if (p.braking) flags |= StatePayload.F_BRAKE;
        if (p.gear < 0) flags |= StatePayload.F_REVERSE;
        if (p.throttleEff > 0.05) flags |= StatePayload.F_THROTTLE;
        if (p.asleep) flags |= StatePayload.F_ASLEEP;
        if (p.handbrakeOn) flags |= StatePayload.F_HANDBRAKE;
        double maxSlip = 0;
        for (int w = 0; w < 4; w++) if (p.wheelContact[w]) maxSlip = Math.max(maxSlip, p.wheelSlip[w]);
        return new StatePayload(getId(), vtype(), p.cgX, p.cgY, p.cgZ, nodes, spin, (float) p.steer, (short) Math.round(p.rpm),
            (byte) p.gear, (byte) Mth.clamp((int) Math.round(maxSlip * 40), 0, 127), (byte) flags, (short) Math.round(p.speedKmh() * 10),
            (byte) Math.round(p.damageRatio() * 100));
    }

    private static short q(double v) {
        return (short) Mth.clamp((int) Math.round(v * StatePayload.SCALE), -32767, 32767);
    }

    @Override
    public void startSeenByPlayer(ServerPlayer player) {
        super.startSeenByPlayer(player);
        if (physics != null) ServerPlayNetworking.send(player, buildState());
    }

    // =========================================================== クライアント
    public void acceptState(StatePayload p) {
        int n = p.nodes().length / 3;
        if (curX == null || curX.length != n) {
            prevX = new double[n]; prevY = new double[n]; prevZ = new double[n];
            curX = new double[n]; curY = new double[n]; curZ = new double[n];
            hasSnapshot = false;
        }
        double[] tx = prevX, ty = prevY, tz = prevZ;
        prevX = curX; prevY = curY; prevZ = curZ;
        curX = tx; curY = ty; curZ = tz;
        for (int i = 0; i < n; i++) {
            curX[i] = p.ax() + p.nodes()[3 * i] / StatePayload.SCALE;
            curY[i] = p.ay() + p.nodes()[3 * i + 1] / StatePayload.SCALE;
            curZ[i] = p.az() + p.nodes()[3 * i + 2] / StatePayload.SCALE;
        }
        float[] ts = prevSpin; prevSpin = curSpin; curSpin = ts;
        System.arraycopy(p.spin(), 0, curSpin, 0, 4);
        prevSteer = curSteer; curSteer = p.steer();
        if (!hasSnapshot) {
            System.arraycopy(curX, 0, prevX, 0, n); System.arraycopy(curY, 0, prevY, 0, n); System.arraycopy(curZ, 0, prevZ, 0, n);
            System.arraycopy(curSpin, 0, prevSpin, 0, 4); prevSteer = curSteer;
            hasSnapshot = true;
        }
        rpm = p.rpm(); gearC = p.gear(); flagsC = p.flags(); slipC = p.slip(); speedKmh = p.speed() / 10; damagePct = p.damage();
        applyClientPose();
    }

    private void applyClientPose() {
        VehicleDef d = def();
        VehicleBuilder.Built B = VehicleBuilder.get(d);
        if (curX == null || curX.length != B.n) return;
        frame.compute(d, B, curX, curY, curZ);
        frameValid = true;
        double sx = 0, sy = 0, sz = 0, mt = 0;
        double minX = 1e18, minY = 1e18, minZ = 1e18, maxX = -1e18, maxY = -1e18, maxZ = -1e18;
        for (int i = 0; i < B.n; i++) {
            sx += curX[i] * B.mass[i]; sy += curY[i] * B.mass[i]; sz += curZ[i] * B.mass[i]; mt += B.mass[i];
            minX = Math.min(minX, curX[i]); maxX = Math.max(maxX, curX[i]);
            minY = Math.min(minY, curY[i]); maxY = Math.max(maxY, curY[i]);
            minZ = Math.min(minZ, curZ[i]); maxZ = Math.max(maxZ, curZ[i]);
        }
        this.setPos(sx / mt, sy / mt, sz / mt);
        this.setBoundingBox(new AABB(minX - 0.1, minY - 0.1, minZ - 0.1, maxX + 0.1, maxY + 0.1, maxZ + 0.1));
        this.setYRot((float) Math.toDegrees(frame.yawRad()));
    }

    private void clientTick() {
        if (hasSnapshot) applyClientPose();
        if (!clientStarted) { clientStarted = true; CLIENT_ON_FIRST_TICK.accept(this); }
    }

    // =========================================================== 搭乗
    @Override
    public InteractionResult interact(Player player, InteractionHand hand) {
        if (player.isSecondaryUseActive()) {
            if (!level().isClientSide() && !isVehicle()) {
                if (!player.getAbilities().instabuild) {
                    ItemStack st = new ItemStack(ModItems.byType(vtype()));
                    if (!player.getInventory().add(st)) player.drop(st, false);
                }
                discard();
            }
            return InteractionResult.SUCCESS;
        }
        ItemStack held = player.getItemInHand(hand);
        if (held.is(Items.IRON_INGOT)) {
            if (!level().isClientSide() && physics != null) {
                physics.resetTo(physics.cgX, physics.cgY - physics.B.cgy + 0.1, physics.cgZ, physics.yawRad());
                if (!player.getAbilities().instabuild) held.shrink(1);
            }
            return InteractionResult.SUCCESS;
        }
        if (getPassengers().size() >= def().seats.length) return InteractionResult.PASS;
        if (!level().isClientSide()) player.startRiding(this);
        return InteractionResult.SUCCESS;
    }

    /** 全損状態からの再配置 (コマンド/修理用) */
    public void repair() {
        ensurePhysics();
        physics.resetTo(physics.cgX, physics.cgY - physics.B.cgy + 0.1, physics.cgZ, physics.yawRad());
    }

    @Override
    protected boolean canAddPassenger(Entity passenger) {
        return getPassengers().size() < def().seats.length;
    }

    @Override
    protected void positionRider(Entity passenger, Entity.MoveFunction move) {
        if (!hasPassenger(passenger)) return;
        if (!frameValid) { move.accept(passenger, getX(), getY(), getZ()); return; }
        int idx = Math.max(0, getPassengers().indexOf(passenger));
        frame.seat(def(), idx, tmp);
        move.accept(passenger, tmp[0], tmp[1] - 0.70, tmp[2]);
    }

    @Override
    public Vec3 getDismountLocationForPassenger(LivingEntity passenger) {
        if (!frameValid) return super.getDismountLocationForPassenger(passenger);
        int idx = Math.max(0, getPassengers().indexOf(passenger));
        double[] s = def().seats[Math.min(idx, def().seats.length - 1)];
        double side = s[2] >= 0 ? 1 : -1;
        frame.toWorld(def(), s[0], 0.0, s[2] + side * (1.0), tmp);
        return new Vec3(tmp[0], getBoundingBox().minY - 0.1, tmp[2]);
    }

    @Override
    public boolean isPickable() { return !isRemoved(); }

    @Override
    public boolean hurtServer(ServerLevel level, DamageSource source, float amount) {
        if (isRemoved()) return false;
        if (source.getEntity() instanceof Player p) {
            if (p.getAbilities().instabuild && p.isShiftKeyDown()) { discard(); return true; }
            if (physics != null) { Vec3 look = p.getLookAngle(); physics.applyImpulse(look.x * 0.5, 0.15, look.z * 0.5); }
            return true;
        }
        return false;
    }
}
