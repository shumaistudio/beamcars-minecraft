package dev.beamcars.client;

import dev.beamcars.ModSounds;
import dev.beamcars.entity.VehicleEntity;
import dev.beamcars.net.StatePayload;
import net.minecraft.client.resources.sounds.AbstractTickableSoundInstance;
import net.minecraft.client.resources.sounds.SoundInstance;
import net.minecraft.sounds.SoundEvent;
import net.minecraft.sounds.SoundSource;

/** 車両に追従するループ音 (エンジン: RPMでピッチ、スキール: スリップ量で音量) */
public class VehicleSoundInstance extends AbstractTickableSoundInstance {
    private final VehicleEntity car;
    private final boolean engine;

    public VehicleSoundInstance(VehicleEntity car, SoundEvent ev, boolean engine) {
        super(ev, SoundSource.NEUTRAL, SoundInstance.createUnseededRandom());
        this.car = car; this.engine = engine;
        this.looping = true;
        this.volume = 0.0f;
        this.pitch = 1.0f;
        follow();
    }

    private void follow() { this.x = car.getX(); this.y = car.getY(); this.z = car.getZ(); }

    @Override
    public boolean canStartSilent() { return true; }

    @Override
    public void tick() {
        if (car.isRemoved()) { this.stop(); return; }
        follow();
        boolean occupied = car.getFirstPassenger() != null;
        boolean asleep = (car.flagsC & StatePayload.F_ASLEEP) != 0;
        if (engine) {
            var d = dev.beamcars.physics.VehicleDefs.ENGINES[Math.max(0, Math.min(dev.beamcars.physics.VehicleDefs.ENGINES.length - 1, car.engineC))];
            double t = Math.max(0, Math.min(1, (car.rpm - d.idle) / (d.redline - d.idle)));
            this.pitch = (float) (0.5 + 1.5 * t);
            boolean thr = (car.flagsC & StatePayload.F_THROTTLE) != 0;
            this.volume = (occupied && !asleep) || car.speedKmh > 2 ? (float) (0.45 + 0.45 * t + (thr ? 0.15 : 0)) : 0f;
        } else {
            double slip = car.slipC / 40.0;
            this.volume = (float) Math.max(0, Math.min(0.9, (slip - 1.0) * 1.4)) * (car.speedKmh > 8 ? 1f : 0f);
            this.pitch = (float) (0.8 + Math.min(0.5, car.speedKmh / 200.0));
        }
    }

    public static void startFor(VehicleEntity e) {
        var sm = net.minecraft.client.Minecraft.getInstance().getSoundManager();
        sm.play(new VehicleSoundInstance(e, ModSounds.ENGINE, true));
        sm.play(new VehicleSoundInstance(e, ModSounds.SKID, false));
    }
}
