package dev.beamcars.net;

import dev.beamcars.physics.VehicleDefs;
import net.minecraft.network.RegistryFriendlyByteBuf;

/** レンチで調整する設定: 各輪の車高(cm)・ばね(%)・グリップ(%)、エンジン番号。 */
public final class TuneData {
    public final float[] h = new float[4];
    public final float[] s = { 100, 100, 100, 100 };
    public final float[] g = { 100, 100, 100, 100 };
    public int engine;

    public TuneData(int engine) { this.engine = engine; }

    public static TuneData defaults(int engine) { return new TuneData(engine); }

    public void reset(int defEngine) {
        for (int i = 0; i < 4; i++) { h[i] = 0; s[i] = 100; g[i] = 100; }
        engine = defEngine;
    }

    public TuneData copy() {
        TuneData t = new TuneData(engine);
        System.arraycopy(h, 0, t.h, 0, 4); System.arraycopy(s, 0, t.s, 0, 4); System.arraycopy(g, 0, t.g, 0, 4);
        return t;
    }

    public void clamp() {
        for (int i = 0; i < 4; i++) {
            h[i] = Math.max(-8, Math.min(10, Math.round(h[i])));
            s[i] = Math.max(50, Math.min(220, Math.round(s[i])));
            g[i] = Math.max(60, Math.min(135, Math.round(g[i])));
        }
        engine = Math.max(0, Math.min(VehicleDefs.ENGINES.length - 1, engine));
    }

    public void write(RegistryFriendlyByteBuf b) {
        for (int i = 0; i < 4; i++) { b.writeFloat(h[i]); b.writeFloat(s[i]); b.writeFloat(g[i]); }
        b.writeVarInt(engine);
    }

    public static TuneData read(RegistryFriendlyByteBuf b) {
        TuneData t = new TuneData(0);
        for (int i = 0; i < 4; i++) { t.h[i] = b.readFloat(); t.s[i] = b.readFloat(); t.g[i] = b.readFloat(); }
        t.engine = b.readVarInt();
        t.clamp();
        return t;
    }

    public String serialize() {
        StringBuilder sb = new StringBuilder();
        for (int i = 0; i < 4; i++) sb.append((int) h[i]).append(',').append((int) s[i]).append(',').append((int) g[i]).append(',');
        return sb.append(engine).toString();
    }

    public static TuneData parse(String str, int defEngine) {
        TuneData t = new TuneData(defEngine);
        try {
            String[] p = str.split(",");
            if (p.length >= 13) {
                for (int i = 0; i < 4; i++) { t.h[i] = Integer.parseInt(p[3 * i]); t.s[i] = Integer.parseInt(p[3 * i + 1]); t.g[i] = Integer.parseInt(p[3 * i + 2]); }
                t.engine = Integer.parseInt(p[12]);
            }
        } catch (NumberFormatException ignored) {}
        t.clamp();
        return t;
    }
}
