package dev.beamcars;

import net.fabricmc.loader.api.FabricLoader;

import java.io.IOException;
import java.io.InputStream;
import java.io.OutputStream;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.Properties;

/** config/beamcars.properties */
public final class Config {
    private Config() {}

    /** 物理サブステップ数/ティック (40 = 800Hz)。低スペックPCなら 24〜30。 */
    public static int substeps = 40;
    /** 車体描画の細分化 (1=軽量, 2=標準, 3=高品質) */
    public static int meshQuality = 2;
    /** 衝突時の搭乗者ダメージ倍率 (0で無効) */
    public static double crashDamage = 1.0;
    /** 轢いた時のダメージ倍率 (0で無効) */
    public static double runOverDamage = 1.0;
    /** エンジン音/スキール音/衝突音 */
    public static boolean sounds = true;

    public static void load() {
        Path p = FabricLoader.getInstance().getConfigDir().resolve("beamcars.properties");
        Properties pr = new Properties();
        if (Files.exists(p)) {
            try (InputStream in = Files.newInputStream(p)) { pr.load(in); } catch (IOException ignored) {}
        }
        substeps = clampI(pr.getProperty("substeps"), substeps, 12, 80);
        meshQuality = clampI(pr.getProperty("meshQuality"), meshQuality, 1, 3);
        crashDamage = parseD(pr.getProperty("crashDamage"), crashDamage);
        runOverDamage = parseD(pr.getProperty("runOverDamage"), runOverDamage);
        sounds = pr.getProperty("sounds") == null ? sounds : Boolean.parseBoolean(pr.getProperty("sounds"));
        Properties out = new Properties();
        out.setProperty("substeps", Integer.toString(substeps));
        out.setProperty("meshQuality", Integer.toString(meshQuality));
        out.setProperty("crashDamage", Double.toString(crashDamage));
        out.setProperty("runOverDamage", Double.toString(runOverDamage));
        out.setProperty("sounds", Boolean.toString(sounds));
        try (OutputStream os = Files.newOutputStream(p)) {
            out.store(os, "BeamCars config: substeps(12-80, physics steps per tick), meshQuality(1-3), crashDamage, runOverDamage, sounds");
        } catch (IOException ignored) {}
    }

    private static int clampI(String s, int def, int lo, int hi) {
        try { return s == null ? def : Math.max(lo, Math.min(hi, Integer.parseInt(s.trim()))); } catch (NumberFormatException e) { return def; }
    }
    private static double parseD(String s, double def) {
        try { return s == null ? def : Math.max(0, Double.parseDouble(s.trim())); } catch (NumberFormatException e) { return def; }
    }
}
