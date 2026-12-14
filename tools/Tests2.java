import dev.beamcars.physics.*;
import java.util.*;

public class Tests2 {
    /** 地面 + 段差(高さh, x>=stepX) */
    static class StepWorld implements CollisionWorld {
        double stepX = 1e9, h = 0; 
        public boolean gather(BoxSet o, double a, double b, double c, double d, double e, double f) {
            o.clear();
            o.add(-1000, -2, -1000, 1000, 0, 1000, 1f, true);
            if (h > 0) { // 1ブロック単位の段差
                int n = (int) Math.ceil(h);
                for (int i = 0; i < n; i++) { double top = Math.min(h, i + 1); o.add(stepX, i, -50, stepX + 60, top, 50, 1f, i == n - 1); }
            }
            return true;
        }
    }
    static VehiclePhysics mk(VehicleDef d) { return new VehiclePhysics(d, 0, 0, 0, -Math.PI / 2); }

    public static void main(String[] a) {
        String which = a.length > 0 ? a[0] : "truck";
        VehicleDef d = VehicleDefs.byId(which.equals("sedan") ? 0 : which.equals("truck") ? 1 : 2);
        Inputs in = new Inputs();
        // ---- 段差テスト ----
        for (double h : new double[] { 0.5, 1.0 }) {
            for (double v0 : new double[] { 6, 14 }) {
                StepWorld w = new StepWorld(); w.stepX = 30; w.h = h;
                VehiclePhysics p = mk(d);
                in.set(0, 0, 0, false, true);
                for (int i = 0; i < 40; i++) p.step(in, w);
                for (int i = 0; i < p.n; i++) p.vx[i] = v0; for (int q = 0; q < 4; q++) p.wOmega[q] = v0 / d.wheelR; p.gear = 3;
                double maxDev = 0, minHubFloor = 9; int hubBroken = 0;
                for (int t = 0; t < 140; t++) {
                    in.set(0.5, 0, 0, false, true); p.step(in, w);
                    if (p.invalid) { System.out.println("INVALID"); break; }
                    for (int k = 0; k < 4; k++) {
                        int hb = p.B.hub[k];
                        // ハブ-フロアノードの距離(下限)
                        int fl = p.B.ring[d.frontAxleStation][k % 2 == 0 ? 0 : 7];
                        double dx = p.px[hb] - p.px[fl], dy = p.py[hb] - p.py[fl], dz = p.pz[hb] - p.pz[fl];
                        double dist = Math.sqrt(dx * dx + dy * dy + dz * dz);
                        if (k < 2) minHubFloor = Math.min(minHubFloor, dist);
                    }
                }
                int bn = 0, bw = 0, ba = 0; for (int b = 0; b < p.m; b++) if (p.broken[b]) { byte ty = p.B.type[b]; if (ty == 0) bn++; else if (ty == 3) bw++; else ba++; }
                System.out.printf("%s step h=%.1f v0=%2.0f: x=%.1f hull-broken=%d weld=%d arms/strut=%d partMask=%s wheelDet=%b%b%b%b dmg=%.2f minHub=%.2f y=%.2f%n",
                    d.id, h, v0, p.cgX, bn, bw, ba, Integer.toBinaryString(p.partMask), p.wheelDet[0], p.wheelDet[1], p.wheelDet[2], p.wheelDet[3], p.damageRatio(), minHubFloor, p.cgY);
            }
        }
        // ---- 滑らかさ: 一定速走行中のCG高さ/ピッチ ----
        StepWorld w = new StepWorld();
        VehiclePhysics p = mk(d);
        in.set(1, 0, 0, false, true);
        for (int i = 0; i < 200; i++) p.step(in, w);
        List<Double> ys = new ArrayList<>(), ps = new ArrayList<>(), ls = new ArrayList<>();
        for (int i = 0; i < 100; i++) { in.set(0.35, 0, 0, false, true); p.step(in, w); ys.add(p.cgY); ps.add(p.fwdY); ls.add(p.cgVZ); }
        double j2 = 0, jp = 0, jl = 0;
        for (int i = 2; i < ys.size(); i++) { double s = ys.get(i) - 2 * ys.get(i - 1) + ys.get(i - 2); j2 += s * s; double s2 = ps.get(i) - 2 * ps.get(i - 1) + ps.get(i - 2); jp += s2 * s2; double s3 = ls.get(i) - ls.get(i - 1); jl += s3 * s3; }
        System.out.printf("%s cruise %.0f km/h: cgY jerk rms=%.5f m  pitch jerk rms=%.5f  lateralV step rms=%.4f%n", d.id, p.speedKmh(), Math.sqrt(j2 / ys.size()), Math.sqrt(jp / ys.size()), Math.sqrt(jl / ys.size()));
    }
}
