import dev.beamcars.physics.*;

public class PhysicsHarness {
    public static class World implements CollisionWorld {
        double wallX = Double.NaN; // x>=wallX を壁(高さ10)にする
        public boolean gather(BoxSet o, double a, double b, double c, double d, double e, double f) {
            o.clear();
            o.add(-1000, -2, -1000, 1000, 0, 1000, 1f);
            if (!Double.isNaN(wallX)) o.add(wallX, 0, -50, wallX + 3, 10, 50, 1f);
            return true;
        }
    }
    static VehiclePhysics mk(VehicleDef d) { return new VehiclePhysics(d, 0, 0, 0, Math.PI / 2 * 0 + (-Math.PI / 2)); }
    // yaw=-90deg => forward = (-sin(-90),0,cos) = (+1,0,0) : +X方向

    public static void main(String[] a) {
        String which = a.length > 0 ? a[0] : "all";
        for (VehicleDef d : VehicleDefs.ALL) {
            if (!which.equals("all") && !which.equals(d.id)) continue;
            System.out.println("==================== " + d.id);
            VehiclePhysics p = mk(d);
            System.out.printf("nodes=%d beams=%d maxOmega=%.0f hullOmega*dt=%.2f dt*omega=%.2f cgx=%.2f wheelLoad=%.0f/%.0f N%n", p.n, p.m, p.B.maxOmega, p.B.maxOmegaHull * 0.05 / p.substeps, p.B.maxOmega * 0.05 / p.substeps, p.B.cgx, p.B.wheelLoad[0], p.B.wheelLoad[2]);
            World w = new World(); Inputs in = new Inputs();
            // 1) 静止
            in.set(0, 0, 0, false, false);
            double y0 = p.cgY;
            long t0 = System.nanoTime();
            for (int i = 0; i < 100; i++) p.step(in, w);
            System.out.printf("settle: cgY %.3f -> %.3f  asleep=%b  hubY=%.3f  dmg=%.3f%n", y0, p.cgY, p.asleep, p.py[p.B.hub[0]], p.damageRatio());
            // 2) 全開加速
            in.set(1, 0, 0, false, true);
            p.wake();
            t0 = System.nanoTime();
            for (int i = 0; i < 400; i++) {
                p.step(in, w);
                if (i % 40 == 39) System.out.printf("t=%4.1fs  v=%5.1f km/h gear=%d rpm=%5.0f x=%.1f z=%.2f  slipRL=%.2f%n", (i + 1) * 0.05, p.speedKmh(), p.gear, p.rpm, p.cgX, p.cgZ, p.wheelSlip[2]);
            }
            System.out.printf("avg tick cost %.2f ms%n", (System.nanoTime() - t0) / 400 / 1e6);
            // 3) ブレーキ
            double x1 = p.cgX; double v1 = p.speedFwd;
            in.set(0, 1, 0, false, true);
            int ti = 0; while (p.speedFwd > 0.5 && ti < 400) { p.step(in, w); ti++; }
            System.out.printf("brake from %.1f km/h: %.1f m in %.2f s%n", v1 * 3.6, p.cgX - x1, ti * 0.05);
            if (!which.equals("all") || d.id.equals("sedan")) {
                // 4) 旋回
                p = mk(d);
                in.set(1, 0, 0, false, true);
                for (int i = 0; i < 300; i++) p.step(in, w);
                in.set(1, 0, 1, false, true);
                double maxRoll = 0;
                for (int i = 0; i < 80; i++) { p.step(in, w); maxRoll = Math.max(maxRoll, Math.abs(p.upZ)); }
                System.out.printf("turn at ~%.0f km/h: yaw=%.1f deg  upZ=%.2f  y=%.2f%n", p.speedKmh(), Math.toDegrees(p.yawRad()), p.upZ, p.cgY);
            }
            // 5) 壁衝突 (15 m/s と 30 m/s)
            for (double vcrash : new double[] { 15, 30 }) {
                p = mk(d);
                w.wallX = 60; in.set(0, 0, 0, false, true);
                for (int i = 0; i < 40; i++) p.step(in, w);
                for (int i = 0; i < p.n; i++) p.vx[i] = vcrash; for (int q = 0; q < 4; q++) p.wOmega[q] = vcrash / d.wheelR; p.gear = d.ratios.length;
                int fr = d.crumpleFrontLast; 
                double frontX0 = p.px[p.B.ring[0][3]], cabX0 = p.px[p.B.ring[d.frameFront][3]];
                double peak = 0; double maxPen = 0; double cabL0 = p.px[p.B.center[d.frameFront]] - p.px[p.B.center[d.frameRear]];
                in.set(0, 0, 0, false, true);
                for (int i = 0; i < 100; i++) {
                    in.set(0.0, 0, 0, false, true); p.step(in, w); peak = Math.max(peak, p.impactAccel);
                    if (p.invalid) { System.out.println("INVALID at " + i); break; }
                }
                double frontX = p.px[p.B.ring[0][3]], cabX = p.px[p.B.ring[d.frameFront][3]];
                double maxx = -1e9; for (int i = 0; i < p.n; i++) maxx = Math.max(maxx, p.px[i]);
                System.out.printf("CRASH %.0f m/s (%.0f km/h): front crush %.2f m, cabin shortening %.2f m, peak accel %.1f g, max x %.2f (wall 60), rebound v=%.1f, dmg=%.2f broken=%d parts=%s wheelDet=%b%b%b%b%n",
                    vcrash, vcrash * 3.6, (frontX0 - cabX0) - (frontX - cabX), cabL0 - (p.px[p.B.center[d.frameFront]] - p.px[p.B.center[d.frameRear]]) , peak / 9.81, maxx, p.cgVX, p.damageRatio(), p.brokenCount(), Integer.toBinaryString(p.partMask), p.wheelDet[0], p.wheelDet[1], p.wheelDet[2], p.wheelDet[3]);
                w.wallX = Double.NaN;
            }
        }
    }
}
