import dev.beamcars.physics.*;
public class GripTest {
    public static void main(String[] a) {
        for (VehicleDef d : VehicleDefs.ALL) {
            Tests2.StepWorld w = new Tests2.StepWorld(); Inputs in = new Inputs();
            VehiclePhysics p = new VehiclePhysics(d, 0, 0, 0, -Math.PI / 2);
            // 1) 発進: 全開で4秒、進行方向のズレ
            double maxYawDev = 0, maxSlipRear = 0, spinTime = 0;
            for (int t = 0; t < 80; t++) { in.set(1, 0, 0, false, true); p.step(in, w); maxYawDev = Math.max(maxYawDev, Math.abs(Math.toDegrees(p.yawRad() + Math.PI / 2))); maxSlipRear = Math.max(maxSlipRear, Math.max(p.wheelSlip[2], p.wheelSlip[3])); if (p.wheelSlip[2] > 1.3) spinTime += 0.05; }
            System.out.printf("%s launch: v=%.0f km/h yawDev=%.1f deg maxRearSlip=%.2f wheelspin(s>1.3)=%.2fs%n", d.id, p.speedKmh(), maxYawDev, maxSlipRear, spinTime);
            // 2) 100km/h 付近で全開フルステア(キーボード)
            while (p.speedKmh() < 100 && p.speedFwd < 80) { in.set(1, 0, 0, false, true); p.step(in, w); }
            double yaw0 = p.yawRad(); double maxLat = 0; double maxRoll = 0; double maxRearSlip2 = 0;
            for (int t = 0; t < 60; t++) {
                in.set(1, 0, 1, false, true); p.step(in, w);
                double lat = Math.abs(p.cgVX * p.rgtX + p.cgVZ * p.rgtZ);
                maxLat = Math.max(maxLat, lat); maxRearSlip2 = Math.max(maxRearSlip2, Math.max(p.wheelSlip[2], p.wheelSlip[3]));
            }
            double dyaw = Math.toDegrees(p.yawRad() - yaw0); while (dyaw > 180) dyaw -= 360; while (dyaw < -180) dyaw += 360;
            double ay = 0; // 旋回中のヨーレート
            System.out.printf("%s full-lock at ~100km/h for 3 s: dYaw=%.0f deg, final v=%.0f km/h, sideslip speed max=%.1f m/s, rearSlip max=%.2f, up.y=%.2f%n", d.id, dyaw, p.speedKmh(), maxLat, maxRearSlip2, p.upY);
            // 3) ステアを切って戻す (S字): 横滑り量
            p = new VehiclePhysics(d, 0, 0, 0, -Math.PI / 2);
            while (p.speedKmh() < 80) { in.set(1, 0, 0, false, true); p.step(in, w); }
            double maxSide = 0;
            for (int t = 0; t < 100; t++) { double s = ((t / 10) % 2 == 0) ? 1 : -1; in.set(0.6, 0, s, false, true); p.step(in, w); maxSide = Math.max(maxSide, Math.abs(p.cgVX * p.rgtX + p.cgVZ * p.rgtZ)); }
            System.out.printf("%s slalom@80: sideslip max=%.1f m/s, final yaw dev=%.0f deg%n", d.id, maxSide, Math.toDegrees(p.yawRad() + Math.PI / 2));
        }
    }
}
