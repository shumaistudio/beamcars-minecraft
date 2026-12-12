package dev.beamcars.physics;

/** ノード座標から車体フレーム(前/上/右)と座席位置を求める。サーバ(物理)とクライアント(スナップショット)で共用。 */
public final class VehicleFrame {
    public double fx, fy, fz, ux, uy, uz, rx, ry, rz;
    public double ox, oy, oz; // 乗員セル中央の原点

    public void compute(VehicleDef d, VehicleBuilder.Built B, double[] px, double[] py, double[] pz) {
        int a = B.center[d.frameFront], b = B.center[d.frameRear];
        double x = px[a] - px[b], y = py[a] - py[b], z = pz[a] - pz[b];
        double l = Math.sqrt(x * x + y * y + z * z); if (l < 1e-9) l = 1e-9;
        fx = x / l; fy = y / l; fz = z / l;
        int rl = B.ring[d.frameMid][2], rr = B.ring[d.frameMid][5];
        double qx = px[rr] - px[rl], qy = py[rr] - py[rl], qz = pz[rr] - pz[rl];
        double vx = qy * fz - qz * fy, vy = qz * fx - qx * fz, vz = qx * fy - qy * fx;
        double ul = Math.sqrt(vx * vx + vy * vy + vz * vz); if (ul < 1e-9) ul = 1e-9;
        ux = vx / ul; uy = vy / ul; uz = vz / ul;
        rx = fy * uz - fz * uy; ry = fz * ux - fx * uz; rz = fx * uy - fy * ux;
        ox = 0.5 * (px[a] + px[b]); oy = 0.5 * (py[a] + py[b]); oz = 0.5 * (pz[a] + pz[b]);
    }

    /** ローカル座標(設計座標系)の点をワールドへ。 */
    public void toWorld(VehicleDef d, double lx, double ly, double lz, double[] out) {
        double lxm = 0.5 * (d.x[d.frameFront] + d.x[d.frameRear]);
        double lym = 0.5 * (0.5 * (d.floorY[d.frameFront] + d.roofY[d.frameFront]) + 0.5 * (d.floorY[d.frameRear] + d.roofY[d.frameRear]));
        double dx = lx - lxm, dy = ly - lym;
        out[0] = ox + fx * dx + ux * dy + rx * lz;
        out[1] = oy + fy * dx + uy * dy + ry * lz;
        out[2] = oz + fz * dx + uz * dy + rz * lz;
    }

    public void seat(VehicleDef d, int idx, double[] out) {
        double[] s = d.seats[Math.min(idx, d.seats.length - 1)];
        toWorld(d, s[0], s[1], s[2], out);
    }

    public double yawRad() { return Math.atan2(-fx, fz); }
}
