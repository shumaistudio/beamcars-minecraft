package dev.beamcars.client;

import dev.beamcars.Config;
import dev.beamcars.physics.VehicleBuilder;
import dev.beamcars.physics.VehicleDef;
import dev.beamcars.physics.VehicleDefs;
import dev.beamcars.physics.VehicleFrame;

/**
 * 物理ノードのリング格子から滑らかな車体表面を生成する。
 * 長手/周方向にカトマル・ロム補間で細分化し、物理ノードの変形がそのままボディの凹みとして現れる。
 */
public final class VehicleMesh {
    private static final VehicleMesh[] CACHE = new VehicleMesh[8];
    private static final int[] CACHE_Q = new int[8];
    private static final double SMOOTH = 0.65;
    private static final int FULL_BRIGHT = 0xF000F0;

    public static VehicleMesh get(int type) {
        int q = Config.meshQuality;
        if (CACHE[type] == null || CACHE_Q[type] != q) { CACHE[type] = new VehicleMesh(VehicleDefs.byId(type), q); CACHE_Q[type] = q; }
        return CACHE[type];
    }

    private final VehicleDef d;
    private final VehicleBuilder.Built B;
    private final int S, LS, RS, rows, cols;
    private final double[] gx, gy, gz, gd;
    private final float[] gnx, gny, gnz;
    private final double[] q = new double[8 * 4]; // 行ごとのリング制御点 (x,y,z,deform)
    private final double[] pt = new double[3];

    private VehicleMesh(VehicleDef d, int quality) {
        this.d = d; this.B = VehicleBuilder.get(d);
        S = d.stations();
        LS = quality + 1; RS = quality + 1;
        rows = (S - 1) * LS + 1; cols = 8 * RS;
        int n = rows * cols;
        gx = new double[n]; gy = new double[n]; gz = new double[n]; gd = new double[n];
        gnx = new float[n]; gny = new float[n]; gnz = new float[n];
    }

    private static double cr(double p0, double p1, double p2, double p3, double t) {
        double c = 0.5 * ((2 * p1) + (-p0 + p2) * t + (2 * p0 - 5 * p1 + 4 * p2 - p3) * t * t + (-p0 + 3 * p1 - 3 * p2 + p3) * t * t * t);
        double l = p1 + (p2 - p1) * t;
        return l + (c - l) * SMOOTH;
    }

    public void emit(VehicleRenderState st, MeshSink body, MeshSink glass) {
        VehicleFrame fr = st.frame;
        final int light = st.light;
        // ---- 1. ステーションごとのリング頂点と変形量 ----
        double[][] P = new double[S * 8][4];
        double[] tmp = new double[3];
        for (int i = 0; i < S; i++) {
            double[][] rp = VehicleBuilder.ringPts(d, i);
            for (int j = 0; j < 8; j++) {
                int nd = B.ring[i][j];
                double[] p = P[i * 8 + j];
                p[0] = st.rx[nd]; p[1] = st.ry[nd]; p[2] = st.rz[nd];
                fr.toWorld(d, d.x[i], rp[j][1], rp[j][0], tmp);
                double dx = p[0] - tmp[0], dy = p[1] - tmp[1], dz = p[2] - tmp[2];
                p[3] = Math.sqrt(dx * dx + dy * dy + dz * dz);
            }
        }
        // ---- 2. 格子点の評価 ----
        for (int r = 0; r < rows; r++) {
            int i = Math.min(r / LS, S - 2);
            double t = (r - i * LS) / (double) LS;
            for (int j = 0; j < 8; j++) {
                double[] a = P[Math.max(i - 1, 0) * 8 + j], b = P[i * 8 + j], c = P[(i + 1) * 8 + j], e = P[Math.min(i + 2, S - 1) * 8 + j];
                for (int k = 0; k < 3; k++) q[j * 4 + k] = cr(a[k], b[k], c[k], e[k], t);
                q[j * 4 + 3] = b[3] + (c[3] - b[3]) * t;
            }
            for (int c = 0; c < cols; c++) {
                int seg = c / RS; double u = (c % RS) / (double) RS;
                int s0 = (seg + 7) & 7, s1 = seg, s2 = (seg + 1) & 7, s3 = (seg + 2) & 7;
                int idx = r * cols + c;
                gx[idx] = cr(q[s0 * 4], q[s1 * 4], q[s2 * 4], q[s3 * 4], u);
                gy[idx] = cr(q[s0 * 4 + 1], q[s1 * 4 + 1], q[s2 * 4 + 1], q[s3 * 4 + 1], u);
                gz[idx] = cr(q[s0 * 4 + 2], q[s1 * 4 + 2], q[s2 * 4 + 2], q[s3 * 4 + 2], u);
                gd[idx] = q[s1 * 4 + 3] + (q[s2 * 4 + 3] - q[s1 * 4 + 3]) * u;
            }
        }
        // ---- 3. 法線 ----
        for (int r = 0; r < rows; r++) {
            int r0 = Math.max(r - 1, 0), r1 = Math.min(r + 1, rows - 1);
            double cx = 0, cy = 0, cz = 0;
            for (int c = 0; c < cols; c++) { cx += gx[r * cols + c]; cy += gy[r * cols + c]; cz += gz[r * cols + c]; }
            cx /= cols; cy /= cols; cz /= cols;
            for (int c = 0; c < cols; c++) {
                int ca = (c + cols - 1) % cols, cb = (c + 1) % cols;
                double drx = gx[r1 * cols + c] - gx[r0 * cols + c], dry = gy[r1 * cols + c] - gy[r0 * cols + c], drz = gz[r1 * cols + c] - gz[r0 * cols + c];
                double dcx = gx[r * cols + cb] - gx[r * cols + ca], dcy = gy[r * cols + cb] - gy[r * cols + ca], dcz = gz[r * cols + cb] - gz[r * cols + ca];
                double nx = dry * dcz - drz * dcy, ny = drz * dcx - drx * dcz, nz = drx * dcy - dry * dcx;
                double l = Math.sqrt(nx * nx + ny * ny + nz * nz);
                if (l < 1e-9) { nx = 0; ny = 1; nz = 0; l = 1; }
                nx /= l; ny /= l; nz /= l;
                double vx = gx[r * cols + c] - cx, vy = gy[r * cols + c] - cy, vz = gz[r * cols + c] - cz;
                if (nx * vx + ny * vy + nz * vz < 0) { nx = -nx; ny = -ny; nz = -nz; }
                int idx = r * cols + c;
                gnx[idx] = (float) nx; gny[idx] = (float) ny; gnz[idx] = (float) nz;
            }
        }
        // ---- 4. 面の出力 ----
        float damage = st.damage;
        for (int r = 0; r < rows - 1; r++) {
            int iv = Math.min(r / LS, S - 2);
            boolean secondary = iv >= d.secondaryFrom;
            int paint = secondary ? d.paint2 : d.paint;
            for (int c = 0; c < cols; c++) {
                int seg = c / RS;
                int c2 = (c + 1) % cols;
                int a = r * cols + c, b = r * cols + c2, e = (r + 1) * cols + c2, f = (r + 1) * cols + c;
                int rgb; boolean isGlass = false; int lt = light;
                if (seg == 7) rgb = 0x202022;
                else if (seg == 3) { if (d.glassTop[iv]) isGlass = true; rgb = paint; }
                else if (seg == 2 || seg == 4) { if (d.glassSide[iv]) isGlass = true; rgb = paint; }
                else if (seg == 0 || seg == 6) rgb = 0x2A2A2E;
                else rgb = paint;
                // ランプ (先頭/末尾区間の側面)
                if (iv == 0 && (seg == 1 || seg == 2 || seg == 4 || seg == 5)) { rgb = 0xFFF3CC; lt = FULL_BRIGHT; isGlass = false; }
                else if (iv == S - 2 && (seg == 1 || seg == 2 || seg == 4 || seg == 5)) {
                    rgb = st.braking ? 0xFF2020 : 0x9A1010; lt = st.braking ? FULL_BRIGHT : light; isGlass = false;
                    if (st.reverse && (seg == 2 || seg == 4)) { rgb = 0xFFFFFF; lt = FULL_BRIGHT; }
                }
                float dm = (float) ((gd[a] + gd[b] + gd[e] + gd[f]) * 0.25);
                float dark = lt == FULL_BRIGHT ? 1f : 1f - Math.min(0.62f, Math.max(0f, dm - 0.03f) * 1.4f);
                int argb;
                if (isGlass) argb = glassColor(dm);
                else argb = 0xFF000000 | scale(rgb, dark);
                MeshSink s = isGlass ? glass : body;
                s.vertex((float) gx[a], (float) gy[a], (float) gz[a], gnx[a], gny[a], gnz[a], argb, lt);
                s.vertex((float) gx[b], (float) gy[b], (float) gz[b], gnx[b], gny[b], gnz[b], argb, lt);
                s.vertex((float) gx[e], (float) gy[e], (float) gz[e], gnx[e], gny[e], gnz[e], argb, lt);
                s.vertex((float) gx[f], (float) gy[f], (float) gz[f], gnx[f], gny[f], gnz[f], argb, lt);
            }
        }
        // ---- 5. 前後キャップ ----
        cap(body, 0, B.center[0], fr, st, 0x1C1C20, false);
        cap(body, rows - 1, B.center[S - 1], fr, st, d.paint2 == d.paint ? d.paint : d.paint2, true);

        wheels(st, body);
        interior(st, body);
    }

    private void cap(MeshSink s, int r, int centerNode, VehicleFrame fr, VehicleRenderState st, int rgb, boolean rear) {
        float cx = (float) st.rx[centerNode], cy = (float) st.ry[centerNode], cz = (float) st.rz[centerNode];
        float nx = (float) (rear ? -fr.fx : fr.fx), ny = (float) (rear ? -fr.fy : fr.fy), nz = (float) (rear ? -fr.fz : fr.fz);
        int argb = 0xFF000000 | rgb;
        for (int c = 0; c < cols; c++) {
            int a = r * cols + c, b = r * cols + (c + 1) % cols;
            s.vertex(cx, cy, cz, nx, ny, nz, argb, st.light);
            s.vertex((float) gx[a], (float) gy[a], (float) gz[a], nx, ny, nz, argb, st.light);
            s.vertex((float) gx[b], (float) gy[b], (float) gz[b], nx, ny, nz, argb, st.light);
            s.vertex((float) gx[b], (float) gy[b], (float) gz[b], nx, ny, nz, argb, st.light);
        }
    }

    private static int glassColor(float dm) {
        int a = dm > 0.35f ? 0x30 : 0x66; // 大破でガラス割れ(薄く)
        return (a << 24) | 0x6E8CA0;
    }

    private static int scale(int rgb, float k) {
        int r = (int) (((rgb >> 16) & 255) * k), g = (int) (((rgb >> 8) & 255) * k), b = (int) ((rgb & 255) * k);
        return (r << 16) | (g << 8) | b;
    }

    // ----------------------------------------------------------------- ホイール
    private static final int WN = 14;

    private void wheels(VehicleRenderState st, MeshSink s) {
        VehicleFrame fr = st.frame;
        double R = d.wheelR, W = d.wheelW, rim = R * 0.62;
        for (int w = 0; w < 4; w++) {
            int h = B.hub[w];
            double hx = st.rx[h], hy = st.ry[h], hz = st.rz[h];
            double fx = fr.fx, fy = fr.fy, fz = fr.fz, rx = fr.rx, ry = fr.ry, rz = fr.rz;
            if (w < 2) {
                double c = Math.cos(st.steer), sn = Math.sin(st.steer);
                double nfx = fx * c + rx * sn, nfy = fy * c + ry * sn, nfz = fz * c + rz * sn;
                double nrx = rx * c - fx * sn, nry = ry * c - fy * sn, nrz = rz * c - fz * sn;
                fx = nfx; fy = nfy; fz = nfz; rx = nrx; ry = nry; rz = nrz;
            }
            double side = (w % 2 == 0) ? -1 : 1;
            double ax = rx * side, ay = ry * side, az = rz * side; // 外向き
            double ux = fr.ux, uy = fr.uy, uz = fr.uz;
            double th = st.spin[w];
            double[] cs = new double[WN], sn2 = new double[WN];
            for (int k = 0; k < WN; k++) { double ph = 2 * Math.PI * k / WN - th; cs[k] = Math.cos(ph); sn2[k] = Math.sin(ph); }
            double hw = W * 0.5;
            for (int k = 0; k < WN; k++) {
                int k2 = (k + 1) % WN;
                double d1x = fx * cs[k] + ux * sn2[k], d1y = fy * cs[k] + uy * sn2[k], d1z = fz * cs[k] + uz * sn2[k];
                double d2x = fx * cs[k2] + ux * sn2[k2], d2y = fy * cs[k2] + uy * sn2[k2], d2z = fz * cs[k2] + uz * sn2[k2];
                float mx = (float) (d1x + d2x), my = (float) (d1y + d2y), mz = (float) (d1z + d2z);
                float ml = (float) Math.sqrt(mx * mx + my * my + mz * mz); mx /= ml; my /= ml; mz /= ml;
                // トレッド
                s.quad((float) (hx + d1x * R + ax * hw), (float) (hy + d1y * R + ay * hw), (float) (hz + d1z * R + az * hw),
                    (float) (hx + d2x * R + ax * hw), (float) (hy + d2y * R + ay * hw), (float) (hz + d2z * R + az * hw),
                    (float) (hx + d2x * R - ax * hw), (float) (hy + d2y * R - ay * hw), (float) (hz + d2z * R - az * hw),
                    (float) (hx + d1x * R - ax * hw), (float) (hy + d1y * R - ay * hw), (float) (hz + d1z * R - az * hw),
                    mx, my, mz, 0xFF141414, st.light);
                // 外側サイドウォール
                for (int sd = 0; sd < 2; sd++) {
                    double o = sd == 0 ? hw : -hw; double sg = sd == 0 ? 1 : -1;
                    s.quad((float) (hx + d1x * R + ax * o), (float) (hy + d1y * R + ay * o), (float) (hz + d1z * R + az * o),
                        (float) (hx + d2x * R + ax * o), (float) (hy + d2y * R + ay * o), (float) (hz + d2z * R + az * o),
                        (float) (hx + d2x * rim + ax * o), (float) (hy + d2y * rim + ay * o), (float) (hz + d2z * rim + az * o),
                        (float) (hx + d1x * rim + ax * o), (float) (hy + d1y * rim + ay * o), (float) (hz + d1z * rim + az * o),
                        (float) (ax * sg), (float) (ay * sg), (float) (az * sg), 0xFF202022, st.light);
                }
                // リム (回転が見えるよう交互に色分け)
                double o = hw + 0.004;
                int rc = (k % 2 == 0) ? 0xFFC8CCD2 : 0xFF6F747B;
                s.quad((float) (hx + ax * o), (float) (hy + ay * o), (float) (hz + az * o),
                    (float) (hx + d1x * rim + ax * o), (float) (hy + d1y * rim + ay * o), (float) (hz + d1z * rim + az * o),
                    (float) (hx + d2x * rim + ax * o), (float) (hy + d2y * rim + ay * o), (float) (hz + d2z * rim + az * o),
                    (float) (hx + ax * o), (float) (hy + ay * o), (float) (hz + az * o),
                    (float) ax, (float) ay, (float) az, rc, st.light);
            }
        }
    }

    // ----------------------------------------------------------------- 内装
    private void box(MeshSink s, VehicleFrame fr, double x0, double y0, double z0, double x1, double y1, double z1, int rgb, int light) {
        double[][] c = new double[8][3];
        double[] t = new double[3];
        for (int i = 0; i < 8; i++) {
            fr.toWorld(d, (i & 1) == 0 ? x0 : x1, (i & 2) == 0 ? y0 : y1, (i & 4) == 0 ? z0 : z1, t);
            c[i][0] = t[0]; c[i][1] = t[1]; c[i][2] = t[2];
        }
        int argb = 0xFF000000 | rgb;
        // 面: -x,+x,-y,+y,-z,+z
        int[][] f = { { 0, 2, 6, 4 }, { 1, 5, 7, 3 }, { 0, 4, 5, 1 }, { 2, 3, 7, 6 }, { 0, 1, 3, 2 }, { 4, 6, 7, 5 } };
        double[][] nrm = { { -fr.fx, -fr.fy, -fr.fz }, { fr.fx, fr.fy, fr.fz }, { -fr.ux, -fr.uy, -fr.uz }, { fr.ux, fr.uy, fr.uz }, { -fr.rx, -fr.ry, -fr.rz }, { fr.rx, fr.ry, fr.rz } };
        for (int k = 0; k < 6; k++) {
            double[] a = c[f[k][0]], b = c[f[k][1]], cc = c[f[k][2]], dd = c[f[k][3]];
            s.quad((float) a[0], (float) a[1], (float) a[2], (float) b[0], (float) b[1], (float) b[2], (float) cc[0], (float) cc[1], (float) cc[2],
                (float) dd[0], (float) dd[1], (float) dd[2], (float) nrm[k][0], (float) nrm[k][1], (float) nrm[k][2], argb, light);
        }
    }

    private void interior(VehicleRenderState st, MeshSink s) {
        VehicleFrame fr = st.frame;
        int l = st.light;
        for (double[] seat : d.seats) {
            double sx = seat[0], sy = seat[1], sz = seat[2];
            box(s, fr, sx - 0.25, sy - 0.14, sz - 0.24, sx + 0.25, sy, sz + 0.24, 0x2B2B30, l);
            box(s, fr, sx - 0.32, sy, sz - 0.24, sx - 0.22, sy + 0.62, sz + 0.24, 0x2B2B30, l);
        }
        double[] drv = d.seats[0];
        double dx = drv[0] + 0.78, dy = drv[1];
        double halfW = 0.78;
        box(s, fr, dx - 0.12, dy + 0.12, -halfW, dx + 0.12, dy + 0.46, halfW, 0x1E1E22, l);
        // ステアリング
        double wx = drv[0] + 0.50, wy = drv[1] + 0.52, wz = drv[2];
        double ang0 = st.steer * 3.2, rr = 0.17;
        double[] a = new double[3], b = new double[3], c = new double[3], e = new double[3];
        int N = 14;
        for (int k = 0; k < N; k++) {
            double a1 = ang0 + 2 * Math.PI * k / N, a2 = ang0 + 2 * Math.PI * (k + 1) / N;
            double y1 = wy + Math.sin(a1) * rr, z1 = wz + Math.cos(a1) * rr, y2 = wy + Math.sin(a2) * rr, z2 = wz + Math.cos(a2) * rr;
            double y1i = wy + Math.sin(a1) * (rr - 0.03), z1i = wz + Math.cos(a1) * (rr - 0.03), y2i = wy + Math.sin(a2) * (rr - 0.03), z2i = wz + Math.cos(a2) * (rr - 0.03);
            fr.toWorld(d, wx, y1, z1, a); fr.toWorld(d, wx, y2, z2, b); fr.toWorld(d, wx, y2i, z2i, c); fr.toWorld(d, wx, y1i, z1i, e);
            s.quad((float) a[0], (float) a[1], (float) a[2], (float) b[0], (float) b[1], (float) b[2], (float) c[0], (float) c[1], (float) c[2],
                (float) e[0], (float) e[1], (float) e[2], (float) fr.fx, (float) fr.fy, (float) fr.fz, 0xFF111114, l);
        }
        for (int k = 0; k < 3; k++) { // スポーク
            double a1 = ang0 + Math.PI * 2 * k / 3.0 + Math.PI / 2;
            double y1 = wy + Math.sin(a1) * rr, z1 = wz + Math.cos(a1) * rr, ya = wy + Math.sin(a1 + 0.12) * 0.03, za = wz + Math.cos(a1 + 0.12) * 0.03, yb = wy + Math.sin(a1 - 0.12) * 0.03, zb = wz + Math.cos(a1 - 0.12) * 0.03;
            fr.toWorld(d, wx, y1, z1, a); fr.toWorld(d, wx, ya, za, b); fr.toWorld(d, wx, yb, zb, c);
            s.quad((float) a[0], (float) a[1], (float) a[2], (float) b[0], (float) b[1], (float) b[2], (float) c[0], (float) c[1], (float) c[2],
                (float) a[0], (float) a[1], (float) a[2], (float) fr.fx, (float) fr.fy, (float) fr.fz, 0xFF111114, l);
        }
    }
}
