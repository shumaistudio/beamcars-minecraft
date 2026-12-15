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
    private static final int FULL_BRIGHT = 0xF000F0;

    public static VehicleMesh get(int type) {
        int q = Config.meshQuality;
        if (CACHE[type] == null || CACHE_Q[type] != q) { CACHE[type] = new VehicleMesh(VehicleDefs.byId(type), q); CACHE_Q[type] = q; }
        return CACHE[type];
    }

    private final VehicleDef d;
    private final VehicleBuilder.Built B;
    private final int S, LS, RS, rows, cols;
    private final int[] partOf;
    private final double[] gx, gy, gz, gd;
    private final float[] gnx, gny, gnz;
    private final double[] q = new double[8 * 4]; // 行ごとのリング制御点 (x,y,z,deform)
    private final double[] pt = new double[3];

    private VehicleMesh(VehicleDef d, int quality) {
        this.d = d; this.B = VehicleBuilder.get(d);
        S = d.stations();
        LS = d.lodFactor > 1 ? Math.max(1, quality) : quality + 1; RS = quality + 1;
        rows = (S - 1) * LS + 1; cols = 8 * RS;
        int n = rows * cols;
        gx = new double[n]; gy = new double[n]; gz = new double[n]; gd = new double[n];
        gnx = new float[n]; gny = new float[n]; gnz = new float[n];
        partOf = new int[S * 8];
        java.util.Arrays.fill(partOf, -1);
        for (int pi = 0; pi < B.parts.length; pi++) {
            VehicleBuilder.Part pt = B.parts[pi];
            for (int iv = pt.s0; iv < pt.s1; iv++) for (int sg = pt.j0; sg < pt.j1; sg++) partOf[iv * 8 + sg] = pi;
        }
    }

    private double cr(double p0, double p1, double p2, double p3, double t) {
        final double SMOOTH = d.smooth;
        double c = 0.5 * ((2 * p1) + (-p0 + p2) * t + (2 * p0 - 5 * p1 + 4 * p2 - p3) * t * t + (-p0 + 3 * p1 - 3 * p2 + p3) * t * t * t);
        double l = p1 + (p2 - p1) * t;
        return l + (c - l) * SMOOTH;
    }

    public void emit(VehicleRenderState st, MeshSink body, MeshSink glass) {
        VehicleFrame fr = st.frame;
        st.light = boost(st.light);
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
        final int lt0 = light;
        for (int r = 0; r < rows - 1; r++) {
            int iv = Math.min(r / LS, S - 2);
            for (int c = 0; c < cols; c++) {
                int seg = c / RS;
                int pi = partOf[iv * 8 + seg];
                if (pi >= 0 && ((st.partMask >> pi) & 1) != 0) continue; // 外れたパーツ領域は描かない
                int c2 = (c + 1) % cols;
                if (st.orphan != null && pi < 0) {   // 千切れた塊: 本体との境目は穴、塊側は平面パネルとして別物体で描く
                    int n00 = B.ring[iv][seg], n01 = B.ring[iv][(seg + 1) & 7], n10 = B.ring[iv + 1][seg], n11 = B.ring[iv + 1][(seg + 1) & 7];
                    int oc = (isOrph(st, n00) ? 1 : 0) + (isOrph(st, n01) ? 1 : 0) + (isOrph(st, n10) ? 1 : 0) + (isOrph(st, n11) ? 1 : 0);
                    if (oc > 0) {
                        if (oc == 4 && r % LS == 0 && c % RS == 0) tornQuad(st, body, glass, iv, seg, n00, n01, n11, n10, lt0);
                        continue;
                    }
                }
                int a = r * cols + c, b = r * cols + c2, e = (r + 1) * cols + c2, f = (r + 1) * cols + c;
                int stl = style(iv, seg, c % RS, st);
                boolean isGlass = (stl & GLASS) != 0, lamp = (stl & LAMP) != 0;
                int lt = lamp ? FULL_BRIGHT : lt0;
                float dm = (float) ((gd[a] + gd[b] + gd[e] + gd[f]) * 0.25);
                if (dm > 4.0f) continue;   // 千切れて引き伸ばされた面(スパゲッティ)は描かない
                float dark = lamp ? 1f : 1f - Math.min(0.62f, Math.max(0f, dm - 0.03f) * 1.4f);
                if (isGlass) { glassCell(st, glass, body, r, c, iv, seg, a, b, e, f, dm, lt); continue; }
                MeshSink sk = isGlass ? glass : body;
                int rgb = stl & 0xFFFFFF;
                boolean shiny = !isGlass && !lamp && (rgb == d.paint || rgb == d.paint2 || rgb == d.paintLower);
                int[] idx = { a, b, e, f };
                for (int q = 0; q < 4; q++) {
                    int k = idx[q];
                    int argb;
                    if (isGlass) argb = glassColor(dm);
                    else argb = 0xFF000000 | (shiny ? glossy(rgb, dark, gnx[k], gny[k], gnz[k]) : scale(rgb, dark));
                    sk.vertex((float) gx[k], (float) gy[k], (float) gz[k], gnx[k], gny[k], gnz[k], argb, lt);
                }
            }
        }
        // ---- 5. 前後キャップ (バンパーが外れたら描かない) ----
        if (!partLoose(st, 1)) cap(body, 0, B.center[0], fr, st, 0x1C1C20, false);
        if (!partLoose(st, 2)) cap(body, rows - 1, B.center[S - 1], fr, st, d.darkBumpers ? 0x1A1A1D : (d.paint2 == d.paint ? d.paint : d.paint2), true);

        looseParts(st, body, glass, lt0);
        wheels(st, body);
        interior(st, body);
    }

    private boolean glassAt(VehicleRenderState st, int r, int c) {
        if (r < 0 || r >= rows - 1) return false;
        int iv = Math.min(r / LS, S - 2), seg = ((c % cols) + cols) % cols / RS;
        int pi = partOf[iv * 8 + seg];
        if (pi >= 0 && ((st.partMask >> pi) & 1) != 0) return false;
        return (style(iv, seg, ((c % cols) + cols) % cols % RS, st) & GLASS) != 0;
    }

    private void bil(int a, int b, int e, int f, double u, double v, float[] out) {
        double w0 = (1 - u) * (1 - v), w1 = u * (1 - v), w2 = u * v, w3 = (1 - u) * v;
        out[0] = (float) (gx[a] * w0 + gx[b] * w1 + gx[e] * w2 + gx[f] * w3);
        out[1] = (float) (gy[a] * w0 + gy[b] * w1 + gy[e] * w2 + gy[f] * w3);
        out[2] = (float) (gz[a] * w0 + gz[b] * w1 + gz[e] * w2 + gz[f] * w3);
        out[3] = (float) (gnx[a] * w0 + gnx[b] * w1 + gnx[e] * w2 + gnx[f] * w3);
        out[4] = (float) (gny[a] * w0 + gny[b] * w1 + gny[e] * w2 + gny[f] * w3);
        out[5] = (float) (gnz[a] * w0 + gnz[b] * w1 + gnz[e] * w2 + gnz[f] * w3);
    }

    private void sub(MeshSink s, int a, int b, int e, int f, double u0, double v0, double u1, double v1, int argb, int lt) {
        float[] p = new float[6];
        double[][] uv = { { u0, v0 }, { u1, v0 }, { u1, v1 }, { u0, v1 } };
        for (double[] q : uv) { bil(a, b, e, f, q[0], q[1], p); s.vertex(p[0], p[1], p[2], p[3], p[4], p[5], argb, lt); }
    }

    /** 窓: 隣が窓でない辺には窓枠(ベゼル)を残し、内側だけをガラスにする。ピラーと枠で車内が丸見えになるのを防ぐ。 */
    private void glassCell(VehicleRenderState st, MeshSink glass, MeshSink body, int r, int c, int iv, int seg, int a, int b, int e, int f, float dm, int lt) {
        final double E = 0.16;
        boolean left = glassAt(st, r, c - 1), right = glassAt(st, r, c + 1), prev = glassAt(st, r - 1, c), next = glassAt(st, r + 1, c);
        double u0 = left ? 0 : E, u1 = right ? 1 : 1 - E, v0 = prev ? 0 : E, v1 = next ? 1 : 1 - E;
        sub(glass, a, b, e, f, u0, v0, u1, v1, glassColor(dm), lt);
        int trim = 0xFF000000 | scale(0x1B1B1E, 1f);
        if (u0 > 0) sub(body, a, b, e, f, 0, 0, u0, 1, trim, lt);
        if (u1 < 1) sub(body, a, b, e, f, u1, 0, 1, 1, trim, lt);
        if (v0 > 0) sub(body, a, b, e, f, u0, 0, u1, v0, trim, lt);
        if (v1 < 1) sub(body, a, b, e, f, u0, v1, u1, 1, trim, lt);
    }

    private static boolean isOrph(VehicleRenderState st, int node) { return node < st.orphan.length && st.orphan[node]; }

    private void tornQuad(VehicleRenderState st, MeshSink body, MeshSink glass, int iv, int seg, int n00, int n01, int n11, int n10, int lt) {
        int stl = style(iv, seg, RS / 2, st);
        boolean isGlass = (stl & GLASS) != 0, lamp = (stl & LAMP) != 0;
        double ex = st.rx[n01] - st.rx[n00], ey = st.ry[n01] - st.ry[n00], ez = st.rz[n01] - st.rz[n00];
        double fx2 = st.rx[n10] - st.rx[n00], fy2 = st.ry[n10] - st.ry[n00], fz2 = st.rz[n10] - st.rz[n00];
        double nx = ey * fz2 - ez * fy2, ny = ez * fx2 - ex * fz2, nz = ex * fy2 - ey * fx2;
        double l = Math.sqrt(nx * nx + ny * ny + nz * nz); if (l < 1e-9) return;
        nx /= l; ny /= l; nz /= l;
        int cn = B.center[iv];
        double mx = (st.rx[n00] + st.rx[n11]) * 0.5 - st.rx[cn], my = (st.ry[n00] + st.ry[n11]) * 0.5 - st.ry[cn], mz = (st.rz[n00] + st.rz[n11]) * 0.5 - st.rz[cn];
        if (nx * mx + ny * my + nz * mz < 0) { nx = -nx; ny = -ny; nz = -nz; }
        int rgb = stl & 0xFFFFFF;
        int argb = isGlass ? glassColor(0.5f) : (0xFF000000 | scale(rgb, lamp ? 1f : 0.78f));
        MeshSink sk = isGlass ? glass : body;
        int[] ns = { n00, n01, n11, n10 };
        for (int k = 0; k < 4; k++) sk.vertex((float) st.rx[ns[k]], (float) st.ry[ns[k]], (float) st.rz[ns[k]], (float) nx, (float) ny, (float) nz, argb, lamp ? FULL_BRIGHT : lt);
    }

    private boolean partLoose(VehicleRenderState st, int capBit) {
        for (int i = 0; i < B.parts.length; i++) if (B.parts[i].caps == capBit && ((st.partMask >> i) & 1) != 0) return true;
        return false;
    }

    private static final int GLASS = 1 << 24, LAMP = 1 << 25;

    /** 区間iv・リング区間segの塗り分け。下位24bit=RGB, GLASS=ガラス, LAMP=発光 */
    private int style(int iv, int seg, int sub, VehicleRenderState st) {
        int paint = iv >= d.secondaryFrom ? d.paint2 : d.paint;
        int rgb = paint; int flags = 0;
        if (seg == 7) rgb = 0x202022;
        else if (seg == 3) { if (d.glassTop[iv]) flags |= GLASS; }
        else if (seg == 2 || seg == 4) { if (d.glassSide[iv]) flags |= GLASS; }
        else if (seg == 0 || seg == 6) rgb = 0x2A2A2E;
        else if ((seg == 1 || seg == 5) && d.paintLower >= 0 && (sub + 0.5) / RS < 0.42) rgb = d.paintLower;   // 二色塗り: ドア下側を黒
        if (d.darkBumpers && (iv < d.lodFactor || iv >= S - 1 - d.lodFactor) && (seg == 0 || seg == 1 || seg == 5 || seg == 6)) rgb = 0x151518;
        if (iv < d.lodFactor && d.retroLamps && (seg == 1 || seg == 5)) { rgb = 0xFF9A2A; flags = LAMP; }
        else if (iv < d.lodFactor && !d.retroLamps && (seg == 1 || seg == 2 || seg == 4 || seg == 5)) { rgb = 0xFFF3CC; flags = LAMP; }
        else if (iv >= S - 1 - d.lodFactor && (seg == 1 || seg == 2 || seg == 4 || seg == 5)) {
            rgb = st.braking ? 0xFF2020 : 0x9A1010; flags = st.braking ? LAMP : 0;
            if (st.reverse && (seg == 2 || seg == 4)) { rgb = 0xFFFFFF; flags = LAMP; }
        }
        return rgb | flags;
    }

    /** 外れた(外れかけの)パーツを自前のノードから描く */
    private void looseParts(VehicleRenderState st, MeshSink body, MeshSink glass, int lt0) {
        for (int pi = 0; pi < B.parts.length; pi++) {
            if (((st.partMask >> pi) & 1) == 0) continue;
            VehicleBuilder.Part pt = B.parts[pi];
            double cx = 0, cy = 0, cz = 0;
            int cn = B.center[pt.s0];
            cx = st.rx[cn]; cy = st.ry[cn]; cz = st.rz[cn];
            for (int r = 0; r < pt.rows - 1; r++) {
                for (int c = 0; c < pt.cols - 1; c++) {
                    int n00 = pt.node[r * pt.cols + c], n01 = pt.node[r * pt.cols + c + 1], n11 = pt.node[(r + 1) * pt.cols + c + 1], n10 = pt.node[(r + 1) * pt.cols + c];
                    int stl = style(pt.s0 + r, pt.j0 + c, RS / 2, st);
                    boolean lamp = (stl & LAMP) != 0, isGlass = (stl & GLASS) != 0;
                    double ex = st.rx[n01] - st.rx[n00], ey = st.ry[n01] - st.ry[n00], ez = st.rz[n01] - st.rz[n00];
                    double fx2 = st.rx[n10] - st.rx[n00], fy2 = st.ry[n10] - st.ry[n00], fz2 = st.rz[n10] - st.rz[n00];
                    double nx = ey * fz2 - ez * fy2, ny = ez * fx2 - ex * fz2, nz = ex * fy2 - ey * fx2;
                    double l = Math.sqrt(nx * nx + ny * ny + nz * nz); if (l < 1e-9) continue;
                    nx /= l; ny /= l; nz /= l;
                    double mx = (st.rx[n00] + st.rx[n11]) * 0.5 - cx, my = (st.ry[n00] + st.ry[n11]) * 0.5 - cy, mz = (st.rz[n00] + st.rz[n11]) * 0.5 - cz;
                    if (nx * mx + ny * my + nz * mz < 0) { nx = -nx; ny = -ny; nz = -nz; }
                    int rgb = stl & 0xFFFFFF;
                    boolean shiny = !isGlass && !lamp && (rgb == d.paint || rgb == d.paint2);
                    int argb = isGlass ? glassColor(0f) : (0xFF000000 | (shiny ? glossy(rgb, 0.92f, (float) nx, (float) ny, (float) nz) : scale(rgb, 0.9f)));
                    MeshSink sk = isGlass ? glass : body;
                    int lt = lamp ? FULL_BRIGHT : lt0;
                    int[] ns = { n00, n01, n11, n10 };
                    for (int k = 0; k < 4; k++) sk.vertex((float) st.rx[ns[k]], (float) st.ry[ns[k]], (float) st.rz[ns[k]], (float) nx, (float) ny, (float) nz, argb, lt);
                }
            }
        }
    }

    // ----------------------------------------------------------------- 光沢 / 明るさ
    private static final float LX, LY, LZ;
    static { double l = Math.sqrt(0.35 * 0.35 + 0.80 * 0.80 + 0.45 * 0.45); LX = (float) (0.35 / l); LY = (float) (0.80 / l); LZ = (float) (0.45 / l); }

    /** 塗装色に擬似的な環境反射(空/地面/水平線の帯)と太陽ハイライトを乗せる */
    private static int glossy(int rgb, float dark, float nx, float ny, float nz) {
        float sky = Math.max(0f, ny);
        float mult = 1.02f + 0.20f * sky;
        float hb = (float) Math.exp(-Math.pow((ny - 0.40) / 0.22, 2));
        mult += 0.12f * hb;
        if (ny < -0.2f) mult -= 0.25f * -ny;
        float d = nx * LX + ny * LY + nz * LZ;
        float spec = d > 0 ? (float) Math.pow(d, 26) * 0.65f + (float) Math.pow(d, 5) * 0.10f : 0f;
        mult *= dark;
        int r = (int) Math.min(255, ((rgb >> 16) & 255) * mult + spec * 255);
        int g = (int) Math.min(255, ((rgb >> 8) & 255) * mult + spec * 255);
        int b = (int) Math.min(255, (rgb & 255) * mult + spec * 255);
        return (r << 16) | (g << 8) | b;
    }

    /** ライトマップを少し持ち上げて暗く見えすぎないようにする */
    private static int boost(int packed) {
        int block = (packed >> 4) & 15, sky = (packed >> 20) & 15;
        block = Math.max(block, 4); sky = Math.min(15, sky + 2);
        return (block << 4) | (sky << 20);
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
        int a = dm > 0.35f ? 0x40 : 0x78; // 大破でガラス割れ(薄く)
        return (a << 24) | 0x586C7C;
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
        if (d.retroLamps && st.damage < 0.30f && ((st.partMask & 0b101) == 0)) {   // リトラクタブル(上がった状態)ヘッドライト
            double lx0 = d.x[0] - 0.40, lx1 = d.x[0] - 0.20;
            for (int sd = -1; sd <= 1; sd += 2) {
                double zc = sd * 0.50;
                box(s, fr, lx0, d.roofY[1] - 0.02, zc - 0.20, lx1, d.roofY[1] + 0.20, zc + 0.20, 0x1A1A1D, l);
                double[] a0 = new double[3], b0 = new double[3], c0 = new double[3], e0 = new double[3];
                fr.toWorld(d, lx1 + 0.004, d.roofY[1] + 0.02, zc - 0.17, a0); fr.toWorld(d, lx1 + 0.004, d.roofY[1] + 0.02, zc + 0.17, b0);
                fr.toWorld(d, lx1 + 0.004, d.roofY[1] + 0.17, zc + 0.17, c0); fr.toWorld(d, lx1 + 0.004, d.roofY[1] + 0.17, zc - 0.17, e0);
                s.quad((float) a0[0], (float) a0[1], (float) a0[2], (float) b0[0], (float) b0[1], (float) b0[2], (float) c0[0], (float) c0[1], (float) c0[2],
                    (float) e0[0], (float) e0[1], (float) e0[2], (float) fr.fx, (float) fr.fy, (float) fr.fz, 0xFFFFF6DC, FULL_BRIGHT);
            }
        }
        if (d.hoodPart >= 0 && ((st.partMask >> d.hoodPart) & 1) != 0) {
            double ex0 = d.engineX[0], ex1 = d.engineX[1];
            box(s, fr, ex0, 0.34, -0.42, ex1, 0.62, 0.42, 0x3A3D42, l);
            box(s, fr, ex0 + 0.1, 0.62, -0.30, ex1 - 0.1, 0.72, 0.30, 0x5A2A28, l);
            box(s, fr, ex0 + 0.05, 0.50, 0.42, ex0 + 0.35, 0.70, 0.60, 0x2A2C30, l);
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
