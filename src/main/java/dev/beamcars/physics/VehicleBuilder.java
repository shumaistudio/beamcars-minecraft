package dev.beamcars.physics;

import java.util.ArrayList;

/**
 * 車種定義からノード&ビームのトラス構造を生成する。
 * 各ステーションに8頂点のリング+中心ノード、リング間は縦材/斜材で結ぶ。
 * ホイールはハブ1ノード+ダブルウィッシュボーン風Aアーム(サブフレームのピボット2点)+ストラット(ばね/ダンパ)。
 */
public final class VehicleBuilder {
    private VehicleBuilder() {}

    public static final int RING = 8;
    public static final byte KIND_HULL = 0, KIND_HUB = 1, KIND_INNER = 2;
    public static final byte BT_NORMAL = 0, BT_STRUT = 1, BT_RIGID = 2;
    public static final double G = 9.81;

    public static final class Built {
        public VehicleDef def;
        public int n;
        public double[] lx, ly, lz, mass, radius, dragK, vol;
        public byte[] kind;
        public int m;
        public int[] a, b;
        public double[] k, c, rest, rest0, yield, brk, stopLo, stopHi;
        public byte[] type;
        public boolean[] surf;
        public int[][] ring;
        public int[] center;
        public int[] hub = new int[4];
        public int[] strut = new int[4];
        public int[] strutTop = new int[4];
        public double maxOmega;
        public double cgx, cgy;
        public double[] wheelLoad = new double[4];
    }

    // ---------------------------------------------------------------- build
    private static final class Tmp {
        ArrayList<double[]> nodes = new ArrayList<>(); // x,y,z,mass,radius,drag,vol,kind
        ArrayList<double[]> beams = new ArrayList<>(); // a,b,k,type,yield,brk,surf,stopLo,stopHi
    }

    private static final Built[] CACHE = new Built[16];

    /** 車種ごとに1度だけ構築して共有 (読み取り専用で扱うこと)。 */
    public static synchronized Built get(VehicleDef d) {
        if (CACHE[d.typeId] == null) CACHE[d.typeId] = build(d);
        return CACHE[d.typeId];
    }

    public static Built build(VehicleDef d) {
        final int S = d.stations();
        Tmp t = new Tmp();
        Built B = new Built();
        B.def = d;
        B.ring = new int[S][RING];
        B.center = new int[S];

        double pivotMass = 16.0;
        double Mb = d.mass - 4 * d.wheelMass - 8 * pivotMass;
        double sw = 0; for (double w : d.massW) sw += w;
        double dragPer = 0.5 * 1.2 * d.cdA / (S * RING);

        for (int i = 0; i < S; i++) {
            double[][] r = ringPts(d, i);
            double mi = Mb * d.massW[i] / sw;
            for (int j = 0; j < RING; j++) {
                B.ring[i][j] = addNode(t, d.x[i], r[j][1], r[j][0], mi * 0.72 / RING, 0.075, dragPer, mi * 0.72 / RING / d.hullDensity, KIND_HULL);
            }
            double cy = 0.5 * (d.floorY[i] + d.roofY[i]);
            B.center[i] = addNode(t, d.x[i], cy, 0, mi * 0.28, 0.0, 0, mi * 0.28 / d.hullDensity, KIND_INNER);
        }

        // ---- ホイールハブ / サブフレームピボット ----
        int[] axleSt = { d.frontAxleStation, d.rearAxleStation };
        int[][] pivots = new int[2][2]; // [axle][0=前側,1=後側]
        for (int ax = 0; ax < 2; ax++) {
            int st = axleSt[ax];
            double xa = d.x[st];
            double track = ax == 0 ? d.trackFront : d.trackRear;
            for (int side = 0; side < 2; side++) {
                int w = ax * 2 + side;
                double z = (side == 0 ? -1 : 1) * track;
                B.hub[w] = addNode(t, xa, d.wheelR, z, d.wheelMass, 0.0, 0, 0.03, KIND_HUB);
            }
            pivots[ax][0] = addNode(t, xa + d.pivotDX, d.wheelR + 0.01, 0, pivotMass, 0, 0, 0, KIND_INNER);
            pivots[ax][1] = addNode(t, xa - d.pivotDX, d.wheelR + 0.01, 0, pivotMass, 0, 0, 0, KIND_INNER);
        }

        // ---- ビーム: 各ステーションのリング ----
        double sk = d.structK;
        for (int i = 0; i < S; i++) {
            boolean cab = d.cabin[i];
            boolean crF = i <= d.crumpleFrontLast, crR = i >= d.crumpleRearFirst;
            double ks = (cab ? 1.9 : (crF || crR ? 0.6 : 1.0)) * sk;
            double y = cab ? d.cageYield : (crF || crR ? d.crumpleYield : d.panelYield);
            double br = cab ? 0.6 : 0.35;
            for (int j = 0; j < RING; j++) {
                int a = B.ring[i][j];
                addBeam(t, a, B.ring[i][(j + 1) % RING], 6.0e5 * ks, BT_NORMAL, y, br, true);
                addBeam(t, a, B.ring[i][(j + 2) % RING], 3.5e5 * ks, BT_NORMAL, y, br, false);
                if (j < RING / 2) addBeam(t, a, B.ring[i][j + RING / 2], 2.5e5 * ks, BT_NORMAL, y, br, false);
                addBeam(t, a, B.center[i], 3.0e5 * ks, BT_NORMAL, y, br, false);
            }
        }
        // ---- ステーション間 ----
        for (int i = 0; i < S - 1; i++) {
            boolean cab = d.cabin[i] && d.cabin[i + 1];
            boolean crF = i + 1 <= d.crumpleFrontLast, crR = i >= d.crumpleRearFirst - 1;
            double ks = (cab ? 1.9 : (crF || crR ? 0.6 : 1.0)) * sk;
            double y = cab ? d.cageYield : (crF || crR ? d.crumpleYield : d.panelYield);
            double br = cab ? 0.6 : 0.35;
            double[] kl = { 1.4e6, 1.2e6, 8.0e5, 5.0e5, 5.0e5, 8.0e5, 1.2e6, 1.4e6 };
            for (int j = 0; j < RING; j++) {
                int a = B.ring[i][j], b = B.ring[i + 1][j];
                addBeam(t, a, b, kl[j] * ks, BT_NORMAL, y, br, true);
                addBeam(t, a, B.ring[i + 1][(j + 1) % RING], 3.0e5 * ks, BT_NORMAL, y, br, false);
                addBeam(t, a, B.ring[i + 1][(j + RING - 1) % RING], 3.0e5 * ks, BT_NORMAL, y, br, false);
                addBeam(t, B.center[i], b, 1.5e5 * ks, BT_NORMAL, y, br, false);
                addBeam(t, a, B.center[i + 1], 1.5e5 * ks, BT_NORMAL, y, br, false);
            }
            addBeam(t, B.center[i], B.center[i + 1], 3.0e5 * ks, BT_NORMAL, y, br, false);
        }

        // ---- サスペンション ----
        // 静荷重と重心
        double cgx = 0, cgy = 0, mt = 0;
        for (double[] nd : t.nodes) { cgx += nd[0] * nd[3]; cgy += nd[1] * nd[3]; mt += nd[3]; }
        cgx /= mt; cgy /= mt;
        B.cgx = cgx; B.cgy = cgy;
        double xF = d.x[d.frontAxleStation], xR = d.x[d.rearAxleStation];
        double fF = (cgx - xR) / (xF - xR);
        double loadF = d.mass * G * fF * 0.5, loadR = d.mass * G * (1 - fF) * 0.5;
        B.wheelLoad[0] = B.wheelLoad[1] = loadF; B.wheelLoad[2] = B.wheelLoad[3] = loadR;

        for (int ax = 0; ax < 2; ax++) {
            int st = axleSt[ax];
            double load = ax == 0 ? loadF : loadR;
            double hz = ax == 0 ? d.springHzF : d.springHzR;
            double ms = load / G - d.wheelMass;
            double kS = ms * Math.pow(2 * Math.PI * hz, 2);
            double cS = 2 * d.damperZeta * Math.sqrt(kS * ms);
            for (int side = 0; side < 2; side++) {
                int w = ax * 2 + side;
                int h = B.hub[w];
                // Aアーム (下)
                addBeam(t, h, pivots[ax][0], 2.0e6, BT_RIGID, 0, 0, false);
                addBeam(t, h, pivots[ax][1], 2.0e6, BT_RIGID, 0, 0, false);
                // ストラット
                int jr = side == 0 ? d.strutRing : RING - 1 - d.strutRing;
                int top = B.ring[st][jr];
                B.strutTop[w] = top;
                double[] hp = t.nodes.get(h), tp = t.nodes.get(top);
                double len0 = Math.sqrt(sq(tp[0] - hp[0]) + sq(tp[1] - hp[1]) + sq(tp[2] - hp[2]));
                double uy = (tp[1] - hp[1]) / len0;
                double fs = load / Math.max(0.3, uy);
                int bi = addBeam(t, h, top, kS, BT_STRUT, 0, 0, false);
                double[] sb = t.beams.get(bi);
                sb[7] = len0 - d.travelUp;
                sb[8] = len0 + d.travelDown;
                B.strut[w] = bi;
                // c, rest はfinalizeで上書きするため一時保存
                sb[9] = len0 + fs / kS; // rest
                sb[10] = cS;
            }
            // ピボットをハルに固定
            for (int p = 0; p < 2; p++) {
                int pv = pivots[ax][p];
                int stNb = p == 0 ? st - 1 : st + 1;
                int[] sts = stNb >= 0 && stNb < S ? new int[] { st, stNb } : new int[] { st };
                for (int s2 : sts) {
                    addBeam(t, pv, B.ring[s2][0], 1.0e6, BT_RIGID, 0, 0, false);
                    addBeam(t, pv, B.ring[s2][RING - 1], 1.0e6, BT_RIGID, 0, 0, false);
                    addBeam(t, pv, B.center[s2], 0.7e6, BT_RIGID, 0, 0, false);
                }
            }
            addBeam(t, pivots[ax][0], pivots[ax][1], 1.0e6, BT_RIGID, 0, 0, false);
        }

        return finish(t, B, d);
    }

    private static Built finish(Tmp t, Built B, VehicleDef d) {
        int n = t.nodes.size(), m = t.beams.size();
        B.n = n; B.m = m;
        B.lx = new double[n]; B.ly = new double[n]; B.lz = new double[n]; B.mass = new double[n];
        B.radius = new double[n]; B.dragK = new double[n]; B.vol = new double[n]; B.kind = new byte[n];
        for (int i = 0; i < n; i++) {
            double[] nd = t.nodes.get(i);
            B.lx[i] = nd[0]; B.ly[i] = nd[1]; B.lz[i] = nd[2]; B.mass[i] = nd[3]; B.radius[i] = nd[4];
            B.dragK[i] = nd[5]; B.vol[i] = nd[6]; B.kind[i] = (byte) nd[7];
        }
        B.a = new int[m]; B.b = new int[m]; B.k = new double[m]; B.c = new double[m]; B.rest = new double[m]; B.rest0 = new double[m];
        B.yield = new double[m]; B.brk = new double[m]; B.stopLo = new double[m]; B.stopHi = new double[m];
        B.type = new byte[m]; B.surf = new boolean[m];
        double[] ksum = new double[n];
        for (int i = 0; i < m; i++) {
            double[] bm = t.beams.get(i);
            int a = (int) bm[0], b = (int) bm[1];
            B.a[i] = a; B.b[i] = b; B.k[i] = bm[2]; B.type[i] = (byte) bm[3]; B.yield[i] = bm[4]; B.brk[i] = bm[5];
            B.surf[i] = bm[6] > 0;
            double L = Math.sqrt(sq(B.lx[a] - B.lx[b]) + sq(B.ly[a] - B.ly[b]) + sq(B.lz[a] - B.lz[b]));
            B.rest0[i] = L; B.rest[i] = L;
            double mred = B.mass[a] * B.mass[b] / (B.mass[a] + B.mass[b]);
            B.c[i] = 2 * 0.08 * Math.sqrt(B.k[i] * mred);
            if (B.type[i] == BT_STRUT) {
                B.stopLo[i] = bm[7]; B.stopHi[i] = bm[8]; B.rest[i] = bm[9]; B.c[i] = bm[10];
            } else if (B.type[i] == BT_RIGID) {
                B.c[i] = 2 * 0.15 * Math.sqrt(B.k[i] * mred);
            }
            ksum[a] += B.k[i]; ksum[b] += B.k[i];
        }
        double mo = 0;
        for (int i = 0; i < n; i++) mo = Math.max(mo, Math.sqrt(ksum[i] / B.mass[i]));
        B.maxOmega = mo;
        return B;
    }

    private static double sq(double v) { return v * v; }

    /** リング8頂点 (z, y)。順: 床L, シルL, ベルトL, ルーフL, ルーフR, ベルトR, シルR, 床R */
    public static double[][] ringPts(VehicleDef d, int i) {
        return new double[][] {
            { -d.wFloor[i], d.floorY[i] }, { -d.wSill[i], d.sillY[i] }, { -d.wBelt[i], d.beltY[i] }, { -d.wRoof[i], d.roofY[i] },
            { d.wRoof[i], d.roofY[i] }, { d.wBelt[i], d.beltY[i] }, { d.wSill[i], d.sillY[i] }, { d.wFloor[i], d.floorY[i] },
        };
    }

    private static int addNode(Tmp t, double x, double y, double z, double mass, double radius, double drag, double vol, byte kind) {
        t.nodes.add(new double[] { x, y, z, mass, radius, drag, vol, kind });
        return t.nodes.size() - 1;
    }

    private static int addBeam(Tmp t, int a, int b, double k, byte type, double yield, double brk, boolean surf) {
        t.beams.add(new double[] { a, b, k, type, yield, brk, surf ? 1 : 0, 0, 0, 0, 0 });
        return t.beams.size() - 1;
    }
}
