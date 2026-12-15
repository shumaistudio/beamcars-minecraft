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
    public static final byte BT_NORMAL = 0, BT_STRUT = 1, BT_RIGID = 2, BT_WELD = 3;
    public static final double G = 9.81;

    /** 脱落パーツ (パネル格子ノード + 溶接ビーム) */
    public static final class Part {
        public int s0, s1, j0, j1, rows, cols, caps;
        public int[] node;   // rows*cols
        public int[] weld;   // node と同数: 親リングノードへの溶接ビーム
    }

    public static final class Built {
        public Part[] parts = new Part[0];
        public int[] partOfNode;
        public double[] stopK;
        public int[][] arm = new int[4][2];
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
        public double maxOmega, maxOmegaHull;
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
        double[] partMass = new double[d.parts.length];
        double panelMassTotal = 0;
        for (int pi = 0; pi < d.parts.length; pi++) {
            int[] pd = d.parts[pi];
            double area = (double) (pd[1] - pd[0]) / d.lodFactor * (pd[3] - pd[2]);
            partMass[pi] = Math.max(Math.max(8, 5.0 + 2.2 * area) * d.partMassScale, 3.5 * (pd[1] - pd[0] + 1) * (pd[3] - pd[2] + 1));
            panelMassTotal += partMass[pi];
        }
        double Mb = d.mass - 4 * d.wheelMass - 8 * pivotMass - panelMassTotal;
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

        // ---- 脱落パーツのパネルノード ----
        B.parts = new Part[d.parts.length];
        for (int pi = 0; pi < d.parts.length; pi++) {
            int[] pd = d.parts[pi];
            Part pt = new Part();
            pt.s0 = pd[0]; pt.s1 = pd[1]; pt.j0 = pd[2]; pt.j1 = pd[3]; pt.caps = pd[4];
            pt.rows = pt.s1 - pt.s0 + 1; pt.cols = pt.j1 - pt.j0 + 1;
            pt.node = new int[pt.rows * pt.cols]; pt.weld = new int[pt.rows * pt.cols];
            double pm = partMass[pi] / (pt.rows * pt.cols);
            for (int r = 0; r < pt.rows; r++) {
                for (int c = 0; c < pt.cols; c++) {
                    int rn = B.ring[pt.s0 + r][pt.j0 + c], cn = B.center[pt.s0 + r];
                    double[] a = t.nodes.get(rn), cc = t.nodes.get(cn);
                    double ox = 0, oy = a[1] - cc[1], oz = a[2] - cc[2];
                    double ol = Math.sqrt(oy * oy + oz * oz); if (ol < 1e-6) ol = 1;
                    pt.node[r * pt.cols + c] = addNode(t, a[0], a[1] + oy / ol * 0.04, a[2] + oz / ol * 0.04, pm, 0.05, 0, 0, KIND_HULL);
                }
            }
            B.parts[pi] = pt;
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
            boolean mount = i == d.frontAxleStation || i == d.rearAxleStation;
            double ks = (cab ? 1.9 : (mount ? 1.15 : (crF || crR ? 0.6 : 1.0))) * sk * d.lodRing;
            double y = cab ? d.cageYield : (mount ? d.panelYield * 1.5 : (crF || crR ? d.crumpleYield : d.panelYield));
            double br = cab || mount ? 0.6 : 0.35;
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
            boolean mount = i == d.frontAxleStation || i + 1 == d.frontAxleStation || i == d.rearAxleStation || i + 1 == d.rearAxleStation;
            double ks = (cab ? 1.9 : (mount ? 1.1 : (crF || crR ? 0.6 : 1.0))) * sk * d.lodLong;
            double y = cab ? d.cageYield : (mount ? d.panelYield * 1.5 : (crF || crR ? d.crumpleYield : d.panelYield));
            double br = cab || mount ? 0.6 : 0.35;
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

        // ---- パネル内部ビーム + 溶接 ----
        double weldBase = 7000.0 * Math.pow(d.mass / 1450.0, 0.35) * d.weldScale / d.lodFactor;
        for (Part pt : B.parts) {
            for (int r = 0; r < pt.rows; r++) {
                for (int c = 0; c < pt.cols; c++) {
                    int a = pt.node[r * pt.cols + c];
                    if (c + 1 < pt.cols) addDamped(t, a, pt.node[r * pt.cols + c + 1], 1.5e5 * sk, BT_NORMAL, 0.04, 0.6);
                    if (r + 1 < pt.rows) addDamped(t, a, pt.node[(r + 1) * pt.cols + c], 1.5e5 * sk, BT_NORMAL, 0.04, 0.6);
                    if (c + 1 < pt.cols && r + 1 < pt.rows) {
                        addDamped(t, a, pt.node[(r + 1) * pt.cols + c + 1], 1.0e5 * sk, BT_NORMAL, 0.04, 0.6);
                        addDamped(t, pt.node[r * pt.cols + c + 1], pt.node[(r + 1) * pt.cols + c], 1.0e5 * sk, BT_NORMAL, 0.04, 0.6);
                    }
                    // 溶接 (後端/上縁はヒンジとして強め)
                    double f = weldBase * (r == pt.rows - 1 && pt.caps == 0 ? 2.5 : 1.0) * (pt.caps != 0 ? 1.0 : 1.0);
                    pt.weld[r * pt.cols + c] = addDamped(t, a, B.ring[pt.s0 + r][pt.j0 + c], 3.0e5, BT_WELD, 0, f);
                }
            }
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
                // Aアーム (下): 過大荷重で破断 → ホイール脱落
                double armBreak = Math.max(120e3, 20 * load) * d.suspStrength;
                B.arm[w][0] = addBeam(t, h, pivots[ax][0], 2.0e6, BT_RIGID, 0, armBreak, false);
                B.arm[w][1] = addBeam(t, h, pivots[ax][1], 2.0e6, BT_RIGID, 0, armBreak, false);
                // ストラット
                int jr = side == 0 ? d.strutRing : RING - 1 - d.strutRing;
                int top = B.ring[st][jr];
                B.strutTop[w] = top;
                double[] hp = t.nodes.get(h), tp = t.nodes.get(top);
                double len0 = Math.sqrt(sq(tp[0] - hp[0]) + sq(tp[1] - hp[1]) + sq(tp[2] - hp[2]));
                double uy = (tp[1] - hp[1]) / len0;
                double fs = load / Math.max(0.3, uy);
                int bi = addBeam(t, h, top, kS, BT_STRUT, 0, Math.max(140e3, 26 * load) * d.suspStrength, false);
                // ストラット上端をサブフレームへ直結 (荷重経路の補強)
                addBeam(t, top, pivots[ax][0], 1.0e6 * Math.sqrt(d.suspStrength), BT_RIGID, 0, 0, false);
                addBeam(t, top, pivots[ax][1], 1.0e6 * Math.sqrt(d.suspStrength), BT_RIGID, 0, 0, false);
                double[] sb = t.beams.get(bi);
                sb[7] = len0 - d.travelUp;
                sb[8] = len0 + d.travelDown;
                B.strut[w] = bi;
                // c, rest はfinalizeで上書きするため一時保存
                sb[9] = len0 + fs / kS; // rest
                sb[10] = cS;
                sb[11] = Math.max(6.0e5, load * 300) * Math.sqrt(d.suspStrength);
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
        B.type = new byte[m]; B.surf = new boolean[m]; B.stopK = new double[m];
        B.partOfNode = new int[n];
        java.util.Arrays.fill(B.partOfNode, -1);
        for (int pi = 0; pi < B.parts.length; pi++) for (int nd : B.parts[pi].node) B.partOfNode[nd] = pi;
        double[] ksum = new double[n];
        for (int i = 0; i < m; i++) {
            double[] bm = t.beams.get(i);
            int a = (int) bm[0], b = (int) bm[1];
            B.a[i] = a; B.b[i] = b; B.k[i] = bm[2]; B.type[i] = (byte) bm[3]; B.yield[i] = bm[4]; B.brk[i] = bm[5];
            B.surf[i] = bm[6] == 1;
            double L = Math.sqrt(sq(B.lx[a] - B.lx[b]) + sq(B.ly[a] - B.ly[b]) + sq(B.lz[a] - B.lz[b]));
            B.rest0[i] = L; B.rest[i] = L;
            double mred = B.mass[a] * B.mass[b] / (B.mass[a] + B.mass[b]);
            B.c[i] = 2 * (bm[6] == 2 ? 0.30 : 0.08) * Math.sqrt(B.k[i] * mred);
            if (B.type[i] == BT_STRUT) {
                B.stopLo[i] = bm[7]; B.stopHi[i] = bm[8]; B.rest[i] = bm[9]; B.c[i] = bm[10];
                B.stopK[i] = bm[11];
            } else if (B.type[i] == BT_RIGID) {
                B.c[i] = 2 * 0.06 * Math.sqrt(B.k[i] * mred);
            }
            ksum[a] += B.k[i]; ksum[b] += B.k[i];
        }
        // 安定化: 剛性が集中して固有振動数が高すぎるノードに繋がる通常/溶接ビームを軟化 (質量は保存)
        final double WMAX2 = 1100.0 * 1100.0;
        for (int pass = 0; pass < 4; pass++) {
            java.util.Arrays.fill(ksum, 0);
            for (int i = 0; i < m; i++) { ksum[B.a[i]] += B.k[i]; ksum[B.b[i]] += B.k[i]; }
            boolean changed = false;
            for (int i = 0; i < m; i++) {
                if (B.type[i] != BT_NORMAL && B.type[i] != BT_WELD) continue;
                int a = B.a[i], bb = B.b[i];
                double fa = WMAX2 * B.mass[a] / ksum[a], fb = WMAX2 * B.mass[bb] / ksum[bb];
                double f = Math.min(1.0, Math.min(fa, fb));
                if (f < 0.999) { B.k[i] *= f; B.c[i] *= Math.sqrt(f); changed = true; }
            }
            if (!changed) break;
        }
        java.util.Arrays.fill(ksum, 0);
        for (int i = 0; i < m; i++) { ksum[B.a[i]] += B.k[i]; ksum[B.b[i]] += B.k[i]; }
        double mo = 0, mh = 0;
        for (int i = 0; i < n; i++) { double w = Math.sqrt(ksum[i] / B.mass[i]); mo = Math.max(mo, w); if (B.kind[i] == KIND_HULL) mh = Math.max(mh, w); }
        B.maxOmega = mo; B.maxOmegaHull = mh;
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
        t.beams.add(new double[] { a, b, k, type, yield, brk, surf ? 1 : 0, 0, 0, 0, 0, 0 });
        return t.beams.size() - 1;
    }

    private static int addDamped(Tmp t, int a, int b, double k, byte type, double yield, double brk) {
        int i = addBeam(t, a, b, k, type, yield, brk, false);
        t.beams.get(i)[6] = 2;
        return i;
    }
}
