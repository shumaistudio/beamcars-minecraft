package dev.beamcars.physics;

/** セダン / トラック / GT の定義。 */
public final class VehicleDefs {
    private VehicleDefs() {}

    public static final VehicleDef SEDAN = refine(sedan());
    public static final VehicleDef TRUCK = refine(truck());
    public static final VehicleDef GT = refine(gt());
    public static final VehicleDef AE86 = refine(ae86());
    public static final VehicleDef[] ALL = { SEDAN, TRUCK, GT, AE86 };

    public static VehicleDef byId(int id) { return ALL[Math.max(0, Math.min(ALL.length - 1, id))]; }

    /** 各区間の中間にステーションを追加してノード/ビームを約2倍に細分化 (潰れ方・変形がより細かくなる)。 */
    private static VehicleDef refine(VehicleDef o) {
        VehicleDef r = new VehicleDef();
        try {
            for (java.lang.reflect.Field f : VehicleDef.class.getFields()) f.set(r, f.get(o));
        } catch (IllegalAccessException e) { throw new RuntimeException(e); }
        int S = o.stations(), N = 2 * S - 1;
        double[][] src = { o.x, o.floorY, o.sillY, o.beltY, o.roofY, o.wFloor, o.wSill, o.wBelt, o.wRoof };
        double[][] dst = new double[src.length][N];
        for (int k = 0; k < src.length; k++) {
            for (int i = 0; i < S; i++) {
                dst[k][2 * i] = src[k][i];
                if (i + 1 < S) dst[k][2 * i + 1] = 0.5 * (src[k][i] + src[k][i + 1]);
            }
        }
        r.x = dst[0]; r.floorY = dst[1]; r.sillY = dst[2]; r.beltY = dst[3]; r.roofY = dst[4];
        r.wFloor = dst[5]; r.wSill = dst[6]; r.wBelt = dst[7]; r.wRoof = dst[8];
        r.massW = new double[N]; r.cabin = new boolean[N]; r.glassSide = new boolean[N]; r.glassTop = new boolean[N];
        for (int i = 0; i < S; i++) {
            r.massW[2 * i] = 0.6 * o.massW[i];
            r.cabin[2 * i] = o.cabin[i];
            if (i + 1 < S) {
                r.massW[2 * i + 1] = 0.2 * (o.massW[i] + o.massW[i + 1]);
                r.cabin[2 * i + 1] = o.cabin[i] && o.cabin[i + 1];
                r.glassSide[2 * i] = r.glassSide[2 * i + 1] = o.glassSide[i];
                r.glassTop[2 * i] = r.glassTop[2 * i + 1] = o.glassTop[i];
            }
        }
        r.frontAxleStation = 2 * o.frontAxleStation; r.rearAxleStation = 2 * o.rearAxleStation;
        r.frameRear = 2 * o.frameRear; r.frameFront = 2 * o.frameFront; r.frameMid = 2 * o.frameMid;
        r.crumpleFrontLast = 2 * o.crumpleFrontLast; r.crumpleRearFirst = o.crumpleRearFirst >= 99 ? 99 : 2 * o.crumpleRearFirst;
        if (o.secondaryFrom < 999) r.secondaryFrom = 2 * o.secondaryFrom;
        r.parts = new int[o.parts.length][];
        for (int p = 0; p < o.parts.length; p++) r.parts[p] = new int[] { 2 * o.parts[p][0], 2 * o.parts[p][1], o.parts[p][2], o.parts[p][3], o.parts[p][4] };
        r.lodFactor = 2; r.lodRing = 0.5; r.lodLong = 1.4;
        return r;
    }

    // 列: x, floor, sill, belt, roof, wF, wS, wB, wR
    private static void stations(VehicleDef d, double[][] t) {
        int n = t.length;
        d.x = new double[n]; d.floorY = new double[n]; d.sillY = new double[n]; d.beltY = new double[n]; d.roofY = new double[n];
        d.wFloor = new double[n]; d.wSill = new double[n]; d.wBelt = new double[n]; d.wRoof = new double[n];
        for (int i = 0; i < n; i++) {
            d.x[i] = t[i][0]; d.floorY[i] = t[i][1]; d.sillY[i] = t[i][2]; d.beltY[i] = t[i][3]; d.roofY[i] = t[i][4];
            d.wFloor[i] = t[i][5]; d.wSill[i] = t[i][6]; d.wBelt[i] = t[i][7]; d.wRoof[i] = t[i][8];
        }
        d.massW = new double[n]; d.cabin = new boolean[n]; d.glassSide = new boolean[n]; d.glassTop = new boolean[n];
    }

    private static VehicleDef sedan() {
        VehicleDef d = new VehicleDef();
        d.id = "sedan"; d.typeId = 0; d.nameKey = "vehicle.beamcars.sedan"; d.mass = 1450;
        stations(d, new double[][] {
            { 2.35, 0.34, 0.50, 0.62, 0.66, 0.52, 0.72, 0.70, 0.50 },
            { 2.05, 0.28, 0.44, 0.74, 0.80, 0.62, 0.86, 0.84, 0.66 },
            { 1.35, 0.26, 0.42, 0.80, 0.88, 0.66, 0.90, 0.89, 0.74 },
            { 0.80, 0.26, 0.42, 0.84, 0.93, 0.66, 0.90, 0.90, 0.76 },
            { 0.10, 0.26, 0.42, 0.98, 1.50, 0.66, 0.90, 0.88, 0.68 },
            {-0.75, 0.26, 0.42, 0.98, 1.50, 0.66, 0.90, 0.88, 0.68 },
            {-1.35, 0.27, 0.43, 0.92, 1.02, 0.66, 0.89, 0.88, 0.72 },
            {-2.05, 0.30, 0.45, 0.88, 0.96, 0.62, 0.86, 0.84, 0.68 },
            {-2.35, 0.34, 0.50, 0.80, 0.86, 0.52, 0.74, 0.72, 0.56 },
        });
        d.massW = new double[] { 0.7, 1.4, 2.0, 1.2, 1.1, 1.0, 1.0, 1.0, 0.5 };
        d.cabin = new boolean[] { false, false, false, true, true, true, false, false, false };
        d.glassTop = new boolean[] { false, false, false, true, false, true, false, false };
        d.glassSide = new boolean[] { false, false, false, false, true, false, false, false };
        d.frontAxleStation = 2; d.rearAxleStation = 6;
        d.frameRear = 5; d.frameFront = 3; d.frameMid = 4;
        d.crumpleFrontLast = 2; d.crumpleRearFirst = 6;
        d.parts = new int[][] { {1,3,3,4,0}, {6,7,3,4,0}, {0,1,0,7,1}, {7,8,0,7,2}, {4,5,1,3,0}, {4,5,4,6,0} }; d.hoodPart = 0; d.engineX = new double[] { 1.2, 2.0 };
        d.trackFront = 0.78; d.trackRear = 0.78;
        d.wheelR = 0.31; d.wheelW = 0.21; d.wheelMass = 32; d.wheelInertia = 1.1;
        d.mu = 1.05; d.tireK = 2.2e5; d.tireC = 600; d.rollRes = 0.013;
        d.springHzF = 1.25; d.springHzR = 1.35; d.damperZeta = 0.32; d.arbK = 9000; d.travelUp = 0.11; d.travelDown = 0.13;
        d.rpmPts = new double[] { 800, 1500, 2500, 4000, 5000, 6000, 6500 };
        d.torquePts = new double[] { 95, 150, 185, 200, 195, 170, 135 };
        d.idle = 800; d.redline = 6500; d.launchRpm = 1800; d.engineBrake0 = 22; d.engineBrakeK = 0.03;
        d.ratios = new double[] { 4.17, 2.34, 1.52, 1.14, 0.86, 0.69 };
        d.reverseRatio = 3.6; d.finalDrive = 3.9; d.frontShare = 1.0; d.lsd = 0; d.lsdMax = 0;
        d.brakeF = 1900; d.brakeR = 1000; d.maxSteer = 0.52; d.steerSpeedRef = 22; d.assist = 0.45; d.stability = 0.0;
        d.cdA = 0.68; d.clA = 0.0;
        d.seats = new double[][] { { -0.10, 0.36, 0.38 }, { -0.10, 0.36, -0.38 }, { -0.95, 0.36, 0.38 }, { -0.95, 0.36, -0.38 } };
        d.paint = 0xC02828; d.paint2 = 0xC02828;
        return d;
    }

    private static VehicleDef truck() {
        VehicleDef d = new VehicleDef();
        d.id = "truck"; d.typeId = 1; d.nameKey = "vehicle.beamcars.truck"; d.mass = 3400;
        stations(d, new double[][] {
            { 3.05, 0.52, 0.68, 1.10, 1.30, 0.75, 0.98, 0.95, 0.90 },
            { 2.85, 0.46, 0.63, 1.45, 1.60, 0.88, 1.03, 1.03, 0.97 },
            { 2.55, 0.46, 0.63, 1.55, 2.45, 0.90, 1.03, 1.03, 0.95 },
            { 1.90, 0.46, 0.63, 1.55, 2.45, 0.90, 1.03, 1.03, 0.95 },
            { 0.95, 0.46, 0.63, 1.55, 2.45, 0.90, 1.03, 1.03, 0.95 },
            { 0.80, 0.85, 1.10, 2.70, 3.05, 0.95, 1.05, 1.05, 1.00 },
            {-0.90, 0.85, 1.10, 2.70, 3.05, 0.95, 1.05, 1.05, 1.00 },
            {-1.70, 0.85, 1.10, 2.70, 3.05, 0.95, 1.05, 1.05, 1.00 },
            {-3.10, 0.85, 1.10, 2.70, 3.05, 0.95, 1.05, 1.05, 1.00 },
            {-3.25, 0.88, 1.10, 2.60, 2.95, 0.90, 1.00, 1.00, 0.95 },
        });
        d.massW = new double[] { 0.6, 1.2, 2.0, 3.0, 1.5, 1.4, 1.8, 2.6, 1.6, 0.4 };
        d.cabin = new boolean[] { false, false, true, true, true, false, false, false, false, false };
        d.glassTop = new boolean[] { false, true, false, false, false, false, false, false, false };
        d.glassSide = new boolean[] { false, false, true, true, false, false, false, false, false };
        d.secondaryFrom = 5;
        d.frontAxleStation = 3; d.rearAxleStation = 7; d.strutRing = 1;
        d.frameRear = 4; d.frameFront = 2; d.frameMid = 3;
        d.crumpleFrontLast = 1; d.crumpleRearFirst = 8;
        d.parts = new int[][] { {0,1,0,7,1}, {2,3,1,3,0}, {2,3,4,6,0}, {8,9,0,7,2} }; d.partMassScale = 1.6;
        d.trackFront = 0.93; d.trackRear = 0.93;
        d.wheelR = 0.40; d.wheelW = 0.27; d.wheelMass = 55; d.wheelInertia = 3.0;
        d.mu = 0.95; d.tireK = 5.5e5; d.tireC = 1800; d.rollRes = 0.016; d.suspStrength = 6.0;
        d.springHzF = 1.05; d.springHzR = 1.15; d.damperZeta = 0.30; d.arbK = 24000; d.travelUp = 0.14; d.travelDown = 0.16;
        d.rpmPts = new double[] { 700, 1200, 1800, 2600, 3200, 3800 };
        d.torquePts = new double[] { 300, 520, 600, 560, 460, 300 };
        d.idle = 700; d.redline = 3800; d.launchRpm = 1300; d.engineBrake0 = 60; d.engineBrakeK = 0.12;
        d.ratios = new double[] { 6.0, 3.6, 2.2, 1.45, 1.0, 0.78 };
        d.reverseRatio = 6.0; d.finalDrive = 4.6; d.frontShare = 1.0; d.lsd = 20; d.lsdMax = 600;
        d.brakeF = 3400; d.brakeR = 2600; d.maxSteer = 0.50; d.steerSpeedRef = 16; d.assist = 1.0; d.stability = 0.5;
        d.shiftUpFrac = 0.78; d.shiftTime = 0.40;
        d.cdA = 5.0; d.clA = 0.0; d.structK = 1.25;
        d.seats = new double[][] { { 1.55, 0.92, 0.45 }, { 1.55, 0.92, -0.45 } };
        d.paint = 0x2F5FA8; d.paint2 = 0xEFEFEF; d.weldScale = 0.6;
        return d;
    }

    private static VehicleDef gt() {
        VehicleDef d = new VehicleDef();
        d.id = "gt"; d.typeId = 2; d.nameKey = "vehicle.beamcars.gt"; d.mass = 1500;
        stations(d, new double[][] {
            { 2.25, 0.22, 0.34, 0.50, 0.54, 0.60, 0.80, 0.78, 0.60 },
            { 1.90, 0.17, 0.31, 0.58, 0.64, 0.70, 0.93, 0.91, 0.78 },
            { 1.35, 0.17, 0.31, 0.64, 0.70, 0.72, 0.97, 0.96, 0.82 },
            { 0.55, 0.17, 0.31, 0.70, 0.78, 0.74, 0.98, 0.97, 0.84 },
            {-0.15, 0.17, 0.33, 0.78, 1.22, 0.72, 0.98, 0.94, 0.62 },
            {-0.85, 0.17, 0.33, 0.78, 1.20, 0.72, 0.98, 0.94, 0.60 },
            {-1.30, 0.18, 0.33, 0.80, 0.96, 0.72, 0.98, 0.95, 0.76 },
            {-1.85, 0.21, 0.35, 0.78, 0.88, 0.70, 0.95, 0.93, 0.74 },
            {-2.20, 0.23, 0.37, 0.72, 0.80, 0.60, 0.80, 0.80, 0.62 },
        });
        d.massW = new double[] { 0.7, 1.5, 2.4, 1.6, 1.0, 1.0, 1.1, 0.9, 0.5 };
        d.cabin = new boolean[] { false, false, false, true, true, true, false, false, false };
        d.glassTop = new boolean[] { false, false, false, true, false, true, false, false };
        d.glassSide = new boolean[] { false, false, false, false, true, true, false, false };
        d.frontAxleStation = 2; d.rearAxleStation = 6;
        d.frameRear = 5; d.frameFront = 3; d.frameMid = 4;
        d.crumpleFrontLast = 2; d.crumpleRearFirst = 7;
        d.parts = new int[][] { {1,3,3,4,0}, {6,7,3,4,0}, {0,1,0,7,1}, {7,8,0,7,2}, {4,5,1,3,0}, {4,5,4,6,0} }; d.hoodPart = 0; d.engineX = new double[] { 0.8, 1.9 }; d.weldScale = 1.1;
        d.trackFront = 0.84; d.trackRear = 0.86;
        d.wheelR = 0.34; d.wheelW = 0.29; d.wheelMass = 36; d.wheelInertia = 1.4;
        d.mu = 1.35; d.tireK = 2.6e5; d.tireC = 700; d.rollRes = 0.012;
        d.springHzF = 1.75; d.springHzR = 1.85; d.damperZeta = 0.38; d.arbK = 16000; d.travelUp = 0.09; d.travelDown = 0.10;
        d.rpmPts = new double[] { 900, 2000, 3500, 4500, 5500, 6500, 7200 };
        d.torquePts = new double[] { 300, 430, 520, 550, 530, 470, 400 };
        d.idle = 900; d.redline = 7200; d.launchRpm = 2400; d.engineBrake0 = 45; d.engineBrakeK = 0.06;
        d.ratios = new double[] { 3.6, 2.4, 1.75, 1.35, 1.05, 0.85 };
        d.reverseRatio = 3.4; d.finalDrive = 3.55; d.frontShare = 0.0; d.lsd = 60; d.lsdMax = 900;
        d.brakeF = 2300; d.brakeR = 1500;
        d.maxSteer = 0.46; d.steerSpeedRef = 28; d.assist = 1.0; d.tcsKappa = 0.12; d.stability = 1.0;
        d.shiftUpFrac = 0.90; d.shiftTime = 0.18;
        d.cdA = 0.62; d.clA = 0.9; d.structK = 1.1;
        d.seats = new double[][] { { -0.05, 0.20, 0.36 }, { -0.05, 0.20, -0.36 } };
        d.paint = 0xF2B90F; d.paint2 = 0xF2B90F;
        return d;
    }

    /** AE86 (スプリンター・トレノ 3ドア風): 軽量FR・ハチロク。ドリフトしやすい特性。 */
    private static VehicleDef ae86() {
        VehicleDef d = new VehicleDef();
        d.id = "ae86"; d.typeId = 3; d.nameKey = "vehicle.beamcars.ae86"; d.mass = 950;
        stations(d, new double[][] {
            { 2.00, 0.27, 0.42, 0.55, 0.62, 0.50, 0.70, 0.68, 0.55 },
            { 1.70, 0.24, 0.38, 0.66, 0.74, 0.58, 0.78, 0.76, 0.66 },
            { 1.15, 0.24, 0.38, 0.72, 0.80, 0.62, 0.80, 0.79, 0.68 },
            { 0.60, 0.24, 0.38, 0.74, 0.84, 0.62, 0.81, 0.80, 0.70 },
            { 0.00, 0.24, 0.38, 0.86, 1.30, 0.62, 0.81, 0.78, 0.60 },
            {-0.85, 0.24, 0.38, 0.86, 1.30, 0.62, 0.81, 0.78, 0.58 },
            {-1.25, 0.25, 0.39, 0.84, 1.12, 0.62, 0.80, 0.78, 0.62 },
            {-1.95, 0.27, 0.41, 0.82, 0.90, 0.60, 0.78, 0.76, 0.66 },
            {-2.20, 0.29, 0.44, 0.76, 0.84, 0.52, 0.72, 0.70, 0.58 },
        });
        d.massW = new double[] { 0.8, 1.5, 2.0, 1.1, 1.0, 0.9, 1.0, 0.9, 0.5 };
        d.cabin = new boolean[] { false, false, false, true, true, true, false, false, false };
        d.glassTop = new boolean[] { false, false, false, true, false, true, false, false };
        d.glassSide = new boolean[] { false, false, false, false, true, true, false, false };
        d.frontAxleStation = 2; d.rearAxleStation = 6;
        d.frameRear = 5; d.frameFront = 3; d.frameMid = 4;
        d.crumpleFrontLast = 2; d.crumpleRearFirst = 6;
        d.parts = new int[][] { {1,3,3,4,0}, {6,7,3,4,0}, {0,1,0,7,1}, {7,8,0,7,2}, {4,5,1,3,0}, {4,5,4,6,0} }; d.hoodPart = 0; d.engineX = new double[] { 1.0, 1.7 };
        d.trackFront = 0.68; d.trackRear = 0.67;
        d.wheelR = 0.29; d.wheelW = 0.185; d.wheelMass = 24; d.wheelInertia = 0.9;
        d.mu = 1.0; d.tireK = 1.8e5; d.tireC = 450; d.rollRes = 0.013;
        d.springHzF = 1.35; d.springHzR = 1.45; d.damperZeta = 0.30; d.arbK = 5000; d.travelUp = 0.10; d.travelDown = 0.12;
        d.rpmPts = new double[] { 900, 2000, 3000, 4000, 5200, 6000, 7000, 7600 };
        d.torquePts = new double[] { 90, 105, 118, 130, 149, 145, 130, 115 };
        d.idle = 900; d.redline = 7600; d.launchRpm = 2800; d.engineBrake0 = 22; d.engineBrakeK = 0.03;
        d.ratios = new double[] { 3.587, 2.022, 1.384, 1.0, 0.861 };
        d.reverseRatio = 3.214; d.finalDrive = 4.3; d.frontShare = 0.0; d.lsd = 80; d.lsdMax = 700;
        d.brakeF = 1100; d.brakeR = 650; d.maxSteer = 0.55; d.steerSpeedRef = 26; d.assist = 0.2; d.tcsKappa = 0.25; d.stability = 0.0;
        d.shiftUpFrac = 0.93; d.shiftTime = 0.20;
        d.cdA = 0.65; d.clA = 0.0;
        d.seats = new double[][] { { -0.05, 0.32, 0.34 }, { -0.05, 0.32, -0.34 }, { -0.80, 0.32, 0.32 }, { -0.80, 0.32, -0.32 } };
        d.paint = 0xF2F2F2; d.paint2 = 0xF2F2F2; d.paintLower = 0x16161A; d.darkBumpers = true; d.retroLamps = true;
        return d;
    }
}
