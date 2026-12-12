package dev.beamcars.physics;

/**
 * 車種定義。座標系は車体ローカルで x=前, y=上, z=右 (右手系: 前 × 上 = 右)。単位はSI (m, kg, N, rad)。
 * 断面(ステーション)を前から後ろへ並べ、各断面を8頂点のリングで表現する。
 */
public final class VehicleDef {
    public String id;
    public int typeId;
    public String nameKey;
    public double mass;

    // ---- 断面テーブル (S個) ----
    public double[] x, floorY, sillY, beltY, roofY, wFloor, wSill, wBelt, wRoof;
    public double[] massW;           // 質量配分の重み
    public boolean[] cabin;          // 乗員セル(高剛性)
    public boolean[] glassSide;      // 区間 i->i+1 の側面上部をガラス色に (描画用)
    public boolean[] glassTop;       // 区間 i->i+1 の天面をガラス色に (描画用)
    public int secondaryFrom = 999;  // この区間以降は第2塗装色(荷台)
    public int frontAxleStation, rearAxleStation;
    public int frameRear, frameFront, frameMid; // 車体フレーム算出用ステーション(乗員セル内)
    public int strutRing = 2;        // ストラット上端に使うリング頂点(1=シル,2=ベルト)
    public int crumpleFrontLast = 1; // 前方クランプルゾーン最後のステーション
    public int crumpleRearFirst = 99;

    // ---- ホイール/サスペンション ----
    public double trackFront, trackRear;
    public double wheelR, wheelW, wheelMass, wheelInertia;
    public double mu, tireK, tireC, rollRes;
    public double springHzF, springHzR, damperZeta, arbK, travelUp, travelDown;
    public double pivotDX = 0.30;

    // ---- エンジン/駆動 ----
    public double[] rpmPts, torquePts;
    public double idle, redline, launchRpm;
    public double engineBrake0, engineBrakeK;   // 回転抵抗 (Nm, Nm/(rad/s))
    public double[] ratios;                     // 前進ギア比
    public double reverseRatio, finalDrive, driveEff = 0.9;
    public double frontShare;                   // 前輪駆動配分 0..1
    public double lsd, lsdMax;                  // デフ差動制限 (Nm/(rad/s), Nm)
    public double brakeF, brakeR;               // 1輪あたり最大ブレーキトルク
    public double maxSteer;                     // 最大舵角(rad, 低速時)
    public double steerSpeedRef;                // この速度で舵角が約1/2
    public double assist = 1.0;                 // ABS/TCS 効き (0..1)
    public double shiftUpFrac = 0.82, shiftTime = 0.28;

    // ---- 空力/構造 ----
    public double cdA, clA;                     // 抗力面積, ダウンフォース面積(0.5*rho*ClA*v^2)
    public double crumpleYield = 0.035, cageYield = 0.07, panelYield = 0.03;
    public double structK = 1.0;                // 構造剛性スケール
    public double hullDensity = 420;            // 浮力計算用の見かけ密度

    // ---- 乗員 ----
    public double[][] seats;                    // {x, y(クッション上面), z}
    public int paint = 0xC83030, paint2 = 0xE8E8E8;

    public int stations() { return x.length; }
}
