package dev.beamcars.physics;

import java.io.*;
import java.util.Base64;
import java.util.zip.*;

/**
 * ノード&ビーム ソフトボディ車両シミュレーション (Minecraft非依存)。
 * 1ティック(0.05s)を substeps 個の固定ステップ(既定 40 → 800Hz)で積分する (セミ陰的オイラー)。
 */
public final class VehiclePhysics {
    public static final double TICK = 0.05;
    public static final double G = 9.81;
    private static final double KSTOP = 4.0e5, CSTOP = 2500;
    private static final double K_CONTACT = 5.0e5, MU_BODY = 0.5, PROJ_PEN = 0.10, V_MAX = 95;
    // タイヤ
    private static final double KP = 0.14, AP = 0.20, SLIDE = 0.85, VMIN = 1.0;

    public final VehicleDef def;
    public final VehicleBuilder.Built B;
    public final int n, m;
    public final double[] px, py, pz, vx, vy, vz, fx, fy, fz;
    private final double[] mass, invMass, radius, dragK, vol;
    private final byte[] kind;
    private final int[] ba, bb;
    private final double[] bk, bc, rest, rest0, byield, bbrk, stopLo, stopHi;
    private final byte[] btype;
    private final boolean[] surf;
    public final boolean[] broken;
    private final double[] projPen, projNx, projNy, projNz;
    private final double[] cNodeDump = new double[3];

    // ---- 車輪 ----
    public final double[] wOmega = new double[4], wSpin = new double[4];
    public final double[] wheelFn = new double[4], wheelSlip = new double[4];
    public final boolean[] wheelContact = new boolean[4];
    private final double[] tDrive = new double[4], brakeCmd = new double[4];
    private final double[] strutLen = new double[4], sux = new double[4], suy = new double[4], suz = new double[4];
    public double steer;

    // ---- ドライブトレイン ----
    public double rpm, throttleEff, brakeEff;
    public int gear = 1;            // -1:R 0:N 1..:D
    private double shiftTimer, sinceShift = 10;
    public boolean braking, handbrakeOn;

    // ---- 状態 ----
    public double fwdX, fwdY, fwdZ, upX, upY, upZ, rgtX, rgtY, rgtZ;
    public double cgX, cgY, cgZ, cgVX, cgVY, cgVZ;
    public double speedFwd;         // 前進方向速度 m/s
    public boolean asleep;
    private int restTicks, tickCount;
    public int substeps = 40;
    public final BoxSet boxes = new BoxSet();
    public double impactAccel;      // このティックでの最大CG加速度 (m/s^2)
    public double scrape;           // 擦り(火花)強度
    public double scrapeX, scrapeY, scrapeZ;
    public boolean invalid;
    private double lastCgvx, lastCgvy, lastCgvz;
    private double wX, wY, wZ, wYaw;      // 初期姿勢 (リセット用)
    public int waterNodes;

    // 接触検索用ワーク
    private final double[] gPen = new double[6], gNx = new double[6], gNy = new double[6], gNz = new double[6];
    private final float[] gGrip = new float[6];

    public VehiclePhysics(VehicleDef def, double ox, double oy, double oz, double yawRad) {
        this.def = def;
        this.B = VehicleBuilder.get(def);
        n = B.n; m = B.m;
        px = new double[n]; py = new double[n]; pz = new double[n];
        vx = new double[n]; vy = new double[n]; vz = new double[n];
        fx = new double[n]; fy = new double[n]; fz = new double[n];
        mass = B.mass; radius = B.radius; dragK = B.dragK; vol = B.vol; kind = B.kind;
        invMass = new double[n];
        for (int i = 0; i < n; i++) invMass[i] = 1.0 / mass[i];
        ba = B.a; bb = B.b; bk = B.k; bc = B.c; rest = B.rest.clone(); rest0 = B.rest0; byield = B.yield; bbrk = B.brk;
        stopLo = B.stopLo; stopHi = B.stopHi; btype = B.type; surf = B.surf;
        broken = new boolean[m];
        projPen = new double[n]; projNx = new double[n]; projNy = new double[n]; projNz = new double[n];
        resetTo(ox, oy, oz, yawRad);
    }

    /** 初期(無傷)状態で指定位置/向きに再配置 (修理にも使う)。oy は車輪接地面の高さ。 */
    public void resetTo(double ox, double oy, double oz, double yaw) {
        wX = ox; wY = oy; wZ = oz; wYaw = yaw;
        double s = Math.sin(yaw), c = Math.cos(yaw);
        double fX = -s, fZ = c, rX = -c, rZ = -s;
        double sink = 0.014;
        for (int i = 0; i < n; i++) {
            px[i] = ox + fX * B.lx[i] + rX * B.lz[i];
            py[i] = oy + B.ly[i] - sink;
            pz[i] = oz + fZ * B.lx[i] + rZ * B.lz[i];
            vx[i] = vy[i] = vz[i] = 0;
        }
        System.arraycopy(B.rest, 0, rest, 0, m);
        java.util.Arrays.fill(broken, false);
        java.util.Arrays.fill(wOmega, 0); java.util.Arrays.fill(wSpin, 0);
        steer = 0; rpm = def.idle; gear = 1; throttleEff = 0; brakeEff = 0; shiftTimer = 0;
        asleep = false; restTicks = 0; invalid = false;
        computeFrame(); computeCg();
        lastCgvx = lastCgvy = lastCgvz = 0;
    }

    public void wake() { asleep = false; restTicks = 0; }

    public void applyImpulse(double dvx, double dvy, double dvz) {
        for (int i = 0; i < n; i++) { vx[i] += dvx; vy[i] += dvy; vz[i] += dvz; }
        wake();
    }

    // =====================================================================================
    //  1ティック
    // =====================================================================================
    public boolean step(Inputs in, CollisionWorld world) {
        tickCount++;
        boolean activeInput = in.driver && (in.forward > 0.01 || in.back > 0.01 || Math.abs(in.steer) > 0.01 || in.handbrake);
        if (asleep && !activeInput && (tickCount % 20) != 0) return false;
        impactAccel = 0; scrape = 0;

        // ワールド取得範囲
        double minX = 1e18, minY = 1e18, minZ = 1e18, maxX = -1e18, maxY = -1e18, maxZ = -1e18;
        for (int i = 0; i < n; i++) {
            if (px[i] < minX) minX = px[i]; if (px[i] > maxX) maxX = px[i];
            if (py[i] < minY) minY = py[i]; if (py[i] > maxY) maxY = py[i];
            if (pz[i] < minZ) minZ = pz[i]; if (pz[i] > maxZ) maxZ = pz[i];
        }
        double sp = Math.sqrt(cgVX * cgVX + cgVY * cgVY + cgVZ * cgVZ);
        double mg = 0.9 + sp * TICK * 1.3 + def.wheelR;
        if (!world.gather(boxes, minX - mg, minY - mg, minZ - mg, maxX + mg, maxY + mg, maxZ + mg)) {
            return false; // 未ロード領域: 凍結
        }

        updateControls(in, TICK);
        computeFrame();
        updateDrivetrain(in, TICK);

        double dt = TICK / substeps;
        for (int s = 0; s < substeps; s++) substep(dt);

        // 後処理
        computeFrame(); computeCg();
        double ax = (cgVX - lastCgvx) / TICK, ay = (cgVY - lastCgvy) / TICK, az = (cgVZ - lastCgvz) / TICK;
        impactAccel = Math.sqrt(ax * ax + ay * ay + az * az);
        lastCgvx = cgVX; lastCgvy = cgVY; lastCgvz = cgVZ;
        speedFwd = cgVX * fwdX + cgVY * fwdY + cgVZ * fwdZ;

        for (int i = 0; i < n; i++) {
            if (!Double.isFinite(px[i]) || !Double.isFinite(py[i]) || !Double.isFinite(pz[i])) { invalid = true; break; }
        }

        // スリープ判定
        double maxV = 0;
        for (int i = 0; i < n; i++) { double v2 = vx[i] * vx[i] + vy[i] * vy[i] + vz[i] * vz[i]; if (v2 > maxV) maxV = v2; }
        double wmax = 0; for (int w = 0; w < 4; w++) wmax = Math.max(wmax, Math.abs(wOmega[w]));
        if (!activeInput && maxV < 0.0016 && wmax < 0.6) {
            if (++restTicks >= 30) {
                asleep = true;
                for (int i = 0; i < n; i++) { vx[i] = vy[i] = vz[i] = 0; }
                java.util.Arrays.fill(wOmega, 0);
                cgVX = cgVY = cgVZ = 0; speedFwd = 0;
            }
        } else { restTicks = 0; asleep = false; }
        return true;
    }

    // =====================================================================================
    //  操作系 (ティック単位)
    // =====================================================================================
    private void updateControls(Inputs in, double dt) {
        double vF = cgVX * fwdX + cgVY * fwdY + cgVZ * fwdZ;
        double sa = Math.abs(vF);
        double r = sa / def.steerSpeedRef;
        double maxS = def.maxSteer / (1 + r * r);
        double target = Math.max(-1, Math.min(1, in.steer)) * maxS;
        double rate = (Math.abs(target) > Math.abs(steer) || target * steer < 0 ? 2.4 : 4.0) * (1.0 + 1.0 / (1 + sa * 0.3));
        steer = approach(steer, target, rate * dt);

        double thr = 0, brk = 0;
        handbrakeOn = in.handbrake;
        if (!in.driver) {
            handbrakeOn = true;
        } else {
            boolean wf = in.forward > 0.05, wb = in.back > 0.05;
            if (gear == 0) gear = 1;
            if (gear > 0) {
                if (wb && !wf) {
                    if (vF > 1.2) brk = in.back;
                    else { gear = -1; thr = in.back; shiftTimer = 0.25; }
                } else { thr = in.forward; if (wb) brk = in.back; }
            } else {
                if (wf && !wb) {
                    if (vF < -1.2) brk = in.forward;
                    else { gear = 1; thr = in.forward; shiftTimer = 0.25; }
                } else { thr = in.back; if (wf) brk = in.forward; }
            }
            if (thr < 0.01 && brk < 0.01 && Math.abs(vF) < 0.6 && !in.handbrake) brk = 0.35;
        }
        throttleEff = approach(throttleEff, thr, (thr > throttleEff ? 3.5 : 8.0) * dt);
        brakeEff = approach(brakeEff, brk, (brk > brakeEff ? 7.0 : 10.0) * dt);
        braking = brakeEff > 0.05;
    }

    private void updateDrivetrain(Inputs in, double dt) {
        shiftTimer = Math.max(0, shiftTimer - dt);
        sinceShift += dt;
        // 駆動輪の平均角速度
        int[] drv; 
        double fs = def.frontShare;
        double wAvg = 0; double wsum = 0;
        if (fs > 0.001) { wAvg += (wOmega[0] + wOmega[1]) * 0.5 * fs; wsum += fs; }
        if (fs < 0.999) { wAvg += (wOmega[2] + wOmega[3]) * 0.5 * (1 - fs); wsum += (1 - fs); }
        wAvg /= wsum;
        double G;
        if (gear > 0) G = def.ratios[gear - 1] * def.finalDrive; else if (gear < 0) G = def.reverseRatio * def.finalDrive; else G = 0;
        double rpmWheel = Math.abs(wAvg) * G * 60 / (2 * Math.PI);

        if (gear > 0 && shiftTimer <= 0 && in.driver) {
            double up = def.redline * (0.52 + (def.shiftUpFrac - 0.52) * throttleEff);
            double down = def.idle + (def.redline - def.idle) * (throttleEff > 0.85 ? 0.30 : 0.17);
            if (gear < def.ratios.length && rpmWheel > up && sinceShift > 0.7) {
                double after = rpmWheel * def.ratios[gear] / def.ratios[gear - 1];
                if (after > def.idle + 0.12 * (def.redline - def.idle) || throttleEff > 0.6) { gear++; shiftTimer = def.shiftTime; sinceShift = 0; }
            } else if (gear > 1 && rpmWheel < down && sinceShift > 0.5) {
                gear--; shiftTimer = def.shiftTime * 0.7; sinceShift = 0;
            }
            if (gear > 0) G = def.ratios[gear - 1] * def.finalDrive;
            rpmWheel = Math.abs(wAvg) * G * 60 / (2 * Math.PI);
        }

        double rpmEng = Math.max(def.idle, rpmWheel);
        if (gear != 0 && rpmWheel < def.launchRpm) rpmEng = Math.max(rpmEng, def.idle + (def.launchRpm - def.idle) * (0.35 + 0.65 * throttleEff) * (throttleEff > 0.02 ? 1 : 0.0));
        double a = 1 - Math.exp(-dt / 0.06);
        rpm += (rpmEng - rpm) * a;

        double engage = clamp((rpmWheel - def.idle) / (def.launchRpm - def.idle), 0, 1);
        double torqueWheelsTotal = 0;
        if (gear != 0 && in.driver) {
            double eng = interp(def.rpmPts, def.torquePts, rpmEng) * throttleEff;
            double lim = clamp((def.redline - rpmEng) / (0.03 * def.redline), 0, 1);
            eng *= lim;
            double wE = rpmEng * 2 * Math.PI / 60;
            double eb = (def.engineBrake0 + def.engineBrakeK * wE) * (1 - throttleEff) * engage;
            double cut = shiftTimer > 0 ? 0.0 : 1.0;
            double sgn = gear < 0 ? -1 : 1;
            double wheelDir = Math.signum(wAvg);
            double driveT = sgn * eng * G * def.driveEff * cut;
            double ebT = -wheelDir * eb * G * (shiftTimer > 0 ? 0.3 : 1.0);
            torqueWheelsTotal = driveT + ebT;
        }
        double tf = torqueWheelsTotal * fs, tr = torqueWheelsTotal * (1 - fs);
        // 差動 (オープン + LSD)
        double lockF = clamp(def.lsd * (wOmega[1] - wOmega[0]), -def.lsdMax, def.lsdMax);
        double lockR = clamp(def.lsd * (wOmega[3] - wOmega[2]), -def.lsdMax, def.lsdMax);
        tDrive[0] = tf * 0.5 + lockF; tDrive[1] = tf * 0.5 - lockF;
        tDrive[2] = tr * 0.5 + lockR; tDrive[3] = tr * 0.5 - lockR;

        // ブレーキ
        double bf = brakeEff * def.brakeF, br = brakeEff * def.brakeR;
        brakeCmd[0] = brakeCmd[1] = bf;
        brakeCmd[2] = brakeCmd[3] = br + (handbrakeOn ? def.brakeR * 4 : 0);
    }

    // =====================================================================================
    //  サブステップ
    // =====================================================================================
    private void substep(double dt) {
        for (int i = 0; i < n; i++) { fx[i] = 0; fy[i] = -G * mass[i]; fz[i] = 0; projPen[i] = 0; }
        computeFrame();
        applyBeams();
        applyArb();
        applyWheels(dt);
        applyBodyContacts();
        applyAeroWater(dt);
        integrate(dt);
    }

    private void computeFrame() {
        int a = B.center[def.frameFront], b = B.center[def.frameRear];
        double x = px[a] - px[b], y = py[a] - py[b], z = pz[a] - pz[b];
        double l = Math.sqrt(x * x + y * y + z * z); if (l < 1e-9) l = 1e-9;
        fwdX = x / l; fwdY = y / l; fwdZ = z / l;
        int rl = B.ring[def.frameMid][2], rr = B.ring[def.frameMid][5];
        double rx = px[rr] - px[rl], ry = py[rr] - py[rl], rz = pz[rr] - pz[rl];
        // up = right × fwd
        double ux = ry * fwdZ - rz * fwdY, uy = rz * fwdX - rx * fwdZ, uz = rx * fwdY - ry * fwdX;
        double ul = Math.sqrt(ux * ux + uy * uy + uz * uz); if (ul < 1e-9) ul = 1e-9;
        upX = ux / ul; upY = uy / ul; upZ = uz / ul;
        // right = fwd × up
        rgtX = fwdY * upZ - fwdZ * upY; rgtY = fwdZ * upX - fwdX * upZ; rgtZ = fwdX * upY - fwdY * upX;
    }

    private void computeCg() {
        double sx = 0, sy = 0, sz = 0, svx = 0, svy = 0, svz = 0, mt = 0;
        for (int i = 0; i < n; i++) {
            double mi = mass[i]; mt += mi;
            sx += px[i] * mi; sy += py[i] * mi; sz += pz[i] * mi;
            svx += vx[i] * mi; svy += vy[i] * mi; svz += vz[i] * mi;
        }
        cgX = sx / mt; cgY = sy / mt; cgZ = sz / mt; cgVX = svx / mt; cgVY = svy / mt; cgVZ = svz / mt;
    }

    private void applyBeams() {
        for (int b = 0; b < m; b++) {
            if (broken[b]) continue;
            int i = ba[b], j = bb[b];
            double dx = px[j] - px[i], dy = py[j] - py[i], dz = pz[j] - pz[i];
            double L = Math.sqrt(dx * dx + dy * dy + dz * dz);
            if (L < 1e-7) continue;
            double inv = 1.0 / L; double nx = dx * inv, ny = dy * inv, nz = dz * inv;
            double rv = (vx[j] - vx[i]) * nx + (vy[j] - vy[i]) * ny + (vz[j] - vz[i]) * nz;
            double f;
            byte t = btype[b];
            if (t == VehicleBuilder.BT_NORMAL) {
                double r0 = rest0[b];
                double lim = byield[b] * r0;
                double dl = L - rest[b];
                if (dl > lim) {
                    rest[b] += (dl - lim) * 0.5;
                    if (L - r0 > bbrk[b] * r0) { broken[b] = true; continue; }
                    dl = L - rest[b];
                } else if (dl < -lim) {
                    rest[b] += (dl + lim) * 0.5;
                    double mn = r0 * 0.30;
                    if (rest[b] < mn) rest[b] = mn;
                    dl = L - rest[b];
                }
                f = bk[b] * dl + bc[b] * rv;
            } else if (t == VehicleBuilder.BT_STRUT) {
                f = bk[b] * (L - rest[b]) + bc[b] * rv;
                if (L < stopLo[b]) f += -KSTOP * (stopLo[b] - L) + CSTOP * Math.min(rv, 0);
                else if (L > stopHi[b]) f += KSTOP * (L - stopHi[b]) + CSTOP * Math.max(rv, 0);
                for (int w = 0; w < 4; w++) if (B.strut[w] == b) { strutLen[w] = L; sux[w] = -nx; suy[w] = -ny; suz[w] = -nz; }
            } else {
                f = bk[b] * (L - rest[b]) + bc[b] * rv;
            }
            double fxn = f * nx, fyn = f * ny, fzn = f * nz;
            fx[i] += fxn; fy[i] += fyn; fz[i] += fzn;
            fx[j] -= fxn; fy[j] -= fyn; fz[j] -= fzn;
        }
    }

    /** ストラットは hub=ba, top=bb。u(hub→top) = -n(a→b) ではなく n=hub→top: sux は hub→top 単位ベクトルの符号を後で調整 */
    private void applyArb() {
        if (def.arbK <= 0) return;
        for (int ax = 0; ax < 2; ax++) {
            int l = ax * 2, r = l + 1;
            double cl = rest0[B.strut[l]] - strutLen[l];
            double cr = rest0[B.strut[r]] - strutLen[r];
            double F = def.arbK * (cl - cr);
            applyStrutExtra(l, F);
            applyStrutExtra(r, -F);
        }
    }

    private void applyStrutExtra(int w, double F) {
        int hub = B.hub[w], top = B.strutTop[w];
        // sux* は -(hub→top) として保存されている → u(hub→top) = -sux
        double ux = -sux[w], uy = -suy[w], uz = -suz[w];
        fx[top] += F * ux; fy[top] += F * uy; fz[top] += F * uz;
        fx[hub] -= F * ux; fy[hub] -= F * uy; fz[hub] -= F * uz;
    }

    // ---- 接触検索: 球(x,y,z,r) vs BoxSet。優勢軸ごとに最深接触を保持 ----
    private int findContacts(double x, double y, double z, double r) {
        java.util.Arrays.fill(gPen, 0);
        final BoxSet bx = boxes;
        int found = 0;
        for (int b = 0; b < bx.count; b++) {
            double x1 = bx.x1[b], x2 = bx.x2[b];
            if (x < x1 - r || x > x2 + r) continue;
            double y1 = bx.y1[b], y2 = bx.y2[b];
            if (y < y1 - r || y > y2 + r) continue;
            double z1 = bx.z1[b], z2 = bx.z2[b];
            if (z < z1 - r || z > z2 + r) continue;
            double cx = x < x1 ? x1 : (x > x2 ? x2 : x);
            double cy = y < y1 ? y1 : (y > y2 ? y2 : y);
            double cz = z < z1 ? z1 : (z > z2 ? z2 : z);
            double dx = x - cx, dy = y - cy, dz = z - cz;
            double d2 = dx * dx + dy * dy + dz * dz;
            if (d2 >= r * r) continue;
            double pen, nx, ny, nz;
            if (d2 > 1e-14) {
                double d = Math.sqrt(d2); pen = r - d; nx = dx / d; ny = dy / d; nz = dz / d;
            } else {
                double m0 = x - x1, m1 = x2 - x, m2 = y - y1, m3 = y2 - y, m4 = z - z1, m5 = z2 - z;
                double mn = m0; int k = 0;
                if (m1 < mn) { mn = m1; k = 1; } if (m2 < mn) { mn = m2; k = 2; } if (m3 < mn) { mn = m3; k = 3; }
                if (m4 < mn) { mn = m4; k = 4; } if (m5 < mn) { mn = m5; k = 5; }
                pen = r + mn; nx = ny = nz = 0;
                switch (k) { case 0 -> nx = -1; case 1 -> nx = 1; case 2 -> ny = -1; case 3 -> ny = 1; case 4 -> nz = -1; default -> nz = 1; }
            }
            double ax = Math.abs(nx), ay = Math.abs(ny), az = Math.abs(nz);
            int g;
            if (ay >= ax && ay >= az) g = ny > 0 ? 2 : 3; else if (ax >= az) g = nx > 0 ? 0 : 1; else g = nz > 0 ? 4 : 5;
            if (pen > gPen[g]) { gPen[g] = pen; gNx[g] = nx; gNy[g] = ny; gNz[g] = nz; gGrip[g] = bx.grip[b]; found++; }
        }
        return found;
    }

    private void applyWheels(double dt) {
        final double R = def.wheelR;
        final double I = def.wheelInertia;
        final double mEffBase = def.wheelMass + 12;
        for (int w = 0; w < 4; w++) {
            int h = B.hub[w];
            double x = px[h], y = py[h], z = pz[h];
            double hvx = vx[h], hvy = vy[h], hvz = vz[h];
            int nc = findContacts(x, y, z, R);
            int ground = -1; double bestNy = 0.35; double FnG = 0;
            double sumFn = 0;
            if (nc > 0) {
                for (int g = 0; g < 6; g++) {
                    if (gPen[g] <= 0) continue;
                    double vn = hvx * gNx[g] + hvy * gNy[g] + hvz * gNz[g];
                    double Fn = def.tireK * gPen[g] - def.tireC * vn;
                    if (Fn < 0) Fn = 0;
                    fx[h] += Fn * gNx[g]; fy[h] += Fn * gNy[g]; fz[h] += Fn * gNz[g];
                    sumFn += Fn;
                    if (gNy[g] > bestNy) { bestNy = gNy[g]; ground = g; FnG = Fn; }
                }
            }
            wheelContact[w] = ground >= 0;
            wheelFn[w] = ground >= 0 ? FnG : 0;
            double Tdrive = tDrive[w];
            double Tbrake = brakeCmd[w];

            if (ground < 0 || FnG < 1.0) {
                // 空転
                wOmega[w] += Tdrive / I * dt;
                double dwB = Tbrake * dt / I;
                wOmega[w] = Math.abs(wOmega[w]) <= dwB ? 0 : wOmega[w] - Math.signum(wOmega[w]) * dwB;
                wSpin[w] += wOmega[w] * dt;
                wheelSlip[w] = 0;
                continue;
            }

            double nx = gNx[ground], ny = gNy[ground], nz = gNz[ground];
            double sA = 0, cA = 1;
            if (w < 2) { sA = Math.sin(steer); cA = Math.cos(steer); }
            double wfx = fwdX * cA + rgtX * sA, wfy = fwdY * cA + rgtY * sA, wfz = fwdZ * cA + rgtZ * sA;
            double dn = wfx * nx + wfy * ny + wfz * nz;
            wfx -= nx * dn; wfy -= ny * dn; wfz -= nz * dn;
            double wl = Math.sqrt(wfx * wfx + wfy * wfy + wfz * wfz); if (wl < 1e-9) wl = 1e-9;
            wfx /= wl; wfy /= wl; wfz /= wl;
            double lx = wfy * nz - wfz * ny, ly = wfz * nx - wfx * nz, lz = wfx * ny - wfy * nx;

            double vl = hvx * wfx + hvy * wfy + hvz * wfz;
            double vt = hvx * lx + hvy * ly + hvz * lz;
            double u = wOmega[w] * R;
            double den = Math.max(Math.abs(vl), VMIN);
            double kappa = clamp((u - vl) / den, -3, 3);
            double alpha = vt / den;

            // ABS / TCS
            double abs = 1, tcs = 1;
            if (def.assist > 0) {
                if (Tbrake > 0 && !handbrakeOn && kappa < -0.16) abs = 1 - def.assist * clamp((-kappa - 0.16) / 0.10, 0, 1);
                if (Tdrive * Math.signum(vl == 0 ? 1 : 1) != 0 && kappa > 0.22 && Math.abs(Tdrive) > 0) tcs = 1 - def.assist * 0.9 * clamp((kappa - 0.22) / 0.15, 0, 1);
            }

            double sx = kappa / KP, sy = alpha / AP;
            double s = Math.hypot(sx, sy);
            double f, fp;
            if (s < 1e-6) { f = 0; fp = Math.PI / 2; }
            else if (s < 1) { f = Math.sin(Math.PI / 2 * s); fp = Math.PI / 2 * Math.cos(Math.PI / 2 * s); }
            else { double e = Math.exp(-1.6 * (s - 1)); f = SLIDE + (1 - SLIDE) * e; fp = -(1 - SLIDE) * 1.6 * e; }
            double mu = def.mu * gGrip[ground];
            double Ft = mu * FnG * f;
            double cxn = s > 1e-6 ? sx / s : 1, cyn = s > 1e-6 ? sy / s : 0;
            double Fx0 = Ft * cxn;
            double Fy0 = -Ft * cyn;
            double fOverS = s > 1e-6 ? f / s : Math.PI / 2;
            double slopeK = mu * FnG * (Math.max(fp, 0.12) * cxn * cxn + fOverS * (1 - cxn * cxn)) / KP;
            double dFdw = slopeK * R / den;

            double Tw = Tdrive * tcs;
            double dw = (Tw - R * Fx0) / (I / dt + R * dFdw);
            double Fx = Fx0 + dFdw * dw;
            wOmega[w] += dw;
            double Trr = def.rollRes * FnG * R;
            double dwB = (Tbrake * abs + Trr) * dt / I;
            wOmega[w] = Math.abs(wOmega[w]) <= dwB ? 0 : wOmega[w] - Math.signum(wOmega[w]) * dwB;
            wSpin[w] += wOmega[w] * dt;

            double capL = mEffBase * Math.abs(vt) / dt;
            if (Math.abs(Fy0) > capL) Fy0 = Math.signum(Fy0) * capL;
            double capX = mEffBase * Math.abs(vl) / dt;
            if (Fx * vl < 0 && Math.abs(Fx) > capX) Fx = Math.signum(Fx) * capX;

            fx[h] += Fx * wfx + Fy0 * lx; fy[h] += Fx * wfy + Fy0 * ly; fz[h] += Fx * wfz + Fy0 * lz;
            wheelSlip[w] = s;
        }
    }

    private void applyBodyContacts() {
        final int n = this.n;
        for (int i = 0; i < n; i++) {
            if (kind[i] != VehicleBuilder.KIND_HULL) continue;
            contact(i, -1, px[i], py[i], pz[i], vx[i], vy[i], vz[i], radius[i], true);
        }
        for (int b = 0; b < m; b++) {
            if (!surf[b] || broken[b]) continue;
            int i = ba[b], j = bb[b];
            double mx = 0.5 * (px[i] + px[j]), my = 0.5 * (py[i] + py[j]), mz = 0.5 * (pz[i] + pz[j]);
            contact(i, j, mx, my, mz, 0.5 * (vx[i] + vx[j]), 0.5 * (vy[i] + vy[j]), 0.5 * (vz[i] + vz[j]), 0.05, false);
        }
    }

    private void contact(int ia, int ib, double x, double y, double z, double cvx, double cvy, double cvz, double r, boolean proj) {
        if (findContacts(x, y, z, r) == 0) return;
        double mm = ib < 0 ? mass[ia] : 0.5 * (mass[ia] + mass[ib]);
        double cc = 0.8 * Math.sqrt(K_CONTACT * mm);
        for (int g = 0; g < 6; g++) {
            double pen = gPen[g];
            if (pen <= 0) continue;
            double nx = gNx[g], ny = gNy[g], nz = gNz[g];
            double vn = cvx * nx + cvy * ny + cvz * nz;
            double Fn = K_CONTACT * pen - cc * Math.min(vn, 0);
            if (Fn < 0) Fn = 0;
            double tx = cvx - vn * nx, ty = cvy - vn * ny, tz = cvz - vn * nz;
            double tl = Math.sqrt(tx * tx + ty * ty + tz * tz);
            double fr = MU_BODY * gGrip[g] * Fn / (tl + 0.05);
            double Fx = Fn * nx - fr * tx, Fy = Fn * ny - fr * ty, Fz = Fn * nz - fr * tz;
            if (ib < 0) { fx[ia] += Fx; fy[ia] += Fy; fz[ia] += Fz; }
            else { fx[ia] += 0.5 * Fx; fy[ia] += 0.5 * Fy; fz[ia] += 0.5 * Fz; fx[ib] += 0.5 * Fx; fy[ib] += 0.5 * Fy; fz[ib] += 0.5 * Fz; }
            if (tl > 3.0 && Fn > 2000) {
                double sc = Fn * tl * 1e-5;
                if (sc > scrape) { scrape = sc; scrapeX = x; scrapeY = y; scrapeZ = z; }
            }
            if (proj && pen > projPen[ia] && pen > PROJ_PEN) { projPen[ia] = pen; projNx[ia] = nx; projNy[ia] = ny; projNz[ia] = nz; }
        }
    }

    private void applyAeroWater(double dt) {
        double v2 = cgVX * cgVX + cgVY * cgVY + cgVZ * cgVZ;
        double down = def.clA > 0 ? 0.5 * 1.2 * def.clA * Math.sqrt(v2) * Math.sqrt(v2) / (def.stations() * VehicleBuilder.RING) : 0;
        final BoxSet bx = boxes;
        int wn = 0;
        for (int i = 0; i < n; i++) {
            if (dragK[i] > 0) {
                double sp = Math.sqrt(vx[i] * vx[i] + vy[i] * vy[i] + vz[i] * vz[i]);
                double k = dragK[i] * sp;
                fx[i] -= k * vx[i]; fy[i] -= k * vy[i] - 0; fz[i] -= k * vz[i];
                fy[i] -= down;
            }
            if (bx.waterCount > 0 && vol[i] > 0) {
                double sub = 0;
                for (int q = 0; q < bx.waterCount; q++) {
                    if (px[i] < bx.wx1[q] || px[i] > bx.wx2[q] || pz[i] < bx.wz1[q] || pz[i] > bx.wz2[q]) continue;
                    if (py[i] < bx.wy2[q] && py[i] > bx.wy1[q] - 0.5) { sub = clamp((bx.wy2[q] - py[i]) / 0.3 + 0.5, 0, 1); break; }
                }
                if (sub > 0) {
                    wn++;
                    fy[i] += 1000.0 * G * vol[i] * sub;
                    double sp = Math.sqrt(vx[i] * vx[i] + vy[i] * vy[i] + vz[i] * vz[i]);
                    double k = 8.0 * sub * sp + 20 * sub;
                    fx[i] -= k * vx[i]; fy[i] -= k * vy[i]; fz[i] -= k * vz[i];
                }
            }
        }
        waterNodes = wn;
    }

    private void integrate(double dt) {
        for (int i = 0; i < n; i++) {
            double im = invMass[i];
            vx[i] += fx[i] * im * dt; vy[i] += fy[i] * im * dt; vz[i] += fz[i] * im * dt;
            double v2 = vx[i] * vx[i] + vy[i] * vy[i] + vz[i] * vz[i];
            if (v2 > V_MAX * V_MAX) { double s = V_MAX / Math.sqrt(v2); vx[i] *= s; vy[i] *= s; vz[i] *= s; }
            px[i] += vx[i] * dt; py[i] += vy[i] * dt; pz[i] += vz[i] * dt;
            double pp = projPen[i];
            if (pp > PROJ_PEN) {
                double push = pp - PROJ_PEN;
                px[i] += projNx[i] * push; py[i] += projNy[i] * push; pz[i] += projNz[i] * push;
                double vn = vx[i] * projNx[i] + vy[i] * projNy[i] + vz[i] * projNz[i];
                if (vn < 0) { vx[i] -= vn * projNx[i]; vy[i] -= vn * projNy[i]; vz[i] -= vn * projNz[i]; }
            }
        }
    }

    // =====================================================================================
    //  ユーティリティ
    // =====================================================================================
    public double yawRad() { return Math.atan2(-fwdX, fwdZ); }
    public double speedKmh() { return Math.abs(speedFwd) * 3.6; }

    public int brokenCount() { int c = 0; for (boolean b : broken) if (b) c++; return c; }

    /** 変形量の目安 (0..1): 塑性変形した梁の割合 */
    public double damageRatio() {
        int c = 0, t = 0;
        for (int b = 0; b < m; b++) {
            if (btype[b] != VehicleBuilder.BT_NORMAL) continue;
            t++;
            if (broken[b] || Math.abs(rest[b] - rest0[b]) > 0.02 * rest0[b]) c++;
        }
        return t == 0 ? 0 : (double) c / t;
    }

    /** 座席のワールド座標 (クッション上面) */
    public void seatWorld(int idx, double[] out) {
        double[] s = def.seats[Math.min(idx, def.seats.length - 1)];
        // フレーム原点: 乗員セル中央付近。ローカル(x,y,z)を車体フレームで回す
        double ox = 0, oy = 0, oz = 0;
        // 原点 = frameRear/frameFront 中心ノードの中点を、設計時のローカルx原点へ補正
        int a = B.center[def.frameFront], b = B.center[def.frameRear];
        double mx = 0.5 * (px[a] + px[b]), my = 0.5 * (py[a] + py[b]), mz = 0.5 * (pz[a] + pz[b]);
        double lxm = 0.5 * (def.x[def.frameFront] + def.x[def.frameRear]);
        double lym = 0.5 * (0.5 * (def.floorY[def.frameFront] + def.roofY[def.frameFront]) + 0.5 * (def.floorY[def.frameRear] + def.roofY[def.frameRear]));
        double dx = s[0] - lxm, dy = s[1] - lym, dz = s[2];
        out[0] = mx + fwdX * dx + upX * dy + rgtX * dz;
        out[1] = my + fwdY * dx + upY * dy + rgtY * dz;
        out[2] = mz + fwdZ * dx + upZ * dy + rgtZ * dz;
    }

    private static double approach(double v, double t, double d) { return v < t ? Math.min(t, v + d) : Math.max(t, v - d); }
    private static double clamp(double v, double lo, double hi) { return v < lo ? lo : (v > hi ? hi : v); }
    private static double interp(double[] xs, double[] ys, double x) {
        if (x <= xs[0]) return ys[0];
        for (int i = 1; i < xs.length; i++) if (x <= xs[i]) { double t = (x - xs[i - 1]) / (xs[i] - xs[i - 1]); return ys[i - 1] + t * (ys[i] - ys[i - 1]); }
        return ys[ys.length - 1];
    }

    // =====================================================================================
    //  保存 / 復元 (変形状態を含む)
    // =====================================================================================
    public String serialize() {
        try {
            ByteArrayOutputStream bo = new ByteArrayOutputStream();
            try (DataOutputStream o = new DataOutputStream(new DeflaterOutputStream(bo))) {
                o.writeByte(1); o.writeInt(n); o.writeInt(m);
                for (int i = 0; i < n; i++) { o.writeDouble(px[i]); o.writeDouble(py[i]); o.writeDouble(pz[i]); }
                for (int b = 0; b < m; b++) { o.writeFloat((float) rest[b]); o.writeBoolean(broken[b]); }
                o.writeFloat((float) steer);
            }
            return Base64.getEncoder().encodeToString(bo.toByteArray());
        } catch (IOException e) { return ""; }
    }

    public boolean deserialize(String s) {
        if (s == null || s.isEmpty()) return false;
        try (DataInputStream in = new DataInputStream(new InflaterInputStream(new ByteArrayInputStream(Base64.getDecoder().decode(s))))) {
            if (in.readByte() != 1) return false;
            if (in.readInt() != n || in.readInt() != m) return false;
            for (int i = 0; i < n; i++) { px[i] = in.readDouble(); py[i] = in.readDouble(); pz[i] = in.readDouble(); vx[i] = vy[i] = vz[i] = 0; }
            for (int b = 0; b < m; b++) { rest[b] = in.readFloat(); broken[b] = in.readBoolean(); }
            steer = in.readFloat();
            computeFrame(); computeCg();
            return true;
        } catch (Exception e) { return false; }
    }
}
