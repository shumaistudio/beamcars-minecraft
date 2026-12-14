import dev.beamcars.physics.*;
import java.util.*;
public class VVTest {
    static void run(String name, VehicleDef da, double xa, double va, VehicleDef db, double xb, double vb, double yawB) {
        Tests2.StepWorld w = new Tests2.StepWorld(); Inputs in = new Inputs(); in.set(0, 0, 0, false, true);
        VehiclePhysics A = new VehiclePhysics(da, xa, 0, 0, -Math.PI / 2), Bv = new VehiclePhysics(db, xb, 0, 0, yawB);
        for (int t = 0; t < 30; t++) { A.step(in, w); Bv.step(in, w); }
        for (int i = 0; i < A.n; i++) A.vx[i] = va; for (int i = 0; i < Bv.n; i++) Bv.vx[i] = vb;
        for (int q = 0; q < 4; q++) { A.wOmega[q] = va / da.wheelR; Bv.wOmega[q] = Math.abs(vb) / db.wheelR; } A.gear = 6; Bv.gear = 6;
        double pBefore = totalP(A, da) + totalP(Bv, db); double maxV = 0, peakA = 0, peakB = 0;
        for (int t = 0; t < 80; t++) {
            in.set(0, 0, 0, false, true);
            A.beginTick(in, w); Bv.beginTick(in, w);
            double dt = VehiclePhysics.TICK / A.substeps;
            for (int s = 0; s < A.substeps; s++) { A.prepSub(s); Bv.prepSub(s); A.substepForces(dt); Bv.substepForces(dt); VehiclePhysics.collide(A, Bv); A.integrateStep(dt); Bv.integrateStep(dt); }
            A.endTick(); Bv.endTick();
            peakA = Math.max(peakA, A.impactAccel / 9.81); peakB = Math.max(peakB, Bv.impactAccel / 9.81);
            if (A.invalid || Bv.invalid) { System.out.println("INVALID"); break; }
        }
        System.out.printf("%s: after: vA=%.1f vB=%.1f m/s  peak g A=%.0f B=%.0f  dmgA=%.2f dmgB=%.2f  P before=%.0f after=%.0f (kg m/s)%n", name, A.cgVX, Bv.cgVX, peakA, peakB, A.damageRatio(), Bv.damageRatio(), pBefore, totalP(A, da) + totalP(Bv, db));
    }
    static double totalP(VehiclePhysics p, VehicleDef d) { double s = 0; for (int i = 0; i < p.n; i++) s += p.B.mass[i] * p.vx[i]; return s; }
    public static void main(String[] a) {
        run("sedan 15m/s into parked sedan", VehicleDefs.SEDAN, 0, 15, VehicleDefs.SEDAN, 14, 0, -Math.PI / 2);
        run("sedan 15 vs truck head-on(10)", VehicleDefs.SEDAN, 0, 15, VehicleDefs.TRUCK, 16, -10, Math.PI / 2);
        run("gt 25m/s into parked truck", VehicleDefs.GT, 0, 25, VehicleDefs.TRUCK, 14, 0, -Math.PI / 2);
    }
}
