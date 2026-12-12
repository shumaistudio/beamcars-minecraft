package dev.beamcars.physics;

/** ドライバー入力 (前進/後退は別々に受け取り、AT制御側で解釈する)。 */
public final class Inputs {
    public double forward;   // 0..1 (W)
    public double back;      // 0..1 (S)
    public double steer;     // -1(左) .. +1(右)
    public boolean handbrake;
    public boolean driver;   // 運転手がいるか
    public void set(double f, double b, double s, boolean hb, boolean d) {
        forward = f; back = b; steer = s; handbrake = hb; driver = d;
    }
}
