package dev.beamcars.physics;

/** 1ティック分の衝突ボックス集合(ワールド座標, AABB)。マイクラ依存なし。 */
public final class BoxSet {
    public double[] x1 = new double[512], y1 = new double[512], z1 = new double[512];
    public double[] x2 = new double[512], y2 = new double[512], z2 = new double[512];
    public float[] grip = new float[512];
    public boolean[] topFree = new boolean[512];
    public int count;

    public double[] wx1 = new double[64], wy1 = new double[64], wz1 = new double[64];
    public double[] wx2 = new double[64], wy2 = new double[64], wz2 = new double[64];
    public int waterCount;

    public void clear() { count = 0; waterCount = 0; }

    public void add(double ax, double ay, double az, double bx, double by, double bz, float g) { add(ax, ay, az, bx, by, bz, g, false); }

    /** topFree: このブロックの真上が空いている(= 段差として乗り越え可能) */
    public void add(double ax, double ay, double az, double bx, double by, double bz, float g, boolean free) {
        if (count == x1.length) grow();
        topFree[count] = free;
        x1[count] = ax; y1[count] = ay; z1[count] = az;
        x2[count] = bx; y2[count] = by; z2[count] = bz;
        grip[count] = g;
        count++;
    }

    public void addWater(double ax, double ay, double az, double bx, double by, double bz) {
        if (waterCount == wx1.length) {
            int n = wx1.length * 2;
            wx1 = java.util.Arrays.copyOf(wx1, n); wy1 = java.util.Arrays.copyOf(wy1, n); wz1 = java.util.Arrays.copyOf(wz1, n);
            wx2 = java.util.Arrays.copyOf(wx2, n); wy2 = java.util.Arrays.copyOf(wy2, n); wz2 = java.util.Arrays.copyOf(wz2, n);
        }
        wx1[waterCount] = ax; wy1[waterCount] = ay; wz1[waterCount] = az;
        wx2[waterCount] = bx; wy2[waterCount] = by; wz2[waterCount] = bz;
        waterCount++;
    }

    private void grow() {
        int n = x1.length * 2;
        x1 = java.util.Arrays.copyOf(x1, n); y1 = java.util.Arrays.copyOf(y1, n); z1 = java.util.Arrays.copyOf(z1, n);
        x2 = java.util.Arrays.copyOf(x2, n); y2 = java.util.Arrays.copyOf(y2, n); z2 = java.util.Arrays.copyOf(z2, n);
        grip = java.util.Arrays.copyOf(grip, n); topFree = java.util.Arrays.copyOf(topFree, n);
    }
}
