package dev.beamcars.client;

/** メッシュ頂点の出力先 (レンダラ側でVertexConsumerへ橋渡しする) */
public interface MeshSink {
    void vertex(float x, float y, float z, float nx, float ny, float nz, int argb, int light);

    default void quad(float ax, float ay, float az, float bx, float by, float bz, float cx, float cy, float cz,
                      float dx, float dy, float dz, float nx, float ny, float nz, int argb, int light) {
        vertex(ax, ay, az, nx, ny, nz, argb, light);
        vertex(bx, by, bz, nx, ny, nz, argb, light);
        vertex(cx, cy, cz, nx, ny, nz, argb, light);
        vertex(dx, dy, dz, nx, ny, nz, argb, light);
    }
}
