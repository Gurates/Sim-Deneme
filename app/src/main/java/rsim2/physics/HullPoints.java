package rsim2.physics;

import org.joml.Matrix4f;
import org.joml.Vector3f;
import rsim2.collision.CollisionShape;
import rsim2.graphics.Mesh;
import rsim2.scene.SceneNode;

import java.util.ArrayList;
import java.util.List;

final class HullPoints {
    private static final List<Vector3f> DIRECTIONS = directions();

    private HullPoints() {}

    static float[] of(SceneNode node, Matrix4f toBody) {
        CollisionShape shape = node.getCollisionShape();
        if (shape != null) return sampleShape(shape, toBody);
        if (node.getMeshes().isEmpty()) return null;
        int total = 0;
        for (Mesh m : node.getMeshes()) if (m != null && m.getVertices() != null) total += m.getVertices().length;
        if (total < 12) return boundsBox(node, toBody);
        float[] out = new float[total];
        int o = 0;
        Vector3f p = new Vector3f();
        for (Mesh m : node.getMeshes()) {
            if (m == null || m.getVertices() == null) continue;
            float[] v = m.getVertices();
            for (int i = 0; i + 2 < v.length; i += 3) {
                toBody.transformPosition(p.set(v[i], v[i + 1], v[i + 2]));
                out[o++] = p.x;
                out[o++] = p.y;
                out[o++] = p.z;
            }
        }
        return out;
    }

    static float[] boundsBox(SceneNode node, Matrix4f toBody) {
        Vector3f lo = node.getCollisionShape() != null ? node.getCollisionShape().getLocalAABB().getMin() : node.getCombinedBoundingBoxMin();
        Vector3f hi = node.getCollisionShape() != null ? node.getCollisionShape().getLocalAABB().getMax() : node.getCombinedBoundingBoxMax();
        float pad = 1e-3f * Math.max(1e-3f, new Vector3f(hi).sub(lo).length());
        float[] out = new float[24];
        Vector3f p = new Vector3f();
        for (int i = 0; i < 8; i++) {
            p.set((i & 1) == 0 ? lo.x - pad : hi.x + pad, (i & 2) == 0 ? lo.y - pad : hi.y + pad, (i & 4) == 0 ? lo.z - pad : hi.z + pad);
            toBody.transformPosition(p);
            out[i * 3] = p.x;
            out[i * 3 + 1] = p.y;
            out[i * 3 + 2] = p.z;
        }
        return out;
    }

    static float[] ofShape(CollisionShape shape) {
        if (shape instanceof rsim2.collision.ConvexMeshShape mesh && mesh.getVertices().size() >= 4) {
            List<Vector3f> v = mesh.getVertices();
            float[] out = new float[v.size() * 3];
            for (int i = 0; i < v.size(); i++) {
                out[i * 3] = v.get(i).x;
                out[i * 3 + 1] = v.get(i).y;
                out[i * 3 + 2] = v.get(i).z;
            }
            return out;
        }
        return sampleShape(shape, new Matrix4f());
    }

    private static float[] sampleShape(CollisionShape shape, Matrix4f toBody) {
        float[] out = new float[DIRECTIONS.size() * 3];
        Vector3f p = new Vector3f();
        Matrix4f identity = new Matrix4f();
        for (int i = 0; i < DIRECTIONS.size(); i++) {
            shape.getSupportPoint(DIRECTIONS.get(i), identity, p);
            toBody.transformPosition(p);
            out[i * 3] = p.x;
            out[i * 3 + 1] = p.y;
            out[i * 3 + 2] = p.z;
        }
        return out;
    }

    private static List<Vector3f> directions() {
        List<Vector3f> dirs = new ArrayList<>();
        for (int x = -1; x <= 1; x++)
            for (int y = -1; y <= 1; y++)
                for (int z = -1; z <= 1; z++)
                    if (x != 0 || y != 0 || z != 0) dirs.add(new Vector3f(x, y, z).normalize());

        int n = 64;
        double golden = Math.PI * (3 - Math.sqrt(5));
        for (int i = 0; i < n; i++) {
            double y = 1 - (i + 0.5) * 2.0 / n;
            double r = Math.sqrt(1 - y * y);
            double t = golden * i;
            dirs.add(new Vector3f((float) (Math.cos(t) * r), (float) y, (float) (Math.sin(t) * r)));
        }
        return dirs;
    }
}
