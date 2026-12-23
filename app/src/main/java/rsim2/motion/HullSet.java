package rsim2.motion;

import org.joml.Matrix4f;
import org.joml.Vector3f;
import rsim2.collision.*;
import rsim2.graphics.Mesh;
import rsim2.scene.SceneNode;

import java.util.*;

final class HullSet {
    private static final int DIRECTIONS = 220;
    private static final Map<SceneNode, Cached> CACHE = Collections.synchronizedMap(new WeakHashMap<>());

    private record Cached(Object source, List<ConvexMeshShape> shapes) {}

    record Hull(ConvexMeshShape shape, Vector3f center, float radius) {
        static Hull of(ConvexMeshShape shape) {
            Vector3f center = shape.getLocalAABB().getCenter();
            float radius = 0;
            for (Vector3f v : shape.getVertices()) radius = Math.max(radius, v.distance(center));
            return new Hull(shape, center, radius);
        }
    }

    final List<Hull> hulls = new ArrayList<>();

    static HullSet ofNodes(Collection<SceneNode> nodes, Matrix4f worldToFrame) {
        HullSet set = new HullSet();
        for (SceneNode node : nodes) {
            Matrix4f transform = new Matrix4f(worldToFrame).mul(node.getWorldTransform());
            for (ConvexMeshShape shape : shapes(node)) set.add(shape.getVertices(), transform);
        }
        return set;
    }

    static HullSet ofPoints(List<Vector3f> points) {
        HullSet set = new HullSet();
        set.add(points, new Matrix4f());
        return set;
    }

    private void add(List<Vector3f> points, Matrix4f transform) {
        if (points.isEmpty()) return;
        List<Vector3f> moved = new ArrayList<>(points.size());
        for (Vector3f point : points) moved.add(transform.transformPosition(new Vector3f(point)));
        hulls.add(Hull.of(shape(moved)));
    }

    boolean isEmpty() { return hulls.isEmpty(); }

    float max(Vector3f direction) {
        float most = Float.NEGATIVE_INFINITY;
        for (Hull hull : hulls) for (Vector3f v : hull.shape.getVertices()) most = Math.max(most, v.dot(direction));
        return most;
    }

    float min(Vector3f direction) { return -max(new Vector3f(direction).negate()); }

    boolean intersects(Matrix4f pose, HullSet other, Matrix4f otherPose) {
        for (Hull a : hulls) for (Hull b : other.hulls) if (intersects(a, pose, b, otherPose)) return true;
        return false;
    }

    static boolean intersects(Hull a, Matrix4f ta, Hull b, Matrix4f tb) {
        Vector3f ca = ta.transformPosition(new Vector3f(a.center)), cb = tb.transformPosition(new Vector3f(b.center));
        float reach = a.radius + b.radius;
        if (ca.distanceSquared(cb) > reach * reach) return false;
        Matrix4f normalize = new Matrix4f().scaling(100f / Math.max(Math.max(a.radius, b.radius), 1e-6f)).translate(-ca.x, -ca.y, -ca.z);
        return CollisionMath.intersectGJKConservative(a.shape, new Matrix4f(normalize).mul(ta), b.shape, new Matrix4f(normalize).mul(tb));
    }

    static List<SceneNode> subtree(SceneNode from, SceneNode except) {
        List<SceneNode> result = new ArrayList<>();
        Deque<SceneNode> stack = new ArrayDeque<>(List.of(from));
        while (!stack.isEmpty()) {
            SceneNode node = stack.pop();
            if (node == except) continue;
            result.add(node);
            for (SceneNode child : node.getChildren()) stack.push(child);
        }
        return result;
    }

    // Same convex pieces as PhysicsWorld builds: one per collision shape part, otherwise one around all meshes of a node.
    static List<ConvexMeshShape> shapes(SceneNode node) {
        CollisionShape shape = node.getCollisionShape();
        Object source = shape != null ? shape : List.copyOf(node.getMeshes());
        Cached cached = CACHE.get(node);
        if (cached != null && cached.source.equals(source)) return cached.shapes;
        List<ConvexMeshShape> result = new ArrayList<>();
        if (shape != null) collect(shape, new Matrix4f(), result);
        else {
            List<Vector3f> points = new ArrayList<>();
            for (Mesh mesh : node.getMeshes()) {
                float[] v = mesh.getVertices();
                if (v != null) for (int i = 0; i + 2 < v.length; i += 3) points.add(new Vector3f(v[i], v[i + 1], v[i + 2]));
            }
            if (!points.isEmpty()) result.add(shape(extremes(points)));
        }
        CACHE.put(node, new Cached(source, result));
        return result;
    }

    private static void collect(CollisionShape shape, Matrix4f transform, List<ConvexMeshShape> out) {
        if (shape instanceof CompoundShape compound) {
            for (var entry : compound.getChildren()) collect(entry.getShape(), new Matrix4f(transform).mul(entry.getLocalTransform()), out);
            return;
        }
        List<Vector3f> points = new ArrayList<>();
        if (shape instanceof BoxShape box) {
            Vector3f lo = box.getLocalAABB().getMin(), hi = box.getLocalAABB().getMax();
            for (int i = 0; i < 8; i++) points.add(new Vector3f((i & 1) == 0 ? lo.x : hi.x, (i & 2) == 0 ? lo.y : hi.y, (i & 4) == 0 ? lo.z : hi.z));
        } else if (shape instanceof ConvexMeshShape mesh) {
            points.addAll(extremes(mesh.getVertices()));
        } else for (Vector3f direction : directions()) {
            Vector3f point = new Vector3f();
            shape.getSupportPoint(direction, new Matrix4f(), point);
            points.add(point);
        }
        for (Vector3f point : points) transform.transformPosition(point);
        if (!points.isEmpty()) out.add(shape(points));
    }

    private static ConvexMeshShape shape(List<Vector3f> points) {
        float[] values = new float[3 * points.size()];
        for (int i = 0; i < points.size(); i++) {
            Vector3f p = points.get(i);
            values[3 * i] = p.x;
            values[3 * i + 1] = p.y;
            values[3 * i + 2] = p.z;
        }
        return new ConvexMeshShape(values);
    }

    private static List<Vector3f> extremes(List<Vector3f> points) {
        Set<Vector3f> unique = new LinkedHashSet<>(points);
        if (unique.size() <= 64) return new ArrayList<>(unique);
        Set<Vector3f> kept = new LinkedHashSet<>();
        for (Vector3f direction : directions()) {
            Vector3f best = null;
            float most = Float.NEGATIVE_INFINITY;
            for (Vector3f point : unique) {
                float along = point.dot(direction);
                if (along > most) { most = along; best = point; }
            }
            kept.add(best);
        }
        return new ArrayList<>(kept);
    }

    private static List<Vector3f> directions() {
        List<Vector3f> result = new ArrayList<>();
        for (int x = -1; x <= 1; x++) for (int y = -1; y <= 1; y++) for (int z = -1; z <= 1; z++)
            if (x != 0 || y != 0 || z != 0) result.add(new Vector3f(x, y, z).normalize());
        for (int i = 0; i < DIRECTIONS; i++) {
            double y = 1 - (i + .5) * 2 / DIRECTIONS, r = Math.sqrt(1 - y * y), t = Math.PI * (3 - Math.sqrt(5)) * i;
            result.add(new Vector3f((float) (Math.cos(t) * r), (float) y, (float) (Math.sin(t) * r)));
        }
        return result;
    }
}
