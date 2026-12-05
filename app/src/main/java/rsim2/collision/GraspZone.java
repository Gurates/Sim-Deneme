package rsim2.collision;

import org.joml.Matrix4d;
import org.joml.Matrix4f;
import org.joml.Vector3d;
import org.joml.Vector3f;
import rsim2.graphics.Mesh;
import rsim2.scene.Joint;
import rsim2.scene.JointType;
import rsim2.scene.SceneNode;

import java.util.*;

public final class GraspZone {
    private static final int SWEEP_SAMPLES = 24;
    private static final float MARGIN_FRACTION = 0.05f;
    /** Surfaces closer than this fraction of the smaller part's size count as touching. */
    private static final double TOUCH_FRACTION = 0.002;
    /** Halvings used to find the jaw angle of first contact between two frames. */
    private static final int CONTACT_STEPS = 10;
    private static final Runnable NO_CHECK = () -> {};

    /**
     * Triangles of a node in its own frame (9 coordinates each) and their search tree, built once and rebuilt only
     * when the node's geometry changes. Moving the node never rebuilds it.
     */
    private record LocalSurface(Object source, double[] triangles, SurfaceProximity.Surface surface) {
        int count() { return triangles.length / 9; }
    }
    private static final Map<SceneNode, LocalSurface> LOCAL_SURFACES = Collections.synchronizedMap(new WeakHashMap<>());

    private record Sample(AABB local, Matrix4f toTool, float angle, Joint jaw) {}

    private final SceneNode tool;
    private final List<Joint> jaws;
    private final List<Sample> samples = new ArrayList<>();
    private final Map<Joint, Float> closedAngles = new IdentityHashMap<>();

    private GraspZone(SceneNode tool, List<Joint> jaws) {
        this.tool = tool;
        this.jaws = List.copyOf(jaws);
    }

    public SceneNode getTool() { return tool; }

    public List<Joint> getJaws() { return jaws; }

    public float closedAngle(Joint jaw) {
        Float angle = closedAngles.get(jaw);
        return angle == null ? jaw.getMinLimit() : angle;
    }

    public float openAngle(Joint jaw) {
        return closedAngle(jaw) == jaw.getMinLimit() ? jaw.getMaxLimit() : jaw.getMinLimit();
    }

    public static List<GraspZone> find(SceneNode root, List<Joint> joints) {
        if (root == null || joints == null) return List.of();
        Map<SceneNode, List<Joint>> jawsByTool = new LinkedHashMap<>();
        for (Joint joint : joints) {
            if (isJaw(joint, joints)) jawsByTool.computeIfAbsent(joint.getChildNode().getParent(), k -> new ArrayList<>()).add(joint);
        }
        List<GraspZone> zones = new ArrayList<>();
        jawsByTool.forEach((tool, jaws) -> {
            GraspZone zone = new GraspZone(tool, jaws);
            zone.sweep();
            if (!zone.samples.isEmpty()) zones.add(zone);
        });
        for (GraspZone zone : zones) prepareInBackground(geometryNodes(zone.tool, null));
        return zones;
    }

    private static final Set<SceneNode> PREPARING = Collections.synchronizedSet(Collections.newSetFromMap(new WeakHashMap<>()));
    private static final java.util.concurrent.ExecutorService PREPARER = java.util.concurrent.Executors.newSingleThreadExecutor(r -> {
        Thread thread = new Thread(r, "grasp-surface-preparer");
        thread.setDaemon(true);
        thread.setPriority(Thread.MIN_PRIORITY);
        return thread;
    });

    /**
     * Builds the gripper's triangle trees off the render thread, so the first grip does not stall a frame while
     * a detailed jaw mesh is indexed. A part still being prepared is built on demand if it is needed first.
     */
    private static void prepareInBackground(List<SceneNode> parts) {
        for (SceneNode part : parts) {
            if (isPrepared(part) || !PREPARING.add(part)) continue;
            PREPARER.execute(() -> {
                try {
                    localSurface(part);
                } catch (RuntimeException ignored) {
                    // Built again, and reported, on demand.
                } finally {
                    PREPARING.remove(part);
                }
            });
        }
    }

    private static boolean isPrepared(SceneNode node) {
        LocalSurface cached = LOCAL_SURFACES.get(node);
        return cached != null && Objects.equals(cached.source, geometrySource(node));
    }

    private static Object geometrySource(SceneNode node) {
        return node.getMeshes().isEmpty() ? node.getCollisionShape() : List.copyOf(node.getMeshes());
    }

    private static boolean isJaw(Joint joint, List<Joint> joints) {
        if (joint == null || joint.getType() == JointType.FIXED) return false;
        SceneNode jaw = joint.getChildNode();
        if (jaw == null || !jaw.isRobotPart()) return false;
        SceneNode tool = jaw.getParent();
        if (tool == null || tool.getParent() == null || !tool.isRobotPart() || !hasGeometry(tool)) return false;
        if (joint.getMaxLimit() - joint.getMinLimit() < 1e-3f) return false;
        boolean toolMovedByArm = false;
        for (Joint other : joints) {
            if (other == joint || other.getType() == JointType.FIXED || other.getChildNode() == null) continue;
            if (isAncestor(jaw, other.getChildNode())) return false; // not terminal: a joint below the jaw
            if (isAncestor(other.getChildNode(), tool)) toolMovedByArm = true;
        }
        return toolMovedByArm;
    }

    private void sweep() {
        Matrix4f toolInverse = tool.getWorldTransform().invert();
        Vector3f toolCenter = localBounds(tool) == null ? new Vector3f() : localBounds(tool).getCenter();
        for (Joint jaw : jaws) {
            float saved = jaw.getCurrentAngleRadians();
            float nearestLimitDistance = Float.POSITIVE_INFINITY;
            try {
                for (int s = 0; s <= SWEEP_SAMPLES; s++) {
                    float angle = jaw.getMinLimit() + (jaw.getMaxLimit() - jaw.getMinLimit()) * s / SWEEP_SAMPLES;
                    jaw.setAngle(angle);
                    Vector3f jawCenter = new Vector3f();
                    int pieces = 0;
                    for (SceneNode node : subtree(jaw.getChildNode())) {
                        AABB local = node.isRobotPart() ? localBounds(node) : null;
                        if (local == null) continue;
                        Matrix4f toTool = new Matrix4f(toolInverse).mul(node.getWorldTransform());
                        samples.add(new Sample(enlarge(local), toTool, angle, jaw));
                        jawCenter.add(toTool.transformPosition(local.getCenter()));
                        pieces++;
                    }
                    if (pieces > 0 && (s == 0 || s == SWEEP_SAMPLES)) {
                        float distance = jawCenter.div(pieces).distance(toolCenter);
                        if (distance < nearestLimitDistance) {
                            nearestLimitDistance = distance;
                            closedAngles.put(jaw, angle);
                        }
                    }
                }
            } finally {
                jaw.setAngle(saved);
            }
        }
    }

    public List<OBB> worldBoxes() {
        Matrix4f toolWorld = tool.getWorldTransform();
        List<OBB> boxes = new ArrayList<>(samples.size());
        for (Sample sample : samples) {
            OBB box = new OBB();
            box.fromAABBAndTransform(sample.local, new Matrix4f(toolWorld).mul(sample.toTool));
            boxes.add(box);
        }
        return boxes;
    }

    public boolean contains(SceneNode object) {
        return contains(worldBoxes(), object);
    }

    static boolean contains(List<OBB> zoneBoxes, SceneNode object) {
        for (SceneNode node : subtree(object)) {
            AABB local = localBounds(node);
            if (local == null) continue;
            OBB box = new OBB();
            box.fromAABBAndTransform(local, node.getWorldTransform());
            for (OBB zone : zoneBoxes) if (zone.intersects(box)) return true;
        }
        return false;
    }

    /**
     * True when a moving jaw's real surface, at its current angle, touches or overlaps {@code object}. Boxes only
     * pre-filter; the decision uses the triangles, so a curved jaw does not grip with the empty space it encloses.
     */
    public boolean jawTouches(Joint jaw, SceneNode object) {
        return touchPoint(geometryNodes(jaw.getChildNode(), null), object) != null;
    }

    /**
     * True when {@code jaw} touches {@code object} and another part of this gripper (another jaw, a fixed jaw or
     * the palm) touches it from the opposite side: the object is squeezed, not just brushed by one jaw.
     */
    public boolean squeezes(Joint jaw, SceneNode object) {
        Vector3d jawPoint = touchPoint(geometryNodes(jaw.getChildNode(), null), object);
        if (jawPoint == null) return false;
        Vector3d center = worldCenter(object);
        if (center == null) return false;
        Vector3d toJaw = jawPoint.sub(center, new Vector3d());
        for (SceneNode other : geometryNodes(tool, jaw.getChildNode())) {
            Vector3d otherPoint = touchPoint(List.of(other), object);
            if (otherPoint != null && toJaw.dot(otherPoint.sub(center, new Vector3d())) < 0) return true;
        }
        return false;
    }

    /** Robot nodes with geometry under {@code from}, skipping the subtree of {@code except}. */
    private static List<SceneNode> geometryNodes(SceneNode from, SceneNode except) {
        List<SceneNode> nodes = new ArrayList<>();
        for (SceneNode node : subtree(from)) {
            if (node.isRobotPart() && !isAncestor(except, node) && localBounds(node) != null) nodes.add(node);
        }
        return nodes;
    }

    /** A point on {@code object} where it touches one of {@code robotParts}, or null when nothing touches. */
    private static Vector3d touchPoint(List<SceneNode> robotParts, SceneNode object) {
        List<SceneNode> objectParts = new ArrayList<>();
        List<OBB> objectBoxes = new ArrayList<>();
        for (SceneNode node : subtree(object)) {
            AABB local = localBounds(node);
            if (local == null) continue;
            objectParts.add(node);
            objectBoxes.add(worldBox(node, local));
        }
        for (SceneNode part : robotParts) {
            OBB partBox = worldBox(part, localBounds(part));
            for (int j = 0; j < objectParts.size(); j++) {
                if (!partBox.intersects(objectBoxes.get(j))) continue;
                Vector3d point = touch(part, objectParts.get(j));
                if (point == null) continue;
                return point.isFinite() ? point : new Vector3d(partBox.getCenter());
            }
        }
        return null;
    }

    /**
     * World point on {@code objectPart} where it touches {@code robotPart}, or null. The pair is measured in the
     * frame of the part with more triangles, whose cached tree is reused; only the smaller one is moved into it.
     * Contact and overlap survive any affine change of frame, so the result matches a world-space test.
     * Returns a non-finite point when there are no triangles to refine with (the caller trusts the boxes).
     */
    private static Vector3d touch(SceneNode robotPart, SceneNode objectPart) {
        LocalSurface robot = localSurface(robotPart), object = localSurface(objectPart);
        if (robot.surface == null || object.surface == null) return new Vector3d(Double.NaN);
        Matrix4d robotWorld = new Matrix4d(robotPart.getWorldTransform());
        Matrix4d objectWorld = new Matrix4d(objectPart.getWorldTransform());
        boolean moveObject = object.count() <= robot.count();
        Matrix4d frame = moveObject ? robotWorld : objectWorld;
        Matrix4d toFrame = new Matrix4d(frame).invert().mul(moveObject ? objectWorld : robotWorld);
        if (!toFrame.isFinite()) return new Vector3d(Double.NaN);
        SurfaceProximity.Surface moved = surface(moveObject ? object.triangles : robot.triangles, toFrame);
        if (moved == null) return new Vector3d(Double.NaN);
        SurfaceProximity.Surface robotSurface = moveObject ? robot.surface : moved;
        SurfaceProximity.Surface objectSurface = moveObject ? moved : object.surface;
        double tolerance = TOUCH_FRACTION * Math.min(robotSurface.size(), objectSurface.size());
        SurfaceProximity.Measurement m = SurfaceProximity.measure(robotSurface, objectSurface, tolerance, NO_CHECK);
        boolean touching = !"separated".equals(m.state()) || m.surfaceDistance() <= tolerance;
        return touching ? frame.transformPosition(new Vector3d(m.objectPoint())) : null;
    }

    private static Vector3d worldCenter(SceneNode object) {
        AABB all = new AABB();
        all.reset();
        for (SceneNode node : subtree(object)) {
            AABB local = localBounds(node);
            if (local == null) continue;
            AABB world = new AABB();
            local.transform(node.getWorldTransform(), world);
            all.union(world);
        }
        return all.isValid() ? new Vector3d(all.getCenter()) : null;
    }

    /**
     * The jaw angle between {@code from} (last frame) and {@code to} (this frame) at which the jaw first touches
     * {@code object}, so a grip stops on the surface instead of wherever the frame step happened to land.
     * Returns {@code from} when the jaw already touched there. The jaw is left at its current angle.
     */
    public float contactAngle(Joint jaw, SceneNode object, float from, float to) {
        float saved = jaw.getCurrentAngleRadians();
        try {
            jaw.setAngle(from);
            if (jawTouches(jaw, object)) return from;
            float free = from, touching = to;
            for (int i = 0; i < CONTACT_STEPS; i++) {
                float middle = (free + touching) * 0.5f;
                jaw.setAngle(middle);
                if (jawTouches(jaw, object)) touching = middle; else free = middle;
            }
            return touching;
        } finally {
            jaw.setAngle(saved);
        }
    }

    private static OBB worldBox(SceneNode node, AABB local) {
        OBB box = new OBB();
        box.fromAABBAndTransform(local, node.getWorldTransform());
        return box;
    }

    private static SurfaceProximity.Surface surface(double[] t, Matrix4d transform) {
        if (t.length == 0) return null;
        List<SurfaceProximity.Triangle> faces = new ArrayList<>(t.length / 9);
        for (int i = 0; i < t.length; i += 9) {
            faces.add(new SurfaceProximity.Triangle(i / 9,
                    transform.transformPosition(new Vector3d(t[i], t[i + 1], t[i + 2])),
                    transform.transformPosition(new Vector3d(t[i + 3], t[i + 4], t[i + 5])),
                    transform.transformPosition(new Vector3d(t[i + 6], t[i + 7], t[i + 8]))));
        }
        try {
            return new SurfaceProximity.Surface(faces, NO_CHECK);
        } catch (IllegalArgumentException degenerate) {
            return null;
        }
    }

    /** The visible mesh when the node has one (what the user sees touch), else its collision shape. */
    private static LocalSurface localSurface(SceneNode node) {
        Object source = geometrySource(node);
        LocalSurface cached = LOCAL_SURFACES.get(node);
        if (cached != null && Objects.equals(cached.source, source)) return cached;
        List<Double> out = new ArrayList<>();
        if (!node.getMeshes().isEmpty()) {
            for (Mesh mesh : node.getMeshes()) meshTriangles(mesh, out);
        } else if (node.getCollisionShape() != null) {
            shapeTriangles(node.getCollisionShape(), new Matrix4d(), out);
        }
        double[] triangles = new double[out.size()];
        for (int i = 0; i < triangles.length; i++) triangles[i] = out.get(i);
        LocalSurface built = new LocalSurface(source, triangles, surface(triangles, new Matrix4d()));
        LOCAL_SURFACES.put(node, built);
        return built;
    }

    private static void meshTriangles(Mesh mesh, List<Double> out) {
        float[] v = mesh == null ? null : mesh.getVertices();
        if (v == null) return;
        int[] indices = mesh.getIndices();
        boolean indexed = indices != null && indices.length > 0;
        int corners = indexed ? indices.length : v.length / 3;
        for (int k = 0; k + 2 < corners; k += 3) {
            int i0 = indexed ? indices[k] : k, i1 = indexed ? indices[k + 1] : k + 1, i2 = indexed ? indices[k + 2] : k + 2;
            if (Math.min(i0, Math.min(i1, i2)) < 0 || 3 * Math.max(i0, Math.max(i1, i2)) + 2 >= v.length) continue;
            for (int i : new int[]{i0, i1, i2}) { out.add((double) v[3 * i]); out.add((double) v[3 * i + 1]); out.add((double) v[3 * i + 2]); }
        }
    }

    private static final int[][] BOX_QUADS = {{0,4,6,2},{1,3,7,5},{0,1,5,4},{2,6,7,3},{0,2,3,1},{4,5,7,6}};

    private static void shapeTriangles(CollisionShape shape, Matrix4d transform, List<Double> out) {
        if (shape instanceof CompoundShape compound) {
            for (CompoundShape.Entry child : compound.getChildren())
                shapeTriangles(child.getShape(), new Matrix4d(transform).mul(new Matrix4d(child.getLocalTransform())), out);
            return;
        }
        if (shape instanceof ConvexMeshShape convex && convex.getVertices().size() >= 4) {
            List<Vector3d> points = new ArrayList<>();
            for (Vector3f p : convex.getVertices()) points.add(transform.transformPosition(new Vector3d(p)));
            try {
                for (SurfaceProximity.Triangle t : SurfaceProximity.convexHull(points, NO_CHECK))
                    for (Vector3d p : List.of(t.a(), t.b(), t.c())) { out.add(p.x); out.add(p.y); out.add(p.z); }
                return;
            } catch (IllegalArgumentException flat) {
                // fall through to the bounding box
            }
        }
        AABB local = shape.getLocalAABB();
        if (local == null || !local.isValid()) return;
        Vector3f lo = local.getMin(), hi = local.getMax();
        Vector3d[] corner = new Vector3d[8];
        for (int i = 0; i < 8; i++) corner[i] = transform.transformPosition(new Vector3d(
                (i & 1) == 0 ? lo.x : hi.x, (i & 2) == 0 ? lo.y : hi.y, (i & 4) == 0 ? lo.z : hi.z));
        for (int[] q : BOX_QUADS) {
            for (int[] tri : new int[][]{{q[0], q[1], q[2]}, {q[0], q[2], q[3]}})
                for (int c : tri) { out.add(corner[c].x); out.add(corner[c].y); out.add(corner[c].z); }
        }
    }

    public boolean isGripperPart(SceneNode node) {
        return node != null && node.isRobotPart() && isAncestor(tool, node);
    }

    public static boolean gripIgnores(List<GraspZone> zones, SceneNode a, SceneNode b) {
        SceneNode objectA = a.getEnvironmentObject(), objectB = b.getEnvironmentObject();
        if ((objectA == null) == (objectB == null)) return false;
        SceneNode robot = objectA == null ? a : b;
        SceneNode object = objectA == null ? objectB : objectA;
        for (GraspZone zone : zones) {
            if (!zone.isGripperPart(robot)) continue;
            for (SceneNode n = object.getParent(); n != null; n = n.getParent()) {
                if (n.isRobotPart()) { if (zone.isGripperPart(n)) return true; break; }
            }
            if (zone.contains(object)) return true;
        }
        return false;
    }

    public Vector3f graspPointToolLocal() {
        AABB closedHalf = new AABB();
        closedHalf.reset();
        for (Sample sample : samples) {
            Joint jaw = sample.jaw;
            float closed = closedAngle(jaw), open = openAngle(jaw);
            if (Math.abs(sample.angle - closed) > Math.abs(open - closed) * 0.5f) continue;
            AABB inTool = new AABB();
            sample.local.transform(sample.toTool, inTool);
            closedHalf.union(inTool);
        }
        return closedHalf.isValid() ? closedHalf.getCenter() : new Vector3f();
    }

    private static AABB enlarge(AABB local) {
        Vector3f margin = local.getExtents().mul(MARGIN_FRACTION);
        return new AABB(new Vector3f(local.getMin()).sub(margin), new Vector3f(local.getMax()).add(margin));
    }

    static AABB localBounds(SceneNode node) {
        AABB local = node.getCollisionShape() != null ? node.getCollisionShape().getLocalAABB()
                : node.getMeshes().isEmpty() ? null : new AABB(node.getCombinedBoundingBoxMin(), node.getCombinedBoundingBoxMax());
        return local != null && local.isValid() ? local : null;
    }

    private static boolean hasGeometry(SceneNode node) {
        for (SceneNode n : subtree(node)) if (n.isRobotPart() && localBounds(n) != null) return true;
        return false;
    }

    private static List<SceneNode> subtree(SceneNode node) {
        List<SceneNode> result = new ArrayList<>();
        Deque<SceneNode> stack = new ArrayDeque<>();
        stack.push(node);
        while (!stack.isEmpty()) {
            SceneNode current = stack.pop();
            result.add(current);
            for (SceneNode child : current.getChildren()) stack.push(child);
        }
        return result;
    }

    private static boolean isAncestor(SceneNode ancestor, SceneNode node) {
        for (SceneNode n = node; n != null; n = n.getParent()) if (n == ancestor) return true;
        return false;
    }
}
