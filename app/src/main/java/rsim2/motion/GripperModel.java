package rsim2.motion;

import org.joml.Matrix4f;
import org.joml.Quaternionf;
import org.joml.Vector3d;
import org.joml.Vector3f;
import rsim2.collision.ConvexMeshShape;
import rsim2.collision.GraspZone;
import rsim2.collision.SurfaceProximity;
import rsim2.graphics.Mesh;
import rsim2.scene.Joint;
import rsim2.scene.SceneNode;

import java.util.*;

/** Gripper geometry in the unscaled tool frame. Openings run from 0 (closed) to STEPS (open). */
final class GripperModel {
    static final int STEPS = 96;

    record Fit(float seat, int touch, int open, float ejectDegrees, float overlap) {}

    final SceneNode tool;
    final List<Joint> jaws;
    final Vector3f approach, closing, side;
    final float tip, sideCenter, length;
    private final GraspZone zone;
    private final HullSet fixed;
    private final List<HullSet> moving = new ArrayList<>();
    private final Matrix4f[][] jawPoses;
    private final List<Vector3f[]> fixedTriangles = new ArrayList<>();
    private final float fixedMax, jawReach;

    GripperModel(GraspZone zone) {
        this.zone = zone;
        tool = zone.getTool();
        jaws = zone.getJaws();
        Matrix4f toTool = pose().invert();
        Set<SceneNode> jawRoots = new HashSet<>();
        for (Joint jaw : jaws) jawRoots.add(jaw.getChildNode());
        List<SceneNode> fixedNodes = new ArrayList<>();
        collect(tool, jawRoots, fixedNodes);
        fixed = HullSet.ofNodes(fixedNodes, toTool);
        jawPoses = new Matrix4f[jaws.size()][STEPS + 1];
        for (int j = 0; j < jaws.size(); j++) {
            Joint jaw = jaws.get(j);
            float saved = jaw.getCurrentAngleRadians();
            SceneNode node = jaw.getChildNode();
            try {
                moving.add(HullSet.ofNodes(robotNodes(node), rigid(node.getWorldTransform()).invert()));
                for (int i = 0; i <= STEPS; i++) {
                    jaw.setAngle(angle(jaw, i));
                    jawPoses[j][i] = new Matrix4f(toTool).mul(rigid(node.getWorldTransform()));
                }
            } finally {
                jaw.setAngle(saved);
            }
        }
        Joint first = jaws.getFirst();
        Matrix4f closed = jawPoses[0][0], open = jawPoses[0][STEPS];
        side = closed.transformDirection(new Vector3f(first.getAxis())).normalize();
        Vector3f pivot = closed.getTranslation(new Vector3f()), far = null;
        float most = -1;
        for (var hull : moving.getFirst().hulls) for (Vector3f v : hull.shape().getVertices()) {
            Vector3f out = closed.transformPosition(new Vector3f(v)).sub(pivot);
            out.fma(-out.dot(side), side);
            if (out.length() > most) { most = out.length(); far = v; }
        }
        Vector3f toward = closed.transformPosition(new Vector3f(far)).sub(pivot);
        approach = snap(toward.fma(-toward.dot(side), side).normalize());
        closing = new Vector3f(side).cross(approach).normalize();
        Vector3f swing = open.transformPosition(new Vector3f(far)).sub(closed.transformPosition(new Vector3f(far)));
        if (swing.dot(closing) < 0) { closing.negate(); side.negate(); }
        float jawTip = Float.NEGATIVE_INFINITY;
        for (var hull : moving.getFirst().hulls) for (Vector3f v : hull.shape().getVertices())
            jawTip = Math.max(jawTip, closed.transformPosition(new Vector3f(v)).dot(approach));
        tip = fixed.isEmpty() || jaws.size() > 1 ? jawTip : Math.min(jawTip, fixed.max(approach));
        float widest = Float.NEGATIVE_INFINITY;
        for (Matrix4f at : jawPoses[0]) for (var hull : moving.getFirst().hulls) for (Vector3f v : hull.shape().getVertices())
            widest = Math.max(widest, at.transformPosition(new Vector3f(v)).dot(closing));
        jawReach = widest;
        Vector3f grasp = new Matrix4f(toTool).mul(tool.getWorldTransform()).transformPosition(zone.graspPointToolLocal());
        sideCenter = grasp.dot(side);
        fixedMax = jaws.size() > 1 ? grasp.dot(closing) : fixed.max(closing);
        length = Math.max(1e-4f, Math.max(most, tip));
        if (jaws.size() == 1) for (SceneNode node : fixedNodes) triangles(node, new Matrix4f(toTool).mul(node.getWorldTransform()));
    }

    GraspZone zone() { return zone; }

    float angle(Joint jaw, int opening) {
        return zone.closedAngle(jaw) + (zone.openAngle(jaw) - zone.closedAngle(jaw)) * opening / STEPS;
    }

    int opening(Joint jaw, float angle) {
        float closed = zone.closedAngle(jaw);
        return Math.clamp(Math.round(STEPS * (angle - closed) / (zone.openAngle(jaw) - closed)), 0, STEPS);
    }

    Matrix4f pose() { return rigid(tool.getWorldTransform()); }

    static Matrix4f rigid(Matrix4f world) {
        return new Matrix4f().translationRotate(world.getTranslation(new Vector3f()),
                world.getUnnormalizedRotation(new Quaternionf()).normalize());
    }

    Vector3f seatPoint(float seat, float overlap) {
        return new Vector3f(approach).mul(tip - overlap / 2).fma(seat, closing).fma(sideCenter, side);
    }

    boolean hits(HullSet object, Matrix4f objectInTool, int opening) {
        return hitsFixed(object, objectInTool) || hitsJaws(object, objectInTool, opening);
    }

    boolean hitsFixed(HullSet object, Matrix4f objectInTool) {
        return fixed.intersects(new Matrix4f(), object, objectInTool);
    }

    boolean hitsJaws(HullSet object, Matrix4f objectInTool, int opening) {
        for (int j = 0; j < moving.size(); j++)
            if (moving.get(j).intersects(jawPoses[j][opening], object, objectInTool)) return true;
        return false;
    }

    /** object is given in world axes around its centre; toWorld turns tool axes into world axes. */
    Matrix4f objectPose(HullSet object, Quaternionf toWorld, float seat, float overlap) {
        Quaternionf toTool = new Quaternionf(toWorld).conjugate();
        float near = object.min(toWorld.transform(new Vector3f(approach)));
        Vector3f center = new Vector3f(approach).mul(tip - overlap - near).fma(seat, closing).fma(sideCenter, side);
        return new Matrix4f().translationRotate(center, toTool);
    }

    Fit fit(HullSet object, Quaternionf toWorld, float overlap, float clearance) {
        float half = object.max(toWorld.transform(new Vector3f(closing)));
        if (jaws.size() > 1) {
            float seat = fixedMax;
            Matrix4f pose = objectPose(object, toWorld, seat, overlap);
            if (hitsFixed(object, pose)) return null;
            int touch = touch(object, pose);
            if (touch < 0) return null;
            return new Fit(seat, touch, Math.min(STEPS, touch + Math.max(3, STEPS / 10)), 0, overlap);
        }
        float seat = seat(object, toWorld, overlap, half);
        if (Float.isNaN(seat) || seat + half > jawReach) return null;
        int touch = touch(object, objectPose(object, toWorld, seat, overlap));
        if (touch < 0) return null;
        int open = touch(object, objectPose(object, toWorld, seat + 2 * clearance, overlap));
        if (open < 0) return null;
        float step = Math.max(.02f * length, 1e-5f);
        float less = overlap > 1.5f * step ? -step : step;
        float fixedSlope = (seat(object, toWorld, overlap + less, half) - seat) / less;
        float jawSlope = -(jawSeat(object, toWorld, overlap + less, seat, touch) - jawSeat(object, toWorld, overlap, seat, touch)) / less;
        float eject = (float) Math.toDegrees(Math.atan(fixedSlope) + Math.atan(jawSlope));
        return new Fit(seat, touch, open, Float.isFinite(eject) ? eject : 90, overlap);
    }

    private float seat(HullSet object, Quaternionf toWorld, float overlap, float half) {
        float free = fixedMax + half + .01f * length, step = Math.max(half * .5f, .02f * length);
        float stop = -fixed.max(new Vector3f(closing).negate()) - half;
        float hit = free;
        do {
            hit -= step;
            if (hit < stop) return Float.NaN;
        } while (!hitsFixed(object, objectPose(object, toWorld, hit, overlap)));
        free = hit + step;
        for (int i = 0; i < 11; i++) {
            float middle = (free + hit) / 2;
            if (hitsFixed(object, objectPose(object, toWorld, middle, overlap))) hit = middle; else free = middle;
        }
        return free;
    }

    private float jawSeat(HullSet object, Quaternionf toWorld, float overlap, float seat, int opening) {
        float low = seat - .4f * length, high = seat + .4f * length;
        for (int i = 0; i < 13; i++) {
            float middle = (low + high) / 2;
            if (hitsJaws(object, objectPose(object, toWorld, middle, overlap), opening)) high = middle; else low = middle;
        }
        return low;
    }

    private int touch(HullSet object, Matrix4f pose) {
        if (hitsJaws(object, pose, STEPS)) return -1;
        int free = STEPS;
        while (free > 0) {
            int next = Math.max(0, free - 4);
            if (!hitsJaws(object, pose, next)) { free = next; continue; }
            while (!hitsJaws(object, pose, free - 1)) free--;
            break;
        }
        return free;
    }

    /** Seat at which the visible surface of the fixed finger, not its convex hull, touches a convex object. */
    float surfaceSeat(HullSet object, Quaternionf toWorld, float overlap, float hullSeat) {
        Matrix4f base = objectPose(object, toWorld, 0, overlap);
        Vector3f lo = new Vector3f(Float.POSITIVE_INFINITY), hi = new Vector3f(Float.NEGATIVE_INFINITY);
        for (var hull : object.hulls) for (Vector3f v : hull.shape().getVertices()) {
            Vector3f p = inAxes(base.transformPosition(new Vector3f(v)));
            lo.min(p);
            hi.max(p);
        }
        record Face(HullSet shape, float min, float max) {}
        List<Face> near = new ArrayList<>();
        for (Vector3f[] t : fixedTriangles) {
            Vector3f a = inAxes(new Vector3f(t[0])), b = inAxes(new Vector3f(t[1])), c = inAxes(new Vector3f(t[2]));
            Vector3f min = new Vector3f(a).min(b).min(c), max = new Vector3f(a).max(b).max(c);
            if (min.x <= hi.x && max.x >= lo.x && min.z <= hi.z && max.z >= lo.z)
                near.add(new Face(HullSet.ofPoints(List.of(t)), min.y, max.y));
        }
        java.util.function.Predicate<Float> touches = seat -> {
            Matrix4f pose = new Matrix4f().translation(new Vector3f(closing).mul(seat)).mul(base);
            for (Face face : near) if (face.max >= lo.y + seat && face.min <= hi.y + seat
                    && face.shape.intersects(new Matrix4f(), object, pose)) return true;
            return false;
        };
        float free = hullSeat + .01f * length, hit = free, stop = hullSeat - .5f * length;
        do {
            hit -= .01f * length;
            if (hit < stop) return hullSeat;
        } while (!touches.test(hit));
        free = hit + .01f * length;
        for (int i = 0; i < 10; i++) {
            float middle = (free + hit) / 2;
            if (touches.test(middle)) hit = middle; else free = middle;
        }
        return hit;
    }

    private Vector3f inAxes(Vector3f v) { return new Vector3f(v.dot(approach), v.dot(closing), v.dot(side)); }

    private Vector3f snap(Vector3f direction) {
        Vector3f best = null;
        for (int axis = 0; axis < 3; axis++) for (int sign = -1; sign <= 1; sign += 2) {
            Vector3f candidate = new Vector3f().setComponent(axis, sign);
            if (Math.abs(candidate.dot(side)) < .02f && candidate.dot(direction) > .87f
                    && (best == null || candidate.dot(direction) > best.dot(direction))) best = candidate;
        }
        return best == null ? direction : best.fma(-best.dot(side), side).normalize();
    }

    private static void collect(SceneNode node, Set<SceneNode> except, List<SceneNode> out) {
        if (except.contains(node) || !node.isRobotPart()) return;
        out.add(node);
        for (SceneNode child : node.getChildren()) collect(child, except, out);
    }

    private static List<SceneNode> robotNodes(SceneNode from) {
        List<SceneNode> nodes = new ArrayList<>();
        collect(from, Set.of(), nodes);
        return nodes;
    }

    private void triangles(SceneNode node, Matrix4f toTool) {
        if (node.getMeshes().isEmpty()) {
            for (ConvexMeshShape shape : HullSet.shapes(node)) hullTriangles(shape, toTool);
            return;
        }
        for (Mesh mesh : node.getMeshes()) {
            float[] v = mesh.getVertices();
            int[] index = mesh.getIndices();
            if (v == null) continue;
            boolean indexed = index != null && index.length > 0;
            int corners = indexed ? index.length : v.length / 3;
            for (int k = 0; k + 2 < corners; k += 3) {
                Vector3f[] t = new Vector3f[3];
                for (int i = 0; i < 3; i++) {
                    int at = 3 * (indexed ? index[k + i] : k + i);
                    t[i] = toTool.transformPosition(new Vector3f(v[at], v[at + 1], v[at + 2]));
                }
                fixedTriangles.add(t);
            }
        }
    }

    private void hullTriangles(ConvexMeshShape shape, Matrix4f toTool) {
        List<Vector3d> points = new ArrayList<>();
        for (Vector3f v : shape.getVertices()) points.add(new Vector3d(v));
        try {
            for (var face : SurfaceProximity.convexHull(points, () -> {}))
                fixedTriangles.add(new Vector3f[]{toTool.transformPosition(new Vector3f(face.a())),
                        toTool.transformPosition(new Vector3f(face.b())), toTool.transformPosition(new Vector3f(face.c()))});
        } catch (IllegalArgumentException flat) {
        }
    }
}
