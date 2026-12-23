package rsim2.mcp;

import com.google.gson.JsonArray;
import com.google.gson.JsonObject;
import org.joml.Matrix4f;
import org.joml.Quaternionf;
import org.joml.Vector3f;
import rsim2.motion.MotionSequence;
import rsim2.motion.TopDownPickPlanner;
import rsim2.physics.PhysicsWorld;
import rsim2.scene.Joint;
import rsim2.scene.JointType;
import rsim2.scene.ObjectInteractionController;
import rsim2.scene.SceneNode;

import java.util.ArrayList;
import java.util.HashMap;
import java.util.IdentityHashMap;
import java.util.LinkedHashSet;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.Set;

final class McpTaskOutcome {
    static final double JOINT_TOLERANCE_DEGREES = 1;
    private static final float TCP_TOLERANCE_METERS = .01f;
    private static final float MOVED_METERS = .003f;
    static final int MAX_ITEMS = 32;

    record TcpGoal(SceneNode tool, Vector3f offset, Vector3f axis, Vector3f position, Vector3f direction,
                   float directionTolerance, float plannedError) {}

    private final SceneNode root;
    private final List<Joint> joints;
    private final Map<Joint, Float> targets = new IdentityHashMap<>();
    private final Map<SceneNode, Vector3f> startCenters = new IdentityHashMap<>();
    private final Map<SceneNode, Vector3f> localCenters = new IdentityHashMap<>();

    McpTaskOutcome(SceneNode root, List<Joint> joints, MotionSequence sequence, PhysicsWorld physics) {
        this.root = root;
        this.joints = joints;
        Map<String, Float> last = new HashMap<>();
        if (sequence != null) sequence.sampleClamped(sequence.getDurationSeconds(), last);
        for (Joint joint : joints) {
            if (joint.getMotor() == null) continue;
            Float degrees = last.get(joint.getId());
            targets.put(joint, degrees == null ? joint.getCurrentAngleRadians() : (float) Math.toRadians(degrees));
        }
        for (SceneNode object : ObjectInteractionController.objects(root))
            if (object != root) {
                startCenters.put(object, center(object, physics));
                localCenters.put(object, localCenter(object));
            }
    }

    static boolean isMeasured(Joint joint, PhysicsWorld physics) {
        return physics != null && Float.isFinite(physics.measuredAngle(joint));
    }

    static float angle(Joint joint, PhysicsWorld physics) {
        return isMeasured(joint, physics) ? physics.measuredAngle(joint) : joint.getCurrentAngleRadians();
    }

    Matrix4f measuredWorld(SceneNode node, PhysicsWorld physics) {
        Matrix4f local = node.getLocalTransform();
        if (physics != null) for (Joint joint : joints) {
            if (joint.getChildNode() != node || joint.getType() == JointType.FIXED || !isMeasured(joint, physics)) continue;
            Vector3f axis = joint.getAxis();
            Quaternionf rotation = joint.getOriginRotation().rotateAxis(physics.measuredAngle(joint), axis.x, axis.y, axis.z);
            local = new Matrix4f().translationRotateScale(node.getLocalPosition(), rotation, node.getLocalScale());
        }
        return node.getParent() == null ? local : measuredWorld(node.getParent(), physics).mul(local);
    }

    private Vector3f center(SceneNode object, PhysicsWorld physics) {
        Vector3f center = ObjectInteractionController.objectCenter(object);
        if (physics == null) return center;
        Vector3f measured = measuredWorld(object, physics).transformPosition(localCenter(object));
        return measured.isFinite() ? measured : center;
    }

    private static Vector3f localCenter(SceneNode object) {
        return object.getWorldTransform().invert().transformPosition(ObjectInteractionController.objectCenter(object));
    }

    float[] measuredAngles(PhysicsWorld physics) {
        float[] values = new float[joints.size()];
        for (int i = 0; i < values.length; i++) values[i] = angle(joints.get(i), physics);
        return values;
    }

    Map<SceneNode, Vector3f> movedCenters(PhysicsWorld physics, ObjectInteractionController interactions) {
        Map<SceneNode, Vector3f> moved = new IdentityHashMap<>();
        float threshold = MOVED_METERS / metersPerUnit();
        startCenters.forEach((object, start) -> {
            if (object.getParent() == null || interactions.isHeld(object)) return;
            Vector3f center = measuredWorld(object, physics).transformPosition(new Vector3f(localCenters.get(object)));
            if (center.isFinite() && center.distance(start) > threshold) moved.put(object, center);
        });
        return moved;
    }

    double maxError(PhysicsWorld physics, ObjectInteractionController interactions) {
        double max = 0;
        for (Joint joint : targets.keySet())
            if (interactions.grippedBy(joint) == null) max = Math.max(max, Math.abs(error(joint, physics)));
        return max;
    }

    private double error(Joint joint, PhysicsWorld physics) {
        return Math.toDegrees(angle(joint, physics) - targets.get(joint));
    }

    JsonObject describe(String state, TcpGoal tcp, PhysicsWorld physics, ObjectInteractionController interactions) {
        JsonObject result = new JsonObject();
        List<String> problems = new ArrayList<>();
        JsonArray offTarget = new JsonArray(), gripping = new JsonArray();
        double worst = 0;
        Joint worstJoint = null;
        for (Joint joint : joints) {
            if (!targets.containsKey(joint)) continue;
            double error = error(joint, physics);
            SceneNode gripped = interactions.grippedBy(joint);
            if (gripped == null && (worstJoint == null || Math.abs(error) > worst)) {
                worst = Math.abs(error);
                worstJoint = joint;
            }
            if (Math.abs(error) <= JOINT_TOLERANCE_DEGREES) continue;
            JsonObject item = new JsonObject();
            item.addProperty("joint", joint.getId());
            item.addProperty("target_degrees", Math.toDegrees(targets.get(joint)));
            item.addProperty("final_degrees", Math.toDegrees(angle(joint, physics)));
            item.addProperty("error_degrees", error);
            if (gripped != null) {
                item.addProperty("gripping", gripped.getId());
                gripping.add(item);
            } else offTarget.add(item);
        }
        boolean reached = "completed".equals(state);
        if (!reached) problems.add("The task ended as " + state + " before finishing.");
        if (worst > JOINT_TOLERANCE_DEGREES) {
            reached = false;
            problems.add(String.format(Locale.ROOT, "Joint %s ended %.2f degrees from its target.", worstJoint.getId(), worst));
        }
        JsonObject tcpResult = null;
        if (tcp != null) {
            Matrix4f world = measuredWorld(tcp.tool(), physics);
            Vector3f position = world.transformPosition(new Vector3f(tcp.offset()));
            tcpResult = new JsonObject();
            tcpResult.addProperty("tool", tcp.tool().getId());
            tcpResult.add("final_position", McpRobotController.coordinates(position));
            if (tcp.position() != null) {
                float error = position.distance(tcp.position());
                float tolerance = tcp.plannedError() + TCP_TOLERANCE_METERS / metersPerUnit();
                tcpResult.add("target_position", McpRobotController.coordinates(tcp.position()));
                tcpResult.addProperty("position_error", error);
                tcpResult.addProperty("tolerance", tolerance);
                if (error > tolerance) {
                    reached = false;
                    problems.add(String.format(Locale.ROOT, "The TCP ended %.4f scene units from the requested position.", error));
                }
            }
            if (tcp.axis() != null && tcp.direction() != null) {
                float dot = world.transformDirection(new Vector3f(tcp.axis())).normalize().dot(tcp.direction());
                double angle = Math.toDegrees(Math.acos(Math.max(-1, Math.min(1, dot))));
                tcpResult.add("target_direction", McpRobotController.coordinates(tcp.direction()));
                tcpResult.addProperty("direction_error_degrees", angle);
                if (angle > tcp.directionTolerance() + JOINT_TOLERANCE_DEGREES)
                    problems.add(String.format(Locale.ROOT, "The tool direction ended %.1f degrees from the requested or starting direction.", angle));
            }
        }
        JsonArray contacts = physics == null ? null : contacts(physics);
        if (worst > JOINT_TOLERANCE_DEGREES && contacts != null && !contacts.isEmpty())
            problems.add("The robot is touching an object that may be stopping it; see contacts.");

        result.addProperty("reached_target", reached);
        result.addProperty("detail", String.join(" ", problems));
        result.addProperty("measured_by", physics == null ? "commanded_pose" : "physics");
        result.addProperty("max_joint_error_degrees", worst);
        result.addProperty("max_error_joint", worstJoint == null ? null : worstJoint.getId());
        result.addProperty("joint_tolerance_degrees", JOINT_TOLERANCE_DEGREES);
        if (!offTarget.isEmpty()) result.add("joints_off_target", offTarget);
        if (!gripping.isEmpty()) result.add("jaws_stopped_on_object", gripping);
        if (tcpResult != null) result.add("tcp", tcpResult);
        addObjects(result, physics, interactions);
        if (contacts != null) result.add("contacts", contacts);
        return result;
    }

    private void addObjects(JsonObject result, PhysicsWorld physics, ObjectInteractionController interactions) {
        JsonArray moved = new JsonArray(), held = new JsonArray();
        int movedTotal = 0;
        for (SceneNode object : ObjectInteractionController.objects(root)) {
            if (object == root) continue;
            if (interactions.isHeld(object)) {
                JsonObject item = new JsonObject();
                SceneNode holder = interactions.holderOf(object);
                item.addProperty("object", object.getId());
                item.addProperty("held_by", holder == null ? null : holder.getId());
                held.add(item);
            }
            Vector3f start = startCenters.get(object);
            if (start == null) continue;
            Vector3f end = center(object, physics);
            float distance = start.distance(end);
            if (!(distance > MOVED_METERS / metersPerUnit()) || ++movedTotal > MAX_ITEMS) continue;
            JsonObject item = new JsonObject();
            item.addProperty("object", object.getId());
            item.add("start_center", McpRobotController.coordinates(start));
            item.add("end_center", McpRobotController.coordinates(end));
            item.addProperty("distance", distance);
            moved.add(item);
        }
        result.add("moved_objects", moved);
        if (movedTotal > MAX_ITEMS) result.addProperty("moved_objects_total", movedTotal);
        result.add("held_objects", held);
    }

    static JsonArray contacts(PhysicsWorld physics) {
        JsonArray result = new JsonArray();
        Set<List<String>> seen = new LinkedHashSet<>();
        for (PhysicsWorld.Contact contact : physics.getContacts()) {
            if (contact.a().isRobotPart() == contact.b().isRobotPart()) continue;
            SceneNode part = contact.a().isRobotPart() ? contact.a() : contact.b();
            SceneNode object = part == contact.a() ? contact.b() : contact.a();
            if (seen.size() >= MAX_ITEMS || !seen.add(List.of(part.getId(), object.getId()))) continue;
            JsonObject item = new JsonObject();
            item.addProperty("robot_node", part.getId());
            item.addProperty("object", object.getId());
            result.add(item);
        }
        return result;
    }

    float metersPerUnit() {
        Float meters = root == null ? null : root.getMetersPerSceneUnit();
        return meters == null ? 1 : meters;
    }
}
