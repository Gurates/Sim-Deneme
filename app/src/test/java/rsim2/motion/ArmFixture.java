package rsim2.motion;

import org.joml.*;
import rsim2.collision.*;
import rsim2.scene.*;

import java.util.*;

final class ArmFixture {
    final SceneNode root = new SceneNode("world");
    final List<Joint> joints = new ArrayList<>();
    SceneNode tool;
    Vector3f offset = new Vector3f(), axis;

    static ArmFixture planar() {
        ArmFixture arm = new ArmFixture();
        SceneNode a = arm.link("a", arm.root, 0, 1, 0), b = arm.link("b", a, 1, 0, 0), c = arm.link("c", b, 1, 0, 0);
        arm.tool = arm.link("tool", c, .3f, 0, 0);
        arm.axis = new Vector3f(1, 0, 0);
        arm.joints.add(new Joint("a", arm.root, a, new Vector3f(0, 0, 1)));
        arm.joints.add(new Joint("b", a, b, new Vector3f(0, 0, 1)));
        arm.joints.add(new Joint("c", b, c, new Vector3f(0, 0, 1)));
        return arm;
    }

    static ArmFixture so101() {
        ArmFixture arm = new ArmFixture();
        SceneNode base = arm.link("base", arm.root, 0, 0, 0);
        base.getLocalRotation().rotationX(-(float) java.lang.Math.PI / 2);
        SceneNode shoulder = arm.hinge("shoulder_pan", "shoulder", base, .0388353, 0, .0624, 0, 0, -1, 0, -1.91986, 1.91986);
        SceneNode upper = arm.hinge("shoulder_lift", "upper_arm", shoulder, -.0303992, -.0182778, -.0542, 1, -1, -1, -1, -1.7453293, 1.7453293);
        SceneNode lower = arm.hinge("elbow_flex", "lower_arm", upper, -.11257, -.028, 0, 1, 0, 0, 1, -1.69, 1.69);
        SceneNode wrist = arm.hinge("wrist_flex", "wrist", lower, -.1349, .0052, 0, 1, 0, 0, -1, -1.658063, 1.658063);
        arm.tool = arm.hinge("wrist_roll", "gripper", wrist, 0, -.0611, .0181, .0172091, -.0172091, .706897, .706897, -2.7438473, 2.8412063);
        SceneNode jaw = arm.hinge("gripper", "jaw", arm.tool, .0202, .0188, -.0234, 1, 1, 0, 0, -.174533, 1.7453292);
        wrist.setCollisionShape(new BoxShape(-.02f, -.06f, -.01f, .02f, 0, .04f));
        arm.tool.setCollisionShape(new BoxShape(-.012f, -.02f, -.1f, .012f, .02f, 0));
        jaw.setCollisionShape(new BoxShape(-.008f, -.07f, -.01f, .008f, 0, .01f));
        arm.offset = new Vector3f(.012f, -.000218f, -.098127f);
        arm.axis = new Vector3f(0, 0, -1);
        return arm;
    }

    private SceneNode link(String id, SceneNode parent, double x, double y, double z) {
        SceneNode node = new SceneNode(id);
        node.getLocalPosition().set(x, y, z);
        parent.addChild(node);
        return node;
    }

    private SceneNode hinge(String joint, String id, SceneNode parent, double x, double y, double z,
                            double qw, double qx, double qy, double qz, double min, double max) {
        SceneNode node = link(id, parent, x, y, z);
        node.getLocalRotation().set((float) qx, (float) qy, (float) qz, (float) qw).normalize();
        joints.add(new Joint(joint, parent, node, JointType.REVOLUTE, new Vector3f(0, 0, 1), (float) min, (float) max, 2));
        return node;
    }

    SceneNode box(String id, float x, float y, float z, float halfX, float halfY, float halfZ) {
        SceneNode box = link(id, root, x, y, z);
        box.setRobotPart(false);
        box.setCollisionShape(new BoxShape(-halfX, -halfY, -halfZ, halfX, halfY, halfZ));
        return box;
    }

    void pose(double... angles) {
        for (int i = 0; i < angles.length; i++) joints.get(i).setAngle((float) angles[i]);
    }

    Vector3f tcp() { return TopDownPickPlanner.point(tool, offset); }
    Vector3f facing() { return TopDownPickPlanner.direction(tool, axis); }

    List<Object> state() {
        List<Object> state = new ArrayList<>();
        for (Joint joint : joints) {
            state.add(joint.getCurrentAngleRadians());
            state.add(joint.getMotor().getTargetAngleRadians());
        }
        record(root, state);
        return state;
    }

    private void record(SceneNode node, List<Object> state) {
        state.add(node.getId());
        state.add(new Vector3f(node.getLocalPosition()));
        state.add(new Quaternionf(node.getLocalRotation()));
        state.add(new Vector3f(node.getLocalScale()));
        for (SceneNode child : node.getChildren()) record(child, state);
        state.add("end");
    }

    MotionSequence baseline(TopDownPickPlanner.TcpWaypoint... waypoints) {
        return new BaselinePlanner().planTcpPath(root, joints, tool, offset, axis, Arrays.stream(waypoints)
                .map(w -> new BaselinePlanner.TcpWaypoint(w.position(), w.direction(), w.jointTargets())).toList());
    }

    TcpPathResult plan(TcpPathOptions options, TopDownPickPlanner.TcpWaypoint... waypoints) {
        return new TopDownPickPlanner().planTcpPath(root, joints, tool, offset, axis, List.of(waypoints), options);
    }
}
