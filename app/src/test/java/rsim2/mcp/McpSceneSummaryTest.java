package rsim2.mcp;

import com.google.gson.JsonArray;
import com.google.gson.JsonObject;
import org.joml.Matrix4f;
import org.joml.Vector3f;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import rsim2.bridge.BridgeManager;
import rsim2.collision.*;
import rsim2.graphics.Mesh;
import rsim2.motion.Keyframe;
import rsim2.motion.MotionPlayer;
import rsim2.motion.MotionSequence;
import rsim2.scene.*;

import java.util.*;

import static org.junit.jupiter.api.Assertions.*;

class McpSceneSummaryTest {
    SceneNode root;
    List<Joint> joints;
    final ObjectInteractionController interactions = new ObjectInteractionController();
    final MotionPlayer player = new MotionPlayer();

    @BeforeEach void setup() {
        root = new SceneNode("world");
        root.setMetersPerSceneUnit(1f);
        joints = new ArrayList<>();
        BridgeManager.getInstance().resetEmergencyStop();
    }

    static BoxShape shape(float x, float y, float z) {
        return new BoxShape(-x / 2, -y / 2, -z / 2, x / 2, y / 2, z / 2);
    }

    static SceneNode node(String id, SceneNode parent, float x, float y, float z, CollisionShape shape) {
        SceneNode node = new SceneNode(id);
        node.getLocalPosition().set(x, y, z);
        node.setCollisionShape(shape);
        parent.addChild(node);
        return node;
    }

    SceneNode object(String id, float x, float y, float z, float sx, float sy, float sz) {
        SceneNode node = node(id, root, x, y, z, shape(sx, sy, sz));
        node.setRobotPart(false);
        return node;
    }

    static Joint joint(String id, SceneNode child, Vector3f axis, double min, double max) {
        return new Joint(id, child.getParent(), child, JointType.REVOLUTE, axis,
                (float) Math.toRadians(min), (float) Math.toRadians(max), 2);
    }

    SceneNode arm(String prefix, float x) {
        Vector3f y = new Vector3f(0, 1, 0), z = new Vector3f(0, 0, 1);
        SceneNode base = node(prefix + "base_link", root, x, 0, 0, new BoxShape(-.05f, 0, -.05f, .05f, .05f, .05f));
        SceneNode shoulder = node(prefix + "shoulder_link", base, 0, .06f, 0, shape(.04f, .04f, .04f));
        SceneNode upper = node(prefix + "upper_arm_link", shoulder, 0, .055f, 0, new BoxShape(-.02f, 0, -.02f, .02f, .11f, .02f));
        SceneNode lower = node(prefix + "lower_arm_link", upper, 0, .113f, 0, new BoxShape(0, -.02f, -.02f, .13f, .02f, .02f));
        SceneNode wrist = node(prefix + "wrist_link", lower, .135f, 0, 0, shape(.03f, .03f, .03f));
        SceneNode gripper = node(prefix + "gripper_link", wrist, .061f, 0, 0, new BoxShape(0, -.03f, -.02f, .1f, -.01f, .02f));
        SceneNode jaw = node(prefix + "moving_jaw_link", gripper, .02f, .02f, 0, new BoxShape(0, -.01f, -.02f, .08f, .005f, .02f));
        joints.addAll(List.of(joint(prefix + "shoulder_pan", shoulder, y, -110, 110), joint(prefix + "shoulder_lift", upper, z, -100, 100),
                joint(prefix + "elbow_flex", lower, z, -97, 97), joint(prefix + "wrist_flex", wrist, z, -95, 95),
                joint(prefix + "wrist_roll", gripper, new Vector3f(1, 0, 0), -157, 163), joint(prefix + "gripper", jaw, z, -10, 100)));
        return gripper;
    }

    JsonObject describe() {
        return describe(new CollisionFilter(), null);
    }

    JsonObject describe(CollisionFilter filter, CollisionResult result) {
        return McpSceneSummary.describe(root, joints, player, interactions, filter, result, null);
    }

    static JsonObject byId(JsonArray array, String id) {
        for (var item : array) if (id.equals(item.getAsJsonObject().get("id").getAsString())) return item.getAsJsonObject();
        throw new AssertionError(id + " missing from " + array);
    }

    JsonObject item(String id) { return byId(describe().getAsJsonArray("objects"), id); }

    static void near(JsonObject item, String field, double... expected) {
        for (int i = 0; i < expected.length; i++) assertEquals(expected[i], item.getAsJsonArray(field).get(i).getAsDouble(), 2e-3, item.toString());
    }

    @Test void armWithThreeObjectsStaysWithinTheBudget() {
        arm("", 0);
        object("cube_red", .25f, .015f, .05f, .03f, .03f, .03f);
        object("cube_blue", .25f, .045f, .05f, .03f, .03f, .03f);
        object("bottle", -.1f, .06f, .22f, .06f, .12f, .06f).getLocalRotation().rotateY((float) Math.toRadians(30));
        JsonObject result = describe();
        System.out.println("SCENE_SUMMARY " + result.toString().length() + " " + result);
        assertTrue(result.toString().length() < 3000, "Length " + result.toString().length());
        assertEquals(6, result.getAsJsonArray("joints").size());
        JsonObject jaw = byId(result.getAsJsonArray("joints"), "gripper").getAsJsonObject("jaw");
        assertEquals(-10, jaw.get("closed_est").getAsDouble());
        assertEquals(100, jaw.get("open_est").getAsDouble());
        assertEquals(9, jaw.get("open_percent").getAsInt());
        assertFalse(byId(result.getAsJsonArray("joints"), "shoulder_pan").has("jaw"));
        JsonObject tool = result.getAsJsonArray("tools").get(0).getAsJsonObject();
        assertEquals("gripper_link", tool.get("id").getAsString());
        assertEquals("+X", tool.get("points").getAsString());
        assertTrue(result.getAsJsonArray("notes").toString().contains("not calibrated"));
        JsonObject red = byId(result.getAsJsonArray("objects"), "cube_red");
        assertEquals("ground", red.get("resting_on").getAsString());
        assertEquals("[\"cube_blue\"]", red.get("on_top").toString());
        assertEquals("yes", red.get("fits_open_jaws").getAsString());
        assertTrue(red.get("in_reach").getAsBoolean());
        assertEquals("cube_red", byId(result.getAsJsonArray("objects"), "cube_blue").get("resting_on").getAsString());
        assertEquals(30, byId(result.getAsJsonArray("objects"), "bottle").get("yaw").getAsInt());
        near(byId(result.getAsJsonArray("objects"), "bottle"), "size", .06, .12, .06);
    }

    @Test void reachBoundsTheTcpAtEveryPose() {
        SceneNode gripper = arm("", 0);
        gripper.setTcpOffset(new Vector3f(.1f, 0, 0));
        JsonObject robot = describe().getAsJsonArray("robots").get(0).getAsJsonObject();
        double reach = robot.get("reach_upper_bound").getAsDouble();
        assertEquals("base_link", robot.get("base").getAsString());
        assertEquals(.055 + .113 + .135 + .061 + .1, reach, 1e-3);
        near(robot, "pivot", 0, .06, 0);
        Random random = new Random(1);
        for (int i = 0; i < 200; i++) {
            for (Joint joint : joints) joint.setAngle(joint.getMinLimit() + random.nextFloat() * (joint.getMaxLimit() - joint.getMinLimit()));
            Vector3f tcp = gripper.getWorldTransform().transformPosition(new Vector3f(.1f, 0, 0));
            assertTrue(tcp.distance(0, .06f, 0) <= reach + 1e-4);
        }
    }

    @Test void toolPointsDownAndCalibratedTcpHasNoWarning() {
        SceneNode gripper = arm("", 0);
        gripper.setTcpOffset(new Vector3f(.1f, 0, 0));
        joints.get(3).setAngle((float) Math.toRadians(-90));
        JsonObject result = describe();
        assertEquals("down", result.getAsJsonArray("tools").get(0).getAsJsonObject().get("points").getAsString());
        assertFalse(result.toString().contains("not calibrated"));
    }

    @Test void rotatedScaledAndTiltedSizesFollowOwnAxes() {
        SceneNode slab = object("slab", 0, 1, 0, 1, 1, 1);
        slab.getLocalScale().set(.4f, .1f, .2f);
        slab.getLocalRotation().rotateY((float) Math.toRadians(45));
        near(item("slab"), "size", .4, .1, .2);
        assertEquals(45, item("slab").get("yaw").getAsInt());
        assertEquals("upright", item("slab").get("pose").getAsString());
        slab.getLocalRotation().identity().rotateZ((float) Math.toRadians(30));
        near(item("slab"), "size", .4, .1, .2);
        assertEquals("tilted", item("slab").get("pose").getAsString());
        assertEquals(30, item("slab").get("tilt").getAsInt());
        slab.getLocalRotation().identity().rotateZ((float) Math.toRadians(90));
        assertEquals("own +x up", item("slab").get("pose").getAsString());
        assertEquals(1.2, item("slab").get("top_y").getAsDouble(), 1e-3);
        slab.getLocalScale().set(-.4f, .1f, .2f);
        near(item("slab"), "size", .4, .1, .2);
    }

    @Test void childrenAndCompoundShapesAreIncluded() {
        SceneNode body = object("mug", 0, .05f, 0, .1f, .1f, .1f);
        node("handle", body, .07f, 0, 0, shape(.04f, .02f, .02f)).setRobotPart(false);
        JsonObject result = describe();
        assertEquals(1, result.getAsJsonArray("objects").size());
        near(item("mug"), "size", .14, .1, .1);
        CompoundShape compound = new CompoundShape();
        compound.addShape(shape(.1f, .1f, .1f), new Matrix4f().translation(0, .1f, 0));
        compound.addShape(shape(.1f, .1f, .1f), new Matrix4f());
        object("tower", 1, .05f, 0, 1, 1, 1).setCollisionShape(compound);
        near(item("tower"), "size", .1, .2, .1);
    }

    @Test void restingOnFollowsFootprintsAndContact() {
        SceneNode table = object("table", 0, .2f, 0, .4f, .02f, .4f);
        for (int i = 0; i < 4; i++) node("leg" + i, table, i < 2 ? -.18f : .18f, -.105f, i % 2 == 0 ? -.18f : .18f, shape(.02f, .19f, .02f)).setRobotPart(false);
        SceneNode cube = object("cube", .1f, .235f, 0, .05f, .05f, .05f);
        assertEquals("table", item("cube").get("resting_on").getAsString());
        assertEquals("ground", item("table").get("resting_on").getAsString());
        assertEquals("[\"cube\"]", item("table").get("on_top").toString());
        assertFalse(item("cube").has("near"));
        cube.getLocalPosition().set(0, .025f, 0);
        assertEquals("ground", item("cube").get("resting_on").getAsString());
        assertFalse(item("table").has("on_top"));
        cube.getLocalPosition().set(.1f, .5f, 0);
        assertEquals("nothing", item("cube").get("resting_on").getAsString());
        cube.getLocalPosition().set(.25f, .235f, 0);
        assertEquals("nothing", item("cube").get("resting_on").getAsString(), "Beside the table edge");
        cube.getLocalRotation().rotateY((float) Math.toRadians(45));
        cube.getLocalPosition().set(.23f, .235f, 0);
        assertEquals("table", item("cube").get("resting_on").getAsString(), "Rotated corner reaches over the edge");
    }

    @Test void restingOnATiltedRamp() {
        SceneNode ramp = object("ramp", 0, .2f, 0, .4f, .02f, .2f);
        ramp.getLocalRotation().rotateZ((float) Math.toRadians(20));
        SceneNode cube = object("cube", 0, 0, 0, .04f, .04f, .04f);
        cube.getLocalRotation().set(ramp.getLocalRotation());
        cube.getLocalPosition().set(new Vector3f(0, .0302f, 0).rotate(ramp.getLocalRotation())).add(0, .2f, 0);
        assertEquals("ramp", item("cube").get("resting_on").getAsString());
    }

    @Test void neighboursAreMeasuredBetweenBoxes() {
        arm("", 0);
        object("a", .2f, .02f, 0, .04f, .04f, .04f);
        object("b", .2f, .02f, .05f, .04f, .04f, .04f);
        object("far", .2f, .02f, .3f, .04f, .04f, .04f);
        JsonObject close = item("a").getAsJsonArray("near").get(0).getAsJsonObject();
        assertEquals(1, item("a").getAsJsonArray("near").size());
        assertEquals("b", close.get("id").getAsString());
        assertEquals(.01, close.get("gap").getAsDouble(), 1e-4);
        assertEquals("ground", item("a").get("resting_on").getAsString());
        assertFalse(item("far").has("near"));
    }

    @Test void reportsReachFitDirectionPinnedAndBelowGround() {
        arm("", 0);
        object("far", 0, .05f, -3, .1f, .1f, .1f).setPhysicsStatic(true);
        object("crate", .3f, .2f, 0, .4f, .4f, .4f);
        object("sunk", -.2f, -.05f, 0, .04f, .04f, .04f);
        JsonObject result = describe();
        JsonObject far = item("far");
        assertFalse(far.get("in_reach").getAsBoolean());
        assertTrue(far.get("pinned").getAsBoolean());
        assertEquals("-Z", far.getAsJsonObject("from_base").get("dir").getAsString());
        assertEquals(3, far.getAsJsonObject("from_base").get("dist").getAsDouble(), 1e-3);
        assertEquals("no", item("crate").get("fits_open_jaws").getAsString());
        assertTrue(result.getAsJsonArray("notes").toString().contains("below the ground: sunk"));
    }

    @Test void heldObjectsAppearOnTheToolAndComeFirst() {
        SceneNode gripper = arm("", 0);
        gripper.setTcpOffset(new Vector3f(.06f, 0, 0));
        Vector3f tcp = gripper.getWorldTransform().transformPosition(new Vector3f(.06f, 0, 0));
        SceneNode cube = object("cube", tcp.x, tcp.y, tcp.z, .02f, .02f, .02f);
        object("other", tcp.x, tcp.y + .2f, tcp.z, .02f, .02f, .02f);
        assertTrue(item("cube").get("in_grasp_zone").getAsBoolean());
        assertNull(new EnvironmentMotionGuard().collisionAtPose(root, joints));
        interactions.captureAtContact(root, joints, cube, gripper, new Vector3f(.06f, 0, 0));
        JsonObject result = describe();
        assertEquals("[\"cube\"]", result.getAsJsonArray("tools").get(0).getAsJsonObject().get("holding").toString());
        JsonObject first = result.getAsJsonArray("objects").get(0).getAsJsonObject();
        assertEquals("cube", first.get("id").getAsString());
        assertEquals("gripper_link", first.get("held_by").getAsString());
        assertFalse(first.has("resting_on"));
    }

    @Test void emptyInputsAreSafe() {
        assertEquals("none", McpSceneSummary.describe(null, null, null, null, null, null, null).get("objects").getAsString());
        joints = null;
        object("cube", 0, .5f, 0, 1, 1, 1);
        JsonObject result = McpSceneSummary.describe(root, null, null, null, null, null, root);
        assertTrue(result.getAsJsonArray("notes").toString().contains("No robot"));
        assertEquals("unknown", result.get("collision").getAsString());
        assertEquals("ground", byId(result.getAsJsonArray("objects"), "cube").get("resting_on").getAsString());
        assertFalse(result.has("tools"));
        joints = new ArrayList<>(Arrays.asList(null, new Joint("loose", root, null, new Vector3f(0, 1, 0))));
        assertFalse(describe().has("robots"));
    }

    @Test void robotWithoutGripperUsesAGeometryHint() {
        SceneNode link = node("link", root, 0, .5f, 0, shape(.1f, .1f, .1f));
        SceneNode tip = node("tip", link, .3f, 0, 0, null);
        joints.add(joint("turn", link, new Vector3f(0, 1, 0), -90, 90));
        object("cube", .3f, .5f, .3f, .1f, .1f, .1f);
        JsonObject result = describe();
        JsonObject tool = result.getAsJsonArray("tools").get(0).getAsJsonObject();
        assertEquals("tip", tool.get("id").getAsString());
        assertEquals("+X", tool.get("points").getAsString());
        assertFalse(tool.has("jaw_opening_est"));
        assertFalse(item("cube").has("fits_open_jaws"));
        assertTrue(result.getAsJsonArray("notes").toString().contains("No gripper"));
        tip.getLocalPosition().set(Float.NaN, 0, 0);
        assertFalse(describe().has("tools"));
    }

    @Test void severalRobotsRelateObjectsToTheNearestOne() {
        arm("left_", 0);
        arm("right_", 2);
        object("cube", 2.2f, .02f, 0, .04f, .04f, .04f);
        JsonObject result = describe();
        assertEquals(2, result.getAsJsonArray("robots").size());
        assertEquals(2, result.getAsJsonArray("tools").size());
        assertEquals("right_gripper_link", item("cube").getAsJsonObject("from_tcp").get("tool").getAsString());
        assertEquals("right_shoulder_pan", item("cube").getAsJsonObject("from_base").get("first_joint").getAsString());
        assertTrue(item("cube").get("in_reach").getAsBoolean());
    }

    @Test void invalidGeometryIsSkippedAndNamed() {
        arm("", 0);
        object("nan_pose", Float.NaN, 0, 0, 1, 1, 1);
        object("nan_shape", 0, 0, 0, Float.NaN, 1, 1);
        object("huge", 0, 0, 0, 1, 1, 1).getLocalScale().set(1e30f);
        object("bare", .1f, .1f, 0, 1, 1, 1).setCollisionShape(null);
        JsonObject result = describe();
        assertEquals(1, result.getAsJsonArray("objects").size());
        assertEquals("none", item("bare").get("geometry").getAsString());
        for (String id : List.of("nan_pose", "nan_shape", "huge")) assertTrue(result.getAsJsonArray("notes").toString().contains(id));
        assertFalse(result.toString().contains("NaN"));
    }

    @Test void hugeScenesListTheNearestObjectsQuickly() {
        arm("", 0);
        for (int i = 0; i < 2000; i++) object("o" + i, .3f + i * .05f, .02f, 0, .04f, .04f, .04f);
        describe();
        long start = System.nanoTime();
        JsonObject result = describe();
        double ms = (System.nanoTime() - start) / 1e6;
        System.out.println("SCENE_SUMMARY_2000_OBJECTS_MS " + ms + " size " + result.toString().length());
        assertEquals(McpSceneSummary.MAX_OBJECTS, result.getAsJsonArray("objects").size());
        assertEquals(2000 - McpSceneSummary.MAX_OBJECTS, result.get("objects_omitted").getAsInt());
        item("o0");
        assertTrue(ms < 500, ms + " ms");
    }

    @Test void doesNotModifyTheScene() {
        arm("", 0);
        for (Joint joint : joints) joint.setAngle(.1f);
        joints.getLast().getChildNode().getLocalRotation().rotateX(.2f);
        object("cube", .2f, .1f, 0, .04f, .04f, .04f);
        List<Object> before = state(root);
        describe();
        assertEquals(before, state(root));
        for (Joint joint : joints) assertEquals(.1f, joint.getCurrentAngleRadians());
    }

    private static List<Object> state(SceneNode node) {
        List<Object> result = new ArrayList<>(List.of(node.getId(), new Vector3f(node.getLocalPosition()),
                new org.joml.Quaternionf(node.getLocalRotation()), new Vector3f(node.getLocalScale())));
        for (SceneNode child : node.getChildren()) result.addAll(state(child));
        return result;
    }

    @Test void motionCollisionAndDuplicateNotes() {
        arm("", 0);
        assertEquals("idle", describe().get("motion").getAsString());
        MotionSequence sequence = new MotionSequence("wave", 2, false);
        sequence.addKeyframe(new Keyframe(0, Map.of("gripper", 0f)));
        sequence.addKeyframe(new Keyframe(2, Map.of("gripper", 1f)));
        player.loadSequence(sequence);
        player.play();
        assertTrue(describe().get("motion").getAsString().startsWith("playing 0.0/2.0 s"));
        object("twin", 0, 1, 0, 1, 1, 1);
        object("twin", 3, 1, 0, 1, 1, 1);
        CollisionResult contacts = new CollisionResult();
        contacts.addContact(ContactPair.createSelfCollision(root.getChildren().get(0), root.getChildren().get(1), new Vector3f()));
        JsonObject result = describe(new CollisionFilter(), contacts);
        assertEquals("contacts", result.get("collision").getAsString());
        assertEquals("[[\"base_link\",\"twin\"]]", result.get("contacts").toString());
        assertTrue(result.getAsJsonArray("notes").toString().contains("Duplicate node IDs cannot be used in commands: twin"));
        CollisionFilter off = new CollisionFilter();
        off.setEnabled(false);
        result = describe(off, contacts);
        assertEquals("disabled", result.get("collision").getAsString());
        assertTrue(result.getAsJsonArray("notes").toString().contains("Collision checks are off."));
    }

    @Test void staysFastWithDenseMeshes() {
        arm("", 0);
        float[] vertices = new float[300_000];
        Random random = new Random(2);
        for (int i = 0; i < vertices.length; i++) vertices[i] = random.nextFloat() * .04f;
        for (Joint joint : joints) joint.getChildNode().addMesh(new Mesh(vertices, null, null));
        for (int i = 0; i < 3; i++) object("m" + i, .2f + i * .1f, .1f, 0, 1, 1, 1).setMesh(new Mesh(vertices, null, null));
        for (int i = 0; i < 50; i++) describe();
        long start = System.nanoTime();
        for (int i = 0; i < 50; i++) describe();
        double ms = (System.nanoTime() - start) / 50e6;
        System.out.println("SCENE_SUMMARY_ARM_MS " + ms);
        assertTrue(ms < 50, ms + " ms");
    }

    private SceneNode mesh(String id, Mesh mesh, float x, float y, float z) {
        SceneNode node = object(id, x, y, z, 1, 1, 1);
        node.setCollisionShape(null);
        node.setMesh(mesh);
        return node;
    }

    @Test void tcpOffsetKeepsPrecisionAtAnyScale() {
        SceneNode gripper = arm("", 0);
        gripper.setTcpOffset(new Vector3f(.040427f, -.0001f, -.058125f));
        for (float scale : new float[]{.001f, 1, 1000}) {
            root.getChildren().getFirst().getLocalScale().set(scale);
            JsonArray offset = describe().getAsJsonArray("tools").get(0).getAsJsonObject().getAsJsonArray("tcp_offset_local");
            assertEquals(.040427, offset.get(0).getAsDouble(), 1e-6);
            assertEquals(-.058125, offset.get(2).getAsDouble(), 1e-6);
        }
    }

    @Test void rotatedRoundObjectsRestOnTheirTrueSurface() {
        SceneNode can = mesh("can", rsim2.io.PrimitiveMeshFactory.cylinder(.1f, .3f), 0, .1f, 0);
        can.getLocalRotation().rotateZ((float) Math.toRadians(45));
        SceneNode ball = object("ball", 2, .1f, 0, 1, 1, 1);
        ball.setCollisionShape(new SphereShape(.1f));
        ball.getLocalRotation().rotateXYZ(.6f, .3f, .7f);
        for (String id : List.of("can", "ball")) {
            assertEquals("ground", item(id).get("resting_on").getAsString());
            assertEquals(.2, item(id).get("top_y").getAsDouble(), 2e-3);
        }
        assertFalse(describe().toString().contains("below the ground"));
        object("table", 2, .1f, 0, 1, .2f, 1);
        ball.getLocalPosition().y = .3f;
        assertEquals("table", item("ball").get("resting_on").getAsString());
        assertEquals("[\"ball\"]", item("table").get("on_top").toString());
        ball.getLocalPosition().y = .33f;
        assertFalse(item("ball").has("resting_on"), "Boxes overlap but the surfaces do not touch");
        ball.getLocalPosition().y = 1;
        assertEquals("nothing", item("ball").get("resting_on").getAsString());
    }

    @Test void reachIncludesFingertipsAndIsOmittedWhenScaledUnevenly() {
        SceneNode gripper = arm("", 0);
        gripper.setTcpOffset(new Vector3f(.01f, 0, 0));
        object("tip_only", .44f, .06f, 0, .02f, .02f, .02f);
        object("far", 2, .06f, 0, .02f, .02f, .02f);
        assertTrue(describe().getAsJsonArray("robots").get(0).getAsJsonObject().get("reach_upper_bound").getAsDouble() < .43);
        assertTrue(item("tip_only").get("in_reach").getAsBoolean());
        assertFalse(item("far").get("in_reach").getAsBoolean());
        root.getChildren().getFirst().getLocalScale().set(1, 2, 1);
        assertFalse(item("far").has("in_reach"));
        assertFalse(describe().getAsJsonArray("robots").get(0).getAsJsonObject().has("reach_upper_bound"));
    }

    @Test void physicsJawAngleIsLabelledAsCommanded() {
        arm("", 0);
        interactions.setContactQuery(new ObjectInteractionController.ContactQuery() {
            @Override public Set<SceneNode> robotNodesTouching(SceneNode object) { return Set.of(); }
            @Override public float measuredAngle(Joint joint) { return .5f; }
        });
        JsonObject result = describe();
        JsonObject jaw = byId(result.getAsJsonArray("joints"), "gripper").getAsJsonObject("jaw");
        assertFalse(jaw.has("open_percent"));
        assertEquals(9, jaw.get("commanded_open_percent").getAsInt());
        assertTrue(result.getAsJsonArray("notes").toString().contains("get_robot_state"));
    }

    @Test void jawFitUsesHorizontalWidths() {
        arm("", 0);
        object("plate", .3f, .01f, 0, .5f, .02f, .5f);
        object("bar", -.3f, .01f, 0, .5f, .02f, .03f);
        assertEquals("no", item("plate").get("fits_open_jaws").getAsString());
        assertEquals("yes", item("bar").get("fits_open_jaws").getAsString());
        assertEquals("own z", item("bar").get("grip_across").getAsString());
        assertEquals(.03, item("bar").get("grip_width").getAsDouble(), 1e-4);
    }

    @Test void truncatedListsSayHowManyMore() {
        arm("", 0);
        object("table", 0, .1f, 1, 1, .2f, 1);
        for (int i = 0; i < 7; i++) object("cup" + i, -.3f + i * .1f, .225f, 1, .05f, .05f, .05f);
        assertEquals(4, item("table").getAsJsonArray("on_top").size());
        assertEquals(3, item("table").get("on_top_more").getAsInt());
        object("middle", 0, .02f, -1, .04f, .04f, .04f);
        for (int i = 0; i < 6; i++) object("n" + i, i % 2 == 0 ? .042f : -.042f, .02f, -1.012f + i / 2 * .012f, .04f, .04f, .01f);
        assertEquals(4, item("middle").getAsJsonArray("near").size());
        assertEquals(2, item("middle").get("near_more").getAsInt());
    }

    @Test void omittedObjectsAreNamedAndSelectionIsListed() {
        arm("", 0);
        for (int i = 0; i < 13; i++) object("o" + i, .3f + i * .05f, .02f, 0, .04f, .04f, .04f);
        SceneNode wanted = object("wanted", 5, .02f, 0, .04f, .04f, .04f);
        JsonObject last = byId(describe().getAsJsonArray("omitted"), "wanted");
        near(last, "center", 5, .02, 0);
        JsonObject result = McpSceneSummary.describe(root, joints, player, interactions, new CollisionFilter(), null, wanted);
        byId(result.getAsJsonArray("objects"), "wanted");
    }

    @Test void stoppedMotionIsNotCalledPaused() {
        arm("", 0);
        MotionSequence sequence = new MotionSequence("wave", 2, false);
        sequence.addKeyframe(new Keyframe(0, Map.of("gripper", 0f)));
        sequence.addKeyframe(new Keyframe(2, Map.of("gripper", 1f)));
        player.loadSequence(sequence);
        player.play();
        player.update(.5f, joints);
        player.pause();
        String motion = describe().get("motion").getAsString();
        assertFalse(motion.contains("paused"), motion);
        assertTrue(motion.contains("get_task_status"), motion);
    }

    @Test void smallGapsAreNotPrintedAsContact() {
        arm("", 0);
        object("a", .2f, .02f, 0, .04f, .04f, .04f);
        object("b", .24004f, .02f, 0, .04f, .04f, .04f);
        assertEquals(.00004, item("a").getAsJsonArray("near").get(0).getAsJsonObject().get("gap").getAsDouble(), 1e-6);
    }

    @Test void fingertipExtentAndClosingDirectionMatchTheSo101Layout() {
        SceneNode base = node("base", root, 0, .3f, 0, shape(.05f, .05f, .05f));
        SceneNode gripper = node("gripper", base, 0, 0, 0, new BoxShape(-.012f, -.02f, -.1f, .012f, .02f, 0));
        gripper.getLocalRotation().rotateX((float) Math.toRadians(-90));
        SceneNode jaw = node("jaw", gripper, .0202f, .0188f, -.0234f, new BoxShape(-.008f, -.07f, -.01f, .008f, 0, .01f));
        jaw.getLocalRotation().set(1, 0, 0, 1).normalize();
        joints.add(joint("wrist_roll", gripper, new Vector3f(0, 0, 1), -157, 163));
        joints.add(joint("gripper", jaw, new Vector3f(0, 0, 1), -10, 100));
        gripper.setTcpOffset(new Vector3f(.04f, 0, -.058f));
        JsonObject tool = describe().getAsJsonArray("tools").get(0).getAsJsonObject();
        assertEquals("down", tool.get("points").getAsString());
        assertEquals("own -x", tool.get("jaw_closing_along").getAsString());
        near(tool, "jaw_closing", -1, 0, 0);
        float beyond = tool.get("fingertips_beyond_tcp").getAsFloat();
        assertEquals(.042, beyond, 1e-3);
        assertEquals(.2, tool.getAsJsonArray("tcp").get(1).getAsDouble() - beyond, 2e-3);
    }
}
