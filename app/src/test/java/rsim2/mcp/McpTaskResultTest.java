package rsim2.mcp;

import com.google.gson.*;
import org.joml.Vector3f;
import org.junit.jupiter.api.*;
import rsim2.collision.BoxShape;
import rsim2.motion.*;
import rsim2.physics.PhysicsWorld;
import rsim2.scene.*;
import java.util.*;
import static org.junit.jupiter.api.Assertions.*;
import static org.junit.jupiter.api.Assumptions.assumeTrue;

class McpTaskResultTest {
    static final class FakePhysics extends PhysicsWorld {
        final Map<Joint, Float> measured = new IdentityHashMap<>();
        final List<Contact> touching = new ArrayList<>();
        @Override public float measuredAngle(Joint joint) { return measured.getOrDefault(joint, Float.NaN); }
        @Override public Collection<Contact> getContacts() { return touching; }
    }

    SceneNode root, upper, lower, tip, box;
    Joint shoulder, elbow;
    List<Joint> joints;
    MotionPlayer player;
    McpRobotController robot;
    long now;

    @BeforeEach void setup() {
        root = new SceneNode("world");
        upper = new SceneNode("upper");
        lower = new SceneNode("lower");
        tip = new SceneNode("tip");
        box = new SceneNode("box");
        root.addChild(upper); upper.addChild(lower); lower.addChild(tip); root.addChild(box);
        upper.getLocalPosition().set(0, 1, 0);
        lower.getLocalPosition().set(1, 0, 0);
        tip.getLocalPosition().set(1, 0, 0);
        box.setRobotPart(false);
        box.getLocalPosition().set(5, 5, 0);
        box.setCollisionShape(new BoxShape(-.05f, -.05f, -.05f, .05f, .05f, .05f));
        shoulder = new Joint("shoulder", root, upper, JointType.REVOLUTE, new Vector3f(0, 0, 1), -2, 2, 2);
        elbow = new Joint("elbow", upper, lower, JointType.REVOLUTE, new Vector3f(0, 0, 1), -2, 2, 2);
        joints = List.of(shoulder, elbow);
        player = new MotionPlayer();
        robot = new McpRobotController();
        robot.clock = () -> now;
        var hardware = rsim2.bridge.BridgeManager.getInstance();
        hardware.resetEmergencyStop(); hardware.setLiveSyncEnabled(false); hardware.setDigitalTwinEnabled(false);
    }

    JsonObject call(String tool, String args) {
        return robot.execute(tool, JsonParser.parseString(args).getAsJsonObject(), root, joints, player, false, () -> {});
    }

    JsonObject status() { return call("get_task_status", "{}"); }

    void step(int count) {
        for (int i = 0; i < count; i++) {
            now += 16_000_000L;
            robot.afterStep(root, joints, player, null);
        }
    }

    McpToolException toolError(String tool, String args) {
        return assertThrows(McpToolException.class, () -> call(tool, args));
    }

    @Test void withoutPhysicsTaskCompletesAtOnceWithCommandedResultAndProgress() {
        JsonObject started = call("move_joints", "{\"targets_degrees\":{\"shoulder\":30}}");
        for (String field : List.of("task_id", "state", "detail", "motion_mode")) assertTrue(started.has(field), field);
        assertEquals(0, started.get("progress").getAsDouble());
        assertFalse(started.has("result"));
        player.update(player.getDuration() / 2, joints);
        JsonObject half = status();
        assertEquals(.5, half.get("progress").getAsDouble(), .01);
        assertEquals(player.getDuration(), half.get("duration_seconds").getAsFloat(), 1e-5);
        while (player.isPlaying()) player.update(100, joints);
        robot.afterStep(root, joints, player, null);
        JsonObject done = status();
        assertEquals("completed", done.get("state").getAsString());
        assertFalse(done.has("progress"));
        JsonObject result = done.getAsJsonObject("result");
        assertTrue(result.get("reached_target").getAsBoolean());
        assertEquals("commanded_pose", result.get("measured_by").getAsString());
        assertEquals(0, result.get("max_joint_error_degrees").getAsDouble(), .01);
        assertFalse(result.has("contacts"));
        JsonObject joint = call("get_robot_state", "{}").getAsJsonArray("joints").get(0).getAsJsonObject();
        assertEquals(30, joint.get("angle_degrees").getAsDouble(), .01);
        assertFalse(joint.has("measured_degrees"));
    }

    @Test void alreadyAtTargetStillReportsAResult() {
        JsonObject done = call("move_joints", "{\"targets_degrees\":{\"shoulder\":0}}");
        assertEquals("completed", done.get("state").getAsString());
        assertTrue(done.getAsJsonObject("result").get("reached_target").getAsBoolean());
    }

    @Test void stalledArmIsReportedWithoutDisturbingCommandedState() {
        FakePhysics physics = new FakePhysics();
        physics.measured.put(shoulder, 0f);
        physics.measured.put(elbow, 0f);
        robot.setPhysics(physics);
        call("move_tcp", "{\"tool\":\"tip\",\"tool_offset\":[0,0,0],\"waypoints\":[{\"position\":[1.6,1.8,0]}]}");
        while (player.isPlaying()) player.update(100, joints);
        physics.measured.put(shoulder, .1f);
        physics.touching.add(new PhysicsWorld.Contact(box, tip));
        box.getLocalPosition().set(5.2f, 5, 0);
        float commanded = shoulder.getCurrentAngleRadians();
        var tipPose = tip.getWorldTransform();
        robot.afterStep(root, joints, player, null);
        assertEquals("running", status().get("state").getAsString());
        assertTrue(status().get("settling").getAsBoolean());
        step(40);
        JsonObject done = status();
        assertEquals("completed", done.get("state").getAsString());
        JsonObject result = done.getAsJsonObject("result");
        assertFalse(result.get("reached_target").getAsBoolean());
        assertTrue(result.get("detail").getAsString().contains("degrees from its target"));
        assertEquals("physics", result.get("measured_by").getAsString());
        JsonObject tcp = result.getAsJsonObject("tcp");
        assertEquals(1.6, tcp.getAsJsonArray("target_position").get(0).getAsDouble(), 1e-5);
        assertEquals(2 * Math.cos(.1), tcp.getAsJsonArray("final_position").get(0).getAsDouble(), 1e-4);
        assertEquals(1 + 2 * Math.sin(.1), tcp.getAsJsonArray("final_position").get(1).getAsDouble(), 1e-4);
        assertTrue(tcp.get("position_error").getAsDouble() > .3);
        JsonObject moved = result.getAsJsonArray("moved_objects").get(0).getAsJsonObject();
        assertEquals("box", moved.get("object").getAsString());
        assertEquals(.2, moved.get("distance").getAsDouble(), 1e-3);
        assertEquals("tip", result.getAsJsonArray("contacts").get(0).getAsJsonObject().get("robot_node").getAsString());
        assertEquals(commanded, shoulder.getCurrentAngleRadians());
        assertEquals(tipPose, tip.getWorldTransform());
        JsonObject joint = call("get_robot_state", "{}").getAsJsonArray("joints").get(0).getAsJsonObject();
        assertEquals(Math.toDegrees(commanded), joint.get("angle_degrees").getAsDouble(), 1e-4);
        assertEquals(Math.toDegrees(.1f), joint.get("measured_degrees").getAsDouble(), 1e-4);
        assertEquals(Math.toDegrees(commanded - .1f), joint.get("tracking_error_degrees").getAsDouble(), 1e-4);
    }

    @Test void laggingArmIsMeasuredAfterItSettles() {
        FakePhysics physics = new FakePhysics();
        robot.setPhysics(physics);
        physics.measured.put(shoulder, 0f);
        physics.measured.put(elbow, 0f);
        call("move_joints", "{\"targets_degrees\":{\"shoulder\":30}}");
        while (player.isPlaying()) player.update(100, joints);
        float target = (float) Math.toRadians(30);
        for (int i = 0; i < 20; i++) {
            physics.measured.put(shoulder, target * i / 20);
            step(1);
            assertEquals("running", status().get("state").getAsString());
        }
        physics.measured.put(shoulder, target);
        step(1);
        assertEquals("running", status().get("state").getAsString());
        step(14);
        assertEquals("completed", status().get("state").getAsString());
        assertTrue(status().getAsJsonObject("result").get("reached_target").getAsBoolean());
    }

    @Test void settlingIsBoundedAndANewMotionEndsIt() {
        FakePhysics physics = new FakePhysics();
        robot.setPhysics(physics);
        physics.measured.put(elbow, 0f);
        call("move_joints", "{\"targets_degrees\":{\"shoulder\":30}}");
        while (player.isPlaying()) player.update(100, joints);
        for (int i = 0; i < 260; i++) {
            physics.measured.put(shoulder, i % 2 * .2f);
            step(1);
            if (i == 200) assertEquals("running", status().get("state").getAsString());
        }
        assertEquals("completed", status().get("state").getAsString());
        assertTrue(status().getAsJsonObject("result").get("still_moving").getAsBoolean());
        assertFalse(status().getAsJsonObject("result").get("reached_target").getAsBoolean());
        String first = call("move_joints", "{\"targets_degrees\":{\"shoulder\":0}}").get("task_id").getAsString();
        while (player.isPlaying()) player.update(100, joints);
        step(1);
        assertTrue(status().get("settling").getAsBoolean());
        JsonObject next = call("move_joints", "{\"targets_degrees\":{\"shoulder\":10}}");
        assertEquals("running", next.get("state").getAsString());
        assertNotEquals(first, next.get("task_id").getAsString());
    }

    private FakePhysics settling() {
        FakePhysics physics = new FakePhysics();
        robot.setPhysics(physics);
        physics.measured.put(shoulder, 0f);
        physics.measured.put(elbow, 0f);
        call("move_joints", "{\"targets_degrees\":{\"shoulder\":30}}");
        while (player.isPlaying()) player.update(100, joints);
        step(1);
        assertTrue(status().get("settling").getAsBoolean());
        return physics;
    }

    @Test void swingingThroughTheTargetIsNotSettled() {
        FakePhysics physics = settling();
        float target = (float) Math.toRadians(30);
        for (int i = 0; i < 100; i++) {
            physics.measured.put(shoulder, target + .1f * (float) Math.sin(i * .2));
            step(1);
            assertEquals("running", status().get("state").getAsString());
        }
        physics.measured.put(shoulder, target);
        step(15);
        assertTrue(status().getAsJsonObject("result").get("reached_target").getAsBoolean());
        assertFalse(status().getAsJsonObject("result").get("still_moving").getAsBoolean());
    }

    @Test void rejectedCommandsDoNotEndSettlingAndStopDoes() {
        FakePhysics physics = settling();
        String id = status().get("task_id").getAsString();
        for (String[] command : new String[][]{{"move_joints", "{\"targets_degrees\":{\"nope\":1}}"}, {"pause_motion", "{}"},
                {"resume_motion", "{}"}, {"release_object", "{\"object\":\"box\"}"},
                {"capture_object", "{\"object\":\"box\",\"tool\":\"tip\",\"tool_offset\":[0,0,0]}"}}) {
            assertThrows(IllegalArgumentException.class, () -> call(command[0], command[1]), command[0]);
            assertEquals("running", status().get("state").getAsString(), command[0]);
        }
        JsonObject noop = call("move_joints", "{\"targets_degrees\":{\"shoulder\":30}}");
        assertNotEquals(id, noop.get("task_id").getAsString());
        assertEquals("running", noop.get("state").getAsString());
        physics.measured.put(shoulder, (float) Math.toRadians(30));
        step(16);
        assertTrue(status().getAsJsonObject("result").get("reached_target").getAsBoolean());
        settling();
        assertEquals("stopped", call("stop_motion", "{}").get("state").getAsString());
    }

    @Test void fallingObjectsAreMeasuredAtRestOrMarkedMoving() {
        FakePhysics physics = settling();
        physics.measured.put(shoulder, (float) Math.toRadians(30));
        for (int i = 0; i < 40; i++) {
            box.getLocalPosition().y -= .05f;
            step(1);
        }
        assertEquals("running", status().get("state").getAsString());
        step(15);
        JsonObject moved = status().getAsJsonObject("result").getAsJsonArray("moved_objects").get(0).getAsJsonObject();
        assertEquals(3, moved.getAsJsonArray("end_center").get(1).getAsDouble(), 1e-3);
        settling();
        physics.measured.put(shoulder, (float) Math.toRadians(30));
        for (int i = 0; i < 260; i++) {
            box.getLocalPosition().x += .01f;
            step(1);
        }
        assertEquals("[\"box\"]", status().getAsJsonObject("result").getAsJsonArray("moving_objects").toString());
    }

    @Test void stoppedTaskReportsThatTheTargetWasNotReached() {
        call("move_joints", "{\"targets_degrees\":{\"shoulder\":60}}");
        player.update(.1f, joints);
        JsonObject stopped = call("stop_motion", "{}");
        assertEquals("stopped", stopped.get("state").getAsString());
        assertFalse(stopped.getAsJsonObject("result").get("reached_target").getAsBoolean());
        assertEquals("shoulder", stopped.getAsJsonObject("result").get("max_error_joint").getAsString());
    }

    @Test void errorsStateLimitsMinimumTimeAndValidIds() {
        McpToolException limit = toolError("move_joints", "{\"targets_degrees\":{\"shoulder\":170}}");
        assertTrue(limit.getMessage().startsWith("Invalid target or limit exceeded for shoulder"));
        assertEquals(170, limit.details().get("requested_degrees").getAsDouble());
        assertEquals(Math.toDegrees(2), limit.details().get("max_degrees").getAsDouble(), 1e-4);
        JsonObject ids = toolError("move_joints", "{\"targets_degrees\":{\"nope\":1}}").details();
        assertEquals("[\"shoulder\",\"elbow\"]", ids.getAsJsonArray("valid_ids").toString());
        JsonObject fast = toolError("execute_trajectory",
                "{\"waypoints\":[{\"targets_degrees\":{\"shoulder\":90},\"seconds\":0.05}]}").details();
        assertEquals("waypoint_too_fast", fast.get("type").getAsString());
        assertTrue(toolError("execute_trajectory", "{\"waypoints\":[{\"targets_degrees\":{\"shoulder\":170}}]}")
                .getMessage().startsWith("Waypoint 0 (0-based)"));
        assertTrue(fast.get("minimum_seconds").getAsDouble() > .05);
        assertEquals("joint_limit", toolError("execute_trajectory",
                "{\"waypoints\":[{\"targets_degrees\":{\"shoulder\":170}}]}").details().get("type").getAsString());
        assertEquals("[\"box\"]", toolError("release_object", "{\"object\":\"bx\"}").details().getAsJsonArray("valid_ids").toString());
        assertEquals("[\"upper\",\"lower\",\"tip\"]", toolError("move_tcp",
                "{\"tool\":\"hand\",\"tool_offset\":[0,0,0],\"waypoints\":[{\"position\":[1,1,0]}]}").details().getAsJsonArray("valid_ids").toString());
        JsonObject failure = McpBridge.failure(limit);
        assertEquals(limit.getMessage(), failure.get("error").getAsString());
        assertEquals("joint_limit", failure.getAsJsonObject("error_details").get("type").getAsString());
    }

    @Test void plannerFailuresAreSurfacedWithDetails() {
        var error = assertThrows(PlanningException.class, () -> call("move_tcp",
                "{\"tool\":\"tip\",\"tool_offset\":[0,0,0],\"waypoints\":[{\"position\":[1.6,1.8,0]},{\"position\":[9,1,0]}]}"));
        JsonObject failure = McpBridge.failure(error);
        assertEquals(error.getMessage(), failure.get("error").getAsString());
        JsonObject details = failure.getAsJsonObject("error_details");
        assertEquals("planning", details.get("type").getAsString());
        assertEquals("unreachable_position", details.get("reason").getAsString());
        assertEquals(1, details.get("waypoint_index").getAsInt());
        assertEquals(9, details.getAsJsonArray("requested_position").get(0).getAsDouble());
        assertEquals(3, details.getAsJsonArray("closest_position").size());
        assertTrue(details.has("suggestion"));
        assertEquals("joint_limit", toolError("move_tcp",
                "{\"tool\":\"tip\",\"tool_offset\":[0,0,0],\"waypoints\":[{\"joints\":{\"shoulder\":170}}]}").details().get("type").getAsString());
    }

    @Test void moveTcpOptionsReachThePlanner() {
        String target = "\"tool\":\"tip\",\"tool_offset\":[0,0,0],\"tool_axis\":[1,0,0],\"waypoints\":[{\"position\":[1.6,1.8,0]}]}";
        assertThrows(PlanningException.class, () -> call("move_tcp", "{\"unrequested_direction\":\"hold\"," + target));
        assertThrows(IllegalArgumentException.class, () -> call("move_tcp", "{\"path_mode\":\"curve\"," + target));
        JsonObject started = call("move_tcp", "{\"unrequested_direction\":\"free\",\"path_mode\":\"joint\",\"direction_tolerance_degrees\":5," + target);
        JsonObject planned = started.getAsJsonArray("planned_waypoints").get(0).getAsJsonObject();
        assertEquals("joint", planned.get("path_mode").getAsString());
        assertTrue(planned.get("position_error").getAsDouble() < .003);
        while (player.isPlaying()) player.update(robot.limitDelta(100, player), joints);
        robot.afterStep(root, joints, player, null);
        JsonObject result = status().getAsJsonObject("result");
        assertTrue(result.get("reached_target").getAsBoolean(), result.toString());
        assertTrue(result.getAsJsonObject("tcp").get("position_error").getAsDouble() < .003);
    }

    @Test void defaultDirectionPolicyReportsTheDeviation() {
        JsonObject started = call("move_tcp",
                "{\"tool\":\"tip\",\"tool_offset\":[0,0,0],\"tool_axis\":[1,0,0],\"waypoints\":[{\"position\":[1.2,1.5,0]}]}");
        double planned = started.getAsJsonArray("planned_waypoints").get(0).getAsJsonObject().get("orientation_error_degrees").getAsDouble();
        assertTrue(planned > 3);
        while (player.isPlaying()) player.update(robot.limitDelta(100, player), joints);
        robot.afterStep(root, joints, player, null);
        JsonObject result = status().getAsJsonObject("result");
        assertTrue(result.get("reached_target").getAsBoolean(), result.toString());
        assertEquals(planned, result.getAsJsonObject("tcp").get("direction_error_degrees").getAsDouble(), .5);
        assertTrue(result.get("detail").getAsString().contains("tool direction"));
    }

    @Test void blockedPathNamesTheObstacleThePartAndWhereItStopped() {
        lower.setCollisionShape(new BoxShape(.05f, -.03f, -.03f, 1, .03f, .03f));
        var error = assertThrows(PlanningException.class, () -> call("move_tcp",
                "{\"tool\":\"tip\",\"tool_offset\":[0,0,0],\"waypoints\":[{\"position\":[1.5,-0.2,0]}]}"));
        JsonObject details = McpBridge.failure(error).getAsJsonObject("error_details");
        assertEquals("blocked", details.get("reason").getAsString(), details.toString());
        assertEquals("[\"ground\"]", details.getAsJsonArray("blocked_by").toString());
        assertEquals("lower", details.get("colliding_part").getAsString());
        assertEquals(3, details.getAsJsonArray("failed_at_position").size());
    }

    @Test void validIdListIsBounded() {
        for (int i = 0; i < 60; i++) {
            SceneNode extra = new SceneNode("extra" + i);
            extra.setRobotPart(false);
            root.addChild(extra);
        }
        JsonObject details = toolError("release_object", "{\"object\":\"bx\"}").details();
        assertEquals(40, details.getAsJsonArray("valid_ids").size());
        assertEquals(61, details.get("valid_ids_total").getAsInt());
    }

    @Test void sceneSummaryIsServedReadOnly() {
        assertFalse(call("get_scene_summary", "{}").get("physics_active").getAsBoolean());
        robot.setPhysics(new FakePhysics());
        assertTrue(call("get_scene_summary", "{}").has("physics_robot_contacts"));
        assertThrows(IllegalArgumentException.class, () -> call("get_scene_summary", "{\"x\":1}"));
    }

    @Test void realPhysicsReportsArmStoppedByAFixedObstacle() {
        assumeTrue(PhysicsWorld.isAvailable(), "PhysX natives not available");
        upper.setCollisionShape(new BoxShape(0, -.03f, -.03f, .9f, .03f, .03f));
        lower.setCollisionShape(new BoxShape(.05f, -.03f, -.03f, 1, .03f, .03f));
        box.getLocalPosition().set(1.6f, 1.3f, 0);
        box.setPhysicsStatic(true);
        PhysicsWorld world = new PhysicsWorld();
        try {
            robot.clock = System::nanoTime;
            world.update(root, joints, 1f / 60, 0);
            for (double target : new double[]{-20, 40}) {
                run(world, target);
                JsonObject result = status().getAsJsonObject("result");
                assertEquals("completed", status().get("state").getAsString());
                assertEquals(target < 0, result.get("reached_target").getAsBoolean(), result.toString());
                assertEquals(target < 0, result.getAsJsonArray("contacts").isEmpty(), result.toString());
            }
        } finally { world.dispose(); }
    }

    private void run(PhysicsWorld world, double degrees) {
        robot.setPhysics(world);
        world.beginFrame();
        call("move_joints", "{\"targets_degrees\":{\"shoulder\":" + degrees + "}}");
        long[] time = {0};
        robot.clock = () -> time[0];
        for (int i = 0; i < 600 && robot.hasActiveTask(); i++) {
            time[0] += 16_666_667L;
            world.beginFrame();
            robot.afterStep(root, joints, player, null);
            if (player.isPlaying()) player.update(1f / 60, joints);
            robot.afterStep(root, joints, player, null);
            world.update(root, joints, 1f / 60, 0);
        }
        world.beginFrame();
    }
}
