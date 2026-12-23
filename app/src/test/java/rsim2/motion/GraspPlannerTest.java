package rsim2.motion;

import com.google.gson.JsonObject;
import com.google.gson.JsonParser;
import org.joml.Vector3f;
import org.junit.jupiter.api.Test;
import rsim2.mcp.McpRobotController;
import rsim2.scene.ObjectInteractionController;
import rsim2.scene.SceneNode;

import java.util.List;
import java.util.Map;

import static org.junit.jupiter.api.Assertions.*;

class GraspPlannerTest {
    private final ArmFixture arm = ArmFixture.so101();

    private GraspPlanner.GraspPlan plan(SceneNode object) {
        return new GraspPlanner().planGrasp(arm.root, arm.joints, new GraspPlanner.GraspRequest(object, null,
                GraspPlanner.Approach.AUTO, null, true, 2200));
    }

    private JsonObject call(McpRobotController mcp, MotionPlayer player, String tool, String args) {
        return mcp.execute(tool, JsonParser.parseString(args).getAsJsonObject(), arm.root, arm.joints, player, false, () -> {});
    }

    @Test void plansOneMotionAndRestoresTheScene() {
        SceneNode box = arm.box("box", .25f, .02f, 0, .012f, .02f, .012f);
        List<Object> before = arm.state();
        var plan = plan(box);
        assertEquals(before, arm.state());
        assertSame(arm.tool, plan.tool());
        assertTrue(plan.closeTime() > 0 && plan.gripTime() > plan.closeTime());
        assertTrue(plan.sequence().getDurationSeconds() > plan.gripTime(), "The lift follows the grip");
    }

    @Test void refusesObjectWiderThanTheJaws() {
        SceneNode box = arm.box("wide", .25f, .15f, 0, .15f, .15f, .15f);
        List<Object> before = arm.state();
        var error = assertThrows(PlanningException.class, () -> plan(box));
        assertTrue(error.getMessage().contains("does not fit between the jaws"), error.getMessage());
        assertEquals(before, arm.state());
    }

    @Test void refusesObjectOutOfReachWithTheDistance() {
        SceneNode box = arm.box("far", 1.5f, .02f, 0, .012f, .02f, .012f);
        List<Object> before = arm.state();
        var error = assertThrows(PlanningException.class, () -> plan(box));
        assertEquals(PlanningException.Reason.UNREACHABLE_POSITION, error.reason(), error.getMessage());
        assertTrue(error.positionError() > .5f, error.getMessage());
        assertEquals(before, arm.state());
    }

    @Test void refusesObjectWithAnotherOnTop() {
        SceneNode box = arm.box("box", .25f, .02f, 0, .012f, .02f, .012f);
        arm.box("top", .25f, .055f, 0, .012f, .015f, .012f);
        var error = assertThrows(PlanningException.class, () -> plan(box));
        assertEquals(List.of("top"), error.blockedBy(), error.getMessage());
    }

    @Test void refusesFloatingPlaceTarget() {
        SceneNode box = arm.box("box", .25f, .02f, 0, .012f, .02f, .012f);
        var error = assertThrows(PlanningException.class, () -> new GraspPlanner().planPlace(arm.root, arm.joints,
                new GraspPlanner.PlaceRequest(box, arm.tool, new Vector3f(.2f, .5f, .1f), null, null, null, true, Map.of(), 2200)));
        assertTrue(error.getMessage().contains("Nothing supports box"), error.getMessage());
    }

    @Test void mcpGraspStartsATaskAndPlaceNeedsAHeldObject() {
        arm.box("box", .25f, .02f, 0, .012f, .02f, .012f);
        var mcp = new McpRobotController();
        var player = new MotionPlayer();
        var error = assertThrows(IllegalArgumentException.class, () -> call(mcp, player, "place_object", "{\"position\":[0.2,0,0.1]}"));
        assertTrue(error.getMessage().contains("No object is held"), error.getMessage());
        JsonObject status = call(mcp, player, "grasp_object", "{\"object\":\"box\"}");
        assertEquals("running", status.get("state").getAsString());
        assertEquals("gripper", status.getAsJsonObject("plan").get("tool").getAsString());
        assertThrows(IllegalArgumentException.class, () -> call(mcp, player, "grasp_object", "{\"object\":\"box\"}"), "Busy");
    }

    @Test void emptyGripIsReportedAsFailure() {
        SceneNode box = arm.box("box", .25f, .02f, 0, .012f, .02f, .012f);
        var mcp = new McpRobotController();
        var player = new MotionPlayer();
        mcp.useInteractions(arm.root, new ObjectInteractionController());
        call(mcp, player, "grasp_object", "{\"object\":\"box\"}");
        for (int i = 0; i < 3000 && mcp.hasActiveTask(); i++) {
            player.update(mcp.limitDelta(1 / 60f, player), arm.joints);
            mcp.afterStep(arm.root, arm.joints, player, null);
        }
        JsonObject status = call(mcp, player, "get_task_status", "{}");
        assertEquals("blocked", status.get("state").getAsString());
        assertTrue(status.get("detail").getAsString().contains("did not grip"), status.toString());
        assertFalse(status.getAsJsonObject("result").getAsJsonObject("grasp").get("gripped").getAsBoolean());
        assertFalse(status.getAsJsonObject("result").get("reached_target").getAsBoolean());
        assertSame(arm.root, box.getParent());
    }
}
