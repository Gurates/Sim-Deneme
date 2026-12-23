package rsim2.mcp;

import com.google.gson.JsonObject;
import org.joml.Vector3f;
import rsim2.motion.GraspPlanner;
import rsim2.motion.MotionSequence;
import rsim2.scene.ObjectInteractionController;
import rsim2.scene.SceneNode;

import java.util.List;
import java.util.Locale;

final class McpGripTask {
    private final GraspPlanner.GraspPlan grasp;
    private final GraspPlanner.PlacePlan place;
    private final Vector3f startCenter;
    private boolean gripped;

    McpGripTask(GraspPlanner.GraspPlan grasp) {
        this.grasp = grasp;
        place = null;
        startCenter = ObjectInteractionController.objectCenter(grasp.object());
    }

    McpGripTask(GraspPlanner.PlacePlan place) {
        this.place = place;
        grasp = null;
        startCenter = null;
    }

    SceneNode object() { return grasp != null ? grasp.object() : place.object(); }
    SceneNode tool() { return grasp != null ? grasp.tool() : place.tool(); }
    MotionSequence sequence() { return grasp != null ? grasp.sequence() : place.sequence(); }

    List<McpJointTrajectory.Event> events() {
        return place == null || place.jawRelease() ? List.of()
                : List.of(new McpJointTrajectory.Event(place.openTime(), place.object(), null, new Vector3f()));
    }

    String phase(float time) {
        if (grasp != null) return time < grasp.closeTime() ? "approaching" : time < grasp.gripTime() ? "closing_jaws" : "lifting";
        return time < place.openTime() ? "carrying" : time < place.releasedTime() ? "releasing" : "retreating";
    }

    String problem(SceneNode root, float time, ObjectInteractionController interactions) {
        String id = object().getId();
        if (ObjectInteractionController.findNode(root, id) != object()) return id + " was removed during the task.";
        boolean held = interactions.isHeld(object());
        if (grasp != null) {
            if (time < grasp.gripTime()) return null;
            if (held) { gripped = true; return null; }
            return gripped ? id + " slipped out of the jaws while lifting. Read its new pose and call grasp_object again, for example with another approach."
                    : "The jaws closed but did not grip " + id + ". Read its new pose and call grasp_object again, for example with another approach.";
        }
        return time < place.openTime() - .02f && !held ? id + " was lost while carrying it. Read its new pose and call grasp_object again." : null;
    }

    String verify(ObjectInteractionController interactions) {
        String id = object().getId();
        if (grasp != null) {
            float raised = raised();
            return raised >= .5f * grasp.liftDistance() ? null : String.format(Locale.ROOT,
                    "%s is between the jaws but rose only %.3f of %.3f scene units.", id, raised, grasp.liftDistance());
        }
        if (interactions.isHeld(object())) return id + " is still held after opening the jaws.";
        Vector3f base = base();
        float off = (float) Math.hypot(base.x - place.position().x, base.z - place.position().z);
        if (Math.abs(base.y - place.position().y) > place.tolerance()) return String.format(Locale.ROOT,
                "%s was released but does not rest at the requested height: its base is at y=%.3f instead of %.3f.", id, base.y, place.position().y);
        return off <= place.tolerance() ? null : String.format(Locale.ROOT, "%s was released %.3f scene units from the requested position.", id, off);
    }

    String success() {
        return grasp != null ? object().getId() + " is gripped and lifted" : object().getId() + " is released and rests on " + support();
    }

    void describe(JsonObject result, ObjectInteractionController interactions) {
        JsonObject value = new JsonObject();
        value.addProperty("object", object().getId());
        if (grasp != null) {
            value.addProperty("gripped", interactions.isHeld(object()));
            value.addProperty("raised", raised());
            result.add("grasp", value);
            return;
        }
        Vector3f base = base();
        value.addProperty("released", !interactions.isHeld(object()));
        value.add("requested_base_center", McpRobotController.coordinates(place.position()));
        value.add("final_base_center", McpRobotController.coordinates(base));
        value.addProperty("position_error", base.distance(place.position()));
        value.addProperty("planned_support", support());
        result.add("place", value);
    }

    JsonObject plan() {
        JsonObject value = new JsonObject();
        value.addProperty("object", object().getId());
        value.addProperty("tool", tool().getId());
        if (grasp != null) {
            value.addProperty("approach_from_vertical_degrees", grasp.tiltDegrees());
            value.addProperty("object_width", grasp.objectWidth());
            value.addProperty("lift_distance", grasp.liftDistance());
        } else {
            value.add("base_center", McpRobotController.coordinates(place.position()));
            value.addProperty("support", support());
            value.addProperty("object_tilt_degrees", place.tiltDegrees());
        }
        return value;
    }

    private String support() { return place.support() == null ? "ground" : place.support().getId(); }

    private float raised() { return ObjectInteractionController.objectCenter(object()).y - startCenter.y; }

    private Vector3f base() {
        var bounds = ObjectInteractionController.objectBounds(object());
        return bounds.getCenter().setComponent(1, bounds.getMin().y);
    }
}
