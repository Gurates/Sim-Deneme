package rsim2.mcp;

import com.google.gson.JsonArray;
import com.google.gson.JsonObject;
import rsim2.scene.Joint;
import rsim2.scene.ObjectInteractionController;
import rsim2.scene.SceneNode;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

final class McpToolException extends IllegalArgumentException {
    private static final int MAX_IDS = 40;
    private final JsonObject details;

    McpToolException(String message, JsonObject details) {
        super(message);
        this.details = details;
    }

    JsonObject details() { return details.deepCopy(); }

    static JsonObject details(String type) {
        JsonObject value = new JsonObject();
        value.addProperty("type", type);
        return value;
    }

    static McpToolException unknownId(String message, String kind, String requested, List<String> valid) {
        JsonObject details = details("unknown_id");
        details.addProperty("kind", kind);
        details.addProperty("requested", requested);
        JsonArray ids = new JsonArray();
        List<String> shown = valid.stream().distinct().limit(MAX_IDS).toList();
        shown.forEach(ids::add);
        details.add("valid_ids", ids);
        details.addProperty("valid_ids_total", valid.stream().distinct().count());
        return new McpToolException(message + (shown.isEmpty() ? ". The scene has no valid " + kind + "."
                : ". Valid " + kind + " IDs: " + String.join(", ", shown)
                + (valid.size() > shown.size() ? ", ..." : "") + "."), details);
    }

    static McpToolException unknownJoint(String message, String requested, List<Joint> joints) {
        return unknownId(message, "joint", requested,
                joints.stream().filter(j -> j.getMotor() != null).map(Joint::getId).toList());
    }

    static McpToolException unknownObject(String message, String requested, SceneNode root) {
        return unknownId(message, "object", requested,
                ObjectInteractionController.objects(root).stream().filter(n -> n != root).map(SceneNode::getId).toList());
    }

    static McpToolException unknownTool(String message, String requested, SceneNode root) {
        List<String> ids = new ArrayList<>();
        if (root != null) for (SceneNode child : root.getChildren()) collectRobotParts(child, ids);
        return unknownId(message, "tool", requested, ids);
    }

    private static void collectRobotParts(SceneNode node, List<String> ids) {
        if (!node.isRobotPart()) return;
        ids.add(node.getId());
        for (SceneNode child : node.getChildren()) collectRobotParts(child, ids);
    }

    static McpToolException jointLimit(String message, Joint joint, double requestedDegrees, Integer waypointIndex) {
        double min = Math.toDegrees(joint.getMinLimit()), max = Math.toDegrees(joint.getMaxLimit());
        JsonObject details = details("joint_limit");
        if (waypointIndex != null) details.addProperty("waypoint_index", waypointIndex);
        details.addProperty("joint", joint.getId());
        details.addProperty("requested_degrees", requestedDegrees);
        details.addProperty("min_degrees", min);
        details.addProperty("max_degrees", max);
        return new McpToolException(String.format(Locale.ROOT,
                "%s: requested %.3f degrees, allowed %.3f to %.3f degrees.", message, requestedDegrees, min, max), details);
    }
}
