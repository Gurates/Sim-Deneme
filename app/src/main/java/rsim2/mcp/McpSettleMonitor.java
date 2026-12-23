package rsim2.mcp;

import com.google.gson.JsonArray;
import com.google.gson.JsonElement;
import com.google.gson.JsonObject;
import org.joml.Vector3f;
import rsim2.physics.PhysicsWorld;
import rsim2.scene.ObjectInteractionController;
import rsim2.scene.SceneNode;

import java.util.ArrayDeque;
import java.util.Collections;
import java.util.Deque;
import java.util.IdentityHashMap;
import java.util.Map;
import java.util.Set;

final class McpSettleMonitor {
    static final long MAX_NANOS = 4_000_000_000L;
    private static final long MAX_WALL_NANOS = 8_000_000_000L;
    private static final long MAX_PHYSICS_STEP_NANOS = 33_333_334L, SAMPLE_NANOS = 15_000_000L;
    private static final long STILL_NANOS = 200_000_000L, STALLED_NANOS = 500_000_000L;
    private static final double ON_TARGET_DEGREES = .3, STILL_DEGREES = .1;
    private static final float STILL_METERS = .001f;

    private record Sample(long time, float[] angles, Map<SceneNode, Vector3f> centers) {}

    private final McpTaskOutcome outcome;
    private final Deque<Sample> samples = new ArrayDeque<>();
    private final Set<SceneNode> movingObjects = Collections.newSetFromMap(new IdentityHashMap<>());
    private final long start;
    private long lastUpdate, elapsed;
    private boolean armMoving = true;
    private double armRange = Double.POSITIVE_INFINITY;

    McpSettleMonitor(McpTaskOutcome outcome, long now, PhysicsWorld physics, ObjectInteractionController interactions) {
        this.outcome = outcome;
        start = lastUpdate = now;
        sample(physics, interactions);
    }

    boolean update(long now, PhysicsWorld physics, ObjectInteractionController interactions) {
        elapsed += Math.min(now - lastUpdate, MAX_PHYSICS_STEP_NANOS);
        lastUpdate = now;
        boolean expired = elapsed >= MAX_NANOS || now - start >= MAX_WALL_NANOS;
        if (!expired && elapsed - samples.getLast().time() < SAMPLE_NANOS) return false;
        sample(physics, interactions);
        armRange = armRange(STILL_NANOS);
        armMoving = !(armRange <= STILL_DEGREES && (outcome.maxError(physics, interactions) <= ON_TARGET_DEGREES
                || armRange(STALLED_NANOS) <= STILL_DEGREES));
        findMovingObjects();
        return expired || !armMoving && movingObjects.isEmpty();
    }

    private void sample(PhysicsWorld physics, ObjectInteractionController interactions) {
        samples.addLast(new Sample(elapsed, outcome.measuredAngles(physics), outcome.movedCenters(physics, interactions)));
        while (elapsed - samples.getFirst().time() > STALLED_NANOS) samples.removeFirst();
    }

    private double armRange(long window) {
        if (elapsed < window) return Double.POSITIVE_INFINITY;
        double range = 0;
        for (int joint = 0; joint < samples.getLast().angles().length; joint++) {
            float min = Float.POSITIVE_INFINITY, max = Float.NEGATIVE_INFINITY;
            for (Sample sample : samples) {
                if (elapsed - sample.time() > window) continue;
                min = Math.min(min, sample.angles()[joint]);
                max = Math.max(max, sample.angles()[joint]);
            }
            range = Math.max(range, Math.toDegrees(max - min));
        }
        return range;
    }

    private void findMovingObjects() {
        movingObjects.clear();
        float limit = STILL_METERS / outcome.metersPerUnit();
        samples.getLast().centers().forEach((object, center) -> {
            for (Sample sample : samples) {
                if (elapsed - sample.time() > STILL_NANOS) continue;
                Vector3f earlier = sample.centers().get(object);
                if (earlier == null || !(earlier.distance(center) <= limit)) {
                    movingObjects.add(object);
                    return;
                }
            }
        });
    }

    void describe(JsonObject result) {
        boolean moving = armMoving || !movingObjects.isEmpty();
        result.addProperty("still_moving", moving);
        if (!moving) return;
        StringBuilder detail = new StringBuilder(result.get("detail").getAsString());
        if (armMoving) {
            if (armRange > McpTaskOutcome.JOINT_TOLERANCE_DEGREES) result.addProperty("reached_target", false);
            detail.append(" The arm was still moving when it was measured; read get_robot_state again.");
        }
        if (!movingObjects.isEmpty()) {
            JsonArray ids = new JsonArray();
            movingObjects.stream().map(SceneNode::getId).sorted().limit(McpTaskOutcome.MAX_ITEMS).forEach(ids::add);
            result.add("moving_objects", ids);
            for (JsonElement item : result.getAsJsonArray("moved_objects")) {
                JsonObject object = item.getAsJsonObject();
                if (ids.contains(object.get("object"))) object.addProperty("still_moving", true);
            }
            detail.append(" Objects in moving_objects had not come to rest, so their end_center is not final; read get_scene_summary again.");
        }
        result.addProperty("detail", detail.toString().trim());
    }
}
