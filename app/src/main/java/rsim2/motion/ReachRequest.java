package rsim2.motion;

import org.joml.Vector3f;
import rsim2.scene.Joint;
import rsim2.scene.SceneNode;

import java.util.Map;

public record ReachRequest(SceneNode tool, Vector3f offset, Vector3f axis, Vector3f position, Vector3f direction,
                           float directionToleranceDegrees, Map<Joint, Float> jointTargets, int timeBudgetMillis) {
    public ReachRequest {
        jointTargets = jointTargets == null ? Map.of() : Map.copyOf(jointTargets);
        if (tool == null || offset == null || position == null || !offset.isFinite() || !position.isFinite())
            throw PlanningException.invalid("A reach query needs a tool, a finite offset and a finite position.");
        if (direction != null && (axis == null || !direction.isFinite() || direction.lengthSquared() < .0001f))
            throw PlanningException.invalid("A reach query direction must be nonzero and needs a tool axis.");
        if (!Float.isFinite(directionToleranceDegrees) || directionToleranceDegrees < .1f || directionToleranceDegrees > 180)
            throw PlanningException.invalid("Direction tolerance must be between 0.1 and 180 degrees.");
        if (timeBudgetMillis < 1 || timeBudgetMillis > TcpPathOptions.MAX_TIME_BUDGET_MILLIS)
            throw PlanningException.invalid("Reach query time budget is out of range.");
    }

    public ReachRequest(SceneNode tool, Vector3f offset, Vector3f axis, Vector3f position, Vector3f direction) {
        this(tool, offset, axis, position, direction, 2, Map.of(), 300);
    }
}
