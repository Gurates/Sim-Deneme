package rsim2.motion;

import org.joml.Vector3f;

import java.util.List;

public record TcpPathResult(MotionSequence sequence, List<Waypoint> waypoints) {
    public record Waypoint(int index, TcpPathOptions.PathMode pathMode, float timeSeconds,
                           Vector3f requestedPosition, Vector3f achievedPosition, float positionError,
                           Vector3f achievedDirection, Float orientationErrorDegrees, Float maxPathOrientationErrorDegrees,
                           float maxJointStepDegrees) {}

    public TcpPathResult {
        waypoints = List.copyOf(waypoints);
    }

    public boolean hasJointJump() {
        return waypoints.stream().anyMatch(waypoint -> waypoint.maxJointStepDegrees() > 28.7f);
    }
}
