package rsim2.motion;

import org.joml.Vector3f;

import java.util.List;

public final class PlanningException extends IllegalArgumentException {
    public enum Reason { UNREACHABLE_POSITION, UNREACHABLE_ORIENTATION, BLOCKED, TIMEOUT, INVALID }

    record Details(Integer waypointIndex, Vector3f requested, Vector3f closest, Vector3f failedAt, Float positionError,
                   Float orientationError, List<String> blockedBy, String collidingPart, String suggestion) {
        static final Details NONE = new Details(null, null, null, null, null, null, null, null, null);

        static Details at(Integer waypointIndex) {
            return new Details(waypointIndex, null, null, null, null, null, null, null, null);
        }
    }

    private final Reason reason;
    private final transient Details details;

    PlanningException(Reason reason, String message, Details details) {
        super(message);
        this.reason = reason;
        this.details = details;
    }

    static PlanningException invalid(String message) {
        return new PlanningException(Reason.INVALID, message, Details.NONE);
    }

    static PlanningException invalid(Integer waypointIndex, String message) {
        return new PlanningException(Reason.INVALID, message, Details.at(waypointIndex));
    }

    public Reason reason() { return reason; }
    public Integer waypointIndex() { return details.waypointIndex(); }
    public Vector3f requestedPosition() { return copy(details.requested()); }
    public Vector3f closestPosition() { return copy(details.closest()); }
    public Vector3f failedAtPosition() { return copy(details.failedAt()); }
    public Float positionError() { return details.positionError(); }
    public Float orientationErrorDegrees() { return details.orientationError(); }
    public List<String> blockedBy() { return details.blockedBy(); }
    public String collidingPart() { return details.collidingPart(); }
    public String suggestion() { return details.suggestion(); }

    private static Vector3f copy(Vector3f value) { return value == null ? null : new Vector3f(value); }
}
