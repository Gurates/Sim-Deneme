package rsim2.motion;

import org.joml.Vector3f;

import java.util.List;
import java.util.Map;

public record Reachability(boolean reached, Map<String, Float> jointAnglesRadians, Vector3f tcpPosition,
                           Vector3f tcpDirection, float positionError, Float orientationErrorDegrees,
                           String collision, List<String> blockedBy) {
    public boolean usable() { return reached && collision == null; }
}
