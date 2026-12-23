package rsim2.motion;

public record TcpPathOptions(float directionToleranceDegrees, UnrequestedDirection unrequestedDirection,
                             PathMode pathMode, int timeBudgetMillis) {
    public enum UnrequestedDirection { HOLD, BEST_EFFORT, FREE }
    public enum PathMode { LINEAR, JOINT }

    public static final int MAX_TIME_BUDGET_MILLIS = 2000;
    public static final TcpPathOptions DEFAULT =
            new TcpPathOptions(2, UnrequestedDirection.HOLD, PathMode.LINEAR, MAX_TIME_BUDGET_MILLIS);

    public TcpPathOptions {
        if (!Float.isFinite(directionToleranceDegrees) || directionToleranceDegrees < .1f || directionToleranceDegrees > 180)
            throw PlanningException.invalid("Direction tolerance must be between 0.1 and 180 degrees.");
        if (unrequestedDirection == null || pathMode == null)
            throw PlanningException.invalid("Path options need a direction policy and a path mode.");
        if (timeBudgetMillis < 1 || timeBudgetMillis > MAX_TIME_BUDGET_MILLIS)
            throw PlanningException.invalid("Planning time budget must be between 1 and " + MAX_TIME_BUDGET_MILLIS + " ms.");
    }

    public TcpPathOptions withDirectionTolerance(float degrees) {
        return new TcpPathOptions(degrees, unrequestedDirection, pathMode, timeBudgetMillis);
    }

    public TcpPathOptions withUnrequestedDirection(UnrequestedDirection policy) {
        return new TcpPathOptions(directionToleranceDegrees, policy, pathMode, timeBudgetMillis);
    }

    public TcpPathOptions withPathMode(PathMode mode) {
        return new TcpPathOptions(directionToleranceDegrees, unrequestedDirection, mode, timeBudgetMillis);
    }

    public TcpPathOptions withTimeBudgetMillis(int millis) {
        return new TcpPathOptions(directionToleranceDegrees, unrequestedDirection, pathMode, millis);
    }
}
