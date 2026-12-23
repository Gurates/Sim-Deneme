package rsim2.motion;

import org.joml.Matrix4f;
import org.joml.Quaternionf;
import org.joml.Vector3d;
import org.joml.Vector3f;
import rsim2.collision.EnvironmentMotionGuard;
import rsim2.motion.PlanningException.Reason;
import rsim2.motion.TcpPathOptions.PathMode;
import rsim2.motion.TcpPathOptions.UnrequestedDirection;
import rsim2.scene.*;
import java.util.*;
import java.util.function.Function;


public final class TopDownPickPlanner {
    public record TcpWaypoint(Vector3f position, Vector3f direction, Map<Joint, Float> jointTargets, PathMode pathMode) {
        public TcpWaypoint(Vector3f position, Vector3f direction) { this(position, direction, Map.of()); }
        public TcpWaypoint(Vector3f position, Vector3f direction, Map<Joint, Float> jointTargets) {
            this(position, direction, jointTargets, null);
        }
        public TcpWaypoint {
            jointTargets = jointTargets == null ? Map.of() : Map.copyOf(jointTargets);
            if (position == null && jointTargets.isEmpty())
                throw PlanningException.invalid("A waypoint needs a position, joint targets, or both.");
        }
    }
    public record Plan(MotionSequence sequence, float rotateTime, float descendTime, float captureTime,
                       SceneNode object, SceneNode tool, Vector3f offset, Vector3f axis,
                       Matrix4f objectPose, float initialObjectY, float liftDistance) {}

    private static final String UNREACHABLE = "No reachable Cartesian waypoint with the requested tool orientation. Check reach, limits and calibration.";
    private static final String TOO_LONG = "Cartesian segment is too long. Add intermediate waypoints.";
    private static final String TIMED_OUT = "Pick planning timed out; no motion applied.";
    private static final float LEGACY_TOLERANCE = 2;
    private static final double MAX_STEP_JUMP = .5;
    private static final long DIAGNOSIS_NANOS = 250_000_000L, FAST_DIAGNOSIS_NANOS = 900_000_000L;
    private static final int MAX_SEGMENT_STEPS = 240;

    private enum Failure { UNREACHABLE, BLOCKED, TIMEOUT, TOO_LONG }

    private static final class StepFailure extends RuntimeException {
        final Failure kind;
        final String blocked;
        final Segment segment;
        final float fraction;
        boolean restart;

        StepFailure(Failure kind, String blocked, Segment segment, float fraction) {
            super(null, null, false, false);
            this.kind = kind;
            this.blocked = blocked;
            this.segment = segment;
            this.fraction = fraction;
        }
    }

    private record Segment(Integer index, Function<Float, Vector3f> position, Function<Float, Vector3f> direction,
                           Function<Float, Vector3f> legacyDirection, boolean strictPath, boolean strictEnd, float tolerance, Map<Joint, Float> from,
                           Map<Joint, Float> to, float[] startAngles) {
        boolean strict(float fraction) { return strictPath || strictEnd && fraction == 1; }

        void applyExtra(float fraction) {
            for (var entry : to.entrySet()) {
                float start = from.get(entry.getKey());
                entry.getKey().setAngle(start + (entry.getValue() - start) * fraction);
            }
        }
    }

    private final class Restore {
        private final float[] angles = JointMotion.angles(joints);
        private final Quaternionf[] rotations = joints.stream().map(joint -> joint.getChildNode() == null ? null
                : new Quaternionf(joint.getChildNode().getLocalRotation())).toArray(Quaternionf[]::new);

        void apply() {
            for (int i = 0; i < angles.length; i++) {
                joints.get(i).setAngle(angles[i]);
                if (rotations[i] != null) joints.get(i).getChildNode().getLocalRotation().set(rotations[i]);
            }
        }
    }

    private final EnvironmentMotionGuard guard = new EnvironmentMotionGuard();
    private float time;
    private MotionSequence motion;
    private long deadline, hardEnd, slowestCheck;
    private double checkRate;
    private List<TcpWaypoint> waypoints = List.of();
    private TcpPathOptions options;
    private Restore initial;
    private SceneNode root, tool;
    private List<Joint> joints, chain;
    private Vector3f offset, axis;
    private ArmKinematics arm;
    private Segment segment;
    private float worstOrientation, largestStep;
    private boolean legacy, jumped, drifted;

    public MotionSequence planTcpPath(SceneNode root, List<Joint> joints, SceneNode tool, Vector3f offset,
                                      Vector3f axis, List<TcpWaypoint> waypoints) {
        return planTcpPath(root, joints, tool, offset, axis, waypoints, TcpPathOptions.DEFAULT).sequence();
    }

    public TcpPathResult planTcpPath(SceneNode root, List<Joint> joints, SceneNode tool, Vector3f offset,
                                     Vector3f axis, List<TcpWaypoint> waypoints, TcpPathOptions options) {
        begin(root, joints, tool, offset, axis, options.timeBudgetMillis());
        for (int index = 0; index < waypoints.size(); index++) validateTargets(index, waypoints.get(index).jointTargets());
        this.waypoints = waypoints;
        this.options = options;
        initial = new Restore();
        try {
            return attempt(this::followWaypoints, initial::apply);
        } catch (StepFailure failure) {
            throw describe(failure);
        } finally {
            initial.apply();
        }
    }

    private <T> T attempt(Function<Boolean, T> plan, Runnable reset) {
        T found = null;
        StepFailure first = null;
        try {
            found = plan.apply(true);
            if (!jumped) return found;
        } catch (StepFailure failure) {
            if (!failure.restart) throw failure;
            first = failure;
        }
        reset.run();
        try {
            return plan.apply(false);
        } catch (StepFailure retry) {
            if (found != null) return found;
            throw retry.kind == Failure.TIMEOUT ? first : retry;
        } catch (PlanningException refused) {
            if (found != null) return found;
            throw refused;
        }
    }

    private boolean plans(int index, List<TcpWaypoint> replacement, TcpPathOptions changed, long until) {
        if (expired(until)) return false;
        List<TcpWaypoint> path = new ArrayList<>(waypoints.subList(0, index));
        path.addAll(replacement);
        initial.apply();
        TopDownPickPlanner trial = new TopDownPickPlanner();
        try {
            trial.begin(root, joints, tool, offset, axis, 1);
            trial.deadline = trial.hardEnd = until;
            trial.slowestCheck = slowestCheck;
            trial.checkRate = checkRate;
            trial.waypoints = path;
            trial.options = changed;
            trial.attempt(trial::followWaypoints, initial::apply);
            return true;
        } catch (StepFailure | PlanningException refused) {
            return false;
        } finally {
            initial.apply();
            slowestCheck = Math.max(slowestCheck, trial.slowestCheck);
        }
    }

    public Reachability checkReach(SceneNode root, List<Joint> joints, ReachRequest request) {
        begin(root, joints, request.tool(), request.offset(), request.axis(), request.timeBudgetMillis());
        hardEnd = Long.MAX_VALUE;
        validateTargets(null, request.jointTargets());
        Restore restore = new Restore();
        try {
            arm = new ArmKinematics(chain, tool, offset, axis);
            Vector3d target = new Vector3d(request.position()), desired = unit(request.direction());
            float tolerance = request.directionToleranceDegrees();
            String resting = poseCollision();
            request.jointTargets().forEach(Joint::setAngle);
            ArmKinematics.Solution chosen = null;
            String collision = null;
            int checks = 0;
            for (var solution : search(target, desired, tolerance, 40, deadline, ArmKinematics.angles(chain))) {
                if (chosen != null && (!solution.reached(tolerance) || checks >= 10 || System.nanoTime() > deadline)) break;
                arm.apply(chain, solution.angles());
                String hit = poseCollision(resting);
                checks++;
                if (chosen == null || hit == null) { chosen = solution; collision = hit; }
                if (hit == null || !solution.reached(tolerance)) break;
            }
            arm.apply(chain, chosen.angles());
            Map<String, Float> angles = new LinkedHashMap<>();
            for (Joint joint : joints) angles.put(joint.getId(), joint.getCurrentAngleRadians());
            return new Reachability(chosen.reached(tolerance), Collections.unmodifiableMap(angles), point(tool, offset),
                    axis == null ? null : direction(tool, axis), (float) chosen.positionError(),
                    desired == null ? null : (float) chosen.orientationError(), collision,
                    collision == null ? List.of() : Contact.parse(root, collision).blockedBy());
        } finally {
            restore.apply();
        }
    }

    private void begin(SceneNode root, List<Joint> joints, SceneNode tool, Vector3f offset, Vector3f axis, int budgetMillis) {
        deadline = System.nanoTime() + budgetMillis * 1_000_000L;
        hardEnd = deadline + DIAGNOSIS_NANOS;
        slowestCheck = 0;
        checkRate = 0;
        if (!offset.isFinite() || axis != null && (!axis.isFinite() || !Float.isFinite(axis.lengthSquared())
                || axis.lengthSquared() < .0001f)) throw PlanningException.invalid("Invalid tool calibration.");
        this.root = root;
        this.joints = joints;
        this.tool = tool;
        this.offset = offset;
        this.axis = axis;
        arm = null;
        segment = null;
        chain = new ArrayList<>();
        for (SceneNode node = tool; node != null; node = node.getParent()) {
            for (Joint joint : joints) {
                if (joint.getChildNode() == node && joint.getMotor() != null) chain.add(joint);
            }
        }
        if (chain.isEmpty()) throw PlanningException.invalid("Tool has no movable joints.");
    }

    private void validateTargets(Integer index, Map<Joint, Float> targets) {
        for (var entry : targets.entrySet()) {
            Joint joint = entry.getKey();
            if (!joints.contains(joint)) throw PlanningException.invalid(index, "Unknown joint in waypoint.");
            if (chain.contains(joint)) throw PlanningException.invalid(index, joint.getId()
                    + " moves the TCP and is solved from positions; set targets only for other joints such as jaws.");
            float angle = entry.getValue();
            if (!Float.isFinite(angle) || angle < joint.getMinLimit() - 1e-4f || angle > joint.getMaxLimit() + 1e-4f)
                throw PlanningException.invalid(index, "Target outside the limits of " + joint.getId());
        }
    }

    private void startMotion(String name, boolean useLegacy) {
        time = 0;
        motion = new MotionSequence(name, .01f, false);
        motion.setPathChecked(true);
        legacy = useLegacy;
        jumped = false;
        drifted = false;
        key(joints, 0);
    }

    private TcpPathResult followWaypoints(boolean useLegacy) {
        startMotion("MCP Cartesian trajectory", useLegacy);
        List<TcpPathResult.Waypoint> achieved = new ArrayList<>();
        Vector3f reference = axis == null ? null : direction(tool, axis);
        for (int index = 0; index < waypoints.size(); index++) {
            TcpWaypoint target = waypoints.get(index);
            PathMode mode = target.pathMode() == null ? options.pathMode() : target.pathMode();
            Vector3f from = point(tool, offset);
            Vector3f goal = target.position() == null ? new Vector3f(from) : target.position();
            boolean free = target.direction() == null && options.unrequestedDirection() == UnrequestedDirection.FREE;
            Vector3f facing = axis == null ? null : direction(tool, axis);
            Vector3f endDirection = target.direction() == null ? facing : target.direction();
            if (facing != null && (!endDirection.isFinite() || endDirection.lengthSquared() < 1e-8f))
                throw PlanningException.invalid(index, "A waypoint direction must be finite and nonzero.");
            if (target.direction() != null) reference = new Vector3f(target.direction());
            Vector3f held = reference;
            Quaternionf rotation = facing == null || free ? null : new Quaternionf().rotationTo(facing, endDirection);
            Map<Joint, Float> jointStart = new LinkedHashMap<>();
            float jointTravel = 0;
            for (var entry : target.jointTargets().entrySet()) {
                jointStart.put(entry.getKey(), entry.getKey().getCurrentAngleRadians());
                jointTravel = Math.max(jointTravel, Math.abs(entry.getValue() - entry.getKey().getCurrentAngleRadians()));
            }
            float length = from.distance(goal);
            if (!Float.isFinite(length)) throw PlanningException.invalid(index, "Invalid Cartesian path length.");
            boolean hold = options.unrequestedDirection() == UnrequestedDirection.HOLD;
            Function<Float, Vector3f> turning = f -> rotation == null ? null
                    : new Quaternionf().slerp(rotation, f).transform(new Vector3f(facing));
            segment = new Segment(index, f -> new Vector3f(from).lerp(goal, f),
                    target.direction() != null || rotation == null ? turning : f -> held, turning,
                    hold, target.direction() != null, options.directionToleranceDegrees(),
                    jointStart, target.jointTargets(), JointMotion.angles(joints));
            worstOrientation = 0;
            largestStep = 0;
            if (mode == PathMode.JOINT) {
                jointMove(segment);
            } else {
                float radians = rotation == null ? 0 : (float) Math.acos(Math.max(-1, Math.min(1, facing.dot(endDirection))));
                int steps = Math.max(1, Math.max((int) Math.ceil(length / .05f),
                        Math.max((int) Math.ceil(radians / .15f), (int) Math.ceil(jointTravel / .15f))));
                if (steps > MAX_SEGMENT_STEPS && ready()) {
                    steps = (int) Math.min(MAX_SEGMENT_STEPS + 1, Math.ceil(Math.max(length / Math.max(.05, arm.reach() / 100),
                            Math.max(radians, jointTravel) / .15)));
                    legacy = false;
                }
                if (steps > MAX_SEGMENT_STEPS) throw new StepFailure(Failure.TOO_LONG, null, segment, 1);
                follow(segment, steps);
            }
            Vector3f reached = point(tool, offset);
            Vector3f reachedDirection = axis == null ? null : direction(tool, axis);
            Float orientation = rotation == null ? null : degrees(reachedDirection, segment.direction().apply(1f));
            achieved.add(new TcpPathResult.Waypoint(index, mode, time, new Vector3f(goal), reached, reached.distance(goal),
                    reachedDirection, orientation, rotation == null ? null : worstOrientation,
                    (float) Math.toDegrees(largestStep)));
        }
        motion.setDurationSeconds(time);
        return new TcpPathResult(motion, achieved);
    }

    private void follow(Segment path, int steps) {
        segment = path;
        for (int i = 1; i <= steps; i++) step(path, (i - 1) / (float) steps, i / (float) steps, 0);
    }

    private void step(Segment path, float start, float fraction, int depth) {
        Vector3f target = path.position().apply(fraction);
        Vector3f desired = path.direction().apply(fraction), legacyDesired = path.legacyDirection().apply(fraction);
        float[] previous = JointMotion.angles(joints);
        String blocked = null;
        boolean reachedByLegacy = false;
        if (legacy) {
            path.applyExtra(fraction);
            reachedByLegacy = solve(chain, tool, offset, axis, target, legacyDesired, Math.min(LEGACY_TOLERANCE, path.tolerance()));
            checkDeadline();
            if (reachedByLegacy) {
                float[] next = JointMotion.angles(joints);
                blocked = check(previous, next);
                if (blocked == null) {
                    for (int i = 0; i < next.length; i++)
                        if (chain.contains(joints.get(i))) jumped |= Math.abs(next[i] - previous[i]) > MAX_STEP_JUMP;
                    commit(previous, desired);
                    drifted |= desired != null && degrees(direction(tool, axis), desired) > path.tolerance() + .1f;
                    return;
                }
            }
            setAngles(joints, previous);
            if (jumped || drifted) {
                StepFailure failure = failure(blocked, path, fraction);
                failure.restart = true;
                throw failure;
            }
            legacy = false;
        } else checkDeadline();
        if (!ready()) throw failure(blocked, path, fraction);

        boolean strict = path.strict(fraction);
        boolean discontinuous = false;
        double[] origin = ArmKinematics.angles(chain);
        Vector3d goal = new Vector3d(target), facing = unit(desired);
        List<double[]> tried = new ArrayList<>();
        if (blocked != null) {
            path.applyExtra(fraction);
            solve(chain, tool, offset, axis, target, legacyDesired, Math.min(LEGACY_TOLERANCE, path.tolerance()));
            tried.add(ArmKinematics.angles(chain));
        }
        Random random = new Random(17);
        for (int attempt = 0; attempt < 12 && tried.size() < 6; attempt++) {
            if (attempt > 0 && System.nanoTime() > deadline) break;
            boolean relaxed = !strict && attempt >= 6;
            var solution = arm.solve(attempt == 0 ? origin : arm.near(origin, .4, random), goal, relaxed ? null : facing, angleLimit(path));
            if (!solution.positionReached()) continue;
            if (strict && facing != null && solution.orientationError() > angleLimit(path)) continue;
            if (!continuous(origin, solution.angles(), goal)) { discontinuous = true; continue; }
            if (tried.stream().anyMatch(other -> ArmKinematics.distance(other, solution.angles()) < .01)) continue;
            tried.add(solution.angles());
            path.applyExtra(fraction);
            arm.apply(chain, solution.angles());
            if (!landed(target, strict ? desired : null, path.tolerance())) continue;
            String hit = check(previous, JointMotion.angles(joints));
            if (hit == null) {
                commit(previous, desired);
                return;
            }
            if (blocked == null) blocked = hit;
        }
        setAngles(joints, previous);
        if (blocked == null && discontinuous && depth < 4) {
            float middle = (start + fraction) / 2;
            step(path, start, middle, depth + 1);
            step(path, middle, fraction, depth + 1);
            return;
        }
        throw failure(blocked, path, fraction);
    }

    private boolean ready() {
        if (arm != null) return true;
        try {
            arm = new ArmKinematics(chain, tool, offset, axis);
            return true;
        } catch (PlanningException unsupported) {
            return false;
        }
    }

    private static StepFailure failure(String blocked, Segment path, float fraction) {
        return new StepFailure(blocked == null ? Failure.UNREACHABLE : Failure.BLOCKED, blocked, path, fraction);
    }

    private static double angleLimit(Segment path) { return path.tolerance() >= 180 ? 180.1 : Math.max(path.tolerance() - .02, path.tolerance() * .9); }

    private boolean landed(Vector3f target, Vector3f desired, float tolerance) {
        return point(tool, offset).distance(target) <= .0015f
                && (desired == null || degrees(direction(tool, axis), desired) <= tolerance);
    }

    private boolean continuous(double[] from, double[] to, Vector3d goal) {
        if (ArmKinematics.distance(from, to) > MAX_STEP_JUMP) return false;
        double[] middle = new double[from.length];
        for (int i = 0; i < middle.length; i++) middle[i] = (from[i] + to[i]) / 2;
        Vector3d start = arm.position(from), line = goal.sub(start, new Vector3d()), at = arm.position(middle).sub(start);
        double length = line.length();
        if (length > 1e-9) at.fma(-Math.clamp(at.dot(line) / (length * length), 0, 1), line);
        return at.length() <= Math.max(Math.max(.0015, .003 * arm.reach()), .05 * length);
    }

    private void commit(float[] previous, Vector3f desired) {
        float duration = .03f;
        for (int i = 0; i < joints.size(); i++) {
            float travel = Math.abs(joints.get(i).getCurrentAngleRadians() - previous[i]);
            duration = Math.max(duration, 1.5f * travel / Math.max(.01f, joints.get(i).getMaxSpeed() * joints.get(i).getTargetSpeedRatio()));
            if (chain.contains(joints.get(i))) largestStep = Math.max(largestStep, travel);
        }
        time += duration;
        key(joints, time);
        if (desired != null) worstOrientation = Math.max(worstOrientation, degrees(direction(tool, axis), desired));
    }

    private void jointMove(Segment path) {
        checkDeadline();
        if (!ready()) throw failure(null, path, 1);
        Vector3f target = path.position().apply(1f), desired = path.direction().apply(1f);
        boolean strict = path.strict(1);
        String blocked = null;
        int tried = 0;
        var ranked = search(new Vector3d(target), unit(desired), angleLimit(path), 48, deadline, ArmKinematics.angles(chain));
        if (!strict && desired != null) {
            ranked = new ArrayList<>(ranked.stream().filter(ArmKinematics.Solution::positionReached).limit(10).toList());
            ranked.addAll(search(new Vector3d(target), null, angleLimit(path), 48, deadline, ArmKinematics.angles(chain)));
        }
        for (var solution : ranked) {
            if (!solution.positionReached() || strict && !solution.reached(angleLimit(path)) || tried == 20) break;
            if (tried > 0 && System.nanoTime() > deadline) break;
            tried++;
            path.applyExtra(1);
            arm.apply(chain, solution.angles());
            boolean landed = landed(target, strict ? desired : null, path.tolerance());
            float[] end = JointMotion.angles(joints);
            setAngles(joints, path.startAngles());
            if (!landed) continue;
            String hit = jointPathCollision(path.startAngles(), end, deadline);
            if (hit == null) {
                int steps = jointSteps(path.startAngles(), end);
                for (int i = 1; i <= steps; i++) {
                    float[] previous = JointMotion.angles(joints);
                    setAngles(joints, between(path.startAngles(), end, i / (float) steps));
                    commit(previous, null);
                }
                if (desired != null) worstOrientation = degrees(direction(tool, axis), desired);
                return;
            }
            if (blocked == null) blocked = hit;
        }
        throw TIMED_OUT.equals(blocked) ? new StepFailure(Failure.TIMEOUT, null, path, 1) : failure(blocked, path, 1);
    }

    private String jointPathCollision(float[] from, float[] to, long until) {
        int steps = jointSteps(from, to);
        float[] previous = from;
        for (int i = 1; i <= steps; i++) {
            if (expired(until)) return TIMED_OUT;
            float[] next = between(from, to, i / (float) steps);
            String hit = check(previous, next);
            if (hit != null) return hit;
            previous = next;
        }
        return null;
    }

    private static int jointSteps(float[] from, float[] to) {
        float most = 0;
        for (int i = 0; i < from.length; i++) most = Math.max(most, Math.abs(to[i] - from[i]));
        return Math.max(1, (int) Math.ceil(most / .1f));
    }

    private static float[] between(float[] from, float[] to, float fraction) {
        if (fraction == 1) return to.clone();
        float[] angles = new float[from.length];
        for (int i = 0; i < angles.length; i++) angles[i] = from[i] + (to[i] - from[i]) * fraction;
        return angles;
    }

    private List<ArmKinematics.Solution> search(Vector3d target, Vector3d desired, double tolerance, int randomSeeds,
                                                long until, double[]... seeds) {
        Random random = new Random(29);
        List<ArmKinematics.Solution> found = new ArrayList<>();
        for (int i = 0; i < seeds.length + randomSeeds; i++) {
            if (i > 0 && System.nanoTime() > until) break;
            var solution = arm.solve(i < seeds.length ? seeds[i] : arm.randomSeed(random), target, desired, tolerance);
            if (found.stream().noneMatch(other -> ArmKinematics.distance(other.angles(), solution.angles()) < .02)) found.add(solution);
        }
        found.sort(Comparator.comparingDouble((ArmKinematics.Solution s) -> s.positionReached() ? 0 : s.positionError())
                .thenComparingDouble(s -> s.reached(tolerance) ? 0 : s.orientationError())
                .thenComparingDouble(s -> ArmKinematics.distance(s.angles(), seeds[0])));
        return found;
    }

    private String check(float[] from, float[] to) {
        long start = System.nanoTime();
        float travel = .002f;
        for (int i = 0; i < from.length; i++) travel += Math.abs(to[i] - from[i]);
        if (start + Math.max(slowestCheck, (long) (checkRate * travel)) > hardEnd)
            throw new StepFailure(Failure.TIMEOUT, null, segment, 0);
        String hit = guard.validateStep(root, joints, from, to);
        long spent = System.nanoTime() - start;
        slowestCheck = Math.max(slowestCheck * 3 / 4, spent);
        checkRate = Math.max(checkRate * .9, spent / travel);
        return hit;
    }

    private boolean expired(long until) { return System.nanoTime() + slowestCheck > until; }

    private ArmKinematics.Solution nearest(Vector3f target, Vector3d wanted, double tolerance, long until, double[] seed) {
        Vector3d goal = new Vector3d(target);
        var best = search(goal, wanted, tolerance, 30, until, seed).getFirst();
        if (best.positionReached() || wanted == null) return best;
        var anyDirection = search(goal, null, tolerance, 30, until, seed).getFirst();
        return anyDirection.positionError() < best.positionError() ? arm.rate(anyDirection, goal, wanted) : best;
    }

    private String poseCollision() {
        long start = System.nanoTime();
        String hit = guard.collisionAtPose(root, joints);
        slowestCheck = Math.max(slowestCheck, System.nanoTime() - start);
        if (hit != null) return hit;
        float[] pose = JointMotion.angles(joints);
        int base = joints.indexOf(chain.getLast());
        for (float nudge : new float[]{.002f, -.002f}) {
            float[] from = pose.clone();
            from[base] += nudge;
            hit = check(from, pose);
            if (hit != null && hit.endsWith(Contact.GROUND)) return hit;
        }
        return null;
    }

    private String poseCollision(String resting) {
        String hit = poseCollision();
        return hit != null && hit.equals(resting) && hit.endsWith(Contact.GROUND) ? null : hit;
    }

    private long diagnosisEnd() {
        long now = System.nanoTime();
        return Math.min(now + FAST_DIAGNOSIS_NANOS, deadline + DIAGNOSIS_NANOS);
    }

    private PlanningException describe(StepFailure failure) {
        long until = diagnosisEnd();
        if (failure.kind == Failure.TIMEOUT) return describeTimeout(failure);
        hardEnd = Long.MAX_VALUE;
        Segment path = failure.segment;
        setAngles(joints, path.startAngles());
        try {
            if (ready()) return failure.kind == Failure.BLOCKED ? describeBlocked(failure, until)
                    : describeUnreachable(failure, until);
        } catch (RuntimeException ignored) { }
        boolean blocked = failure.kind == Failure.BLOCKED;
        Contact contact = blocked ? Contact.parse(root, failure.blocked) : new Contact(null, null);
        return new PlanningException(blocked ? Reason.BLOCKED : failure.kind == Failure.TOO_LONG ? Reason.INVALID : Reason.UNREACHABLE_POSITION,
                (blocked ? "Cartesian path blocked: " + failure.blocked : failure.kind == Failure.TOO_LONG ? TOO_LONG : UNREACHABLE) + where(path.index()),
                new PlanningException.Details(path.index(), path.position().apply(1f), null, path.position().apply(failure.fraction),
                        null, null, contact.blockedBy(), contact.part(), null));
    }

    private PlanningException describeTimeout(StepFailure failure) {
        Integer index = failure.segment == null ? null : failure.segment.index();
        String suggestion = index == null ? null : index > 0
                ? "The first " + index + " of " + waypoints.size() + " waypoints were planned in time; send those as one move and the rest as another."
                : "Not even the first waypoint was planned in time; add a closer intermediate waypoint and send fewer waypoints.";
        return new PlanningException(Reason.TIMEOUT, TIMED_OUT + where(index) + (suggestion == null ? "" : " " + suggestion),
                new PlanningException.Details(index, failure.segment == null ? null : failure.segment.position().apply(1f),
                        null, null, null, null, null, null, suggestion));
    }

    private static String where(Integer index) { return index == null ? "" : " Waypoint " + index + " (0-based)."; }

    private static String advice(Integer index, String suggestion) {
        return suggestion != null ? " " + suggestion : index == null ? "" : " No alternative could be verified in the time available.";
    }

    private final class Advisor {
        private final Segment path;
        private final TcpWaypoint waypoint;
        private final long until;
        private final boolean joint;
        private String found;

        Advisor(Segment path, long until) {
            this.path = path;
            this.until = until;
            waypoint = path.index() == null ? null : waypoints.get(path.index());
            joint = waypoint != null && (waypoint.pathMode() == null ? options.pathMode() : waypoint.pathMode()) == PathMode.JOINT;
        }

        boolean open() { return waypoint != null && found == null && !expired(until); }

        private boolean accept(List<TcpWaypoint> replacement, TcpPathOptions changed, String text) {
            if (!open() || !plans(path.index(), replacement, changed, until)) return false;
            found = text;
            return true;
        }

        void vary(Vector3f position, Vector3f direction, TcpPathOptions changed, String text, boolean sameModeToo, boolean jointToo) {
            if (!open()) return;
            if (sameModeToo && accept(List.of(new TcpWaypoint(position, direction, waypoint.jointTargets(), waypoint.pathMode())),
                    changed, text + ".")) return;
            if (jointToo && !joint) accept(List.of(new TcpWaypoint(position, direction, waypoint.jointTargets(), PathMode.JOINT)),
                    changed, text + " and use a joint path for this waypoint (path_mode joint).");
        }

        void jointPath() {
            if (!joint && open()) accept(List.of(new TcpWaypoint(waypoint.position(), waypoint.direction(), waypoint.jointTargets(), PathMode.JOINT)),
                    options, "Use a joint path for this waypoint (path_mode joint).");
        }

        void position(Vector3f position, String text) { vary(position, waypoint.direction(), options, text, true, true); }

        void tolerance(double error, boolean sameMode, boolean jointToo) {
            int degrees = (int) Math.min(180, Math.ceil(error + .1));
            if (open() && degrees > options.directionToleranceDegrees()) vary(waypoint.position(), waypoint.direction(), options.withDirectionTolerance(degrees),
                    "Allow a direction tolerance of at least " + degrees + " degrees (direction_tolerance_degrees)", sameMode, jointToo);
        }

        void withoutDirection(Vector3f position, String text) {
            if (!open() || waypoint.direction() == null && options.unrequestedDirection() != UnrequestedDirection.HOLD) return;
            boolean hold = options.unrequestedDirection() == UnrequestedDirection.HOLD;
            String how = (waypoint.direction() == null ? "" : " without a direction") + (hold ? " with unrequested_direction best_effort" : "");
            vary(position, null, hold ? options.withUnrequestedDirection(UnrequestedDirection.BEST_EFFORT) : options, text + how, true, true);
        }

        void detour(Vector3f via) {
            if (via == null || !open()) return;
            TcpWaypoint through = new TcpWaypoint(via, null, Map.of(), PathMode.JOINT);
            TcpWaypoint end = new TcpWaypoint(waypoint.position(), waypoint.direction(), waypoint.jointTargets(), PathMode.JOINT);
            accept(List.of(through, end), options, "Add an intermediate waypoint at " + text(via)
                    + " and use joint paths for both (path_mode joint); a collision-free joint path was found through " + text(via) + ".");
        }
    }

    private PlanningException describeUnreachable(StepFailure failure, long until) {
        Segment path = failure.segment;
        boolean tooLong = failure.kind == Failure.TOO_LONG;
        Vector3f goal = path.position().apply(1f), stopped = path.position().apply(failure.fraction);
        Vector3d wanted = path.strict(1) ? unit(path.direction().apply(1f)) : null;
        double tolerance = angleLimit(path);
        double[] here = ArmKinematics.angles(chain);
        var end = nearest(goal, wanted, tolerance, System.nanoTime() + (until - System.nanoTime()) / 4, here);
        Vector3f closest = new Vector3f(end.position());
        Advisor advisor = new Advisor(path, until);
        Reason reason;
        String explanation;
        float orientation = (float) end.orientationError();
        if (!end.positionReached()) {
            reason = Reason.UNREACHABLE_POSITION;
            explanation = "Position " + text(goal) + " is out of reach; the nearest point found is " + text(closest)
                    + ", " + number(end.positionError()) + " away.";
            Vector3f base = chain.getLast().getChildNode().getWorldTransform().getTranslation(new Vector3f());
            Vector3f[] inside = new Vector3f[3];
            for (int i = 0; i < inside.length; i++) inside[i] = rounded(new Vector3f(closest).lerp(base, new float[]{0, .03f, .1f}[i]));
            if (advisor.waypoint != null) {
                for (Vector3f point : inside) advisor.position(point, "Move the waypoint to " + text(point));
                for (Vector3f point : inside) advisor.withoutDirection(point, "Move the waypoint to " + text(point));
            }
        } else if (tooLong) {
            reason = Reason.INVALID;
            explanation = "The line from " + text(path.position().apply(0f)) + " to " + text(goal) + " needs more than "
                    + MAX_SEGMENT_STEPS + " planning steps.";
            advisor.jointPath();
        } else if (wanted != null && !end.reached(tolerance)) {
            reason = Reason.UNREACHABLE_ORIENTATION;
            explanation = "Position " + text(goal) + " is reachable, but the closest tool direction found there is "
                    + number(orientation) + " degrees off the "
                    + (path.strictEnd() ? "requested one" : "last requested or initial direction, which is held because none was requested") + ".";
            Vector3f near = rounded(new Vector3f(end.direction()));
            if (!path.strictEnd() && advisor.waypoint != null) advisor.withoutDirection(goal, "Send this waypoint");
            advisor.tolerance(orientation, true, false);
            if (advisor.waypoint != null) {
                advisor.vary(goal, near, options, "Request direction " + text(near) + " at this position", true, false);
                advisor.tolerance(orientation, false, true);
                advisor.vary(goal, near, options, "Request direction " + text(near) + " at this position", false, true);
                advisor.withoutDirection(goal, "Send this waypoint");
            }
        } else {
            Vector3d onLine = unit(path.strict(failure.fraction) ? path.direction().apply(failure.fraction) : null);
            var middle = nearest(stopped, onLine, tolerance, System.nanoTime() + (until - System.nanoTime()) / 4, here);
            reason = !middle.positionReached() || onLine == null ? Reason.UNREACHABLE_POSITION : Reason.UNREACHABLE_ORIENTATION;
            if (middle.positionReached()) orientation = (float) middle.orientationError();
            explanation = "The waypoint itself is reachable, but the straight line to it fails at " + text(stopped) + ": "
                    + (!middle.positionReached() ? "that point is out of reach by " + number(middle.positionError()) + "."
                    : !middle.reached(tolerance) ? "the tool direction there is off by at least " + number(orientation) + " degrees."
                    : "no continuous arm motion was found through that point.");
            advisor.jointPath();
            if (middle.positionReached() && !middle.reached(tolerance)) advisor.tolerance(orientation, true, true);
            if (advisor.waypoint != null) advisor.withoutDirection(goal, "Send this waypoint");
            if (advisor.open()) advisor.detour(clearDetour(path, stopped, goal, wanted, tolerance, until));
        }
        return new PlanningException(reason, (tooLong ? TOO_LONG : UNREACHABLE) + where(path.index()) + " " + explanation
                + advice(path.index(), advisor.found),
                new PlanningException.Details(path.index(), goal, closest, stopped, (float) end.positionError(),
                        wanted == null && reason != Reason.UNREACHABLE_ORIENTATION ? null : orientation, null, null, advisor.found));
    }

    private PlanningException describeBlocked(StepFailure failure, long until) {
        Segment path = failure.segment;
        Vector3f goal = path.position().apply(1f), stopped = path.position().apply(failure.fraction);
        Contact contact = Contact.parse(root, failure.blocked);
        Vector3d wanted = path.strict(1) ? unit(path.direction().apply(1f)) : null;
        double tolerance = angleLimit(path);
        Advisor advisor = new Advisor(path, until);
        String fact = "";
        Vector3f clear = null;
        boolean goalFree = freePose(goal, wanted, tolerance, path, until) != null;
        if (goalFree) {
            fact = " The waypoint itself is collision-free, but the way to it is not.";
            advisor.jointPath();
            if (advisor.open()) advisor.detour(clearDetour(path, stopped, goal, wanted, tolerance, until));
            if (advisor.waypoint != null) advisor.withoutDirection(goal, "Send this waypoint");
        } else {
            clear = clearPointAbove(goal, wanted, tolerance, path, until);
            if (clear != null) {
                fact = " At this point the lowest collision-free TCP height found" + (wanted == null ? "" : " with this tool direction")
                        + " is y=" + number(clear.y) + ".";
                for (double rise : new double[]{0, .03, .1}) if (advisor.waypoint != null) {
                    Vector3f raised = new Vector3f(clear.x, roundUp(clear.y + rise * arm.reach() - 1e-6), clear.z);
                    advisor.position(raised, "Raise the waypoint to y=" + number(raised.y));
                    if (rise == 0 && advisor.open()) {
                        Vector3f end = raised;
                        TcpWaypoint lifted = advisor.waypoint;
                        Vector3f via = clearDetour(path, stopped, end, wanted, tolerance, until);
                        if (via != null) advisor.accept(List.of(new TcpWaypoint(via, null, Map.of(), PathMode.JOINT),
                                new TcpWaypoint(end, lifted.direction(), lifted.jointTargets(), PathMode.JOINT)), options,
                                "Raise the waypoint to y=" + number(end.y) + ", add an intermediate waypoint at " + text(via)
                                        + " and use joint paths for both (path_mode joint).");
                    }
                }
            }
            var other = wanted == null || path.index() != null && !advisor.open() ? null : freePose(goal, null, 180, path, until);
            if (other != null) {
                Vector3f free = rounded(new Vector3f(other.direction()));
                if (clear == null) fact = " The position is collision-free with tool direction " + text(free) + ".";
                if (advisor.waypoint != null) {
                    advisor.vary(goal, free, options, "Request direction " + text(free) + " at this position", true, true);
                    advisor.withoutDirection(goal, "Send this waypoint");
                }
            }
            if (fact.isEmpty()) fact = " No collision-free pose was found at or above this waypoint in the time available.";
        }
        return new PlanningException(Reason.BLOCKED, "Cartesian path blocked: " + failure.blocked + where(path.index())
                + " Contact occurs with the TCP near " + text(stopped) + "." + fact + advice(path.index(), advisor.found),
                new PlanningException.Details(path.index(), goal, clear, stopped,
                        clear == null ? null : clear.distance(goal), null, contact.blockedBy(), contact.part(), advisor.found));
    }

    private static Vector3f rounded(Vector3f value) {
        return new Vector3f(Float.parseFloat(number(value.x)), Float.parseFloat(number(value.y)), Float.parseFloat(number(value.z)));
    }

    private Vector3f clearPointAbove(Vector3f from, Vector3d wanted, double tolerance, Segment path, long until) {
        float low = from.y, high = Float.NaN;
        for (double rise = .01 * arm.reach(); rise < .7 * arm.reach() && !expired(until); rise *= 1.8) {
            float height = roundUp(from.y + rise);
            if (freePose(new Vector3f(from.x, height, from.z), wanted, tolerance, path, until) != null) { high = height; break; }
            low = height;
        }
        if (Float.isNaN(high)) return null;
        while (high - low > .002f && !expired(until)) {
            float height = roundUp((low + high) / 2);
            if (height >= high) break;
            if (freePose(new Vector3f(from.x, height, from.z), wanted, tolerance, path, until) != null) high = height;
            else low = height;
        }
        return new Vector3f(from.x, high, from.z);
    }

    private static float roundUp(double value) { return (float) (Math.ceil(value * 1000) / 1000); }

    private ArmKinematics.Solution freePose(Vector3f target, Vector3d wanted, double tolerance, Segment path, long until) {
        if (expired(until)) return null;
        setAngles(joints, path.startAngles());
        path.applyExtra(1);
        int checks = 0;
        for (var solution : search(new Vector3d(target), wanted, tolerance, 10, until, ArmKinematics.angles(chain))) {
            if (!solution.reached(tolerance) || checks++ == 5 || expired(until)) return null;
            arm.apply(chain, solution.angles());
            if (poseCollision() == null) return solution;
        }
        return null;
    }

    private Vector3f clearDetour(Segment path, Vector3f stopped, Vector3f goal, Vector3d wanted, double tolerance, long until) {
        Vector3d held = path.strictPath() ? unit(path.direction().apply(0f)) : null;
        for (double rise = .1 * arm.reach(); rise < .7 * arm.reach() && !expired(until); rise *= 1.6) {
            Vector3f via = new Vector3f(stopped.x, roundUp(stopped.y + rise), stopped.z);
            float[] middle = clearJointEnd(path, path.startAngles(), via, held, tolerance, until);
            if (middle != null && clearJointEnd(path, middle, goal, wanted, tolerance, until) != null) return via;
        }
        return null;
    }

    private float[] clearJointEnd(Segment path, float[] start, Vector3f goal, Vector3d wanted, double tolerance, long until) {
        setAngles(joints, start);
        int tried = 0;
        for (var solution : search(new Vector3d(goal), wanted, tolerance, 48, until, ArmKinematics.angles(chain))) {
            if (!solution.reached(tolerance) || tried++ == 10 || expired(until)) return null;
            path.applyExtra(1);
            arm.apply(chain, solution.angles());
            float[] end = JointMotion.angles(joints);
            setAngles(joints, start);
            if (jointPathCollision(start, end, until) == null) return end;
        }
        return null;
    }

    private record Contact(String part, List<String> blockedBy) {
        static final String GROUND = " intersects the ground.";

        static Contact parse(SceneNode root, String message) {
            if (message.endsWith(GROUND)) return new Contact(message.substring(0, message.length() - GROUND.length()), List.of("ground"));
            String separator = " intersects ";
            for (int at = message.indexOf(separator); at >= 0; at = message.indexOf(separator, at + 1)) {
                String first = message.substring(0, at), second = message.substring(at + separator.length());
                if (second.endsWith(".")) second = second.substring(0, second.length() - 1);
                SceneNode a = find(root, first), b = find(root, second);
                if (a == null || b == null) continue;
                List<String> objects = new ArrayList<>();
                for (SceneNode node : List.of(a, b))
                    if (node.getEnvironmentObject() != null) objects.add(node.getEnvironmentObject().getId());
                return new Contact(a.getEnvironmentObject() == null ? first : b.getEnvironmentObject() == null ? second : null,
                        List.copyOf(objects));
            }
            return new Contact(null, List.of());
        }

        private static SceneNode find(SceneNode node, String id) {
            if (id.equals(node.getId())) return node;
            for (SceneNode child : node.getChildren()) {
                SceneNode found = find(child, id);
                if (found != null) return found;
            }
            return null;
        }
    }

    private static void setAngles(List<Joint> joints, float[] angles) {
        for (int i = 0; i < angles.length; i++) joints.get(i).setAngle(angles[i]);
    }

    private static Vector3d unit(Vector3f value) { return value == null ? null : new Vector3d(value).normalize(); }

    private static float degrees(Vector3f a, Vector3f b) { return (float) Math.toDegrees(new Vector3d(a).angle(new Vector3d(b))); }

    private static String text(Vector3f value) {
        return "(" + number(value.x) + ", " + number(value.y) + ", " + number(value.z) + ")";
    }

    private static String number(double value) {
        String text = String.format(Locale.ROOT, "%.3f", value);
        return text.equals("-0.000") ? "0.000" : text;
    }

    private void checkDeadline() {
        if (System.nanoTime() > deadline) throw new StepFailure(Failure.TIMEOUT, null, segment, 0);
    }

    public Plan plan(SceneNode root, List<Joint> joints, String objectId, String toolId,
                     Vector3f offset, Vector3f axis, float clearance, float lift) {
        if (!offset.isFinite() || !axis.isFinite() || !Float.isFinite(axis.lengthSquared()) || axis.lengthSquared() < .0001f
                || !Float.isFinite(clearance) || clearance <= .01f || !Float.isFinite(lift) || lift <= 0)
            throw PlanningException.invalid("Finite TCP offset, nonzero local approach axis, clearance > .01 and positive lift are required.");
        SceneNode object = ObjectInteractionController.findNode(root, objectId);
        SceneNode tool = ObjectInteractionController.findNode(root, toolId);
        if (object == null || !ObjectInteractionController.objects(root).contains(object)) throw PlanningException.invalid("Object must be a free environment object.");
        for (SceneNode ancestor = object.getParent(); ancestor != null && ancestor != root; ancestor = ancestor.getParent())
            if (ancestor.isRobotPart()) throw PlanningException.invalid("Object is already attached to the robot; release it before planning another pick.");
        if (tool == null || tool == root || !tool.isRobotPart()) throw PlanningException.invalid("Invalid robot tool.");
        begin(root, joints, tool, offset, new Vector3f(axis).normalize(), TcpPathOptions.MAX_TIME_BUDGET_MILLIS);
        Vector3f approach = this.axis;
        Vector3f startDirection = direction(tool, approach);
        Vector3f down = new Vector3f(0, -1, 0);
        Vector3f startPoint = point(tool, offset);
        var bounds = ObjectInteractionController.objectBounds(object);
        Vector3f contact = bounds.getCenter();
        contact.y = bounds.getMax().y + .001f;
        Vector3f hover = new Vector3f(contact).add(0, clearance, 0);
        Matrix4f objectPose = object.getWorldTransform();
        SceneNode parent = object.getParent();
        int childIndex = parent.indexOfChild(object);
        Vector3f savedPosition = new Vector3f(object.getLocalPosition());
        Vector3f savedScale = new Vector3f(object.getLocalScale());
        Quaternionf savedRotation = new Quaternionf(object.getLocalRotation());
        initial = new Restore();
        Runnable reset = () -> {
            if (object.getParent() != parent) {
                object.getParent().removeChild(object);
                parent.addChild(childIndex, object);
            }
            object.getLocalPosition().set(savedPosition);
            object.getLocalRotation().set(savedRotation);
            object.getLocalScale().set(savedScale);
            initial.apply();
        };
        try {
            return attempt(useLegacy -> {
                startMotion("Top-down pick: " + objectId, useLegacy);
                follow(phase(f -> new Vector3f(startPoint).lerp(hover, f), f -> startDirection), 12);
                float rotate = time;
                Quaternionf turn = new Quaternionf().rotationTo(startDirection, down);
                follow(phase(f -> hover, f -> new Quaternionf().slerp(turn, f).transform(new Vector3f(startDirection))), 12);
                float descend = time;
                follow(phase(f -> new Vector3f(hover).lerp(contact, f), f -> down), 16);
                float capture = time;
                ObjectInteractionController verification = new ObjectInteractionController();
                try {
                    verification.captureAtContact(root, joints, object, tool, offset);
                } catch (IllegalArgumentException refused) {
                    throw PlanningException.invalid(refused.getMessage());
                }
                follow(phase(f -> new Vector3f(contact).add(0, lift * f, 0), f -> down), 16);
                motion.setDurationSeconds(time);
                return new Plan(motion, rotate, descend, capture, object, tool, new Vector3f(offset), approach,
                        objectPose, bounds.getCenter().y, lift);
            }, reset);
        } catch (StepFailure failure) {
            throw describe(failure);
        } finally {
            reset.run();
        }
    }

    private Segment phase(Function<Float, Vector3f> position, Function<Float, Vector3f> direction) {
        return new Segment(null, position, direction, direction, true, true, LEGACY_TOLERANCE, Map.of(), Map.of(), JointMotion.angles(joints));
    }

    private void key(List<Joint> joints, float at) {
        Keyframe key = new Keyframe(at);
        for (Joint joint : joints) key.addJointAngle(joint.getId(), (float) Math.toDegrees(joint.getCurrentAngleRadians()));
        motion.addKeyframe(key);
    }

    private boolean solve(List<Joint> chain, SceneNode tool, Vector3f offset, Vector3f axis, Vector3f target,
                          Vector3f desiredAxis, float toleranceDegrees) {
        for (int iteration = 0; iteration < 220; iteration++) {
            checkDeadline();
            Vector3f p = point(tool, offset), d = axis == null ? new Vector3f() : direction(tool, axis);
            if (p.distance(target) <= .0015f && (desiredAxis == null || d.dot(desiredAxis) >= (float) Math.cos(Math.toRadians(toleranceDegrees)))) return true;
            Vector3f directionError = desiredAxis == null ? new Vector3f() : new Vector3f(desiredAxis).sub(d).mul(.2f);
            double[] error = {target.x-p.x, target.y-p.y, target.z-p.z,
                    directionError.x, directionError.y, directionError.z};
            double[][] jacobian = new double[6][chain.size()];
            for (int j = 0; j < chain.size(); j++) {
                Joint joint = chain.get(j);
                float angle = joint.getCurrentAngleRadians();
                joint.setAngle(angle + .001f);
                Vector3f dp = point(tool, offset).sub(p).div(.001f);
                Vector3f dd = axis == null ? new Vector3f() : direction(tool, axis).sub(d).div(.001f).mul(.2f);
                joint.setAngle(angle);
                jacobian[0][j]=dp.x; jacobian[1][j]=dp.y; jacobian[2][j]=dp.z;
                jacobian[3][j]=dd.x; jacobian[4][j]=dd.y; jacobian[5][j]=dd.z;
            }
            double[][] system = new double[6][7];
            for (int row=0; row<6; row++) {
                for (int col=0; col<6; col++) {
                    for (int j=0; j<chain.size(); j++) system[row][col] += jacobian[row][j]*jacobian[col][j];
                    if (row==col) system[row][col] += .0001;
                }
                system[row][6] = error[row];
            }
            for (int col=0; col<6; col++) {
                int pivot=col;
                for (int row=col+1; row<6; row++) if (Math.abs(system[row][col])>Math.abs(system[pivot][col])) pivot=row;
                double[] swap=system[col]; system[col]=system[pivot]; system[pivot]=swap;
                double divisor=system[col][col];
                for (int k=col; k<=6; k++) system[col][k]/=divisor;
                for (int row=0; row<6; row++) if (row!=col) {
                    double factor=system[row][col];
                    for (int k=col; k<=6; k++) system[row][k]-=factor*system[col][k];
                }
            }
            for (int j=0; j<chain.size(); j++) {
                double delta=0;
                for (int row=0; row<6; row++) delta+=jacobian[row][j]*system[row][6];
                Joint joint=chain.get(j);
                float next=joint.getCurrentAngleRadians()+(float)Math.max(-.15,Math.min(.15,delta));
                joint.setAngle(Math.max(joint.getMinLimit(),Math.min(joint.getMaxLimit(),next)));
            }
        }
        return false;
    }

    public static Vector3f point(SceneNode tool, Vector3f offset) { return tool.getWorldTransform().transformPosition(new Vector3f(offset)); }
    public static Vector3f direction(SceneNode tool, Vector3f axis) { return tool.getWorldTransform().transformDirection(new Vector3f(axis)).normalize(); }
}
