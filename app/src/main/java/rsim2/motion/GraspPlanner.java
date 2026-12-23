package rsim2.motion;

import org.joml.Matrix4f;
import org.joml.Quaternionf;
import org.joml.Vector3f;
import rsim2.collision.AABB;
import rsim2.collision.EnvironmentMotionGuard;
import rsim2.collision.GraspZone;
import rsim2.motion.PlanningException.Reason;
import rsim2.scene.*;

import java.util.*;

public final class GraspPlanner {
    public enum Approach { AUTO, TOP, SIDE }

    public static final int DEFAULT_BUDGET_MILLIS = 2200;

    public record GraspRequest(SceneNode object, SceneNode tool, Approach approach, Float liftDistance, boolean physics,
                               int budgetMillis) {}

    public record GraspPlan(MotionSequence sequence, SceneNode object, SceneNode tool, Vector3f graspPoint,
                            float closeTime, float gripTime, float liftDistance, float tiltDegrees, float objectWidth,
                            int candidates, int pathsTried) {}

    /** jawAngles holds the real jaw angles; a jaw squeezing an object is commanded further than it can go. */
    public record PlaceRequest(SceneNode object, SceneNode tool, Vector3f position, SceneNode support, Float yawRadians,
                               Float retreat, boolean physics, Map<Joint, Float> jawAngles, int budgetMillis) {}

    public record PlacePlan(MotionSequence sequence, SceneNode object, SceneNode tool, Vector3f position, SceneNode support,
                            float openTime, float releasedTime, boolean jawRelease, float tiltDegrees, float tolerance,
                            int candidates, int pathsTried) {}

    private static final float MAX_EJECT_DEGREES = 66, SHRINK = .98f;
    private static final double MAX_JUMP = .6;
    private static final String GROUND = "ground";

    private record Obstacle(SceneNode node, HullSet hulls) {}
    private record Candidate(Quaternionf rotation, GripperModel.Fit fit, float tilt, float width, double cost) {}
    private record Pose(double[] angles, Quaternionf rotation, GripperModel.Fit fit, Matrix4f tool, Vector3f point, float sideGap) {}
    private record Key(float[] angles, float slow, boolean rest) {}

    private SceneNode root;
    private List<Joint> joints;
    private boolean physics;
    private long deadline;
    private PoseSolver solver;
    private GripperModel gripper;
    private float length;
    private float[] start;
    private final EnvironmentMotionGuard guard = new EnvironmentMotionGuard();
    private final List<Obstacle> obstacles = new ArrayList<>();
    private final Map<String, Integer> blockers = new LinkedHashMap<>();
    private final Random random = new Random(11);
    private String lastHit;
    private SceneNode tool;
    private float[] initial;
    private float graspedLift;
    private double nearestError;

    public static GraspZone zone(SceneNode root, List<Joint> joints, SceneNode tool) {
        List<GraspZone> zones = GraspZone.find(root, joints);
        if (zones.isEmpty())
            throw PlanningException.invalid("The robot has no gripper with moving jaws. Use pick_object_top_down or capture_object instead.");
        if (tool == null) {
            if (zones.size() == 1) return zones.getFirst();
            throw PlanningException.invalid("Several grippers found; set tool to one of: "
                    + String.join(", ", zones.stream().map(z -> z.getTool().getId()).toList()) + ".");
        }
        for (GraspZone zone : zones) if (zone.getTool() == tool || zone.isGripperPart(tool)) return zone;
        throw PlanningException.invalid(tool.getId() + " is not a gripper with moving jaws. Grippers: "
                + String.join(", ", zones.stream().map(z -> z.getTool().getId()).toList()) + ".");
    }

    public GraspPlan planGrasp(SceneNode root, List<Joint> joints, GraspRequest request) {
        begin(root, joints, request.physics(), request.budgetMillis());
        SceneNode object = request.object();
        if (object == root || !ObjectInteractionController.objects(root).contains(object))
            throw PlanningException.invalid("Object must be a free environment object.");
        if (attached(object)) throw PlanningException.invalid(object.getId() + " is already attached to the robot.");
        if (object.isPhysicsStatic()) throw PlanningException.invalid(object.getId() + " is fixed in place and cannot be picked up.");
        if (request.liftDistance() != null && !(request.liftDistance() > 0 && Float.isFinite(request.liftDistance())))
            throw PlanningException.invalid("lift_distance must be positive.");
        GraspZone zone = zone(root, joints, request.tool());
        Snapshot snapshot = new Snapshot(object);
        try {
            tool = zone.getTool();
            solver = new PoseSolver(joints, tool);
            gripper = new GripperModel(zone);
            length = gripper.length;
            return grasp(object, request);
        } finally {
            snapshot.restore();
        }
    }

    private GraspPlan grasp(SceneNode object, GraspRequest request) {
        collectObstacles(object);
        HullSet target = HullSet.ofNodes(HullSet.subtree(object, null), new Matrix4f());
        if (target.isEmpty()) throw PlanningException.invalid(object.getId() + " has no geometry to grasp.");
        SceneNode above = restingOn(target);
        if (above != null) throw blocked(above.getId() + " rests on " + object.getId() + ". Move " + above.getId() + " away first.", List.of(above.getId()));
        AABB bounds = ObjectInteractionController.objectBounds(object);
        Vector3f center = bounds.getCenter();
        HullSet centered = HullSet.ofNodes(HullSet.subtree(object, null), new Matrix4f().translation(new Vector3f(center).negate()));
        float clearance = .025f * length;
        float narrowest = narrowest(object, centered);
        List<Candidate> candidates = candidates(object, centered, center, clearance, request.approach(), narrowest);
        if (candidates.isEmpty()) throw tooWide(object, centered, narrowest, request.approach());

        float wantedLift = request.liftDistance() != null ? request.liftDistance() : .5f * length;
        float leastLift = request.liftDistance() != null ? request.liftDistance() : .3f * length;
        record Ranked(Candidate candidate, Pose pose, double cost) {}
        List<Ranked> ranked = new ArrayList<>();
        nearestError = Double.POSITIVE_INFINITY;
        int solved = 0;
        long solveEnd = System.nanoTime() + (deadline - System.nanoTime()) / 2;
        for (Candidate candidate : candidates) {
            if (System.nanoTime() > solveEnd && !ranked.isEmpty() || System.nanoTime() > deadline || ranked.size() >= 60) break;
            solved++;
            for (Pose pose : solveGrasp(candidate, centered, center, clearance)) {
                double travel = travel(solver.current(), pose.angles);
                ranked.add(new Ranked(candidate, pose, cost(pose.fit, tilt(pose.rotation), candidate.width, narrowest)
                        + 3 * Math.max(0, .06 - solver.margin(pose.angles)) / .06 * .5 + .12 * travel));
            }
        }
        ranked.sort(Comparator.comparingDouble(Ranked::cost));
        int tried = 0;
        for (Ranked item : ranked) {
            if (System.nanoTime() > deadline) break;
            tried++;
            List<Key> keys = graspKeys(object, target, item.pose, clearance, wantedLift, leastLift);
            if (keys == null) continue;
            return finishGrasp(object, item.pose, keys, item.candidate.width, wantedLift, solved, tried);
        }
        if (ranked.isEmpty()) throw unreachable(object.getId(), center, nearestError, solved);
        throw failed("No collision-free grasp of " + object.getId() + " was found: " + tried + " of " + ranked.size()
                + " reachable grasp poses were tried" + (System.nanoTime() > deadline ? " before the time limit" : "") + ".",
                request.approach() == Approach.AUTO ? "" : " Try approach auto.");
    }

    private GraspPlan finishGrasp(SceneNode object, Pose pose, List<Key> keys, float width, float wanted, int solved, int tried) {
        MotionSequence sequence = new MotionSequence("Grasp " + object.getId(), .01f, false);
        sequence.setPathChecked(true);
        float[] rests = write(sequence, keys);
        return new GraspPlan(sequence, object, gripper.tool, pose.point, rests[0], rests[2], graspedLift, tilt(pose.rotation), width, solved, tried);
    }

    private List<Candidate> candidates(SceneNode object, HullSet centered, Vector3f center, float clearance, Approach hint, float narrowest) {
        Vector3f base = new Vector3f(solver.base()), radial = new Vector3f(center).sub(base).setComponent(1, 0);
        if (radial.length() < 1e-3f * length) radial.set(1, 0, 0);
        radial.normalize();
        List<Vector3f> headings = new ArrayList<>(List.of(radial));
        boolean planar = solver.chain.size() < 6 && Math.abs(solver.baseAxis().y) > .95;
        if (!planar) for (int i = 1; i < 8; i++) headings.add(new Vector3f(radial).rotateY((float) (Math.PI * i / 4)));
        List<Vector3f> faces = new ArrayList<>();
        Matrix4f world = object.getWorldTransform();
        for (int i = 0; i < 3; i++) faces.add(world.transformDirection(new Vector3f().setComponent(i, 1)).normalize());
        int[] tilts = switch (hint) {
            case TOP -> new int[]{0, 10, 20, 30, -10, -20};
            case SIDE -> new int[]{90, 75, 60, 100};
            case AUTO -> new int[]{0, 15, 30, 45, 60, 75, 90, -15, -30};
        };
        List<Candidate> result = new ArrayList<>();
        Vector3f up = new Vector3f(0, 1, 0);
        for (Vector3f heading : headings) for (int tilt : tilts) {
            if (tilt == 0 && heading != radial) continue;
            double angle = Math.toRadians(tilt);
            Vector3f approach = new Vector3f(heading).mul((float) Math.sin(angle)).fma((float) -Math.cos(angle), up).normalize();
            List<Vector3f> closings = new ArrayList<>();
            for (Vector3f face : faces) addClosing(closings, face, approach, .8f);
            addClosing(closings, new Vector3f(up).cross(heading), approach, .5f);
            addClosing(closings, heading, approach, .5f);
            for (Vector3f closing : closings) for (int sign = 1; sign >= -1; sign -= 2) {
                if (System.nanoTime() > deadline) return result;
                Quaternionf rotation = rotation(approach, new Vector3f(closing).mul(sign));
                float depth = centered.max(approach) - centered.min(approach);
                float width = centered.max(closing) - centered.min(closing), last = 0;
                for (float part : new float[]{.12f, .2f, .3f, .42f, .56f}) {
                    float overlap = Math.min(part * length, .97f * depth);
                    if (overlap < last * 1.05f) break;
                    last = overlap;
                    var fit = gripper.fit(centered, rotation, overlap, clearance);
                    if (fit == null || fit.ejectDegrees() > MAX_EJECT_DEGREES) continue;
                    result.add(new Candidate(rotation, fit, tilt, width, cost(fit, tilt, width, narrowest)));
                }
            }
        }
        result.sort(Comparator.comparingDouble(Candidate::cost));
        return result;
    }

    private double cost(GripperModel.Fit fit, float tilt, float width, float narrowest) {
        double shallow = Math.max(0, .2 - fit.overlap() / length) / .1;
        return fit.ejectDegrees() / 30 + 1.5 * (width / narrowest - 1) + Math.abs(tilt) / 90 * .5 + shallow * .5
                + Math.max(0, fit.ejectDegrees() - 50) / 8;
    }

    private static void addClosing(List<Vector3f> out, Vector3f direction, Vector3f approach, float least) {
        Vector3f closing = new Vector3f(direction).fma(-direction.dot(approach), approach);
        if (closing.length() < least) return;
        closing.normalize();
        for (Vector3f other : out) if (Math.abs(other.dot(closing)) > .97f) return;
        out.add(closing);
    }

    private Quaternionf rotation(Vector3f approach, Vector3f closing) {
        org.joml.Matrix3f world = new org.joml.Matrix3f(new Vector3f(approach).cross(closing), approach, closing);
        org.joml.Matrix3f tool = new org.joml.Matrix3f(new Vector3f(gripper.approach).cross(gripper.closing), gripper.approach, gripper.closing);
        return world.mul(tool.transpose()).getNormalizedRotation(new Quaternionf()).normalize();
    }

    private float tilt(Quaternionf rotation) {
        return (float) Math.toDegrees(Math.acos(Math.clamp(-rotation.transform(new Vector3f(gripper.approach)).y, -1, 1)));
    }

    private float narrowest(SceneNode object, HullSet centered) {
        Matrix4f world = object.getWorldTransform();
        float least = Float.POSITIVE_INFINITY;
        for (int i = 0; i < 3; i++) {
            Vector3f axis = world.transformDirection(new Vector3f().setComponent(i, 1)).normalize();
            least = Math.min(least, centered.max(axis) - centered.min(axis));
        }
        return Math.max(least, 1e-6f);
    }

    private List<Pose> solveGrasp(Candidate candidate, HullSet object, Vector3f center, float clearance) {
        List<Pose> result = new ArrayList<>();
        Quaternionf rotation = candidate.rotation;
        Vector3f point = gripper.seatPoint(candidate.fit.seat(), candidate.fit.overlap());
        Vector3f target = tool(object, center, rotation, candidate.fit).transformPosition(new Vector3f(point));
        for (int i = 0; i < 6 && result.size() < 2; i++) {
            var solution = solver.solve(i == 0 ? solver.current() : solver.seed(random, target, point), point, target, aims(rotation));
            nearestError = Math.min(nearestError, solution.positionError());
            if (solution.positionError() > tolerance() || solution.worstDegrees() > 16) continue;
            Pose pose = refine(solution, object, center, candidate.fit.overlap(), clearance);
            if (pose == null || result.stream().anyMatch(p -> travel(p.angles, pose.angles) < .1)) continue;
            result.add(pose);
        }
        return result;
    }

    // A five-joint arm rarely matches the wanted orientation exactly, so the seat is measured again for the real one.
    private Pose refine(PoseSolver.Solution solution, HullSet object, Vector3f center, float overlap, float clearance) {
        for (int i = 0; i < 4; i++) {
            Matrix4f pose = solver.toolPose(solution.angles());
            Quaternionf rotation = pose.getNormalizedRotation(new Quaternionf()).normalize();
            var fit = gripper.fit(object, rotation, overlap, clearance);
            if (fit == null || fit.ejectDegrees() > MAX_EJECT_DEGREES) return null;
            float seat = fit.seat(), hullSeat = seat;
            if (!physics && gripper.jaws.size() == 1) seat = gripper.surfaceSeat(object, rotation, overlap, seat) - .003f * length;
            fit = new GripperModel.Fit(seat, fit.touch(), fit.open(), fit.ejectDegrees(), overlap);
            Matrix4f wanted = tool(object, center, rotation, fit);
            Vector3f point = gripper.seatPoint(seat, overlap);
            Vector3f target = wanted.transformPosition(new Vector3f(point));
            if (pose.transformPosition(new Vector3f(point)).distance(target) < tolerance())
                return new Pose(solution.angles(), rotation, fit, pose, point,
                        gripper.jaws.size() == 1 ? clearance + hullSeat - seat : 0);
            solution = solver.solve(solution.angles(), point, target, aims(rotation));
            if (solution.positionError() > tolerance()) return null;
        }
        return null;
    }

    private Matrix4f tool(HullSet object, Vector3f center, Quaternionf rotation, GripperModel.Fit fit) {
        Vector3f inTool = gripper.objectPose(object, rotation, fit.seat(), fit.overlap()).getTranslation(new Vector3f());
        return new Matrix4f().translationRotate(new Vector3f(center).sub(rotation.transform(inTool)), rotation);
    }

    private List<PoseSolver.Aim> aims(Quaternionf rotation) {
        return List.of(new PoseSolver.Aim(gripper.approach, rotation.transform(new Vector3f(gripper.approach)), 1),
                new PoseSolver.Aim(gripper.closing, rotation.transform(new Vector3f(gripper.closing)), 1));
    }

    private List<Key> graspKeys(SceneNode object, HullSet target, Pose pose, float clearance, float wantedLift, float leastLift) {
        Vector3f closing = pose.rotation.transform(new Vector3f(gripper.closing));
        Vector3f approach = pose.rotation.transform(new Vector3f(gripper.approach));
        Vector3f seated = pose.tool.transformPosition(new Vector3f(pose.point));
        Vector3f clear = new Vector3f(seated).fma(-pose.sideGap, closing);
        Vector3f before = new Vector3f(clear).fma(-(pose.fit.overlap() + .08f * length), approach);
        List<PoseSolver.Aim> aims = aims(pose.rotation);
        int open = pose.fit.open();

        float[] atGrasp = full(pose.angles, open);
        List<double[]> slide = line(pose.angles, pose.point, seated, clear, aims, 4);
        if (slide == null) return note(null);
        List<double[]> back = line(slide.getLast(), pose.point, clear, before, aims, 6);
        if (back == null) return note(null);
        List<double[]> in = new ArrayList<>(back.reversed());
        in.removeLast();
        in.addAll(slide.reversed());
        in.add(pose.angles);
        if (travel(in.getLast(), in.get(in.size() - 2)) < 1e-6) in.removeLast();

        float[] previous = full(in.getFirst(), open);
        List<float[]> approachPoses = new ArrayList<>();
        for (double[] angles : in) {
            float[] next = full(angles, open);
            String hit = guard.validateStep(root, joints, previous, next);
            if (hit == null) hit = gripperHit(next, open, null);
            if (hit != null) return note(hit);
            approachPoses.add(next);
            previous = next;
        }

        List<float[]> lift = lift(object, pose, seated, wantedLift, leastLift, aims);
        if (lift == null) return null;
        List<float[]> transit = transit(start, approachPoses.getFirst(), target, new Vector3f(pose.point), before, aims);
        if (transit == null) return null;

        List<Key> keys = new ArrayList<>();
        for (float[] angles : transit) keys.add(new Key(angles, 1, false));
        for (float[] angles : approachPoses) keys.add(new Key(angles, 1.6f, false));
        keys.add(new Key(atGrasp, 2, true));
        float[] closed = full(pose.angles, 0);
        keys.add(new Key(closed, 1.5f, true));
        keys.add(new Key(closed, physics ? -.4f : -.05f, true));
        for (float[] angles : lift) keys.add(new Key(jawsAt(angles, 0), 1.8f, false));
        return keys;
    }

    private List<float[]> lift(SceneNode object, Pose pose, Vector3f from, float wanted, float least, List<PoseSolver.Aim> aims) {
        Snapshot held = new Snapshot(object);
        apply(full(pose.angles, pose.fit.touch()));
        try {
            attach(object);
            String hit = null;
            for (float part : least < wanted ? new float[]{1, .75f, .6f} : new float[]{1}) {
                float height = Math.max(least, wanted * part);
                List<double[]> up = line(pose.angles, pose.point, from, new Vector3f(from).add(0, height, 0), aims, 35);
                if (up == null) continue;
                List<float[]> poses = new ArrayList<>();
                float[] previous = full(pose.angles, pose.fit.touch());
                hit = null;
                for (double[] angles : up) {
                    float[] next = full(angles, pose.fit.touch());
                    hit = guard.validateStep(root, joints, previous, next);
                    if (hit == null) hit = gripperHit(next, pose.fit.touch(), null);
                    if (hit != null) break;
                    poses.add(next);
                    previous = next;
                }
                if (hit != null) continue;
                graspedLift = height;
                return poses;
            }
            note(hit);
            return null;
        } finally {
            held.restore();
        }
    }

    public PlacePlan planPlace(SceneNode root, List<Joint> joints, PlaceRequest request) {
        begin(root, joints, request.physics(), request.budgetMillis());
        SceneNode object = request.object();
        if (request.position() == null || !request.position().isFinite()) throw PlanningException.invalid("A finite target position is required.");
        if (request.retreat() != null && !(request.retreat() >= 0 && Float.isFinite(request.retreat())))
            throw PlanningException.invalid("retreat must not be negative.");
        GraspZone zone = null;
        for (GraspZone candidate : GraspZone.find(root, joints)) if (candidate.getTool() == request.tool()) zone = candidate;
        boolean jawRelease = zone != null && !request.jawAngles().isEmpty();
        Snapshot snapshot = new Snapshot(object);
        try {
            tool = request.tool();
            solver = new PoseSolver(joints, tool);
            if (jawRelease) gripper = new GripperModel(zone);
            length = jawRelease ? gripper.length : Math.max(1e-3f, .3f * (float) solver.reach);
            collectObstacles(object);
            return place(object, request, jawRelease);
        } finally {
            snapshot.restore();
        }
    }

    private PlacePlan place(SceneNode object, PlaceRequest request, boolean jawRelease) {
        for (var entry : request.jawAngles().entrySet()) start[joints.indexOf(entry.getKey())] = entry.getValue();
        apply(start);
        Matrix4f toolWorld = GripperModel.rigid(request.tool().getWorldTransform());
        Matrix4f toTool = new Matrix4f(toolWorld).invert(), world = object.getWorldTransform();
        Vector3f up = new Vector3f();
        int upAxis = 1;
        for (int i = 0; i < 3; i++) {
            Vector3f axis = world.transformDirection(new Vector3f().setComponent(i, 1)).normalize();
            if (Math.abs(axis.y) > Math.abs(up.y)) { up.set(axis).mul(Math.signum(axis.y)); upAxis = i; }
        }
        HullSet inTool = HullSet.ofNodes(HullSet.subtree(object, null), toTool);
        if (inTool.isEmpty()) throw PlanningException.invalid(object.getId() + " has no geometry.");
        Vector3f upTool = toTool.transformDirection(new Vector3f(up)).normalize();
        Vector3f base = new Vector3f(upTool).mul(inTool.min(upTool));
        Vector3f heading = null;
        float radius = 0;
        for (int i = 0; i < 3; i++) if (i != upAxis) {
            Vector3f axis = toTool.transformDirection(world.transformDirection(new Vector3f().setComponent(i, 1))).normalize();
            if (heading == null) heading = axis;
            axis = new Vector3f(axis).fma(-axis.dot(upTool), upTool).normalize();
            float low = inTool.min(axis), high = inTool.max(axis);
            base.fma((low + high) / 2, axis);
            radius = Math.max(radius, (high - low) / 2);
        }
        float height = inTool.max(upTool) - inTool.min(upTool);
        Support support = support(request, object, height);
        Vector3f goal = new Vector3f(request.position().x, support.height, request.position().z);
        float allowance = (physics ? .012f : .003f) * length;

        List<PoseSolver.Aim> aims = new ArrayList<>(List.of(new PoseSolver.Aim(upTool, new Vector3f(0, 1, 0), 1)));
        if (request.yawRadians() != null) aims.add(new PoseSolver.Aim(heading,
                new Vector3f((float) Math.cos(request.yawRadians()), 0, (float) -Math.sin(request.yawRadians())), .7));
        record Option(double[] angles, float tilt, double cost) {}
        List<Option> options = new ArrayList<>();
        double nearest = Double.POSITIVE_INFINITY, bestTilt = 180, bestYaw = 180;
        float limit = physics ? 22 : 12;
        Vector3f aim = new Vector3f(goal).add(0, allowance, 0);
        for (int i = 0; i < 40 && options.size() < 10 && System.nanoTime() < deadline; i++) {
            var solution = solver.solve(i == 0 ? solver.current() : solver.seed(random, aim, base), base, aim, aims);
            nearest = Math.min(nearest, solution.positionError());
            if (solution.positionError() > tolerance()) continue;
            bestTilt = Math.min(bestTilt, solution.degrees()[0]);
            if (solution.degrees()[0] > limit) continue;
            if (aims.size() > 1) bestYaw = Math.min(bestYaw, solution.degrees()[1]);
            if (aims.size() > 1 && solution.degrees()[1] > 12) continue;
            for (int pass = 0; pass < 2; pass++) {
                Matrix4f pose = solver.toolPose(solution.angles());
                float lowest = lowest(inTool, pose);
                Vector3f raised = pose.transformPosition(new Vector3f(base)).add(0, goal.y + allowance - lowest, 0);
                raised.x = goal.x;
                raised.z = goal.z;
                solution = solver.solve(solution.angles(), base, raised, aims);
            }
            if (solution.positionError() > tolerance() || solution.degrees()[0] > limit) continue;
            double[] angles = solution.angles();
            if (options.stream().anyMatch(o -> travel(o.angles, angles) < .05)) continue;
            float tilt = (float) solution.degrees()[0];
            options.add(new Option(angles, tilt, tilt / 6 + .3 * travel(solver.current(), angles)
                    + 1.5 * Math.max(0, .06 - solver.margin(angles)) / .06));
        }
        options.sort(Comparator.comparingDouble(Option::cost));
        if (options.isEmpty()) {
            if (nearest > tolerance()) throw unreachable("The place position", goal, nearest, 40);
            if (bestTilt > limit) throw new PlanningException(Reason.UNREACHABLE_ORIENTATION, String.format(Locale.ROOT,
                    "%s can reach %s only when tilted by %.0f degrees, so it would not stand upright. Choose a position at a distance from the robot base similar to where it was grasped, or grasp it again from another direction.",
                    object.getId(), text(goal), bestTilt), details(goal, null, null, "Choose a position at a similar distance from the robot base as the grasp."));
            throw new PlanningException(Reason.UNREACHABLE_ORIENTATION, String.format(Locale.ROOT,
                    "%s cannot be placed at %s with the requested yaw; the closest is %.0f degrees off. Omit yaw_degrees.",
                    object.getId(), text(goal), bestYaw), details(goal, null, null, "Omit yaw_degrees."));
        }
        int tried = 0;
        for (Option option : options) {
            if (System.nanoTime() > deadline) break;
            tried++;
            List<Key> keys = placeKeys(object, request, option.angles, base, inTool, jawRelease, aims);
            if (keys == null) continue;
            MotionSequence sequence = new MotionSequence("Place " + object.getId(), .01f, false);
            sequence.setPathChecked(true);
            float[] rests = write(sequence, keys);
            return new PlacePlan(sequence, object, request.tool(), goal, support.node, rests[1], rests[3], jawRelease, option.tilt, .12f * length, options.size(), tried);
        }
        throw failed("No collision-free way to place " + object.getId() + " at " + text(goal) + " was found: " + tried + " of "
                + options.size() + " reachable poses were tried" + (System.nanoTime() > deadline ? " before the time limit" : "") + ".",
                " Choose a freer position.");
    }

    private List<Key> placeKeys(SceneNode object, PlaceRequest request, double[] placed, Vector3f base, HullSet inTool,
                                boolean jawRelease, List<PoseSolver.Aim> aims) {
        Matrix4f pose = solver.toolPose(placed);
        Quaternionf rotation = pose.getNormalizedRotation(new Quaternionf()).normalize();
        List<PoseSolver.Aim> hold = jawRelease ? aims(rotation) : aims;
        Vector3f down = pose.transformPosition(new Vector3f(base)), above = null;
        List<double[]> raise = null;
        for (float part : new float[]{.3f, .15f, .07f}) {
            above = new Vector3f(down).add(0, part * length, 0);
            raise = line(placed, base, down, above, hold, 25);
            if (raise != null) break;
        }
        if (raise == null) return note(null);

        List<float[]> lower = new ArrayList<>(), transit;
        Snapshot held = new Snapshot(object);
        int grip = jawRelease ? gripper.opening(gripper.jaws.getFirst(), start[joints.indexOf(gripper.jaws.getFirst())]) : 0;
        apply(start);
        try {
            attach(object);
            List<double[]> descent = new ArrayList<>(raise.reversed());
            descent.add(placed);
            float[] previous = withArm(start, descent.getFirst());
            for (double[] angles : descent) {
                float[] next = withArm(start, angles);
                String hit = guard.validateStep(root, joints, previous, next);
                if (hit == null) hit = gripperHit(next, grip, null);
                if (hit != null) return note(hit);
                lower.add(next);
                previous = next;
            }
            transit = transit(start, lower.getFirst(), null, base, above, hold);
            if (transit == null) return null;
        } finally {
            held.restore();
        }

        List<Key> keys = new ArrayList<>();
        for (float[] angles : transit) keys.add(new Key(commanded(angles), 1.4f, false));
        for (float[] angles : lower) keys.add(new Key(commanded(angles), 2.5f, false));
        float[] arrived = withArm(commandedStart(), placed);
        keys.add(new Key(arrived, 1, true));
        keys.add(new Key(arrived, physics ? -.25f : -.05f, true));
        float[] opened = arrived;
        HullSet world = moved(inTool, pose);
        int open = 0;
        if (jawRelease) {
            open = -1;
            for (float gap : new float[]{.08f, .05f, .03f}) {
                int candidate = Math.max(openingFor(inTool, gap * length), Math.min(GripperModel.STEPS, grip + openSteps(8)));
                String hit = gripperHit(withArm(start, placed), candidate, null);
                if (hit == null) { open = candidate; break; }
                note(hit);
            }
            if (open < 0) return null;
            opened = full(placed, open);
        }
        keys.add(new Key(opened, 1.2f, true));
        keys.add(new Key(opened, physics ? -.25f : -.05f, true));
        List<float[]> away = retreat(placed, rotation, pose, world, open, request.retreat(), jawRelease);
        if (away == null) return null;
        for (float[] angles : away) keys.add(new Key(angles, 1.6f, false));
        return keys;
    }

    private int openSteps(double degrees) {
        Joint jaw = gripper.jaws.getFirst();
        double range = Math.abs(gripper.angle(jaw, GripperModel.STEPS) - gripper.angle(jaw, 0));
        return (int) Math.ceil(Math.toRadians(degrees) / range * GripperModel.STEPS);
    }

    private int openingFor(HullSet inTool, float gap) {
        Matrix4f shifted = new Matrix4f().translation(new Vector3f(gripper.closing).mul(gap));
        for (int i = 0; i <= GripperModel.STEPS; i++) if (!gripper.hitsJaws(inTool, shifted, i) ) {
            boolean clear = true;
            for (int k = i; k <= Math.min(GripperModel.STEPS, i + 8); k += 4) clear &= !gripper.hitsJaws(inTool, shifted, k);
            if (clear) return i;
        }
        return GripperModel.STEPS;
    }

    private List<float[]> retreat(double[] placed, Quaternionf rotation, Matrix4f pose, HullSet object, int open, Float requested, boolean jawRelease) {
        float distance = requested != null ? requested : .5f * length;
        if (distance == 0) return List.of();
        Vector3f point = jawRelease ? gripper.seatPoint(0, 0) : new Vector3f();
        Vector3f from = pose.transformPosition(new Vector3f(point));
        Vector3f backward = jawRelease ? rotation.transform(new Vector3f(gripper.approach)).negate() : new Vector3f(0, 1, 0);
        Vector3f off = new Vector3f(from);
        if (jawRelease && gripper.jaws.size() == 1) off.fma(-.03f * length, rotation.transform(new Vector3f(gripper.closing)));
        List<PoseSolver.Aim> aims = jawRelease ? aims(rotation) : List.of();
        for (float part : requested != null ? new float[]{1} : new float[]{1, .7f, .45f}) {
            List<double[]> path = new ArrayList<>();
            List<double[]> first = off.equals(from) ? List.of() : line(placed, point, from, off, aims, 10);
            if (first == null) first = List.of();
            path.addAll(first);
            double[] at = path.isEmpty() ? placed : path.getLast();
            List<double[]> second = line(at, point, solver.toolPose(at).transformPosition(new Vector3f(point)),
                    new Vector3f(off).fma(part * distance, backward), aims, 30);
            if (second == null) { note(null); continue; }
            path.addAll(second);
            List<float[]> result = new ArrayList<>();
            float[] previous = jawRelease ? full(placed, open) : withArm(start, placed);
            String hit = null;
            for (double[] angles : path) {
                float[] next = withArm(previous, angles);
                hit = guard.validateStep(root, joints, previous, next);
                if (hit == null) hit = gripperHit(next, open, null);
                if (hit != null) break;
                result.add(next);
                previous = next;
            }
            if (hit != null) { note(hit); continue; }
            return result;
        }
        return null;
    }

    private record Support(SceneNode node, float height) {}

    private Support support(PlaceRequest request, SceneNode object, float height) {
        Vector3f at = request.position();
        float best = 0;
        SceneNode node = null;
        for (Obstacle obstacle : obstacles) {
            Float top = topAt(obstacle.hulls, at.x, at.z);
            if (top == null || request.support() != null && obstacle.node != request.support()) continue;
            if (top > best) { best = top; node = obstacle.node; }
        }
        if (request.support() != null && node == null)
            throw PlanningException.invalid(request.support().getId() + " is not below the requested position "
                    + text(at) + ". Use a position over it, or omit position to use its centre.");
        if (Float.isNaN(at.y)) return new Support(node, best);
        String below = node == null ? GROUND : node.getId();
        float slack = Math.max(.1f * length, .25f * height);
        // A height given for the object's middle instead of its base is lowered to the surface.
        float above = Math.max(slack, .6f * height);
        if (at.y < best - slack) throw new PlanningException(Reason.INVALID, String.format(Locale.ROOT,
                "The base of %s cannot be at y=%.3f: %s is there up to y=%.3f. Use y=%.3f to put it on top.", object.getId(), at.y, below, best, best),
                details(at, new Vector3f(at.x, best, at.z), null, "Use y=" + number(best) + "."));
        if (at.y > best + above) throw new PlanningException(Reason.INVALID, String.format(Locale.ROOT,
                "Nothing supports %s at y=%.3f; the highest surface below is %s at y=%.3f. Use y=%.3f.", object.getId(), at.y, below, best, best),
                details(at, new Vector3f(at.x, best, at.z), null, "Use y=" + number(best) + "."));
        return new Support(node, best);
    }

    private static Float topAt(HullSet hulls, float x, float z) {
        Float best = null;
        for (var hull : hulls.hulls) {
            AABB box = hull.shape().getLocalAABB();
            if (x < box.getMin().x || x > box.getMax().x || z < box.getMin().z || z > box.getMax().z) continue;
            float size = Math.max(hull.radius(), 1e-5f);
            HullSet single = new HullSet();
            single.hulls.add(hull);
            float low = box.getMin().y - box.getMax().y - size, high = 0;
            if (!column(single, x, z, box.getMin().y - size, box.getMax().y + size, size)) continue;
            for (int i = 0; i < 18; i++) {
                float middle = (low + high) / 2;
                if (column(single, x, z, box.getMax().y + size + middle, box.getMax().y + 2 * size, size)) low = middle; else high = middle;
            }
            float top = box.getMax().y + size + high;
            if (best == null || top > best) best = top;
        }
        return best;
    }

    private static boolean column(HullSet hull, float x, float z, float from, float to, float size) {
        float w = 2e-3f * size;
        List<Vector3f> points = new ArrayList<>();
        for (float y : new float[]{from, to}) for (int i = 0; i < 4; i++)
            points.add(new Vector3f(x + ((i & 1) == 0 ? -w : w), y, z + ((i & 2) == 0 ? -w : w)));
        return hull.intersects(new Matrix4f(), HullSet.ofPoints(points), new Matrix4f());
    }

    private SceneNode restingOn(HullSet target) {
        float top = target.max(new Vector3f(0, 1, 0)), gap = .03f * length;
        for (Obstacle obstacle : obstacles) {
            float bottom = obstacle.hulls.min(new Vector3f(0, 1, 0));
            if (bottom < top - gap || bottom > top + gap || obstacle.node.isPhysicsStatic()) continue;
            if (target.intersects(new Matrix4f().translation(0, bottom - top + gap, 0), obstacle.hulls, new Matrix4f())) return obstacle.node;
        }
        return null;
    }

    private List<float[]> transit(float[] from, float[] to, HullSet target, Vector3f point, Vector3f end, List<PoseSolver.Aim> aims) {
        List<float[]> direct = joined(target, from, to);
        if (direct != null) return direct;
        List<float[]> beforeEnd = new ArrayList<>();
        for (float rise : new float[]{.5f, 1f, 1.6f}) {
            var above = solver.solve(arm(to), point, new Vector3f(end).add(0, rise * length, 0), aims);
            if (above.positionError() > .2f * length) continue;
            float[] via = withArm(to, above.angles());
            beforeEnd.add(via);
            List<float[]> path = joined(target, from, via, to);
            if (path != null) return path;
        }
        List<float[]> afterStart = new ArrayList<>();
        apply(from);
        Vector3f here = GripperModel.rigid(tool.getWorldTransform()).transformPosition(new Vector3f(point));
        for (float rise : new float[]{.4f, 1f}) {
            var above = solver.solve(arm(from), point, new Vector3f(here).add(0, rise * length, 0), List.of());
            if (above.positionError() < .2f * length) afterStart.add(withArm(from, above.angles()));
        }
        for (float[] first : afterStart) {
            List<float[]> path = joined(target, from, first, to);
            if (path != null) return path;
            for (float[] second : beforeEnd) {
                path = joined(target, from, first, second, to);
                if (path != null) return path;
                float[] turned = first.clone();
                int pan = joints.indexOf(solver.chain.getFirst());
                turned[pan] = second[pan];
                path = joined(target, from, first, turned, second, to);
                if (path != null) return path;
            }
        }
        for (int i = 0; i < 25 && System.nanoTime() < deadline; i++) {
            float[] via = to.clone();
            for (Joint joint : solver.chain) {
                int at = joints.indexOf(joint);
                float middle = (from[at] + to[at]) / 2, spread = .9f;
                via[at] = Math.clamp(middle + spread * (2 * random.nextFloat() - 1), joint.getMinLimit(), joint.getMaxLimit());
            }
            List<float[]> path = joined(target, from, via, to);
            if (path != null) return path;
        }
        note(lastHit);
        return null;
    }

    private List<float[]> joined(HullSet target, float[]... stops) {
        List<float[]> path = new ArrayList<>(List.of(stops[0]));
        for (int leg = 1; leg < stops.length; leg++) {
            float[] a = stops[leg - 1], b = stops[leg];
            float most = 0;
            for (int i = 0; i < a.length; i++) most = Math.max(most, Math.abs(b[i] - a[i]));
            int steps = Math.max(1, (int) Math.ceil(most / .1f));
            for (int s = 1; s <= steps; s++) {
                if (System.nanoTime() > deadline) return null;
                float[] next = new float[a.length];
                for (int i = 0; i < a.length; i++) next[i] = s == steps ? b[i] : a[i] + (b[i] - a[i]) * s / steps;
                String hit = guard.validateStep(root, joints, path.getLast(), next);
                if (hit == null) hit = gripperHit(next, -1, target);
                if (hit != null) { lastHit = hit; return null; }
                path.add(next);
            }
        }
        return path;
    }

    private String gripperHit(float[] angles, int opening, HullSet target) {
        if (gripper == null) return null;
        Matrix4f world = solver.toolPose(arm(angles)).invert();
        if (opening < 0) opening = gripper.opening(gripper.jaws.getFirst(), angles[joints.indexOf(gripper.jaws.getFirst())]);
        for (Obstacle obstacle : obstacles)
            if (gripper.hits(obstacle.hulls, world, opening)) return gripper.tool.getId() + " intersects " + obstacle.node.getId() + ".";
        return target != null && gripper.hits(target, world, opening) ? gripper.tool.getId() + " intersects the target on the way." : null;
    }

    private List<double[]> line(double[] seed, Vector3f point, Vector3f from, Vector3f to, List<PoseSolver.Aim> aims, double degrees) {
        int steps = Math.max(1, (int) Math.ceil(from.distance(to) / (.07f * length)));
        List<double[]> result = new ArrayList<>();
        double[] at = seed;
        for (int i = 1; i <= steps; i++) {
            var solution = solver.solve(at, point, new Vector3f(from).lerp(to, i / (float) steps), aims);
            if (solution.positionError() > 1.5 * tolerance() || solution.worstDegrees() > degrees || travel(at, solution.angles()) > MAX_JUMP) return null;
            at = solution.angles();
            result.add(at);
        }
        return result;
    }

    private float[] write(MotionSequence sequence, List<Key> keys) {
        float time = 0;
        float[] previous = commandedStart();
        frame(sequence, 0, previous);
        List<Float> rests = new ArrayList<>();
        for (Key key : keys) {
            float duration = 0;
            if (key.slow < 0) duration = -key.slow;
            else for (int i = 0; i < joints.size(); i++) {
                Joint joint = joints.get(i);
                float move = Math.abs(key.angles[i] - previous[i]);
                if (move > 1e-6f) duration = Math.max(duration, Math.max(.03f,
                        key.slow * 1.5f * move / Math.max(.01f, joint.getMaxSpeed() * joint.getTargetSpeedRatio())));
            }
            if (duration > 0) {
                time += duration;
                frame(sequence, time, key.angles);
                previous = key.angles;
            }
            if (key.rest) {
                sequence.addRestTime(time);
                rests.add(time);
            }
        }
        sequence.setDurationSeconds(time);
        float[] result = new float[rests.size()];
        for (int i = 0; i < result.length; i++) result[i] = rests.get(i);
        return result;
    }

    private void frame(MotionSequence sequence, float time, float[] angles) {
        Keyframe key = new Keyframe(time);
        for (int i = 0; i < angles.length; i++) key.addJointAngle(joints.get(i).getId(), (float) Math.toDegrees(angles[i]));
        sequence.addKeyframe(key);
    }

    private void begin(SceneNode root, List<Joint> joints, boolean physics, int budgetMillis) {
        this.root = root;
        this.joints = joints;
        this.physics = physics;
        deadline = System.nanoTime() + budgetMillis * 1_000_000L;
        start = JointMotion.angles(joints);
        initial = start.clone();
        gripper = null;
        obstacles.clear();
        blockers.clear();
        lastHit = null;
    }

    private float[] commandedStart() { return initial.clone(); }

    private float[] commanded(float[] angles) {
        float[] result = angles.clone();
        if (gripper != null) for (Joint jaw : gripper.jaws) result[joints.indexOf(jaw)] = initial[joints.indexOf(jaw)];
        return result;
    }

    private void collectObstacles(SceneNode except) {
        for (SceneNode node : ObjectInteractionController.objects(root)) {
            if (node == root || node == except || attached(node) || node.isRobotContactAllowed()) continue;
            HullSet hulls = HullSet.ofNodes(HullSet.subtree(node, null), new Matrix4f());
            if (!hulls.isEmpty()) obstacles.add(new Obstacle(node, hulls));
        }
    }

    private void attach(SceneNode object) {
        object.reparentPreservingWorldTransform(tool);
        Vector3f center = ObjectInteractionController.objectCenter(object);
        object.getLocalScale().mul(SHRINK);
        Vector3f shift = center.sub(ObjectInteractionController.objectCenter(object));
        Matrix4f parent = tool.getWorldTransform().invert();
        object.getLocalPosition().add(parent.transformDirection(shift));
    }

    private static boolean attached(SceneNode object) {
        for (SceneNode n = object.getParent(); n != null; n = n.getParent()) if (n.isRobotPart() && n.getParent() != null) return true;
        return false;
    }

    private static HullSet moved(HullSet set, Matrix4f pose) {
        HullSet result = new HullSet();
        for (var hull : set.hulls) {
            List<Vector3f> points = new ArrayList<>();
            for (Vector3f v : hull.shape().getVertices()) points.add(pose.transformPosition(new Vector3f(v)));
            result.hulls.addAll(HullSet.ofPoints(points).hulls);
        }
        return result;
    }

    private static float lowest(HullSet set, Matrix4f pose) {
        float least = Float.POSITIVE_INFINITY;
        for (var hull : set.hulls) for (Vector3f v : hull.shape().getVertices()) least = Math.min(least, pose.transformPosition(new Vector3f(v)).y);
        return least;
    }

    private float tolerance() { return .0015f * length; }

    private static double travel(double[] a, double[] b) {
        double most = 0;
        for (int i = 0; i < a.length; i++) most = Math.max(most, Math.abs(a[i] - b[i]));
        return most;
    }

    private double[] arm(float[] angles) {
        double[] result = new double[solver.chain.size()];
        for (int i = 0; i < result.length; i++) result[i] = angles[joints.indexOf(solver.chain.get(i))];
        return result;
    }

    private float[] withArm(float[] angles, double[] arm) {
        float[] result = angles.clone();
        for (int i = 0; i < arm.length; i++) result[joints.indexOf(solver.chain.get(i))] = (float) arm[i];
        return result;
    }

    private float[] full(double[] arm, int opening) { return jawsAt(withArm(start, arm), opening); }

    private float[] jawsAt(float[] angles, int opening) {
        float[] result = angles.clone();
        for (Joint jaw : gripper.jaws) result[joints.indexOf(jaw)] = gripper.angle(jaw, opening);
        return result;
    }

    private void apply(float[] angles) { for (int i = 0; i < angles.length; i++) joints.get(i).setAngle(angles[i]); }

    private <T> T note(String hit) {
        if (hit != null) blockers.merge(hit, 1, Integer::sum);
        return null;
    }

    private PlanningException tooWide(SceneNode object, HullSet centered, float width, Approach hint) {
        float opening = 0;
        for (float scale = .95f; scale > .04f && opening == 0; scale -= .05f) {
            HullSet smaller = moved(centered, new Matrix4f().scaling(scale));
            for (int i = 0; i < 3 && opening == 0; i++) {
                Vector3f face = object.getWorldTransform().transformDirection(new Vector3f().setComponent(i, 1)).normalize();
                if (Math.abs(face.y) > .5f) continue;
                for (float part : new float[]{.12f, .2f}) {
                    var fit = gripper.fit(smaller, rotation(new Vector3f(0, -1, 0), new Vector3f(face).setComponent(1, 0).normalize()), part * length * scale, .02f * length);
                    if (fit != null && fit.ejectDegrees() < MAX_EJECT_DEGREES) opening = scale * (centered.max(face) - centered.min(face));
                }
            }
        }
        String message = String.format(Locale.ROOT, "%s does not fit between the jaws%s: its narrowest side is %.3f scene units wide%s.",
                object.getId(), hint == Approach.AUTO ? "" : " with approach " + hint.name().toLowerCase(Locale.ROOT), width,
                opening > 0 ? String.format(Locale.ROOT, " and the jaws can hold about %.3f", opening) : "");
        String next = hint == Approach.AUTO ? "Choose a smaller object." : "Try approach auto.";
        return new PlanningException(Reason.INVALID, message + " " + next, details(null, null, null, next));
    }

    private PlanningException unreachable(String what, Vector3f at, double error, int tried) {
        Vector3f base = new Vector3f(solver.base()), toward = new Vector3f(base).sub(at).setComponent(1, 0);
        boolean far = Double.isFinite(error) && error > tolerance();
        Vector3f closer = far && toward.length() > 1e-6f ? new Vector3f(at).fma((float) Math.min(1, 1.1 * error / toward.length()), toward) : null;
        String next = far ? "Move it closer to the robot, or choose another object." : "Move it, or choose another approach.";
        return new PlanningException(far ? Reason.UNREACHABLE_POSITION : Reason.UNREACHABLE_ORIENTATION, String.format(Locale.ROOT,
                "%s at %s is out of reach%s (%d poses tried). %s", what, text(at),
                far ? String.format(Locale.ROOT, " by about %.3f scene units", error) : ": the arm gets there only with the gripper turned the wrong way", tried, next),
                details(at, closer, far ? (float) error : null, next));
    }

    private PlanningException failed(String message, String extra) {
        String worst = blockers.entrySet().stream().max(Map.Entry.comparingByValue()).map(Map.Entry::getKey).orElse(null);
        List<String> names = new ArrayList<>();
        for (Obstacle obstacle : obstacles)
            if (blockers.keySet().stream().anyMatch(hit -> hit.endsWith(" " + obstacle.node.getId() + ".") || hit.startsWith(obstacle.node.getId() + " ")))
                names.add(obstacle.node.getId());
        String next = names.isEmpty() ? worst != null && worst.contains(GROUND) ? "The gripper would touch the ground; the object may be too low to grasp here."
                : "Move the object to a freer or closer place." : "Move " + String.join(", ", names) + " away first.";
        if (names.isEmpty() && worst != null && worst.contains(GROUND)) names.add(GROUND);
        return new PlanningException(names.isEmpty() ? Reason.UNREACHABLE_POSITION : Reason.BLOCKED,
                message + (worst == null ? " The arm cannot follow the approach or lift." : " Most often: " + worst) + " " + next + extra,
                new PlanningException.Details(null, null, null, null, null, null, names.isEmpty() ? null : names, null, next + extra));
    }

    private static PlanningException blocked(String message, List<String> by) {
        return new PlanningException(Reason.BLOCKED, message, new PlanningException.Details(null, null, null, null, null, null, by, null, message));
    }

    private static PlanningException.Details details(Vector3f requested, Vector3f closest, Float error, String suggestion) {
        return new PlanningException.Details(null, requested, closest, null, error, null, null, null, suggestion);
    }

    private static String text(Vector3f v) { return "(" + number(v.x) + ", " + (Float.isNaN(v.y) ? "?" : number(v.y)) + ", " + number(v.z) + ")"; }

    private static String number(float value) { return String.format(Locale.ROOT, "%.3f", value); }

    private final class Snapshot {
        private final float[] angles = JointMotion.angles(joints);
        private final Quaternionf[] rotations = joints.stream().map(j -> j.getChildNode() == null ? null
                : new Quaternionf(j.getChildNode().getLocalRotation())).toArray(Quaternionf[]::new);
        private final SceneNode object, parent;
        private final int index;
        private final Vector3f position, scale;
        private final Quaternionf rotation;

        Snapshot(SceneNode object) {
            this.object = object;
            parent = object.getParent();
            index = parent.indexOfChild(object);
            position = new Vector3f(object.getLocalPosition());
            scale = new Vector3f(object.getLocalScale());
            rotation = new Quaternionf(object.getLocalRotation());
        }

        void restore() {
            if (object.getParent() != parent) {
                if (object.getParent() != null) object.getParent().removeChild(object);
                parent.addChild(index, object);
            }
            object.getLocalPosition().set(position);
            object.getLocalScale().set(scale);
            object.getLocalRotation().set(rotation);
            for (int i = 0; i < angles.length; i++) {
                joints.get(i).setAngle(angles[i]);
                if (rotations[i] != null) joints.get(i).getChildNode().getLocalRotation().set(rotations[i]);
            }
        }
    }
}
