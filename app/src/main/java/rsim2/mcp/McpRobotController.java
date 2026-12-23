package rsim2.mcp;

import com.google.gson.*;
import rsim2.bridge.BridgeManager;
import rsim2.collision.CollisionResult;
import rsim2.collision.CollisionFilter;
import rsim2.motion.*;
import rsim2.physics.PhysicsWorld;
import rsim2.scene.*;
import org.joml.Vector3f;
import java.util.*;


public final class McpRobotController {
    private String lastGripEvent;
    private String taskId;
    private String taskState = "idle";
    private String detail = "";
    private MotionSequence sequence;
    private SceneNode taskRoot;
    private List<Joint> taskJoints = List.of();
    private long stopGeneration;
    private long seekGeneration;
    private List<McpJointTrajectory.Event> events = List.of();
    private int nextEvent;
    private boolean advancedTrajectory;
    private SceneNode interactionRoot;
    private TopDownPickPlanner.Plan pick;
    private McpGripTask grip;
    private boolean captured;
    private ObjectInteractionController interactions = new ObjectInteractionController();
    java.util.function.LongSupplier clock = System::nanoTime;
    private PhysicsWorld physics;
    private McpTaskOutcome outcome;
    private McpTaskOutcome.TcpGoal tcpGoal;
    private JsonObject result;
    private McpSettleMonitor settling;
    private boolean skipSettle;
    private MotionSequence loadedSequence;

    public void setPhysics(PhysicsWorld world) { physics = world; }

    static JsonObject errorDetails(RuntimeException error) {
        if (error instanceof McpToolException tool) return tool.details();
        if (!(error instanceof PlanningException plan)) return null;
        JsonObject details = McpToolException.details("planning");
        details.addProperty("reason", plan.reason().name().toLowerCase(Locale.ROOT));
        if (plan.waypointIndex() != null) details.addProperty("waypoint_index", plan.waypointIndex());
        if (plan.requestedPosition() != null) details.add("requested_position", coordinates(plan.requestedPosition()));
        if (plan.closestPosition() != null) details.add("closest_position", coordinates(plan.closestPosition()));
        if (plan.failedAtPosition() != null) details.add("failed_at_position", coordinates(plan.failedAtPosition()));
        if (plan.positionError() != null) details.addProperty("position_error", plan.positionError());
        if (plan.orientationErrorDegrees() != null) details.addProperty("orientation_error_degrees", plan.orientationErrorDegrees());
        if (plan.blockedBy() != null) {
            JsonArray blockers = new JsonArray();
            plan.blockedBy().forEach(blockers::add);
            details.add("blocked_by", blockers);
        }
        if (plan.collidingPart() != null) details.addProperty("colliding_part", plan.collidingPart());
        if (plan.suggestion() != null) details.addProperty("suggestion", plan.suggestion());
        return details;
    }

    public void useInteractions(SceneNode root, ObjectInteractionController controller) {
        interactionRoot = root;
        interactions = controller;
    }

    public JsonObject execute(String tool, JsonObject args, SceneNode root, List<Joint> joints,
                              MotionPlayer player, boolean aiBusy, Runnable takeControl) {
        return execute(tool, args, root, joints, player, null, aiBusy, takeControl);
    }

    public JsonObject execute(String tool, JsonObject args, SceneNode root, List<Joint> joints,
                              MotionPlayer player, CollisionResult collisions, boolean aiBusy, Runnable takeControl) {
        return execute(tool, args, root, joints, player, collisions, null, null, aiBusy, takeControl);
    }

    public JsonObject execute(String tool, JsonObject args, SceneNode root, List<Joint> joints,
                              MotionPlayer player, CollisionResult collisions, CollisionFilter filter,
                              SceneNode selected, boolean aiBusy, Runnable takeControl) {
        if (root != interactionRoot) {
            interactions = new ObjectInteractionController();
            interactionRoot = root;
        }
        if (!Set.of("move_joints", "pick_object_top_down", "release_object", "execute_trajectory",
                "move_tcp", "capture_object", "get_geometry", "preview_approach", "get_grasp_state",
                "grasp_object", "place_object").contains(tool) && !args.isEmpty())
            throw new IllegalArgumentException("This tool accepts no arguments.");
        return switch (tool) {
            case "get_connection_status" -> {
                JsonObject value = new JsonObject();
                value.addProperty("simulatorConnected", true);
                value.addProperty("robotControlAvailable", canMove() && !aiBusy);
                value.addProperty("stage", "simulation-control");
                value.addProperty("trajectory_control", true);
                yield value;
            }
            case "get_robot_state" -> robotState(joints, player);
            case "get_scene" -> scene(root, joints, selected, filter, collisions);
            case "preview_approach" -> {
                if (!Set.of("object", "tool", "tool_offset").containsAll(args.keySet()))
                    throw new IllegalArgumentException("Unexpected preview argument.");
                SceneNode tip = tool(root, args);
                requireObject(root, args);
                Vector3f offset = args.has("tool_offset") ? vector(args.get("tool_offset"))
                        : ObjectInteractionController.workingOffset(tip);
                yield interactions.previewApproach(root, joints, string(args, "object"), tip.getId(), offset, McpBridge::ensureRequestActive);
            }
            case "get_scene_summary" -> sceneSummary(root, joints, player, filter, collisions, selected);
            case "get_motion" -> McpRobotSnapshot.motion(player);
            case "get_geometry" -> McpRobotSnapshot.geometry(root, args);
            case "get_grasp_state" -> McpGraspState.read(args, root);
            case "get_robot_snapshot" -> {
                JsonObject snapshot = robotState(joints, player);
                snapshot.add("scene", scene(root, joints, selected, filter, collisions));
                snapshot.add("motion", McpRobotSnapshot.motion(player));
                var contacts = McpRobotSnapshot.collisions(collisions);
                contacts.addProperty("status", SceneObservation.collisionStatus(filter, collisions));
                snapshot.add("collisions", contacts);
                snapshot.add("grasp_zones", graspZones(root, joints));
                yield snapshot;
            }
            case "get_task_status" -> taskStatus(player);
            case "stop_motion" -> {
                takeControl.run();
                player.bindJoints(joints);
                player.stop();
                finish("stopped", "Stop requested via MCP");
                yield taskStatus(player);
            }
            case "move_joints" -> args.has("waypoints")
                    ? executeTrajectory(args, root, joints, player, aiBusy, takeControl)
                    : move(args, root, joints, player, aiBusy, takeControl);
            case "execute_trajectory" -> executeTrajectory(args, root, joints, player, aiBusy, takeControl);
            case "move_tcp" -> moveTcp(args, root, joints, player, aiBusy, takeControl);
            case "pick_object_top_down" -> pick(args, root, joints, player, aiBusy, takeControl);
            case "grasp_object" -> graspObject(args, root, joints, player, aiBusy, takeControl);
            case "place_object" -> placeObject(args, root, joints, player, aiBusy, takeControl);
            case "pause_motion" -> {
                if (!currentTask(root, joints, player) || !taskState.equals("running"))
                    throw new IllegalArgumentException("No running MCP task.");
                requireSettled();
                takeControl.run();
                pauseTask(player, joints);
                yield taskStatus(player);
            }
            case "resume_motion" -> {
                if (aiBusy || !canResumeTask(root, joints, player))
                    throw new IllegalArgumentException("No resumable MCP task in the current scene.");
                takeControl.run();
                resumeTask(root, joints, player);
                yield taskStatus(player);
            }
            case "capture_object" -> {
                requireSettled();
                requireIdle(player, aiBusy);
                requireStationary(joints);
                JsonObject capture = args.deepCopy();
                capture.addProperty("type", "capture");
                var event = McpJointTrajectory.event(capture, root, 0);
                takeControl.run();
                applyEvent(root, joints, event);
                JsonObject value = new JsonObject();
                value.addProperty("held_by", event.tool().getId());
                yield value;
            }
            case "release_object" -> {
                requireSettled();
                requireIdle(player, aiBusy);
                requireStationary(joints);
                if (args.size()!=1 || !args.has("object")) throw new IllegalArgumentException("Provide object ID only.");
                requireObject(root, args);
                takeControl.run();
                JsonObject value = new JsonObject();
                value.addProperty("message", interactions.release(root, string(args, "object")));
                yield value;
            }
            default -> throw new IllegalArgumentException("Unknown tool");
        };
    }

    private boolean taskActive() { return taskState.equals("running") || taskState.equals("paused"); }

    public boolean hasActiveTask() { return taskActive(); }

    public boolean pauseTask(MotionPlayer player, List<Joint> joints) {
        if (!taskState.equals("running") || player.getSequence() != sequence || !player.isPlaying()) return false;
        player.bindJoints(joints);
        player.pause();
        taskState = "paused";
        return true;
    }

    public boolean canResumeTask(SceneNode root, List<Joint> joints, MotionPlayer player) {
        return taskState.equals("paused") && currentTask(root, joints, player) && canMove()
                && !player.isPlaying() && !player.isLooping();
    }

    public void resumeTask(SceneNode root, List<Joint> joints, MotionPlayer player) {
        if (!canResumeTask(root, joints, player))
            throw new IllegalArgumentException("No resumable MCP task in the current scene.");
        player.play();
        taskState = "running";
    }

    public String incompleteMotionReason(MotionPlayer player) {
        if (player.getSequence() != sequence || sequence == null || !sequence.isIncomplete()
                || taskActive() || detail.isBlank()) return "";
        return detail;
    }

    private JsonObject executeTrajectory(JsonObject args, SceneNode root, List<Joint> joints,
                                         MotionPlayer player, boolean aiBusy, Runnable takeControl) {
        requireIdle(player, aiBusy);
        validateJointIds(joints);
        var plan = McpJointTrajectory.build(args, root, joints);
        takeControl.run();
        begin(root, joints, player, plan.sequence(), plan.events(), null, true);
        return taskStatus(player);
    }

    private boolean currentTask(SceneNode root, List<Joint> joints, MotionPlayer player) {
        return taskRoot == root && taskJoints.equals(joints) && player.getSequence() == loadedSequence
                && player.getStopGeneration() == stopGeneration && player.getSeekGeneration() == seekGeneration;
    }

    private void requireIdle(MotionPlayer player, boolean aiBusy) {
        if (!canMove()) throw new IllegalArgumentException("Clear E-stop and disable Sim2Real sync before controlling the simulation.");
        if (aiBusy || player.isPlaying() || taskActive() && settling == null) throw new IllegalArgumentException("Motion is busy. Stop the current task before starting another.");
    }

    private void requireSettled() {
        if (settling != null) throw new IllegalArgumentException("The last motion has finished playing but the arm or an object is still settling. Call wait_for_task, then retry.");
    }

    private static void requireStationary(List<Joint> joints) {
        for (Joint joint : joints) {
            var motor = joint.getMotor();
            if (motor != null && (Math.abs(motor.getCurrentVelocity()) > .001f
                    || Math.abs(motor.getTargetAngleRadians() - joint.getCurrentAngleRadians()) > .001f))
                throw new IllegalArgumentException("Stop joint motion before attaching or releasing an object.");
        }
    }

    private static void validateJointIds(List<Joint> joints) {
        Set<String> ids = new HashSet<>();
        for (Joint joint : joints) {
            String id = joint.getId();
            if (id == null || id.isBlank() || !id.equals(id.trim()) || !ids.add(id.toLowerCase(Locale.ROOT)))
                throw new IllegalArgumentException("Robot joint IDs must be unique and nonblank.");
        }
    }

    private boolean canMove() {
        var bridge = BridgeManager.getInstance();
        return !bridge.getSafetyFilter().isEmergencyStopActive()
                && !bridge.isLiveSyncEnabled() && !bridge.isDigitalTwinEnabled();
    }

    private JsonObject move(JsonObject args, SceneNode root, List<Joint> joints, MotionPlayer player,
                            boolean aiBusy, Runnable takeControl) {
        if (args.size() != 1 || !args.has("targets_degrees") || !args.get("targets_degrees").isJsonObject())
            throw new IllegalArgumentException("Provide only targets_degrees: an object mapping exact joint IDs to degrees.");
        requireIdle(player, aiBusy);
        JsonObject targets = args.getAsJsonObject("targets_degrees");
        if (targets.isEmpty()) throw new IllegalArgumentException("At least one target is required.");
        validateJointIds(joints);
        Map<Joint, Float> validated = new LinkedHashMap<>();
        for (var entry : targets.entrySet()) {
            List<Joint> matches = joints.stream().filter(j -> entry.getKey().equals(j.getId())).toList();
            if (matches.size() != 1) throw McpToolException.unknownJoint("Unknown or ambiguous joint: " + entry.getKey(), entry.getKey(), joints);
            Joint joint = matches.get(0);
            JsonElement value = entry.getValue();
            if (!value.isJsonPrimitive() || !value.getAsJsonPrimitive().isNumber()) throw new IllegalArgumentException("Joint target must be a number.");
            double degrees = value.getAsDouble();
            double radians = Math.toRadians(degrees);
            if (joint.getType() == JointType.FIXED || joint.getMotor() == null)
                throw McpToolException.unknownJoint("Joint cannot move: " + entry.getKey(), entry.getKey(), joints);
            if (!Double.isFinite(radians)) throw new IllegalArgumentException("Joint target must be finite: " + entry.getKey());
            if (radians < joint.getMinLimit() - 1e-7 || radians > joint.getMaxLimit() + 1e-7)
                throw McpToolException.jointLimit("Invalid target or limit exceeded for " + entry.getKey(), joint, degrees, null);
            validated.put(joint, (float) radians);
        }
        takeControl.run();
        player.bindJoints(joints);
        player.pause();
        float[] start = JointMotion.angles(joints);
        validated.forEach((joint, radians) -> joint.getMotor().setTargetAngleRadians(radians));
        begin(root, joints, player, JointMotion.fromTargets("MCP move", joints, start), List.of(), null, false);
        return taskStatus(player);
    }

    private void begin(SceneNode root, List<Joint> joints, MotionPlayer player, MotionSequence motion,
                       List<McpJointTrajectory.Event> events, TopDownPickPlanner.Plan pick, boolean advancedTrajectory) {
        if (settling != null) endSettling(root, joints, player);
        player.bindJoints(joints);
        sequence = motion;
        this.pick = pick;
        this.events = events;
        this.advancedTrajectory = advancedTrajectory;
        captured = false;
        nextEvent = 0;
        taskId = UUID.randomUUID().toString();
        taskRoot = root;
        taskJoints = List.copyOf(joints);
        detail = "";
        result = null;
        tcpGoal = null;
        grip = null;
        settling = null;
        outcome = new McpTaskOutcome(root, taskJoints, motion, physics);
        taskState = sequence == null && physics == null ? "completed" : "running";
        if (sequence != null) {
            sequence.setIncomplete(pick != null || !events.isEmpty());
            if (pick != null) sequence.addRestTime(pick.captureTime());
            for (var event : events) sequence.addRestTime(event.time());
            player.loadSequence(sequence);
            if (pick != null) player.rememberInteractionStart(pick.object(), interactions);
            for (var event : events) player.rememberInteractionStart(event.object(), interactions);
            if (advancedTrajectory) for (SceneNode object : ObjectInteractionController.objects(root))
                player.rememberInteractionStart(object, interactions);
            player.setPlaybackSpeed(1);
            player.play();
        } else if (physics == null) result = outcome.describe(taskState, null, null, interactions);
        else settled();
        loadedSequence = player.getSequence();
        stopGeneration = player.getStopGeneration();
        seekGeneration = player.getSeekGeneration();
    }

    public void afterStep(SceneNode root, List<Joint> joints, MotionPlayer player, String blocked) {
        if (!taskActive()) return;
        if (taskRoot != root || !taskJoints.equals(joints)) {
            player.bindJoints(taskJoints);
            player.stop();
            player.bindJoints(joints);
            finish("interrupted", "Scene changed");
        } else if (!canMove()) {
            player.bindJoints(joints);
            player.stop();
            finish("stopped", "E-stop or hardware synchronization enabled");
        } else if (blocked != null) finish("blocked", blocked);
        else if (!currentTask(root, joints, player)) {
            if (player.getSequence() == sequence) player.stop();
            finish("interrupted", "Motion replaced, sought or stopped");
        } else if (taskState.equals("paused")) {
            if (player.isPlaying()) {
                player.pause();
                finish("interrupted", "Use Resume Motion to resume the MCP task.");
            }
        }
        else if (pick != null) {
            try {
                if (player.isLooping() || sequence.isLoop()) throw new IllegalArgumentException("Pick trajectory cannot loop.");
                if (!player.isPlaying() && player.getCurrentTime() < player.getDuration()) {
                    finish("interrupted", "Pick paused");
                    return;
                }
                detail = player.getCurrentTime() < pick.rotateTime() ? "approaching_above"
                        : player.getCurrentTime() < pick.descendTime() ? "orienting_downward"
                        : !captured ? "descending_to_capture" : "lifting";
                if (ObjectInteractionController.findNode(root, pick.object().getId()) != pick.object()
                        || ObjectInteractionController.findNode(root, pick.tool().getId()) != pick.tool())
                    throw new IllegalArgumentException("Pick object or tool removed.");
                if (!captured && !pick.objectPose().equals(pick.object().getWorldTransform(), interactions.planPoseTolerance(pick.object())))
                    throw new IllegalArgumentException("Object moved after pick planning.");
                if (!captured && player.getCurrentTime() >= pick.captureTime() - .00001f) {
                    if (TopDownPickPlanner.direction(pick.tool(), pick.axis()).dot(new Vector3f(0,-1,0)) < .999f)
                        throw new IllegalArgumentException("Tool is not vertical at capture.");
                    interactions.captureAtContact(root, joints, pick.object(), pick.tool(), pick.offset());
                    captured = true;
                }
                if (captured && !interactions.isHeld(pick.object())) throw new IllegalArgumentException("Object is no longer held.");
                if (!player.isPlaying()) {
                    if (player.getCurrentTime() < player.getDuration()) finish("interrupted", "Pick paused");
                    else if (!settled()) return;
                    else if (!captured || ObjectInteractionController.objectCenter(pick.object()).y - pick.initialObjectY() < pick.liftDistance() - .005f)
                        throw new IllegalArgumentException("Pick ended without verified capture and requested lift.");
                    else finish("completed", "Capture and upward lift verified");
                }
            } catch (RuntimeException e) {
                player.bindJoints(joints);
                player.stop();
                finish("blocked", e.getMessage());
            }
        } else if (advancedTrajectory) {
            try {
                if (player.isLooping()) throw new IllegalArgumentException("MCP trajectories run once.");
                if (!player.isPlaying() && player.getCurrentTime() < player.getDuration()) {
                    finish("interrupted", "Motion paused outside MCP");
                    return;
                }
                if (nextEvent < events.size() && player.getCurrentTime() >= events.get(nextEvent).time() - .00001f) {
                    applyEvent(root, joints, events.get(nextEvent));
                    nextEvent++;
                }
                if (grip != null) {
                    detail = grip.phase(player.getCurrentTime());
                    String problem = grip.problem(root, player.getCurrentTime(), interactions);
                    if (problem != null) throw new IllegalArgumentException(problem);
                    if (player.isPlaying() || !settled()) return;
                    problem = grip.verify(interactions);
                    finish(problem == null ? "completed" : "blocked", problem == null ? grip.success() : problem);
                    return;
                }
                if (!player.isPlaying() && settled()) finish("completed", "Trajectory finished");
            } catch (RuntimeException e) {
                player.stop();
                finish("blocked", e.getMessage());
            }
        } else if (!player.isPlaying()) {
            if (sequence != null && player.getCurrentTime() < player.getDuration()) finish("interrupted", "");
            else if (settled()) finish("completed", "");
        }
    }

    private boolean settled() {
        if (physics == null) return true;
        if (settling == null) {
            settling = new McpSettleMonitor(outcome, clock.getAsLong(), physics, interactions);
            return skipSettle;
        }
        return settling.update(clock.getAsLong(), physics, interactions) || skipSettle;
    }

    private void endSettling(SceneNode root, List<Joint> joints, MotionPlayer player) {
        skipSettle = true;
        try { afterStep(root, joints, player, null); }
        finally { skipSettle = false; }
    }


    public float limitDelta(float delta, MotionPlayer player) {
        if (!taskState.equals("running")) return delta;
        if (advancedTrajectory || pick != null) {
            player.setPlaybackSpeed(1);
            float time = player.getCurrentTime();
            if (!player.isSegmentedMotion()) {
                float stop = nextEvent < events.size() ? events.get(nextEvent).time()
                        : pick != null && !captured ? pick.captureTime() : time;
                return stop > time ? Math.min(delta, stop - time) : delta;
            }
            for (Keyframe frame : sequence.getKeyframes())
                if (frame.getTimeSeconds() > time) return Math.min(delta, frame.getTimeSeconds() - time);
        }
        return delta;
    }

    private void applyEvent(SceneNode root, List<Joint> joints, McpJointTrajectory.Event event) {
        if (ObjectInteractionController.findNode(root, event.object().getId()) != event.object()
                || !event.isRelease() && ObjectInteractionController.findNode(root, event.tool().getId()) != event.tool())
            throw new IllegalArgumentException("Trajectory event object or tool was removed or replaced.");
        if (event.isRelease()) interactions.release(root, event.object().getId());
        else interactions.captureAtContact(root, joints, event.object(), event.tool(), event.offset());
    }

    private JsonObject moveTcp(JsonObject args, SceneNode root, List<Joint> joints, MotionPlayer player,
                              boolean aiBusy, Runnable takeControl) {
        requireIdle(player, aiBusy);
        validateJointIds(joints);
        if (!Set.of("tool", "tool_offset", "tool_axis", "waypoints", "direction_tolerance_degrees",
                "unrequested_direction", "path_mode").containsAll(args.keySet())
                || !args.has("waypoints") || !args.get("waypoints").isJsonArray())
            throw new IllegalArgumentException("Provide tool, tool_offset and Cartesian waypoints.");
        JsonArray input = args.getAsJsonArray("waypoints");
        if (input.isEmpty() || input.size() > 32) throw new IllegalArgumentException("Provide 1 to 32 Cartesian waypoints.");
        Vector3f axis = args.has("tool_axis") ? unitVector(args.get("tool_axis")) : null;
        TcpPathOptions options = TcpPathOptions.DEFAULT.withUnrequestedDirection(TcpPathOptions.UnrequestedDirection.BEST_EFFORT);
        if (args.has("direction_tolerance_degrees"))
            options = options.withDirectionTolerance(number(args.get("direction_tolerance_degrees")));
        if (args.has("unrequested_direction"))
            options = options.withUnrequestedDirection(choice(args, "unrequested_direction", TcpPathOptions.UnrequestedDirection.values()));
        if (args.has("path_mode")) options = options.withPathMode(choice(args, "path_mode", TcpPathOptions.PathMode.values()));
        Vector3f goalPosition = null, goalDirection = null;
        List<TopDownPickPlanner.TcpWaypoint> waypoints = new ArrayList<>();
        for (JsonElement item : input) {
            JsonObject waypoint = item.getAsJsonObject();
            if (!Set.of("position", "direction", "joints", "path_mode").containsAll(waypoint.keySet())
                    || !(waypoint.has("position") || waypoint.has("joints")))
                throw new IllegalArgumentException("A Cartesian waypoint accepts position, optional direction, joints and path_mode.");
            Vector3f direction = waypoint.has("direction") ? unitVector(waypoint.get("direction")) : null;
            if (direction != null && axis == null) throw new IllegalArgumentException("Specify tool_axis to request a direction.");
            Map<Joint, Float> targets = new LinkedHashMap<>();
            if (waypoint.has("joints")) {
                if (!waypoint.get("joints").isJsonObject() || waypoint.getAsJsonObject("joints").isEmpty())
                    throw new IllegalArgumentException("joints must map joint IDs to target degrees.");
                for (var entry : waypoint.getAsJsonObject("joints").entrySet()) {
                    Joint joint = joints.stream().filter(j -> j.getId().equals(entry.getKey())).findFirst()
                            .orElseThrow(() -> McpToolException.unknownJoint("Unknown joint: " + entry.getKey(), entry.getKey(), joints));
                    float degrees = number(entry.getValue()), radians = (float) Math.toRadians(degrees);
                    if (joint.getMotor() == null) throw McpToolException.unknownJoint("Joint cannot move: " + joint.getId(), joint.getId(), joints);
                    if (radians < joint.getMinLimit() - 1e-4f || radians > joint.getMaxLimit() + 1e-4f)
                        throw McpToolException.jointLimit("Target outside the limits of " + joint.getId(), joint, degrees, waypoints.size());
                    targets.put(joint, radians);
                }
            }
            Vector3f position = waypoint.has("position") ? vector(waypoint.get("position")) : null;
            if (position != null) goalPosition = position;
            if (direction != null) goalDirection = direction;
            else if (options.unrequestedDirection() == TcpPathOptions.UnrequestedDirection.FREE) goalDirection = null;
            waypoints.add(new TopDownPickPlanner.TcpWaypoint(position, direction, targets, waypoint.has("path_mode")
                    ? choice(waypoint, "path_mode", TcpPathOptions.PathMode.values()) : null));
        }
        SceneNode tip = tool(root, args);
        Vector3f offset = vector(args.get("tool_offset"));
        TcpPathResult path = new TopDownPickPlanner().planTcpPath(root, joints, tip, offset, axis, waypoints, options);
        takeControl.run();
        begin(root, joints, player, path.sequence(), List.of(), null, true);
        var last = path.waypoints().getLast();
        if (goalPosition == null) goalPosition = last.requestedPosition();
        if (goalDirection == null && axis != null && options.unrequestedDirection() != TcpPathOptions.UnrequestedDirection.FREE)
            goalDirection = TopDownPickPlanner.direction(tip, axis);
        tcpGoal = new McpTaskOutcome.TcpGoal(tip, offset, axis, goalPosition, goalDirection,
                options.directionToleranceDegrees(), last.achievedPosition().distance(goalPosition));
        JsonObject status = taskStatus(player);
        status.add("planned_waypoints", plannedWaypoints(path));
        return status;
    }

    private static JsonArray plannedWaypoints(TcpPathResult path) {
        JsonArray values = new JsonArray();
        for (var waypoint : path.waypoints()) {
            JsonObject item = new JsonObject();
            item.addProperty("waypoint_index", waypoint.index());
            item.addProperty("path_mode", waypoint.pathMode().name().toLowerCase(Locale.ROOT));
            item.addProperty("time_seconds", waypoint.timeSeconds());
            item.addProperty("position_error", waypoint.positionError());
            if (waypoint.orientationErrorDegrees() != null)
                item.addProperty("orientation_error_degrees", waypoint.orientationErrorDegrees());
            if (waypoint.maxPathOrientationErrorDegrees() != null)
                item.addProperty("max_path_orientation_error_degrees", waypoint.maxPathOrientationErrorDegrees());
            values.add(item);
        }
        return values;
    }

    private static <T extends Enum<T>> T choice(JsonObject args, String name, T[] values) {
        String requested = string(args, name);
        List<String> names = Arrays.stream(values).map(v -> v.name().toLowerCase(Locale.ROOT)).toList();
        int index = names.indexOf(requested);
        if (index < 0) throw new IllegalArgumentException(name + " must be one of: " + String.join(", ", names) + ".");
        return values[index];
    }

    private JsonObject pick(JsonObject args, SceneNode root, List<Joint> joints, MotionPlayer player, boolean aiBusy, Runnable takeControl) {
        Set<String> allowed = Set.of("object", "tool", "tool_offset", "tool_axis", "clearance", "lift_distance");
        if (!allowed.containsAll(args.keySet()) || !args.keySet().containsAll(Set.of("object", "tool", "tool_offset", "tool_axis")))
            throw new IllegalArgumentException("Provide object, tool, calibrated tool_offset and local tool_axis; optional clearance and lift_distance.");
        requireIdle(player, aiBusy);
        validateJointIds(joints);
        requireObject(root, args);
        tool(root, args);
        float clearance = args.has("clearance") ? number(args.get("clearance")) : .15f;
        float lift = args.has("lift_distance") ? number(args.get("lift_distance")) : .1f;
        TopDownPickPlanner.Plan planned = new TopDownPickPlanner().plan(root, joints,
                string(args, "object"), string(args, "tool"),
                vector(args.get("tool_offset")), vector(args.get("tool_axis")), clearance, lift);
        takeControl.run();
        begin(root, joints, player, planned.sequence(), List.of(), planned, false);
        tcpGoal = new McpTaskOutcome.TcpGoal(planned.tool(), planned.offset(), null, null, null, 0, 0);
        detail = "Single trajectory: above object, orient downward, descend, capture, lift";
        return taskStatus(player);
    }

    private JsonObject graspObject(JsonObject args, SceneNode root, List<Joint> joints, MotionPlayer player,
                                   boolean aiBusy, Runnable takeControl) {
        if (!Set.of("object", "tool", "approach", "lift_distance").containsAll(args.keySet()) || !args.has("object"))
            throw new IllegalArgumentException("Provide object; optional tool, approach and lift_distance.");
        requireIdle(player, aiBusy);
        validateJointIds(joints);
        SceneNode object = requireObject(root, args);
        SceneNode tip = GraspPlanner.zone(root, joints, args.has("tool") ? tool(root, args) : null).getTool();
        if (interactions.isHeld(object)) throw new IllegalArgumentException(object.getId() + " is already held by "
                + interactions.holderOf(object).getId() + ". Use place_object to put it down.");
        for (SceneNode other : ObjectInteractionController.objects(root))
            if (interactions.isHeld(other) && interactions.holderOf(other) == tip) throw new IllegalArgumentException(
                    tip.getId() + " already holds " + other.getId() + ". Put it down with place_object first.");
        var approach = args.has("approach") ? choice(args, "approach", GraspPlanner.Approach.values()) : GraspPlanner.Approach.AUTO;
        Float lift = args.has("lift_distance") ? number(args.get("lift_distance")) : null;
        var plan = new GraspPlanner().planGrasp(root, joints, new GraspPlanner.GraspRequest(object, tip, approach, lift,
                physics != null, GraspPlanner.DEFAULT_BUDGET_MILLIS));
        takeControl.run();
        return beginGrip(root, joints, player, new McpGripTask(plan), plan.graspPoint());
    }

    private JsonObject placeObject(JsonObject args, SceneNode root, List<Joint> joints, MotionPlayer player,
                                   boolean aiBusy, Runnable takeControl) {
        if (!Set.of("object", "position", "on", "yaw_degrees", "retreat").containsAll(args.keySet()) || !args.has("position") && !args.has("on"))
            throw new IllegalArgumentException("Provide position, or on with an object ID; optional object, yaw_degrees and retreat.");
        requireIdle(player, aiBusy);
        validateJointIds(joints);
        List<SceneNode> held = ObjectInteractionController.objects(root).stream().filter(interactions::isHeld).toList();
        String heldIds = String.join(", ", held.stream().map(SceneNode::getId).toList());
        if (held.isEmpty()) throw new IllegalArgumentException("No object is held. Call grasp_object first.");
        if (!args.has("object") && held.size() > 1) throw new IllegalArgumentException("Several objects are held; set object to one of: " + heldIds + ".");
        SceneNode object = args.has("object") ? requireObject(root, args) : held.getFirst();
        if (!interactions.isHeld(object)) throw new IllegalArgumentException(object.getId() + " is not held. Held: " + heldIds + ".");
        String on = args.has("on") ? string(args, "on") : null;
        SceneNode support = null;
        if (on != null && !on.equalsIgnoreCase("ground")) {
            support = ObjectInteractionController.findNode(root, on);
            if (support == null || support == root || support.isRobotPart()) throw McpToolException.unknownObject("Support object not found: " + on, on, root);
            if (support == object) throw new IllegalArgumentException("An object cannot be placed on itself.");
        } else if (!args.has("position")) throw new IllegalArgumentException("Provide position [x, z] on the ground.");
        Vector3f position = args.has("position") ? placePosition(args.get("position")) : ObjectInteractionController.objectCenter(support);
        if (support != null) position.y = Float.NaN;
        else if (on != null) position.y = 0;
        Map<Joint, Float> jaws = new LinkedHashMap<>();
        for (Joint joint : joints) if (interactions.grippedBy(joint) == object) jaws.put(joint, McpTaskOutcome.angle(joint, physics));
        Float yaw = args.has("yaw_degrees") ? Float.valueOf((float) Math.toRadians(number(args.get("yaw_degrees")))) : null;
        Float retreat = args.has("retreat") ? Float.valueOf(number(args.get("retreat"))) : null;
        var plan = new GraspPlanner().planPlace(root, joints, new GraspPlanner.PlaceRequest(object, interactions.holderOf(object),
                position, support, yaw, retreat, physics != null, jaws, GraspPlanner.DEFAULT_BUDGET_MILLIS));
        takeControl.run();
        return beginGrip(root, joints, player, new McpGripTask(plan), null);
    }

    private JsonObject beginGrip(SceneNode root, List<Joint> joints, MotionPlayer player, McpGripTask task, Vector3f offset) {
        begin(root, joints, player, task.sequence(), task.events(), null, true);
        grip = task;
        if (offset != null) tcpGoal = new McpTaskOutcome.TcpGoal(task.tool(), offset, null, null, null, 0, 0);
        detail = task.phase(0);
        JsonObject status = taskStatus(player);
        status.add("plan", task.plan());
        return status;
    }

    private static Vector3f placePosition(JsonElement value) {
        if (value != null && value.isJsonArray() && value.getAsJsonArray().size() == 2)
            return new Vector3f(number(value.getAsJsonArray().get(0)), Float.NaN, number(value.getAsJsonArray().get(1)));
        return vector(value);
    }

    static float number(JsonElement value) {
        if (value == null || !value.isJsonPrimitive() || !value.getAsJsonPrimitive().isNumber() || !Float.isFinite(value.getAsFloat()))
            throw new IllegalArgumentException("Expected a finite number.");
        return value.getAsFloat();
    }

    static Vector3f vector(JsonElement value) {
        if (value == null || !value.isJsonArray() || value.getAsJsonArray().size()!=3) throw new IllegalArgumentException("Expected a three-number vector.");
        JsonArray a=value.getAsJsonArray();
        return new Vector3f(number(a.get(0)),number(a.get(1)),number(a.get(2)));
    }

    private static Vector3f unitVector(JsonElement value) {
        Vector3f vector = vector(value);
        if (!Float.isFinite(vector.lengthSquared()) || vector.lengthSquared() < .000001f)
            throw new IllegalArgumentException("Expected a finite, nonzero direction.");
        return vector.normalize();
    }

    static String string(JsonObject args, String name) {
        JsonElement value = args.get(name);
        if (value == null || !value.isJsonPrimitive() || !value.getAsJsonPrimitive().isString() || value.getAsString().isBlank())
            throw new IllegalArgumentException("Expected a nonblank string for " + name);
        return value.getAsString();
    }

    static SceneNode tool(SceneNode root, JsonObject args) {
        SceneNode tool = ObjectInteractionController.findNode(root, string(args, "tool"));
        if (tool == null || tool == root || !tool.isRobotPart())
            throw McpToolException.unknownTool("Invalid robot tool: " + string(args, "tool"), string(args, "tool"), root);
        return tool;
    }

    static SceneNode requireObject(SceneNode root, JsonObject args) {
        String id = string(args, "object");
        SceneNode object = ObjectInteractionController.findNode(root, id);
        if (object == null) throw McpToolException.unknownObject("Environment object not found: " + id, id, root);
        return object;
    }

    public void disable(MotionPlayer player, List<Joint> joints) {
        if (settling != null && taskActive()) endSettling(taskRoot, joints, player);
        if (taskActive()) {
            player.bindJoints(joints);
            player.stop();
            finish("stopped", "MCP disabled");
        }
    }

    private void finish(String state, String reason) {
        if (!taskActive()) return;
        taskState = state;
        detail = reason;
        McpSettleMonitor settled = physics == null || "Scene changed".equals(reason) ? null : settling;
        settling = null;
        result = "Scene changed".equals(reason) ? sceneChangedResult() : outcome.describe(state, tcpGoal, physics, interactions);
        if (settled != null) settled.describe(result);
        if (grip != null && !"Scene changed".equals(reason)) grip.describe(result, interactions);
        if (sequence == null || !"completed".equals(state)) return;
        if (pick != null) {
            sequence.addEvent(new MotionEvent(pick.captureTime(), pick.object().getId(), pick.tool().getId(), pick.offset()));
        }
        for (var event : events) {
            sequence.addEvent(new MotionEvent(event.time(), event.object().getId(),
                    event.isRelease() ? null : event.tool().getId(),
                    event.isRelease() ? new Vector3f() : event.offset()));
        }
        sequence.setIncomplete(false);
    }

    private static JsonObject sceneChangedResult() {
        JsonObject value = new JsonObject();
        value.addProperty("reached_target", false);
        value.addProperty("detail", "The scene changed during the task, so the outcome was not measured.");
        return value;
    }

    private JsonObject sceneSummary(SceneNode root, List<Joint> joints, MotionPlayer player, CollisionFilter filter,
                                    CollisionResult collisions, SceneNode selected) {
        JsonObject value = McpSceneSummary.describe(root, joints, player, interactions, filter, collisions, selected);
        value.addProperty("physics_active", physics != null);
        if (physics != null) value.add("physics_robot_contacts", McpTaskOutcome.contacts(physics));
        return value;
    }

    private void addMeasured(JsonObject item, Joint joint) {
        if (!McpTaskOutcome.isMeasured(joint, physics)) return;
        float measured = physics.measuredAngle(joint);
        item.addProperty("measured_degrees", Math.toDegrees(measured));
        item.addProperty("tracking_error_degrees", Math.toDegrees(joint.getCurrentAngleRadians() - measured));
    }

    public void noteGripEvent(String event) { lastGripEvent = event; }

    private JsonArray graspZones(SceneNode root, List<Joint> joints) {
        JsonArray result = new JsonArray();
        for (rsim2.collision.GraspZone zone : rsim2.collision.GraspZone.find(root, joints)) {
            JsonObject value = new JsonObject();
            SceneNode tool = zone.getTool();
            Vector3f point = zone.graspPointToolLocal();
            value.addProperty("tool", tool.getId());
            value.add("grasp_point_tool_local", coordinates(point));
            value.add("grasp_point_world", coordinates(tool.getWorldTransform().transformPosition(new Vector3f(point))));
            JsonArray jaws = new JsonArray();
            for (Joint jaw : zone.getJaws()) {
                JsonObject item = new JsonObject();
                item.addProperty("joint", jaw.getId());
                item.addProperty("angle_degrees", Math.toDegrees(jaw.getCurrentAngleRadians()));
                addMeasured(item, jaw);
                item.addProperty("closed_degrees_estimate", Math.toDegrees(zone.closedAngle(jaw)));
                item.addProperty("open_degrees_estimate", Math.toDegrees(zone.openAngle(jaw)));
                SceneNode gripped = interactions.grippedBy(jaw);
                item.addProperty("gripping", gripped == null ? null : gripped.getId());
                jaws.add(item);
            }
            value.add("jaws", jaws);
            JsonArray inside = new JsonArray();
            for (SceneNode object : ObjectInteractionController.objects(root)) {
                if (!interactions.isHeld(object) && zone.contains(object)) inside.add(object.getId());
            }
            value.add("free_objects_in_zone", inside);
            result.add(value);
        }
        return result;
    }

    private JsonObject taskStatus(MotionPlayer player) {
        JsonObject value = new JsonObject();
        value.addProperty("task_id", taskId);
        value.addProperty("state", taskState);
        value.addProperty("detail", detail);
        value.addProperty("motion_mode", player.isSegmentedMotion() ? "segmented" : "continuous");
        if (lastGripEvent != null) value.addProperty("last_grip_event", lastGripEvent);
        if (pick != null) value.addProperty("capture_verified", captured);
        if (!events.isEmpty()) {
            value.addProperty("events_completed", nextEvent);
            value.addProperty("events_total", events.size());
        }
        if (taskActive() && sequence != null && player.getSequence() == sequence) {
            float duration = player.getDuration(), elapsed = Math.min(player.getCurrentTime(), duration);
            value.addProperty("elapsed_seconds", elapsed);
            value.addProperty("duration_seconds", duration);
            value.addProperty("progress", duration > 0 ? elapsed / duration : 1);
        }
        if (settling != null) value.addProperty("settling", true);
        if (result != null) value.add("result", result.deepCopy());
        return value;
    }

    private JsonObject robotState(List<Joint> joints, MotionPlayer player) {
        JsonObject value = new JsonObject();
        JsonArray array = new JsonArray();
        for (Joint joint : joints) {
            JsonObject item = new JsonObject();
            item.addProperty("id", joint.getId());
            item.addProperty("type", joint.getType().name());
            item.addProperty("angle_degrees", Math.toDegrees(joint.getCurrentAngleRadians()));
            addMeasured(item, joint);
            item.addProperty("min_degrees", Math.toDegrees(joint.getMinLimit()));
            item.addProperty("max_degrees", Math.toDegrees(joint.getMaxLimit()));
            item.addProperty("parent", joint.getParentNode() == null ? null : joint.getParentNode().getId());
            item.addProperty("child", joint.getChildNode() == null ? null : joint.getChildNode().getId());
            item.add("axis_local", coordinates(joint.getAxis()));
            item.add("zero_rotation_xyzw", McpRobotSnapshot.rotation(joint.getOriginRotation()));
            item.addProperty("motor_type", joint.getMotorType());
            item.addProperty("pin", joint.getPin());
            item.addProperty("servo_output", joint.getServoOutput().name());
            if (joint.getServoOutput() == rsim2.scene.ServoOutput.PCA9685) item.addProperty("i2c_address", joint.getI2cAddress());
            item.addProperty("min_pulse_us", joint.getMinPulseUs());
            item.addProperty("max_pulse_us", joint.getMaxPulseUs());
            item.addProperty("inverted", joint.isInverted());
            item.addProperty("zero_offset_degrees", joint.getZeroOffsetDeg());
            var motor = joint.getMotor();
            if (motor != null) {
                item.addProperty("target_degrees", Math.toDegrees(motor.getTargetAngleRadians()));
                item.addProperty("velocity_degrees_per_second", Math.toDegrees(motor.getCurrentVelocity()));
                item.addProperty("speed_limit_degrees_per_second", Math.toDegrees(motor.getEffectiveCruiseSpeed()));
                item.addProperty("acceleration_degrees_per_second_squared", Math.toDegrees(motor.getAcceleration()));
                item.addProperty("motor_status", motor.getMotionStatus());
            }
            array.add(item);
        }
        value.add("joints", array);
        value.addProperty("playing", player.isPlaying());
        value.addProperty("e_stop", BridgeManager.getInstance().getSafetyFilter().isEmergencyStopActive());
        value.addProperty("motion_allowed", canMove());
        value.addProperty("physics_active", physics != null);
        value.add("last_task", taskStatus(player));
        return value;
    }

    private JsonObject scene(SceneNode root, List<Joint> joints, SceneNode selected, CollisionFilter filter, CollisionResult collisions) {
        JsonObject value = new JsonObject();
        JsonArray nodes = new JsonArray();
        if (root != null) visit(root, nodes);
        value.add("nodes", nodes);
        var summary = SceneObservation.describe(root, joints, selected, interactions, filter, collisions);
        value.add("position_units", summary.get("position_units"));
        value.add("world_up", summary.get("world_up"));
        value.addProperty("matrix_order", "column_major");
        value.add("summary", summary);
        return value;
    }

    private void visit(SceneNode node, JsonArray nodes) {
        JsonObject item = new JsonObject();
        item.addProperty("id", node.getId());
        item.addProperty("parent", node.getParent() == null ? null : node.getParent().getId());
        Vector3f position = node.getWorldTransform().getTranslation(new Vector3f());
        item.add("world_position", coordinates(position));
        item.addProperty("robot_part", node.isRobotPart());
        item.add("local_position", coordinates(node.getLocalPosition()));
        item.add("local_scale", coordinates(node.getLocalScale()));
        item.add("local_rotation_xyzw", McpRobotSnapshot.rotation(node.getLocalRotation()));
        item.add("world_transform", McpRobotSnapshot.matrix(node.getWorldTransform()));
        item.add("meshes", McpRobotSnapshot.meshes(node));
        if (node.getCollisionShape() != null) item.add("collision_shape", McpRobotSnapshot.shape(node.getCollisionShape()));
        if (interactions.isHeld(node) && interactions.holderOf(node) != null) item.addProperty("held_by", interactions.holderOf(node).getId());
        var bounds = ObjectInteractionController.objectBounds(node);
        item.add("bounds_min", coordinates(bounds.getMin()));
        item.add("bounds_max", coordinates(bounds.getMax()));
        if (node.isRobotPart()) {
            item.add("derived_tcp_offset", coordinates(ObjectInteractionController.captureOffset(node, new Vector3f())));
            item.add("local_x_world", coordinates(TopDownPickPlanner.direction(node, new Vector3f(1,0,0))));
            item.add("local_y_world", coordinates(TopDownPickPlanner.direction(node, new Vector3f(0,1,0))));
            item.add("local_z_world", coordinates(TopDownPickPlanner.direction(node, new Vector3f(0,0,1))));
        }
        nodes.add(item);
        for (SceneNode child : node.getChildren()) visit(child, nodes);
    }

    static JsonArray coordinates(Vector3f point) {
        return SceneObservation.xyz(point);
    }
}
