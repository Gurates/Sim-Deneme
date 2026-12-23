package rsim2.mcp;

import com.google.gson.JsonArray;
import com.google.gson.JsonObject;
import org.joml.Matrix4f;
import org.joml.Quaternionf;
import org.joml.Vector3f;
import rsim2.bridge.BridgeManager;
import rsim2.collision.AABB;
import rsim2.collision.BoxShape;
import rsim2.collision.CollisionFilter;
import rsim2.collision.CollisionResult;
import rsim2.collision.CollisionShape;
import rsim2.collision.CompoundShape;
import rsim2.collision.ConvexMeshShape;
import rsim2.collision.GraspZone;
import rsim2.collision.OBB;
import rsim2.graphics.Mesh;
import rsim2.motion.MotionPlayer;
import rsim2.scene.Joint;
import rsim2.scene.JointType;
import rsim2.scene.ObjectInteractionController;
import rsim2.scene.SceneNode;
import rsim2.scene.SceneObservation;

import java.math.BigDecimal;
import java.math.MathContext;
import java.math.RoundingMode;
import java.util.*;

final class McpSceneSummary {
    static final int MAX_OBJECTS = 12;
    private static final int MAX_JOINTS = 60, MAX_ROBOTS = 6, MAX_LINKS = 4, MAX_CONTACTS = 5, MAX_NOTES = 12, MAX_PARTS = 12, MAX_OMITTED = 40;
    private static final int VERTEX_BUDGET = 3_000_000, MAX_BOX_VERTICES = 4096, JAW_STEPS = 16;
    private static final float AXIS_SNAP = .77f;
    private static final String LEGEND = "Scene units and degrees. deg and tcp are commanded values. "
            + "dir = world axes, up/down = +Y/-Y. size = extents along own x,y,z. "
            + "yaw = heading about +Y (+X toward -Z). tilt = own y against world up. "
            + "points = tool axis nearest to the direction origin-to-TCP. "
            + "fingertips_beyond_tcp = how far the gripper extends past the TCP along points, largest over all jaw angles: "
            + "when pointing straight down, keep the TCP more than this above any surface. "
            + "jaw_closing = world direction the jaw closes in. "
            + "from_tcp.dist = TCP to bounding box, from_base.dist = horizontal, pivot to centre. "
            + "in_reach false = beyond even the fingertips, true = only possibly reachable. "
            + "fits_open_jaws = with the gripper pointing down and closing across own axis grip_across. "
            + "resting_on missing = not determined. Size, dist and gap use bounding boxes, gap 0 = boxes touch or overlap.";

    private static final class Robot {
        final Joint first;
        final Vector3f pivot;
        final List<Tool> tools = new ArrayList<>();
        float reach, limit;
        boolean rigid = true;

        Robot(Joint first) {
            this.first = first;
            pivot = position(first.getChildNode());
        }
    }

    private record Tool(SceneNode node, GraspZone zone, Vector3f offset, Vector3f tcp, Vector3f graspPoint,
                        String source, float opening) {
        SceneNode gripper() { return zone == null ? node : zone.getTool(); }
    }

    private record Piece(List<Mesh> meshes, CollisionShape shape, AABB local, Matrix4f world, boolean cornersOnly) {}

    private record Extent(float low, float high, Vector3f lowest, Vector3f highest, boolean exact) {}

    private record Part(OBB box, boolean boxy, Extent height) {}

    private enum Rests { YES, NO, UNSURE }

    private static final class Item {
        final SceneNode node;
        final List<Piece> pieces = new ArrayList<>();
        final List<Part> parts = new ArrayList<>();
        OBB box;
        Vector3f center;
        float bottom, top, distance;
        Tool tool;
        SceneNode holder;
        boolean held, exact = true;

        Item(SceneNode node) { this.node = node; }

        float smallest() {
            Vector3f h = box.getHalfExtents();
            return 2 * Math.min(h.x, Math.min(h.y, h.z));
        }
    }

    private final SceneNode root;
    private final List<Joint> joints = new ArrayList<>();
    private final Map<SceneNode, Joint> moving = new IdentityHashMap<>();
    private final Map<SceneNode, Robot> robots = new LinkedHashMap<>();
    private final Map<Joint, GraspZone> jaws = new IdentityHashMap<>();
    private final List<Tool> tools = new ArrayList<>();
    private final ObjectInteractionController interactions;
    private final float ground;
    private final Set<String> notes = new LinkedHashSet<>();
    private float lengthScale;
    private int toolBudget = VERTEX_BUDGET, objectBudget = VERTEX_BUDGET;
    private int decimals = 4;

    private McpSceneSummary(SceneNode root, List<Joint> source, ObjectInteractionController interactions, float ground) {
        this.root = root;
        this.interactions = interactions;
        this.ground = ground;
        if (source != null) for (Joint joint : source) {
            if (joint == null || joint.getType() == JointType.FIXED || joint.getChildNode() == null) continue;
            joints.add(joint);
            moving.put(joint.getChildNode(), joint);
        }
    }

    static JsonObject describe(SceneNode root, List<Joint> joints, MotionPlayer player,
                               ObjectInteractionController interactions, CollisionFilter filter,
                               CollisionResult collisions, SceneNode selected) {
        float ground = filter == null ? CollisionFilter.DEFAULT_GROUND_HEIGHT : filter.getGroundHeight();
        return new McpSceneSummary(root, joints, interactions, ground).build(player, filter, collisions, selected);
    }

    private JsonObject build(MotionPlayer player, CollisionFilter filter, CollisionResult collisions, SceneNode selected) {
        findRobots();
        findTools();
        List<Item> items = new ArrayList<>();
        List<String> broken = new ArrayList<>();
        for (SceneNode node : ObjectInteractionController.objects(root)) {
            Item item = measure(node);
            if (item == null) broken.add(node.getId()); else items.add(item);
        }
        for (Robot robot : robots.values()) lengthScale = Math.max(lengthScale, robot.reach);
        if (lengthScale <= 0) for (Item item : items) if (item.box != null) lengthScale = Math.max(lengthScale, item.box.getHalfExtents().length());
        if (lengthScale > 0) decimals = Math.clamp(4 - (int) Math.ceil(Math.log10(lengthScale)), 0, 7);

        checks(filter);
        if (!broken.isEmpty()) notes.add("Objects with an invalid position or size, not listed: " + names(broken));

        JsonObject result = new JsonObject();
        result.addProperty("legend", LEGEND);
        JsonObject world = new JsonObject();
        world.addProperty("up", "+Y");
        number(world, "ground_y", ground);
        if (root != null && root.getMetersPerSceneUnit() != null) world.addProperty("meters_per_unit", root.getMetersPerSceneUnit());
        else notes.add("meters_per_unit is not set, real-world size is unknown.");
        if (interactions != null && interactions.usesFrictionGrip()) world.addProperty("physics", true);
        result.add("world", world);

        addIfAny(result, "robots", describeRobots());
        addIfAny(result, "joints", describeJoints());
        addIfAny(result, "tools", describeTools(items));
        describeObjects(result, items, selected);
        if (selected != null && isInside(root, selected)) result.addProperty("selected", selected.getId());
        result.addProperty("motion", motion(player));
        result.addProperty("collision", SceneObservation.collisionStatus(filter, collisions));
        if (collisions != null) addIfAny(result, "contacts", contacts(collisions));

        JsonArray list = new JsonArray();
        for (String note : notes) if (list.size() < MAX_NOTES) list.add(note);
        addIfAny(result, "notes", list);
        return result;
    }

    private void findRobots() {
        for (Joint joint : joints) {
            Joint first = joint;
            for (SceneNode n = joint.getChildNode(); n != null; n = n.getParent()) if (moving.containsKey(n)) first = moving.get(n);
            Joint base = first;
            robots.computeIfAbsent(first.getChildNode(), n -> new Robot(base));
        }
    }

    private Robot robotOf(SceneNode node) {
        Robot robot = null;
        for (SceneNode n = node; n != null; n = n.getParent()) if (robots.containsKey(n)) robot = robots.get(n);
        return robot;
    }

    private void findTools() {
        List<GraspZone> zones = zones();
        for (GraspZone zone : zones) for (Joint jaw : zone.getJaws()) jaws.put(jaw, zone);
        Set<GraspZone> used = Collections.newSetFromMap(new IdentityHashMap<>());
        List<SceneNode> configured = new ArrayList<>();
        collectConfigured(root, configured);
        for (SceneNode node : configured) {
            GraspZone match = null;
            for (GraspZone zone : zones) if (zone.isGripperPart(node)) match = zone;
            if (match != null) used.add(match);
            addTool(node, match, node.getTcpOffset(), "configured");
        }
        for (GraspZone zone : zones) if (!used.contains(zone)) addTool(zone.getTool(), zone, zone.graspPointToolLocal(), "grasp_zone");
        for (Robot robot : robots.values()) {
            if (robot.tools.isEmpty()) addLeaves(robot.first.getChildNode());
            for (Tool tool : robot.tools) reach(robot, tool);
            if (!robot.rigid) notes.add("Reach of " + robot.first.getId() + " is unknown because the robot is scaled unevenly.");
        }
    }

    private List<GraspZone> zones() {
        Map<SceneNode, Quaternionf> saved = new IdentityHashMap<>();
        for (Joint joint : joints) saved.put(joint.getChildNode(), new Quaternionf(joint.getChildNode().getLocalRotation()));
        try {
            return GraspZone.find(root, joints);
        } catch (RuntimeException failure) {
            notes.add("Gripper detection failed: " + failure.getMessage());
            return List.of();
        } finally {
            saved.forEach((node, rotation) -> node.getLocalRotation().set(rotation));
        }
    }

    private static void collectConfigured(SceneNode node, List<SceneNode> result) {
        if (node == null || !node.isRobotPart()) return;
        if (node.getTcpOffset() != null) result.add(node);
        for (SceneNode child : node.getChildren()) collectConfigured(child, result);
    }

    private void addLeaves(SceneNode node) {
        boolean leaf = true;
        for (SceneNode child : node.getChildren()) {
            if (!child.isRobotPart()) continue;
            leaf = false;
            addLeaves(child);
        }
        if (leaf) addTool(node, null, ObjectInteractionController.workingOffset(node), "geometry_hint");
    }

    private void addTool(SceneNode node, GraspZone zone, Vector3f offset, String source) {
        Vector3f tcp = node.getWorldTransform().transformPosition(new Vector3f(offset));
        if (!tcp.isFinite()) {
            notes.add("Tool " + node.getId() + " has an invalid position.");
            return;
        }
        Vector3f grasp = zone == null ? null
                : zone.getTool().getWorldTransform().transformPosition(zone.graspPointToolLocal());
        if (grasp != null && !grasp.isFinite()) grasp = null;
        Tool tool = new Tool(node, zone, offset, tcp, grasp, source, grasp == null ? 0 : opening(zone, grasp));
        tools.add(tool);
        Robot robot = robotOf(node);
        if (robot != null) robot.tools.add(tool);
    }

    private static float opening(GraspZone zone, Vector3f grasp) {
        float total = 0;
        for (Joint jaw : zone.getJaws()) {
            Vector3f arm = new Vector3f(grasp).sub(position(jaw.getChildNode()));
            Matrix4f frame = jaw.getChildNode().getWorldTransform();
            Vector3f axis = unit(frame.transformDirection(new Vector3f(jaw.getAxis())));
            if (axis == null) continue;
            float radius = arm.sub(new Vector3f(axis).mul(arm.dot(axis))).length();
            float swing = Math.min((float) Math.PI, Math.abs(zone.openAngle(jaw) - zone.closedAngle(jaw)));
            total += 2 * radius * (float) Math.sin(swing / 2);
        }
        return Float.isFinite(total) ? total : 0;
    }

    private void reach(Robot robot, Tool tool) {
        for (SceneNode n = tool.node; n != null; n = n.getParent()) if (!uniform(n.getLocalScale())) robot.rigid = false;
        float chain = 0;
        Vector3f wrist = null, previous = null;
        for (SceneNode n = tool.node; n != null; n = n.getParent()) {
            if (!moving.containsKey(n)) continue;
            Vector3f pivot = position(n);
            if (wrist == null) wrist = pivot; else chain += previous.distance(pivot);
            previous = pivot;
            if (n == robot.first.getChildNode()) break;
        }
        if (wrist == null) return;
        float sum = chain + wrist.distance(tool.tcp);
        float radius = 0;
        for (Piece piece : gripperPieces(tool)) radius = Math.max(radius, radius(piece, wrist));
        if (tool.graspPoint != null) radius = Math.max(radius, wrist.distance(tool.graspPoint));
        if (Float.isFinite(sum)) robot.reach = Math.max(robot.reach, sum);
        robot.limit = Math.max(robot.limit, Math.max(sum, chain + radius));
        if (!Float.isFinite(robot.limit)) robot.rigid = false;
    }

    private static boolean uniform(Vector3f scale) {
        float x = Math.abs(scale.x), y = Math.abs(scale.y), z = Math.abs(scale.z), most = Math.max(x, Math.max(y, z));
        return most - Math.min(x, Math.min(y, z)) <= 1e-3f * most;
    }

    private float radius(Piece piece, Vector3f center) {
        float most = 0;
        if (piece.meshes.isEmpty() || !spendTool(piece)) {
            for (Vector3f corner : corners(piece.local, piece.world)) most = Math.max(most, corner.distanceSquared(center));
        } else for (Mesh mesh : piece.meshes) if (mesh != null && mesh.getVertices() != null) {
            float[] v = mesh.getVertices();
            Vector3f point = new Vector3f();
            for (int i = 0; i + 2 < v.length; i += 3)
                most = Math.max(most, piece.world.transformPosition(v[i], v[i + 1], v[i + 2], point).distanceSquared(center));
        }
        return (float) Math.sqrt(most);
    }

    private float fingertips(Tool tool, Vector3f direction) {
        float most = Float.NEGATIVE_INFINITY;
        for (Piece piece : gripperPieces(tool)) most = Math.max(most, extent(piece, direction, spendTool(piece)).high);
        return Math.max(0, most - tool.tcp.dot(direction));
    }

    private boolean spendTool(Piece piece) {
        int count = vertexCount(piece);
        if (count > toolBudget) return false;
        toolBudget -= count;
        return true;
    }

    private List<Piece> gripperPieces(Tool tool) {
        List<Piece> result = new ArrayList<>();
        gather(tool.gripper(), tool.gripper().getWorldTransform(), result);
        return result;
    }

    private void gather(SceneNode node, Matrix4f world, List<Piece> result) {
        for (Piece piece : pieces(node, world, true)) if (piece.local != null && piece.local.isValid()) result.add(piece);
        for (SceneNode child : node.getChildren()) {
            if (!child.isRobotPart()) continue;
            Joint jaw = moving.get(child);
            GraspZone zone = jaw == null ? null : jaws.get(jaw);
            if (zone == null) {
                gather(child, new Matrix4f(world).mul(child.getLocalTransform()), result);
                continue;
            }
            float closed = zone.closedAngle(jaw), open = zone.openAngle(jaw);
            Vector3f axis = jaw.getAxis();
            for (int i = 0; i <= JAW_STEPS; i++) {
                Quaternionf turn = jaw.getOriginRotation().rotateAxis(closed + (open - closed) * i / JAW_STEPS, axis.x, axis.y, axis.z);
                gather(child, new Matrix4f(world).translate(child.getLocalPosition()).rotate(turn).scale(child.getLocalScale()), result);
            }
        }
    }

    private static Vector3f closing(Tool tool, Vector3f pointing) {
        Joint jaw = tool.zone.getJaws().getFirst();
        Matrix4f frame = jaw.getChildNode().getWorldTransform();
        Vector3f axis = unit(frame.transformDirection(new Vector3f(jaw.getAxis())));
        if (axis == null) return null;
        Vector3f closing = axis.cross(pointing);
        if (closing.length() < .3f) return null;
        float sign = Math.signum(tool.zone.closedAngle(jaw) - tool.zone.openAngle(jaw)) * Math.signum(frame.determinant3x3());
        return sign == 0 ? null : unit(closing.mul(sign));
    }

    private void checks(CollisionFilter filter) {
        if (interactions != null && interactions.usesFrictionGrip())
            notes.add("Physics is on: a jaw holding an object stays wider than its commanded deg. Measured angles are in get_robot_state.");
        if (robots.isEmpty()) notes.add("No robot with movable joints is loaded.");
        else if (jaws.isEmpty()) notes.add("No gripper jaws detected.");
        for (Tool tool : tools) if (!"configured".equals(tool.source))
            notes.add("TCP of " + tool.node.getId() + " is not calibrated, estimated from " + ("grasp_zone".equals(tool.source) ? "the jaws." : "its geometry."));
        if (filter != null) {
            if (!filter.isEnabled()) notes.add("Collision checks are off.");
            else {
                if (!filter.isGroundCollisionEnabled()) notes.add("Ground collision check is off.");
                if (!filter.isSelfCollisionEnabled()) notes.add("Self collision check is off.");
            }
        }
        BridgeManager bridge = BridgeManager.getInstance();
        if (bridge.getSafetyFilter().isEmergencyStopActive()) notes.add("E-stop is active, motion is blocked.");
        if (bridge.isLiveSyncEnabled() || bridge.isDigitalTwinEnabled()) notes.add("Hardware sync is on, MCP motion is blocked.");
        Set<String> seen = new HashSet<>(), repeated = new LinkedHashSet<>();
        Deque<SceneNode> stack = new ArrayDeque<>();
        if (root != null) stack.push(root);
        while (!stack.isEmpty()) {
            SceneNode node = stack.pop();
            if (!seen.add(node.getId())) repeated.add(node.getId());
            for (SceneNode child : node.getChildren()) stack.push(child);
        }
        if (!repeated.isEmpty()) notes.add("Duplicate node IDs cannot be used in commands: " + names(repeated));
    }

    private JsonArray describeRobots() {
        JsonArray result = new JsonArray();
        for (Robot robot : robots.values()) {
            if (result.size() == MAX_ROBOTS) {
                notes.add((robots.size() - MAX_ROBOTS) + " more robots are not listed.");
                break;
            }
            JsonObject value = new JsonObject();
            SceneNode base = robot.first.getParentNode();
            if (base != null) {
                value.addProperty("base", base.getId());
                point(value, "base_position", position(base));
            }
            value.addProperty("first_joint", robot.first.getId());
            point(value, "pivot", robot.pivot);
            if (robot.reach > 0 && robot.rigid) {
                number(value, "reach_upper_bound", robot.reach);
                value.addProperty("reach_basis", "pivot to TCP, limits ignored");
            }
            result.add(value);
        }
        return result;
    }

    private JsonArray describeJoints() {
        JsonArray result = new JsonArray();
        for (Joint joint : joints) {
            if (result.size() == MAX_JOINTS) {
                notes.add((joints.size() - MAX_JOINTS) + " more joints are not listed.");
                break;
            }
            JsonObject value = new JsonObject();
            value.addProperty("id", joint.getId());
            degrees(value, "deg", joint.getCurrentAngleRadians());
            if (joint.getMotor() != null
                    && Math.abs(joint.getMotor().getTargetAngleRadians() - joint.getCurrentAngleRadians()) > Math.toRadians(.5))
                degrees(value, "target", joint.getMotor().getTargetAngleRadians());
            degrees(value, "min", joint.getMinLimit());
            degrees(value, "max", joint.getMaxLimit());
            GraspZone zone = jaws.get(joint);
            if (zone != null) {
                float closed = zone.closedAngle(joint), open = zone.openAngle(joint);
                JsonObject jaw = new JsonObject();
                degrees(jaw, "closed_est", closed);
                degrees(jaw, "open_est", open);
                float percent = 100 * (joint.getCurrentAngleRadians() - closed) / (open - closed);
                if (Float.isFinite(percent)) jaw.addProperty(
                        interactions != null && interactions.usesFrictionGrip() ? "commanded_open_percent" : "open_percent", Math.round(Math.clamp(percent, 0f, 100f)));
                value.add("jaw", jaw);
            }
            result.add(value);
        }
        return result;
    }

    private JsonArray describeTools(List<Item> items) {
        JsonArray result = new JsonArray();
        for (Tool tool : tools) {
            if (result.size() == MAX_ROBOTS) {
                notes.add((tools.size() - MAX_ROBOTS) + " more tools are not listed.");
                break;
            }
            JsonObject value = new JsonObject();
            value.addProperty("id", tool.node.getId());
            point(value, "tcp", tool.tcp);
            offset(value, "tcp_offset_local", tool.offset);
            Vector3f from = position(tool.node);
            if (from.distance(tool.tcp) < 1e-4f * Math.max(lengthScale, 1e-3f)) {
                for (SceneNode n = tool.node.getParent(); n != null; n = n.getParent()) if (moving.containsKey(n)) {
                    from = position(n);
                    break;
                }
            }
            Vector3f pointing = unit(new Vector3f(tool.tcp).sub(from));
            if (pointing != null) {
                int own = nearestAxis(tool.node, pointing, AXIS_SNAP);
                if (own != 0) {
                    pointing = ownAxis(tool.node, own);
                    value.addProperty("points_along", axisName(own));
                }
                value.addProperty("points", direction(pointing));
                value.add("points_vector", vector(pointing));
                if (tool.zone != null) size(value, "fingertips_beyond_tcp", fingertips(tool, pointing));
                Vector3f closing = tool.zone == null ? null : closing(tool, pointing);
                if (closing != null) {
                    own = nearestAxis(tool.node, closing, .97f);
                    if (own != 0) value.addProperty("jaw_closing_along", axisName(own));
                    value.add("jaw_closing", vector(own == 0 ? closing : ownAxis(tool.node, own)));
                }
            }
            if (tool.graspPoint != null) {
                if (tool.graspPoint.distance(tool.tcp) > 1e-3f * lengthScale) point(value, "grasp_center", tool.graspPoint);
                size(value, "jaw_opening_est", tool.opening);
            }
            JsonArray holding = new JsonArray();
            for (Item item : items) if (item.held && holds(tool, item.holder)) holding.add(item.node.getId());
            addIfAny(value, "holding", holding);
            result.add(value);
        }
        return result;
    }

    private static int nearestAxis(SceneNode node, Vector3f direction, float least) {
        for (int i = 1; i <= 3; i++) {
            Vector3f axis = ownAxis(node, i);
            float along = axis == null ? 0 : axis.dot(direction);
            if (Math.abs(along) >= least) return along > 0 ? i : -i;
        }
        return 0;
    }

    private static Vector3f ownAxis(SceneNode node, int signed) {
        Vector3f axis = unit(node.getWorldTransform().getColumn(Math.abs(signed) - 1, new Vector3f()));
        return axis == null || signed > 0 ? axis : axis.negate();
    }

    private static String axisName(int signed) {
        return (signed > 0 ? "own +" : "own -") + "xyz".charAt(Math.abs(signed) - 1);
    }

    private static JsonArray vector(Vector3f direction) {
        JsonArray vector = new JsonArray();
        for (int i = 0; i < 3; i++) vector.add(round(direction.get(i), 2));
        return vector;
    }

    private static boolean holds(Tool tool, SceneNode holder) {
        return holder != null && (isInside(tool.node, holder) || tool.zone != null && tool.zone.isGripperPart(holder));
    }

    private Item measure(SceneNode node) {
        Item item = new Item(node);
        Matrix4f world = node.getWorldTransform();
        if (!world.isFinite()) return null;
        List<Vector3f> corners = new ArrayList<>();
        if (!collect(node, world, corners, item.pieces)) return null;
        item.center = world.getTranslation(new Vector3f());
        if (!corners.isEmpty()) {
            item.box = fit(world, corners);
            if (!item.box.getCenter().isFinite() || !Float.isFinite(item.box.getHalfExtents().lengthSquared())) return null;
            item.center = new Vector3f(item.box.getCenter());
            Vector3f lowest = null, highest = null;
            item.bottom = Float.POSITIVE_INFINITY;
            item.top = Float.NEGATIVE_INFINITY;
            for (Piece piece : item.pieces) {
                Extent height = extent(piece, new Vector3f(0, 1, 0), spend(piece));
                item.exact &= height.exact;
                if (height.low < item.bottom) { item.bottom = height.low; lowest = height.lowest; }
                if (height.high > item.top) { item.top = height.high; highest = height.highest; }
                if (item.pieces.size() <= MAX_PARTS) item.parts.add(new Part(fit(piece.world, corners(piece.local, piece.world)),
                        piece.cornersOnly && orthogonal(piece.world), height));
            }
            if (item.parts.isEmpty()) item.parts.add(new Part(item.box, false, new Extent(item.bottom, item.top, lowest, highest, item.exact)));
        }
        if (interactions != null && interactions.isHeld(node)) {
            item.held = true;
            item.holder = interactions.holderOf(node);
        } else if (robotOf(node) != null) {
            item.held = true;
            item.holder = node.getParent();
        }
        item.distance = Float.POSITIVE_INFINITY;
        for (Tool tool : tools) {
            float distance = distance(tool.tcp, item);
            if (distance < item.distance) {
                item.distance = distance;
                item.tool = tool;
            }
        }
        if (tools.isEmpty()) item.distance = item.center.length();
        return item;
    }

    private static boolean collect(SceneNode node, Matrix4f world, List<Vector3f> corners, List<Piece> pieces) {
        for (Piece piece : pieces(node, world, false)) {
            if (piece.local == null || !piece.local.isValid()) return false;
            for (Vector3f corner : corners(piece.local, piece.world)) {
                if (!corner.isFinite()) return false;
                corners.add(corner);
            }
            pieces.add(piece);
        }
        for (SceneNode child : node.getChildren())
            if (!collect(child, new Matrix4f(world).mul(child.getLocalTransform()), corners, pieces)) return false;
        return true;
    }

    private static List<Piece> pieces(SceneNode node, Matrix4f world, boolean preferMeshes) {
        List<Piece> result = new ArrayList<>();
        if (node.getCollisionShape() != null && !(preferMeshes && !node.getMeshes().isEmpty())) addPieces(node.getCollisionShape(), world, result);
        else if (!node.getMeshes().isEmpty()) {
            AABB local = new AABB(node.getCombinedBoundingBoxMin(), node.getCombinedBoundingBoxMax());
            result.add(new Piece(node.getMeshes(), null, local, world,
                    node.getMeshes().size() == 1 && isBox(node.getMeshes().getFirst().getVertices(), local)));
        }
        return result;
    }

    private static void addPieces(CollisionShape shape, Matrix4f world, List<Piece> result) {
        if (shape instanceof CompoundShape compound && !compound.getChildren().isEmpty()) {
            for (CompoundShape.Entry child : compound.getChildren())
                addPieces(child.getShape(), new Matrix4f(world).mul(child.getLocalTransform()), result);
            return;
        }
        boolean box = shape instanceof BoxShape || shape instanceof ConvexMeshShape convex
                && convex.getVertices().size() <= MAX_BOX_VERTICES && isBox(array(convex), shape.getLocalAABB());
        result.add(new Piece(List.of(), shape, shape.getLocalAABB(), world, box));
    }

    private static float[] array(ConvexMeshShape shape) {
        float[] result = new float[3 * shape.getVertices().size()];
        int i = 0;
        for (Vector3f v : shape.getVertices()) {
            result[i++] = v.x;
            result[i++] = v.y;
            result[i++] = v.z;
        }
        return result;
    }

    private static boolean isBox(float[] vertices, AABB local) {
        if (vertices == null || vertices.length > 3 * MAX_BOX_VERTICES || local == null) return false;
        float margin = 1e-4f * local.getExtents().length();
        int found = 0;
        for (int i = 0; i + 2 < vertices.length; i += 3) {
            int octants = 255;
            for (int k = 0; k < 3; k++) {
                int upper = k == 0 ? 0b10101010 : k == 1 ? 0b11001100 : 0b11110000, side = 0;
                if (vertices[i + k] <= local.getMin().get(k) + margin) side |= ~upper;
                if (vertices[i + k] >= local.getMax().get(k) - margin) side |= upper;
                octants &= side;
            }
            if (octants == 0) return false;
            found |= octants;
        }
        return found == 255;
    }

    private static List<Vector3f> corners(AABB local, Matrix4f world) {
        List<Vector3f> result = new ArrayList<>(8);
        if (local != null) for (int i = 0; i < 8; i++) result.add(world.transformPosition(new Vector3f(
                ((i & 1) == 0 ? local.getMin() : local.getMax()).x,
                ((i & 2) == 0 ? local.getMin() : local.getMax()).y,
                ((i & 4) == 0 ? local.getMin() : local.getMax()).z)));
        return result;
    }

    private static boolean orthogonal(Matrix4f world) {
        Vector3f x = unit(world.getColumn(0, new Vector3f())), y = unit(world.getColumn(1, new Vector3f())), z = unit(world.getColumn(2, new Vector3f()));
        return x != null && y != null && z != null && Math.abs(x.dot(y)) + Math.abs(y.dot(z)) + Math.abs(z.dot(x)) < 1e-3f;
    }

    private static int vertexCount(Piece piece) {
        if (piece.cornersOnly) return 0;
        if (piece.shape != null) return piece.shape instanceof ConvexMeshShape convex ? convex.getVertices().size() : 0;
        int count = 0;
        for (Mesh mesh : piece.meshes) if (mesh != null && mesh.getVertices() != null) count += mesh.getVertices().length / 3;
        return count;
    }

    private boolean spend(Piece piece) {
        int count = vertexCount(piece);
        if (count > objectBudget) return false;
        objectBudget -= count;
        return true;
    }

    private static Extent extent(Piece piece, Vector3f direction, boolean scan) {
        Vector3f local = piece.world.transformDirection(new Vector3f(1, 0, 0));
        local.set(local.dot(direction), piece.world.transformDirection(new Vector3f(0, 1, 0)).dot(direction),
                piece.world.transformDirection(new Vector3f(0, 0, 1)).dot(direction));
        float most = Math.max(Math.abs(local.x), Math.max(Math.abs(local.y), Math.abs(local.z)));
        boolean along = Math.abs(local.x) + Math.abs(local.y) + Math.abs(local.z) - most <= 1e-3f * most;
        Span span = new Span(local, piece.local);
        if (!piece.cornersOnly && !along && scan) {
            if (piece.shape instanceof ConvexMeshShape convex) {
                float[] vertices = array(convex);
                if (fills(vertices, piece.local)) span.addAll(vertices);
            } else if (piece.shape != null) {
                Vector3f unit = unit(new Vector3f(local)), point = new Vector3f();
                if (unit != null) for (int sign = -1; sign <= 1; sign += 2) {
                    piece.shape.getSupportPoint(new Vector3f(unit).mul(sign), null, point);
                    span.add(point.x, point.y, point.z);
                }
            } else for (Mesh mesh : piece.meshes) if (mesh != null && mesh.getVertices() != null) span.addAll(mesh.getVertices());
        }
        boolean exact = piece.cornersOnly || along || span.low <= span.high;
        if (!(span.low <= span.high)) for (Vector3f corner : corners(piece.local, new Matrix4f())) span.add(corner.x, corner.y, corner.z);
        Vector3f lowest = piece.world.transformPosition(span.point(span.lowSum)), highest = piece.world.transformPosition(span.point(span.highSum));
        float origin = piece.world.getTranslation(new Vector3f()).dot(direction);
        return new Extent(origin + span.low, origin + span.high, lowest, highest, exact);
    }

    private static boolean fills(float[] vertices, AABB local) {
        AABB own = new AABB();
        for (int i = 0; i + 2 < vertices.length; i += 3) own.expandBy(new Vector3f(vertices[i], vertices[i + 1], vertices[i + 2]));
        float margin = .02f * local.getExtents().length();
        return own.isValid() && own.getMin().distance(local.getMin()) <= margin && own.getMax().distance(local.getMax()) <= margin;
    }

    private static final class Span {
        final float x, y, z, margin;
        final double[] lowSum = new double[4], highSum = new double[4];
        float low = Float.POSITIVE_INFINITY, high = Float.NEGATIVE_INFINITY;

        Span(Vector3f direction, AABB local) {
            x = direction.x;
            y = direction.y;
            z = direction.z;
            margin = local == null ? 0 : 1e-3f * direction.length() * local.getExtents().length();
        }

        void addAll(float[] v) {
            for (int i = 0; i + 2 < v.length; i += 3) add(v[i], v[i + 1], v[i + 2]);
        }

        void add(float px, float py, float pz) {
            float along = px * x + py * y + pz * z;
            if (along <= low + margin) {
                if (along < low - margin) Arrays.fill(lowSum, 0);
                low = Math.min(low, along);
                sum(lowSum, px, py, pz);
            }
            if (along >= high - margin) {
                if (along > high + margin) Arrays.fill(highSum, 0);
                high = Math.max(high, along);
                sum(highSum, px, py, pz);
            }
        }

        private static void sum(double[] sum, float px, float py, float pz) {
            sum[0] += px;
            sum[1] += py;
            sum[2] += pz;
            sum[3]++;
        }

        Vector3f point(double[] sum) {
            return new Vector3f((float) (sum[0] / sum[3]), (float) (sum[1] / sum[3]), (float) (sum[2] / sum[3]));
        }
    }

    private static OBB fit(Matrix4f world, List<Vector3f> corners) {
        Vector3f x = unit(world.getColumn(0, new Vector3f()));
        if (x == null) x = new Vector3f(1, 0, 0);
        Vector3f y = world.getColumn(1, new Vector3f());
        y = unit(y.sub(new Vector3f(x).mul(y.dot(x))));
        if (y == null) y = unit(new Vector3f(Math.abs(x.y) < .9f ? 0 : 1, Math.abs(x.y) < .9f ? 1 : 0, 0).cross(x));
        Vector3f[] axes = {x, y, new Vector3f(x).cross(y)};
        Vector3f center = new Vector3f(), half = new Vector3f();
        for (int i = 0; i < 3; i++) {
            float low = Float.POSITIVE_INFINITY, high = Float.NEGATIVE_INFINITY;
            for (Vector3f corner : corners) {
                float along = corner.dot(axes[i]);
                low = Math.min(low, along);
                high = Math.max(high, along);
            }
            center.add(new Vector3f(axes[i]).mul((low + high) / 2));
            half.setComponent(i, (high - low) / 2);
        }
        return new OBB(center, axes, half);
    }

    private void describeObjects(JsonObject result, List<Item> items, SceneNode selected) {
        items.sort(Comparator.comparing((Item item) -> !item.held)
                .thenComparing(item -> selected == null || !isInside(item.node, selected))
                .thenComparingDouble(item -> item.distance));
        List<String> below = new ArrayList<>();
        for (Item item : items) if (item.box != null && !item.held && item.exact && item.bottom < ground - tolerance(item)) below.add(item.node.getId());
        if (!below.isEmpty()) notes.add("Objects reaching below the ground: " + names(below));

        float opening = 0;
        for (Tool tool : tools) opening = Math.max(opening, tool.opening);
        float clearance = opening > 0 ? opening * .25f : lengthScale * .05f;
        JsonArray list = new JsonArray();
        boolean crowded = false;
        for (Item item : items.subList(0, Math.min(MAX_OBJECTS, items.size()))) {
            JsonObject value = describe(item, items, clearance);
            crowded |= value.has("near");
            list.add(value);
        }
        if (list.isEmpty()) result.addProperty("objects", "none");
        else result.add("objects", list);
        if (items.size() > MAX_OBJECTS) {
            List<Item> rest = items.subList(MAX_OBJECTS, items.size());
            JsonArray omitted = new JsonArray();
            for (Item item : rest.subList(0, Math.min(MAX_OMITTED, rest.size()))) {
                JsonObject value = new JsonObject();
                value.addProperty("id", item.node.getId());
                point(value, "center", item.center);
                omitted.add(value);
            }
            result.addProperty("objects_omitted", rest.size());
            result.add("omitted", omitted);
            if (rest.size() > MAX_OMITTED) notes.add((rest.size() - MAX_OMITTED)
                    + " farther objects are not named here, get_robot_snapshot lists all.");
        }
        if (crowded) size(result, "near_gap_limit", clearance);
    }

    private JsonObject describe(Item item, List<Item> all, float clearance) {
        JsonObject value = new JsonObject();
        value.addProperty("id", item.node.getId());
        if (item.held) {
            if (item.holder != null) value.addProperty("held_by", item.holder.getId());
        } else if (interactions != null && !"free".equals(interactions.state(item.node))) {
            value.addProperty("state", interactions.state(item.node));
        }
        if (item.node.isPhysicsStatic()) value.addProperty("pinned", true);
        point(value, "center", item.center);
        if (item.box != null) {
            JsonArray extents = new JsonArray();
            for (int i = 0; i < 3; i++) extents.add(significant(2 * item.box.getHalfExtents().get(i)));
            value.add("size", extents);
            number(value, item.exact ? "top_y" : "top_y_at_most", item.top);
            orientation(value, item.box);
            if (!item.held) surroundings(value, item, all, clearance);
        } else value.addProperty("geometry", "none");

        if (!item.held && item.tool != null) {
            JsonObject relation = new JsonObject();
            if (tools.size() > 1) relation.addProperty("tool", item.tool.node.getId());
            size(relation, "dist", item.distance);
            Vector3f towards = unit(new Vector3f(item.center).sub(item.tool.tcp));
            if (towards != null) relation.addProperty("dir", direction(towards));
            value.add("from_tcp", relation);
        }
        Robot near = null;
        boolean reachable = false, known = true;
        for (Robot robot : robots.values()) {
            if (near == null || robot.pivot.distance(item.center) < near.pivot.distance(item.center)) near = robot;
            known &= robot.rigid;
            reachable |= robot.rigid && distance(robot.pivot, item) <= robot.limit;
        }
        if (near != null && !item.held) {
            JsonObject relation = new JsonObject();
            if (robots.size() > 1) relation.addProperty("first_joint", near.first.getId());
            Vector3f flat = new Vector3f(item.center).sub(near.pivot);
            flat.y = 0;
            size(relation, "dist", flat.length());
            Vector3f towards = unit(flat);
            if (towards != null) relation.addProperty("dir", direction(towards));
            value.add("from_base", relation);
            if (reachable || known) value.addProperty("in_reach", reachable);
        }
        if (item.box != null && !item.held && item.tool != null && item.tool.zone != null) {
            if (item.tool.opening > 0) {
                int across = -1;
                float width = Float.POSITIVE_INFINITY;
                for (int i = 0; i < 3; i++) {
                    Vector3f axis = item.box.getAxis(i);
                    if (Math.abs(axis.y) > .6f) continue;
                    float side = width(item, unit(new Vector3f(axis.x, 0, axis.z)));
                    if (side >= width) continue;
                    width = side;
                    across = i;
                }
                if (across >= 0) {
                    float ratio = width / item.tool.opening;
                    value.addProperty("fits_open_jaws", ratio <= .75f ? "yes" : ratio <= 1.1f ? "tight" : "no");
                    value.addProperty("grip_across", "own " + "xyz".charAt(across));
                    size(value, "grip_width", width);
                }
            }
            if (item.tool.zone.contains(item.node)) value.addProperty("in_grasp_zone", true);
        }
        return value;
    }

    private float width(Item item, Vector3f direction) {
        float low = Float.POSITIVE_INFINITY, high = Float.NEGATIVE_INFINITY;
        for (Piece piece : item.pieces) {
            Extent extent = extent(piece, direction, spend(piece));
            low = Math.min(low, extent.low);
            high = Math.max(high, extent.high);
        }
        return high - low;
    }

    private void orientation(JsonObject value, OBB box) {
        Vector3f x = box.getAxis(0), y = box.getAxis(1), z = box.getAxis(2);
        double tilt = Math.toDegrees(Math.acos(Math.clamp(y.y, -1f, 1f)));
        int vertical = Math.abs(x.y) > Math.abs(y.y) ? 0 : 1;
        if (Math.abs(z.y) > Math.abs(box.getAxis(vertical).y)) vertical = 2;
        float up = box.getAxis(vertical).y;
        boolean aligned = Math.abs(up) > Math.cos(Math.toRadians(5));
        String pose = !aligned ? "tilted" : vertical == 1 && up > 0 ? "upright" : (up > 0 ? "own +" : "own -") + "xyz".charAt(vertical) + " up";
        value.addProperty("pose", pose);
        if (tilt >= 1) value.addProperty("tilt", round(tilt, 0));
        double yaw = Math.toDegrees(Math.abs(x.y) < .7f ? Math.atan2(-x.z, x.x) : Math.atan2(z.x, z.z));
        if (Math.abs(yaw) >= .5) value.addProperty("yaw", round(yaw, 0));
    }

    private void surroundings(JsonObject value, Item item, List<Item> all, float clearance) {
        List<String> supports = new ArrayList<>(), above = new ArrayList<>(), inside = new ArrayList<>();
        float margin = tolerance(item);
        boolean unsure = item.exact ? item.bottom < ground - margin : item.bottom <= ground + margin;
        if (item.exact && Math.abs(item.bottom - ground) <= margin) supports.add("ground");
        if (item.tool != null && item.tool.zone != null && item.tool.zone.contains(item.node)) unsure = true;
        List<Map.Entry<Item, Float>> close = new ArrayList<>();
        for (Item other : all) {
            if (other == item || other.box == null) continue;
            float gap = gap(item.box, other.box);
            if (gap > Math.max(clearance, Math.max(margin, tolerance(other)))) continue;
            if (other.held) {
                unsure |= gap <= margin;
                continue;
            }
            Rests rests = rests(item, other);
            if (rests == Rests.YES) supports.add(other.node.getId());
            else if (rests(other, item) == Rests.YES) above.add(other.node.getId());
            else {
                unsure |= rests == Rests.UNSURE;
                if (distance(item.center, other) == 0 && other.box.getHalfExtents().lengthSquared() > item.box.getHalfExtents().lengthSquared())
                    inside.add(other.node.getId());
                else if (gap <= clearance) close.add(Map.entry(other, Math.max(0, gap)));
            }
        }
        if (!supports.isEmpty()) links(value, "resting_on", supports);
        else if (inside.isEmpty() && !unsure) value.addProperty("resting_on", "nothing");
        if (value.get("resting_on") instanceof JsonArray one && one.size() == 1) value.add("resting_on", one.get(0));
        links(value, "on_top", above);
        links(value, "inside_bounds_of", inside);
        close.sort(Map.Entry.comparingByValue());
        JsonArray near = new JsonArray();
        for (var entry : close.subList(0, Math.min(MAX_LINKS, close.size()))) {
            JsonObject neighbour = new JsonObject();
            neighbour.addProperty("id", entry.getKey().node.getId());
            size(neighbour, "gap", entry.getValue());
            near.add(neighbour);
        }
        addIfAny(value, "near", near);
        if (close.size() > MAX_LINKS) value.addProperty("near_more", close.size() - MAX_LINKS);
    }

    private static void links(JsonObject value, String name, List<String> ids) {
        JsonArray list = new JsonArray();
        for (String id : ids.subList(0, Math.min(MAX_LINKS, ids.size()))) list.add(id);
        addIfAny(value, name, list);
        if (ids.size() > MAX_LINKS) value.addProperty(name + "_more", ids.size() - MAX_LINKS);
    }

    private float tolerance(Item item) {
        return Math.max(.03f * item.smallest(), .003f * lengthScale);
    }

    private Rests rests(Item upper, Item lower) {
        boolean beside = upper.center.y <= lower.center.y && upper.bottom < lower.top - tolerance(upper);
        float step = Math.min(tolerance(upper), tolerance(lower));
        Rests result = Rests.NO;
        for (Part a : upper.parts) for (Part b : lower.parts) {
            Rests pair = rests(a, b, step);
            if (pair == Rests.YES && !beside) return pair;
            if (pair == Rests.UNSURE) result = pair;
        }
        return result;
    }

    private static Rests rests(Part a, Part b, float step) {
        if (a.boxy && b.boxy) return a.box.getCenter().y > b.box.getCenter().y
                && shifted(a.box, -step).intersects(b.box) && !shifted(a.box, step).intersects(b.box) ? Rests.YES : Rests.NO;
        if (gap(a.box, b.box) > step) return Rests.NO;
        boolean touching = a.height.exact && b.height.exact && Math.abs(a.height.low - b.height.high) <= step
                && (above(a.height.lowest, b.box) || above(b.height.highest, a.box));
        return touching ? Rests.YES : Rests.UNSURE;
    }

    private static boolean above(Vector3f point, OBB box) {
        Vector3f half = box.getHalfExtents();
        float width = 1e-3f * half.length();
        Vector3f[] axes = {new Vector3f(1, 0, 0), new Vector3f(0, 1, 0), new Vector3f(0, 0, 1)};
        return new OBB(new Vector3f(point.x, box.getCenter().y, point.z), axes, new Vector3f(width, 2 * half.length(), width)).intersects(box);
    }

    private static OBB shifted(OBB box, float y) {
        return new OBB(new Vector3f(box.getCenter()).add(0, y, 0), box.getAxes(), box.getHalfExtents());
    }

    private static float gap(OBB a, OBB b) {
        Vector3f between = new Vector3f(b.getCenter()).sub(a.getCenter());
        float gap = Float.NEGATIVE_INFINITY;
        for (int i = 0; i < 15; i++) {
            Vector3f axis = i < 3 ? a.getAxis(i) : i < 6 ? b.getAxis(i - 3)
                    : unit(new Vector3f(a.getAxis((i - 6) / 3)).cross(b.getAxis((i - 6) % 3)));
            if (axis != null) gap = Math.max(gap, Math.abs(between.dot(axis)) - radius(a, axis) - radius(b, axis));
        }
        return gap;
    }

    private static float radius(OBB box, Vector3f axis) {
        float radius = 0;
        for (int i = 0; i < 3; i++) radius += box.getHalfExtents().get(i) * Math.abs(box.getAxis(i).dot(axis));
        return radius;
    }

    private static float distance(Vector3f point, Item item) {
        if (item.box == null) return point.distance(item.center);
        Vector3f offset = new Vector3f(point).sub(item.box.getCenter());
        float sum = 0;
        for (int i = 0; i < 3; i++) {
            float outside = Math.max(0, Math.abs(offset.dot(item.box.getAxis(i))) - item.box.getHalfExtents().get(i));
            sum += outside * outside;
        }
        return (float) Math.sqrt(sum);
    }

    private static String motion(MotionPlayer player) {
        if (player == null || !player.hasSequence()) return "idle";
        String time = String.format(Locale.ROOT, "%.1f/%.1f s", player.getCurrentTime(), player.getDuration());
        String kind = player.getSequence().isIncomplete() ? " (incomplete sequence)" : "";
        if (player.isPlaying()) return "playing " + time + (player.isLooping() ? ", looping" : "") + kind;
        boolean midway = player.getCurrentTime() > 0 && player.getCurrentTime() < player.getDuration();
        return (midway ? "not playing, stopped at " + time + ", see get_task_status" : "idle, sequence loaded") + kind;
    }

    private static JsonArray contacts(CollisionResult collisions) {
        Set<List<String>> pairs = new LinkedHashSet<>();
        for (var contact : collisions.getContacts()) pairs.add(List.of(
                contact.getNodeA() == null ? "ground" : String.valueOf(contact.getNodeA().getId()),
                contact.getNodeB() == null ? "ground" : String.valueOf(contact.getNodeB().getId())));
        JsonArray result = new JsonArray();
        for (List<String> pair : pairs) {
            if (result.size() == MAX_CONTACTS) {
                result.add((pairs.size() - MAX_CONTACTS) + " more");
                break;
            }
            JsonArray ids = new JsonArray();
            pair.forEach(ids::add);
            result.add(ids);
        }
        return result;
    }

    private static String direction(Vector3f unit) {
        StringBuilder text = new StringBuilder();
        if (Math.abs(unit.y) > .38f) text.append(unit.y > 0 ? "up" : "down");
        if (Math.abs(unit.x) > .38f) text.append(text.isEmpty() ? "" : " ").append(unit.x > 0 ? "+X" : "-X");
        if (Math.abs(unit.z) > .38f) text.append(text.isEmpty() ? "" : " ").append(unit.z > 0 ? "+Z" : "-Z");
        return text.toString();
    }

    private static String names(Collection<String> ids) {
        List<String> all = new ArrayList<>(ids);
        String text = String.join(", ", all.subList(0, Math.min(MAX_CONTACTS, all.size())));
        return all.size() > MAX_CONTACTS ? text + " and " + (all.size() - MAX_CONTACTS) + " more" : text;
    }

    private static boolean isInside(SceneNode ancestor, SceneNode node) {
        for (SceneNode n = node; n != null; n = n.getParent()) if (n == ancestor) return true;
        return false;
    }

    private static Vector3f position(SceneNode node) {
        return node.getWorldTransform().getTranslation(new Vector3f());
    }

    private static Vector3f unit(Vector3f vector) {
        float length = vector.length();
        return length > 1e-9f && Float.isFinite(length) ? vector.div(length) : null;
    }

    private static void addIfAny(JsonObject target, String name, JsonArray values) {
        if (!values.isEmpty()) target.add(name, values);
    }

    private void point(JsonObject target, String name, Vector3f point) {
        if (!point.isFinite()) return;
        JsonArray values = new JsonArray();
        for (int i = 0; i < 3; i++) values.add(number(point.get(i)));
        target.add(name, values);
    }

    private static void offset(JsonObject target, String name, Vector3f offset) {
        if (!offset.isFinite()) return;
        float most = Math.max(Math.abs(offset.x), Math.max(Math.abs(offset.y), Math.abs(offset.z)));
        int digits = most > 0 ? Math.max(0, 4 - (int) Math.floor(Math.log10(most))) : 0;
        JsonArray values = new JsonArray();
        for (int i = 0; i < 3; i++) values.add(round(offset.get(i), digits));
        target.add(name, values);
    }

    private void number(JsonObject target, String name, float value) {
        if (Float.isFinite(value)) target.addProperty(name, number(value));
    }

    private void size(JsonObject target, String name, float value) {
        if (Float.isFinite(value)) target.addProperty(name, significant(value));
    }

    private static void degrees(JsonObject target, String name, float radians) {
        if (Float.isFinite(radians)) target.addProperty(name, round(Math.toDegrees(radians), 1));
    }

    private BigDecimal number(float value) { return round(value, decimals); }

    private BigDecimal significant(float value) {
        BigDecimal rounded = number(value);
        if (Math.abs(value) <= 1e-6f * lengthScale || Math.abs(value) >= 100 * Math.pow(10, -decimals)) return rounded;
        return plain(new BigDecimal(value).round(new MathContext(3)));
    }

    private static BigDecimal round(double value, int decimals) {
        return plain(BigDecimal.valueOf(value).setScale(decimals, RoundingMode.HALF_UP));
    }

    private static BigDecimal plain(BigDecimal value) {
        BigDecimal stripped = value.stripTrailingZeros();
        return stripped.scale() < 0 ? stripped.setScale(0) : stripped;
    }
}
