package rsim2.ui;

import imgui.ImGui;
import imgui.flag.ImGuiCol;
import imgui.flag.ImGuiCond;
import imgui.flag.ImGuiWindowFlags;
import imgui.type.ImBoolean;
import imgui.type.ImFloat;
import rsim2.collision.CollisionFilter;
import rsim2.collision.CollisionResult;
import rsim2.collision.CollisionWorld;
import rsim2.collision.ContactPair;
import rsim2.core.Engine;
import rsim2.editor.SelectionManager;
import rsim2.physics.PhysicsWorld;
import rsim2.scene.Joint;
import rsim2.scene.ObjectInteractionController;
import rsim2.scene.SceneNode;

import java.util.ArrayList;
import java.util.List;
import java.util.Set;

public class CollisionPanel {
    private final Engine engine;
    private SceneNode rootNode;
    private List<Joint> joints;
    private final SelectionManager selectionManager;
    private final CollisionWorld collisionWorld;

    private boolean visible = false;

    private final ImBoolean enableCollision = new ImBoolean(true);
    private final ImBoolean enableSelfCollision = new ImBoolean(true);
    private final ImBoolean enableGroundCollision = new ImBoolean(true);
    private final ImBoolean ignoreAdjacent = new ImBoolean(true);
    private final ImBoolean debugWireframes = new ImBoolean(false);
    private final ImBoolean stopOnCollision = new ImBoolean(true);
    private final ImFloat groundHeight = new ImFloat(0.0f);

    private final List<String> trajectoryValidationLogs = new ArrayList<>();
    private boolean trajectoryValidated = false;
    private boolean trajectoryPassed = false;

    public CollisionPanel(Engine engine, SceneNode rootNode, List<Joint> joints,
                          SelectionManager selectionManager, CollisionWorld collisionWorld) {
        this.engine = engine;
        this.rootNode = rootNode;
        this.joints = joints != null ? joints : new ArrayList<>();
        this.selectionManager = selectionManager;
        this.collisionWorld = collisionWorld;
    }

    public void setRootNode(SceneNode rootNode) {
        this.rootNode = rootNode;
    }

    public void setJoints(List<Joint> joints) {
        this.joints = joints != null ? joints : new ArrayList<>();
    }

    private void renderPhysicsSection() {
        if (engine == null || !ImGui.collapsingHeader("Physics (PhysX)")) return;
        PhysicsWorld physics = engine.getPhysicsWorld();
        if (!PhysicsWorld.isAvailable()) {
            ImGui.textColored(0.9f, 0.4f, 0.4f, 1f, "PhysX native library could not be loaded.");
            Throwable error = rsim2.physics.PhysX.getLoadError();
            if (error != null) ImGui.textWrapped(error.toString());
            return;
        }
        boolean enabled = physics.isEnabled();
        if (ImGui.checkbox("Enable Physics", enabled)) physics.setEnabled(!enabled);
        if (ImGui.isItemHovered()) ImGui.setTooltip("Joints follow torque-limited drives; scene objects fall, slide and get pushed.");
        if (physics.isRunning()) {
            ImGui.textDisabled(String.format("%d objects, %d driven joints, %d substeps, %.2f ms",
                    physics.getBodyCount(), physics.getRobotJointCount(), physics.getLastSubsteps(), physics.getLastStepMillis()));
            var contacts = physics.getContacts();
            if (!contacts.isEmpty() && ImGui.treeNode("Physical Contacts (" + contacts.size() + ")")) {
                for (var contact : contacts) ImGui.bulletText(contact.a().getId() + " - " + contact.b().getId());
                ImGui.treePop();
            }
            ImGui.textDisabled("Robot-object contact is simulated; only self and ground collisions block motion.");
        }

        boolean robotGravity = physics.isRobotGravity();
        if (ImGui.checkbox("Gravity on Robot Links", robotGravity)) physics.setRobotGravity(!robotGravity);
        if (ImGui.isItemHovered()) ImGui.setTooltip("Off: servos are assumed to fully hold the arm's own weight.");

        float[] friction = {physics.getStaticFriction(), physics.getDynamicFriction()};
        ImGui.setNextItemWidth(160f);
        if (ImGui.dragFloat2("Friction (static/dyn)", friction, 0.01f, 0f, 2f, "%.2f")) physics.setFriction(friction[0], friction[1]);

        float[] density = {physics.getObjectDensity()};
        ImGui.setNextItemWidth(160f);
        if (ImGui.dragFloat("Object Density kg/m3", density, 10f, 10f, 20000f, "%.0f")) physics.setObjectDensity(density[0]);

        float[] gains = {physics.getDriveStiffness(), physics.getDriveDamping()};
        ImGui.setNextItemWidth(160f);
        if (ImGui.dragFloat2("Drive Stiffness/Damping", gains, 5f, 1f, 100000f, "%.0f")) physics.setDriveGains(gains[0], gains[1]);
        if (ImGui.isItemHovered()) ImGui.setTooltip("Acceleration drive (1/s² and 1/s): the same response for any link mass.");

        float[] torque = {physics.getJointTorqueFactor(), physics.getJawTorqueFactor()};
        ImGui.setNextItemWidth(160f);
        if (ImGui.dragFloat2("Torque Joint/Jaw (x arm weight)", torque, 0.005f, 0.001f, 20f, "%.3f")) physics.setTorqueFactors(torque[0], torque[1]);
        if (ImGui.isItemHovered()) ImGui.setTooltip("Multiples of the torque needed to hold the whole arm straight out against gravity.");
        if (physics.getArmWeightTorque() > 0) {
            ImGui.textDisabled(String.format("= %.2f / %.2f N·m", physics.getArmWeightTorque() * torque[0], physics.getArmWeightTorque() * torque[1]));
        }

        List<SceneNode> objects = ObjectInteractionController.objects(rootNode);
        if (!objects.isEmpty() && ImGui.treeNode("Static Objects")) {
            for (int i = 0; i < objects.size(); i++) {
                SceneNode object = objects.get(i);
                ImGui.pushID("static" + i);
                boolean pinned = object.isPhysicsStatic();
                if (ImGui.checkbox(object.getId(), pinned)) object.setPhysicsStatic(!pinned);
                if (ImGui.isItemHovered()) ImGui.setTooltip("Pinned in place (tables, fixtures); still movable with the gizmo.");
                ImGui.popID();
            }
            ImGui.treePop();
        }
    }

    public boolean isVisible() {
        return visible;
    }

    public void setVisible(boolean visible) {
        this.visible = visible;
    }

    public void toggleVisible() {
        this.visible = !this.visible;
    }

    public boolean isStopOnCollision() {
        return stopOnCollision.get();
    }

    public void render() {
        if (!visible) return;

        float displayWidth = ImGui.getIO().getDisplaySizeX();
        float displayHeight = ImGui.getIO().getDisplaySizeY();
        float panelWidth = 320.0f;
        float panelHeight = Math.min(380.0f, displayHeight - 80.0f);

        ImGui.setNextWindowPos(displayWidth - 320.0f - panelWidth - 10.0f, 50.0f, ImGuiCond.FirstUseEver);
        ImGui.setNextWindowSize(panelWidth, panelHeight, ImGuiCond.FirstUseEver);

        ImBoolean openBool = new ImBoolean(visible);
        if (ImGui.begin("Collision Detection", openBool, ImGuiWindowFlags.None)) {

            CollisionFilter filter = collisionWorld.getFilter();
            CollisionResult result = collisionWorld.getLastResult();

            enableCollision.set(filter.isEnabled());
            enableGroundCollision.set(filter.isGroundCollisionEnabled());
            debugWireframes.set(collisionWorld.isDebugWireframesEnabled());

            if (!filter.isEnabled()) {
                ImGui.pushStyleColor(ImGuiCol.Button, 0.35f, 0.35f, 0.35f, 1.0f);
                ImGui.button("Disabled", -1.0f, 26.0f);
                ImGui.popStyleColor();
            } else if (result.hasCollision()) {
                ImGui.pushStyleColor(ImGuiCol.Button, 0.85f, 0.2f, 0.2f, 1.0f);
                ImGui.button(String.format("🔴 %d Collisions Detected", result.getCollisionCount()), -1.0f, 26.0f);
                ImGui.popStyleColor();
            } else {
                ImGui.pushStyleColor(ImGuiCol.Button, 0.15f, 0.65f, 0.35f, 1.0f);
                ImGui.button("🟢 Safe (No Collision)", -1.0f, 26.0f);
                ImGui.popStyleColor();
            }

            ImGui.spacing();

            if (ImGui.checkbox("Enable Collision Detection", enableCollision)) {
                filter.setEnabled(enableCollision.get());
            }

            if (ImGui.checkbox("Ground Collision", enableGroundCollision)) {
                filter.setGroundCollisionEnabled(enableGroundCollision.get());
            }

            if (ImGui.collapsingHeader("Allow Robot Contact")) {
                List<SceneNode> objects = ObjectInteractionController.objects(rootNode);
                if (objects.isEmpty()) ImGui.textDisabled("No scene objects.");
                for (int i = 0; i < objects.size(); i++) {
                    SceneNode object = objects.get(i);
                    ImGui.pushID(i);
                    boolean allowed = object.isRobotContactAllowed();
                    if (ImGui.checkbox(object.getId(), allowed)) object.setRobotContactAllowed(!allowed);
                    if (ImGui.isItemHovered()) ImGui.setTooltip("Allow any robot part to overlap this object.");
                    ImGui.popID();
                }
            }

            renderPhysicsSection();

            if (ImGui.checkbox("Show 3D Bounding Boxes (Wireframe)", debugWireframes)) {
                collisionWorld.setDebugWireframesEnabled(debugWireframes.get());
            }

            float[] marginMm = new float[]{ filter.getCollisionMargin() * 1000.0f };
            ImGui.setNextItemWidth(120.0f);
            if (ImGui.sliderFloat("Margin (mm)", marginMm, 0.0f, 5.0f, "%.1f mm")) {
                filter.setCollisionMargin(marginMm[0] * 0.001f);
            }

            if (filter.isAutoAcmComputed()) {
                ImGui.textColored(0.3f, 0.8f, 0.4f, 1.0f, "ACM (Allowed Collision Matrix): Active");
            }

            ImGui.separator();
            ImGui.spacing();

            if (result.hasCollision() && filter.isEnabled()) {
                ImGui.textColored(1.0f, 0.4f, 0.4f, 1.0f, "Colliding Parts:");

                if (ImGui.button("Ignore Current Contacts", -1.0f, 24.0f)) {
                    filter.ignoreCurrentContacts(result);
                }
                ImGui.spacing();

                List<ContactPair> contacts = result.getContacts();
                for (int i = 0; i < contacts.size(); i++) {
                    ContactPair contact = contacts.get(i);
                    ImGui.pushID("contact_" + i);

                    ImGui.bulletText(contact.getDescription());

                    ImGui.sameLine(ImGui.getWindowWidth() - 75.0f);
                    if (contact.getNodeA() != null && contact.getNodeB() != null) {
                        if (ImGui.button("Ignore", 60.0f, 19.0f)) {
                            filter.ignorePair(contact.getNodeA().getId(), contact.getNodeB().getId());
                        }
                    }
                    ImGui.popID();
                }
                ImGui.spacing();
                ImGui.separator();
            }

            Set<String> ignoredPairs = filter.getCustomIgnoredPairs();
            if (!ignoredPairs.isEmpty()) {
                if (ImGui.collapsingHeader("Ignored Pairs (" + ignoredPairs.size() + ")")) {
                    if (ImGui.button("Clear All", -1.0f, 22.0f)) {
                        filter.clearIgnoredPairs();
                    }
                    ImGui.spacing();
                    String toRemove = null;
                    for (String pair : ignoredPairs) {
                        ImGui.bulletText(pair);
                        ImGui.sameLine(ImGui.getWindowWidth() - 40.0f);
                        if (ImGui.button("X##" + pair, 24.0f, 18.0f)) {
                            toRemove = pair;
                        }
                    }
                    if (toRemove != null) {
                        String[] parts = toRemove.split("::");
                        if (parts.length == 2) filter.unignorePair(parts[0], parts[1]);
                    }
                }
            }

        }
        ImGui.end();

        if (!openBool.get()) {
            this.visible = false;
        }
    }
}
