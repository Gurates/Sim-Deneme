package rsim2.physics;

import org.joml.Vector3f;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import rsim2.collision.BoxShape;
import rsim2.collision.MotionCollisionState;
import rsim2.scene.Joint;
import rsim2.scene.JointType;
import rsim2.scene.ObjectInteractionController;
import rsim2.scene.SceneNode;

import java.util.ArrayList;
import java.util.List;

import static org.junit.jupiter.api.Assertions.*;
import static org.junit.jupiter.api.Assumptions.assumeTrue;

class FrictionGraspTest {
    static final float DT = 1f / 60f;
    PhysicsWorld world;
    ObjectInteractionController interactions;
    SceneNode root, arm, palm, fixedJaw, movingJaw, box;
    Joint roll, jaw;
    List<Joint> joints;
    final List<String> events = new ArrayList<>();

    static SceneNode link(String id, SceneNode parent, float x, float y, BoxShape shape) {
        SceneNode node = new SceneNode(id);
        node.getLocalPosition().set(x, y, 0);
        node.setCollisionShape(shape);
        parent.addChild(node);
        return node;
    }

    @BeforeEach void setup() {
        assumeTrue(PhysicsWorld.isAvailable(), "PhysX natives not available");
        world = new PhysicsWorld();
        world.setObjectDensity(200f);
        interactions = new ObjectInteractionController();
        root = new SceneNode("world");
        arm = link("arm", root, 0, 1, new BoxShape(0, -.02f, -.02f, .9f, .02f, .02f));
        palm = link("palm", arm, 1, 0, new BoxShape(-.05f, -.15f, -.05f, .05f, .15f, .05f));
        fixedJaw = link("fixed_jaw", palm, .2f, -.09f, new BoxShape(-.15f, -.02f, -.05f, .15f, .02f, .05f));
        movingJaw = link("moving_jaw", palm, .05f, .12f, new BoxShape(0, -.02f, -.05f, .3f, .02f, .05f));
        roll = new Joint("roll", root, arm, JointType.REVOLUTE, new Vector3f(1, 0, 0), -3f, 3f, 2f);
        jaw = new Joint("jaw", palm, movingJaw, JointType.REVOLUTE, new Vector3f(0, 0, 1), -.6f, .3f, 2);
        joints = List.of(roll, jaw);
        box = link("box", root, 1.2f, 1.015f, new BoxShape(-.04f, -.0845f, -.04f, .04f, .0845f, .04f));
        box.setRobotPart(false);
    }

    @AfterEach void teardown() {
        if (world != null) world.dispose();
    }

    boolean restoreCommand = true;

    void frame() {
        frame(DT);
    }

    void frame(float dt) {
        if (restoreCommand) world.beginFrame();
        for (Joint j : joints) j.getMotor().update(dt);
        interactions.setContactQuery(world.isRunning() ? world : null);
        events.addAll(interactions.updateGripping(root, joints));
        world.update(root, joints, dt, 0f);
    }

    void frames(float seconds) {
        for (float t = 0; t < seconds; t += DT) frame();
    }

    Vector3f boxPos() {
        return box.getWorldTransform().getTranslation(new Vector3f());
    }

    @Test void restingObjectReportsContactWithTheFixedJaw() {
        frames(0.5f);
        assertTrue(world.robotNodesTouching(box).contains(fixedJaw), "Contacts: " + world.getContacts());
        assertFalse(interactions.isHeld(box), "Resting on one jaw is not a grip");
    }

    @Test void closingJawGripsByFrictionAndCarriesObjectAgainstGravity() {
        frames(0.5f);
        jaw.getMotor().setTargetAngleRadians(-.6f);
        frames(1.0f);
        assertTrue(interactions.isHeld(box), "Gripped after closing. Events: " + events);
        assertSame(root, box.getParent(), "Friction grip does not reparent");
        assertSame(palm, interactions.holderOf(box));
        assertTrue(jaw.getCurrentAngleRadians() > -.6f + .05f, "Jaw stopped on the object: " + jaw.getCurrentAngleRadians());

        roll.getMotor().setTargetAngleRadians((float) Math.PI / 2);
        frames(2.5f);
        assertEquals(Math.PI / 2, roll.getCurrentAngleRadians(), 0.05);
        assertTrue(interactions.isHeld(box), "Still held after rolling. Events: " + events);
        assertTrue(boxPos().y > 0.9f, "Box carried, not dropped: " + boxPos());

        jaw.getMotor().setTargetAngleRadians(.3f);
        frames(2f);
        assertFalse(interactions.isHeld(box), "Released after opening. Events: " + events);
        assertTrue(events.stream().anyMatch(e -> e.startsWith("Released box")), "Events: " + events);
        assertTrue(boxPos().y < 0.1f, "Box falls to the ground once released: " + boxPos());
    }

    @Test void releaseCommandOpensTheJaw() {
        frames(0.5f);
        jaw.getMotor().setTargetAngleRadians(-.6f);
        frames(1.0f);
        assertTrue(interactions.isHeld(box));
        String message = interactions.release(root, "box");
        assertTrue(message.contains("Opening jaw"), message);
        frames(1.0f);
        assertFalse(interactions.isHeld(box));
        assertTrue(jaw.getCurrentAngleRadians() > 0.2f, "Jaw opened: " + jaw.getCurrentAngleRadians());
    }

    @Test void runtimeGuardLetsPhysicsResolveRobotObjectContact() {
        SceneNode block = link("block", root, .5f, 1f, new BoxShape(-.05f, -.05f, -.05f, .05f, .05f, .05f));
        block.setRobotPart(false);
        float[] before = {0f, 0f};
        MotionCollisionState kinematic = new MotionCollisionState();
        kinematic.beginStep(root, joints);
        roll.setAngle(1f);
        assertNotNull(kinematic.validateAndCommit(root, joints), "Kinematic mode blocks the overlap");
        roll.setAngle(before[0]);
        MotionCollisionState physics = new MotionCollisionState();
        physics.setPhysicsActive(true);
        physics.beginStep(root, joints);
        roll.setAngle(1f);
        assertNull(physics.validateAndCommit(root, joints));
    }

    @Test void idleGripperDoesNotOscillate() {
        root.removeChild(box);
        roll.getMotor().setTargetAngleRadians(1.2f);
        jaw.getMotor().setTargetAngleRadians(-.3f);
        frames(3f);
        float min = Float.MAX_VALUE, max = -Float.MAX_VALUE, rollMin = Float.MAX_VALUE, rollMax = -Float.MAX_VALUE;
        for (int i = 0; i < 120; i++) {
            frame();
            float a = world.measuredAngle(jaw), r = world.measuredAngle(roll);
            min = Math.min(min, a); max = Math.max(max, a);
            rollMin = Math.min(rollMin, r); rollMax = Math.max(rollMax, r);
        }
        System.out.printf("OSC jaw %.5f..%.5f roll %.5f..%.5f%n", min, max, rollMin, rollMax);
        assertTrue(max - min < Math.toRadians(.1), "Jaw swings " + Math.toDegrees(max - min) + " degrees at rest");
        assertTrue(rollMax - rollMin < Math.toRadians(.1), "Roll swings " + Math.toDegrees(rollMax - rollMin) + " degrees at rest");
        assertEquals(-.3f, (min + max) / 2, Math.toRadians(1));
    }

    @Test void largeRobotTracksWithoutSwinging() {
        root.removeChild(box);
        root.getLocalScale().set(10f);
        roll.getMotor().setTargetAngleRadians(1.2f);
        jaw.getMotor().setTargetAngleRadians(-.3f);
        frames(4f);
        float min = Float.MAX_VALUE, max = -Float.MAX_VALUE;
        for (int i = 0; i < 120; i++) {
            frame();
            min = Math.min(min, world.measuredAngle(jaw));
            max = Math.max(max, world.measuredAngle(jaw));
        }
        assertEquals(1.2f, world.measuredAngle(roll), Math.toRadians(1));
        assertEquals(-.3f, (min + max) / 2, Math.toRadians(1));
        assertTrue(max - min < Math.toRadians(.1), "Jaw swings " + Math.toDegrees(max - min) + " degrees at rest");
    }

    @Test void jawBlockedByObjectShowsMeasuredAngleOnShortFrames() {
        jaw.getMotor().setTargetAngleRadians(jaw.getMinLimit());
        frames(2f);
        float measured = world.measuredAngle(jaw);
        assertTrue(Math.abs(jaw.getMotor().getTargetAngleRadians() - measured) > Math.toRadians(2), "Jaw is stopped by the box");
        for (int i = 0; i < 20; i++) {
            frame(1f / 1000f);
            assertEquals(world.measuredAngle(jaw), jaw.getCurrentAngleRadians(), 1e-6f, "Frame " + i + " shows the commanded angle");
        }
    }
}
