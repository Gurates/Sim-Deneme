package rsim2;

import org.joml.Vector3f;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import rsim2.collision.BoxShape;
import rsim2.collision.CollisionWorld;
import rsim2.collision.EnvironmentMotionGuard;
import rsim2.collision.GraspZone;
import rsim2.scene.Joint;
import rsim2.scene.JointType;
import rsim2.scene.ObjectInteractionController;
import rsim2.scene.SceneNode;

import java.util.List;

import static org.junit.jupiter.api.Assertions.*;

class GraspZoneTest {
    SceneNode root, arm, palm, fixedJaw, movingJaw, box;
    Joint shoulder, jaw;
    List<Joint> joints;
    final EnvironmentMotionGuard guard = new EnvironmentMotionGuard();
    final ObjectInteractionController interactions = new ObjectInteractionController();

    static SceneNode link(String id, SceneNode parent, float x, float y, BoxShape shape) {
        SceneNode node = new SceneNode(id);
        node.getLocalPosition().set(x, y, 0);
        node.setCollisionShape(shape);
        parent.addChild(node);
        return node;
    }

    @BeforeEach void setup() {
        root = new SceneNode("world");
        arm = link("arm", root, 0, 1, new BoxShape(0, -.02f, -.02f, .9f, .02f, .02f));
        palm = link("palm", arm, 1, 0, new BoxShape(-.05f, -.15f, -.05f, .05f, .15f, .05f));
        fixedJaw = link("fixed_jaw", palm, .2f, -.09f, new BoxShape(-.15f, -.02f, -.05f, .15f, .02f, .05f));
        movingJaw = link("moving_jaw", palm, .05f, .12f, new BoxShape(0, -.02f, -.05f, .3f, .02f, .05f));
        shoulder = new Joint("shoulder", root, arm, new Vector3f(0, 1, 0));
        jaw = new Joint("jaw", palm, movingJaw, JointType.REVOLUTE, new Vector3f(0, 0, 1), -.6f, .3f, 2);
        joints = List.of(shoulder, jaw);
        box = link("box", root, 1.2f, 1, new BoxShape(-.04f, -.08f, -.04f, .04f, .08f, .04f));
        box.setRobotPart(false);
        rsim2.bridge.BridgeManager.getInstance().resetEmergencyStop();
    }

    @Test void detectsTheGripperAndItsClosedDirection() {
        List<GraspZone> zones = GraspZone.find(root, joints);
        assertEquals(1, zones.size());
        GraspZone zone = zones.get(0);
        assertSame(palm, zone.getTool());
        assertEquals(List.of(jaw), zone.getJaws());
        assertEquals(-.6f, zone.closedAngle(jaw), 1e-6, "Closed is the limit nearest the palm");
        assertTrue(zone.contains(box));
        Vector3f grasp = palm.getWorldTransform().transformPosition(zone.graspPointToolLocal());
        assertTrue(grasp.x > 1.05f && grasp.y > .9f && grasp.y < 1.15f, "Grasp point lies between the jaws: " + grasp);
    }

    @Test void objectBetweenTheJawsDoesNotCollideWithTheGripper() {
        assertNull(guard.collisionAtPose(root, joints));
        CollisionWorld world = new CollisionWorld();
        assertFalse(world.update(root, joints).hasCollision(), "No contact reported between the jaws");
    }

    @Test void objectOutsideTheZoneOrHittingTheArmStillCollides() {
        box.getLocalPosition().set(.93f, 1, 0);
        assertNotNull(guard.collisionAtPose(root, joints));
        box.getLocalPosition().set(.5f, 1, 0);
        String hit = guard.collisionAtPose(root, joints);
        assertNotNull(hit);
        assertTrue(hit.contains("arm"), hit);
    }

    @Test void swingingTheOpenGripperAroundTheObjectIsAllowed() {
        assertNull(guard.validateStep(root, joints, new float[]{.5f, .3f}, new float[]{0, .3f}),
                "Bringing the open jaws around the box must not be blocked");
    }

    @Test void closingTheJawGripsTheObjectAndOpeningReleasesIt() {
        jaw.setAngle(.3f);
        assertTrue(interactions.updateGripping(root, joints).isEmpty());
        String gripped = null;
        for (int frame = 1; frame <= 90 && gripped == null; frame++) {
            jaw.setAngle(.3f - .01f * frame);
            var events = interactions.updateGripping(root, joints);
            if (!events.isEmpty()) gripped = events.get(0);
        }
        assertNotNull(gripped, "Closing onto the box grips it");
        assertTrue(gripped.contains("box"), gripped);
        assertSame(palm, box.getParent());
        assertSame(box, interactions.grippedBy(jaw));
        float gripAngle = jaw.getCurrentAngleRadians();
        assertTrue(gripAngle > -.6f && gripAngle < .3f);

        jaw.setAngle(gripAngle - .2f);
        interactions.updateGripping(root, joints);
        assertEquals(gripAngle, jaw.getCurrentAngleRadians(), 1e-6);
        assertEquals(gripAngle, jaw.getMotor().getTargetAngleRadians(), 1e-6);

        float before = ObjectInteractionController.objectCenter(box).z;
        assertNull(guard.validateStep(root, joints, new float[]{0, gripAngle}, new float[]{.4f, gripAngle}));
        shoulder.setAngle(.4f);
        assertNotEquals(before, ObjectInteractionController.objectCenter(box).z, 1e-3f);

        Vector3f heldAt = ObjectInteractionController.objectCenter(box);
        jaw.setAngle(gripAngle + .1f);
        var released = interactions.updateGripping(root, joints);
        assertEquals(1, released.size(), released.toString());
        assertSame(root, box.getParent());
        assertNull(interactions.grippedBy(jaw));
        assertTrue(heldAt.distance(ObjectInteractionController.objectCenter(box)) < 1e-4f);
    }

    @Test void jawMovingWithNothingBetweenItGripsNothing() {
        root.removeChild(box);
        jaw.setAngle(.3f);
        interactions.updateGripping(root, joints);
        for (int frame = 1; frame <= 90; frame++) {
            jaw.setAngle(.3f - .01f * frame);
            assertTrue(interactions.updateGripping(root, joints).isEmpty());
        }
    }

    /** An L-shaped jaw: a finger along x and a hook hanging down at its tip. Its bounding box is mostly empty. */
    void makeMovingJawCurved() {
        rsim2.collision.CompoundShape hooked = new rsim2.collision.CompoundShape();
        hooked.addShape(new BoxShape(0, -.02f, -.05f, .3f, .02f, .05f));
        hooked.addShape(new BoxShape(.28f, -.2f, -.05f, .3f, 0, .05f));
        hooked.updateLocalAABB();
        movingJaw.setCollisionShape(hooked);
    }

    @Test void emptySpaceInsideACurvedJawDoesNotTouch() {
        makeMovingJawCurved();
        jaw.setAngle(0);
        GraspZone zone = GraspZone.find(root, joints).get(0);
        // Jaw frame origin is at world (1.05, 1.12). This cube sits in the L's empty corner.
        SceneNode cube = link("cube", root, 1.15f, .97f, new BoxShape(-.02f, -.02f, -.02f, .02f, .02f, .02f));
        cube.setRobotPart(false);
        assertFalse(zone.jawTouches(jaw, cube), "Inside the jaw's bounding box but clear of its surface");
        cube.getLocalPosition().set(1.15f, 1.09f, 0);
        assertTrue(zone.jawTouches(jaw, cube), "Overlapping the finger");
    }

    @Test void coarseClosingStepsStillStopTheJawOnTheSurface() {
        makeMovingJawCurved();
        jaw.setAngle(.3f);
        interactions.updateGripping(root, joints);
        String gripped = null;
        for (int frame = 1; frame <= 9 && gripped == null; frame++) {
            jaw.setAngle(.3f - .1f * frame);
            var events = interactions.updateGripping(root, joints);
            if (!events.isEmpty()) gripped = events.get(0);
        }
        assertNotNull(gripped, "Closing onto the box grips it");
        GraspZone zone = GraspZone.find(root, joints).get(0);
        float gripAngle = jaw.getCurrentAngleRadians();
        assertTrue(zone.jawTouches(jaw, box), "Held at an angle where the jaw touches");
        jaw.setAngle(gripAngle + .005f);
        assertFalse(zone.jawTouches(jaw, box), "A hair more open is clear: stopped at first contact, not deep inside");
        jaw.setAngle(gripAngle);
    }

    @Test void jawTouchingFromOneSideStopsButDoesNotLift() {
        box.getLocalPosition().set(1.2f, 1.03f, 0); // clear of the fixed jaw: nothing opposes the moving jaw
        jaw.setAngle(.3f);
        interactions.updateGripping(root, joints);
        for (int frame = 1; frame <= 90; frame++) {
            jaw.setAngle(.3f - .01f * frame);
            assertTrue(interactions.updateGripping(root, joints).isEmpty(), "Brushing one side grips nothing");
        }
        assertSame(root, box.getParent());
        assertNull(interactions.grippedBy(jaw));
        GraspZone zone = GraspZone.find(root, joints).get(0);
        float stopped = jaw.getCurrentAngleRadians();
        assertTrue(stopped > -.6f, "The jaw stopped on the box instead of closing through it");
        assertTrue(zone.jawTouches(jaw, box));

        jaw.setAngle(stopped + .1f); // opening frees the jaw
        interactions.updateGripping(root, joints);
        jaw.setAngle(stopped + .2f);
        interactions.updateGripping(root, joints);
        assertEquals(stopped + .2f, jaw.getCurrentAngleRadians(), 1e-6);
    }

    @Test void singleJointArmWithoutGripperHasNoZone() {
        SceneNode world = new SceneNode("w");
        SceneNode pivot = link("pivot", world, 0, 1, new BoxShape(-.1f, -.1f, -.1f, .1f, .1f, .1f));
        assertTrue(GraspZone.find(world, List.of(new Joint("j", world, pivot, new Vector3f(0, 0, 1)))).isEmpty());
    }
}
