package rsim2.physics;

import org.joml.Vector3f;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import rsim2.collision.BoxShape;
import rsim2.graphics.Mesh;
import rsim2.scene.Joint;
import rsim2.scene.JointType;
import rsim2.scene.SceneNode;

import java.util.ArrayList;
import java.util.List;

import static org.junit.jupiter.api.Assertions.*;
import static org.junit.jupiter.api.Assumptions.assumeTrue;

class PhysicsWorldTest {
    PhysicsWorld world;
    SceneNode root;
    List<Joint> joints;

    @BeforeEach void setup() {
        assumeTrue(PhysicsWorld.isAvailable(), "PhysX natives not available");
        world = new PhysicsWorld();
        root = new SceneNode("world");
        joints = new ArrayList<>();
    }

    @AfterEach void teardown() {
        if (world != null) world.dispose();
    }

    static SceneNode box(String id, SceneNode parent, float x, float y, float z, float half, boolean robot) {
        SceneNode n = new SceneNode(id);
        n.getLocalPosition().set(x, y, z);
        n.setCollisionShape(new BoxShape(-half, -half, -half, half, half, half));
        n.setRobotPart(robot);
        parent.addChild(n);
        return n;
    }

    void run(float seconds) {
        for (float t = 0; t < seconds; t += 1f / 60f) world.update(root, joints, 1f / 60f, 0f);
    }

    @Test void objectFallsAndRestsOnGround() {
        SceneNode cube = box("cube", root, 0, 1, 0, 0.05f, false);
        run(2f);
        assertTrue(world.isSimulated(cube));
        assertEquals(0.05f, cube.getWorldTransform().getTranslation(new Vector3f()).y, 0.005f);
    }

    @Test void staticObjectStaysInPlace() {
        SceneNode table = box("table", root, 0, 1, 0, 0.05f, false);
        table.setPhysicsStatic(true);
        SceneNode cube = box("cube", root, 0, 1.5f, 0, 0.05f, false);
        run(2f);
        assertEquals(1f, table.getWorldTransform().getTranslation(new Vector3f()).y, 1e-4f);
        assertEquals(1.1f, cube.getWorldTransform().getTranslation(new Vector3f()).y, 0.01f, "Cube rests on the static table");
    }

    @Test void userMoveTeleportsBody() {
        SceneNode cube = box("cube", root, 0, 0.05f, 0, 0.05f, false);
        run(0.5f);
        cube.getLocalPosition().set(1, 0.05f, 0);
        run(0.5f);
        Vector3f p = cube.getWorldTransform().getTranslation(new Vector3f());
        assertEquals(1f, p.x, 0.01f);
        assertEquals(0.05f, p.y, 0.01f);
    }

    Joint arm() {
        SceneNode base = box("base", root, 0, 0.1f, 0, 0.05f, true);
        SceneNode link = new SceneNode("link");
        link.setCollisionShape(new BoxShape(0, -0.02f, -0.02f, 0.5f, 0.02f, 0.02f));
        link.getLocalPosition().set(0, 0.1f, 0);
        base.addChild(link);
        Joint j = new Joint("shoulder", base, link, JointType.REVOLUTE, new Vector3f(0, 1, 0), -3f, 3f, 2f);
        joints.add(j);
        return j;
    }

    @Test void driveTracksCommandedAngle() {
        Joint j = arm();
        for (int i = 0; i < 120; i++) {
            j.setAngle(0.8f);
            world.update(root, joints, 1f / 60f, 0f);
        }
        assertEquals(1, world.getRobotJointCount());
        assertEquals(0.8f, j.getCurrentAngleRadians(), 0.02f);
    }

    @Test void armPushesObject() {
        Joint j = arm();
        SceneNode cube = box("cube", root, 0.35f, 0.12f, -0.25f, 0.12f, false);
        world.setObjectDensity(50f);
        run(0.5f);
        float startZ = cube.getWorldTransform().getTranslation(new Vector3f()).z;
        for (int i = 0; i < 120; i++) {
            j.setAngle(Math.min(1.2f, i * 0.02f));
            world.update(root, joints, 1f / 60f, 0f);
        }
        float endZ = cube.getWorldTransform().getTranslation(new Vector3f()).z;
        assertTrue(endZ < startZ - 0.05f, "Cube pushed by the arm: " + startZ + " -> " + endZ);
    }

    @Test void heavyObjectStallsTorqueLimitedJoint() {
        Joint j = arm();
        box("block", root, 0.35f, 0.12f, -0.25f, 0.12f, false);
        world.setObjectDensity(2000f);
        run(0.2f);
        for (int i = 0; i < 120; i++) {
            j.setAngle(1.2f);
            world.update(root, joints, 1f / 60f, 0f);
        }
        assertTrue(j.getCurrentAngleRadians() < 1.0f, "Joint stalls against a 28 kg block: " + j.getCurrentAngleRadians());
    }

    @Test void heldObjectFollowsRobotKinematically() {
        Joint j = arm();
        SceneNode link = j.getChildNode();
        SceneNode cube = box("cube", link, 0.45f, 0, 0.06f, 0.03f, false);
        run(0.5f);
        assertTrue(world.isKinematic(cube));
        Vector3f before = cube.getWorldTransform().getTranslation(new Vector3f());
        assertEquals(0.2f, before.y, 1e-3f, "Held object does not fall");
        for (int i = 0; i < 60; i++) {
            j.setAngle(0.5f);
            world.update(root, joints, 1f / 60f, 0f);
        }
        assertEquals(0.5f, j.getCurrentAngleRadians(), 0.03f, "Held object does not block its own gripper");
    }

    @Test void releasedObjectFalls() {
        Joint j = arm();
        SceneNode cube = box("cube", j.getChildNode(), 0.45f, 0, 0.06f, 0.03f, false);
        run(0.2f);
        cube.reparentPreservingWorldTransform(root);
        run(1.5f);
        assertFalse(world.isKinematic(cube));
        assertEquals(0.03f, cube.getWorldTransform().getTranslation(new Vector3f()).y, 0.005f);
    }

    static SceneNode meshBox(String id, float hx, float hy, float hz) {
        float[] v = new float[24];
        for (int i = 0; i < 8; i++) {
            v[i * 3] = (i & 1) == 0 ? -hx : hx;
            v[i * 3 + 1] = (i & 2) == 0 ? -hy : hy;
            v[i * 3 + 2] = (i & 4) == 0 ? -hz : hz;
        }
        SceneNode n = new SceneNode(id, new Mesh(v, null, new int[0]));
        n.setRobotPart(false);
        return n;
    }

    @Test void scaledMeshObjectRestsOnItsFaceWithUnitRotation() {
        SceneNode box = meshBox("box", 40, 30, 20);
        box.getLocalScale().set(0.005f);
        box.getLocalPosition().set(-0.2f, 0.5f, 0);
        root.addChild(box);
        run(2f);
        assertEquals(0.15f, box.getWorldTransform().getTranslation(new Vector3f()).y, 0.003f, "Bottom face on the ground");
        assertEquals(1f, box.getLocalRotation().lengthSquared(), 2e-4f, "Rotation stays a unit quaternion");
        assertEquals(0.005f, box.getWorldTransform().getScale(new Vector3f()).x, 1e-5f, "Scale is preserved");
    }

    @Test void objectPlacedInsideTheRobotIsNotLaunched() {
        box("base", root, 0, 0.2f, 0, 0.2f, true);
        SceneNode cube = box("cube", root, 0.1f, 0.2f, 0, 0.15f, false);
        run(3f);
        Vector3f p = cube.getWorldTransform().getTranslation(new Vector3f());
        assertTrue(p.length() < 1.5f, "Pushed out gently, not launched: " + p);
    }

    @Test void frozenObjectHoldsItsPoseUntilReleased() {
        SceneNode cube = box("cube", root, 0, 1, 0, 0.05f, false);
        world.setFrozen(cube);
        run(1f);
        cube.getLocalPosition().y = 0.8f;
        run(0.5f);
        assertEquals(0.8f, cube.getWorldTransform().getTranslation(new Vector3f()).y, 1e-5f, "Edited value is kept");
        world.setFrozen(null);
        run(1.5f);
        assertEquals(0.05f, cube.getWorldTransform().getTranslation(new Vector3f()).y, 0.005f, "Falls once released");
    }
}
