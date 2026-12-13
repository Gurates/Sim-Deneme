package rsim2.script;

import org.junit.jupiter.api.Test;
import rsim2.collision.BoxShape;
import rsim2.scene.ObjectInteractionController;
import rsim2.scene.SceneNode;

import static org.junit.jupiter.api.Assertions.*;

class PlaceBesideRobotTest {
    @Test void importedObjectIsMovedOutOfTheRobot() {
        SceneNode root = new SceneNode("world");
        SceneNode base = new SceneNode("base");
        base.setCollisionShape(new BoxShape(-.1f, 0, -.1f, .1f, .5f, .1f));
        root.addChild(base);
        SceneNode object = new SceneNode("box");
        object.setCollisionShape(new BoxShape(-.2f, -.1f, -.2f, .2f, .1f, .2f));
        object.setRobotPart(false);
        object.getLocalPosition().y = .1f;
        root.addChild(object);

        ModelImportScript.placeBesideRobot(root, object);

        assertFalse(ObjectInteractionController.objectBounds(base).intersects(ObjectInteractionController.objectBounds(object)));
        assertEquals(.1f, object.getLocalPosition().y, 1e-6f, "Stays on the ground");
    }

    @Test void objectAwayFromTheRobotIsLeftAlone() {
        SceneNode root = new SceneNode("world");
        SceneNode base = new SceneNode("base");
        base.setCollisionShape(new BoxShape(-.1f, 0, -.1f, .1f, .5f, .1f));
        root.addChild(base);
        SceneNode object = new SceneNode("box");
        object.setCollisionShape(new BoxShape(-.05f, -.05f, -.05f, .05f, .05f, .05f));
        object.setRobotPart(false);
        object.getLocalPosition().set(1, .05f, 0);
        root.addChild(object);

        ModelImportScript.placeBesideRobot(root, object);

        assertEquals(1f, object.getLocalPosition().x, 1e-6f);
    }
}
