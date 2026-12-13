package rsim2.motion;

import org.joml.Vector3f;
import org.junit.jupiter.api.Test;
import rsim2.scene.Joint;
import rsim2.scene.JointType;
import rsim2.scene.SceneNode;

import java.util.List;

import static org.junit.jupiter.api.Assertions.*;

class MotionStartAnglesTest {
    @Test void startAnglesReadTheFirstFrameWithoutMovingJoints() {
        SceneNode base = new SceneNode("base");
        SceneNode arm = new SceneNode("arm");
        base.addChild(arm);
        Joint j = new Joint("j_arm", base, arm, JointType.REVOLUTE, new Vector3f(0, 0, 1), -1f, 1f, 2f);
        j.setAngle(0.3f);
        MotionSequence seq = new MotionSequence("m", 1f, false);
        Keyframe a = new Keyframe(0f);
        a.addJointAngle("j_arm", 90f);
        Keyframe b = new Keyframe(1f);
        b.addJointAngle("j_arm", 10f);
        seq.addKeyframe(a);
        seq.addKeyframe(b);
        MotionPlayer player = new MotionPlayer();
        player.loadSequence(seq);

        var angles = player.startAngles(List.of(j));

        assertEquals(1f, angles.get(j), 1e-6f, "Clamped to the joint limit");
        assertEquals(0.3f, j.getCurrentAngleRadians(), 1e-6f, "Joint is not moved");
    }
}
