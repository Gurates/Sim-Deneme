package rsim2.ai;

import org.joml.Vector3f;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import rsim2.motion.MotionPlayer;
import rsim2.motion.MotionSequence;
import rsim2.scene.Joint;
import rsim2.scene.JointType;
import rsim2.scene.SceneNode;

import java.util.List;

import static org.junit.jupiter.api.Assertions.*;

class AnimationStartTest {
    private final MotionPlayer player = new MotionPlayer();
    private Joint shoulder;
    private Joint elbow;
    private List<Joint> joints;

    @BeforeEach void setup() {
        SceneNode base = new SceneNode("base");
        SceneNode upper = new SceneNode("upper");
        SceneNode lower = new SceneNode("lower");
        base.addChild(upper);
        upper.addChild(lower);
        shoulder = new Joint("shoulder", base, upper, JointType.REVOLUTE, new Vector3f(0, 0, 1), -3, 3, 1);
        elbow = new Joint("elbow", upper, lower, JointType.REVOLUTE, new Vector3f(0, 0, 1), -3, 3, 1);
        joints = List.of(shoulder, elbow);
        shoulder.setAngle((float) Math.toRadians(30));
        elbow.setAngle((float) Math.toRadians(-20));
    }

    private MotionSequence run(String animation) {
        var result = AiActionExecutor.processAndExecute("{\"animation\":" + animation + "}", joints, player);
        assertFalse(result.rejected, result.cleanedMessage);
        return result.generatedSequence;
    }

    private void assertNoJump() {
        double limit = Math.toRadians(3);
        for (int i = 0; i < 5000 && player.isPlaying(); i++) {
            float a = shoulder.getCurrentAngleRadians();
            float b = elbow.getCurrentAngleRadians();
            player.update(0.01f, joints);
            assertEquals(a, shoulder.getCurrentAngleRadians(), limit);
            assertEquals(b, elbow.getCurrentAngleRadians(), limit);
        }
        assertFalse(player.isPlaying());
    }

    private void assertAngles(double shoulderDegrees, double elbowDegrees) {
        assertEquals(shoulderDegrees, Math.toDegrees(shoulder.getCurrentAngleRadians()), 0.1);
        assertEquals(elbowDegrees, Math.toDegrees(elbow.getCurrentAngleRadians()), 0.1);
    }

    @Test void differentStartAnglesGetALeadIn() {
        var motion = run("{\"duration\":2,\"keyframes\":[{\"time\":0,\"joints\":{\"shoulder\":-30,\"elbow\":0}},{\"time\":2,\"joints\":{\"shoulder\":0,\"elbow\":40}}]}");
        float lead = (float) (1.5 * Math.toRadians(60));
        assertEquals(30, motion.getKeyframes().get(0).getJointAngle("shoulder"), 0.01);
        assertEquals(lead, motion.getKeyframes().get(1).getTimeSeconds(), 0.001);
        assertEquals(2 + lead, motion.getDurationSeconds(), 0.001);
        assertNoJump();
        assertAngles(0, 40);
    }

    @Test void lateFirstKeyframeAndMissingJointsDoNotJump() {
        run("{\"duration\":3,\"keyframes\":[{\"time\":1,\"joints\":{\"shoulder\":40}},{\"time\":1.2,\"joints\":{\"elbow\":60}},{\"time\":3,\"joints\":{\"shoulder\":0}}]}");
        assertNoJump();
        assertAngles(0, 60);
    }

    @Test void matchingStartKeepsTiming() {
        var motion = run("{\"duration\":2,\"keyframes\":[{\"time\":0,\"joints\":{\"shoulder\":30,\"elbow\":-20}},{\"time\":2,\"joints\":{\"shoulder\":0,\"elbow\":0}}]}");
        assertEquals(2, motion.getKeyframes().size());
        assertEquals(2, motion.getDurationSeconds(), 0.001);
    }

    @Test void loopsAndSegmentedMotionKeepTheirKeyframes() {
        String frames = "\"duration\":1,\"keyframes\":[{\"time\":0,\"joints\":{\"shoulder\":0}},{\"time\":1,\"joints\":{\"shoulder\":0}}]}";
        var loop = run("{\"loop\":true," + frames);
        assertEquals(1, loop.getDurationSeconds(), 0.001);
        assertEquals(0, loop.getKeyframes().get(0).getJointAngle("shoulder"), 0.001);
        player.stop();
        player.setSegmentedMotion(true);
        assertTrue(player.isSegmentedMotion());
        var segmented = run("{" + frames);
        assertEquals(1, segmented.getDurationSeconds(), 0.001);
        assertEquals(2, segmented.getKeyframes().size());
        assertEquals(0, segmented.getKeyframes().get(0).getJointAngle("shoulder"), 0.001);
    }

    @Test void promptStatesTheCurrentMode() {
        SceneNode root = new SceneNode("world");
        assertTrue(RobotContextBuilder.buildContext(root, joints, null, player).contains("Motion Mode: continuous"));
        player.setSegmentedMotion(true);
        assertTrue(RobotContextBuilder.buildContext(root, joints, null, player).contains("Motion Mode: segmented"));
    }
}
