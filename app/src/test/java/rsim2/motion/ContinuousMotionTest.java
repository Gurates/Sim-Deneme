package rsim2.motion;

import org.joml.Vector3f;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;
import rsim2.io.MotionSequenceIO;
import rsim2.scene.Joint;
import rsim2.scene.JointType;
import rsim2.scene.SceneNode;

import java.nio.file.Files;
import java.nio.file.Path;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.Random;

import static org.junit.jupiter.api.Assertions.*;

class ContinuousMotionTest {
    private static MotionSequence sequence(float... timesAndAngles) {
        var sequence = new MotionSequence("m", .01f, false);
        for (int i = 0; i < timesAndAngles.length; i += 2) {
            sequence.addKeyframe(new Keyframe(timesAndAngles[i], Map.of("j", timesAndAngles[i + 1])));
        }
        return sequence;
    }

    private static Float at(MotionSequence sequence, String joint, float time) {
        Map<String, Float> out = new HashMap<>();
        sequence.sampleClamped(time, out);
        return out.get(joint);
    }

    private static float at(MotionSequence sequence, float time) { return at(sequence, "j", time); }

    private static float speed(MotionSequence sequence, float time) {
        return (at(sequence, time + .005f) - at(sequence, time - .005f)) / .01f;
    }

    private static List<Joint> joints() {
        SceneNode base = new SceneNode("base"), arm = new SceneNode("arm");
        base.addChild(arm);
        return List.of(new Joint("j", base, arm, JointType.REVOLUTE, new Vector3f(0, 0, 1), -3f, 3f, 2f));
    }

    @Test void interiorKeyframesFlowByDefaultAndStopWhenSegmented() {
        var motion = sequence(0, 0, 1, 10, 2, 20, 3, 30);
        assertFalse(motion.isSegmented());
        assertFalse(new MotionPlayer().isSegmentedMotion());
        assertEquals(10, speed(motion, 1), .1);
        assertEquals(10, speed(motion, 2), .1);
        assertEquals(10, at(motion, 1));
        assertEquals(0, speed(motion, .006f), .5);
        motion.setSegmented(true);
        assertEquals(0, speed(motion, 1), .5);
        assertEquals(10 * .25f * .25f * 2.5f, at(motion, .25f), 1e-5);
    }

    @Test void twoKeyframesMatchTheSegmentedCurve() {
        var motion = sequence(0, -20, 2, 50);
        for (float t = 0; t <= 2; t += .1f) {
            motion.setSegmented(false);
            float flowing = at(motion, t);
            motion.setSegmented(true);
            assertEquals(at(motion, t), flowing, 1e-4);
        }
    }

    @Test void neverOvershootsOrExceedsPlannerSpeedAndAcceleration() {
        var random = new Random(4);
        for (int run = 0; run < 200; run++) {
            float[] data = new float[24];
            double maxSpeed = 0, maxAcceleration = 0;
            for (int i = 2; i < data.length; i += 2) {
                float dt = .1f + random.nextFloat();
                data[i] = data[i - 2] + dt;
                data[i + 1] = random.nextInt(4) == 0 ? data[i - 1] : random.nextFloat() * 180 - 90;
                double distance = Math.abs(data[i + 1] - data[i - 1]);
                maxSpeed = Math.max(maxSpeed, 1.5 * distance / dt);
                maxAcceleration = Math.max(maxAcceleration, 6 * distance / dt / dt);
            }
            var motion = sequence(data);
            for (int i = 2; i < data.length; i += 2) {
                float low = Math.min(data[i - 1], data[i + 1]), high = Math.max(data[i - 1], data[i + 1]);
                double step = (data[i] - data[i - 2]) / 20.0;
                for (int k = 1; k < 20; k++) {
                    float before = at(motion, (float) (data[i - 2] + step * (k - 1)));
                    float now = at(motion, (float) (data[i - 2] + step * k));
                    float after = at(motion, (float) (data[i - 2] + step * (k + 1)));
                    assertTrue(now >= low && now <= high);
                    assertTrue(Math.abs(now - before) / step <= maxSpeed * 1.001 + .05);
                    assertTrue(Math.abs(after - 2 * now + before) / step / step <= maxAcceleration * 1.001 + 5);
                }
            }
        }
    }

    @Test void holdsStayStillAndReversalsStop() {
        var motion = sequence(0, 0, 1, 30, 2, 30, 3, 60, 4, 10);
        for (float t = 1; t <= 2; t += .05f) assertEquals(30, at(motion, t));
        assertEquals(0, speed(motion, 3), 1);
    }

    @Test void sparseJointsInterpolateBetweenTheirOwnKeyframes() {
        var motion = new MotionSequence("sparse", 4, false);
        motion.addKeyframe(new Keyframe(0, Map.of("a", 0f, "b", 0f)));
        motion.addKeyframe(new Keyframe(1, Map.of("a", 10f)));
        motion.addKeyframe(new Keyframe(2, Map.of("a", 20f, "late", 5f)));
        motion.addKeyframe(new Keyframe(3, Map.of("a", 30f)));
        motion.addKeyframe(new Keyframe(4, Map.of("b", 40f)));
        assertEquals(20, at(motion, "b", 2), 1e-4);
        assertEquals(40 * .15625f, at(motion, "b", 1), 1e-4);
        assertNull(at(motion, "late", .5f));
        assertEquals(5, at(motion, "late", 1.5f));
        assertEquals(30, at(motion, "a", 4));
        motion.addRestTime(2);
        assertEquals(20, at(motion, "b", 2), 1e-4);
        assertEquals(20, at(motion, "b", 2.01f), .05);
    }

    @Test void duplicateTimesStayFinite() {
        var motion = sequence(0, 0, 1, 10, 1, 12, 1.0000001f, 12, 2, 20);
        for (float t = 0; t <= 2; t += .01f) assertTrue(Float.isFinite(at(motion, t)));
        assertEquals(12, at(motion, 1));
        var start = sequence(0, 1, 0, 2);
        assertTrue(Float.isFinite(at(start, 0)));
    }

    @Test void editedKeyframesAreNotServedFromAStaleCurve() {
        var motion = sequence(0, 0, 1, 10, 2, 20);
        assertEquals(10, at(motion, 1));
        motion.getKeyframes().get(1).getJointAnglesDegrees().put("j", 4f);
        assertEquals(4, at(motion, 1));
        motion.getKeyframes().get(1).setTimeSeconds(.5f);
        assertEquals(4, at(motion, .5f));
        motion.getKeyframes().removeLast();
        assertEquals(4, at(motion, 2));
    }

    @Test void eventsRestAndTheRunningCurveSurvivesCompletionAndSaving(@TempDir Path directory) throws Exception {
        var running = sequence(0, 0, 1, 10, 2, 20, 3, 30);
        running.addRestTime(2);
        assertEquals(0, speed(running, 2), .5);
        assertTrue(speed(running, 1) > 5);
        var expected = new float[61];
        for (int i = 0; i < expected.length; i++) expected[i] = at(running, i * .05f);

        running.addEvent(new MotionEvent(2, "box", null, new Vector3f()));
        Path file = directory.resolve("m.motion.json");
        MotionSequenceIO.save(running, file);
        String json = Files.readString(file);
        assertFalse(json.contains("segmented") || json.contains("pathChecked") || json.contains("curve"));
        var loaded = MotionSequenceIO.load(file);
        for (int i = 0; i < expected.length; i++) {
            assertEquals(expected[i], at(running, i * .05f));
            assertEquals(expected[i], at(loaded, i * .05f));
        }
    }

    @Test void appendingAtTheEndDoesNotMoveTheCurrentPose() {
        var motion = new MotionSequence("still", .01f, false);
        motion.addKeyframe(new Keyframe(0, Map.of("j", 5f)));
        float before = at(motion, .01f);
        motion.appendKeyframes(sequence(0, 5, .02f, 9, .04f, 20));
        assertEquals(before, at(motion, .01f));
    }

    @Test void settingAppliesOnlyAtRest() {
        var joints = joints();
        var player = new MotionPlayer();
        var motion = sequence(0, 0, 1, 10, 2, 20);
        player.setSegmentedMotion(true);
        player.loadSequence(motion);
        assertTrue(motion.isSegmented());
        player.setSegmentedMotion(false);
        assertFalse(motion.isSegmented());
        player.play();
        player.setSegmentedMotion(true);
        assertFalse(player.isSegmentedMotion());
        player.update(.5f, joints);
        player.pause();
        player.setSegmentedMotion(true);
        assertFalse(player.isSegmentedMotion() || motion.isSegmented());
        player.play();
        player.update(5, joints);
        player.setSegmentedMotion(true);
        assertTrue(player.isSegmentedMotion() && motion.isSegmented());
    }

    @Test void replayStepsStopAtEventsButNotAtEveryKeyframe() {
        var joints = joints();
        for (boolean segmented : new boolean[]{false, true}) {
            var player = new MotionPlayer();
            player.setSegmentedMotion(segmented);
            var motion = sequence(0, 0, 1, 10, 2, 20, 3, 30);
            motion.addEvent(new MotionEvent(2, "box", null, new Vector3f()));
            player.loadSequence(motion);
            player.play();
            if (segmented) player.update(0, joints);
            player.update(1.5f, joints);
            assertEquals(segmented ? 1 : 1.5f, player.getCurrentTime());
            player.update(1.5f, joints);
            assertEquals(2, player.getCurrentTime());
        }
    }

    private static MotionSequence checkedPath() {
        var motion = new MotionSequence("checked", .01f, false);
        motion.setPathChecked(true);
        for (int i = 0; i <= 40; i++) {
            double a = i * .05;
            motion.addKeyframe(new Keyframe(i * .06f, Map.of("a", (float) (40 * Math.sin(a)), "b", (float) (30 * Math.cos(2 * a + .7)))));
        }
        return motion;
    }

    @Test void checkedPathsStayOnTheirSegmentsAndKeepMoving() {
        var motion = checkedPath();
        var frames = motion.getKeyframes();
        for (int i = 0; i + 1 < frames.size(); i++) {
            float from = frames.get(i).getTimeSeconds(), to = frames.get(i + 1).getTimeSeconds();
            float a0 = frames.get(i).getJointAngle("a"), a1 = frames.get(i + 1).getJointAngle("a");
            float b0 = frames.get(i).getJointAngle("b"), b1 = frames.get(i + 1).getJointAngle("b");
            double length = Math.hypot(a1 - a0, b1 - b0), last = 0;
            for (int k = 0; k <= 20; k++) {
                float t = Math.min(to, from + (to - from) * k / 20);
                float a = at(motion, "a", t), b = at(motion, "b", t);
                double progress = ((a - a0) * (a1 - a0) + (b - b0) * (b1 - b0)) / length / length;
                assertEquals(0, ((a - a0) * (b1 - b0) - (b - b0) * (a1 - a0)) / length, 1e-3);
                assertTrue(progress >= last - 1e-4);
                assertTrue((progress - last) * 20 <= 1.5 + .01);
                last = progress;
            }
            if (i > 0) {
                double moved = Math.hypot(at(motion, "a", from + .003f) - a0, at(motion, "b", from + .003f) - b0);
                assertTrue(moved / .003 > .2 * length / (to - from), "stops at " + from);
            }
        }
    }

    @Test void checkedPathsRestAtEventsAndSurviveSaving(@TempDir Path directory) throws Exception {
        var motion = checkedPath();
        float rest = motion.getKeyframes().get(20).getTimeSeconds();
        motion.addRestTime(rest);
        assertEquals(at(motion, "a", rest), at(motion, "a", rest + .001f), .01);
        Path file = directory.resolve("checked.motion.json");
        MotionSequenceIO.save(motion, file);
        var loaded = MotionSequenceIO.load(file);
        assertTrue(loaded.isPathChecked());
        for (float t = 0; t <= 2.4f; t += .01f) assertEquals(at(motion, "a", t), at(loaded, "a", t));
    }

    @Test void frameStepsDoNotCutCheckedCorners() {
        var motion = new MotionSequence("corner", .01f, false);
        motion.setPathChecked(true);
        motion.addKeyframe(new Keyframe(0, Map.of("a", 0f, "b", 0f)));
        motion.addKeyframe(new Keyframe(.03f, Map.of("a", 5f, "b", 0f)));
        motion.addKeyframe(new Keyframe(.06f, Map.of("a", 5f, "b", 5f)));
        assertEquals(.03f, motion.limitStep(.02f, .05f));
        assertEquals(.05f, motion.limitStep(.03f, .05f));
        motion.setSegmented(true);
        assertEquals(.05f, motion.limitStep(.02f, .05f));
    }

    @Test void checkedSparseJointsStillInterpolate() {
        var motion = new MotionSequence("sparse", 4, false);
        motion.setPathChecked(true);
        motion.addKeyframe(new Keyframe(0, Map.of("a", 0f, "b", 0f)));
        motion.addKeyframe(new Keyframe(2, Map.of("a", 20f, "late", 5f)));
        motion.addKeyframe(new Keyframe(4, Map.of("b", 40f)));
        assertEquals(20, at(motion, "b", 2), 1e-4);
        assertNull(at(motion, "late", -1));
        assertEquals(20, at(motion, "a", 4));
        assertEquals(40, at(motion, "b", 4));
    }
}
