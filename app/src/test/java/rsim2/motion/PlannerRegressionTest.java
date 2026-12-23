package rsim2.motion;

import org.joml.Vector3f;
import org.junit.jupiter.api.Test;
import rsim2.collision.EnvironmentMotionGuard;
import rsim2.motion.PlanningException.Reason;
import rsim2.motion.TcpPathOptions.*;
import rsim2.motion.TopDownPickPlanner.TcpWaypoint;
import rsim2.scene.*;

import java.util.*;
import java.util.regex.*;

import static org.junit.jupiter.api.Assertions.*;

class PlannerRegressionTest {
    private static final TcpPathOptions BEST_EFFORT = TcpPathOptions.DEFAULT.withUnrequestedDirection(UnrequestedDirection.BEST_EFFORT);
    private static final TcpPathOptions FREE = TcpPathOptions.DEFAULT.withUnrequestedDirection(UnrequestedDirection.FREE);
    private static final Pattern POINT = Pattern.compile("\\(([-0-9.]+), ([-0-9.]+), ([-0-9.]+)\\)");

    private static ArmFixture scaled(float scale) {
        ArmFixture arm = ArmFixture.so101();
        arm.root.getChildren().getFirst().getLocalScale().set(scale);
        return arm;
    }

    static boolean jumps(MotionSequence motion) {
        Map<String, Float> previous = null;
        for (Keyframe frame : motion.getKeyframes()) {
            if (previous != null) for (var entry : frame.getJointAnglesDegrees().entrySet())
                if (Math.abs(entry.getValue() - previous.get(entry.getKey())) > 28.7f) return true;
            previous = frame.getJointAnglesDegrees();
        }
        return false;
    }

    private static Vector3f point(String text) {
        Matcher match = POINT.matcher(text);
        assertTrue(match.find(), text);
        return new Vector3f(Float.parseFloat(match.group(1)), Float.parseFloat(match.group(2)), Float.parseFloat(match.group(3)));
    }

    static void follow(ArmFixture arm, TcpPathOptions options, TcpWaypoint waypoint, String advice) {
        Vector3f position = waypoint.position(), direction = waypoint.direction();
        PathMode mode = advice.contains("path_mode joint") ? PathMode.JOINT : null;
        if (advice.contains("without a direction")) direction = null;
        if (advice.contains("unrequested_direction best_effort")) options = options.withUnrequestedDirection(UnrequestedDirection.BEST_EFFORT);
        Matcher tolerance = Pattern.compile("at least (\\d+) degrees").matcher(advice);
        if (tolerance.find()) options = options.withDirectionTolerance(Integer.parseInt(tolerance.group(1)));
        if (advice.startsWith("Move the waypoint to")) position = point(advice);
        if (advice.startsWith("Request direction")) direction = point(advice);
        Matcher height = Pattern.compile("Raise the waypoint to y=(-?\\d+\\.\\d+)").matcher(advice);
        if (height.find()) position = new Vector3f(position.x, Float.parseFloat(height.group(1)), position.z);
        List<TcpWaypoint> path = new ArrayList<>();
        int via = advice.toLowerCase(Locale.ROOT).indexOf("add an intermediate waypoint at");
        if (via >= 0) path.add(new TcpWaypoint(point(advice.substring(via)), null, Map.of(), PathMode.JOINT));
        path.add(new TcpWaypoint(position, direction, waypoint.jointTargets(), mode));
        arm.plan(options, path.toArray(TcpWaypoint[]::new));
    }

    private static TcpWaypoint[] split(ArmFixture arm, Vector3f goal, int parts) {
        Vector3f from = arm.tcp();
        TcpWaypoint[] path = new TcpWaypoint[parts];
        for (int i = 0; i < parts; i++) path[i] = new TcpWaypoint(new Vector3f(from).lerp(goal, (i + 1f) / parts), null);
        return path;
    }

    @Test void splittingALineCannotHideHowFarTheDirectionDrifts() {
        ArmFixture arm = ArmFixture.so101();
        arm.pose(-.9, .2, .2, .3, 0, 0);
        Vector3f initial = arm.facing(), goal = arm.tcp();
        goal.z = -goal.z;
        assertThrows(PlanningException.class, () -> arm.plan(TcpPathOptions.DEFAULT, split(arm, goal, 1)));
        for (TcpPathOptions options : List.of(TcpPathOptions.DEFAULT, TcpPathOptions.DEFAULT.withDirectionTolerance(10), BEST_EFFORT)) {
            TcpWaypoint[] path = split(arm, goal, 20);
            MotionSequence old = null;
            try { old = arm.baseline(path); } catch (IllegalArgumentException ignored) { }
            try {
                var last = arm.plan(options, path).waypoints().getLast();
                assertEquals(Math.toDegrees(last.achievedDirection().angle(initial)), last.orientationErrorDegrees(), .05);
                assertTrue(old != null || options == BEST_EFFORT || last.orientationErrorDegrees() <= options.directionToleranceDegrees());
            } catch (PlanningException refused) {
                assertNull(old);
                assertNotSame(BEST_EFFORT, options);
            }
        }
    }

    @Test void oldDriftingPathsStillWorkAndReportTheTrueError() {
        ArmFixture arm = ArmFixture.so101();
        arm.pose(-.3, .2, .2, .3, 0, 0);
        Vector3f initial = arm.facing();
        int worked = 0;
        for (int parts = 20; parts <= 60; parts += 10) {
            Vector3f goal = arm.tcp();
            goal.z -= .06f;
            TcpWaypoint[] path = split(arm, goal, parts);
            MotionSequence old;
            try { old = arm.baseline(path); } catch (IllegalArgumentException refused) { continue; }
            worked++;
            TcpPathResult result = arm.plan(TcpPathOptions.DEFAULT, path);
            if (!jumps(old)) TopDownPickPlannerTest.assertSameMotion(old, result.sequence());
            var last = result.waypoints().getLast();
            assertEquals(Math.toDegrees(last.achievedDirection().angle(initial)), last.orientationErrorDegrees(), .05);
        }
        assertTrue(worked > 0);
    }

    @Test void linearPathsPreferAPlanWithoutJointJumps() {
        Random random = new Random(21);
        int jumping = 0, avoided = 0;
        for (int i = 0; i < 400; i++) {
            ArmFixture arm = ArmFixture.so101();
            randomPose(arm, random);
            Vector3f goal = arm.tcp();
            randomPose(arm, random);
            if (goal.y < .08f || arm.tcp().y < .08f) continue;
            arm.axis = null;
            MotionSequence old;
            try { old = arm.baseline(new TcpWaypoint(goal, null)); } catch (IllegalArgumentException e) { continue; }
            TcpPathResult result = arm.plan(FREE, new TcpWaypoint(goal, null));
            assertEquals(jumps(result.sequence()), result.hasJointJump());
            if (!jumps(old)) { TopDownPickPlannerTest.assertSameMotion(old, result.sequence()); continue; }
            jumping++;
            if (!result.hasJointJump()) avoided++;
        }
        System.out.printf("jumping old paths %d, replaced by jump-free %d%n", jumping, avoided);
        assertTrue(jumping > 5 && avoided > 0);
    }

    private static void randomPose(ArmFixture arm, Random random) {
        for (Joint joint : arm.joints.subList(0, 5))
            joint.setAngle(joint.getMinLimit() + (joint.getMaxLimit() - joint.getMinLimit()) * random.nextFloat());
    }

    @Test void followingASuggestionWorks() {
        Map<String, Integer> kinds = new TreeMap<>();
        int failures = 0, suggested = 0, followed = 0;
        double slowest = 0;
        StringBuilder broken = new StringBuilder();
        for (float scale : new float[]{1, 10}) {
            Random random = new Random(77);
            for (int i = 0; i < 400; i++) {
                ArmFixture arm = scaled(scale);
                for (int b = random.nextInt(5); b > 0; b--) arm.box("box" + b, (.12f + .25f * random.nextFloat()) * scale,
                        (.05f * random.nextFloat() + .02f) * scale, (.5f * random.nextFloat() - .25f) * scale, .02f * scale, .04f * scale, .02f * scale);
                randomPose(arm, random);
                Vector3f goal = arm.tcp(), facing = arm.facing();
                if (random.nextInt(3) == 0) goal.set(.6f * random.nextFloat() - .1f, .4f * random.nextFloat(), .8f * random.nextFloat() - .4f).mul(scale);
                int kind = random.nextInt(3);
                Vector3f direction = kind == 0 ? null : kind == 1 ? facing : new Vector3f(0, -1, 0);
                randomPose(arm, random);
                TcpPathOptions options = TcpPathOptions.DEFAULT.withUnrequestedDirection(UnrequestedDirection.values()[random.nextInt(3)])
                        .withPathMode(random.nextInt(3) == 0 ? PathMode.JOINT : PathMode.LINEAR);
                if (goal.y < 0 || arm.tcp().y < .03f * scale || new EnvironmentMotionGuard().collisionAtPose(arm.root, arm.joints) != null) continue;
                TcpWaypoint waypoint = new TcpWaypoint(goal, direction);
                List<Object> before = arm.state();
                long start = System.nanoTime();
                try { arm.plan(options, waypoint); continue; } catch (PlanningException failure) {
                    slowest = Math.max(slowest, (System.nanoTime() - start) / 1e6);
                    assertEquals(before, arm.state());
                    failures++;
                    String advice = failure.suggestion();
                    if (advice == null) { kinds.merge("none after " + failure.reason(), 1, Integer::sum); continue; }
                    suggested++;
                    kinds.merge(advice.replaceAll("[-0-9.(),]+", "#"), 1, Integer::sum);
                    try { follow(arm, options, waypoint, advice); followed++; } catch (PlanningException again) {
                        broken.append(options).append(' ').append(failure.getMessage()).append("\n => ").append(again.getMessage()).append('\n');
                    }
                }
            }
        }
        System.out.printf("failures %d, suggestions %d, followed successfully %d, slowest failure %.0f ms%n%s%n", failures, suggested, followed, slowest, broken);
        kinds.forEach((kind, count) -> System.out.println("kind " + count + " " + kind));
        assertTrue(suggested > 200 && suggested > .8 * failures);
        assertTrue(followed >= .98 * suggested, broken.toString());
        assertTrue(slowest < 2500);
    }

    @Test void pickNeverSuggestsArgumentsItDoesNotAccept() {
        Random random = new Random(9);
        int failures = 0;
        for (int i = 0; i < 60; i++) {
            ArmFixture arm = ArmFixture.so101();
            arm.pose(0, -.3, .3, 1.3, 0, 0);
            arm.box("target", .5f * random.nextFloat(), .02f, .5f * random.nextFloat() - .25f, .01f, .02f, .01f);
            List<Object> before = arm.state();
            try {
                new TopDownPickPlanner().plan(arm.root, arm.joints, "target", arm.tool.getId(), arm.offset, arm.axis, .05f, .05f);
            } catch (PlanningException failure) {
                failures++;
                assertNull(failure.waypointIndex());
                assertFalse(failure.getMessage().matches("(?s).*(tolerance|path_mode|joint path).*"), failure.getMessage());
            }
            assertEquals(before, arm.state());
        }
        assertTrue(failures > 10);
    }

    @Test void reachIncludesTheScaleOfTheWholeRobot() {
        for (float scale : new float[]{1, 10, 1000}) {
            ArmFixture arm = scaled(scale);
            List<Joint> chain = new ArrayList<>(arm.joints.subList(0, 5)).reversed();
            assertEquals(reach(ArmFixture.so101()) * scale, new ArmKinematics(chain, arm.tool, arm.offset, arm.axis).reach(), .001 * scale);
        }
    }

    private static double reach(ArmFixture arm) {
        return new ArmKinematics(new ArrayList<>(arm.joints.subList(0, 5)).reversed(), arm.tool, arm.offset, arm.axis).reach();
    }

    @Test void jointModeFallsBackToOtherDirectionsWhenTheClosestOneCollides() {
        Random random = new Random(13);
        int compared = 0;
        for (int i = 0; i < 150; i++) {
            ArmFixture arm = ArmFixture.so101();
            randomPose(arm, random);
            Vector3f goal = arm.tcp();
            arm.pose(0, -.8, .2, .9, 0, 0);
            arm.box("block", goal.x * .8f, .05f, goal.z * .8f, .02f, .05f, .02f);
            if (goal.y < .02f) continue;
            TcpWaypoint waypoint = new TcpWaypoint(goal, null);
            try { arm.plan(FREE.withPathMode(PathMode.JOINT), waypoint); } catch (PlanningException blocked) { continue; }
            compared++;
            assertDoesNotThrow(() -> arm.plan(BEST_EFFORT.withPathMode(PathMode.JOINT), waypoint));
        }
        assertTrue(compared > 30);
    }

    @Test void millimetreScenesPlanLongLinesAndNameTheStepLimitOtherwise() {
        ArmFixture arm = scaled(1000);
        arm.pose(0, .2, .3, .6, 0, 0);
        Vector3f goal = arm.tcp().add(0, 15, 0);
        var reached = arm.plan(BEST_EFFORT, new TcpWaypoint(goal, null)).waypoints().getFirst();
        assertTrue(reached.positionError() <= .0015f);

        Joint jaw = arm.joints.getLast();
        jaw.setLimits(-100, 100, 2);
        PlanningException failure = assertThrows(PlanningException.class,
                () -> arm.plan(BEST_EFFORT, new TcpWaypoint(null, null, Map.of(jaw, 50f))));
        assertEquals(Reason.INVALID, failure.reason());
        assertTrue(failure.getMessage().contains("Cartesian segment is too long"));
        assertTrue(failure.getMessage().contains("planning steps"));
    }

    @Test void reachablePointsAreNotCalledOutOfReach() {
        Random random = new Random(31);
        for (int i = 0; i < 300; i++) {
            ArmFixture arm = ArmFixture.so101();
            randomPose(arm, random);
            Vector3f goal = arm.tcp();
            arm.pose(0, 0, 0, 0, 0, 0);
            Vector3f direction = new Vector3f(random.nextFloat() - .5f, random.nextFloat() - .5f, random.nextFloat() - .5f).normalize();
            try { arm.plan(TcpPathOptions.DEFAULT, new TcpWaypoint(goal, direction)); } catch (PlanningException failure) {
                assertFalse(failure.getMessage().contains("is out of reach; the nearest"), failure.getMessage());
            }
        }
    }

    @Test void suggestedToleranceNeverExceedsTheAllowedMaximum() {
        ArmFixture arm = ArmFixture.planar();
        arm.joints.forEach(joint -> joint.setLimits(-.05f, .05f, 2));
        TcpWaypoint backwards = new TcpWaypoint(new Vector3f(2.3f, 1, 0), new Vector3f(-1, 0, 0));
        PlanningException failure = assertThrows(PlanningException.class, () -> arm.plan(TcpPathOptions.DEFAULT, backwards));
        assertEquals(180, failure.orientationErrorDegrees(), 5);
        assertNotNull(failure.suggestion(), failure.getMessage());
        follow(arm, TcpPathOptions.DEFAULT, backwards, failure.suggestion());
        assertNotNull(arm.plan(TcpPathOptions.DEFAULT.withDirectionTolerance(180).withPathMode(PathMode.JOINT), backwards));
    }

    @Test void thousandsOfObjectsStayWithinTheRequestTimeout() {
        ArmFixture arm = scaled(10);
        for (int i = 0; i < 3000; i++) arm.box("b" + i, 1.5f + i % 30 * .3f, .1f, i / 30 * .3f - 3, .05f, .05f, .05f);
        TcpWaypoint[] path = new TcpWaypoint[32];
        for (int i = 0; i < path.length; i++) path[i] = new TcpWaypoint(new Vector3f(i % 2 == 0 ? 2.5f : 3, i % 2 == 0 ? 2 : .05f, i % 2 == 0 ? 1 : -1), null);
        double slowest = 0;
        for (TcpPathOptions policy : List.of(TcpPathOptions.DEFAULT, BEST_EFFORT, FREE)) for (PathMode mode : PathMode.values())
            for (TcpWaypoint[] request : List.of(path, new TcpWaypoint[]{path[1]})) {
                long start = System.nanoTime();
                try { arm.plan(policy.withPathMode(mode), request); } catch (PlanningException expected) { }
                double millis = (System.nanoTime() - start) / 1e6;
                if (millis > 2300) System.out.printf("objects: %s %d waypoints %.0f ms%n", policy.withPathMode(mode), request.length, millis);
                slowest = Math.max(slowest, millis);
            }
        System.out.printf("3000 objects: slowest %.0f ms%n", slowest);
        assertTrue(slowest < 2500, "took " + slowest);
    }
}
