package rsim2.motion;

import org.joml.Vector3d;
import org.joml.Vector3f;
import org.junit.jupiter.api.Test;
import rsim2.collision.EnvironmentMotionGuard;
import rsim2.motion.PlanningException.Reason;
import rsim2.motion.TcpPathOptions.*;
import rsim2.motion.TopDownPickPlanner.TcpWaypoint;
import rsim2.scene.Joint;

import java.util.*;

import static org.junit.jupiter.api.Assertions.*;

class TopDownPickPlannerTest {
    private static final TcpPathOptions FREE = TcpPathOptions.DEFAULT.withUnrequestedDirection(UnrequestedDirection.FREE);
    private static final TcpPathOptions BEST_EFFORT = TcpPathOptions.DEFAULT.withUnrequestedDirection(UnrequestedDirection.BEST_EFFORT);
    private static final TcpPathOptions JOINT = TcpPathOptions.DEFAULT.withPathMode(PathMode.JOINT);
    private static final Vector3f DOWN = new Vector3f(0, -1, 0);

    static void assertSameMotion(MotionSequence expected, MotionSequence actual) {
        assertEquals(expected.getDurationSeconds(), actual.getDurationSeconds());
        assertEquals(expected.getKeyframes().size(), actual.getKeyframes().size());
        for (int i = 0; i < expected.getKeyframes().size(); i++) {
            assertEquals(expected.getKeyframes().get(i).getTimeSeconds(), actual.getKeyframes().get(i).getTimeSeconds());
            assertEquals(expected.getKeyframes().get(i).getJointAnglesDegrees(), actual.getKeyframes().get(i).getJointAnglesDegrees());
        }
    }

    private static TcpWaypoint to(double x, double y, double z) { return new TcpWaypoint(new Vector3f((float) x, (float) y, (float) z), null); }

    private static PlanningException refused(ArmFixture arm, TcpPathOptions options, TcpWaypoint... waypoints) {
        List<Object> before = arm.state();
        PlanningException failure = assertThrows(PlanningException.class, () -> arm.plan(options, waypoints));
        assertEquals(before, arm.state());
        return failure;
    }

    private static void replayIsCollisionFreeAndContinuous(ArmFixture arm, MotionSequence motion, double largestJump) {
        float[] initial = JointMotion.angles(arm.joints), previous = initial;
        for (Keyframe frame : motion.getKeyframes()) {
            float[] next = new float[initial.length];
            for (int i = 0; i < next.length; i++)
                next[i] = (float) Math.toRadians(frame.getJointAnglesDegrees().get(arm.joints.get(i).getId()));
            for (int i = 0; i < next.length; i++) assertEquals(previous[i], next[i], largestJump);
            assertNull(new EnvironmentMotionGuard().validateStep(arm.root, arm.joints, previous, next));
            previous = next;
        }
        for (int i = 0; i < initial.length; i++) arm.joints.get(i).setAngle(previous[i]);
    }

    @Test void pathsThatWorkedBeforeStayIdentical() {
        ArmFixture planar = ArmFixture.planar();
        TcpWaypoint[] bent = {to(1.2, 1.39, 0), new TcpWaypoint(new Vector3f(1.2f, 1.39f, 0), DOWN), to(1.2, 1.2, 0)};
        assertSameMotion(planar.baseline(bent), planar.plan(TcpPathOptions.DEFAULT, bent).sequence());
        assertSameMotion(planar.baseline(bent), planar.plan(BEST_EFFORT, bent).sequence());

        ArmFixture arm = ArmFixture.so101();
        arm.pose(0, .2, .3, .6, 0, 0);
        Joint jaw = arm.joints.get(5);
        Vector3f start = arm.tcp();
        TcpWaypoint[] jawPath = {new TcpWaypoint(new Vector3f(start).add(0, .04f, 0), null, Map.of(jaw, 1f)),
                new TcpWaypoint(null, null, Map.of(jaw, .2f))};
        MotionSequence expected = arm.baseline(jawPath);
        List<Object> before = arm.state();
        TcpPathResult result = arm.plan(TcpPathOptions.DEFAULT, jawPath);
        assertSameMotion(expected, result.sequence());
        assertEquals(before, arm.state());
        assertEquals(2, result.waypoints().size());
        assertTrue(result.waypoints().getFirst().positionError() <= .0015f);
        assertTrue(result.waypoints().getFirst().orientationErrorDegrees() <= 2);
        assertEquals(expected.getDurationSeconds(), result.waypoints().getLast().timeSeconds());
    }

    @Test void outOfReachPositionNamesTheWaypointAndTheNearestPoint() {
        ArmFixture arm = ArmFixture.planar();
        PlanningException failure = refused(arm, FREE, to(2, 1.5, 0), to(4, 1, 0));
        assertEquals(Reason.UNREACHABLE_POSITION, failure.reason());
        assertEquals(1, failure.waypointIndex());
        assertEquals(new Vector3f(4, 1, 0), failure.requestedPosition());
        assertEquals(1.7f, failure.positionError(), .01f);
        assertEquals(0, failure.closestPosition().distance(2.3f, 1, 0), .01f);
        assertTrue(failure.getMessage().contains("No reachable Cartesian waypoint with the requested tool orientation"));
        assertTrue(failure.getMessage().contains(failure.suggestion()));

        failure = refused(arm, FREE, to(100, 1, 0));
        assertEquals(Reason.UNREACHABLE_POSITION, failure.reason());
        assertTrue(failure.getMessage().contains("Cartesian segment is too long. Add intermediate waypoints."));
    }

    @Test void heldDirectionIsReportedWithADirectionThatWorks() {
        ArmFixture arm = ArmFixture.planar();
        TcpWaypoint sideways = new TcpWaypoint(new Vector3f(2.1f, 1.2f, 0), new Vector3f(0, 0, 1));
        PlanningException failure = refused(arm, TcpPathOptions.DEFAULT, sideways);
        assertEquals(Reason.UNREACHABLE_ORIENTATION, failure.reason());
        assertEquals(90, failure.orientationErrorDegrees(), .5f);
        assertTrue(failure.positionError() < .0015f);

        ArmFixture so101 = ArmFixture.so101();
        Vector3f aside = new Vector3f(so101.tcp().x * .8f, so101.tcp().y, -.12f);
        TcpWaypoint held = new TcpWaypoint(aside, null);
        failure = refused(so101, TcpPathOptions.DEFAULT, held);
        assertEquals(Reason.UNREACHABLE_ORIENTATION, failure.reason());
        assertNotNull(failure.suggestion(), failure.getMessage());
        PlannerRegressionTest.follow(so101, TcpPathOptions.DEFAULT, held, failure.suggestion());
        TcpPathResult result = so101.plan(BEST_EFFORT, new TcpWaypoint(aside, null));
        assertTrue(result.waypoints().getFirst().positionError() <= .0015f);
        assertTrue(result.waypoints().getFirst().orientationErrorDegrees() > 2);
        replayIsCollisionFreeAndContinuous(so101, result.sequence(), .51);
    }

    @Test void groundContactReportsAHeightThatWorks() {
        ArmFixture arm = ArmFixture.so101();
        arm.pose(0, .2, .3, .9, 0, 0);
        Vector3f goal = arm.tcp();
        goal.y = .001f;
        PlanningException failure = refused(arm, FREE, new TcpWaypoint(goal, DOWN));
        assertEquals(Reason.BLOCKED, failure.reason());
        assertEquals(List.of("ground"), failure.blockedBy());
        assertNotNull(failure.collidingPart());
        assertTrue(failure.getMessage().startsWith("Cartesian path blocked: "));
        assertTrue(failure.getMessage().contains("intersects the ground."));
        assertNotNull(failure.closestPosition(), failure.getMessage());
        assertTrue(failure.closestPosition().y > goal.y);
        Reachability there = new TopDownPickPlanner().checkReach(arm.root, arm.joints,
                new ReachRequest(arm.tool, arm.offset, arm.axis, failure.closestPosition(), DOWN));
        assertTrue(there.usable(), there.toString());
        Reachability below = new TopDownPickPlanner().checkReach(arm.root, arm.joints,
                new ReachRequest(arm.tool, arm.offset, arm.axis, goal, DOWN));
        assertTrue(below.reached());
        assertFalse(below.usable());
        assertEquals(List.of("ground"), below.blockedBy());
    }

    @Test void boxInTheWayIsNamed() {
        ArmFixture arm = ArmFixture.so101();
        arm.pose(-.6, .2, .2, .9, 0, 0);
        Vector3f across = arm.tcp();
        across.z = -across.z;
        arm.box("my box", across.x + .03f, .05f, 0, .1f, .05f, .01f);
        PlanningException failure = refused(arm, FREE, new TcpWaypoint(across, null));
        assertEquals(Reason.BLOCKED, failure.reason());
        assertEquals(List.of("my box"), failure.blockedBy());
        assertTrue(Set.of("gripper", "jaw", "wrist").contains(failure.collidingPart()));
        assertEquals(0, failure.waypointIndex());
        assertNotNull(failure.suggestion());
        PlannerRegressionTest.follow(arm, FREE, new TcpWaypoint(across, null), failure.suggestion());
    }

    @Test void invalidInputKeepsItsWording() {
        ArmFixture arm = ArmFixture.so101();
        Joint pan = arm.joints.getFirst(), jaw = arm.joints.getLast();
        PlanningException failure = refused(arm, FREE, new TcpWaypoint(null, null, Map.of(jaw, .5f)), new TcpWaypoint(null, null, Map.of(pan, 0f)));
        assertEquals(Reason.INVALID, failure.reason());
        assertEquals(1, failure.waypointIndex());
        assertTrue(failure.getMessage().contains("moves the TCP"));
        assertTrue(refused(arm, FREE, new TcpWaypoint(null, null, Map.of(jaw, 9f))).getMessage().contains("Target outside the limits"));
        assertEquals(Reason.INVALID, assertThrows(PlanningException.class, () -> new TcpWaypoint(null, null)).reason());
        assertEquals(Reason.INVALID, refused(arm, FREE, to(Float.NaN, 0, 0)).reason());
        assertThrows(PlanningException.class, () -> TcpPathOptions.DEFAULT.withDirectionTolerance(0));
    }

    @Test void exhaustedBudgetIsATimeoutThatSaysHowFarPlanningGot() {
        ArmFixture arm = ArmFixture.planar();
        List<TcpWaypoint> many = new ArrayList<>();
        for (int i = 0; i < 400; i++) many.add(to(i % 2 == 0 ? 1.2 : 2, 1.5, 0));
        PlanningException failure = refused(arm, FREE.withTimeBudgetMillis(15), many.toArray(TcpWaypoint[]::new));
        assertEquals(Reason.TIMEOUT, failure.reason());
        assertTrue(failure.getMessage().contains("timed out"));
        assertNotNull(failure.waypointIndex());
        assertNotNull(failure.suggestion());
    }

    @Test void planningInACrowdedSceneStaysWithinTheTimeBudget() {
        ArmFixture arm = ArmFixture.so101();
        for (int i = 0; i < 600; i++) arm.box("box" + i, 1 + i % 30, .1f, i / 30, .03f, .03f, .03f);
        List<Object> before = arm.state();
        for (TcpPathOptions options : List.of(TcpPathOptions.DEFAULT, BEST_EFFORT, JOINT.withUnrequestedDirection(UnrequestedDirection.FREE))) {
            long start = System.nanoTime();
            try {
                TcpWaypoint[] path = new TcpWaypoint[32];
                for (int i = 0; i < path.length; i++) path[i] = to(i % 2 == 0 ? .25 : .3, i % 2 == 0 ? .2 : .001, i % 2 == 0 ? .1 : -.1);
                arm.plan(options, path);
            } catch (PlanningException expected) { }
            double millis = (System.nanoTime() - start) / 1e6;
            assertTrue(millis < 2500, "took " + millis);
            assertEquals(before, arm.state());
        }
    }

    @Test void otherSeedsReachAPoseTheCurrentPoseCannotConvergeTo() {
        Random random = new Random(3);
        int rescued = 0;
        for (int i = 0; i < 200 && rescued == 0; i++) {
            ArmFixture arm = ArmFixture.so101();
            for (Joint joint : arm.joints.subList(0, 5))
                joint.setAngle(joint.getMinLimit() + (joint.getMaxLimit() - joint.getMinLimit()) * random.nextFloat());
            Vector3f goal = arm.tcp(), direction = arm.facing();
            if (new EnvironmentMotionGuard().collisionAtPose(arm.root, arm.joints) != null || goal.y < .12f) continue;
            arm.pose(0, 0, 0, 0, 0, 0);
            List<Joint> chain = new ArrayList<>(arm.joints.subList(0, 5)).reversed();
            var single = new ArmKinematics(chain, arm.tool, arm.offset, arm.axis)
                    .solve(new double[5], new Vector3d(goal), new Vector3d(direction), 2);
            if (single.reached(2)) continue;
            TcpWaypoint waypoint = new TcpWaypoint(goal, direction);
            assertThrows(IllegalArgumentException.class, () -> arm.baseline(waypoint));
            TcpPathResult result;
            try { result = arm.plan(JOINT, waypoint); } catch (PlanningException blocked) { continue; }
            rescued++;
            replayIsCollisionFreeAndContinuous(arm, result.sequence(), .101);
            assertTrue(arm.tcp().distance(goal) <= .0016f);
            assertTrue(Math.toDegrees(arm.facing().angle(direction)) <= 2.01);
        }
        assertEquals(1, rescued);
    }

    @Test void toleranceDecidesWhetherAnOffDirectionIsAccepted() {
        ArmFixture arm = ArmFixture.planar();
        double tilt = Math.toRadians(8);
        TcpWaypoint tilted = new TcpWaypoint(new Vector3f(2, 1.4f, 0), new Vector3f((float) Math.cos(tilt), 0, (float) Math.sin(tilt)));
        PlanningException failure = refused(arm, TcpPathOptions.DEFAULT, tilted);
        assertEquals(Reason.UNREACHABLE_ORIENTATION, failure.reason());
        assertEquals(8, failure.orientationErrorDegrees(), .1f);
        assertThrows(PlanningException.class, () -> arm.plan(TcpPathOptions.DEFAULT.withDirectionTolerance(7), tilted));
        var result = arm.plan(TcpPathOptions.DEFAULT.withDirectionTolerance(9), tilted).waypoints().getFirst();
        assertEquals(8, result.orientationErrorDegrees(), .2f);
    }

    @Test void linearPathsNeverJumpAndStayOnTheLine() {
        Random random = new Random(11);
        int planned = 0;
        for (int i = 0; i < 60; i++) {
            ArmFixture arm = ArmFixture.so101();
            Vector3f from = arm.tcp();
            Vector3f goal = new Vector3f(.12f + .25f * random.nextFloat(), .05f + .3f * random.nextFloat(), .4f * random.nextFloat() - .2f);
            TcpPathResult result;
            try { result = arm.plan(BEST_EFFORT, new TcpWaypoint(goal, null)); } catch (PlanningException e) { continue; }
            planned++;
            Vector3f line = new Vector3f(goal).sub(from).normalize();
            for (Keyframe frame : result.sequence().getKeyframes()) {
                for (Joint joint : arm.joints) joint.setAngle((float) Math.toRadians(frame.getJointAnglesDegrees().get(joint.getId())));
                assertTrue(arm.tcp().sub(from).cross(line).length() < .002f);
            }
            arm.pose(0, 0, 0, 0, 0, 0);
            replayIsCollisionFreeAndContinuous(arm, result.sequence(), .501);
        }
        assertTrue(planned > 30, "planned " + planned);
    }

    @Test void waypointsCanMixJointAndLinearMotion() {
        ArmFixture arm = ArmFixture.so101();
        TcpWaypoint over = new TcpWaypoint(new Vector3f(.2f, .08f, .06f), DOWN, Map.of(arm.joints.getLast(), 1f), PathMode.JOINT);
        TcpWaypoint down = new TcpWaypoint(new Vector3f(.2f, .03f, .06f), DOWN);
        TcpPathResult result = arm.plan(TcpPathOptions.DEFAULT, over, down);
        assertEquals(PathMode.JOINT, result.waypoints().get(0).pathMode());
        assertEquals(PathMode.LINEAR, result.waypoints().get(1).pathMode());
        for (var waypoint : result.waypoints()) assertTrue(waypoint.orientationErrorDegrees() <= 2 && waypoint.positionError() <= .0015f);
        replayIsCollisionFreeAndContinuous(arm, result.sequence(), .501);
        assertEquals(1, arm.joints.getLast().getCurrentAngleRadians(), 1e-4f);
    }

    @Test void reachQueryReportsWithoutTouchingTheScene() {
        ArmFixture arm = ArmFixture.so101();
        arm.pose(.3, .1, -.2, .4, .2, .1);
        arm.box("block", .25f, .1f, -.1f, .03f, .03f, .03f);
        List<Object> before = arm.state();
        Vector3f far = new Vector3f(2, .2f, 0);
        Reachability miss = new TopDownPickPlanner().checkReach(arm.root, arm.joints, new ReachRequest(arm.tool, arm.offset, arm.axis, far, null));
        assertFalse(miss.reached());
        assertEquals(miss.tcpPosition().distance(far), miss.positionError(), .001f);
        assertNull(miss.orientationErrorDegrees());
        Reachability hit = new TopDownPickPlanner().checkReach(arm.root, arm.joints,
                new ReachRequest(arm.tool, arm.offset, arm.axis, new Vector3f(.2f, .08f, .06f), DOWN));
        assertTrue(hit.usable(), hit.toString());
        assertEquals(before, arm.state());
        for (Joint joint : arm.joints) joint.setAngle(hit.jointAnglesRadians().get(joint.getId()));
        assertTrue(arm.tcp().distance(.2f, .08f, .06f) <= .0015f);
    }
}
