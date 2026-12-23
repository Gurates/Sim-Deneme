package rsim2.motion;

import org.joml.Vector3f;
import org.junit.jupiter.api.Test;
import rsim2.collision.EnvironmentMotionGuard;
import rsim2.motion.TcpPathOptions.*;
import rsim2.motion.TopDownPickPlanner.TcpWaypoint;

import java.util.*;

import static org.junit.jupiter.api.Assertions.*;

class PlannerBenchmarkTest {
    @Test void newPlannerSucceedsWhereverTheOldOneDidAndMoreOften() {
        TcpPathOptions bestEffort = TcpPathOptions.DEFAULT.withUnrequestedDirection(UnrequestedDirection.BEST_EFFORT);
        TcpPathOptions joint = bestEffort.withPathMode(PathMode.JOINT);
        for (boolean directed : new boolean[]{false, true}) {
            Random random = new Random(5);
            int old = 0, strict = 0, relaxed = 0, jointed = 0, suggested = 0, total = 0;
            double slowest = 0;
            Map<Object, Integer> reasons = new TreeMap<>();
            while (total < 60) {
                ArmFixture arm = ArmFixture.so101();
                for (var j : arm.joints.subList(0, 5))
                    j.setAngle(j.getMinLimit() + (j.getMaxLimit() - j.getMinLimit()) * random.nextFloat());
                Vector3f goal = arm.tcp(), direction = arm.facing();
                if (goal.y < .05f || new EnvironmentMotionGuard().validateStep(arm.root, arm.joints, nudged(arm),
                        JointMotion.angles(arm.joints)) != null) continue;
                total++;
                arm.pose(0, 0, 0, 0, 0, 0);
                TcpWaypoint waypoint = new TcpWaypoint(goal, directed ? direction : null);
                MotionSequence before = null;
                try { before = arm.baseline(waypoint); old++; } catch (IllegalArgumentException ignored) { }
                TcpPathResult[] results = new TcpPathResult[3];
                int k = 0;
                boolean jointPathSuggested = false;
                for (TcpPathOptions options : List.of(TcpPathOptions.DEFAULT, bestEffort, joint)) {
                    long start = System.nanoTime();
                    try { results[k] = arm.plan(options, waypoint); } catch (PlanningException e) {
                        reasons.merge(k + " " + e.reason(), 1, Integer::sum);
                        if (k == 0) jointPathSuggested = "Use a joint path for this waypoint (path_mode joint).".equals(e.suggestion());
                    }
                    slowest = Math.max(slowest, (System.nanoTime() - start) / 1e6);
                    k++;
                }
                if (jointPathSuggested) {
                    suggested++;
                    assertNotNull(arm.plan(TcpPathOptions.DEFAULT.withPathMode(PathMode.JOINT), waypoint));
                }
                if (results[0] != null) strict++;
                if (results[1] != null) relaxed++;
                if (results[2] != null) jointed++;
                if (before != null && !PlannerRegressionTest.jumps(before)) {
                    TopDownPickPlannerTest.assertSameMotion(before, results[0].sequence());
                    TopDownPickPlannerTest.assertSameMotion(before, results[1].sequence());
                }
            }
            System.out.printf("directed=%s of %d: old %d, default %d, best effort %d, joint %d, slowest %.0f ms, joint path suggested %d, %s%n",
                    directed, total, old, strict, relaxed, jointed, slowest, suggested, reasons);
            assertTrue(strict >= old && relaxed > old && jointed > old);
            assertTrue(slowest < 2500);
        }
    }

    private static float[] nudged(ArmFixture arm) {
        float[] angles = JointMotion.angles(arm.joints);
        angles[1] += .001f;
        return angles;
    }
}
