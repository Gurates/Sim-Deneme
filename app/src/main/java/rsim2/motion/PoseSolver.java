package rsim2.motion;

import org.joml.Matrix4d;
import org.joml.Matrix4f;
import org.joml.Vector3d;
import org.joml.Vector3f;
import rsim2.scene.Joint;
import rsim2.scene.SceneNode;

import java.util.*;

/** Solves a tool point and any number of tool directions, so the roll around the approach axis is controlled too. */
final class PoseSolver {
    record Aim(Vector3f toolDirection, Vector3f world, double weight) {}
    record Solution(double[] angles, double positionError, double[] degrees) {
        double worstDegrees() { return Arrays.stream(degrees).max().orElse(0); }
    }

    final List<Joint> chain = new ArrayList<>();
    final double reach;
    private final int size;
    private final double[] min, max;
    private final Vector3d[] pivots, axes, worldPivots, worldAxes;
    private final Matrix4d toolZero;

    PoseSolver(List<Joint> joints, SceneNode tool) {
        for (SceneNode node = tool; node != null; node = node.getParent())
            for (Joint joint : joints) if (joint.getChildNode() == node && joint.getMotor() != null) chain.addFirst(joint);
        if (chain.isEmpty()) throw PlanningException.invalid("Tool has no movable joints.");
        size = chain.size();
        min = new double[size];
        max = new double[size];
        pivots = new Vector3d[size];
        axes = new Vector3d[size];
        worldPivots = new Vector3d[size];
        worldAxes = new Vector3d[size];
        double[] saved = current();
        try {
            for (Joint joint : chain) joint.setAngle(0);
            double length = 0;
            for (int i = 0; i < size; i++) {
                Joint joint = chain.get(i);
                min[i] = joint.getMinLimit();
                max[i] = joint.getMaxLimit();
                Matrix4f world = joint.getChildNode().getWorldTransform();
                pivots[i] = new Vector3d(world.getTranslation(new Vector3f()));
                axes[i] = new Vector3d(world.transformDirection(new Vector3f(joint.getAxis()))).normalize();
                if (i > 0) length += pivots[i].distance(pivots[i - 1]);
            }
            toolZero = new Matrix4d(GripperModel.rigid(tool.getWorldTransform()));
            reach = Math.max(length, 1e-4);
        } finally {
            apply(saved);
        }
    }

    double[] current() {
        double[] angles = new double[chain.size()];
        for (int i = 0; i < angles.length; i++) angles[i] = chain.get(i).getCurrentAngleRadians();
        return angles;
    }

    void apply(double[] angles) {
        for (int i = 0; i < angles.length; i++) chain.get(i).setAngle((float) angles[i]);
    }

    Vector3d base() { return new Vector3d(pivots[0]); }
    Vector3d baseAxis() { return new Vector3d(axes[0]); }

    double margin(double[] angles) {
        double least = 1;
        for (int i = 0; i < size; i++) {
            double range = max[i] - min[i];
            if (range > 1e-6) least = Math.min(least, Math.min(angles[i] - min[i], max[i] - angles[i]) / Math.min(range, Math.PI));
        }
        return least;
    }

    Matrix4f toolPose(double[] angles) {
        Matrix4d result = new Matrix4d();
        for (int i = 0; i < size; i++) result.translate(pivots[i]).rotate(angles[i], axes[i]).translate(-pivots[i].x, -pivots[i].y, -pivots[i].z);
        return new Matrix4f(result.mul(toolZero));
    }

    double[] seed(Random random, Vector3f target, Vector3f point) {
        double[] seed = new double[size];
        for (int i = 0; i < size; i++) {
            double low = Math.max(min[i], -Math.PI), high = Math.min(max[i], Math.PI);
            seed[i] = low + (high - low) * random.nextDouble();
        }
        if (Math.abs(axes[0].y) > .95) {
            seed[0] = 0;
            Vector3f at = toolPose(seed).transformPosition(new Vector3f(point));
            double turn = Math.atan2(-(target.z - pivots[0].z), target.x - pivots[0].x) - Math.atan2(-(at.z - pivots[0].z), at.x - pivots[0].x);
            turn = Math.atan2(Math.sin(turn), Math.cos(turn)) * Math.signum(axes[0].y);
            seed[0] = Math.clamp(turn, min[0], max[0]);
        }
        return seed;
    }

    Solution solve(double[] seed, Vector3f toolPoint, Vector3f target, List<Aim> aims) {
        double[] angles = seed.clone();
        for (int i = 0; i < size; i++) angles[i] = Math.clamp(angles[i], min[i], max[i]);
        for (double weight : new double[]{.5, .05, .005}) angles = minimise(angles, toolPoint, target, aims, weight * reach);
        Matrix4f pose = toolPose(angles);
        double[] degrees = new double[aims.size()];
        for (int i = 0; i < degrees.length; i++)
            degrees[i] = Math.toDegrees(new Vector3d(pose.transformDirection(new Vector3f(aims.get(i).toolDirection))).angle(new Vector3d(aims.get(i).world)));
        return new Solution(angles, pose.transformPosition(new Vector3f(toolPoint)).distance(target), degrees);
    }

    private double evaluate(double[] angles, Vector3d point0, Vector3d target, Vector3d[] tool0, List<Aim> aims, double weight,
                            double[][] jacobian, double[] errors) {
        Matrix4d frame = new Matrix4d();
        for (int i = 0; i < size; i++) {
            worldPivots[i] = frame.transformPosition(new Vector3d(pivots[i]));
            worldAxes[i] = frame.transformDirection(new Vector3d(axes[i]));
            frame.translate(pivots[i]).rotate(angles[i], axes[i]).translate(-pivots[i].x, -pivots[i].y, -pivots[i].z);
        }
        Vector3d position = frame.transformPosition(new Vector3d(point0));
        put(errors, 0, target.x - position.x, target.y - position.y, target.z - position.z);
        for (int i = 0; i < size && jacobian != null; i++) {
            Vector3d column = new Vector3d(worldAxes[i]).cross(new Vector3d(position).sub(worldPivots[i]));
            jacobian[0][i] = column.x; jacobian[1][i] = column.y; jacobian[2][i] = column.z;
        }
        for (int k = 0; k < tool0.length; k++) {
            Aim aim = aims.get(k);
            double w = weight * aim.weight;
            Vector3d direction = frame.transformDirection(new Vector3d(tool0[k]));
            put(errors, 3 + 3 * k, w * (aim.world.x - direction.x), w * (aim.world.y - direction.y), w * (aim.world.z - direction.z));
            for (int i = 0; i < size && jacobian != null; i++) {
                Vector3d column = new Vector3d(worldAxes[i]).cross(direction).mul(w);
                jacobian[3 + 3 * k][i] = column.x; jacobian[4 + 3 * k][i] = column.y; jacobian[5 + 3 * k][i] = column.z;
            }
        }
        double cost = 0;
        for (double error : errors) cost += error * error;
        return cost;
    }

    private static void put(double[] out, int at, double x, double y, double z) { out[at] = x; out[at + 1] = y; out[at + 2] = z; }

    private double[] minimise(double[] angles, Vector3f toolPoint, Vector3f goal, List<Aim> aims, double weight) {
        Vector3d point0 = toolZero.transformPosition(new Vector3d(toolPoint)), target = new Vector3d(goal);
        Vector3d[] tool0 = new Vector3d[aims.size()];
        for (int i = 0; i < tool0.length; i++) tool0[i] = toolZero.transformDirection(new Vector3d(aims.get(i).toolDirection));
        int rows = 3 + 3 * tool0.length;
        double[][] jacobian = new double[rows][size];
        double[] errors = new double[rows], trial = new double[rows];
        double damping = 1e-3, cost = evaluate(angles, point0, target, tool0, aims, weight, jacobian, errors);
        for (int iteration = 0; iteration < 50 && cost > 1e-10 * reach * reach; iteration++) {
            double[][] normal = new double[size][size + 1];
            boolean[] locked = new boolean[size];
            for (int a = 0; a < size; a++) {
                for (int r = 0; r < rows; r++) normal[a][size] += jacobian[r][a] * errors[r];
                locked[a] = angles[a] <= min[a] && normal[a][size] < 0 || angles[a] >= max[a] && normal[a][size] > 0;
                for (int b = 0; b < size; b++) for (int r = 0; r < rows; r++) normal[a][b] += jacobian[r][a] * jacobian[r][b];
            }
            boolean improved = false, stalled = false;
            for (int attempt = 0; attempt < 7 && !improved; attempt++) {
                double[] step = linear(normal, locked, damping * reach * reach), next = angles.clone();
                for (int i = 0; i < size; i++) next[i] = Math.clamp(angles[i] + Math.clamp(step[i], -.5, .5), min[i], max[i]);
                double after = evaluate(next, point0, target, tool0, aims, weight, null, trial);
                if (after < cost) {
                    improved = true;
                    stalled = cost - after < 1e-6 * cost;
                    angles = next;
                    damping = Math.max(1e-9, damping * .2);
                } else damping *= 6;
            }
            if (!improved || stalled) break;
            cost = evaluate(angles, point0, target, tool0, aims, weight, jacobian, errors);
        }
        return angles;
    }

    private double[] linear(double[][] normal, boolean[] locked, double damping) {
        double[][] m = new double[size][size + 1];
        for (int row = 0; row < size; row++) {
            if (locked[row]) { m[row][row] = 1; continue; }
            for (int col = 0; col < size; col++) if (!locked[col]) m[row][col] = normal[row][col];
            m[row][row] += damping;
            m[row][size] = normal[row][size];
        }
        for (int col = 0; col < size; col++) for (int row = col + 1; row < size; row++) {
            double factor = m[row][col] / m[col][col];
            for (int k = col; k <= size; k++) m[row][k] -= factor * m[col][k];
        }
        double[] result = new double[size];
        for (int row = size - 1; row >= 0; row--) {
            double value = m[row][size];
            for (int col = row + 1; col < size; col++) value -= m[row][col] * result[col];
            result[row] = value / m[row][row];
        }
        return result;
    }
}
