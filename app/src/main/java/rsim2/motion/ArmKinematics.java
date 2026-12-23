package rsim2.motion;

import org.joml.Matrix4d;
import org.joml.Quaterniond;
import org.joml.Vector3d;
import org.joml.Vector3f;
import rsim2.scene.Joint;
import rsim2.scene.SceneNode;

import java.util.*;

final class ArmKinematics {
    static final double POSITION_TOLERANCE = .0012;

    record Solution(double[] angles, Vector3d position, Vector3d direction, double positionError, double orientationError) {
        boolean positionReached() { return positionError <= POSITION_TOLERANCE; }
        boolean reached(double toleranceDegrees) { return positionReached() && orientationError <= toleranceDegrees; }
    }

    private final int size;
    private final Matrix4d[] fixed;
    private final Vector3d[] axes;
    private final double[] min, max;
    private final Vector3d tip, tipAxis;
    private final double reach;

    private final Matrix4d[] frames;
    private final Vector3d[] positionColumns, directionColumns;
    private final Vector3d position = new Vector3d(), direction = new Vector3d();

    ArmKinematics(List<Joint> chain, SceneNode tool, Vector3f offset, Vector3f axis) {
        size = chain.size();
        fixed = new Matrix4d[size + 1];
        axes = new Vector3d[size];
        min = new double[size];
        max = new double[size];
        frames = new Matrix4d[size];
        positionColumns = new Vector3d[size];
        directionColumns = new Vector3d[size];
        Arrays.setAll(frames, i -> new Matrix4d());
        Arrays.setAll(positionColumns, i -> new Vector3d());
        Arrays.setAll(directionColumns, i -> new Vector3d());
        Deque<SceneNode> path = new ArrayDeque<>();
        for (SceneNode node = tool; node != null; node = node.getParent()) path.push(node);
        Matrix4d current = new Matrix4d();
        int slot = 0;
        for (SceneNode node : path) {
            current.translate(new Vector3d(node.getLocalPosition()));
            boolean moved = false;
            for (int j = 0; j < size; j++) {
                Joint joint = chain.get(size - 1 - j);
                if (joint.getChildNode() != node) continue;
                if (moved) throw PlanningException.invalid("Several joints move " + node.getId() + ".");
                moved = true;
                fixed[slot] = current.rotate(new Quaterniond(joint.getOriginRotation()));
                axes[slot] = new Vector3d(joint.getAxis());
                min[slot] = joint.getMinLimit();
                max[slot++] = joint.getMaxLimit();
                current = new Matrix4d();
            }
            if (!moved) current.rotate(new Quaterniond(node.getLocalRotation()));
            current.scale(new Vector3d(node.getLocalScale()));
        }
        fixed[size] = current;
        tip = current.transformPosition(new Vector3d(offset));
        tipAxis = axis == null ? null : current.transformDirection(new Vector3d(axis));
        double length = tip.length();
        for (int i = size - 1; i >= 0; i--) {
            length *= fixed[i].getScale(new Vector3d()).x;
            if (i > 0) length += fixed[i].getTranslation(new Vector3d()).length();
        }
        reach = Math.max(length, .01);
    }

    double reach() { return reach; }

    private static double clamp(double value, double low, double high) { return Math.max(low, Math.min(high, value)); }

    static double[] angles(List<Joint> chain) {
        double[] values = new double[chain.size()];
        for (int i = 0; i < values.length; i++) values[i] = chain.get(values.length - 1 - i).getCurrentAngleRadians();
        return values;
    }

    void apply(List<Joint> chain, double[] angles) {
        for (int i = 0; i < size; i++) {
            Joint joint = chain.get(size - 1 - i);
            joint.setAngle((float) clamp((float) angles[i], joint.getMinLimit(), joint.getMaxLimit()));
        }
    }

    double[] randomSeed(Random random) {
        double[] seed = new double[size];
        for (int i = 0; i < size; i++) {
            double low = Math.max(min[i], -Math.PI), high = Math.min(max[i], Math.PI);
            seed[i] = low < high ? low + (high - low) * random.nextDouble() : min[i];
        }
        return seed;
    }

    double[] near(double[] angles, double spread, Random random) {
        double[] seed = angles.clone();
        for (int i = 0; i < size; i++) seed[i] += spread * (2 * random.nextDouble() - 1);
        return seed;
    }

    Vector3d position(double[] angles) {
        forward(angles, false);
        return new Vector3d(position);
    }

    static double distance(double[] a, double[] b) {
        double most = 0;
        for (int i = 0; i < a.length; i++) most = Math.max(most, Math.abs(a[i] - b[i]));
        return most;
    }

    Solution solve(double[] seed, Vector3d target, Vector3d desired, double toleranceDegrees) {
        double[] angles = seed.clone();
        for (int i = 0; i < size; i++) angles[i] = clamp(angles[i], min[i], max[i]);
        if (desired == null) return evaluate(minimise(angles, target, null, 0), target, null);
        angles = minimise(angles, target, desired, reach);
        Solution solution = evaluate(angles, target, desired);
        if (solution.reached(toleranceDegrees)) return solution;
        angles = minimise(angles, target, desired, .1 * reach);
        angles = minimise(angles, target, desired, .01 * reach);
        solution = evaluate(angles, target, desired);
        return solution.positionReached() ? solution : evaluate(minimise(angles, target, null, 0), target, desired);
    }

    Solution rate(Solution solution, Vector3d target, Vector3d desired) { return evaluate(solution.angles(), target, desired); }

    private Solution evaluate(double[] angles, Vector3d target, Vector3d desired) {
        forward(angles, false);
        double degrees = desired == null ? 0 : Math.toDegrees(direction.angle(desired));
        return new Solution(angles, new Vector3d(position), tipAxis == null ? null : new Vector3d(direction),
                position.distance(target), degrees);
    }

    private void forward(double[] angles, boolean derivatives) {
        Matrix4d frame = new Matrix4d();
        for (int i = 0; i < size; i++) {
            frame.mul(fixed[i]);
            frames[i].set(frame);
            frame.rotate(angles[i], axes[i]);
        }
        position.set(tip);
        if (tipAxis != null) direction.set(tipAxis);
        for (int i = size - 1; i >= 0; i--) {
            position.rotateAxis(angles[i], axes[i].x, axes[i].y, axes[i].z);
            if (tipAxis != null) direction.rotateAxis(angles[i], axes[i].x, axes[i].y, axes[i].z);
            if (derivatives) {
                frames[i].transformDirection(axes[i].cross(position, positionColumns[i]));
                if (tipAxis != null) frames[i].transformDirection(axes[i].cross(direction, directionColumns[i]));
            }
            fixed[i].transformPosition(position);
            if (tipAxis != null) fixed[i].transformDirection(direction);
        }
        if (tipAxis == null) return;
        double length = direction.length();
        direction.div(length);
        if (derivatives) for (Vector3d column : directionColumns)
            column.fma(-direction.dot(column), direction).div(length);
    }

    private double cost(double[] angles, Vector3d target, Vector3d desired, double weight) {
        forward(angles, false);
        return position.distanceSquared(target) + (desired == null ? 0 : weight * weight * direction.distanceSquared(desired));
    }

    private double[] minimise(double[] start, Vector3d target, Vector3d desired, double weight) {
        double[] angles = start.clone();
        double damping = 1e-3, cost = cost(angles, target, desired, weight);
        double enough = Math.min(1e-7, 1e-10 * reach * reach);
        for (int iteration = 0; iteration < 80 && cost > enough; iteration++) {
            forward(angles, true);
            Vector3d positionError = target.sub(position, new Vector3d());
            Vector3d directionError = desired == null ? null : desired.sub(direction, new Vector3d());
            double[][] normal = new double[size][size];
            double[] gradient = new double[size];
            boolean[] locked = new boolean[size];
            for (int row = 0; row < size; row++) {
                gradient[row] = positionColumns[row].dot(positionError);
                if (desired != null) gradient[row] += weight * weight * directionColumns[row].dot(directionError);
                for (int col = 0; col < size; col++) {
                    normal[row][col] = positionColumns[row].dot(positionColumns[col]);
                    if (desired != null) normal[row][col] += weight * weight * directionColumns[row].dot(directionColumns[col]);
                }
                locked[row] = angles[row] <= min[row] && gradient[row] < 0 || angles[row] >= max[row] && gradient[row] > 0;
            }
            boolean improved = false;
            for (int attempt = 0; attempt < 8 && !improved; attempt++) {
                double[] step = solveLinear(normal, gradient, locked, damping * reach * reach);
                double[] next = angles.clone();
                for (int i = 0; i < size; i++)
                    next[i] = clamp(angles[i] + clamp(step[i], -.5, .5), min[i], max[i]);
                double nextCost = cost(next, target, desired, weight);
                if (nextCost < cost) {
                    improved = true;
                    boolean stalled = cost - nextCost < 1e-7 * cost;
                    angles = next;
                    cost = nextCost;
                    damping = Math.max(1e-9, damping * .2);
                    if (stalled) return angles;
                } else damping = Math.min(1e6, damping * 5);
            }
            if (!improved) break;
        }
        return angles;
    }

    private double[] solveLinear(double[][] normal, double[] gradient, boolean[] locked, double damping) {
        double[][] system = new double[size][size + 1];
        for (int row = 0; row < size; row++) {
            if (locked[row]) { system[row][row] = 1; continue; }
            for (int col = 0; col < size; col++) if (!locked[col]) system[row][col] = normal[row][col];
            system[row][row] += damping;
            system[row][size] = gradient[row];
        }
        for (int col = 0; col < size; col++) {
            int pivot = col;
            for (int row = col + 1; row < size; row++)
                if (Math.abs(system[row][col]) > Math.abs(system[pivot][col])) pivot = row;
            double[] swap = system[col]; system[col] = system[pivot]; system[pivot] = swap;
            if (system[col][col] == 0) continue;
            for (int row = col + 1; row < size; row++) {
                double factor = system[row][col] / system[col][col];
                for (int k = col; k <= size; k++) system[row][k] -= factor * system[col][k];
            }
        }
        double[] result = new double[size];
        for (int row = size - 1; row >= 0; row--) {
            double value = system[row][size];
            for (int col = row + 1; col < size; col++) value -= system[row][col] * result[col];
            result[row] = system[row][row] == 0 ? 0 : value / system[row][row];
        }
        return result;
    }
}
