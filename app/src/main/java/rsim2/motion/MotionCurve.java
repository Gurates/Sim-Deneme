package rsim2.motion;

import java.util.*;

public final class MotionCurve {
    private static final double REST_TOLERANCE = 0.0001;
    private static final double CORNER_SECONDS = 1 / 120.0;
    private static final double CHORD_TOLERANCE_DEGREES = 0.02;

    private record Track(double[] times, double[] values, double[] tangents, double visibleFrom) {}
    private record Path(double[] times, double[][] poses, double[] startRates, double[] endRates) {}

    private final float[] frameTimes;
    private final List<Map<String, Float>> framePoses = new ArrayList<>();
    private final NavigableSet<Float> rests;
    private final Map<String, Track> tracks = new HashMap<>();
    private final Map<String, Float> startPose = new HashMap<>();
    private final boolean checkedPath;
    private final List<String> pathJoints = new ArrayList<>();
    private Path path;
    private double startTime;

    MotionCurve(List<Keyframe> keyframes, NavigableSet<Float> rests, boolean checkedPath) {
        this.rests = rests;
        this.checkedPath = checkedPath;
        frameTimes = new float[keyframes.size()];
        for (int i = 0; i < frameTimes.length; i++) {
            frameTimes[i] = keyframes.get(i).getTimeSeconds();
            framePoses.add(new HashMap<>(keyframes.get(i).getJointAnglesDegrees()));
        }
        build();
    }

    boolean matches(List<Keyframe> keyframes, NavigableSet<Float> currentRests, boolean checked) {
        if (checked != checkedPath || keyframes.size() != frameTimes.length || !rests.equals(currentRests)) return false;
        for (int i = 0; i < frameTimes.length; i++) {
            Keyframe frame = keyframes.get(i);
            if (frame.getTimeSeconds() != frameTimes[i] || !framePoses.get(i).equals(frame.getJointAnglesDegrees())) return false;
        }
        return true;
    }

    private void build() {
        TreeMap<Float, Map<String, Float>> poses = new TreeMap<>();
        for (int i = 0; i < frameTimes.length; i++) {
            Map<String, Float> pose = poses.computeIfAbsent(frameTimes[i], time -> new HashMap<>());
            framePoses.get(i).forEach((id, angle) -> { if (angle != null) pose.put(id, angle); });
        }
        if (poses.isEmpty()) return;
        startTime = poses.firstKey();
        startPose.putAll(poses.firstEntry().getValue());
        Map<String, TreeMap<Float, Float>> keys = new HashMap<>();
        poses.forEach((time, pose) -> pose.forEach((id, angle) ->
                keys.computeIfAbsent(id, joint -> new TreeMap<>()).put(time, angle)));
        keys.forEach((id, values) -> {
            Float before = poses.lowerKey(values.firstKey());
            tracks.put(id, track(values, before == null ? startTime : before));
        });
        if (checkedPath && poses.size() > 1) path = path(poses.navigableKeySet());
    }

    private Path path(NavigableSet<Float> keyTimes) {
        TreeSet<Double> knots = new TreeSet<>();
        for (float time : keyTimes) knots.add((double) time);
        for (float rest : rests) {
            Float before = keyTimes.floor(rest), after = keyTimes.ceiling(rest);
            if (before != null && after != null && rest - before > REST_TOLERANCE && after - rest > REST_TOLERANCE) knots.add((double) rest);
        }
        double[] times = knots.stream().mapToDouble(Double::doubleValue).toArray();
        pathJoints.addAll(tracks.keySet());
        double[][] poses = new double[times.length][pathJoints.size()];
        for (int j = 0; j < pathJoints.size(); j++) {
            Track track = tracks.get(pathJoints.get(j));
            for (int i = 0; i < times.length; i++) poses[i][j] = linear(track, times[i]);
        }
        int segments = times.length - 1;
        double[] lengths = new double[segments], startRates = new double[segments], endRates = new double[segments];
        for (int i = 0; i < segments; i++) lengths[i] = distance(poses[i], poses[i + 1]);
        for (int i = 1; i < segments; i++) {
            if (lengths[i - 1] == 0 || lengths[i] == 0 || isRest((float) times[i])) continue;
            double speed = cornerSpeed(poses[i - 1], poses[i], poses[i + 1], lengths[i - 1], lengths[i],
                    times[i] - times[i - 1], times[i + 1] - times[i]);
            endRates[i - 1] = speed / lengths[i - 1];
            startRates[i] = speed / lengths[i];
        }
        return new Path(times, poses, startRates, endRates);
    }

    private static double cornerSpeed(double[] from, double[] corner, double[] to, double lengthIn, double lengthOut,
                                      double secondsIn, double secondsOut) {
        double in = lengthIn / secondsIn, out = lengthOut / secondsOut;
        double speed = Math.min(2 * in * out / (in + out), 1.5 * Math.min(in, out));
        for (int j = 0; j < corner.length; j++) {
            double before = corner[j] - from[j], after = to[j] - corner[j];
            double turn = Math.abs(after / lengthOut - before / lengthIn);
            double acceleration = 6 * Math.max(Math.abs(before) / (secondsIn * secondsIn), Math.abs(after) / (secondsOut * secondsOut));
            if (turn * speed > acceleration * CORNER_SECONDS) speed = acceleration * CORNER_SECONDS / turn;
        }
        return speed;
    }

    private static double linear(Track track, double time) {
        double[] times = track.times(), values = track.values();
        if (time <= times[0]) return values[0];
        if (time >= times[times.length - 1]) return values[times.length - 1];
        int i = Arrays.binarySearch(times, time);
        if (i >= 0) return values[i];
        i = -i - 2;
        return values[i] + (values[i + 1] - values[i]) * (time - times[i]) / (times[i + 1] - times[i]);
    }

    private static double distance(double[] from, double[] to) {
        double sum = 0;
        for (int j = 0; j < from.length; j++) sum += (to[j] - from[j]) * (to[j] - from[j]);
        return Math.sqrt(sum);
    }

    private double[] pose(double time) {
        double[] times = path.times();
        double[][] poses = path.poses();
        if (time <= times[0]) return poses[0];
        if (time >= times[times.length - 1]) return poses[times.length - 1];
        int i = Arrays.binarySearch(times, time);
        if (i >= 0) return poses[i];
        i = -i - 2;
        double span = times[i + 1] - times[i];
        double u = (time - times[i]) / span, v = 1 - u;
        double progress = Math.clamp(u * u * (3 - 2 * u)
                + span * u * v * (v * path.startRates()[i] - u * path.endRates()[i]), 0, 1);
        double[] pose = new double[poses[i].length];
        for (int j = 0; j < pose.length; j++) pose[j] = poses[i][j] + (poses[i + 1][j] - poses[i][j]) * progress;
        return pose;
    }

    float limitStep(float from, float to) {
        if (path == null || to <= from) return to;
        Float rest = rests.higher(from);
        if (rest != null && rest < to) to = rest;
        double[] times = path.times();
        int first = Arrays.binarySearch(times, from);
        first = first >= 0 ? first + 1 : -first - 1;
        int last = first;
        double[] start = pose(from);
        while (last < times.length && times[last] < to) last++;
        while (last > first && !followsPath(start, pose(to), first, last)) to = (float) times[--last];
        return to;
    }

    private boolean followsPath(double[] from, double[] to, int first, int last) {
        double length = distance(from, to);
        for (int i = first; i < last; i++) {
            double[] knot = path.poses()[i];
            double along = 0;
            if (length > 0) for (int j = 0; j < knot.length; j++) along += (knot[j] - from[j]) * (to[j] - from[j]);
            double part = length > 0 ? Math.clamp(along / (length * length), 0, 1) : 0;
            for (int j = 0; j < knot.length; j++)
                if (Math.abs(from[j] + (to[j] - from[j]) * part - knot[j]) > CHORD_TOLERANCE_DEGREES) return false;
        }
        return true;
    }

    private Track track(TreeMap<Float, Float> keys, double visibleFrom) {
        TreeMap<Double, Double> values = new TreeMap<>();
        Set<Double> stops = new HashSet<>();
        Map.Entry<Float, Float> previous = null;
        for (var key : keys.entrySet()) {
            double time = key.getKey();
            double value = key.getValue();
            if (previous != null) {
                double from = previous.getKey();
                for (float rest : rests.subSet(previous.getKey(), false, key.getKey(), false)) {
                    if (rest - from <= REST_TOLERANCE || time - rest <= REST_TOLERANCE) continue;
                    values.put((double) rest, previous.getValue() + (value - previous.getValue()) * (rest - from) / (time - from));
                    stops.add((double) rest);
                }
            }
            values.put(time, value);
            if (isRest(key.getKey())) stops.add(time);
            previous = key;
        }
        double[] times = values.keySet().stream().mapToDouble(Double::doubleValue).toArray();
        double[] angles = values.values().stream().mapToDouble(Double::doubleValue).toArray();
        double[] tangents = new double[times.length];
        for (int i = 1; i < times.length - 1; i++) {
            if (stops.contains(times[i])) continue;
            double a = (angles[i] - angles[i - 1]) / (times[i] - times[i - 1]);
            double b = (angles[i + 1] - angles[i]) / (times[i + 1] - times[i]);
            if (a > 0 && b > 0 || a < 0 && b < 0) tangents[i] = 2 * a * b / (a + b);
        }
        return new Track(times, angles, tangents, visibleFrom);
    }

    private boolean isRest(float time) {
        Float before = rests.floor(time);
        Float after = rests.ceiling(time);
        return before != null && time - before <= REST_TOLERANCE || after != null && after - time <= REST_TOLERANCE;
    }

    public void sample(float time, Map<String, Float> outAngles) {
        outAngles.clear();
        if (time <= startTime) {
            outAngles.putAll(startPose);
            return;
        }
        if (path != null) {
            double[] pose = pose(time);
            for (int j = 0; j < pose.length; j++) {
                String id = pathJoints.get(j);
                if (time >= tracks.get(id).visibleFrom()) outAngles.put(id, (float) pose[j]);
            }
            return;
        }
        for (var entry : tracks.entrySet()) {
            Track track = entry.getValue();
            if (time >= track.visibleFrom()) outAngles.put(entry.getKey(), (float) angle(track, time));
        }
    }

    private static double angle(Track track, double time) {
        double[] times = track.times();
        double[] values = track.values();
        int last = times.length - 1;
        if (time <= times[0]) return values[0];
        if (time >= times[last]) return values[last];
        int i = Arrays.binarySearch(times, time);
        if (i >= 0) return values[i];
        i = -i - 2;
        double span = times[i + 1] - times[i];
        double u = (time - times[i]) / span;
        double v = 1 - u;
        double angle = values[i] + (values[i + 1] - values[i]) * u * u * (3 - 2 * u)
                + span * u * v * (v * track.tangents()[i] - u * track.tangents()[i + 1]);
        return Math.clamp(angle, Math.min(values[i], values[i + 1]), Math.max(values[i], values[i + 1]));
    }
}
