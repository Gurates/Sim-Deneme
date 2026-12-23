package rsim2;

import org.junit.jupiter.api.Test;
import rsim2.motion.Keyframe;
import rsim2.motion.MotionEvent;
import rsim2.motion.MotionSequence;
import rsim2.scene.Joint;
import rsim2.scene.JointType;
import rsim2.scene.ServoMapping;
import rsim2.scene.ServoOutput;
import rsim2.telemetry.TrajectoryExporter;

import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.regex.Pattern;

import static org.junit.jupiter.api.Assertions.*;

class ServoExportFidelityTest {
    @Test
    void allExportsPreserveTheSameCalibratedMotionAtPlaybackSpeed() {
        Joint shoulder = servo("shoulder_lift", 9);
        shoulder.setZeroOffsetDeg(0.3f);
        Joint wrist = servo("wrist", 10);
        wrist.setInverted(true);
        Joint unconnected = servo("unused", -1);
        var joints = List.of(shoulder, wrist, unconnected);
        var motion = new MotionSequence("Servo alignment", 0.35f, false);
        motion.addKeyframe(new Keyframe(0, Map.of("shoulder_lift", -90f, "wrist", 10f, "unused", 0f)));
        motion.addKeyframe(new Keyframe(0.13f, Map.of("shoulder_lift", 0f, "wrist", 20f, "unused", 0f)));
        motion.addKeyframe(new Keyframe(0.35f, Map.of("shoulder_lift", -60f, "wrist", -15f, "unused", 0f)));

        String sketch = TrajectoryExporter.toArduinoSketch(motion, joints, 10, 2);
        String header = TrajectoryExporter.toArduinoHeader(motion, joints, 10, 2);
        String python = TrajectoryExporter.toPythonScript(motion, joints, 10, 2);

        List<Command> actual = arduinoCommands(sketch);
        assertEquals(arduinoCommands(header), actual);
        assertEquals(pythonCommands(python), actual);
        assertEquals(List.of(0, 65000, 100000, 175000), actual.stream().map(Command::timeUs).toList());
        assertEquals(new Command(0, List.of(30, 8000)), actual.getFirst());
        assertEquals(new Command(65000, List.of(9030, 7000)), actual.get(1));
        assertEquals(new Command(175000, List.of(3030, 10500)), actual.getLast());
        Map<String, Float> atSample = new HashMap<>();
        motion.sampleClamped(0.2f, atSample);
        assertEquals(Math.round((90.3f + atSample.get("shoulder_lift")) * 100), actual.get(2).targets().get(0));
        assertEquals(Math.round((90f - atSample.get("wrist")) * 100), actual.get(2).targets().get(1));
        assertFalse(sketch.contains("unused"));
    }

    @Test
    void sparseMotionHoldsTheLastPositionRatherThanZeroingTheAxis() {
        Joint shoulder = servo("shoulder", 9);
        var motion = new MotionSequence("Sparse channel", 1, false);
        motion.addKeyframe(new Keyframe(0, Map.of("shoulder", -30f)));
        motion.addKeyframe(new Keyframe(0.2f, Map.of("shoulder", -15f)));
        motion.addKeyframe(new Keyframe(0.4f));
        motion.addKeyframe(new Keyframe(1));

        var commands = arduinoCommands(TrajectoryExporter.toArduinoSketch(motion, List.of(shoulder), 10));
        assertEquals(new Command(1000000, List.of(7500)), commands.getLast());
        motion.getKeyframes().getFirst().setJointAnglesDegrees(Map.of());
        var error = assertThrows(IllegalArgumentException.class,
                () -> TrajectoryExporter.toArduinoSketch(motion, List.of(shoulder), 10));
        assertTrue(error.getMessage().contains("starting pose is missing shoulder"));
    }

    @Test
    void rejectsUnsafeLoopResetAndLabelsSimulationOnlyEvents() {
        Joint shoulder = servo("shoulder", 9);
        var motion = new MotionSequence("Scene event", 1, true);
        motion.addKeyframe(new Keyframe(0, Map.of("shoulder", -20f)));
        motion.addKeyframe(new Keyframe(1, Map.of("shoulder", 15f)));
        var loopError = assertThrows(IllegalArgumentException.class,
                () -> TrajectoryExporter.toPythonScript(motion, List.of(shoulder), 20));
        assertTrue(loopError.getMessage().contains("Loop ends at a different pose"));

        motion.addEvent(new MotionEvent(0.6f, "box", "gripper", 0, 0, 0));
        String python = TrajectoryExporter.toPythonScript(motion, List.of(shoulder), 20);
        assertTrue(python.contains("capture/release events are not hardware commands"));
        assertEquals(new Command(1000000, List.of(10500)), pythonCommands(python).getLast());
    }

    @Test
    void exportsPca9685ChannelsWithTheirOwnPulseRange() {
        Joint base = servo("base", 9);
        Joint elbow = servo("elbow", 3);
        elbow.setServoOutput(ServoOutput.PCA9685);
        elbow.setMinPulseUs(500);
        elbow.setMaxPulseUs(2500);
        Joint wrist = servo("wrist", 4);
        wrist.setServoOutput(ServoOutput.PCA9685);
        wrist.setI2cAddress(0x41);
        var motion = new MotionSequence("Driver board", 1, false);
        motion.addKeyframe(new Keyframe(0, Map.of("base", 0f, "elbow", 45f, "wrist", -30f)));
        motion.addKeyframe(new Keyframe(1, Map.of("base", 10f, "elbow", 0f, "wrist", 0f)));
        var joints = List.of(base, elbow, wrist);

        String sketch = TrajectoryExporter.toArduinoSketch(motion, joints, 10);
        assertTrue(sketch.contains("#define RSIM2_SERVO_FORMAT 2"));
        assertTrue(sketch.contains("#include <Servo.h>"));
        assertTrue(sketch.contains("#include <Wire.h>"));
        assertTrue(sketch.contains("{ DIRECT_PIN, 9, 544, 2400 }, // base"));
        assertTrue(sketch.contains("{ 0x40, 3, 500, 2500 }, // elbow"));
        assertTrue(sketch.contains("{ 0x41, 4, 544, 2400 }, // wrist"));
        assertTrue(sketch.contains("PCA9685_BOARDS[] = { 0x40, 0x41 }"));
        assertTrue(sketch.contains("constexpr size_t DIRECT_SERVOS = 1;"));
        assertTrue(sketch.contains("SERVO_OUTPUT[TRAJECTORY_JOINTS] = { 0, 0xFF, 0xFF }"));
        assertTrue(sketch.contains("((uint32_t)us * 25 + 61) / 122"));
        assertTrue(sketch.contains("PCA9685_PRESCALE = " + ServoMapping.PCA9685_PRESCALE));
        assertEquals(arduinoCommands(sketch), pythonCommands(TrajectoryExporter.toPythonScript(motion, joints, 10)));

        var boardMotion = new MotionSequence("Board only", 1, false);
        boardMotion.addKeyframe(new Keyframe(0, Map.of("elbow", 45f, "wrist", -30f)));
        boardMotion.addKeyframe(new Keyframe(1, Map.of("elbow", 0f, "wrist", 0f)));
        String boardOnly = TrajectoryExporter.toArduinoSketch(boardMotion, List.of(elbow, wrist), 10);
        assertFalse(boardOnly.contains("Servo.h"));
        assertFalse(boardOnly.contains("outputs["));

        String python = TrajectoryExporter.toPythonScript(motion, joints, 10);
        assertTrue(python.contains("(None, 9, 544, 2400),  # base"));
        assertTrue(python.contains("(0x40, 3, 500, 2500),  # elbow"));
        assertTrue(python.contains("ServoKit(channels=16, address=address, frequency=50)"));
        assertFalse(python.contains("USE_PCA9685"));

        wrist.setI2cAddress(0x40);
        wrist.setPin(3);
        assertTrue(assertThrows(IllegalArgumentException.class, () -> TrajectoryExporter.toArduinoSketch(motion, joints, 10))
                .getMessage().contains("PCA9685 0x40 channel 3 is assigned more than once"));
        wrist.setPin(16);
        assertTrue(assertThrows(IllegalArgumentException.class, () -> TrajectoryExporter.toArduinoSketch(motion, joints, 10))
                .getMessage().contains("channel from 0 to 15"));
        wrist.setPin(4);
        base.setMinPulseUs(400);
        assertTrue(assertThrows(IllegalArgumentException.class, () -> TrajectoryExporter.toArduinoSketch(motion, joints, 10))
                .getMessage().contains("Use 544–2400 us"));
    }

    @Test
    void pca9685TicksMatchTheBoardClock() {
        assertEquals(122, Math.round(25_000_000.0 / (4096 * 50)));
        assertEquals(ServoMapping.PCA9685_PRESCALE + 1, Math.round(25_000_000.0 / (4096 * 50)));
        for (int us = 400; us <= 2600; us++) {
            double exact = us * 25_000_000.0 / ((ServoMapping.PCA9685_PRESCALE + 1) * 1_000_000.0);
            assertEquals(Math.round(exact), ServoMapping.pca9685Ticks(us), "pulse " + us);
        }
    }

    @Test
    void exportsFollowThePlaybackCurveInBothModes() {
        Joint shoulder = servo("shoulder", 9);
        var motion = new MotionSequence("Modes", 3, false);
        for (int i = 0; i < 4; i++) motion.addKeyframe(new Keyframe(i, Map.of("shoulder", i * 20f)));
        motion.addEvent(new MotionEvent(2, "box", "gripper", 0, 0, 0));
        List<List<Command>> exports = new ArrayList<>();
        for (boolean segmented : new boolean[]{false, true}) {
            motion.setSegmented(segmented);
            var commands = arduinoCommands(TrajectoryExporter.toArduinoSketch(motion, List.of(shoulder), 20));
            assertEquals(commands, pythonCommands(TrajectoryExporter.toPythonScript(motion, List.of(shoulder), 20)));
            assertEquals(61, commands.size());
            Map<String, Float> sampled = new HashMap<>();
            for (Command command : commands) {
                motion.sampleClamped(command.timeUs() / 1_000_000f, sampled);
                assertEquals((90 + sampled.get("shoulder")) * 100, command.targets().getFirst(), 1);
            }
            String[] csv = TrajectoryExporter.toCsv(motion, 20).split("\n");
            for (int row = 1; row < csv.length; row++) {
                String[] cells = csv[row].split(",");
                motion.sampleClamped(Float.parseFloat(cells[0]), sampled);
                assertEquals(sampled.get("shoulder"), Float.parseFloat(cells[1]), .02);
            }
            exports.add(commands);
        }
        assertTrue(exports.get(0).get(21).targets().getFirst() - exports.get(0).get(20).targets().getFirst() > 80);
        assertTrue(exports.get(1).get(21).targets().getFirst() - exports.get(1).get(20).targets().getFirst() < 20);
    }

    private static Joint servo(String name, int pin) {
        Joint joint = new Joint(name, null, null, JointType.REVOLUTE, null);
        joint.setPin(pin);
        return joint;
    }

    private static List<Command> arduinoCommands(String source) {
        List<Integer> times = numbers(block(source, "TRAJECTORY_TIME_US[^=]+="));
        var rows = Pattern.compile("\\{([^}]+)}").matcher(block(source, "TRAJECTORY_DATA[^=]+="));
        List<Command> commands = new ArrayList<>();
        while (rows.find()) commands.add(new Command(times.get(commands.size()), numbers(rows.group(1))));
        assertEquals(times.size(), commands.size());
        return commands;
    }

    private static String block(String source, String declaration) {
        var block = Pattern.compile(declaration + "\\s*\\{(.*?)\\n};", Pattern.DOTALL).matcher(source);
        assertTrue(block.find());
        return block.group(1);
    }

    private static List<Command> pythonCommands(String source) {
        var rows = Pattern.compile("(?m)^    \\((\\d+), \\(([0-9, ]+)\\)\\),$").matcher(source);
        List<Command> commands = new ArrayList<>();
        while (rows.find()) commands.add(new Command(Integer.parseInt(rows.group(1)), numbers(rows.group(2))));
        return commands;
    }

    private static List<Integer> numbers(String text) {
        return Pattern.compile("\\d+").matcher(text).results().map(match -> Integer.valueOf(match.group())).toList();
    }

    private record Command(int timeUs, List<Integer> targets) {}
}
