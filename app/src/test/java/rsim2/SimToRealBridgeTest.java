package rsim2;

import org.joml.Vector3f;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import rsim2.bridge.BridgeManager;
import rsim2.bridge.MockHardwareBridge;
import rsim2.motion.Keyframe;
import rsim2.motion.MotionSequence;
import rsim2.safety.SafetyFilter;
import rsim2.scene.Joint;
import rsim2.scene.JointType;
import rsim2.scene.SceneNode;
import rsim2.telemetry.TrajectoryExporter;

import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Map;

import static org.junit.jupiter.api.Assertions.*;

public class SimToRealBridgeTest {

    public static void main(String[] args) {
        System.out.println("=== RUNNING SIM-TO-REAL PIPELINE TESTS ===");
        SimToRealBridgeTest test = new SimToRealBridgeTest();

        try {
            test.setup();
            test.testSafetyFilterJointLimitClamping();
            System.out.println("[PASS] testSafetyFilterJointLimitClamping");

            test.setup();
            test.testSafetyFilterEmergencyStop();
            System.out.println("[PASS] testSafetyFilterEmergencyStop");

            test.setup();
            test.testServoMappingKeepsSimulationAngleHistory();
            System.out.println("[PASS] testServoMappingKeepsSimulationAngleHistory");

            test.setup();
            test.testMockHardwareBridgeStreaming();
            System.out.println("[PASS] testMockHardwareBridgeStreaming");

            test.setup();
            test.testTrajectoryExporterArduinoHeader();
            System.out.println("[PASS] testTrajectoryExporterArduinoHeader");

            test.setup();
            test.testBridgeManagerOrchestration();
            System.out.println("[PASS] testBridgeManagerOrchestration");

            test.setup();
            test.testHardwarePinMappingSerialization();
            System.out.println("[PASS] testHardwarePinMappingSerialization");

            test.setup();
            test.testArduinoSketchGenerationWithPins();
            System.out.println("[PASS] testArduinoSketchGenerationWithPins");

            test.setup();
            test.testArduinoSingleServoPreservesSignedTrajectory();
            System.out.println("[PASS] testArduinoSingleServoPreservesSignedTrajectory");

            test.setup();
            test.testArduinoExportRejectsClippingAndDuplicatePins();
            System.out.println("[PASS] testArduinoExportRejectsClippingAndDuplicatePins");

            test.setup();
            test.testDigitalTwinTelemetryDispatch();
            System.out.println("[PASS] testDigitalTwinTelemetryDispatch");

            test.setup();
            test.testPythonScriptGenerationForRaspberryPi();
            System.out.println("[PASS] testPythonScriptGenerationForRaspberryPi");

            test.setup();
            test.testMotorVelocityProfileAndAccelerationRamp();
            System.out.println("[PASS] testMotorVelocityProfileAndAccelerationRamp");

            System.out.println("\nSIM-TO-REAL & MOTOR DYNAMICS TESTS PASSED");
        } catch (Throwable t) {
            System.err.println("\n[FAIL] Test threw exception: " + t.getMessage());
            t.printStackTrace();
            System.exit(1);
        }
    }

    private List<Joint> testJoints;

    @BeforeEach
    public void setup() {
        testJoints = new ArrayList<>();
        SceneNode parent = new SceneNode("base_link");
        SceneNode child1 = new SceneNode("link_1");
        SceneNode child2 = new SceneNode("link_2");

        Joint j1 = new Joint("joint_1", parent, child1, JointType.REVOLUTE,
                new Vector3f(0, 0, 1), -(float)(Math.PI / 2), (float)(Math.PI / 2), 2.0f);

        Joint j2 = new Joint("joint_2", child1, child2, JointType.REVOLUTE,
                new Vector3f(0, 1, 0), 0.0f, (float) Math.PI, 2.0f);

        testJoints.add(j1);
        testJoints.add(j2);
    }

    @Test
    public void testSafetyFilterJointLimitClamping() {
        SafetyFilter filter = new SafetyFilter();

        Map<String, Float> rawAngles = new HashMap<>();
        rawAngles.put("joint_1", 120.0f);
        rawAngles.put("joint_2", -30.0f);

        Map<String, Float> safeAngles = filter.processAndFilter(rawAngles, testJoints);

        assertEquals(90.0f, safeAngles.get("joint_1"), 0.01f, "Joint 1 should be clamped to max 90 deg");
        assertEquals(0.0f, safeAngles.get("joint_2"), 0.01f, "Joint 2 should be clamped to min 0 deg");
    }

    @Test
    public void testSafetyFilterEmergencyStop() {
        SafetyFilter filter = new SafetyFilter();
        assertFalse(filter.isEmergencyStopActive());

        filter.triggerEmergencyStop();
        assertTrue(filter.isEmergencyStopActive());

        Map<String, Float> rawAngles = new HashMap<>();
        rawAngles.put("joint_1", 45.0f);

        Map<String, Float> safeAngles = filter.processAndFilter(rawAngles, testJoints);
        assertTrue(safeAngles.isEmpty(), "Emergency stop must block all angle commands");

        filter.resetEmergencyStop();
        assertFalse(filter.isEmergencyStopActive());
    }

    @Test
    public void testServoMappingKeepsSimulationAngleHistory() {
        SafetyFilter filter = new SafetyFilter();
        filter.setEnforceServo0To180(true);
        Map<String, Float> pose = Map.of("joint_1", 0.0f);
        for (int i = 0; i < 3; i++) {
            assertEquals(90.0f, filter.processAndFilter(pose, testJoints).get("joint_1"), 0.001f);
        }
        filter.setEnforceServo0To180(false);
        assertEquals(0.0f, filter.processAndFilter(pose, testJoints).get("joint_1"), 0.001f);
    }

    @Test
    public void testMockHardwareBridgeStreaming() {
        MockHardwareBridge mockBridge = new MockHardwareBridge();
        mockBridge.connect("127.0.0.1", 8888);
        assertTrue(mockBridge.isConnected());

        Map<String, Float> angles = new HashMap<>();
        angles.put("joint_1", 45.0f);
        angles.put("joint_2", 90.0f);

        mockBridge.sendJointPositions(angles, 1.25f);

        assertEquals(1, mockBridge.getStats().getPacketsSent());
        assertEquals(45.0f, mockBridge.getLastReceivedJoints().get("joint_1"), 0.01f);
        assertEquals(90.0f, mockBridge.getLastReceivedJoints().get("joint_2"), 0.01f);

        mockBridge.disconnect();
        assertFalse(mockBridge.isConnected());
    }

    @Test
    public void testTrajectoryExporterArduinoHeader() {
        MotionSequence seq = new MotionSequence("TestWave", 2.0f, false);
        testJoints.get(0).setPin(9);
        testJoints.get(1).setPin(10);

        Keyframe kf1 = new Keyframe(0.0f);
        kf1.addJointAngle("joint_1", 0.0f);
        kf1.addJointAngle("joint_2", 0.0f);

        Keyframe kf2 = new Keyframe(2.0f);
        kf2.addJointAngle("joint_1", 45.0f);
        kf2.addJointAngle("joint_2", 90.0f);

        seq.addKeyframe(kf1);
        seq.addKeyframe(kf2);

        String header = TrajectoryExporter.toArduinoHeader(seq, testJoints, 10);
        assertNotNull(header);
        assertTrue(header.contains("#pragma once"));
        assertTrue(header.contains("TRAJECTORY_DATA"));
        assertTrue(header.contains("joint_1"));

        String csv = TrajectoryExporter.toCsv(seq, 10);
        assertNotNull(csv);
        assertTrue(csv.contains("time_sec,joint_1,joint_2"));
    }

    @Test
    public void testBridgeManagerOrchestration() {
        BridgeManager manager = BridgeManager.getInstance();
        MockHardwareBridge mock = new MockHardwareBridge();
        manager.setActiveBridge(mock);
        mock.connect("127.0.0.1", 0);

        manager.setLiveSyncEnabled(true);
        manager.setTargetPublishRateHz(100);

        Map<String, Float> raw = new HashMap<>();
        raw.put("joint_1", 30.0f);
        manager.streamJointPositions(raw, 0.5f, testJoints);

        assertTrue(mock.getStats().getPacketsSent() >= 1);

        manager.triggerEmergencyStop();
        assertTrue(manager.getSafetyFilter().isEmergencyStopActive());

        manager.resetEmergencyStop();
        manager.setLiveSyncEnabled(false);
    }

    @Test
    public void testHardwarePinMappingSerialization() throws Exception {
        Joint j1 = testJoints.get(0);
        j1.setPin(13);
        j1.setInverted(true);
        j1.setZeroOffsetDeg(15.0f);
        j1.setMotorType("DYNAMIXEL");
        j1.setServoOutput(rsim2.scene.ServoOutput.PCA9685);
        j1.setI2cAddress(0x41);
        j1.setMinPulseUs(500);
        j1.setMaxPulseUs(2500);

        SceneNode root = j1.getParentNode();
        rsim2.data.RobotDefinitionDTO dto = rsim2.io.RobotJsonIO.fromSceneGraph(root, testJoints, "TestRobot");

        assertNotNull(dto.joints);
        assertEquals(2, dto.joints.size());
        rsim2.data.JointDTO j1Dto = dto.joints.get(0);
        assertNotNull(j1Dto.motor);
        assertEquals(13, j1Dto.motor.pin);
        assertTrue(j1Dto.motor.inverted);
        assertEquals(15.0f, j1Dto.motor.zeroOffsetDeg, 0.01f);
        assertEquals("DYNAMIXEL", j1Dto.motor.type);

        rsim2.io.RobotJsonIO.SceneGraphResult res = rsim2.io.RobotJsonIO.toSceneGraph(dto);
        assertNotNull(res.joints);
        assertEquals(2, res.joints.size());
        Joint restoredJ1 = res.joints.get(0);
        assertEquals(13, restoredJ1.getPin());
        assertTrue(restoredJ1.isInverted());
        assertEquals(15.0f, restoredJ1.getZeroOffsetDeg(), 0.01f);
        assertEquals("DYNAMIXEL", restoredJ1.getMotorType());
        assertEquals(rsim2.scene.ServoOutput.PCA9685, restoredJ1.getServoOutput());
        assertEquals(0x41, restoredJ1.getI2cAddress());
        assertEquals(500, restoredJ1.getMinPulseUs());
        assertEquals(2500, restoredJ1.getMaxPulseUs());
    }

    @Test
    public void testRobotWideServoWiringSelection() {
        var fixed = new Joint("mount", null, null, rsim2.scene.JointType.FIXED, null);
        List<Joint> robot = new java.util.ArrayList<>(testJoints);
        robot.add(fixed);
        assertEquals(rsim2.scene.ServoOutput.DIRECT_PIN, rsim2.scene.ServoMapping.robotOutput(robot));
        assertEquals(-1, rsim2.scene.ServoMapping.robotI2cAddress(robot));

        rsim2.scene.ServoMapping.applyToRobot(robot, rsim2.scene.ServoOutput.PCA9685, 0x41);
        assertEquals(rsim2.scene.ServoOutput.PCA9685, rsim2.scene.ServoMapping.robotOutput(robot));
        assertEquals(0x41, rsim2.scene.ServoMapping.robotI2cAddress(robot));
        assertEquals(rsim2.scene.ServoOutput.DIRECT_PIN, fixed.getServoOutput());

        testJoints.get(0).setServoOutput(rsim2.scene.ServoOutput.DIRECT_PIN);
        assertNull(rsim2.scene.ServoMapping.robotOutput(robot));

        rsim2.scene.ServoMapping.applyToRobot(robot, rsim2.scene.ServoOutput.DIRECT_PIN, 0x41);
        assertEquals(rsim2.scene.ServoOutput.DIRECT_PIN, rsim2.scene.ServoMapping.robotOutput(robot));
        assertEquals(rsim2.scene.ServoOutput.DIRECT_PIN, rsim2.scene.ServoMapping.robotOutput(List.of()));
    }

    @Test
    public void testRobotFilesWithoutServoDriverFieldsLoadAsDirectPins() throws Exception {
        java.nio.file.Path file = java.nio.file.Files.createTempFile("rsim2-old-robot", ".json");
        try {
            java.nio.file.Files.writeString(file, """
                    {"name":"Old","links":[{"id":"base"},{"id":"arm","parent":"base"}],
                     "joints":[{"id":"j","type":"revolute","parent":"base","child":"arm","axis":[0,1,0],
                                "motor":{"type":"SERVO_PWM","pin":9}}]}
                    """);
            Joint joint = rsim2.io.RobotJsonIO.toSceneGraph(rsim2.io.RobotJsonIO.load(file.toString())).joints.getFirst();
            assertEquals(rsim2.scene.ServoOutput.DIRECT_PIN, joint.getServoOutput());
            assertEquals(9, joint.getPin());
            assertEquals(544, joint.getMinPulseUs());
            assertEquals(2400, joint.getMaxPulseUs());
        } finally {
            java.nio.file.Files.deleteIfExists(file);
        }
    }

    @Test
    public void testArduinoSketchGenerationWithPins() {
        Joint j1 = testJoints.get(0);
        j1.setPin(11);
        j1.setInverted(true);
        j1.setZeroOffsetDeg(5.0f);

        Joint j2 = testJoints.get(1);
        j2.setPin(12);
        j2.setInverted(false);
        j2.setZeroOffsetDeg(-10.0f);

        MotionSequence seq = new MotionSequence("TestSketch", 1.0f, true);
        Keyframe kf1 = new Keyframe(0.0f);
        kf1.addJointAngle("joint_1", 10.0f);
        kf1.addJointAngle("joint_2", 20.0f);
        seq.addKeyframe(kf1);

        Keyframe kf2 = new Keyframe(1.0f);
        kf2.addJointAngle("joint_1", 30.0f);
        kf2.addJointAngle("joint_2", 40.0f);
        seq.addKeyframe(kf2);
        seq.addKeyframe(new Keyframe(1.5f, kf1.getJointAnglesDegrees()));

        String sketch = TrajectoryExporter.toArduinoSketch(seq, testJoints, 20);
        assertNotNull(sketch);
        assertTrue(sketch.contains("{ DIRECT_PIN, 11, 544, 2400 }, // joint_1"));
        assertTrue(sketch.contains("{ DIRECT_PIN, 12, 544, 2400 }, // joint_2"));
        assertTrue(sketch.contains("{ 8500, 10000 }"));
        assertTrue(sketch.contains("{ 6500, 12000 }"));
        assertTrue(sketch.contains("TRAJECTORY_LOOP = true"));
    }

    @Test
    public void testArduinoSingleServoPreservesSignedTrajectory() {
        Joint shoulder = testJoints.get(0);
        shoulder.setPin(11);
        shoulder.setZeroOffsetDeg(0.3f);
        MotionSequence seq = new MotionSequence("Signed shoulder", 1.0f, false);
        seq.addKeyframe(new Keyframe(0.0f, Map.of("joint_1", -90.0f, "joint_2", 180.0f)));
        seq.addKeyframe(new Keyframe(1.0f, Map.of("joint_1", 0.0f, "joint_2", 180.0f)));

        String sketch = TrajectoryExporter.toArduinoSketch(seq, testJoints, 2, "joint_1", 9, true);
        assertTrue(sketch.contains("TRAJECTORY_JOINTS = 1"));
        assertTrue(sketch.contains("{ DIRECT_PIN, 9, 544, 2400 }, // joint_1"));
        assertFalse(sketch.contains("joint_2"));
        assertTrue(sketch.contains("0, 500000, 1000000,"));
        assertTrue(sketch.contains("{ 30 },\n    { 4530 },\n    { 9030 },"));
        assertTrue(sketch.contains("TRAJECTORY_LOOP = false"));
    }

    @Test
    public void testArduinoExportRejectsClippingAndDuplicatePins() {
        MotionSequence seq = new MotionSequence("Pin and angle validation", 0.275f, false);
        seq.addKeyframe(new Keyframe(0.0f, Map.of("joint_1", -45.0f, "joint_2", 20.0f)));
        seq.addKeyframe(new Keyframe(0.275f, Map.of("joint_1", 0.0f, "joint_2", 40.0f)));
        testJoints.get(1).setPin(9);
        var missingPin = assertThrows(IllegalArgumentException.class,
                () -> TrajectoryExporter.toArduinoSketch(seq, testJoints, 10));
        assertTrue(missingPin.getMessage().contains("pin/channel for joint_1"));
        testJoints.get(0).setPin(10);
        String sketch = TrajectoryExporter.toArduinoSketch(seq, testJoints, 10);
        assertTrue(sketch.contains("{ DIRECT_PIN, 10, 544, 2400 }, // joint_1"));
        assertTrue(sketch.contains("{ DIRECT_PIN, 9, 544, 2400 }, // joint_2"));
        assertTrue(sketch.contains("TRAJECTORY_FRAMES = 4"));
        assertTrue(sketch.contains("0, 100000, 200000, 275000,"));
        assertTrue(sketch.contains("{ 9000, 13000 },"));

        String direct = TrajectoryExporter.toArduinoSketch(seq, testJoints, 10, "joint_2", 9, false);
        assertTrue(direct.contains("{ 2000 },"));
        assertTrue(direct.contains("{ 4000 },"));
        var rangeError = assertThrows(IllegalArgumentException.class,
                () -> TrajectoryExporter.toArduinoSketch(seq, testJoints, 10, "joint_1", 9, false));
        assertTrue(rangeError.getMessage().contains("joint_1 maps to -45.00"));

        testJoints.get(0).setPin(9);
        var pinError = assertThrows(IllegalArgumentException.class,
                () -> TrajectoryExporter.toArduinoSketch(seq, testJoints, 10));
        assertTrue(pinError.getMessage().contains("assigned more than once"));
    }

    @Test
    public void testDigitalTwinTelemetryDispatch() {
        BridgeManager manager = BridgeManager.getInstance();
        MockHardwareBridge mock = new MockHardwareBridge();
        manager.setActiveBridge(mock);
        mock.connect("127.0.0.1", 0);

        manager.registerJoints(testJoints);
        manager.setDigitalTwinEnabled(true);

        Joint j2 = testJoints.get(1);
        j2.setPin(12);
        j2.setInverted(false);
        j2.setZeroOffsetDeg(10.0f);

        Map<String, Float> rx = new HashMap<>();
        rx.put("joint_2", 50.0f);
        mock.simulateIncomingTelemetry(rx);

        assertEquals(40.0f, (float) Math.toDegrees(j2.getCurrentAngleRadians()), 0.05f);

        manager.setDigitalTwinEnabled(false);
    }

    @Test
    public void testPythonScriptGenerationForRaspberryPi() {
        Joint j1 = testJoints.get(0);
        j1.setPin(18);
        j1.setInverted(true);
        j1.setZeroOffsetDeg(5.0f);

        Joint j2 = testJoints.get(1);
        j2.setPin(23);
        j2.setInverted(false);
        j2.setZeroOffsetDeg(-5.0f);

        MotionSequence seq = new MotionSequence("RpiTest", 1.0f, false);
        Keyframe kf1 = new Keyframe(0.0f);
        kf1.addJointAngle("joint_1", 10.0f);
        kf1.addJointAngle("joint_2", 20.0f);
        seq.addKeyframe(kf1);

        Keyframe kf2 = new Keyframe(1.0f);
        kf2.addJointAngle("joint_1", 30.0f);
        kf2.addJointAngle("joint_2", 40.0f);
        seq.addKeyframe(kf2);

        String pyCode = TrajectoryExporter.toPythonScript(seq, testJoints, 20);
        assertNotNull(pyCode);
        assertTrue(pyCode.contains("(None, 18, 544, 2400),  # joint_1"));
        assertTrue(pyCode.contains("(None, 23, 544, 2400),  # joint_2"));
        assertTrue(pyCode.contains("(0, (8500, 10500,))"));
        assertTrue(pyCode.contains("(1000000, (6500, 12500,))"));
        assertTrue(pyCode.contains("TRAJECTORY_LOOP = False"));

        String receiverScript = TrajectoryExporter.toRpiLiveReceiverScript();
        assertNotNull(receiverScript);
        assertTrue(receiverScript.contains("UDP_PORT = 8888"));
        assertTrue(receiverScript.contains("sock.bind"));
    }

    @Test
    public void testMotorVelocityProfileAndAccelerationRamp() {
        Joint j1 = testJoints.get(0);
        rsim2.scene.MotorController motor = j1.getMotor();
        assertNotNull(motor);

        motor.setMaxSpeedRadiansPerSecond(2.0f);
        motor.setTargetSpeedRatio(0.5f);
        motor.setAcceleration(4.0f);
        motor.setCurrentVelocity(0.0f);
        j1.setAngle(0.0f);

        motor.setTargetAngleRadians(1.5f);

        motor.update(0.02f);
        assertTrue(motor.getCurrentVelocity() > 0.0f, "Motor must start moving towards target");
        assertTrue(motor.getCurrentVelocity() <= 4.0f * 0.02f + 0.001f, "Velocity must be bounded by acceleration * dt");

        float totalTime = 0.0f;
        float maxObservedVel = 0.0f;
        boolean sawCruisingOrAccelerating = false;

        for (int step = 0; step < 300; step++) {
            float dt = 0.02f;
            motor.update(dt);
            totalTime += dt;

            float v = motor.getCurrentVelocity();
            if (v > maxObservedVel) {
                maxObservedVel = v;
            }

            assertTrue(v <= 1.0f + 0.05f, "Velocity " + v + " must never significantly exceed effective cruise speed (1.0 rad/s)");

            if ("ACCELERATING".equals(motor.getMotionStatus()) || "CRUISING".equals(motor.getMotionStatus())) {
                sawCruisingOrAccelerating = true;
            }

            if (Math.abs(j1.getCurrentAngleRadians() - 1.5f) < 0.001f && Math.abs(v) < 0.001f) {
                break;
            }
        }

        assertTrue(sawCruisingOrAccelerating, "Motor must transition through accelerating/cruising states");
        assertEquals(1.5f, j1.getCurrentAngleRadians(), 0.01f, "Motor must arrive accurately at target position");
        assertEquals(0.0f, motor.getCurrentVelocity(), 0.01f, "Motor must cleanly stop with zero residual velocity at target");
        assertEquals("IDLE", motor.getMotionStatus(), "Motor must be IDLE once stopped at target");

        rsim2.data.MotorDTO dto = new rsim2.data.MotorDTO("SERVO_PWM", 100.0f, 13, false, 0.0f, 6.5f, 0.4f);
        assertEquals(6.5f, dto.acceleration, 0.001f);
        assertEquals(0.4f, dto.speedRatio, 0.001f);
    }
}
