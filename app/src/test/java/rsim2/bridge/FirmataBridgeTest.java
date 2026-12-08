package rsim2.bridge;

import org.firmata4j.Parser;
import org.firmata4j.transport.TransportInterface;
import org.joml.Vector3f;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import rsim2.scene.Joint;
import rsim2.scene.JointType;
import rsim2.scene.SceneNode;
import rsim2.scene.ServoOutput;

import java.util.Arrays;
import java.util.List;
import java.util.Set;
import java.util.concurrent.LinkedBlockingQueue;
import java.util.concurrent.TimeUnit;
import java.util.function.BooleanSupplier;

import static org.junit.jupiter.api.Assertions.*;

class FirmataBridgeTest {
    private final BridgeManager manager = BridgeManager.getInstance();
    private final TestBoard board = new TestBoard();
    private final FirmataBridge bridge = new FirmataBridge((port, onDisconnect) -> {
        board.onDisconnect = onDisconnect;
        return board;
    });

    @BeforeEach
    void connect() throws InterruptedException {
        manager.setActiveBridge(bridge);
        manager.resetEmergencyStop();
        manager.getSafetyFilter().clearAngleHistory();
        assertTrue(bridge.connect("TEST", FirmataBridge.BAUD_RATE));
        await(bridge::isConnected);
    }

    @AfterEach
    void disconnect() {
        bridge.close();
        manager.setActiveBridge(null);
        manager.registerJoints(null);
        manager.resetEmergencyStop();
        manager.getSafetyFilter().resetCollisionStop();
        manager.getSafetyFilter().setEnforceServo0To180(false);
        manager.getSafetyFilter().clearAngleHistory();
    }

    @Test
    void sendsCalibratedServoCommandsOnlyAfterLiveSyncStarts() throws InterruptedException {
        Joint shoulder = joint("shoulder", 9);
        shoulder.setAngle((float) Math.toRadians(30));
        shoulder.setInverted(true);
        shoulder.setZeroOffsetDeg(10);
        Joint wrist = joint("wrist", 17);
        wrist.setZeroOffsetDeg(-10);
        List<Joint> joints = List.of(shoulder, wrist, joint("unassigned", -1));

        manager.streamCurrentJointStates(joints, 0);
        board.expectIdle();
        manager.getSafetyFilter().setEnforceServo0To180(true);
        manager.setLiveSyncEnabled(true);
        manager.streamCurrentJointStates(joints, 0);

        board.expectMessage(0xF4, 9, 4);
        board.expectMessage(0xE9, 114, 9);
        board.expectMessage(0xF4, 17, 4);
        board.expectMessage(0xF0, 0x6F, 17, 89, 10, 0, 0, 0xF7);

        shoulder.setAngle((float) Math.toRadians(31));
        board.awaitMessage(() -> manager.streamCurrentJointStates(joints, 0.02f), 0xE9, 103, 9);

        manager.triggerEmergencyStop();
        manager.resetEmergencyStop();
        manager.streamCurrentJointStates(joints, 0);
        assertFalse(manager.isLiveSyncEnabled());
        board.expectIdle();
    }

    @Test
    void validatesBoardPinsAndDisarmsWhenCollisionPreventsStreaming() throws InterruptedException {
        Joint shoulder = joint("shoulder", 9);
        Joint wrist = joint("wrist", 9);
        List<Joint> joints = List.of(shoulder, wrist);
        manager.registerJoints(joints);
        assertTrue(assertThrows(IllegalArgumentException.class, () -> manager.setLiveSyncEnabled(true))
                .getMessage().contains("assigned more than once"));
        wrist.setPin(8);
        assertTrue(assertThrows(IllegalArgumentException.class, () -> manager.setLiveSyncEnabled(true))
                .getMessage().contains("servo-capable"));
        wrist.setPin(-1);
        shoulder.setAngle((float) Math.toRadians(120));
        assertTrue(assertThrows(IllegalArgumentException.class, () -> manager.setLiveSyncEnabled(true))
                .getMessage().contains("servo degrees"));
        shoulder.setAngle(0);
        manager.setLiveSyncEnabled(true);

        manager.getSafetyFilter().triggerCollisionStop();
        manager.streamCurrentJointStates(joints, 0);
        assertFalse(manager.isLiveSyncEnabled());
        assertTrue(bridge.getStats().getLastError().contains("Collision detected"));
        board.expectIdle();

        manager.getSafetyFilter().resetCollisionStop();
        manager.setLiveSyncEnabled(true);
        shoulder.setPin(17);
        manager.streamCurrentJointStates(joints, 0);
        assertFalse(manager.isLiveSyncEnabled());
        assertTrue(bridge.getStats().getLastError().contains("Hardware mapping changed"));
        board.expectIdle();

        manager.setLiveSyncEnabled(true);
        board.onDisconnect.run();
        await(() -> bridge.getConnectionState() == FirmataBridge.ConnectionState.DISCONNECTED);
        assertFalse(manager.isLiveSyncEnabled());
        assertTrue(board.closed);
    }

    @Test
    void drivesPca9685ChannelsOverFirmataI2c() throws InterruptedException {
        Joint base = pcaJoint("base", 0x40, 0);
        Joint elbow = pcaJoint("elbow", 0x40, 1);
        elbow.setMinPulseUs(500);
        elbow.setMaxPulseUs(2500);
        elbow.setAngle((float) Math.toRadians(45));
        List<Joint> joints = List.of(base, elbow);

        manager.registerJoints(joints);
        manager.setLiveSyncEnabled(true);
        manager.streamCurrentJointStates(joints, 0);

        board.expectI2cWrite(0x40, 0x00, 0x10);
        board.expectI2cWrite(0x40, 0xFE, 121);
        board.expectI2cWrite(0x40, 0x00, 0x20);
        board.expectI2cWrite(0x40, 0x06, 0, 0, 0x2E, 0x01, 0, 0, 0x9A, 0x01);

        elbow.setAngle((float) Math.toRadians(46));
        board.awaitMessage(() -> manager.streamCurrentJointStates(joints, 0.02f), i2cWrite(0x40, 0x0A, 0, 0, 0x9C, 0x01));
        board.expectIdle();

        elbow.setPin(0);
        assertFalse(bridge.verifyMapping(joints));
        assertTrue(assertThrows(IllegalArgumentException.class, () -> manager.setLiveSyncEnabled(true))
                .getMessage().contains("PCA9685 0x40 channel 0 is assigned more than once"));
        elbow.setPin(16);
        assertTrue(assertThrows(IllegalArgumentException.class, () -> manager.setLiveSyncEnabled(true))
                .getMessage().contains("channel from 0 to 15"));
    }

    @Test
    void stopsLiveSyncWhenNoPca9685Answers() throws InterruptedException {
        List<Joint> joints = List.of(pcaJoint("base", 0x41, 0));
        manager.registerJoints(joints);
        manager.setLiveSyncEnabled(true);
        manager.streamCurrentJointStates(joints, 0);

        await(() -> !manager.isLiveSyncEnabled());
        assertTrue(bridge.getStats().getLastError().contains("No PCA9685 answered at I2C address 0x41"));
        board.expectIdle();
    }

    private static int[] i2cWrite(int address, int... data) {
        int[] message = new int[data.length * 2 + 5];
        message[0] = 0xF0;
        message[1] = 0x76;
        message[2] = address;
        for (int i = 0; i < data.length; i++) {
            message[4 + 2 * i] = data[i] & 0x7F;
            message[5 + 2 * i] = data[i] >> 7;
        }
        message[message.length - 1] = 0xF7;
        return message;
    }

    private static Joint pcaJoint(String name, int address, int channel) {
        Joint joint = joint(name, channel);
        joint.setServoOutput(ServoOutput.PCA9685);
        joint.setI2cAddress(address);
        return joint;
    }

    private static Joint joint(String name, int pin) {
        Joint joint = new Joint(name, new SceneNode(name + "Base"), new SceneNode(name + "Link"),
                JointType.REVOLUTE, new Vector3f(0, 0, 1), -(float) Math.PI, (float) Math.PI, 2);
        joint.setPin(pin);
        return joint;
    }

    private static void await(BooleanSupplier ready) throws InterruptedException {
        long deadline = System.nanoTime() + TimeUnit.SECONDS.toNanos(3);
        while (!ready.getAsBoolean()) {
            if (System.nanoTime() >= deadline) fail("Timed out waiting for Firmata.");
            Thread.sleep(10);
        }
    }

    private static class TestBoard implements TransportInterface {
        private final LinkedBlockingQueue<int[]> commands = new LinkedBlockingQueue<>();
        private Parser parser;
        private Runnable onDisconnect;
        private boolean closed;
        private final Set<Integer> pcaAddresses = Set.of(0x40);

        @Override
        public void start() {}

        @Override
        public void stop() {
            closed = true;
        }

        @Override
        public void setParser(Parser parser) {
            this.parser = parser;
        }

        @Override
        public void write(byte[] bytes) {
            int[] message = new int[bytes.length];
            for (int i = 0; i < bytes.length; i++) message[i] = Byte.toUnsignedInt(bytes[i]);
            if (message[0] == 0xF0) {
                switch (message[1]) {
                    case 0x79 -> reply(0xF0, 0x79, 2, 5, 'T', 0, 0xF7);
                    case 0x6B -> capabilities();
                    case 0x6D -> reply(0xF0, 0x6E, message[2], 0, 0, 0xF7);
                    case 0x69 -> analogMapping();
                    case 0x6F -> commands.add(message);
                    case 0x76 -> i2cRequest(message);
                    default -> { }
                }
            } else if (message[0] == 0xF4 || (message[0] & 0xF0) == 0xE0) {
                commands.add(message);
            }
        }

        private void i2cRequest(int[] message) {
            int address = message[2];
            if ((message[3] & 0x18) == 0) {
                commands.add(message);
            } else if (pcaAddresses.contains(address)) {
                reply(0xF0, 0x77, address, 0, message[4], message[5], 0x20, 0, 0xF7);
            }
        }

        private void expectI2cWrite(int address, int... data) throws InterruptedException {
            expectMessage(i2cWrite(address, data));
        }

        /** Keeps streaming until the target command arrives; rate limiting may send intermediate positions first. */
        private void awaitMessage(Runnable stream, int... message) throws InterruptedException {
            long deadline = System.nanoTime() + TimeUnit.SECONDS.toNanos(3);
            while (System.nanoTime() < deadline) {
                stream.run();
                int[] actual = commands.poll(20, TimeUnit.MILLISECONDS);
                if (actual != null && Arrays.equals(message, actual)) return;
            }
            fail("Timed out waiting for " + Arrays.toString(message));
        }

        private void capabilities() {
            int[] message = new int[25];
            message[0] = 0xF0;
            message[1] = 0x6C;
            int index = 2;
            for (int pin = 0; pin < 18; pin++) {
                if (pin == 9 || pin == 17) {
                    message[index++] = 4;
                    message[index++] = 14;
                }
                message[index++] = 0x7F;
            }
            message[index] = 0xF7;
            reply(message);
        }

        private void analogMapping() {
            int[] message = new int[21];
            Arrays.fill(message, 0x7F);
            message[0] = 0xF0;
            message[1] = 0x6A;
            message[20] = 0xF7;
            reply(message);
        }

        private void reply(int... message) {
            byte[] bytes = new byte[message.length];
            for (int i = 0; i < bytes.length; i++) bytes[i] = (byte) message[i];
            parser.parse(bytes);
        }

        private void expectMessage(int... message) throws InterruptedException {
            int[] actual = commands.poll(2, TimeUnit.SECONDS);
            assertArrayEquals(message, actual, () -> Arrays.toString(actual));
        }

        private void expectIdle() throws InterruptedException {
            assertNull(commands.poll(75, TimeUnit.MILLISECONDS));
        }
    }
}
