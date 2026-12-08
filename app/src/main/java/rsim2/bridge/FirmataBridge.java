package rsim2.bridge;

import com.fazecast.jSerialComm.SerialPort;
import org.firmata4j.Parser;
import org.firmata4j.Pin;
import org.firmata4j.firmata.FirmataDevice;
import org.firmata4j.firmata.FirmataMessageFactory;
import org.firmata4j.transport.TransportInterface;
import rsim2.scene.Joint;
import rsim2.scene.JointType;
import rsim2.scene.ServoMapping;
import rsim2.scene.ServoOutput;

import java.io.ByteArrayOutputStream;
import java.io.IOException;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.HashMap;
import java.util.HashSet;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.Set;
import java.util.TreeMap;
import java.util.concurrent.LinkedBlockingQueue;
import java.util.concurrent.TimeUnit;
import java.util.function.BiFunction;
import java.util.function.IntConsumer;

public class FirmataBridge implements RobotBridge {
    public enum ConnectionState { DISCONNECTED, CONNECTING, CONNECTED, DISCONNECTING }

    public static final int BAUD_RATE = JSerialCommTransport.BAUD_RATE;

    static final long PCA9685_PROBE_TIMEOUT_MS = 500;
    // StandardFirmata forwards I2C writes through the 32-byte Wire buffer: register + 7 channels * 4 bytes.
    private static final int PCA9685_CHANNELS_PER_WRITE = 7;

    /** Output address 0 is a board pin; anything else is the PCA9685 I2C address. */
    private record Target(int address, int pin) {}

    private record Channel(Joint joint, Target target, boolean inverted, float offset, int minUs, int maxUs) {
        int pulseUs(float simulationAngle) {
            double angle = ServoMapping.servoDegrees(offset, inverted, simulationAngle);
            if (!Double.isFinite(angle) || angle < -0.001 || angle > 180.001) {
                throw new IllegalArgumentException(String.format(Locale.ROOT,
                        "%s maps to %.2f servo degrees. Adjust its angle or offset to fit 0–180 degrees.",
                        joint.getId(), angle));
            }
            int centidegrees = (int) Math.round(Math.clamp(angle, 0, 180) * 100);
            return ServoMapping.pulseUs(centidegrees, minUs, maxUs);
        }
    }

    private record Frame(Map<String, Channel> channels, Map<Target, Integer> pulses) {}

    private final BridgeStats stats = new BridgeStats();
    private final BiFunction<String, Runnable, TransportInterface> transportFactory;
    private final LinkedBlockingQueue<Integer> i2cReplies = new LinkedBlockingQueue<>();

    private Thread worker;
    private boolean stopping;
    private Set<Integer> servoPins;
    private volatile Map<String, Channel> streamingChannels;
    private Frame pendingFrame;

    public FirmataBridge() {
        this(JSerialCommTransport::new);
    }

    FirmataBridge(BiFunction<String, Runnable, TransportInterface> transportFactory) {
        this.transportFactory = transportFactory;
    }

    public static List<String> serialPortNames() {
        return Arrays.stream(SerialPort.getCommPorts()).map(SerialPort::getSystemPortName).sorted().toList();
    }

    @Override
    public String getName() {
        return "Firmata (Arduino USB)";
    }

    @Override
    public synchronized boolean connect(String portName, int baud) {
        if (worker != null) return false;
        stats.reset();
        if (portName == null || portName.isBlank() || baud != BAUD_RATE) {
            stats.recordError("Select a serial port for StandardFirmata (57600 baud).");
            return false;
        }

        stopping = false;
        worker = new Thread(() -> runConnection(portName.strip()), "Firmata-Serial");
        worker.setDaemon(true);
        worker.start();
        return true;
    }

    @Override
    public synchronized void disconnect() {
        if (worker == null || stopping) return;
        stopping = true;
        disarm();
        if (servoPins == null) worker.interrupt();
        notifyAll();
    }

    public void close() {
        Thread connection;
        synchronized (this) {
            connection = worker;
            disconnect();
        }
        if (connection == null) return;
        try {
            connection.join(2000);
        } catch (InterruptedException error) {
            Thread.currentThread().interrupt();
        }
    }

    public synchronized ConnectionState getConnectionState() {
        if (worker == null) return ConnectionState.DISCONNECTED;
        if (stopping) return ConnectionState.DISCONNECTING;
        return servoPins == null ? ConnectionState.CONNECTING : ConnectionState.CONNECTED;
    }

    @Override
    public synchronized boolean isConnected() {
        return getConnectionState() == ConnectionState.CONNECTED;
    }

    boolean isStreaming() {
        return streamingChannels != null;
    }

    synchronized void arm(List<Joint> joints) {
        if (!isConnected()) throw new IllegalArgumentException("Connect to StandardFirmata first.");
        if (isStreaming()) return;

        Map<String, Channel> channels = readChannels(joints);
        for (Channel channel : channels.values()) {
            channel.pulseUs((float) Math.toDegrees(channel.joint().getCurrentAngleRadians()));
        }
        stats.clearLastError();
        streamingChannels = channels;
    }

    synchronized void disarm() {
        streamingChannels = null;
        pendingFrame = null;
    }

    synchronized void stopStreaming(String reason) {
        if (!isStreaming()) return;
        disarm();
        stats.recordError(reason);
    }

    private synchronized void stopStreaming(Map<String, Channel> channels, String reason) {
        if (streamingChannels == channels) stopStreaming(reason);
    }

    synchronized boolean verifyMapping(List<Joint> joints) {
        if (!isStreaming()) return false;
        try {
            if (streamingChannels.equals(readChannels(joints))) return true;
            stopStreaming("Hardware mapping changed. Check the pins and restart live sync.");
        } catch (IllegalArgumentException error) {
            stopStreaming(error.getMessage());
        }
        return false;
    }

    private Map<String, Channel> readChannels(List<Joint> joints) {
        Map<String, Channel> channels = new LinkedHashMap<>();
        Set<Target> usedTargets = new HashSet<>();
        if (joints != null) {
            for (Joint joint : joints) {
                if (joint == null || joint.getType() != JointType.REVOLUTE || joint.getPin() == -1) continue;
                int pin = joint.getPin();
                String id = joint.getId();
                boolean pca = joint.getServoOutput() == ServoOutput.PCA9685;
                if (!"SERVO_PWM".equalsIgnoreCase(joint.getMotorType()) || (!pca && !servoPins.contains(pin))) {
                    throw new IllegalArgumentException(id + " needs a PWM servo and a servo-capable board pin (set to " + pin + ").");
                }
                ServoMapping.validate(joint);
                Target target = new Target(pca ? joint.getI2cAddress() : 0, pin);
                if (!usedTargets.add(target)) {
                    throw new IllegalArgumentException(pca
                            ? String.format(Locale.ROOT, "PCA9685 0x%02X channel %d is assigned more than once.", target.address(), pin)
                            : "Arduino pin " + pin + " is assigned more than once.");
                }
                Channel channel = new Channel(joint, target, joint.isInverted(), joint.getZeroOffsetDeg(),
                        joint.getMinPulseUs(), joint.getMaxPulseUs());
                if (channels.putIfAbsent(id, channel) != null) {
                    throw new IllegalArgumentException("Duplicate joint ID: " + id);
                }
            }
        }
        if (channels.isEmpty()) {
            throw new IllegalArgumentException("Assign a PWM servo pin in Inspector > Hardware / Pin Mapping.");
        }
        return channels;
    }

    @Override
    public synchronized void sendJointPositions(Map<String, Float> simulationAngles, float timestampSeconds) {
        if (!isStreaming()) return;
        Map<Target, Integer> pulses = new LinkedHashMap<>();
        try {
            for (var entry : streamingChannels.entrySet()) {
                Float angle = simulationAngles.get(entry.getKey());
                if (angle == null) throw new IllegalArgumentException("No valid angle for " + entry.getKey() + ".");
                Channel channel = entry.getValue();
                pulses.put(channel.target(), channel.pulseUs(angle));
            }
        } catch (IllegalArgumentException error) {
            stopStreaming(error.getMessage());
            return;
        }
        pendingFrame = new Frame(streamingChannels, pulses);
        notifyAll();
    }

    @Override
    public void sendEmergencyStop() {
        disarm();
    }

    @Override
    public BridgeStats getStats() {
        return stats;
    }

    private void runConnection(String portName) {
        FirmataDevice device = null;
        TransportInterface transport = null;
        try {
            if (Thread.currentThread().isInterrupted()) return;
            transport = transportFactory.apply(portName, this::onPortDisconnected);
            device = new FirmataDevice(new I2cReplyTap(transport, i2cReplies::offer));
            device.start();
            device.ensureInitializationIsDone();

            Set<Integer> supportedPins = new HashSet<>();
            for (Pin pin : device.getPins()) {
                int number = Byte.toUnsignedInt(pin.getIndex());
                if (number < 128 && pin.getSupportedModes().contains(Pin.Mode.SERVO)) supportedPins.add(number);
            }
            synchronized (this) {
                if (stopping) return;
                servoPins = Set.copyOf(supportedPins);
            }
            writeFrames(device);
        } catch (InterruptedException error) {
            recordConnectionError("StandardFirmata did not respond on " + portName + ".");
        } catch (IOException | RuntimeException | LinkageError error) {
            recordConnectionError("Firmata on " + portName + ": " + error.getMessage());
        } finally {
            disconnect();
            Thread.interrupted();
            try {
                if (transport instanceof JSerialCommTransport serial) serial.prepareForClose();
                if (device != null) device.stop();
            } catch (IOException | RuntimeException error) {
                if (stats.getLastError().isEmpty()) stats.recordError(error.getMessage());
            } finally {
                synchronized (this) {
                    servoPins = null;
                    worker = null;
                }
            }
        }
    }

    private synchronized Frame takeFrame() throws InterruptedException {
        while (!stopping && pendingFrame == null) wait();
        if (stopping) return null;
        Frame frame = pendingFrame;
        pendingFrame = null;
        return frame;
    }

    private void writeFrames(FirmataDevice device) throws IOException, InterruptedException {
        Map<Target, Integer> sentValues = new HashMap<>();
        Set<Integer> readyBoards = new HashSet<>();
        for (Frame frame; (frame = takeFrame()) != null;) {
            int bytesSent = 0;
            Map<Integer, TreeMap<Integer, Integer>> boardWrites = new TreeMap<>();
            for (var entry : frame.pulses().entrySet()) {
                if (streamingChannels != frame.channels()) break;
                Target target = entry.getKey();
                int pulse = entry.getValue();
                Integer previous = sentValues.get(target);
                if (target.address() != 0) {
                    int ticks = ServoMapping.pca9685Ticks(pulse);
                    if (previous == null || previous != ticks) {
                        boardWrites.computeIfAbsent(target.address(), address -> new TreeMap<>()).put(target.pin(), ticks);
                    }
                    continue;
                }
                if (previous == null) {
                    byte[] mode = FirmataMessageFactory.setMode((byte) target.pin(), Pin.Mode.SERVO);
                    device.sendMessage(mode);
                    bytesSent += mode.length;
                }
                if (streamingChannels != frame.channels()) break;
                if (previous == null || previous != pulse) {
                    // Servo.write() treats values >= 544 as microseconds.
                    byte[] position = FirmataMessageFactory.setAnalogPinValue((byte) target.pin(), pulse);
                    device.sendMessage(position);
                    sentValues.put(target, pulse);
                    bytesSent += position.length;
                }
            }
            for (var board : boardWrites.entrySet()) {
                if (streamingChannels != frame.channels()) break;
                int address = board.getKey();
                if (!readyBoards.contains(address)) {
                    if (!startPca9685(device, address)) {
                        stopStreaming(frame.channels(), String.format(Locale.ROOT,
                                "No PCA9685 answered at I2C address 0x%02X. Check SDA/SCL, the board's VCC/GND and its address jumpers.",
                                address));
                        break;
                    }
                    readyBoards.add(address);
                }
                bytesSent += writePca9685(device, address, board.getValue(), sentValues);
            }
            if (bytesSent > 0) stats.recordPacketSent(bytesSent);
        }
    }

    private boolean startPca9685(FirmataDevice device, int address) throws IOException, InterruptedException {
        device.sendMessage(FirmataMessageFactory.i2cConfigRequest(0));
        i2cReplies.clear();
        device.sendMessage(FirmataMessageFactory.i2cReadRequest((byte) address, 0x00, 1, false));
        long deadline = System.nanoTime() + TimeUnit.MILLISECONDS.toNanos(PCA9685_PROBE_TIMEOUT_MS);
        Integer reply;
        do {
            reply = i2cReplies.poll(Math.max(0, deadline - System.nanoTime()), TimeUnit.NANOSECONDS);
        } while (reply != null && reply != address);
        if (reply == null) return false;

        writeRegister(device, address, 0x00, 0x10);
        writeRegister(device, address, 0xFE, ServoMapping.PCA9685_PRESCALE);
        writeRegister(device, address, 0x00, 0x20);
        return true;
    }

    private static void writeRegister(FirmataDevice device, int address, int register, int value) throws IOException {
        device.sendMessage(FirmataMessageFactory.i2cWriteRequest((byte) address, (byte) register, (byte) value));
    }

    private int writePca9685(FirmataDevice device, int address, TreeMap<Integer, Integer> ticksByChannel,
                             Map<Target, Integer> sentTicks) throws IOException {
        int bytesSent = 0;
        List<Map.Entry<Integer, Integer>> run = new ArrayList<>();
        for (var entry : ticksByChannel.entrySet()) {
            if (!run.isEmpty() && (entry.getKey() != run.getLast().getKey() + 1 || run.size() == PCA9685_CHANNELS_PER_WRITE)) {
                bytesSent += writePca9685Run(device, address, run, sentTicks);
                run.clear();
            }
            run.add(entry);
        }
        if (!run.isEmpty()) bytesSent += writePca9685Run(device, address, run, sentTicks);
        return bytesSent;
    }

    private static int writePca9685Run(FirmataDevice device, int address, List<Map.Entry<Integer, Integer>> run,
                                       Map<Target, Integer> sentTicks) throws IOException {
        byte[] data = new byte[1 + 4 * run.size()];
        data[0] = (byte) (0x06 + 4 * run.getFirst().getKey());
        for (int i = 0; i < run.size(); i++) {
            int ticks = run.get(i).getValue();
            data[3 + 4 * i] = (byte) ticks;
            data[4 + 4 * i] = (byte) (ticks >> 8);
        }
        byte[] message = FirmataMessageFactory.i2cWriteRequest((byte) address, data);
        device.sendMessage(message);
        for (var entry : run) sentTicks.put(new Target(address, entry.getKey()), entry.getValue());
        return message.length;
    }

    private synchronized void onPortDisconnected() {
        recordConnectionError("Arduino serial port disconnected.");
        disconnect();
    }

    private synchronized void recordConnectionError(String message) {
        if (!stopping) stats.recordError(message);
    }

    /**
     * firmata4j 2.3.8 throws a ClassCastException on I2C replies, so they are taken
     * out of the byte stream here and only their device address is reported.
     */
    private static final class I2cReplyTap implements TransportInterface {
        private static final int START_SYSEX = 0xF0;
        private static final int I2C_REPLY = 0x77;
        private static final int END_SYSEX = 0xF7;

        private final TransportInterface delegate;
        private final IntConsumer onReply;

        I2cReplyTap(TransportInterface delegate, IntConsumer onReply) {
            this.delegate = delegate;
            this.onReply = onReply;
        }

        @Override
        public void start() throws IOException {
            delegate.start();
        }

        @Override
        public void stop() throws IOException {
            delegate.stop();
        }

        @Override
        public void write(byte[] bytes) throws IOException {
            delegate.write(bytes);
        }

        @Override
        public void setParser(Parser parser) {
            delegate.setParser(new Parser() {
                private final ByteArrayOutputStream reply = new ByteArrayOutputStream();
                private boolean sawStart;
                private boolean inReply;

                @Override
                public void start() {
                    parser.start();
                }

                @Override
                public void stop() {
                    parser.stop();
                }

                @Override
                public synchronized void parse(byte[] bytes) {
                    ByteArrayOutputStream forward = new ByteArrayOutputStream(bytes.length + 1);
                    for (byte value : bytes) {
                        int b = Byte.toUnsignedInt(value);
                        if (inReply) {
                            if (b == END_SYSEX) {
                                inReply = false;
                                byte[] body = reply.toByteArray();
                                if (body.length >= 2) onReply.accept((body[0] & 0x7F) | ((body[1] & 0x7F) << 7));
                            } else {
                                reply.write(b);
                            }
                        } else if (sawStart) {
                            sawStart = false;
                            if (b == I2C_REPLY) {
                                inReply = true;
                                reply.reset();
                            } else {
                                forward.write(START_SYSEX);
                                forward.write(b);
                            }
                        } else if (b == START_SYSEX) {
                            sawStart = true;
                        } else {
                            forward.write(b);
                        }
                    }
                    if (forward.size() > 0) parser.parse(forward.toByteArray());
                }
            });
        }
    }
}
