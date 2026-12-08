package rsim2.scene;

import java.util.List;
import java.util.Locale;

/** Simulation angle to servo pulse conversion shared by live sync and code export. */
public final class ServoMapping {
    public static final int DEFAULT_MIN_PULSE_US = 544;
    public static final int DEFAULT_MAX_PULSE_US = 2400;
    public static final int DIRECT_MIN_PULSE_US = 544;
    public static final int DIRECT_MAX_PULSE_US = 2400;
    public static final int PCA9685_MIN_PULSE_US = 400;
    public static final int PCA9685_MAX_PULSE_US = 2600;
    public static final int PCA9685_DEFAULT_ADDRESS = 0x40;
    public static final int PCA9685_CHANNELS = 16;
    // 25 MHz / (4096 * (121 + 1)) = 50 Hz
    public static final int PCA9685_PRESCALE = 121;

    private ServoMapping() {}

    public static double servoDegrees(Joint joint, double simulationDegrees) {
        return servoDegrees(joint.getZeroOffsetDeg(), joint.isInverted(), simulationDegrees);
    }

    public static double servoDegrees(double offsetDegrees, boolean inverted, double simulationDegrees) {
        return 90.0 + offsetDegrees + (inverted ? -simulationDegrees : simulationDegrees);
    }

    public static int pulseUs(int centidegrees, int minUs, int maxUs) {
        return minUs + ((maxUs - minUs) * centidegrees + 9000) / 18000;
    }

    public static int pca9685Ticks(int pulseUs) {
        return (pulseUs * 25 + 61) / 122;
    }

    public static void validate(Joint joint) {
        validate(joint.getId(), joint.getServoOutput(), joint.getI2cAddress(), joint.getPin(),
                joint.getMinPulseUs(), joint.getMaxPulseUs());
    }

    public static void validate(String id, ServoOutput output, int address, int pin, int min, int max) {
        if (output == ServoOutput.PCA9685) {
            if (address < 0x40 || address > 0x7F || address == 0x70) {
                throw new IllegalArgumentException(String.format(Locale.ROOT,
                        "%s uses I2C address 0x%02X. PCA9685 boards use 0x40–0x7F (0x70 is reserved).", id, address));
            }
            if (pin < 0 || pin >= PCA9685_CHANNELS) {
                throw new IllegalArgumentException(id + " needs a PCA9685 channel from 0 to 15.");
            }
            checkPulse(id, min, max, PCA9685_MIN_PULSE_US, PCA9685_MAX_PULSE_US);
        } else {
            checkPulse(id, min, max, DIRECT_MIN_PULSE_US, DIRECT_MAX_PULSE_US);
        }
    }

    /** The wiring shared by every movable joint, or null when the robot mixes pins and driver boards. */
    public static ServoOutput robotOutput(List<Joint> joints) {
        ServoOutput shared = null;
        for (Joint joint : movable(joints)) {
            if (shared == null) shared = joint.getServoOutput();
            else if (shared != joint.getServoOutput()) return null;
        }
        return shared != null ? shared : ServoOutput.DIRECT_PIN;
    }

    /** The driver address shared by the robot's PCA9685 joints, or -1 when they use several boards. */
    public static int robotI2cAddress(List<Joint> joints) {
        int shared = -1;
        for (Joint joint : movable(joints)) {
            if (joint.getServoOutput() != ServoOutput.PCA9685) continue;
            if (shared == -1) shared = joint.getI2cAddress();
            else if (shared != joint.getI2cAddress()) return -1;
        }
        return shared;
    }

    public static void applyToRobot(List<Joint> joints, ServoOutput output, int i2cAddress) {
        for (Joint joint : movable(joints)) {
            joint.setServoOutput(output);
            if (output == ServoOutput.PCA9685) joint.setI2cAddress(i2cAddress);
        }
    }

    private static List<Joint> movable(List<Joint> joints) {
        if (joints == null) return List.of();
        return joints.stream().filter(joint -> joint != null && joint.getType() != JointType.FIXED).toList();
    }

    public static String describe(Joint joint) {
        if (joint.getServoOutput() == ServoOutput.PCA9685) {
            return String.format(Locale.ROOT, "PCA9685 0x%02X channel %d", joint.getI2cAddress(), joint.getPin());
        }
        return "pin " + joint.getPin();
    }

    private static void checkPulse(String id, int min, int max, int lowest, int highest) {
        if (min < lowest || max > highest || min >= max) {
            throw new IllegalArgumentException(String.format(Locale.ROOT,
                    "%s has pulse range %d–%d us. Use %d–%d us with minimum below maximum.", id, min, max, lowest, highest));
        }
    }
}
