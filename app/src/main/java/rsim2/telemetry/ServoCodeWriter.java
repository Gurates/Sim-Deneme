package rsim2.telemetry;

import rsim2.scene.ServoMapping;

import java.util.List;
import java.util.Locale;
import java.util.StringJoiner;

final class ServoCodeWriter {
    private ServoCodeWriter() {}

    static String arduinoHeader(ServoTrajectory trajectory) {
        return "#pragma once\n" + arduinoData(trajectory);
    }

    static String arduinoSketch(ServoTrajectory trajectory) {
        List<ServoTrajectory.Channel> channels = trajectory.channels();
        boolean direct = channels.stream().anyMatch(channel -> !channel.pca9685());
        boolean pca = channels.stream().anyMatch(ServoTrajectory.Channel::pca9685);
        long directCount = channels.stream().filter(channel -> !channel.pca9685()).count();

        StringBuilder code = new StringBuilder(arduinoData(trajectory));
        if (direct) {
            code.append("#include <Servo.h>\n");
        }
        if (pca) {
            code.append("#include <Wire.h>\n");
        }
        code.append('\n');
        if (direct) {
            code.append("constexpr size_t DIRECT_SERVOS = ").append(directCount).append(";\n");
            code.append("#ifdef MAX_SERVOS\nstatic_assert(DIRECT_SERVOS <= MAX_SERVOS, \"Too many servos for this board\");\n#endif\n");
            var outputs = new StringJoiner(", ", "constexpr uint8_t SERVO_OUTPUT[TRAJECTORY_JOINTS] = { ", " };\n");
            int next = 0;
            for (var channel : channels) outputs.add(channel.pca9685() ? "0xFF" : Integer.toString(next++));
            code.append(outputs);
        }
        for (int i = 0; i < channels.size(); i++) {
            String servo = "SERVOS[" + i + "]";
            if (channels.get(i).pca9685()) {
                code.append("static_assert(").append(servo).append(".pin < 16 && ").append(servo).append(".minUs < ")
                        .append(servo).append(".maxUs, \"Invalid PCA9685 channel or pulse range\");\n");
            } else {
                code.append("#ifdef NUM_DIGITAL_PINS\nstatic_assert(").append(servo)
                        .append(".pin < NUM_DIGITAL_PINS, \"Invalid servo pin for this board\");\n#endif\n");
                code.append("static_assert(").append(servo).append(".minUs >= MIN_PULSE_WIDTH && ").append(servo)
                        .append(".maxUs <= MAX_PULSE_WIDTH && ").append(servo).append(".minUs < ").append(servo)
                        .append(".maxUs, \"Invalid servo pulse range\");\n");
            }
        }
        code.append("constexpr uint32_t MAX_LATENESS_US = ").append(ServoTrajectory.MAX_LATENESS_US).append(";\n\n");

        if (direct) code.append("Servo outputs[DIRECT_SERVOS];\n");
        if (pca) {
            var boards = new StringJoiner(", ", "constexpr uint8_t PCA9685_BOARDS[] = { ", " };\n");
            channels.stream().filter(ServoTrajectory.Channel::pca9685).map(ServoTrajectory.Channel::address)
                    .distinct().sorted().forEach(address -> boards.add(String.format(Locale.ROOT, "0x%02X", address)));
            code.append(boards);
            code.append("constexpr uint8_t PCA9685_PRESCALE = ").append(ServoMapping.PCA9685_PRESCALE)
                    .append("; // 50 Hz at 25 MHz\n\n");
            code.append("""
                    void pcaWrite(uint8_t address, uint8_t reg, uint8_t value) {
                        Wire.beginTransmission(address);
                        Wire.write(reg);
                        Wire.write(value);
                        Wire.endTransmission();
                    }

                    bool pcaBegin(uint8_t address) {
                        Wire.beginTransmission(address);
                        if (Wire.endTransmission() != 0) return false;
                        pcaWrite(address, 0x00, 0x10); // MODE1: sleep before changing the prescaler
                        pcaWrite(address, 0xFE, PCA9685_PRESCALE);
                        pcaWrite(address, 0x00, 0x20); // MODE1: wake, register auto-increment
                        delayMicroseconds(500);
                        return true;
                    }

                    void pcaSetPulse(uint8_t address, uint8_t channel, uint16_t us) {
                        const uint16_t ticks = ((uint32_t)us * 25 + 61) / 122;
                        Wire.beginTransmission(address);
                        Wire.write(0x06 + 4 * channel);
                        Wire.write(0);
                        Wire.write(0);
                        Wire.write(ticks & 0xFF);
                        Wire.write(ticks >> 8);
                        Wire.endTransmission();
                    }

                    """);
        }

        code.append("""
                bool playEnabled = false;

                void writeTarget(uint32_t frame, size_t joint) {
                    const uint16_t angle = pgm_read_word(&TRAJECTORY_DATA[frame][joint]);
                    const auto& cfg = SERVOS[joint];
                    const uint32_t span = cfg.maxUs - cfg.minUs;
                    const uint16_t us = cfg.minUs + (span * angle + 9000) / 18000;
                """);
        if (direct && pca) {
            code.append("    if (cfg.driver == DIRECT_PIN) outputs[SERVO_OUTPUT[joint]].writeMicroseconds(us);\n");
            code.append("    else pcaSetPulse(cfg.driver, cfg.pin, us);\n");
        } else if (direct) {
            code.append("    outputs[SERVO_OUTPUT[joint]].writeMicroseconds(us);\n");
        } else {
            code.append("    pcaSetPulse(cfg.driver, cfg.pin, us);\n");
        }
        code.append("""
                }

                bool playTrajectory() {
                    const uint32_t start = micros();
                    for (uint32_t frame = 0; frame < TRAJECTORY_FRAMES; ++frame) {
                        const uint32_t deadline = pgm_read_dword(&TRAJECTORY_TIME_US[frame]);
                        uint32_t elapsed;
                        while ((elapsed = (uint32_t)(micros() - start)) < deadline) {
                            delayMicroseconds(50);
                        }
                        if (elapsed - deadline > MAX_LATENESS_US) return false;
                        for (size_t joint = 0; joint < TRAJECTORY_JOINTS; ++joint) writeTarget(frame, joint);
                    }
                    return true;
                }

                void setup() {
                """);
        if (pca) {
            code.append("""
                        Wire.begin();
                        Wire.setClock(400000);
                        for (uint8_t address : PCA9685_BOARDS) {
                            if (!pcaBegin(address)) {
                                Serial.begin(115200);
                                Serial.print(F("PCA9685 not found at 0x"));
                                Serial.println(address, HEX);
                                return;
                            }
                        }
                    """);
        }
        code.append("    for (size_t joint = 0; joint < TRAJECTORY_JOINTS; ++joint) {\n");
        if (direct && pca) {
            code.append("        if (SERVOS[joint].driver == DIRECT_PIN) outputs[SERVO_OUTPUT[joint]].attach(SERVOS[joint].pin);\n");
        } else if (direct) {
            code.append("        outputs[SERVO_OUTPUT[joint]].attach(SERVOS[joint].pin);\n");
        }
        return code.append("""
                        writeTarget(0, joint);
                    }
                    delay(1000); // Let the servos reach the starting pose before starting the clock.
                    playEnabled = true;
                }

                void loop() {
                    if (playEnabled) playEnabled = playTrajectory() && TRAJECTORY_LOOP;
                }
                """).toString();
    }

    private static String arduinoData(ServoTrajectory trajectory) {
        StringBuilder code = new StringBuilder();
        describe(code, "//", trajectory);
        code.append("#include <Arduino.h>\n\n");
        code.append("#define RSIM2_SERVO_FORMAT 2\n");
        code.append("constexpr uint32_t TRAJECTORY_FRAMES = ").append(trajectory.samples().size()).append(";\n");
        code.append("constexpr size_t TRAJECTORY_JOINTS = ").append(trajectory.channels().size()).append(";\n");
        code.append("constexpr bool TRAJECTORY_LOOP = ").append(trajectory.loop()).append(";\n\n");
        code.append("constexpr uint8_t DIRECT_PIN = 0; // driver value for a servo wired to a board pin\n");
        code.append("struct ServoChannel { uint8_t driver; uint8_t pin; uint16_t minUs; uint16_t maxUs; };\n");
        code.append("constexpr ServoChannel SERVOS[TRAJECTORY_JOINTS] = {\n");
        for (var channel : trajectory.channels()) {
            String driver = channel.pca9685() ? String.format(Locale.ROOT, "0x%02X", channel.address()) : "DIRECT_PIN";
            code.append("    { ").append(driver).append(", ").append(channel.pin()).append(", ").append(channel.minUs())
                    .append(", ").append(channel.maxUs()).append(" }, // ").append(comment(channel.id())).append('\n');
        }
        code.append("};\n\nconst uint32_t TRAJECTORY_TIME_US[TRAJECTORY_FRAMES] PROGMEM = {\n");
        for (int i = 0; i < trajectory.samples().size(); i++) {
            if (i % 10 == 0) code.append("    ");
            code.append(trajectory.samples().get(i).timeUs()).append(i % 10 == 9 ? ",\n" : ", ");
        }
        if (trajectory.samples().size() % 10 != 0) code.append('\n');
        code.append("};\n\nconst uint16_t TRAJECTORY_DATA[TRAJECTORY_FRAMES][TRAJECTORY_JOINTS] PROGMEM = {\n");
        for (var sample : trajectory.samples()) {
            var row = new StringJoiner(", ", "    { ", " },\n");
            for (int value : sample.centidegrees()) row.add(Integer.toString(value));
            code.append(row);
        }
        return code.append("};\n\n").toString();
    }

    static String python(ServoTrajectory trajectory) {
        for (var channel : trajectory.channels()) {
            if (!channel.pca9685() && channel.pin() > 27) {
                throw new IllegalArgumentException(channel.id() + " requires a Raspberry Pi BCM GPIO (0–27) or a PCA9685 channel.");
            }
        }
        StringBuilder code = new StringBuilder("#!/usr/bin/env python3\n");
        describe(code, "#", trajectory);
        code.append("import time\n\n");
        code.append("TRAJECTORY_LOOP = ").append(trajectory.loop() ? "True" : "False").append('\n');
        code.append("MAX_LATENESS_US = ").append(ServoTrajectory.MAX_LATENESS_US).append("\n\n");
        code.append("# (PCA9685 I2C address or None for a GPIO pin, pin/channel, min pulse us, max pulse us)\n");
        code.append("SERVOS = (\n");
        for (var channel : trajectory.channels()) {
            String driver = channel.pca9685() ? String.format(Locale.ROOT, "0x%02X", channel.address()) : "None";
            code.append("    (").append(driver).append(", ").append(channel.pin()).append(", ").append(channel.minUs())
                    .append(", ").append(channel.maxUs()).append("),  # ").append(comment(channel.id())).append('\n');
        }
        code.append(")\n\nTRAJECTORY = (\n");
        for (var sample : trajectory.samples()) {
            var targets = new StringJoiner(", ", "(", ",)");
            for (int value : sample.centidegrees()) targets.add(Integer.toString(value));
            code.append("    (").append(sample.timeUs()).append(", ").append(targets).append("),\n");
        }
        return code.append("""
                )

                def valid(address, pin, low, high):
                    if address is None:
                        return 0 <= pin < 28 and 544 <= low < high <= 2400
                    return 0x40 <= address <= 0x7F and 0 <= pin < 16 and 400 <= low < high <= 2600

                def setup_servos(outputs):
                    targets = [(address, pin) for address, pin, _, _ in SERVOS]
                    if len(set(targets)) != len(targets) or not all(valid(*config) for config in SERVOS):
                        raise ValueError("Invalid or duplicate GPIO pin / PCA9685 channel or pulse range")
                    kits = {}
                    for (address, pin, low, high), angle in zip(SERVOS, TRAJECTORY[0][1]):
                        if address is None:
                            from gpiozero import AngularServo
                            outputs.append(AngularServo(pin, min_angle=0, max_angle=180, initial_angle=angle / 100,
                                                        min_pulse_width=low / 1_000_000, max_pulse_width=high / 1_000_000))
                            continue
                        if address not in kits:
                            from adafruit_servokit import ServoKit
                            kits[address] = ServoKit(channels=16, address=address, frequency=50)
                        servo = kits[address].servo[pin]
                        outputs.append(servo)
                        servo.set_pulse_width_range(low, high)
                        servo.angle = angle / 100

                def play_trajectory(outputs):
                    start = time.monotonic_ns()
                    for offset_us, angles in TRAJECTORY:
                        deadline = start + offset_us * 1000
                        now = time.monotonic_ns()
                        while now < deadline:
                            time.sleep((deadline - now) / 1_000_000_000)
                            now = time.monotonic_ns()
                        if now - deadline > MAX_LATENESS_US * 1000:
                            return False
                        for servo, angle in zip(outputs, angles):
                            servo.angle = angle / 100
                    return True

                def main():
                    outputs = []
                    try:
                        setup_servos(outputs)
                        time.sleep(1)
                        while True:
                            if not play_trajectory(outputs):
                                print("Playback stopped: timing overrun. Holding the last pose.", flush=True)
                                break
                            if not TRAJECTORY_LOOP:
                                print("Playback complete. Holding the final pose.", flush=True)
                                break
                        while True:
                            time.sleep(1)
                    except KeyboardInterrupt:
                        pass
                    finally:
                        for servo in outputs:
                            if hasattr(servo, "close"):
                                servo.close()
                            else:
                                servo.angle = None

                if __name__ == "__main__":
                    main()
                """).toString();
    }

    private static void describe(StringBuilder code, String prefix, ServoTrajectory trajectory) {
        code.append(prefix).append(" RSim2 PWM servo trajectory: ").append(comment(trajectory.name())).append('\n');
        code.append(prefix).append(" Absolute times in us; targets in hundredths of a calibrated servo degree.\n");
        code.append(prefix).append(" Servo channel calibration: pin, minimum pulse (us), maximum pulse (us).\n");
        if (trajectory.hasSceneEvents()) {
            code.append(prefix).append(" Joint motion only. Scene object capture/release events are not hardware commands.\n");
        }
        code.append('\n');
    }

    private static String comment(String value) {
        return value.replaceAll("[\\p{Cntrl}\\p{Zl}\\p{Zp}\\\\]", " ");
    }
}
