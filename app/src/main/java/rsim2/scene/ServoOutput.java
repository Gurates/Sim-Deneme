package rsim2.scene;

public enum ServoOutput {
    DIRECT_PIN("Board pin"),
    PCA9685("PCA9685 driver");

    private final String label;

    ServoOutput(String label) {
        this.label = label;
    }

    public String label() {
        return label;
    }

    public static ServoOutput fromString(String value) {
        if (value != null) {
            for (ServoOutput output : values()) {
                if (output.name().equalsIgnoreCase(value)) return output;
            }
        }
        return DIRECT_PIN;
    }
}
