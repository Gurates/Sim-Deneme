package rsim2.ai;

import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

import java.nio.file.Files;
import java.nio.file.Path;

import static org.junit.jupiter.api.Assertions.*;

class AiConfigTest {
    @TempDir Path dir;

    @Test void segmentedMotionIsOffByDefault() {
        assertFalse(AiConfig.load(dir.resolve("missing.json").toFile()).isSegmentedMotion());
    }

    @Test void roundTripKeepsSegmentedMotionAndOtherFields() {
        var file = dir.resolve("config.json").toFile();
        AiConfig config = new AiConfig();
        config.setProvider(AiConfig.Provider.OPENAI);
        config.setOpenAiApiKey("test-openai");
        config.setGeminiApiKey("test-gemini");
        config.setOpenAiModel("gpt-4o");
        config.setSegmentedMotion(true);
        config.save(file);

        AiConfig loaded = AiConfig.load(file);
        assertTrue(loaded.isSegmentedMotion());
        loaded.setSegmentedMotion(false);
        loaded.save(file);

        loaded = AiConfig.load(file);
        assertFalse(loaded.isSegmentedMotion());
        assertEquals(AiConfig.Provider.OPENAI, loaded.getProvider());
        assertEquals("test-openai", loaded.getOpenAiApiKey());
        assertEquals("test-gemini", loaded.getGeminiApiKey());
        assertEquals("gpt-4o", loaded.getOpenAiModel());
    }

    @Test void configWithoutTheFieldLoadsAsOff() throws Exception {
        Path file = dir.resolve("old.json");
        Files.writeString(file, "{\"provider\":\"GEMINI\",\"geminiApiKey\":\"test-gemini\",\"geminiModel\":\"gemini-2.5-flash\"}");
        AiConfig loaded = AiConfig.load(file.toFile());
        assertFalse(loaded.isSegmentedMotion());
        assertEquals("test-gemini", loaded.getGeminiApiKey());
        assertEquals("gemini-2.5-flash", loaded.getGeminiModel());
    }
}
