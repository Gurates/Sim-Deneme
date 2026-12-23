package rsim2.ui;

import imgui.ImGui;
import imgui.flag.ImGuiCol;
import imgui.flag.ImGuiCond;
import imgui.flag.ImGuiInputTextFlags;
import imgui.flag.ImGuiTreeNodeFlags;
import imgui.flag.ImGuiWindowFlags;
import imgui.type.ImBoolean;
import imgui.type.ImInt;
import imgui.type.ImString;
import rsim2.ai.AiActionExecutor;
import rsim2.ai.AiConfig;
import rsim2.ai.AiService;
import rsim2.ai.RobotContextBuilder;
import rsim2.ai.GraspLiftCoordinator;
import rsim2.collision.CollisionWorld;
import rsim2.core.Engine;
import rsim2.editor.SelectionManager;
import rsim2.motion.MotionPlayer;
import rsim2.motion.MotionSequence;
import rsim2.scene.Joint;
import rsim2.scene.SceneNode;
import rsim2.scene.ObjectInteractionController;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.concurrent.ConcurrentLinkedQueue;

public class AIPanel {
    private boolean visible = false;
    private final ImBoolean isOpen = new ImBoolean(false);
    private boolean showSettings = false;
    private boolean showPassword = false;
    private boolean isLoading = false;

    private Engine engine;
    private SceneNode rootNode;
    private SelectionManager selectionManager;
    private List<Joint> joints;
    private MotionPlayer motionPlayer;
    private CollisionWorld collisionWorld;
    private ObjectInteractionController interactions = new ObjectInteractionController();

    public ObjectInteractionController getObjectInteractions() { return interactions; }
    private final GraspLiftCoordinator graspLift = new GraspLiftCoordinator();
    private long requestGeneration;
    private MotionSequence trackedMotion;
    private long trackedStop;
    private long trackedSeek;
    private final ConcurrentLinkedQueue<Runnable> pendingResponses = new ConcurrentLinkedQueue<>();

    private final AiConfig config;
    private final AiService aiService;

    private final ImString promptInput = new ImString(512);
    private final ImString geminiKeyInput = new ImString(256);
    private final ImString openAiKeyInput = new ImString(256);
    private final ImInt selectedProviderIdx = new ImInt(0);
    private final ImInt selectedModelIdx = new ImInt(0);

    private final List<ChatMessage> chatHistory = Collections.synchronizedList(new ArrayList<>());

    private static final String[] GEMINI_MODELS = { "gemini-3.6-flash", "gemini-2.5-flash", "gemini-1.5-flash", "gemini-1.5-pro" };
    private static final String[] OPENAI_MODELS = { "gpt-4o-mini", "gpt-4o", "gpt-3.5-turbo" };

    public static class ChatMessage {
        public String sender;
        public String text;
        public boolean isError;

        public ChatMessage(String sender, String text, boolean isError) {
            this.sender = sender;
            this.text = text;
            this.isError = isError;
        }
    }

    public AIPanel() {
        this(null, null, null, null, null);
    }

    public AIPanel(Engine engine, SceneNode rootNode, SelectionManager selectionManager, List<Joint> joints) {
        this(engine, rootNode, selectionManager, joints, null);
    }

    public AIPanel(Engine engine, SceneNode rootNode, SelectionManager selectionManager, List<Joint> joints, MotionPlayer motionPlayer) {
        this(engine, rootNode, selectionManager, joints, motionPlayer, null);
    }

    public AIPanel(Engine engine, SceneNode rootNode, SelectionManager selectionManager, List<Joint> joints, MotionPlayer motionPlayer, CollisionWorld collisionWorld) {
        this.engine = engine;
        this.rootNode = rootNode;
        this.selectionManager = selectionManager;
        this.joints = joints != null ? joints : new ArrayList<>();
        this.motionPlayer = motionPlayer != null ? motionPlayer : new MotionPlayer();
        this.collisionWorld = collisionWorld;

        this.config = AiConfig.load();
        this.aiService = new AiService();

        this.geminiKeyInput.set(config.getGeminiApiKey());
        this.openAiKeyInput.set(config.getOpenAiApiKey());
        this.selectedProviderIdx.set(config.getProvider() == AiConfig.Provider.GEMINI ? 0 : 1);

        syncModelIndexFromConfig();

        if (config.getActiveApiKey().isEmpty()) {
            chatHistory.add(new ChatMessage("System", "No API Key entered yet. Please click the 'Settings' button above to configure your Google Gemini or OpenAI API key.", false));
        }
    }

    public AiConfig getConfig() {
        return config;
    }

    public void setCollisionWorld(CollisionWorld collisionWorld) {
        this.collisionWorld = collisionWorld;
    }

    public CollisionWorld getCollisionWorld() {
        return collisionWorld;
    }

    private void syncModelIndexFromConfig() {
        if (config.getProvider() == AiConfig.Provider.GEMINI) {
            String m = config.getGeminiModel();
            for (int i = 0; i < GEMINI_MODELS.length; i++) {
                if (GEMINI_MODELS[i].equalsIgnoreCase(m)) {
                    selectedModelIdx.set(i);
                    return;
                }
            }
            selectedModelIdx.set(0);
        } else {
            String m = config.getOpenAiModel();
            for (int i = 0; i < OPENAI_MODELS.length; i++) {
                if (OPENAI_MODELS[i].equalsIgnoreCase(m)) {
                    selectedModelIdx.set(i);
                    return;
                }
            }
            selectedModelIdx.set(0);
        }
    }

    public void setEngine(Engine engine) {
        this.engine = engine;
    }

    public void setRootNode(SceneNode rootNode) {
        if (this.rootNode != rootNode) {
            trackedMotion = null;
            graspLift.cancel("scene changed");
            interactions = new ObjectInteractionController();
            requestGeneration++;
        }
        this.rootNode = rootNode;
    }


    public void update(float deltaTime) {
        if (trackedMotion != null) {
            if (motionPlayer.getSequence() != trackedMotion || trackedStop != motionPlayer.getStopGeneration()
                    || trackedSeek != motionPlayer.getSeekGeneration()) {
                trackedMotion = null;
            } else if (!motionPlayer.isPlaying() && motionPlayer.getCurrentTime() >= trackedMotion.getDurationSeconds()) {
                reportMotionStatus("[Motion completed] " + trackedMotion.getName(), false);
                trackedMotion = null;
            }
        }
        Runnable response;
        while ((response = pendingResponses.poll()) != null) {
            try {
                response.run();
            } catch (RuntimeException error) {
                interactions.cancelPending();
                graspLift.cancel("command could not be applied");
                reportAiError("Could not apply AI response", error);
            }
        }
        var safety = rsim2.bridge.BridgeManager.getInstance().getSafetyFilter();
        String interrupted = graspLift.cancelIfInterrupted(rootNode, safety.isEmergencyStopActive());
        if (interrupted != null) chatHistory.add(new ChatMessage("System", interrupted, false));
        String event = interactions.update(deltaTime, rootNode, safety.isEmergencyStopActive());
        if (event != null) {
            chatHistory.add(new ChatMessage("System", event, false));
            if (engine != null) engine.autoSaveProject();
        }
        String taskEvent = graspLift.update(rootNode, safety.isEmergencyStopActive(), event);
        if (taskEvent != null) {
            chatHistory.add(new ChatMessage("System", taskEvent, false));
            if (engine != null) engine.autoSaveProject();
        }
    }

    public void onMotionBlocked(String reason) {
        trackedMotion = null;
        requestGeneration++;
        graspLift.cancel("motion blocked: " + reason);
        interactions.cancelPending();
        chatHistory.add(new ChatMessage("System", "Motion stopped before collision: " + reason, false));
    }

    public void reportMotionStatus(String message, boolean error) {
        chatHistory.add(new ChatMessage("System", message, error));
    }

    public boolean hasActiveInteraction() {
        return graspLift.isActive() || interactions.hasPendingGrasp();
    }


    public void onExternalControl() {
        trackedMotion = null;
        requestGeneration++;
        pendingResponses.clear();
        isLoading = false;
        interactions.cancelPending();
        graspLift.cancel("external MCP control");
    }

    private void reportAiError(String operation, RuntimeException error) {
        error.printStackTrace();
        chatHistory.add(new ChatMessage("AI", operation + ": " + error.getMessage(), true));
        isLoading = false;
    }

    public void setSelectionManager(SelectionManager selectionManager) {
        this.selectionManager = selectionManager;
    }

    public void setJoints(List<Joint> joints) {
        this.joints = joints != null ? joints : new ArrayList<>();
    }

    public void setMotionPlayer(MotionPlayer motionPlayer) {
        this.motionPlayer = motionPlayer != null ? motionPlayer : new MotionPlayer();
    }

    public MotionPlayer getMotionPlayer() {
        return motionPlayer;
    }

    public boolean isVisible() {
        return visible;
    }

    public void setVisible(boolean visible) {
        this.visible = visible;
        this.isOpen.set(visible);
    }

    public void toggleVisible() {
        setVisible(!visible);
    }

    public void render() {
        if (!visible) {
            return;
        }

        float displayWidth = ImGui.getIO().getDisplaySizeX();
        float displayHeight = ImGui.getIO().getDisplaySizeY();
        float panelWidth = 430.0f;
        float panelHeight = 520.0f;

        ImGui.setNextWindowPos(displayWidth - 320.0f - panelWidth - 20.0f, 50.0f, ImGuiCond.FirstUseEver);
        ImGui.setNextWindowSize(panelWidth, panelHeight, ImGuiCond.FirstUseEver);

        isOpen.set(visible);
        if (ImGui.begin("AI Assistant", isOpen, ImGuiWindowFlags.None)) {

            ImGui.textColored(0.2f, 0.7f, 1.0f, 1.0f, "[AI] " + config.getProvider().getDisplayName());
            ImGui.sameLine();
            ImGui.textDisabled("(" + config.getActiveModel() + ")");

            ImGui.sameLine(ImGui.getWindowWidth() - 145.0f);
            if (showSettings) {
                ImGui.pushStyleColor(ImGuiCol.Button, 0.2f, 0.6f, 0.9f, 1.0f);
                if (ImGui.smallButton("Settings")) {
                    showSettings = false;
                }
                ImGui.popStyleColor();
            } else {
                if (ImGui.smallButton("Settings")) {
                    showSettings = true;
                }
            }

            ImGui.sameLine();
            if (ImGui.smallButton("Clear")) {
                chatHistory.clear();
            }

            ImGui.separator();
            ImGui.spacing();

            if (showSettings) {
                renderSettingsSection();
                ImGui.separator();
                ImGui.spacing();
            }

            float footerHeight = 44.0f;
            ImGui.beginChild("ChatScrollRegion", 0.0f, -footerHeight, true);

            synchronized (chatHistory) {
                for (ChatMessage msg : chatHistory) {
                    if (msg == null || msg.text == null) continue;
                    if ("User".equals(msg.sender)) {
                        ImGui.textColored(0.2f, 0.85f, 0.4f, 1.0f, "You:");
                        ImGui.sameLine();
                        renderSafeWrappedText(msg.text);
                    } else if ("System".equals(msg.sender)) {
                        if (msg.isError) renderSafeColoredWrappedText(1.0f, 0.4f, 0.4f, 1.0f, msg.text);
                        else renderSafeWrappedText(msg.text);
                    } else {
                        if (msg.isError) {
                            ImGui.textColored(1.0f, 0.35f, 0.35f, 1.0f, "[Error]");
                            ImGui.sameLine();
                            renderSafeColoredWrappedText(1.0f, 0.4f, 0.4f, 1.0f, msg.text);
                        } else {
                            ImGui.textColored(0.2f, 0.65f, 1.0f, 1.0f, "AI:");
                            ImGui.sameLine();
                            renderSafeWrappedText(msg.text);
                        }
                    }
                    ImGui.spacing();
                }
            }

            if (isLoading) {
                ImGui.textColored(0.7f, 0.7f, 0.7f, 1.0f, "AI is thinking & planning motion...");
            }

            if (ImGui.getScrollY() >= ImGui.getScrollMaxY()) {
                ImGui.setScrollHereY(1.0f);
            }

            ImGui.endChild();

            ImGui.spacing();

            ImGui.beginDisabled(isLoading);

            ImGui.pushItemWidth(-75.0f);
            boolean enterPressed = ImGui.inputText("##promptInput", promptInput,
                    ImGuiInputTextFlags.EnterReturnsTrue);
            ImGui.popItemWidth();

            ImGui.sameLine();
            boolean sendClicked = ImGui.button(isLoading ? "..." : "Send", 65.0f, 26.0f);

            ImGui.endDisabled();

            if ((enterPressed || sendClicked) && !isLoading) {
                String input = promptInput.get().trim();
                if (!input.isEmpty()) {
                    sendMessage(input);
                    promptInput.set("");
                }
            }
        }
        ImGui.end();

        if (!isOpen.get()) {
            visible = false;
        }
    }

    private void renderSafeWrappedText(String text) {
        if (text == null) return;
        ImGui.pushTextWrapPos(0.0f);
        ImGui.textUnformatted(text);
        ImGui.popTextWrapPos();
    }

    private void renderSafeColoredWrappedText(float r, float g, float b, float a, String text) {
        if (text == null) return;
        ImGui.pushStyleColor(ImGuiCol.Text, r, g, b, a);
        ImGui.pushTextWrapPos(0.0f);
        ImGui.textUnformatted(text);
        ImGui.popTextWrapPos();
        ImGui.popStyleColor();
    }

    private void renderSettingsSection() {
        if (ImGui.collapsingHeader("API & Model Settings", ImGuiTreeNodeFlags.DefaultOpen)) {
            ImGui.text("AI Provider:");
            ImGui.sameLine(130.0f);
            if (ImGui.radioButton("Google Gemini", selectedProviderIdx, 0)) {
                config.setProvider(AiConfig.Provider.GEMINI);
                syncModelIndexFromConfig();
                config.save();
            }
            ImGui.sameLine();
            if (ImGui.radioButton("OpenAI", selectedProviderIdx, 1)) {
                config.setProvider(AiConfig.Provider.OPENAI);
                syncModelIndexFromConfig();
                config.save();
            }

            ImGui.spacing();

            if (config.getProvider() == AiConfig.Provider.GEMINI) {
                ImGui.text("Gemini API Key:");
                ImGui.setNextItemWidth(-1.0f);
                int flags = showPassword ? ImGuiInputTextFlags.None : ImGuiInputTextFlags.Password;
                if (ImGui.inputText("##geminiKey", geminiKeyInput, flags)) {
                    config.setGeminiApiKey(geminiKeyInput.get());
                    config.save();
                }

                ImGui.spacing();
                ImGui.text("Model Selection:");
                ImGui.setNextItemWidth(-1.0f);
                if (ImGui.combo("##geminiModel", selectedModelIdx, GEMINI_MODELS)) {
                    config.setGeminiModel(GEMINI_MODELS[selectedModelIdx.get()]);
                    config.save();
                }
                ImGui.textDisabled("Recommended: gemini-3.6-flash");
            } else {
                ImGui.text("OpenAI API Key:");
                ImGui.setNextItemWidth(-1.0f);
                int flags = showPassword ? ImGuiInputTextFlags.None : ImGuiInputTextFlags.Password;
                if (ImGui.inputText("##openaiKey", openAiKeyInput, flags)) {
                    config.setOpenAiApiKey(openAiKeyInput.get());
                    config.save();
                }

                ImGui.spacing();
                ImGui.text("Model Selection:");
                ImGui.setNextItemWidth(-1.0f);
                if (ImGui.combo("##openaiModel", selectedModelIdx, OPENAI_MODELS)) {
                    config.setOpenAiModel(OPENAI_MODELS[selectedModelIdx.get()]);
                    config.save();
                }
                ImGui.textDisabled("Recommended: gpt-4o-mini");
            }

            ImGui.spacing();
            ImBoolean showPassBool = new ImBoolean(showPassword);
            if (ImGui.checkbox("Show API Key", showPassBool)) {
                showPassword = showPassBool.get();
            }

            ImGui.sameLine(ImGui.getWindowWidth() - 110.0f);
            if (ImGui.button("Save", 90.0f, 22.0f)) {
                config.save();
                chatHistory.add(new ChatMessage("System", "Settings saved (" + config.getProvider().getDisplayName()
                        + " - " + config.getActiveModel() + ")", false));
            }
        }
    }

    private void sendMessage(String userPrompt) {
        chatHistory.add(new ChatMessage("User", userPrompt, false));
        String control = userPrompt.trim().toLowerCase(java.util.Locale.forLanguageTag("tr-TR"));
        if (java.util.Set.of("başla", "başlat", "devam", "devam et", "play", "start").contains(control)) {
            try {
                if (!motionPlayer.hasSequence()) throw new IllegalArgumentException("No motion is loaded.");
                if (engine == null) motionPlayer.play();
                else engine.playMotion();
                chatHistory.add(new ChatMessage("System", "Playing: " + motionPlayer.getSequence().getName(), false));
            } catch (IllegalArgumentException error) {
                reportMotionStatus(error.getMessage(), true);
            }
            return;
        }
        if (java.util.Set.of("duraklat", "pause").contains(control)) {
            if (engine == null) motionPlayer.pause();
            else engine.pauseMotion();
            return;
        }
        if (java.util.Set.of("dur", "durdur", "stop").contains(control)) {
            requestGeneration++;
            String cancelled = graspLift.cancel("stop requested");
            if (cancelled != null) chatHistory.add(new ChatMessage("System", cancelled, false));
            interactions.cancelPending();
            motionPlayer.stop();
            return;
        }
        isLoading = true;

        requestResponse(userPrompt, false);
    }

    private void requestResponse(String userPrompt, boolean commandRetry) {
        requestResponse(userPrompt, commandRetry, null);
    }

    private void requestResponse(String userPrompt, boolean commandRetry, String preview) {

        String systemContext;
        try {
            systemContext = buildRobotSystemContext();
            if (preview != null) systemContext += "\nLocal direct-approach preview for this request: " + preview
                    + "\nUse these observations to answer the original request. Only move if the user requested execution. "
                    + "For the nearest reachable candidate, compare initial distances among reachable results. Do not request another preview.";
        } catch (RuntimeException error) {
            reportAiError("Could not read scene for AI request", error);
            return;
        }
        SceneNode requestedRoot = rootNode;
        long requestedGeneration = requestGeneration;
        long requestedStop = motionPlayer.getStopGeneration();

        aiService.sendMessageAsync(config, userPrompt, systemContext, new AiService.ResponseCallback() {
            @Override
            public void onSuccess(String responseText) {
                pendingResponses.add(() -> {
                    if (rootNode != requestedRoot || requestedGeneration != requestGeneration
                            || requestedStop != motionPlayer.getStopGeneration()) {
                        chatHistory.add(new ChatMessage("System", "AI response discarded because the scene changed or motion was stopped.", false));
                    } else {
                        AiActionExecutor.ExecutionResult execRes = AiActionExecutor.processAndExecute(
                                responseText, joints, motionPlayer, rootNode, interactions, graspLift);
                        if (execRes.previewResults != null) {
                            if (preview == null) {
                                requestResponse(userPrompt, commandRetry, execRes.previewResults.toString());
                                return;
                            }
                            reportMotionStatus(execRes.cleanedMessage, false);
                            isLoading = false;
                            return;
                        }
                        if (!execRes.rejected && !execRes.hasActions && execRes.appliedActions.isEmpty() && !commandRetry && preview == null
                                && AiActionExecutor.isMotionRequest(userPrompt)) {
                            chatHistory.add(new ChatMessage("System", "AI did not provide an executable command. Requesting the command; robot has not moved.", false));
                            requestResponse(userPrompt + "\n\nThe previous reply did not supply an executable command. "
                                    + "For the original requested motion, return exactly one JSON action using the action protocol and current scene IDs. "
                                    + "For grasp and lift/pick up use interaction.type=grasp_and_lift; the simulator sequences capture then lift. For grasp only use interaction.type=grasp. "
                                    + "For successive joint motions, put the full order in the keyframes of a single animation. "
                                    + "For closer/approach-only requests use interaction.type=approach, never grasp. A safe partial advance is supported. "
                                    + "Do not claim movement has started. If the target/tool is ambiguous or the request is informational, explain or ask for clarification instead of guessing.", true);
                            return;
                        }
                        if (execRes.generatedSequence != null && !execRes.generatedSequence.isIncomplete()) {
                            trackedMotion = execRes.generatedSequence;
                            trackedStop = motionPlayer.getStopGeneration();
                            trackedSeek = motionPlayer.getSeekGeneration();
                        }
                        chatHistory.add(new ChatMessage("AI", execRes.cleanedMessage, execRes.rejected));
                        if (execRes.hasActions && engine != null) engine.autoSaveProject();
                    }
                    isLoading = false;
                });
            }

            @Override
            public void onError(String errorMessage) {
                pendingResponses.add(() -> {
                    chatHistory.add(new ChatMessage("AI", errorMessage, true));
                    isLoading = false;
                });
            }
        });
    }

    private String buildRobotSystemContext() {
        StringBuilder context = new StringBuilder(RobotContextBuilder.buildContext(rootNode, joints, collisionWorld, motionPlayer, interactions,
                selectionManager == null ? null : selectionManager.getSelected()));
        context.append("\nSimulator task: ").append(graspLift.state()).append("\n");
        context.append("Recent conversation (historical statements may be stale; current scene state above is authoritative):\n");
        synchronized (chatHistory) {
            for (int i = Math.max(0, chatHistory.size() - 12); i < chatHistory.size(); i++) {
                ChatMessage message = chatHistory.get(i);
                context.append(message.sender).append(": ").append(message.text, 0, Math.min(1500, message.text.length())).append('\n');
            }
        }
        return context.toString();
    }
}
