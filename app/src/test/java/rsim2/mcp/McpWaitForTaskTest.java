package rsim2.mcp;

import com.google.gson.*;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;
import java.io.IOException;
import java.net.URI;
import java.net.http.*;
import java.nio.file.Path;
import java.time.Duration;
import java.util.*;
import java.util.concurrent.*;
import java.util.concurrent.atomic.*;
import static org.junit.jupiter.api.Assertions.*;

class McpWaitForTaskTest {
    @TempDir Path temporary;

    static JsonObject status(String id, String state) {
        JsonObject value = new JsonObject();
        value.addProperty("task_id", id);
        value.addProperty("state", state);
        return value;
    }

    static JsonObject wait(McpServer.ToolCaller caller, String args) {
        return new McpServer(caller).handle("{\"jsonrpc\":\"2.0\",\"id\":1,\"method\":\"tools/call\",\"params\":{\"name\":\"wait_for_task\",\"arguments\":"
                + args + "}}").getAsJsonObject("result").getAsJsonObject("structuredContent");
    }

    @Test void returnsWhenTaskEndsAndOnlyPollsStatus() {
        AtomicInteger polls = new AtomicInteger();
        JsonObject value = wait((name, args) -> {
            assertEquals("get_task_status", name);
            assertTrue(args.isEmpty());
            return status("a", polls.incrementAndGet() < 3 ? "running" : "completed");
        }, "{\"task_id\":\"a\"}");
        assertEquals("completed", value.get("state").getAsString());
        assertFalse(value.get("timed_out").getAsBoolean());
        assertEquals(3, polls.get());
    }

    @Test void timesOutWithTheRunningStatus() {
        long start = System.nanoTime();
        JsonObject value = wait((name, args) -> status("a", "running"), "{\"timeout_seconds\":0.4}");
        assertTrue(value.get("timed_out").getAsBoolean());
        assertEquals("running", value.get("state").getAsString());
        assertTrue(System.nanoTime() - start < 3_000_000_000L);
        assertTrue(wait((name, args) -> status("a", "running"), "{\"timeout_seconds\":0}").get("timed_out").getAsBoolean());
    }

    @Test void pausedMissingAndReplacedTasksReturnAtOnce() {
        assertEquals("paused", wait((n, a) -> status("a", "paused"), "{}").get("state").getAsString());
        assertEquals("idle", wait((n, a) -> status(null, "idle"), "{}").get("state").getAsString());
        assertTrue(wait((n, a) -> status("b", "running"), "{\"task_id\":\"a\"}").get("task_replaced").getAsBoolean());
        AtomicInteger polls = new AtomicInteger();
        JsonObject value = wait((n, a) -> status(polls.incrementAndGet() < 3 ? "a" : "b", "running"), "{}");
        assertTrue(value.get("task_replaced").getAsBoolean());
        assertEquals("a", value.get("requested_task_id").getAsString());
    }

    @Test void toleratesABriefFailureButReportsALostBridge() {
        AtomicInteger polls = new AtomicInteger();
        assertEquals("completed", wait((n, a) -> {
            if (polls.incrementAndGet() == 2) throw new IOException("gone");
            return status("a", polls.get() < 4 ? "running" : "completed");
        }, "{}").get("state").getAsString());
        polls.set(0);
        long start = System.nanoTime();
        JsonObject lost = wait((n, a) -> {
            if (polls.incrementAndGet() > 1) throw new IOException("C:\\Users\\someone\\session.json");
            return status("a", "running");
        }, "{}");
        assertTrue(lost.get("error").getAsString().contains("enable MCP"));
        assertFalse(lost.toString().contains("someone"));
        assertEquals("running", lost.getAsJsonObject("last_status").get("state").getAsString());
        assertTrue(System.nanoTime() - start < 6_000_000_000L);
    }

    @Test void bridgeFailuresDoNotExposeTheSessionPath() {
        JsonObject reply = new McpServer((n, a) -> { throw new IOException("C:\\Users\\someone\\session.json"); })
                .handle("{\"jsonrpc\":\"2.0\",\"id\":1,\"method\":\"tools/call\",\"params\":{\"name\":\"get_scene\"}}");
        assertFalse(reply.toString().contains("someone"));
        assertTrue(reply.toString().contains("enable MCP"));
    }

    @Test void rejectsInvalidTimeout() {
        assertTrue(wait((n, a) -> fail("Polled"), "{\"timeout_seconds\":-1}").get("error").getAsString().startsWith("timeout_seconds"));
    }

    @Test void otherClientsReachTheBridgeWhileAStdioClientWaits() throws Exception {
        AtomicReference<String> state = new AtomicReference<>("running");
        try (var bridge = new McpBridge(temporary.resolve("session.json")); var drain = new Drain(bridge, state)) {
            bridge.start();
            McpServer.ToolCaller caller = (name, args) -> McpBridge.call(bridge.port(), bridge.token(), name, args);
            var waiting = CompletableFuture.supplyAsync(() -> wait(caller, "{\"timeout_seconds\":10}"));
            Thread.sleep(300);
            assertFalse(waiting.isDone());
            caller.call("stop_motion", new JsonObject());
            JsonObject value = waiting.get(3, TimeUnit.SECONDS);
            assertEquals("stopped", value.get("state").getAsString());
            assertFalse(value.get("timed_out").getAsBoolean());
        }
    }

    @Test void stopGetsThroughHttpWhileMoreClientsWaitThanThereAreWorkers() throws Exception {
        AtomicReference<String> state = new AtomicReference<>("running");
        try (var bridge = new McpBridge(temporary.resolve("session.json"), 0); var drain = new Drain(bridge, state);
             var client = HttpClient.newHttpClient()) {
            bridge.start();
            var connection = bridge.httpConnection();
            List<CompletableFuture<JsonObject>> waits = new ArrayList<>();
            for (int i = 0; i < 12; i++) waits.add(post(client, connection, "wait_for_task"));
            Thread.sleep(700);
            assertEquals(McpHttpEndpoint.MAX_WAITERS, waits.stream().filter(w -> !w.isDone()).count());
            assertEquals("stopped", post(client, connection, "stop_motion").get(3, TimeUnit.SECONDS).get("state").getAsString());
            int stopped = 0;
            for (var wait : waits) {
                JsonObject value = wait.get(3, TimeUnit.SECONDS);
                if (value.get("state").getAsString().equals("stopped")) stopped++;
                else assertTrue(value.get("timed_out").getAsBoolean());
            }
            assertEquals(McpHttpEndpoint.MAX_WAITERS, stopped);
        }
    }

    private static CompletableFuture<JsonObject> post(HttpClient client, McpHttpEndpoint.Connection connection, String tool) {
        var request = HttpRequest.newBuilder(URI.create(connection.url())).timeout(Duration.ofSeconds(15))
                .header("Content-Type", "application/json").header("Authorization", "Bearer " + connection.token())
                .POST(HttpRequest.BodyPublishers.ofString("{\"jsonrpc\":\"2.0\",\"id\":1,\"method\":\"tools/call\",\"params\":{\"name\":\"" + tool + "\"}}")).build();
        return client.sendAsync(request, HttpResponse.BodyHandlers.ofString()).thenApply(r ->
                JsonParser.parseString(r.body()).getAsJsonObject().getAsJsonObject("result").getAsJsonObject("structuredContent"));
    }

    private static final class Drain implements AutoCloseable {
        private final Thread thread;

        Drain(McpBridge bridge, AtomicReference<String> state) {
            thread = new Thread(() -> {
                while (!Thread.currentThread().isInterrupted()) {
                    bridge.drain(request -> {
                        if (request.get("tool").getAsString().equals("stop_motion")) state.set("stopped");
                        return status("a", state.get());
                    });
                    try { Thread.sleep(5); } catch (InterruptedException e) { return; }
                }
            });
            thread.setDaemon(true);
            thread.start();
        }

        @Override public void close() { thread.interrupt(); }
    }
}
