package rsim2.mcp;

import com.google.gson.JsonElement;
import com.google.gson.JsonObject;

import java.io.IOException;
import java.util.concurrent.Semaphore;
import java.util.concurrent.TimeUnit;

final class McpTaskWaiter {
    static final double DEFAULT_SECONDS = 20, MAX_SECONDS = 25;
    private static final long POLL_MILLIS = 150;
    private static final long FAILURE_GRACE_NANOS = TimeUnit.SECONDS.toNanos(2);
    private final McpServer.ToolCaller caller;
    private final Semaphore slots;

    McpTaskWaiter(McpServer.ToolCaller caller, Semaphore slots) {
        this.caller = caller;
        this.slots = slots;
    }

    JsonObject await(JsonObject args) {
        double seconds = DEFAULT_SECONDS;
        if (args.has("timeout_seconds")) {
            seconds = McpRobotController.number(args.get("timeout_seconds"));
            if (seconds < 0) throw new IllegalArgumentException("timeout_seconds must be between 0 and " + (int) MAX_SECONDS + ".");
            seconds = Math.min(seconds, MAX_SECONDS);
        }
        String expected = args.has("task_id") ? McpRobotController.string(args, "task_id") : null;
        boolean slot = slots == null || slots.tryAcquire();
        try {
            return poll(expected, slot ? seconds : 0, slot);
        } finally {
            if (slot && slots != null) slots.release();
        }
    }

    private JsonObject poll(String expected, double seconds, boolean slot) {
        long start = System.nanoTime(), limit = (long) (seconds * 1e9);
        long failingSince = 0;
        boolean failing = false;
        JsonObject last = null;
        while (true) {
            JsonObject status;
            try { status = caller.call("get_task_status", new JsonObject()); }
            catch (IOException | RuntimeException e) { status = McpBridge.failure("Simulator unavailable. Open RSim2 and enable MCP."); }
            long now = System.nanoTime();
            if (Thread.currentThread().isInterrupted()) return failed("Wait interrupted.", last);
            if (status.has("error")) {
                if (!failing) failingSince = now;
                failing = true;
                if (now - failingSince >= FAILURE_GRACE_NANOS || now - start >= limit)
                    return failed("Lost contact with the simulator while waiting: " + status.get("error").getAsString()
                            + " Check get_connection_status and get_task_status before retrying a move.", last);
            } else {
                failing = false;
                last = status;
                String id = text(status, "task_id"), state = text(status, "state");
                status.addProperty("waited_seconds", (now - start) / 1e9);
                status.addProperty("timed_out", false);
                if (id == null) {
                    status.addProperty("wait_detail", "No task has been started.");
                    return status;
                }
                if (expected == null) expected = id;
                if (!expected.equals(id)) {
                    status.addProperty("task_replaced", true);
                    status.addProperty("requested_task_id", expected);
                    status.addProperty("wait_detail", "The requested task is no longer the latest task. This is the status of the latest task.");
                    return status;
                }
                if ("paused".equals(state)) {
                    status.addProperty("wait_detail", "The task is paused. Call resume_motion or stop_motion.");
                    return status;
                }
                if (!"running".equals(state)) return status;
                if (now - start >= limit) {
                    status.addProperty("timed_out", true);
                    status.addProperty("wait_detail", slot ? "Still running. Call wait_for_task again."
                            : "Too many clients are waiting, so this call did not wait. Try again shortly.");
                    return status;
                }
            }
            long remaining = Math.max(1, TimeUnit.NANOSECONDS.toMillis(limit - (now - start)));
            try { Thread.sleep(Math.min(POLL_MILLIS, remaining)); }
            catch (InterruptedException e) {
                Thread.currentThread().interrupt();
                return failed("Wait interrupted.", last);
            }
        }
    }

    private static JsonObject failed(String message, JsonObject last) {
        JsonObject value = McpBridge.failure(message);
        if (last != null) value.add("last_status", last);
        return value;
    }

    private static String text(JsonObject object, String key) {
        JsonElement value = object.get(key);
        return value == null || value.isJsonNull() ? null : value.getAsString();
    }
}
