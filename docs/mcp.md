# MCP guide

RSim2 has a local [Model Context Protocol](https://modelcontextprotocol.io) server. A connected AI client can read the scene and move the simulated robot.

## Connect

1. Start RSim2, click **MCP**, then **Enable MCP**.
2. Choose a configuration format:

   | Format | Use it for |
   |---|---|
   | Codex HTTP (TOML) | Codex, connecting to the running app |
   | Claude Code HTTP (JSON) | Claude Code, connecting to the running app |
   | Codex stdio (TOML) | Codex, starting the server itself |
   | Other stdio clients (JSON) | Other clients that start the server themselves |

3. Click **Copy Configuration**, paste the `rsim2` entry into the client's MCP settings and reconnect.
4. Click **Test Server** if the client cannot connect.

The HTTP server listens on `127.0.0.1:38172`, so other computers cannot reach it. The address and access token stay the same after a restart. The token gives control of the simulation: do not commit or share it.

## Tools

**Read the scene**

| Tool | Purpose |
|---|---|
| `get_scene_summary` | Short overview of the robot, gripper and objects. Start here. |
| `get_robot_state` | Joint angles and limits |
| `get_robot_snapshot` | Full detail, including grasp zones |
| `get_scene` | Nodes, transforms and bounds |
| `get_geometry` | Raw mesh data |
| `get_grasp_state` | Distances between the jaws and an object |
| `get_motion` | Loaded motion and playback state |
| `get_connection_status` | Connection check |

**Grasp**

| Tool | Purpose |
|---|---|
| `grasp_object` | Approach, close the jaws and lift, in one call |
| `place_object` | Carry, lower, release and retreat, in one call |
| `pick_object_top_down` | Pick from above by attaching the object to the tool |
| `capture_object`, `release_object` | Attach or release an object at the current pose |

**Move**

| Tool | Purpose |
|---|---|
| `move_joints` | Move to joint angles |
| `execute_trajectory` | Several joint waypoints, with optional capture and release events |
| `move_tcp` | Move the tool point through positions in space |
| `preview_approach` | Check whether a point is reachable without moving |

**Control the task**

| Tool | Purpose |
|---|---|
| `wait_for_task` | Wait for the motion to end and return its result |
| `get_task_status` | Current state of the task |
| `pause_motion`, `resume_motion`, `stop_motion` | Control playback |

## Tips

- `completed` means that playback ended. Check `result.reached_target` to see whether the robot got there.
- When a request is refused, `error_details` can contain the nearest reachable point, what blocked the path and a suggestion.
- Angles are in degrees and lengths are in scene units.
- Ask for the whole task in one message. Motions run continuously unless **Segmented** is on in the toolbar.
- Motion tools are refused while the E-stop or Sim2Real sync is active.
