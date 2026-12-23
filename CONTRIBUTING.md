# Contributing to RSim2

Thanks for helping. You can write issues and pull requests in English or Turkish.

## Report a bug

Search the existing issues first, then open a new one with the bug report form. If a robot file causes the problem, attach the smallest file that shows it. Never attach `ai_config.json` or a copied MCP configuration: they contain keys.

Report security problems as described in [SECURITY.md](SECURITY.md), not in a public issue.

## Build and test

```powershell
.\gradlew.bat :app:run
.\gradlew.bat :app:test
```

On Linux and macOS, use `./gradlew` instead of `.\gradlew.bat`.

## Code map

Code is in `app/src/main/java/rsim2`.

| Package | Contents |
|---|---|
| `core` | Window and main loop |
| `scene`, `editor`, `ui`, `graphics` | Scene graph, editing, panels, rendering |
| `io` | URDF, MJCF, mesh and project files |
| `motion` | Playback, inverse kinematics, grasp planning |
| `collision`, `physics` | Collision checks and PhysX |
| `mcp`, `ai` | MCP server and built-in AI panel |
| `bridge`, `telemetry`, `safety` | Servo control, motion export, safety limits |

## Pull requests

- Discuss large changes in an issue first.
- Keep each pull request to one topic.
- Add or update a test when you change behavior, and make sure all tests pass.
- Write comments only where the code cannot explain itself, and keep them short.
- Say how you tested changes to the interface or to real hardware.

By contributing, you agree that your work is licensed under the [Apache License 2.0](LICENSE).
