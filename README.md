# RSim2

**A desktop robot arm simulator that an AI can control.** Import your arm, connect Claude, Codex or another MCP client, and ask it to pick something up. When the motion looks right, send it to real servos.

[Türkçe](README.tr.md) · [MCP guide](docs/mcp.md) · [Contributing](CONTRIBUTING.md) · [Changelog](CHANGELOG.md)

![An SO-101 arm holding a box in RSim2](docs/images/rsim2.png)

> RSim2 is in early development. Expect rough edges and breaking changes.

## Features

- **AI control over MCP.** 22 tools to read the scene, plan motions and grasp objects, for example `get_scene_summary`, `move_tcp`, `grasp_object` and `place_object`.
- **Built-in AI panel.** Works with your own Google Gemini or OpenAI API key.
- **Physics.** NVIDIA PhysX with gravity, friction and grasping by contact.
- **Robot import.** URDF and MJCF (`.urdf`, `.xml`) with STL and OBJ meshes.
- **Motion.** Continuous or segmented playback, saved to and loaded from files.
- **Collision checks.** Self, ground and object collisions, with ignorable pairs.
- **Sim2Real.** Live control of PWM servos through StandardFirmata, directly or with a PCA9685 board. Export motions as an Arduino sketch, an Arduino header or a Raspberry Pi Python script.

## Getting started

You need [JDK 21](https://adoptium.net/temurin/releases/?version=21) and a graphics card with OpenGL 3.3.

```sh
git clone https://github.com/Gurates/Sim-Deneme.git RSim2
cd RSim2
```

Windows:

```powershell
.\gradlew.bat :app:run
```

Linux and macOS:

```sh
./gradlew :app:run
```

RSim2 is developed and tested on Windows 11. The build includes Linux and macOS libraries, but nobody has tested them yet. Reports are welcome.

### First steps

1. Click **Import Robot** and choose a `.urdf` or MJCF `.xml` file. RSim2 saves the project as `robot.json` in the same folder and **overwrites an existing file with that name**.
2. Click **Import Object** to add an OBJ or STL model to the scene.
3. Click **MCP** or **AI** and tell the robot what to do.

No robot at hand? The [SO-101](https://github.com/TheRobotStudio/SO-ARM100) arm in the screenshot is open source.

### Controls

| Input | Action |
|---|---|
| Left or right drag | Look around |
| Right button + W A S D | Move |
| Right button + Space / Left Shift | Move up / down |
| Scroll | Zoom |
| Left click | Select |
| Ctrl+Z, Ctrl+Y | Undo, redo |
| Delete | Delete the selection |

## Connect an AI client

1. Click **MCP**, then **Enable MCP**.
2. Choose your client's format and click **Copy Configuration**.
3. Paste it into the client's MCP settings and reconnect.

Then try: *"Pick up the cube and put it on the tray."*

The copied HTTP configuration contains an access token, so do not commit it. See the [MCP guide](docs/mcp.md) for the tool list and tips.

## Real hardware

> [!WARNING]
> Real servos can move suddenly and with force. Test every motion in simulation first, keep people clear of the arm, and make sure you can cut the servo power by hand. The software E-stop does not replace a hardware one: servos may keep holding their last target.

1. Upload StandardFirmata (57600 baud) to the board.
2. Assign servo pins or PCA9685 channels in the Inspector.
3. Open **Sim2Real**, connect to the port and click **Start Live Sync**.

MCP motion works only in simulation. It is refused while live sync is on.

## Known limitations

- Saved projects do not keep the robot's separate collision shapes. After reopening one, grasping is less reliable, so import the original robot file again.
- Saved projects do not include scene objects.
- The window can freeze for up to about a second while the AI plans a motion.
- DAE meshes are not loaded. RSim2 looks for an STL or OBJ file with the same name.
- The AI panel stores API keys as plain text in `ai_config.json`. Git ignores this file; do not share it.

## Contributing

Bug reports, tested robots and pull requests are welcome. See [CONTRIBUTING.md](CONTRIBUTING.md).

## License

[Apache License 2.0](LICENSE). Third-party components are listed in [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md).
