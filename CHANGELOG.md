# Changelog

This file follows [Keep a Changelog](https://keepachangelog.com/en/1.1.0/).

## [Unreleased]

First public version.

### Added

- URDF and MJCF robot import, OBJ and STL objects, project files.
- PhysX physics with gravity, friction and grasping by contact.
- Collision checks for the robot, the ground and scene objects.
- MCP server over HTTP and stdio with 22 tools, including `grasp_object`, `place_object`, `get_scene_summary` and `wait_for_task`.
- Built-in AI panel for Google Gemini and OpenAI.
- Continuous and segmented motion playback, motion files.
- Live servo control through StandardFirmata and PCA9685, with E-stop.
- Motion export for Arduino and Raspberry Pi.
