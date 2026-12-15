# Changelog

Versions follow the ROS packages in `package.xml`.

## 0.2.0 · 2026-11-12

### ROS 2 Humble fixes

- Replaced `spawner.py` with `spawner` to load `diff_cont` and `joint_broad`.
- Replaced the Foxy navigation node list with a wrapper around `nav2_bringup/bringup_launch.py`. The previous launch omitted the map server and AMCL.
- Regenerated `config/nav2_params.yaml` from the Humble template, removed obsolete node parameters and documented the robot-specific settings.
- Added the `world` argument to `launch_sim.launch.py`. The controllers now load after `spawn_entity` exits.
- Moved the spawn position from a wall at the map origin to free space at `(0.9, 0.6)`.
- Restored `config/gaz_ros2_ctl_use_sim.yaml`, which `ros2_control.xacro` requires.

### New capabilities

- Added `warehouse_amr_mission` with a ROS-independent state machine, asynchronous Nav2 action dispatch, random goal sampling and JSONL metrics.
- Added 24 tests in this release for state transitions, retries, timeouts, invalid events, metrics and table rendering.
- Added `bringup_sim.launch.py` for Gazebo, AMCL, Nav2 and RViz, and `slam_launch.launch.py` for mapping with `slam_toolbox`.
- Added a 10 m × 6 m warehouse world with shelves, aisles and a charging station. The synthetic example map shares its coordinate frame. The map generator is `scripts/make_demo_map.py`.
- Added `scripts/render_bench_table.py` to render benchmark JSON into the README.
- Added CI checks for unit tests, Humble builds, xacro expansion, YAML parsing, launch arguments and world and map assets.
- Added a Docker build and entrypoint with an optional headless stack enabled by `DEMO_SIM=1`.
- Added Make targets for build, unit tests, simulation, benchmarking, map generation and container builds, along with architecture notes, a benchmark protocol, a demo guide, an implementation index and a roadmap.

### Repository changes

- Separated description and launch files into `warehouse_amr_description` and mission logic into `warehouse_amr_mission`. Updated package metadata.
- Restored the full MIT license and upstream copyright notice. [Upstream attribution](NOTICE.md) lists the adapted files.
- Removed unused ball-tracking nodes, obsolete RViz layouts and the empty YAML template.
- Revised the README to distinguish implemented features from pending experiments. Removed unsupported localization, completion and deployment figures and corrected the wheel separation to 0.297 m.

### Known limitations at release

- Hardware launch requires the external `diffdrive_arduino/DiffDriveArduino` plugin. Simulation works without it.
- Odometry uses wheel encoders. IMU fusion was planned for version 0.3.
- The rectangular sampling region in `bench_goals` includes shelves. This release estimated that 5–10% of sampled goals could fall inside obstacles. These failures count toward `goal_timeout`.
