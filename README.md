# Warehouse AMR missions with ROS 2 and Nav2

A ROS 2 Humble mission server sends a mobile robot to pickup and delivery waypoints in Gazebo. It handles retries, timeouts and late Nav2 responses.

### What you can verify

- **Nav2 mission control:** [Five mocked lifecycle tests](warehouse_amr_mission/test/test_goal_lifecycle.py) cover asynchronous goal handling, including late replies and cancellation. There is no committed measured Nav2 goal benchmark.
- **Synthetic fleet traffic:** the [fleet study](docs/PROJECT_BRIEF_fleet.md) measures completed routes and waiting across 30 cases (five fleet sizes, six seeds). No recovery event occurred in this sweep.
- **UR5e picking:** the [MuJoCo replay](docs/img/pick_replay.gif) compares stable lift, missed contact and shelf collision. It is a separate simulation, not an integrated arm-and-mobile demo or a hardware trial.

In the **MuJoCo pick regression**, the box rose **119.6 mm** on a 120 mm command. With a 12 mm tool offset, the arm reached the commanded pose within 0.1 mm but missed the box. The contact check rejected the pick.

![UR5e simulation replay showing a stable lift, a missed contact and a collision with an overhanging shelf](docs/img/pick_replay.gif)

[Mission server](warehouse_amr_mission/warehouse_amr_mission/mission_server.py) · [Pick regression](docs/GRASP_REPORT.md) · [Three recorded cases](docs/pick_cases.jsonl) · [Fleet study](docs/PROJECT_BRIEF_fleet.md)

[![ROS CI](https://github.com/cccjj55/nav2-mission-fsm/actions/workflows/ci.yml/badge.svg)](https://github.com/cccjj55/nav2-mission-fsm/actions/workflows/ci.yml)
[![Platform CI](https://github.com/cccjj55/nav2-mission-fsm/actions/workflows/platform-ci.yml/badge.svg)](https://github.com/cccjj55/nav2-mission-fsm/actions/workflows/platform-ci.yml)
[![Fleet CI](https://github.com/cccjj55/nav2-mission-fsm/actions/workflows/fleet-ci.yml/badge.svg)](https://github.com/cccjj55/nav2-mission-fsm/actions/workflows/fleet-ci.yml)

## Quick start

From the repository root, run the 29 mission tests and 8 fleet tests in Bash. Both suites run without ROS or Gazebo.

```bash
python -m pip install pytest pyyaml
PYTHONPATH=warehouse_amr_mission:warehouse_amr_fleet python -m pytest warehouse_amr_mission/test warehouse_amr_fleet/tests -q
```

To reproduce the replay above, install the [MuJoCo dependencies and pinned Menagerie UR5e model](docs/GRASP_REPORT.md) and set `UR5E_XML`. Omit `--gif pick_replay.gif` to score the cases without rendering.

```bash
cd warehouse_amr_platform
python -m warehouse_amr_platform.pick_replay "$UR5E_XML" --out pick_cases.jsonl --gif pick_replay.gif
```

## Nav2 mission control

The Gazebo launch runs one differential-drive robot in a 10 m × 6 m warehouse. The mission server models pickup as a timed stop. The MuJoCo arm and fleet simulations run separately.

| Component | Behavior |
| --- | --- |
| [Mission state machine](warehouse_amr_mission/warehouse_amr_mission/mission_fsm.py) | A transition table handles pickup and delivery, bounds retries and checks elapsed mission time. It depends only on the Python standard library. |
| [Action client](warehouse_amr_mission/warehouse_amr_mission/mission_server.py) | Each `NavigateToPose` request gets a unique token. Pending acknowledgments block duplicate dispatch. Late results cannot advance the next mission. |
| [Goal benchmark](warehouse_amr_mission/warehouse_amr_mission/bench_goals.py) | Sends 25 random goals through `make bench` and can fail a CI job when the success rate falls below the configured threshold. |
| [Metrics](warehouse_amr_mission/warehouse_amr_mission/metrics.py) | Records optional mission logs in JSONL and summarizes success rates, duration percentiles and failure reasons. The goal benchmark writes a JSON artifact for the README. |

<details>
<summary>Launch Gazebo Classic, Nav2 and three demo missions</summary>

On Ubuntu 22.04 with ROS 2 Humble and Gazebo Classic, build the workspace and start Gazebo, AMCL, Nav2 and RViz in the first terminal.

```bash
source /opt/ros/humble/setup.bash
sudo apt install -y ros-humble-navigation2 ros-humble-nav2-bringup \
                    ros-humble-slam-toolbox ros-humble-twist-mux \
                    ros-humble-ros2-control ros-humble-ros2-controllers \
                    ros-humble-gazebo-ros-pkgs

git clone https://github.com/cccjj55/nav2-mission-fsm.git ~/ros2_ws/src/nav2-mission-fsm
cd ~/ros2_ws && colcon build --symlink-install && source install/setup.bash
ros2 launch warehouse_amr_description bringup_sim.launch.py
```

Once Nav2 is ready, start the demo missions in a second terminal.

```bash
source ~/ros2_ws/install/setup.bash
ros2 launch warehouse_amr_mission mission.launch.py
```

For a headless launch, build the container from the repository root.

```bash
docker build -f docker/Dockerfile -t warehouse-amr:humble .
docker run --rm -it warehouse-amr:humble ros2 launch warehouse_amr_description bringup_sim.launch.py gui:=false rviz:=false
```

Run `make help` for available targets. Use `make unit` for mission tests, `make bench` for the goal benchmark, `make table` to refresh the results below and `make map` to regenerate the synthetic map. The ROS launch and benchmark targets expect a local `install/setup.bash` from `make build`.

</details>

<details>
<summary>Navigation architecture and failure handling</summary>

```mermaid
graph LR
    A[Gazebo world<br/>10 m × 6 m warehouse] --> B[gazebo_ros2_control]
    B --> C[diff_drive_controller]
    C -->|/odom, /tf| D[AMCL]
    E[map_server<br/>maps/warehouse.yaml] --> D
    D --> F[planner_server<br/>NavFn]
    F --> G[controller_server<br/>DWB 20 Hz]
    H[bt_navigator] --> F
    H --> G
    I[mission_server] -->|NavigateToPose| H
    J[mission_fsm] <--> I
    I --> K[(Mission JSONL)]
    L[bench_goals] -->|Random goals| H
    L --> M[(Benchmark JSON)]
```

- **Asynchronous dispatch.** The server chains `send_goal_async` and `get_result_async` callbacks, publishes transitions as JSON and checks a 1 Hz watchdog. If Nav2 accepts an expired goal after a new mission starts, the server cancels only that obsolete goal. [Five regression tests](warehouse_amr_mission/test/test_goal_lifecycle.py) exercise stale callbacks, pending requests, timeouts and failed futures without ROS.
- **State transitions.** The ROS layer converts action results to events. [Unit tests](warehouse_amr_mission/test) exercise retry limits, timeout handling and invalid transitions independently of the executor.
- **Humble integration.** [navigation_launch.py](warehouse_amr_description/launch/navigation_launch.py) wraps upstream `nav2_bringup`. The previous Foxy node list omitted `map_server` and `amcl` and used obsolete entries including `nav2_recoveries/recoveries_server`, `default_bt_xml_filename` and `navigate_w_replanning_and_recovery.xml`. The [changelog](CHANGELOG.md) also covers the switch from `spawner.py` to `spawner` and the AMCL map-origin issue.
- **Configuration.** The [Humble parameter file](warehouse_amr_description/config/nav2_params.yaml) documents four local changes to the upstream defaults. They cover robot radius, maximum speed, XY goal tolerance and the initial AMCL pose.

The [architecture notes](docs/ARCHITECTURE.md) include coordinate frames, the node graph and the state transition table.

</details>

<details>
<summary>Nav2 benchmark protocol and pending results</summary>

No Nav2 benchmark run has been committed. The table remains empty until a measured run is available.

<!-- BENCH:START -->
| Metric | Value |
| --- | --- |
| Missions | — |
| Success rate | — |
| Mean mission duration | — |
| Mission duration P50 | — |
| Mission duration P95 | — |
| Mean navigation goals per mission | — |
| Total retries | — |
| Failure reasons | — |
<!-- BENCH:END -->

With the simulator running, `make bench` sends 25 goals and writes `docs/benchmarks/latest.json`. Then `make table` updates this block. The benchmark treats each goal as one mission, timed from dispatch to completion. Only `STATUS_SUCCEEDED` counts as success. Timeouts, cancellations and rejections count as failures with separate reasons.

Report the sample count, P50, P95, simulator real-time factor and hardware alongside each run. See the [benchmark protocol and mapping instructions](docs/BENCHMARK.md) and [artifact policy](docs/benchmarks/README.md).

</details>

## MuJoCo picking and perception

The [pick evaluator](warehouse_amr_platform/warehouse_amr_platform/pick_task.py) checks suction cup contact, alignment and shelf collisions at every step. This replaces a comparison of the cup coordinates against themselves. The [regression tests](warehouse_amr_platform/tests/test_pick.py) verify box displacement and stability through the hold.

| Replay panel | Condition | Result |
| --- | --- | --- |
| Left | 120 mm lift | The box stayed between 117.68 and 119.57 mm above its starting height for 120 steps (240 ms). |
| Center | Tool command 12 mm too high | No contact. The suction constraint stayed off. |
| Right | Fixed vertical approach under an overhang | Shelf contact stopped the episode at step 457, before suction activated. |

These three fixed cases replay MuJoCo states. An ideal weld approximates suction after contact and alignment. The model omits vacuum pressure, leaks, slip and payload limits. Hardware performance and end-to-end warehouse throughput remain unmeasured.

<details>
<summary>Robot assets, rendering and platform tests</summary>

| Tool | Check | Recorded result |
| --- | --- | --- |
| `asset_check` | Mass, inertia and mesh references | All 7 UR5e bodies passed positive-definiteness and triangle-inequality checks. All 20 meshes resolved. |
| `render_probe` | Offscreen rendering at 640 × 480 and a separate plane-depth check | The UR5e scene averaged 29.3 fps (34.1 ms/frame) over 30 frames. Relative depth error on a 2 m plane was 0.000. |

On the same machine at the same resolution, a flat cube scene rendered at 236 fps. Unit tests detect zero mass, a negative principal moment in `diaginertia`, a triangle-inequality violation and a missing mesh.

The full suite of 35 platform tests requires the UR5e model. Replace `model.xml` and `scene.xml` with the paths to the model and render scene.

```bash
cd warehouse_amr_platform
PYTHONPATH=. python -m pytest tests -q
PYTHONPATH=. python -m warehouse_amr_platform.asset_check model.xml out.json
PYTHONPATH=. python -m warehouse_amr_platform.render_probe scene.xml 640 480 30 out_prefix
```

[Platform report](docs/PLATFORM_REPORT.md) · [Acceptance criteria](docs/REQUIREMENTS_platform.md)

</details>

<details>
<summary>Detection recall under domain randomization</summary>

Each `SceneSpec` and seed produces byte-identical MJCF on repeat runs. The sweep varies light intensity, color temperature, camera position and material hue. An HSV detector evaluated 40 objects per level across ten seeds.

| Level | Recall | Mean position error among detections |
| --- | ---: | ---: |
| L0 · Baseline | 100% | 1.4 px |
| L1 · Lighting | 100% | 1.3 px |
| L2 · Color temperature and mild hue mixing | 100% | 1.4 px |
| L3 · Camera jitter | 90% | 1.9 px |
| L4 · Strong hue mixing | 68% | 1.4 px |

At L4 the detector missed nearly a third of the objects. Its mean error on the remaining detections was the same as at L0. The [vision report](docs/VISION_REPORT.md) gives the perturbation ranges and detection criteria.

</details>

## Fleet traffic simulation

The [kinematic traffic model](warehouse_amr_fleet/warehouse_amr_fleet/world.py) estimates aisle capacity on a synthetic grid without ROS, rigid-body dynamics or wheel slip. Across six seeds per fleet size, increasing the fleet from 2 to 16 robots raised throughput from 96 to 730 orders per simulated hour (7.6×). Mean wait per order rose from 4.6 to 8.4 seconds.

<details>
<summary>Traffic rules and throughput by fleet size</summary>

- One-way aisles run right on even rows, down the right wall, left on odd rows and up the left wall. This layout prevents head-on encounters.
- Position and occupancy move together as each robot enters a cell. Earlier versions released cells before robots left them, producing 23–8,000 same-cell conflicts per run.
- Robots move in ID order. Each seed determines the scenario, including individual speed multipliers of 0.8–1.2× that produce queues.

Each run covers 300 simulated seconds. The hourly rate scales the mean completed order count to one hour. Collisions count shared cells in the model.

| Robots | Orders per run | Orders per hour | Mean wait per order (s) | Collisions |
| ---: | ---: | ---: | ---: | ---: |
| 2 | 8.0 | 96 | 4.6 | 0 |
| 4 | 13.8 | 166 | 7.7 | 0 |
| 8 | 29.3 | 352 | 7.5 | 0 |
| 12 | 44.7 | 536 | 8.1 | 0 |
| 16 | 60.8 | 730 | 8.4 | 0 |

[Fleet requirements](docs/REQUIREMENTS_fleet.md) · [Experiment design and limitations](docs/PROJECT_BRIEF_fleet.md)

</details>

<details>
<summary>Serial and parallel timing across 30 scenarios</summary>

The [benchmark](warehouse_amr_fleet/warehouse_amr_fleet/bench.py) runs five fleet sizes with six seeds each. The measured wall times include process pool startup and serialization. Their relative cost falls as the scenarios get longer.

| Simulated time per scenario | Serial | 12 processes | Speedup | Checksums |
| --- | ---: | ---: | ---: | --- |
| 300 s | 1.49 s | 0.48 s | 3.08× | Match |
| 900 s | 10.84 s | 1.03 s | 10.56× | Match |

The runner sorts records by fleet size and seed, then compares checksums over those keys, completed orders and recoveries. A mismatch returns a nonzero exit code. The checksum excludes timing, wait and collision fields.

```bash
cd warehouse_amr_fleet
PYTHONPATH=. python -m pytest tests -q
PYTHONPATH=. python -m warehouse_amr_fleet.bench --robots 2,4,8,12,16 --seeds 6 --seconds 300 \
    --workers 12 --out results/fleet.csv
```

Use `--seconds 900` and a separate CSV path to reproduce the longer sweep.

</details>

## Project scope

The ROS stack targets simulation. The bundled map is a synthetic floor plan generated by [make_demo_map.py](scripts/make_demo_map.py). The [SLAM launch](warehouse_amr_description/launch/slam_launch.launch.py) supports asynchronous mapping with `slam_toolbox`. Physical deployment requires a separate `diffdrive_arduino` hardware plugin. No real-robot measurements are available.

The [roadmap](docs/ROADMAP.md) lists dynamic obstacles such as pedestrians and forklifts, IMU/EKF odometry fusion (v0.3), multi-robot mission assignment (v0.4), automatic charging dock alignment (v0.5), and hardware validation with a policy interface for VLA subgoals (v1.0).

<details>
<summary>Repository layout and build checks</summary>

```text
nav2-mission-fsm/
├── warehouse_amr_description/        CMake package
│   ├── description/                  URDF/Xacro chassis, LiDAR, depth camera and ros2_control
│   ├── config/                       Humble Nav2 parameters, controllers, twist_mux and RViz
│   ├── launch/                       launch_sim, bringup_sim, navigation_launch, slam_launch, rsp, launch_robot
│   ├── worlds/warehouse.world        Shelves, aisles and a charging dock in the map frame
│   └── maps/warehouse.{yaml,pgm}     Synthetic map
├── warehouse_amr_mission/            Python package
│   ├── warehouse_amr_mission/
│   │   ├── mission_fsm.py            State machine independent of ROS
│   │   ├── mission_server.py         Nav2 actions and JSON state updates
│   │   ├── bench_goals.py            Random navigation goals
│   │   └── metrics.py                Logging, aggregation and README tables
│   └── test/                         Mission tests with pytest
├── warehouse_amr_platform/           MuJoCo assets, perception and pick regression
├── warehouse_amr_fleet/              Traffic, routing and parameter sweeps
├── scripts/                          make_demo_map.py and render_bench_table.py
├── docs/                             Architecture, benchmarks, implementation index and roadmap
├── docker/                           Container build
└── Makefile                          build, unit, sim, bench, table and map
```

The [implementation index](docs/INTERVIEW_QA.md) maps each component to its source files. The [ROS workflow](.github/workflows/ci.yml) builds the packages, parses launch files and runs unit tests.

</details>

## Credits and support

The project implements the mission, simulation and fleet packages, the launch wrappers, local Nav2 configuration, warehouse world, maps, scripts, documentation, container build and CI.

- [Josh Newans' articubot_one](https://github.com/joshnewans/articubot_one) supplies the basis for the Xacro files, `rsp`, joystick and camera launch files, `my_controllers.yaml` and RViz layout. The [file inventory](NOTICE.md) and [MIT license](LICENSE) document attribution.
- [Nav2](https://github.com/ros-navigation/navigation2) provides planning, navigation and control. [SLAM Toolbox](https://github.com/SteveMacenski/slam_toolbox) provides mapping.
- Download the [UR5e model and meshes from MuJoCo Menagerie](https://github.com/google-deepmind/mujoco_menagerie/tree/c78175e250ba36b0c131b8886bdce64eb77bb22a/universal_robots_ur5e) separately for the arm tests.

**Zeyi Chen** · Mechanical Engineering, Zhejiang University. Issues and pull requests are welcome. Include `ros2 doctor --report` for environment-specific failures.

### Related projects

- [servo-frame-probe](https://github.com/cccjj55/servo-frame-probe) analyzes CRC-16/CCITT-FALSE binary frames and serial jitter.
- [lerobot-qc-pipeline](https://github.com/cccjj55/lerobot-qc-pipeline) resamples demonstration trajectories and flags outliers with median absolute deviation.
- [sim-claims-ledger](https://github.com/cccjj55/sim-claims-ledger) tracks the evidence behind simulation and control performance claims.
