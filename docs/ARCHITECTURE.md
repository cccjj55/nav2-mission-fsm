# Navigation architecture

The [Humble launch wrapper](../warehouse_amr_description/launch/navigation_launch.py) starts Nav2 for one robot. The mission package owns dispatch, retries, timeouts and reporting. The MuJoCo pick regression and fleet traffic experiments run independently.

## Runtime graph

```mermaid
graph TB
    subgraph sim["Gazebo Classic and ros2_control"]
        W[warehouse.world] --> GR[gazebo_ros2_control]
        GR --> CM[controller_manager]
        CM --> DC[diff_cont / DiffDriveController]
        CM --> JB[joint_broad / JointStateBroadcaster]
    end
    subgraph desc["Robot description"]
        URDF[description/*.xacro] --> RSP[robot_state_publisher]
    end
    subgraph nav["Nav2"]
        MS[map_server] --> AMCL[amcl]
        PLAN[planner_server / NavFn] --> CTRL[controller_server / DWB]
        BT[bt_navigator] --> PLAN
        BT --> CTRL
        BT --> BEH[behavior_server]
        LM[lifecycle_manager] -.-> BT
    end
    subgraph mission["warehouse_amr_mission"]
        FSM[MissionMachine] <--> SRV[mission_server]
        SRV --> REC[JsonlRecorder]
        BENCH[bench_goals] --> JSON[(Benchmark JSON)]
    end
    RSP -->|/robot_description| GR
    DC -->|Odometry transform| AMCL
    AMCL -->|Map transform| PLAN
    SRV -->|NavigateToPose| BT
    SRV -->|/mission/state and /mission/report| MON[External monitor]
    BENCH -->|NavigateToPose| BT
```

The [mission server](../warehouse_amr_mission/warehouse_amr_mission/mission_server.py) sends action requests. Nav2 controls motion. This avoids introducing another velocity command source into `twist_mux`. The goal benchmark is a separate action client. Run it independently of the mission demo.

## Mission transitions

The [state machine](../warehouse_amr_mission/warehouse_amr_mission/mission_fsm.py) represents a delivery as two navigation legs and a timed pickup. The [default configuration](../warehouse_amr_mission/config/mission_params.yaml) sets a 2 s pickup, a 120 s mission timeout and a 1 s watchdog period.

| Current state | Event | Next state |
| --- | --- | --- |
| `IDLE` | `ASSIGN` | `GO_TO_PICK` |
| `IDLE` | `ABORT` | `IDLE` |
| `GO_TO_PICK` | `NAV_OK` | `PICKING` |
| `GO_TO_PICK` | `NAV_FAIL` or `TIMEOUT` | Retry `GO_TO_PICK` |
| `PICKING` | `PICK_OK` | `GO_TO_DROP` |
| `PICKING` | `PICK_FAIL` | Retry `GO_TO_PICK` |
| `PICKING` | `TIMEOUT` | `FAILED` |
| `GO_TO_DROP` | `NAV_OK` | `DONE` |
| `GO_TO_DROP` | `NAV_FAIL` or `TIMEOUT` | Retry `GO_TO_DROP` |
| Any active state | `ABORT` | `FAILED` |
| `DONE` or `FAILED` | `RESET` | `IDLE` |

Retry transitions increment `nav_failures`. The counter resets between missions and persists across legs. With `max_nav_retries=2` the third retryable failure ends the mission. A pending request blocks duplicate dispatch. Tokens isolate [stale action callbacks](../warehouse_amr_mission/test/test_goal_lifecycle.py) from subsequent requests.

The server publishes a JSON transition on `/mission/state` and a final result on `/mission/report`. An optional `metrics_path` enables JSONL logging. Failure notes include `nav_failed`, `timeout` and `aborted`.

## Humble integration

| Component | Current behavior |
| --- | --- |
| Controllers | [Simulation launch](../warehouse_amr_description/launch/launch_sim.launch.py) invokes `spawner`, the Humble executable that replaced `spawner.py`. |
| Navigation | The wrapper loads `nav2_bringup/bringup_launch.py`, including the map server, AMCL and lifecycle management. The legacy Foxy list referenced `nav2_recoveries/recoveries_server`, `default_bt_xml_filename` and `navigate_w_replanning_and_recovery.xml`. |
| World | [Full launch](../warehouse_amr_description/launch/bringup_sim.launch.py) accepts `world:=` and defaults to `worlds/warehouse.world`. |
| Parameters | The [Humble configuration](../warehouse_amr_description/config/nav2_params.yaml) documents local overrides and removes Foxy-era sections such as `amcl_map_client` and `recoveries_server`. |
| Tests | `make unit` runs the mission suite without Gazebo or ROS. [CI](../.github/workflows/ci.yml) also builds the workspace and checks launch arguments. |

## Frames and units

- The [synthetic map](../warehouse_amr_description/maps/warehouse.yaml) covers 10 × 6 m at 0.05 m per pixel with origin `[0, 0, 0]`. The PGM uses 255 for free space and 0 for occupied space.
- The map and Gazebo world share coordinates. AMCL starts at `(0.9 m, 0.6 m, 0 rad)` in the demo. Disable `set_initial_pose` and provide an appropriate initial pose for a surveyed map.
- The [chassis](../warehouse_amr_description/description/robot_core.xacro) measures 0.335 × 0.265 × 0.138 m. The wheels have a 0.033 m radius and a 0.297 m separation. The ground frame is `base_footprint`. Both costmaps use a 0.25 m circular robot radius.

## Measurement boundary

[Random-goal trials](BENCHMARK.md) measure completion and elapsed time from dispatch. Localization accuracy needs separate ground truth. The trial data do not establish trajectory smoothness, energy consumption or fleet scheduling efficiency. See the [implementation index](INTERVIEW_QA.md) for controller settings and extension points.
