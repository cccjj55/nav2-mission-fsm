# Development roadmap

The following tests and thresholds are proposed work. Current simulation results and limitations are in the [project overview](../README.md).

## v0.3 · Moving obstacles and odometry

Estimated effort is 4–6 weeks.

| Experiment | Proposed changes | Acceptance test |
| --- | --- | --- |
| Pedestrian crossings | Feed depth points into the local voxel layer alongside the existing scan input. Add a 0.4 m forward stop zone with `nav2_collision_monitor`. Extend `bench_goals` with a proposed `--pedestrians N` option for actors crossing at 0.8 m/s. | Across 100 goals and 20 crossings, require zero collisions, a P95 of at most two replans and at least 90% successful goals. For a single lateral crossing, target at most one replan. |
| Wheel and IMU fusion | Add `description/imu.xacro` with `libgazebo_ros_imu_sensor.so`. Fuse `/odom` and `/imu/data` with `robot_localization`. Publish `/odometry/filtered` and let the EKF own the odometry transform used by AMCL. Disable `enable_odom_tf` on the drive controller. | Compare the final position errors of wheel-only and fused odometry on a straight 10 m out-and-back course. |
| Localization | Add `bench_localization.py` to align `/gazebo/model_states` and `/amcl_pose`. | Publish sample counts, conditions, RMSE, P50 and P95 for separate static and moving trials. |

Relevant files include [Nav2 parameters](../warehouse_amr_description/config/nav2_params.yaml), [controllers](../warehouse_amr_description/config/my_controllers.yaml), [the Gazebo world](../warehouse_amr_description/worlds/warehouse.world) and [the goal benchmark](../warehouse_amr_mission/warehouse_amr_mission/bench_goals.py).

## v0.4 · Multi-robot dispatch

Estimated effort is 4–5 weeks. A proposed `multi_agent_allocator` would auction missions among namespaced servers such as `/amr_1/navigate_to_pose`. Aggregate per-robot outcomes by mission ID. Start with collision monitoring and priorities, then evaluate space-time reservations for conflicting paths.

**Target.** Complete 60 missions with three robots, lose no assignments and reduce total completion time by at least 40% against a serial single-robot run. The [kinematic fleet study](PROJECT_BRIEF_fleet.md) uses a separate simulator.

## v0.5 · Charging dock

Estimated effort is 3–4 weeks. An ArUco or reflector detector would publish `/dock_pose`. A dedicated low-speed controller would take over the final 0.5 m using torque or contact feedback. Add `DOCKING` and `CHARGING` to the state machine.

**Target.** Over 20 attempts, require at least 90% successful docks, a mean time of at most 20 seconds and zero false activations.

## v1.0 · Physical robot and policy interface

Replace the external `diffdrive_arduino` dependency with a custom `ros2_control` `SystemInterface`. Save physical trials in `docs/benchmarks/hardware_*.json` and report them separately from simulation.

A proposed policy adapter would convert language or image inputs into subgoals. The [mission server](../warehouse_amr_mission/warehouse_amr_mission/mission_server.py) would retain navigation and failure handling.

```python
from dataclasses import dataclass

@dataclass
class SubgoalPlan:
    instruction: str
    waypoints: list[tuple[float, float, float]]
    grasp_pose: tuple[float, float, float] | None
    confidence: float
```

The current [Mission](../warehouse_amr_mission/warehouse_amr_mission/mission_fsm.py) accepts pickup and delivery poses. A waypoint sequence and a grasp command need an adapter.

## Scope

Keep SLAM Toolbox for mapping and existing Nav2 controllers for differential drive. Reconsider controller development for high-speed or Ackermann vehicles. A possible v2 Isaac Sim port depends on a need for reinforcement-learning experiments.
