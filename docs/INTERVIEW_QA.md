# Implementation index

The warehouse stack uses upstream Nav2 for navigation. This index maps mission behavior, robot configuration and measurement to their implementation. The [architecture](ARCHITECTURE.md) covers the single-robot stack. The [roadmap](ROADMAP.md) separates proposed experiments from current features.

## Mission execution

| Component | Implementation |
| --- | --- |
| [Mission state machine](../warehouse_amr_mission/warehouse_amr_mission/mission_fsm.py) | `Mission` stores pickup and delivery poses in the map frame. An explicit transition table keeps retries, deadlines and terminal states testable with Python alone. |
| [Nav2 client](../warehouse_amr_mission/warehouse_amr_mission/mission_server.py) | The server chains action futures, tracks a token per request and cancels late acceptances. Pickup is a timed stop. |
| [Recovery](../warehouse_amr_description/config/nav2_params.yaml) | Nav2 can spin, back up or wait to clear a local blockage. The mission layer counts retryable failures, resends goals and records `FAILED` when the budget runs out. |
| [Regression tests](../warehouse_amr_mission/test) | `make unit` checks transitions, retries, invalid events, timeouts, metrics and asynchronous callbacks. |

The mission follows a fixed sequence. Nav2 handles reactive behavior through `bt_navigator`. More complex interrupt and recovery policies could justify a separate mission behavior tree.

## Navigation and robot configuration

- **Startup.** [navigation_launch.py](../warehouse_amr_description/launch/navigation_launch.py) includes `nav2_bringup` with `autostart:=true`. Lifecycle managers configure and activate the map, localization and navigation nodes in sequence.
- **Controller.** [FollowPath](../warehouse_amr_description/config/nav2_params.yaml) uses DWB at 20 Hz, a 50 ms control interval, with a 0.5 m/s limit. It samples trajectories over 1.7 s with `vx_samples=20`, `vy_samples=5` and `vtheta_samples=20`. At 5 Hz the update interval would grow to 200 ms. Monitor tracking in tight aisles when changing the rate.
- **Alternatives.** The static warehouse uses the Humble DWB configuration. A comparison with TEB or MPPI would need controller-specific tuning and CPU measurements on the target platform. Testing `nav2_mppi_controller::MPPIController` requires replacing `FollowPath.plugin` and configuring its critics. No comparative results are available.
- **Clearance.** A 0.335 × 0.265 m chassis has a circumscribed radius of about 0.214 m. The costmaps use a 0.25 m robot radius, 0.55 m inflation radius and cost scaling factor of 3.0. For a failed plan in a 2 m aisle, inspect the inflated costs on both sides and the remaining traversable cells.
- **Sensors.** LiDAR scans feed the global obstacle layer and the local voxel layer. Brief or intermittent returns can miss a moving object. Depth point clouds, costmap speed filters and crossing tests are planned.
- **Odometry.** [The differential-drive controller](../warehouse_amr_description/config/my_controllers.yaml) supplies wheel odometry. The planned EKF would fuse `/odom` and `/imu/data` and publish filtered odometry with one owner for the odometry transform.

For startup failures, check the controller executable name (`spawner` on Humble), the AMCL initial pose and the loaded map. The map origin is a poor starting pose for this layout. See the [change history](../CHANGELOG.md).

## Measurements and deployment

| Task | Entry point |
| --- | --- |
| Navigation outcomes | [bench_goals.py](../warehouse_amr_mission/warehouse_amr_mission/bench_goals.py) measures random goals from dispatch through completion. Report the sample count, success rate, P50, P95 and separate failure reasons. |
| Result processing | [metrics.py](../warehouse_amr_mission/warehouse_amr_mission/metrics.py) aggregates mission JSONL or benchmark rows. [render_bench_table.py](../scripts/render_bench_table.py) updates the README from summary JSON. |
| Build and launch checks | [CI](../.github/workflows/ci.yml) runs unit tests, parses YAML, builds with `colcon` and checks both launch entry points with `--show-args`. The [container](../docker/Dockerfile) targets Humble. |
| Localization experiment | The [benchmark protocol](BENCHMARK.md) describes comparing `/amcl_pose` with Gazebo ground truth. Static and moving accuracy require separate measurements. |
| Runtime diagnostics | Record the real-time factor from `/gazebo/performance_metrics` when available. Use `ros2 topic hz /scan` and `ros2 topic hz /cmd_vel` to check update rates. On Jetson, test a `colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release` build and log thermal throttling alongside controller timing. |

## Extension points

- **Multi-robot dispatch.** A central auction or Hungarian assignment could distribute jobs by `mission_id` to namespaced servers with goal preemption. Collision monitoring and priorities provide a starting point for evaluating space-time reservations.
- **Simulation migration.** Start with [the SDF world](../warehouse_amr_description/worlds/warehouse.world) in `gz sim`. Replace Classic launch integration with `ros_gz_sim`, migrate sensor plugins such as `libgazebo_ros_ray_sensor.so` and test `gz_ros2_control` against the existing controller interfaces.
- **Hardware.** The external `diffdrive_arduino` plugin is required for the current hardware path. A custom `hardware_interface::SystemInterface` would implement `on_init`, `on_configure`, `on_activate`, `read` and `write`. The read path converts encoder counts to joint states. The write path converts wheel velocity commands to the motor protocol.
- **Policy adapter.** A VLA or diffusion policy could turn instructions or images into discrete subgoals. An adapter would translate those into `Mission` waypoints while retaining Nav2 execution and the existing metrics.

The [attribution inventory](../NOTICE.md) covers the Xacro models, selected launch scaffolding, controller configuration and RViz layout derived from Josh Newans' MIT-licensed `articubot_one`. Repository-specific code covers simulation launch, Nav2 integration, maps, the warehouse world and mission execution.
