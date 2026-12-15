# Nav2 benchmark protocol

The [goal benchmark](../warehouse_amr_mission/warehouse_amr_mission/bench_goals.py) sends one `NavigateToPose` request per trial. It records the interval from dispatch to completion or timeout. Only `STATUS_SUCCEEDED` counts as success. No navigation or physical-robot benchmark results are currently committed.

| Level | Coverage | Execution |
| --- | --- | --- |
| L1 · Unit tests | Mission transitions, retries, timeouts, callbacks and metrics | `make unit` without ROS or Gazebo |
| L2 · Simulation | Navigation success rate and duration | `make bench` against a running Gazebo and Nav2 instance. Allow roughly 5–15 minutes, depending on the simulator rate and failures. |
| L3 · Hardware | The same navigation protocol with a physical chassis and LiDAR | Planned. Duration depends on the site. |

The [ROS workflow](../.github/workflows/ci.yml) runs L1, validates YAML, builds packages and parses launch arguments. A manual workflow dispatch runs those same checks. The Gazebo benchmark runs separately.

## Run L2

Follow the [workspace setup](../README.md) first. Source the workspace in both terminals. Launch one robot in the first terminal.

```bash
source ~/ros2_ws/install/setup.bash
ros2 launch warehouse_amr_description bringup_sim.launch.py gui:=false rviz:=false
```

After Nav2 activates, run the benchmark from the repository root in the second terminal. Keep the mission demo stopped so only the benchmark dispatches goals.

```bash
source ~/ros2_ws/install/setup.bash
ros2 run warehouse_amr_mission bench_goals --ros-args \
    -p n_goals:=25 \
    -p seed:=7 \
    -p goal_timeout_s:=60.0 \
    -p out_json:=docs/benchmarks/latest.json
```

The node defaults to 20 goals. Both the command above and `make bench` request 25. Seed 7 draws poses uniformly from the configured rectangle in the map frame. The sampler does not check the occupancy map. The default completion threshold is `success_threshold:=0.9`. A completed run exits with code 0 at or above that rate and 1 below it.

After reviewing the run and recording its metadata, refresh the [README](../README.md) from the repository root.

```bash
python3 scripts/render_bench_table.py docs/benchmarks/latest.json
```

## Reporting and artifacts

The [metrics module](../warehouse_amr_mission/warehouse_amr_mission/metrics.py) writes `docs/benchmarks/latest.json` with three fields. The [table generator](../scripts/render_bench_table.py) reads `summary` and `meta` and replaces the marked benchmark block. Follow the [artifact policy](benchmarks/README.md) when committing results.

| Field | Contents |
| --- | --- |
| `meta` | The node sets `sim` and `goals`. Record the source revision (`git_sha`), timestamp, CPU, seed, timeout, clock setting and simulator real-time factor alongside the run. |
| `summary` | `missions`, `succeeded`, `failed`, `success_rate`, mean, P50, P95 and maximum duration in seconds, mean navigation goals, total retries and `failure_reasons`. |
| `rows` | One record per goal with `mission_id`, `outcome`, `duration_s`, `nav_goals`, `nav_failures`, `retries_used`, `started_at`, `ended_at` and `note`. Use `duration_s` directly. The goal runner leaves the absolute time fields at their defaults. |

Report all trials, including failures, with the sample count and duration percentiles. The goal runner records `goal_timeout`, `cancelled`, `goal_rejected` or `status_<code>` in the notes. Its rows have one goal and zero mission retries. The mission server logs multi-leg jobs separately and can report `nav_failed`.

Durations use the node clock. Keep `use_sim_time` consistent between trials and record the real-time factor from `/gazebo/performance_metrics` when available. Label hardware and simulation results separately.

## Planned localization study

The [v0.3 study](ROADMAP.md) requires the robot's Gazebo pose and the AMCL estimate in a common frame. Select the correct model from `/gazebo/model_states` and time-align it with `/amcl_pose`. A shared simulation clock is essential. Reject pairs more than one frame apart.

```python
# Proposed subscriber setup and error calculation for aligned poses.
self.create_subscription(ModelStates, '/gazebo/model_states', self.on_truth, 10)
self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self.on_est, 10)

def position_error(estimate, truth):
    dx = estimate.pose.pose.position.x - truth.position.x
    dy = estimate.pose.pose.position.y - truth.position.y
    return math.hypot(dx, dy)
```

Report sample count, RMSE, P50 and P95 separately for stationary and moving trials. The snippet illustrates the calculation. Timestamp alignment and acquisition are pending.

## Planned hardware protocol

Use the same surveyed map for initial poses and goals. With the robot and sensors running, start asynchronous mapping, cover the test area and save the resulting map from another terminal.

```bash
ros2 launch warehouse_amr_description slam_launch.launch.py use_sim_time:=false
```

```bash
ros2 run nav2_map_server map_saver_cli -f warehouse --ros-args -p use_sim_time:=false
```

On the target platform, record floor conditions, lighting and sensor type, including any structured-light or time-of-flight cameras. Measure `ros2 topic hz /scan` and `ros2 topic hz /cmd_vel` to identify serial or CPU bottlenecks. Repeat the run after a power cycle. The repository does not include a verified Jetson deployment.
