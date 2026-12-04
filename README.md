# ROS 2 Warehouse AMR

**仓储自主移动机器人（AMR）软件栈：Nav2 导航 + 任务状态机 + 可复现基准。**
ROS 2 Humble · Gazebo Classic · 差速底盘 · 一条命令起全栈。

[![ci](https://github.com/cccjj55/nav2-mission-fsm/actions/workflows/ci.yml/badge.svg)](https://github.com/cccjj55/nav2-mission-fsm/actions/workflows/ci.yml)

> **Why keep the mission FSM free of ROS imports**: On real robotics integration days (learned the hard way on competition vehicles), retry budgets, goal cancellations, and watchdog timeouts are the first things that break under stress—and the slowest things to test if every branch needs Gazebo running. Putting pure-Python transitions in `mission_fsm.py` lets 24 state-machine tests finish in 0.2 s, while `mission_server.py` stays a thin async Nav2 adapter.
[![ROS 2](https://img.shields.io/badge/ROS%202-Humble-blue)](https://docs.ros.org/en/humble/)
[![License](https://img.shields.io/badge/license-MIT-green)](LICENSE)
[![tests](https://img.shields.io/badge/unit%20tests-24%20passing-brightgreen)](warehouse_amr_mission/test)

<!-- 录一段 20 秒 GIF 放在这里，转化率最高的位置，做法见 docs/DEMO.md -->
<!-- ![demo](docs/media/demo.gif) -->

> **状态 / Status**
> 仿真链路已验证（Gazebo Classic + Nav2 Humble，CI 每次构建并解析全部 launch）。
> 真实底盘集成进行中：`ros2_control` 硬件插件用的是社区包 `diffdrive_arduino`，
> 尚未在本仓库内完成实车验证，因此这里**不发布任何实车指标**。
> 上游派生文件与原创文件的边界见 [`NOTICE.md`](NOTICE.md)。

---

> **课题说明**：本项目按"场景 → 相关工作 → 方法 → 实验 → 局限 → 复现"的结构整理，见 [docs/PROJECT_BRIEF_fleet.md](docs/PROJECT_BRIEF_fleet.md)。
>
> 平台设计（资产 / 场景 / 视觉 / 并行评测五层）与验收标准见 [docs/REQUIREMENTS_platform.md](docs/REQUIREMENTS_platform.md)，场景前提与需求见 [docs/REQUIREMENTS_fleet.md](docs/REQUIREMENTS_fleet.md)。

## Simulation platform tooling (`warehouse_amr_platform`)

Two utilities that sit under every scenario, plus the acceptance report for both:

| tool | what it answers | measured |
| --- | --- | --- |
| `asset_check` | will this robot description silently break physics? | UR5e: 7/7 bodies clean, 20 meshes resolved, inertia positive-definite + triangle inequality |
| `render_probe` | how fast can we render, and is the depth buffer honest? | **29.3 fps @ 640×480** on the UR5e scene (34.1 ms/frame); plane depth error **0.000** |

The counter-example matters as much as the pass: a `mass = 0`, a `diaginertia` with a negative
principal moment, a triangle-inequality violation and a missing mesh are all caught by unit tests —
because every engine loads those files happily and then simulates nonsense.

**The 8× warning**: a flat cube scene renders at 236 fps on the same machine while the UR5e scene
renders at 29.3 fps. Scene complexity, not resolution, sets the budget — which is why a rendering
number is only usable with the scene named next to it.

### Domain randomisation, measured

Scenes are generated from one `SceneSpec` + seed (byte-identical MJCF for the same seed), with four
randomisation axes: light intensity, colour temperature, camera jitter, material hue mixing.

| level | recall | mean pixel error |
| --- | --- | --- |
| L0 (none) | 100% | 1.4 px |
| L1 (light) | 100% | 1.3 px |
| L2 (+colour temp, mild material) | 100% | 1.4 px |
| L3 (+camera jitter) | 90% | 1.9 px |
| L4 (strong material mixing) | **68%** | 1.4 px |

Lighting and colour temperature do **nothing** to a hue-based detector; hue mixing does. And the
failure is *missed detections*, not biased ones — a distinction that decides whether a policy grabs
nothing or grabs slightly wrong. Full report: [docs/VISION_REPORT.md](docs/VISION_REPORT.md).

### Pick task: randomisation is easy, occlusion is not

UR5e + suction cup, 6D damped-least-squares IK, joint speed clamped to 2.5 rad/s (without the clamp
the IK "teleports" the arm and cycle time becomes fiction — it measured 0.35 s before the clamp).

| condition | success | cycle | IK residual |
| --- | --- | --- | --- |
| L0–L4: position ±5 cm, yaw ±28°, size ±5 mm, light ±40% | **8/8 at every level** | 1.31–1.34 s | 3.5–4.9 mm |
| L5: shelf roof 5 cm above the pick zone, top-down approach | **3/6** | 4.14 s | 51.1 mm |
| L5 + naive side approach (no reachability check) | **0/6** | 6.00 s | 317.4 mm |
| L5 with a collider on the tool, fixed top-down | **0/4** | 2.74 s | — (shelf blocks the cup) |
| L5 with collider + reachability planner | **0/4** | 6.93 s | picks `left-30`, then the cup scrapes the shelf |

Workspace jitter does nothing to a 0.85 m arm — which is exactly why "we randomised the domain" is a
weak claim on an easy task. Occlusion is what breaks the pick. And the side approach I added as a fix
made it *worse*: it ignored orientation reachability. That failure is documented rather than deleted.
With a real collider on the cup, the earlier 2/4 "successes" under the shelf disappeared — they were
the arm passing through geometry. And the planner that fixes reachability still fails, because
**endpoint IK feasibility is not path feasibility**: the missing piece is collision-checked path
planning. Full report: [docs/GRASP_REPORT.md](docs/GRASP_REPORT.md).

See [docs/PLATFORM_REPORT.md](docs/PLATFORM_REPORT.md) for the full report and the updated
acceptance matrix against [docs/REQUIREMENTS_platform.md](docs/REQUIREMENTS_platform.md).

```bash
cd warehouse_amr_platform
PYTHONPATH=. python -m pytest tests -q                                       # 9 checks
PYTHONPATH=. python -m warehouse_amr_platform.asset_check model.xml out.json
PYTHONPATH=. python -m warehouse_amr_platform.render_probe scene.xml 640 480 30 out_prefix
```

## Fleet traffic simulation (`warehouse_amr_fleet`)

The ROS stack above answers "can one robot do the mission". This package answers the question a
logistics operator actually asks: **how many orders per hour does a fleet of N robots move through
these aisles, and where does that stop scaling?**

Kinematic on purpose: traffic, not wheel slip, is the limit at warehouse scale.

- **Layout**: shelf blocks with one-way racetrack aisles (right along even rows, down at the right
  wall, left along odd rows, up at the left). Head-on meetings are impossible by construction.
- **Occupancy**: a robot occupies the cell it is heading into, and occupancy moves with the robot in
  the same instruction — freeing a cell while its owner still stands there is a teleport, and the
  first version of this module did exactly that (23–8 000 "collisions" per run).
- **Determinism**: robots are served in id order and every parameter derives from one seed, so a
  scenario is reproducible from its seed alone.
- **Speed spread**: each robot gets a 0.8–1.2× speed multiplier, which is what makes platoons and
  waiting appear at all.

### Throughput (300 s simulated, mean of 6 seeds)

| robots | orders/run | orders/hour | mean wait per order (s) | collisions |
| --- | --- | --- | --- | --- |
| 2 | 8.0 | 96 | 4.6 | 0 |
| 4 | 13.8 | 166 | 7.7 | 0 |
| 8 | 29.3 | 352 | 7.5 | 0 |
| 12 | 44.7 | 536 | 8.1 | 0 |
| 16 | 60.8 | 730 | 8.4 | 0 |

Eight times the robots buys 7.6× the throughput, and the gap shows up as waiting rather than as
collisions — which is what a traffic model is supposed to produce.

### Parallel sweep: the same lesson as the MuJoCo benchmark

30 scenarios (5 fleet sizes × 6 seeds), run serially and then over 12 worker processes:

| simulated seconds per scenario | serial | 12 processes | speedup | checksum |
| --- | --- | --- | --- | --- |
| 300 s | 1.49 s | 0.48 s | **3.08×** | identical |
| 900 s | 10.84 s | 1.03 s | **10.56×** | identical |

Short scenarios are dominated by process start-up and pickling; make each task three times longer and
the same code reaches 10.6× on 12 cores. The checksum is printed on both sides so a parallel run that
drops or reorders work fails loudly instead of averaging itself away.

```bash
cd warehouse_amr_fleet
PYTHONPATH=. python -m pytest tests -q                              # 8 invariants, ~0.6 s
PYTHONPATH=. python -m warehouse_amr_fleet.bench --robots 2,4,8,12,16 --seeds 6 --seconds 300 \
    --workers 12 --out results/fleet.csv
```

**Boundary**: no rigid-body physics and no ROS runtime — this is a traffic and throughput model. The
Gazebo/Nav2 stack above is what validates a single robot; this package is what validates a fleet plan.

## 结果一览 / At a glance

| 项 | 现在 |
| --- | --- |
| 定位-规划-控制 | Nav2 + AMCL + ros2_control + Gazebo Classic，`bringup_sim.launch.py` 一条命令起全栈 |
| 任务层 | 与 ROS 解耦的状态机（每段航点重试上限 + 整单超时看门狗）；24 个 pytest，CI 里 0.2 s 跑完 |
| 度量层 | 随机 25 个目标压测 → JSONL → 成功率 / P50 / P95 / 失败原因（超时·取消·被拒），脚本回写 README |
| 修过的坑 | `spawner.py`→`spawner`、Foxy 时代导航节点列表、AMCL 初始位姿落在地图原点；`CHANGELOG.md` 逐条记根因 |
| 边界 | 仿真链路已验证；实车需自备 `diffdrive_arduino` 硬件插件，仓库里没有 |

---

## 这是什么

大多数 ROS 2 导航仓库停在"能跟着教程跑起来"。这个仓库补的是后面那半段：**任务怎么被调度、
失败怎么被处理、结果怎么被度量**。

三个自研部分（其余全部复用官方栈，见"边界"一节）：

| 模块 | 文件 | 说明 |
| --- | --- | --- |
| 任务状态机 | [`mission_fsm.py`](warehouse_amr_mission/warehouse_amr_mission/mission_fsm.py) | 显式迁移表 + 重试预算 + 超时看门狗，**零 ROS 依赖**，24 个单测覆盖全分支 |
| 任务执行器 | [`mission_server.py`](warehouse_amr_mission/warehouse_amr_mission/mission_server.py) | Nav2 `NavigateToPose` 异步链接力，不阻塞 executor，状态迁移以 JSON 发布 |
| 基准工具 | [`bench_goals.py`](warehouse_amr_mission/warehouse_amr_mission/bench_goals.py) + [`metrics.py`](warehouse_amr_mission/warehouse_amr_mission/metrics.py) | 随机目标压测 → JSONL/JSON → README 表格，成功率可当 CI 门禁 |

## 30 秒跑起来

```bash
# 依赖：Ubuntu 22.04 + ROS 2 Humble + Gazebo Classic
sudo apt install -y ros-humble-navigation2 ros-humble-nav2-bringup \
                    ros-humble-slam-toolbox ros-humble-twist-mux \
                    ros-humble-ros2-control ros-humble-ros2-controllers \
                    ros-humble-gazebo-ros-pkgs

git clone https://github.com/cccjj55/nav2-mission-fsm.git ~/ros2_ws/src/nav2-mission-fsm
cd ~/ros2_ws && colcon build --symlink-install && source install/setup.bash

ros2 launch warehouse_amr_description bringup_sim.launch.py     # Gazebo + AMCL + Nav2 + RViz
ros2 launch warehouse_amr_mission mission.launch.py             # 跑 3 个 demo 配送任务
```

容器：

```bash
docker build -f docker/Dockerfile -t warehouse-amr:humble .
docker run --rm -it warehouse-amr:humble ros2 launch warehouse_amr_description bringup_sim.launch.py gui:=false rviz:=false
```

其他目标：`make help`（`make unit` 单测 / `make bench` 压测 / `make table` 刷新本文表格 / `make map` 重生成示例地图）。

## 系统架构

```mermaid
graph LR
    A[Gazebo world<br/>10 m × 6 m 货架] --> B[gazebo_ros2_control]
    B --> C[diff_drive_controller]
    C -->|/odom,/tf| D[AMCL]
    E[map_server<br/>maps/warehouse.yaml] --> D
    D --> F[planner_server<br/>NavFn]
    F --> G[controller_server<br/>DWB 20 Hz]
    H[bt_navigator] --> F
    H --> G
    I[mission_server] -->|NavigateToPose action| H
    J[mission_fsm] <--> I
    I --> K[(metrics JSONL)]
    L[bench_goals] -->|随机 goal| H
    L --> K
```

细版节点图、坐标系约定、状态迁移表见 [`docs/ARCHITECTURE.md`](docs/ARCHITECTURE.md)。

## 实现了什么 / 没实现什么

| 能力 | 状态 | 证据 |
| --- | --- | --- |
| 差速底盘 URDF/Xacro + ros2_control 仿真 | ✅ | `warehouse_amr_description/description/` |
| 仓储世界（货架 / 通道 / 充电座） | ✅ | `worlds/warehouse.world` |
| Nav2 定位 + 规划 + 控制（Humble 参数） | ✅ | `config/nav2_params.yaml` |
| 建图模式（slam_toolbox 异步） | ✅ | `launch/slam_launch.launch.py` |
| 任务状态机（重试 / 超时 / 失败原因） | ✅ | `mission_fsm.py` + 24 单测 |
| 端到端随机目标压测 + 指标落盘 | ✅ | `bench_goals.py`, `metrics.py` |
| CI（构建 + launch 解析 + 单测） | ✅ | `.github/workflows/ci.yml` |
| 地图 | ⚠️ 合成示例图 | `maps/` 由 `scripts/make_demo_map.py` 生成，**不是**建图产物；真实建图命令见 `docs/BENCHMARK.md` |
| 实车验证 | ❌ 未完成 | 硬件插件为社区包，无实车指标 |
| 动态障碍物（行人/叉车） | ❌ 未实现 | Roadmap v0.3 |
| IMU / EKF 里程计融合 | ❌ 未实现 | Roadmap v0.3 |
| 多机调度 | ❌ 未实现 | Roadmap v0.4 |
| 自动充电对接 | ❌ 未实现 | Roadmap v0.5 |

## Benchmark（可复现）

<!-- BENCH:START -->
| 指标 / metric | 值 / value |
| --- | --- |
| 任务数 missions | — |
| 成功率 success rate | — |
| 单任务耗时 mean | — |
| 单任务耗时 P50 | — |
| 单任务耗时 P95 | — |
| 导航目标数/任务 mean | — |
| 重试次数合计 retries | — |
| 失败原因 failure reasons | — |
<!-- BENCH:END -->

> 表格由 `make bench`（跑 25 个随机目标）→ `make table` 自动写入，数据源是
> `docs/benchmarks/latest.json`。本表当前为空，因为仓库里还没有提交基准运行结果——
> **在拿到真实数据前，这里不会出现任何估算值。**
>
> 口径（写论文/汇报都按这个说）：一个 goal 从 `NavigateToPose` 发出到返回
> `STATUS_SUCCEEDED` 记为成功；超时、取消、被拒都算失败并分原因统计；n、P50/P95、
> 环境（仿真 real-time factor / 硬件型号）一起报。详见 [`docs/BENCHMARK.md`](docs/BENCHMARK.md)。

## 仓库结构

```
nav2-mission-fsm/
├── warehouse_amr_description/        # CMake 包：机器人描述 + 世界 + 地图 + Nav2 参数 + launch
│   ├── description/                  #   URDF/Xacro（底盘、LiDAR、深度相机、ros2_control）
│   ├── config/                       #   nav2_params.yaml（Humble 官方模板 + 本车 delta）、控制器、twist_mux、RViz
│   ├── launch/                       #   launch_sim / bringup_sim / navigation_launch / slam_launch / rsp / launch_robot
│   ├── worlds/warehouse.world        #   货架 + 通道 + 充电座，与地图同坐标系
│   └── maps/warehouse.{yaml,pgm}     #   合成示例图（脚本生成，非建图产物）
├── warehouse_amr_mission/            # Python 包：任务层 + 度量层
│   ├── warehouse_amr_mission/
│   │   ├── mission_fsm.py            #   状态机（无 ROS 依赖）
│   │   ├── mission_server.py         #   Nav2 action 调度 + JSON 状态发布
│   │   ├── bench_goals.py            #   随机目标压测
│   │   └── metrics.py                #   记录 / 聚合 / 渲染 README 表格
│   └── test/                         #   24 个单测（pytest，无需 ROS）
├── scripts/                          # make_demo_map.py, render_bench_table.py
├── docs/                             # ARCHITECTURE / BENCHMARK / DEMO / INTERVIEW_QA / ROADMAP
├── docker/                           # 可复现构建
└── Makefile                          # build / unit / sim / bench / table / map
```

## 工程决策（面试里真正会被追问的部分）

**1. 导航栈包装官方 `nav2_bringup`，不自己维护节点列表。**
旧版是手抄的 Foxy launch（`nav2_recoveries/recoveries_server`、`default_bt_xml_filename`、
`navigate_w_replanning_and_recovery.xml`），在 Humble 上一个都起不来，且没有 `map_server`/`amcl`。
现在 `launch/navigation_launch.py` 只做参数覆写，版本漂移交给上游，diff 可审查。

**2. 状态机与 ROS 解耦。**
`mission_fsm.py` 只依赖 `enum`/`dataclasses`，因此重试预算、超时、非法事件这些最容易写错的
分支能在 0.2 秒内跑完 24 个用例。ROS 层只负责"把 action 结果翻译成事件"。

**3. 异步链接力，不阻塞 executor。**
`send_goal_async → get_result_async → callback` 串起来，另配 1 Hz 看门狗；任何一步挂住，
超时分支仍然可达。（反面教材：在定时器里 `spin_until_future_complete`，Nav2 一慢就死锁。）

**4. 指标产出链固定为"跑 → JSONL → 聚合 → README 表格"。**
`metrics.py` 是纯标准库，CI 里能跑；README 的数字带 `commit sha` 和环境列，
避免"改了参数没重测就改 README"。

**5. 参数文件从上游模板重生成，改动写在文件头。**
`config/nav2_params.yaml` 顶部列了 4 处 delta（`robot_radius`、`max_vel_x`、`xy_goal_tolerance`、
AMCL 初始位姿）。下次同步上游时不用猜。

## Roadmap

见 [`docs/ROADMAP.md`](docs/ROADMAP.md)：v0.3 动态障碍 + EKF → v0.4 多机任务分配 →
v0.5 自动充电对接 → v1.0 实车与策略接口（VLA 子目标接入点）。

## 边界与致谢

- **原创**：`warehouse_amr_mission/**`、`launch/{launch_sim,bringup_sim,navigation_launch,slam_launch,launch_robot}.launch.py`、
  `config/nav2_params.yaml`、`worlds/`、`maps/`、`scripts/`、`docs/`、`docker/`、CI。
- **派生自** [articubot_one](https://github.com/joshnewans/articubot_one)（Josh Newans, MIT）：
  `description/*.xacro`、`rsp/joystick/camera` launch 骨架、`my_controllers.yaml`、RViz 布局。
  逐文件清单见 [`NOTICE.md`](NOTICE.md)，原版权声明保留在 [`LICENSE`](LICENSE)。
- 导航/建图/控制本体属于 [Nav2](https://github.com/ros-navigation/navigation2) 与
  [slam_toolbox](https://github.com/SteveMacenski/slam_toolbox)，本仓库提供的是参数、集成与任务层。

## 作者

**陈泽一 (Chen Zeyi)** · 浙江大学（机械工程，M.Sc.）  
issues / PR 都看，复现不了的环境问题请附 `ros2 doctor --report`。

## 相关

- [servo-frame-probe](https://github.com/cccjj55/servo-frame-probe) — 下位机二进制帧协议（CRC-16/CCITT-FALSE）与串口 jitter 剖析工具
- [lerobot-qc-pipeline](https://github.com/cccjj55/lerobot-qc-pipeline) — 示教轨迹重采样与 MAD 异常段清洗管线
- [sim-claims-ledger](https://github.com/cccjj55/sim-claims-ledger) — 仿真/控制性能声明核验账本
