# 仓储机器人任务与仿真评测 · Warehouse AMR

**一张出库单，两类容易漏掉的故障。** 车驶向拣选台时，导航目标可能超时。机械臂到达指定位置时，吸盘也可能悬在箱子上方。这里分别用 ROS 2 / Nav2 任务状态机、MuJoCo 拣选回归和车队交通模型研究这些问题。三个模块可独立运行。

[导航任务代码](warehouse_amr_mission/warehouse_amr_mission/mission_server.py) · [抓取判分与复现](docs/GRASP_REPORT.md) · [三条原始记录](docs/pick_cases.jsonl) · [车队实验](docs/PROJECT_BRIEF_fleet.md)

![UR5e 三路 MuJoCo 实测回放，左侧稳定抬箱，中间工具偏高空抓，右侧触碰货架即停止](docs/img/pick_replay.gif)

**左**　目标 120 mm，箱体最终抬升 **119.6 mm**，连续 120 步保持在 117.68–119.57 mm。<br>
**中**　工具指令偏高 12 mm，末端到目标仅差 0.1 mm，仍因未接触判为失败。<br>
**右**　固定下探在第 457 步碰到悬挑板，立即停止。两次失败均未激活吸附约束。

这三条是固定输入的回归用例，画面由 MuJoCo 状态重放生成。吸附采用理想焊接约束，尚未验证真空吸力、滑移或实机性能。

## 我实现了什么

| 仓储环节 | 工程贡献 | 可以检查的证据 |
| --- | --- | --- |
| 导航派单 | 为每次 Nav2 请求分配独立标识。等待确认时防止重复派单，超时后隔离上一单迟到的成功回调 | [状态机](warehouse_amr_mission/warehouse_amr_mission/mission_fsm.py) · [回调回归](warehouse_amr_mission/test/test_goal_lifecycle.py) |
| 拣选验收 | 修复吸盘坐标与自身比较的恒真判断。逐步检查杯体接触与货架碰撞，按箱体位移和保持区间判分 | [判分逻辑](warehouse_amr_platform/warehouse_amr_platform/pick_task.py) · [回归测试](warehouse_amr_platform/tests/test_pick.py) |
| 场景与视觉 | 检查模型惯量、网格引用，生成可复现的光照、材质和相机扰动 | [资产与渲染](docs/PLATFORM_REPORT.md) · [漏检分析](docs/VISION_REPORT.md) |
| 车队容量 | 实现单向通道占用和多进程参数扫描，比较 2–16 台机器人在合成仓库中的等待与吞吐 | [交通模型](warehouse_amr_fleet/warehouse_amr_fleet/world.py) · [批量实验](warehouse_amr_fleet/warehouse_amr_fleet/bench.py) |

[![ROS CI](https://github.com/cccjj55/nav2-mission-fsm/actions/workflows/ci.yml/badge.svg)](https://github.com/cccjj55/nav2-mission-fsm/actions/workflows/ci.yml)
[![Platform CI](https://github.com/cccjj55/nav2-mission-fsm/actions/workflows/platform-ci.yml/badge.svg)](https://github.com/cccjj55/nav2-mission-fsm/actions/workflows/platform-ci.yml)
[![Fleet CI](https://github.com/cccjj55/nav2-mission-fsm/actions/workflows/fleet-ci.yml/badge.svg)](https://github.com/cccjj55/nav2-mission-fsm/actions/workflows/fleet-ci.yml)

## 先跑一个回归

从仓库根目录运行。任务层 29 项、车队 8 项测试均可脱离 ROS 执行。平台另有 35 项测试，完整运行需提供 UR5e 模型。

```bash
python -m pip install pytest
PYTHONPATH=warehouse_amr_mission:warehouse_amr_fleet python -m pytest warehouse_amr_mission/test warehouse_amr_fleet/tests -q
```

复现上方三路画面需准备 [Menagerie UR5e 资产和 Python 环境](docs/GRASP_REPORT.md)。省略 `--gif` 即可只跑判分。

```bash
cd warehouse_amr_platform
python -m warehouse_amr_platform.pick_replay "$UR5E_XML" --out pick_cases.jsonl --gif pick_replay.gif
```

[平台设计与验收](docs/REQUIREMENTS_platform.md) · [车队需求](docs/REQUIREMENTS_fleet.md) · [上游代码与授权](NOTICE.md)

## Simulation platform tooling (`warehouse_amr_platform`)

Two utilities that sit under every scenario, plus the acceptance report for both:

| tool | what it answers | measured |
| --- | --- | --- |
| `asset_check` | will this robot description silently break physics? | UR5e: 7/7 bodies clean, 20 meshes resolved, inertia positive-definite + triangle inequality |
| `render_probe` | how fast can we render, and is the depth buffer honest? | **29.3 fps @ 640×480** on the UR5e scene (34.1 ms/frame); plane depth error **0.000** |

The counter-example matters as much as the pass: a `mass = 0`, a `diaginertia` with a negative
principal moment, a triangle-inequality violation and a missing mesh are all caught by unit tests —
because a malformed asset can invalidate an entire sweep.

At the same resolution on this machine, a flat cube scene rendered at 236 fps and the UR5e scene at 29.3 fps.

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

In this sweep recall fell to 68% under strong material mixing. The mean position error among
detections stayed near 1.4 px. Full report in [docs/VISION_REPORT.md](docs/VISION_REPORT.md).

### Pick regression

A 12 mm tool-height bias leaves a 0.1 mm position residual at the commanded pose while
the suction cup misses the box. The [regression](docs/GRASP_REPORT.md) checks MuJoCo
contact pairs on every step, activates an ideal weld only after alignment, then verifies
the box height throughout a 240 ms hold. A shelf hit ends the episode immediately.

See [docs/PLATFORM_REPORT.md](docs/PLATFORM_REPORT.md) for the full report and the updated
acceptance matrix against [docs/REQUIREMENTS_platform.md](docs/REQUIREMENTS_platform.md).

```bash
cd warehouse_amr_platform
PYTHONPATH=. python -m pytest tests -q
PYTHONPATH=. python -m warehouse_amr_platform.asset_check model.xml out.json
PYTHONPATH=. python -m warehouse_amr_platform.render_probe scene.xml 640 480 30 out_prefix
```

## Fleet traffic simulation (`warehouse_amr_fleet`)

The ROS stack answers "can one robot do the mission". This package answers the question a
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

The traffic model runs without ROS or rigid-body physics. The
Gazebo/Nav2 launch targets one vehicle. The traffic model evaluates fleet schedules independently.

## ROS 2 / Nav2 仓储任务

| 项 | 现在 |
| --- | --- |
| 定位-规划-控制 | Nav2 + AMCL + ros2_control + Gazebo Classic，`bringup_sim.launch.py` 一条命令起全栈 |
| 任务层 | 与 ROS 解耦的状态机（每段航点重试上限 + 整单超时看门狗），用单测覆盖失败分支 |
| 度量层 | 随机 25 个目标压测 → JSONL → 成功率 / P50 / P95 / 失败原因（超时·取消·被拒），脚本回写 README |
| 修过的坑 | `spawner.py`→`spawner`、Foxy 时代导航节点列表、AMCL 初始位姿落在地图原点；`CHANGELOG.md` 逐条记根因 |
| 边界 | 仿真链路已验证；实车需自备 `diffdrive_arduino` 硬件插件，仓库里没有 |

---

| 模块 | 文件 | 说明 |
| --- | --- | --- |
| 任务状态机 | [`mission_fsm.py`](warehouse_amr_mission/warehouse_amr_mission/mission_fsm.py) | 显式迁移表 + 重试预算 + 超时看门狗，**零 ROS 依赖** |
| 任务执行器 | [`mission_server.py`](warehouse_amr_mission/warehouse_amr_mission/mission_server.py) | Nav2 `NavigateToPose` 异步链接力，不阻塞 executor，状态迁移以 JSON 发布 |
| 基准工具 | [`bench_goals.py`](warehouse_amr_mission/warehouse_amr_mission/bench_goals.py) + [`metrics.py`](warehouse_amr_mission/warehouse_amr_mission/metrics.py) | 随机目标压测 → JSONL/JSON → README 表格，成功率可当 CI 门禁 |

## 启动 Gazebo 和 Nav2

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
| 任务状态机（重试 / 超时 / 失败原因） | ✅ | [状态机与回调测试](warehouse_amr_mission/test) |
| 端到端随机目标压测 + 指标落盘 | ✅ | `bench_goals.py`, `metrics.py` |
| CI（构建 + launch 解析 + 单测） | ✅ | `.github/workflows/ci.yml` |
| 地图 | ⚠️ 合成示例图 | `maps/` 由 `scripts/make_demo_map.py` 生成，**不是**建图产物；真实建图命令见 `docs/BENCHMARK.md` |
| 实车验证 | ❌ 未完成 | 硬件插件为社区包，无实车指标 |
| 动态障碍物（行人/叉车） | ❌ 未实现 | Roadmap v0.3 |
| IMU / EKF 里程计融合 | ❌ 未实现 | Roadmap v0.3 |
| 多机调度 | ❌ 未实现 | Roadmap v0.4 |
| 自动充电对接 | ❌ 未实现 | Roadmap v0.5 |

## Nav2 随机目标基准

<details>
<summary>仓库尚未提交 Nav2 压测数据。展开查看结果模板和统计口径。</summary>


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
> 口径：一个 goal 从 `NavigateToPose` 发出到返回
> `STATUS_SUCCEEDED` 记为成功；超时、取消、被拒都算失败并分原因统计；n、P50/P95、
> 环境（仿真 real-time factor / 硬件型号）一起报。详见 [`docs/BENCHMARK.md`](docs/BENCHMARK.md)。

</details>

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
│   └── test/                         #   任务回归（pytest，无需 ROS）
├── warehouse_amr_platform/           # MuJoCo 模型检查、视觉扰动与拣选回归
├── warehouse_amr_fleet/              # 交通占用、路由与参数扫描
├── scripts/                          # make_demo_map.py, render_bench_table.py
├── docs/                             # ARCHITECTURE / BENCHMARK / DEMO / INTERVIEW_QA / ROADMAP
├── docker/                           # 可复现构建
└── Makefile                          # build / unit / sim / bench / table / map
```

## 导航任务的工程决策

**1. 导航栈包装官方 `nav2_bringup`，不自己维护节点列表。**
旧版是手抄的 Foxy launch（`nav2_recoveries/recoveries_server`、`default_bt_xml_filename`、
`navigate_w_replanning_and_recovery.xml`），在 Humble 上一个都起不来，且没有 `map_server`/`amcl`。
现在 `launch/navigation_launch.py` 只做参数覆写，版本漂移交给上游，diff 可审查。

**2. 状态机与 ROS 解耦。**
`mission_fsm.py` 只依赖 `enum`/`dataclasses`，因此重试预算、超时、非法事件这些最容易写错的
分支能脱离 ROS 单独测试。ROS 层只负责"把 action 结果翻译成事件"。

**3. 处理异步动作和迟到的响应。**
`send_goal_async → get_result_async → callback` 串起来，另配 1 Hz 看门狗；任何一步挂住，
超时分支仍然可达。任务 A 超时后如果 Nav2 才确认接单，执行器只取消旧目标，保留任务 B。
[五个回归用例](warehouse_amr_mission/test/test_goal_lifecycle.py) 用可控 Future 验证这些分支，不需要启动 ROS。

**4. 通过 JSONL 复核每次导航结果。**
`metrics.py` 只依赖 Python 标准库。运行后可从 JSONL 汇总成功率、耗时分位数和失败原因，再生成表格。

**5. 参数文件从上游模板重生成，改动写在文件头。**
`config/nav2_params.yaml` 顶部列了 4 处 delta（`robot_radius`、`max_vel_x`、`xy_goal_tolerance`、
AMCL 初始位姿）。下次同步上游时不用猜。

## Roadmap

见 [`docs/ROADMAP.md`](docs/ROADMAP.md)：v0.3 动态障碍 + EKF → v0.4 多机任务分配 →
v0.5 自动充电对接 → v1.0 实车与策略接口（VLA 子目标接入点）。

## 边界与致谢

- **原创**：`warehouse_amr_platform/**`、`warehouse_amr_fleet/**`、`warehouse_amr_mission/**`、`launch/{launch_sim,bringup_sim,navigation_launch,slam_launch,launch_robot}.launch.py`、
  `config/nav2_params.yaml`、`worlds/`、`maps/`、`scripts/`、`docs/`、`docker/`、CI。
- **派生自** [articubot_one](https://github.com/joshnewans/articubot_one)（Josh Newans, MIT）：
  `description/*.xacro`、`rsp/joystick/camera` launch 骨架、`my_controllers.yaml`、RViz 布局。
  逐文件清单见 [`NOTICE.md`](NOTICE.md)，原版权声明保留在 [`LICENSE`](LICENSE)。
- 导航/建图/控制本体属于 [Nav2](https://github.com/ros-navigation/navigation2) 与
  [slam_toolbox](https://github.com/SteveMacenski/slam_toolbox)，本仓库提供的是参数、集成与任务层。
- UR5e 模型与网格来自 [MuJoCo Menagerie](https://github.com/google-deepmind/mujoco_menagerie/tree/c78175e250ba36b0c131b8886bdce64eb77bb22a/universal_robots_ur5e)，运行时单独获取。

## 作者

**陈泽一 (Chen Zeyi)** · 浙江大学（机械工程）
issues / PR 都看，复现不了的环境问题请附 `ros2 doctor --report`。

## 相关

- [servo-frame-probe](https://github.com/cccjj55/servo-frame-probe) — 下位机二进制帧协议（CRC-16/CCITT-FALSE）与串口 jitter 剖析工具
- [lerobot-qc-pipeline](https://github.com/cccjj55/lerobot-qc-pipeline) — 示教轨迹重采样与 MAD 异常段清洗管线
- [sim-claims-ledger](https://github.com/cccjj55/sim-claims-ledger) — 仿真/控制性能声明核验账本
