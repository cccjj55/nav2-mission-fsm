# UR5e 拣选回归 · Contact, clearance and hold

料箱到达拣选台后，系统给出箱顶坐标。假设工具标定高了 12 mm，机械臂依然能到达指令目标。此时如果只看末端误差，下一工位可能接到一次根本没有提货的“成功”。

![UR5e 逐帧对照](img/pick_replay.gif)

## 一次正常提起和两次预期失败

以下为 MuJoCo 4.0.1、步长 2 ms、seed 0 的单次确定性回归。[JSONL](pick_cases.jsonl) 包含每条配置、规划选择、首次接触步、约束状态和箱体位移。所有时间均为仿真时间。

| 输入 | 接触证据 | 约束 | 最终升高 | 仿真时长 | 判定 |
| --- | --- | --- | ---: | ---: | --- |
| L0，无障碍 | 第 626 步吸盘接触目标箱 | 激活 | 119.6 mm | 1.892 s | `ok` |
| L0，指令抬高 12 mm | 未接触，停止时末端位置误差 0.1 mm | 关闭 | −0.2 mm | 1.210 s | `no_contact` |
| L5，固定垂直下探 | 第 457 步触碰货架 | 关闭 | −0.2 mm | 0.914 s | `shelf_contact` |

负值来自箱体在重力下落到工作台后的微小沉降。回放从第 360 步开始，每 12 步取一帧，各场景结束后保留末帧。中间视角略低，便于观察吸盘与箱顶的间隙。底栏数字为箱体相对初始位置的竖直位移，进度条按各自总步数归一化。

## 修复过程

[旧实现](https://github.com/cccjj55/nav2-mission-fsm/blob/028412291990d44feb84001c716d5b6f011224c8/warehouse_amr_platform/warehouse_amr_platform/pick_task.py#L298-L323) 在逆运动学收敛后比较吸盘坐标与它自身，有限值下条件恒真。随后又把箱体中心直接移到工具坐标，丢失了箱体半高和工具偏移。旧版的成功率和周期不能用来评估修复后的判据。

[当前实现](../warehouse_amr_platform/warehouse_amr_platform/pick_task.py) 分三步决定是否接受一次提货。

1. **接触与对齐**。将圆柱碰撞体轴线对齐腕部安装点，吸盘平面距法兰 24 mm。只有当前帧出现杯体与目标箱的接触、工具朝下、中心和高度误差合格，才允许吸附。任何一步碰到悬挑板都立即停止。
2. **保持相对位姿**。记录腕部到箱体的相对变换，启用 MuJoCo 的 `weld` 等式约束。箱体保留自由关节，由求解器更新。升高阶段以 0.30 m/s 给出竖直指令。
3. **按箱体判分**。指令抬升 120 mm 后连续检查 120 个样本（240 ms）。全部位移必须在目标 ±5 mm 内，峰峰值不得超过 3 mm。此次正常样本的保持区间为 117.68–119.57 mm。超出总步数、区间未完成、非有限值均不能通过。

[回归测试](../warehouse_amr_platform/tests/test_pick.py) 还覆盖了抬升途中中断、保持高度不足和不稳定等情况。规划器的射线与 IK 检查只筛查接近点，目前仍依赖执行过程中的碰撞检查，不能提前保证路径可行。

## 复现

在仓库根目录用 Bash 运行。下列命令只取 [MuJoCo Menagerie 的 UR5e 子目录](https://github.com/google-deepmind/mujoco_menagerie/tree/c78175e250ba36b0c131b8886bdce64eb77bb22a/universal_robots_ur5e)，模型和网格按上游许可使用。

```bash
python -m pip install mujoco==4.0.1 numpy pillow pytest
git clone --filter=blob:none --sparse https://github.com/google-deepmind/mujoco_menagerie.git build/menagerie
git -C build/menagerie sparse-checkout set universal_robots_ur5e
git -C build/menagerie checkout c78175e250ba36b0c131b8886bdce64eb77bb22a
export UR5E_XML="$PWD/build/menagerie/universal_robots_ur5e/ur5e.xml"
cd warehouse_amr_platform
python -m pytest tests/test_pick.py -q
python -m warehouse_amr_platform.pick_replay "$UR5E_XML" --out pick_cases.jsonl
# 可选，需要可用的 OpenGL 环境。无桌面的 Linux 可按驱动条件设置 MUJOCO_GL=egl。
python -m warehouse_amr_platform.pick_replay "$UR5E_XML" --out pick_cases.jsonl --gif pick_replay.gif
```

[复现脚本](../warehouse_amr_platform/warehouse_amr_platform/pick_replay.py) 在判定与预期不符时返回非零状态。平台 CI 固定资产版本并检查文件存在，避免缺少模型时跳过全部机械臂测试。

## 适用边界

这里只验证软件能否识别三个固定情形。控制器使用限幅的运动学 IK 指令，目标来自场景元数据。焊接约束近似理想吸附，未建模真空压力、泄漏、滑移和承载极限。没有测量实机周期、真实拣选率或从导航到上料的端到端吞吐。
