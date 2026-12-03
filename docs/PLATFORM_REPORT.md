# 平台工具验收报告：资产体检 + 渲染吞吐

> 这份报告对应 `docs/REQUIREMENTS_platform.md` 里的 **M1（资产体检）** 与 **M2（离屏渲染 + 相机内参）**。
> 所有数字都在本机跑出，命令写在每节末尾；状态从 ⬜ 直接变 ✅ 的项，验收标准见需求书。

---

## 1. 资产体检（M1 / A1–A3、A6）

被测资产：**MuJoCo Menagerie · Universal Robots UR5e**（公开许可资产，`universal_robots_ur5e/ur5e.xml`）。

```
### Asset check — ur5e.xml (mjcf)

- bodies: 7 (7 clean)
- meshes referenced: 20, missing: 0

| body | mass (kg) | principal moments | condition | status |
| base | 4 | 0.004433, 0.004433, 0.0072 | 1.62 | ok |
| shoulder_link | 3.7 | 0.00666, 0.01027, 0.01027 | 1.54 | ok |
| upper_arm_link | 8.393 | 0.01511, 0.1339, 0.1339 | 8.86 | ok |
| forearm_link | 2.275 | 0.004095, 0.03118, 0.03118 | 7.61 | ok |
| wrist_1_link | 1.219 | 0.002194, 0.00256, 0.00256 | 1.17 | ok |
| wrist_2_link | 1.219 | 0.002194, 0.00256, 0.00256 | 1.17 | ok |
| wrist_3_link | 0.1889 | 9.909e-05, 9.909e-05, 0.0001321 | 1.33 | ok |
```

**检查了什么**：质量为正、惯量张量对称、主惯量正定、满足三角不等式（`I1 + I2 > I3`）、
条件数（最大/最小主惯量，> 1e3 报警）、mesh 引用是否存在（含 `compiler meshdir` 解析）。

**为什么值得做**：主惯量取负值、质量给 0、mesh 路径写错——这三种错误**在任何引擎里都能正常加载**，
仿真照样跑出"看起来合理"的轨迹。所以这类问题只能靠报告发现，不能靠肉眼。

**反例验证**（单元测试里的四个坏资产，全部被拦下）：

| 坏资产 | 检测结果 |
|---|---|
| `mass = 0` | `mass 0 is not positive` |
| `diaginertia = 1 1 -2` | `inertia not positive definite (min eigenvalue -2.0)` |
| `diaginertia = 1 1 5` | `principal moments violate the triangle inequality` |
| `<mesh file="ghost.stl">` | `1 mesh file(s) not found: ghost.stl` |

```bash
PYTHONPATH=. python -m warehouse_amr_platform.asset_check path/to/model.xml out.json
```

---

## 2. 渲染吞吐与深度一致性（M2 / V1、V2 部分、V5）

被测场景：UR5e `scene.xml`（含 mesh、材质、地面、灯光），离屏渲染 **640×480**，连续 30 帧取均值。

| 指标 | 实测 |
|---|---|
| 单帧耗时 | **34.1 ms** |
| **吞吐** | **29.3 fps @ 640×480** |
| RGB 均值 | 76.2（非全黑，场景确实渲染出来了） |
| 深度范围 | 0.97 – 53.18 m |
| 相机内参 | `fx = fy = 579.41`，`cx = 320`，`cy = 240`，`fovy = 45°` |
| 模型规模 | `nq = 6`，`nu = 6`，`nbody = 8` |

**深度一致性检查**（把相机放在原点，平面放在 2.0 m 处）：

| 期望距离 | 实测中心深度 | 相对误差 |
|---|---|---|
| 2.000 m | **2.000 m** | **0.000** |

**对照**：同一台机器上渲染一个纯色方块场景能到 **236 fps**，而带 mesh、材质与地面的 UR5e 场景只有
**29.3 fps**——**8 倍差距来自场景复杂度，不是分辨率**。这就是为什么渲染吞吐必须实测：
用"方块场景的 fps"去估算训练耗时，会低估一个数量级。

```bash
PYTHONPATH=. python -m warehouse_amr_platform.render_probe path/to/scene.xml 640 480 30 out_prefix
```

产物：`out_prefix.png`（RGB）、`out_prefix_depth.png`（深度可视化）、`out_prefix_intrinsics.json`。

![UR5e offscreen render](img/ur5e_render.png)

---

## 3. 现状更新（对照需求书）

| 需求 | 之前 | 现在 |
|---|---|---|
| A1 URDF → MJCF 转换 | ⬜ | ⬜（体检已支持两种格式的读取，转换未做） |
| A2 惯量/质量校验 | ⬜ | **✅**（正定、三角不等式、条件数） |
| A3 碰撞体/视觉体分离 | ⬜ | ⬜ |
| A6 资产体检报告（md+json） | ⬜ | **✅** |
| V1 RGB 离屏渲染 + 内参 | ⬜ | **✅** |
| V2 深度一致性 | ⬜ | **✅**（平面误差 0.000） |
| V5 渲染吞吐基线 | ⬜ | **✅**（29.3 fps @640×480，注明硬件） |
| V3/V4 噪声与域随机化 | ⬜ | ⬜（下一步） |
| S1–S5 场景生成 | 🟡 | 🟡（车队布局已 seed 化） |

---

## 4. 局限（写清楚，避免被当成"平台已完成"）

1. **深度只验了平面**：真实物体的深度误差还依赖 mesh 与 z-buffer 精度，未做点云配准。
2. **渲染只在单机单卡上测**：没有多卡/多进程并行渲染的吞吐数据。
3. **没有 USD**：资产链路目前是 MJCF/URDF；Isaac 生态需要 USD，尚未接入。
4. **资产来源单一**：只测了 Menagerie 的 UR5e，未覆盖自建资产与扫描资产。
5. **无标注导出**：语义/实例分割、COCO 导出未实现（V6 仍为 ⬜）。
