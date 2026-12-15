# UR5e asset validation and offscreen rendering

The MuJoCo Menagerie UR5e model passed all seven body checks, and all 20 mesh references resolved. Its scene rendered at **29.3 frames/s at 640 × 480** on one machine. These local tests cover the asset checks (M1) and rendering and camera calibration (M2) in `docs/REQUIREMENTS_platform.md`.

![UR5e offscreen render](img/ur5e_render.png)

## Asset validation

The checker reads `universal_robots_ur5e/ur5e.xml` from MuJoCo Menagerie under the upstream license. It verifies positive mass, tensor symmetry, positive principal moments and the triangle inequality `I1 + I2 > I3`. It flags a maximum-to-minimum principal moment ratio above `1e3` and resolves mesh paths through the MJCF compiler's `meshdir`.

| Body | Mass (kg) | Principal moments | Condition number | Status |
| --- | ---: | --- | ---: | --- |
| base | 4 | 0.004433, 0.004433, 0.0072 | 1.62 | ok |
| shoulder_link | 3.7 | 0.00666, 0.01027, 0.01027 | 1.54 | ok |
| upper_arm_link | 8.393 | 0.01511, 0.1339, 0.1339 | 8.86 | ok |
| forearm_link | 2.275 | 0.004095, 0.03118, 0.03118 | 7.61 | ok |
| wrist_1_link | 1.219 | 0.002194, 0.00256, 0.00256 | 1.17 | ok |
| wrist_2_link | 1.219 | 0.002194, 0.00256, 0.00256 | 1.17 | ok |
| wrist_3_link | 0.1889 | 9.909e-05, 9.909e-05, 0.0001321 | 1.33 | ok |

Visual inspection alone cannot establish that the physical parameters and file references are valid. The unit tests rejected all four invalid fixtures.

| Invalid input | Diagnostic |
| --- | --- |
| `mass = 0` | `mass 0 is not positive` |
| `diaginertia = 1 1 -2` | `inertia not positive definite (min eigenvalue -2.0)` |
| `diaginertia = 1 1 5` | `principal moments violate the triangle inequality` |
| `<mesh file="ghost.stl">` | `1 mesh file(s) not found: ghost.stl` |

Run both probes from the `warehouse_amr_platform` directory with the paths to the local Menagerie files. The asset checker writes Markdown to stdout and JSON to the specified file.

```bash
PYTHONPATH=. python -m warehouse_amr_platform.asset_check path/to/model.xml out.json
```

## Rendering throughput and depth

The UR5e `scene.xml` includes meshes, materials, a floor and lighting. The timing covers 30 consecutive offscreen frames at 640 × 480.

| Measurement | Result |
| --- | --- |
| Mean frame time | 34.1 ms |
| Throughput | 29.3 frames/s |
| Mean RGB value | 76.2, confirming a nonblack frame |
| Depth range | 0.97–53.18 m |
| Camera intrinsics | `fx = fy = 579.41`, `cx = 320`, `cy = 240`, `fovy = 45°` |
| Model dimensions | `nq = 6`, `nu = 6`, `nbody = 8` |

At the same resolution on the same machine, a solid-color cube scene reached 236 frames/s, about eight times the UR5e rate. Estimating the robot scene's rendering cost from that simpler scene would substantially understate it.

A separate depth test placed the camera at the origin facing a plane 2.000 m away. The center pixel measured **2.000 m**, with a reported relative error of 0.000 at the recorded precision.

```bash
PYTHONPATH=. python -m warehouse_amr_platform.render_probe path/to/scene.xml 640 480 30 out_prefix
```

The render probe writes `out_prefix.png` for RGB, `out_prefix_depth.png` for the depth visualization and `out_prefix_intrinsics.json` for camera parameters.

## Requirements at the time of measurement

| ID | Capability | Status at this milestone |
| --- | --- | --- |
| A1 | URDF to MJCF conversion | Pending. The checker can read both formats. |
| A2 | Inertial properties | Verified for positive definiteness, triangle inequalities and condition number |
| A3 | Separate collision and visual geometry | Pending |
| A6 | Asset report | Markdown and JSON implemented |
| V1 | Offscreen RGB and intrinsics | Verified |
| V2 | Depth consistency | Verified on the reference plane only |
| V5 | Rendering throughput | Single-machine baseline at 640 × 480 |
| V3, V4 | Noise models and domain randomization | Pending at this milestone. The later `docs/VISION_REPORT.md` records V4 results. |
| S1–S5 | Scene generation | Partial support for seeded fleet layouts |

## Limits

- The plane test does not characterize object depth errors due to mesh geometry or depth-buffer precision. Point-cloud registration remains untested.
- Only one machine and one GPU were measured. The recorded figures supply no multi-GPU or multiprocess scaling data.
- The asset pipeline reads MJCF and URDF. USD integration for Isaac remains pending.
- The asset check covered only the Menagerie UR5e. Custom and scanned models remain untested.
- Semantic segmentation, instance segmentation and COCO annotation export (V6) remain unimplemented.
