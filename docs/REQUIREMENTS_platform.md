# Simulation platform requirements

The platform supports two synthetic workloads. The [fleet study](PROJECT_BRIEF_fleet.md) estimates aisle capacity. The [pick regression](GRASP_REPORT.md) checks contact, clearance and payload motion in MuJoCo. The workloads share asset preparation, scene generation and evaluation tools.

The tables separate acceptance targets from current evidence. **Verified** applies only to the named test or workload. **Partial** identifies remaining checks. **Planned** describes a target without a recorded acceptance result. The [warehouse operating assumptions](REQUIREMENTS_fleet.md) are hypothetical.

## Workload requirements

| Capability | Warehouse fleet | Pick and place |
| --- | --- | --- |
| Physics | Kinematic traffic and queueing | Articulated rigid bodies, contact and friction |
| Assets | Simplified racks, stations and vehicles | Arm, gripper and payload with validated inertia and collision geometry |
| Vision | Optional overhead camera | Wrist and external cameras for the proposed pose estimator |
| Variation | Layout, speed and order arrivals | Object pose, material, light, friction and mass |
| Metrics | Orders per hour, waiting time and saturation | Pick success, cycle time and degradation under randomization |
| Design scale | Thousands of lightweight cases | Hundreds of cases with contact and rendering |

The five layers below cover asset normalization, simulation, perception, scene assembly and evaluation. CAD authoring, renderer development and hardware drivers are outside scope.

## L1. Asset validation

The [asset checker](../warehouse_amr_platform/warehouse_amr_platform/asset_check.py) reads URDF and MJCF. The [UR5e report](PLATFORM_REPORT.md) records seven bodies that passed the inertia checks and 20 resolved mesh references. A model can load with implausible physical parameters, so the checks run independently of scene loading.

| ID | Acceptance target | Current evidence |
| --- | --- | --- |
| A1 | Convert URDF to MJCF while preserving joint hierarchy, axes, joint count and degrees of freedom. Limit errors must be below 1e-6. | Planned. Reading both formats does not establish conversion fidelity. |
| A2 | Check positive mass, positive-definite inertia and principal moments. Report eigenvalues and condition numbers per link and flag degenerate links. | Verified for the documented mass, inertia and triangle-inequality tests. |
| A3 | Separate visual and collision meshes. Limit collision geometry to 20% of visual triangle count. | Planned. Mesh reference checks do not measure triangle counts. |
| A4 | Validate power-of-two dimensions on every base color, roughness and metallic texture. Provide a fallback for missing maps. | Planned |
| A5 | Load three levels of detail at 100%, 50% and 20% geometry, with bounding boxes within 2%. | Planned |
| A6 | Produce Markdown and JSON per asset covering mass, inertia, face counts, textures and omissions. | Partial. Current reports cover bodies and mesh references. |

## L2. Dynamics and timing

| ID | Acceptance target | Current evidence |
| --- | --- | --- |
| P1 | Support position, velocity and torque control. Match the analytical pendulum period within 2%. | Planned analytical check. MuJoCo supplies the rigid-body dynamics. |
| P2 | Record contact stiffness, damping and friction in metadata. Require bitwise repeatability for identical inputs. | Partial. The picking cases exercise MuJoCo contact. |
| P3 | Align sensor and controller clocks without drift at 50 Hz control and 500 Hz physics. | Planned |
| P4 | Keep energy drift below 5% after 10,000 passive steps. | Planned |
| P5 | Repeat a seeded multi-robot or multi-object simulation with identical state histories. | Partial. Fleet tests cover seeded outputs. The sweep checksum covers selected counters only. |

## L3. Vision and sensors

The [render probe](../warehouse_amr_platform/warehouse_amr_platform/render_probe.py) measures frames per second at a specified resolution. Training capacity estimates also need environment steps per second and the number of rendered frames per step.

| ID | Acceptance target | Current evidence |
| --- | --- | --- |
| V1 | Render offscreen RGB with configurable resolution and camera pose. Check dimensions and channels, then export intrinsics. | Partial. RGB output and intrinsics export are available. Full camera calibration remains open. |
| V2 | Produce depth, instance and semantic masks. Measure less than 1% depth error on a known plane. | Partial. The 2 m plane passed the depth check. Segmentation remains open. |
| V3 | Configure Gaussian noise, quantization and optional motion blur. Save parameters with each scene. | Planned |
| V4 | Specify seeded distributions for lighting intensity, color temperature, material textures, camera pose and background. | Partial. The [vision study](VISION_REPORT.md) varies lighting, camera position and material hue. |
| V5 | Record frames per second, resolution and rendering backend at 640 × 480 or 1280 × 720. | The [render report](PLATFORM_REPORT.md) records 29.3 fps over 30 UR5e frames at 640 × 480. Record GPU use with each new run. |
| V6 | Export COCO or JSONL annotations, one record per image. Verify alignment on 20 sampled frames. | Planned |

## L4. Scene generation

| ID | Acceptance target | Current evidence |
| --- | --- | --- |
| S1 | Validate JSON fields for dimensions, shelves, objects, stations and lights. Reject invalid fields. | Partial. The [scene generator](../warehouse_amr_platform/warehouse_amr_platform/scene_gen.py) takes a `SceneSpec`. |
| S2 | Reproduce the same scene hash from a seed and quantify layout differences across seeds. | Partial. A fixed specification and seed reproduce the same MJCF. Fleet seeds vary vehicle assignments and speeds on a fixed layout. |
| S3 | Sample reachable, collision-free, graspable poses with over 90% acceptance. Classify failures. | Planned |
| S4 | Store layout, lighting, materials and randomization ranges in each scene's `meta.json`. | Partial. The generator writes scene metadata. |
| S5 | Export 100 MJCF or USD scenes, record elapsed time and storage, and verify checksums from a manifest. | Planned batch study |

## L5. Batch evaluation

| ID | Acceptance target | Current evidence |
| --- | --- | --- |
| E1 | Schedule jobs in a process pool and resume without repeating completed cases. | Partial. The [fleet benchmark](../warehouse_amr_fleet/warehouse_amr_fleet/bench.py) uses a process pool. Resume support remains open. |
| E2 | Fail when serial and parallel result checksums differ. | Verified for fleet size, seed, orders and recoveries. |
| E3 | Report sample counts and confidence intervals for success, cycle time, throughput and failure modes. | Partial. The fleet and vision studies report sample counts and aggregate metrics. Confidence intervals remain open. |
| E4 | Compare speedup at two task durations with identical code and worker count. | The [fleet study](PROJECT_BRIEF_fleet.md) records 3.08× and 10.56× with 12 workers. |
| E5 | Generate CSV, Markdown and plots in one run and refresh the documentation. | Partial. The fleet benchmark writes CSV and prints tables. |

## Milestones and deliverables

| Milestone | Requirements | Acceptance artifact |
| --- | --- | --- |
| M1. Asset checks | A1–A3, A6 | Audit a real URDF and document conversion and geometry checks. |
| M2. Offscreen cameras | V1, V2 | RGB-D output plus camera intrinsics and extrinsics in JSON. |
| M3. Seeded scenes | S1, S2, S4 | 20 scene variants with metadata. |
| M4. Batch evaluation | E1–E3 | Matching serial and parallel results with a tested resume path. |
| M5. Randomization | V4, E3 | Success rate by randomization strength, with sample counts and uncertainty. |

## Scope and provenance

- Use MJCF first. Add USD integration only for workflows that require Isaac tooling.
- Evaluate rendered images against task metrics. Photorealistic PBR calibration and spectral matching remain outside scope.
- Use public datasets or published references for any future simulation-to-hardware comparison. Label the source and conditions explicitly. This study collects no hardware data.
- Check asset licenses individually, including MuJoCo Menagerie and YCB references, and document attribution in [NOTICE.md](../NOTICE.md).
