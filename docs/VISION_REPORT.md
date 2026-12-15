# Object localization under domain randomization

An HSV hue detector localized all 40 objects per level at L0–L2. At L4, **27 of 40 objects passed** the checks. Mean pixel error for the available coordinates stayed between 1.3 and 1.9 px across the five levels. The main change was a rise in missed or rejected detections.

This experiment covers domain randomization (V4) and performance under perturbation (E3) in `docs/REQUIREMENTS_platform.md`. It follows the rendering measurements in `docs/PLATFORM_REPORT.md`.

## Evaluation criteria

The task tests two prerequisites for visual servoing. A detected centroid should lie within 20 px of its projected target, and the measured depth should be within 5% of the reference distance. The evaluator checks the depth threshold only when a depth error is available. A passing result alone therefore does not guarantee a valid depth reading.

The detector has no learned parameters. Brightness scaling preserves hue, so an initial brightness-only sweep returned 100% at every level. Mixing the material color with a random color directly tests the detector's reliance on hue.

## Randomization settings

| Level | Light intensity | Color temperature | Camera jitter per axis in current code | Maximum color mixing |
| --- | ---: | ---: | ---: | ---: |
| L0 | 0 | 0 | 0 | 0 |
| L1 | ±30% | 0 | 0 | 0 |
| L2 | ±35% | ±30% | 0 | 20% |
| L3 | ±35% | ±30% | ±4 cm | 35% |
| L4 | ±45% | ±35% | ±4 cm | 55% |

The original settings table listed ±2 cm at L3 and L4 and described L4 as stronger. The current `scene_gen.py` uses `0.02 m × 2.0` on each camera axis at both levels. The measurements below retain the recorded results. Verify the scene configuration and hashes before comparing them with a new run.

## Recorded results

Each level covers 10 seeds with four objects per scene. The pixel metric averages per-scene mean errors over available coordinates. Objects without coordinates cannot contribute to that metric.

| Level | Accepted / total | Recall (rounded) | Mean pixel error |
| --- | ---: | ---: | ---: |
| L0 | 40 / 40 | 100% | 1.4 px |
| L1 | 40 / 40 | 100% | 1.3 px |
| L2 | 40 / 40 | 100% | 1.4 px |
| L3 | 36 / 40 | 90% | 1.9 px |
| L4 | 27 / 40 | 68% | 1.4 px |

The light and color changes through L2 left the observed recall unchanged. Larger perturbations at L3 and L4 reduced recall while pixel errors remained small. Since several settings change together, this sweep cannot isolate the effect of any one setting.

## Projection and visibility corrections

| Symptom | Cause | Correction |
| --- | --- | --- |
| 0 of 16 objects detected | At a height of 1.1 m, a 45° field of view covered approximately ±0.45 m and left objects out of frame. | Use a top-down camera at 2.0 m with a 60° field of view and `area = 0.45`. |
| Approximately 80 px offset | The OpenGL row origin and image projection used opposite vertical conventions. | Flip the rendered arrays with `[::-1]`. |
| Approximately 70 px remaining offset | The reference used the cube center while the detector observed its top surface. | Project the top-face center at `z = 2 × size`. |

After the corrections, typical pixel errors fell to 1–2 px. Regression tests cover the camera and projection behavior.

## Reproducibility and coverage

| ID | Capability | Status |
| --- | --- | --- |
| V4 | Seeded domain randomization | Light intensity, color temperature, camera position and material color |
| E3 | Metric aggregation | Recall, pixel error and 40 objects per level |
| S1 | Scene specification | Serializes `SceneSpec` into metadata |
| S2 | Seeded scene generation | Checks byte-level MJCF reproducibility with the first 16 hexadecimal characters of the SHA-256 digest |
| S4 | Scene metadata | `meta.json` stores objects, lighting, camera parameters and the hash when exporting a scene |
| V3 | Gaussian and quantization noise | Pending |
| V6 | Annotation export | Pending |

A learned detector may produce a different response curve. This experiment covers a top-down camera and material color mixing. Wrist-camera occlusion, reflections and texture randomization remain untested. The chosen 20 px tolerance is a coarse localization threshold. Fine grasping precision and downstream pick success remain unverified.

## Reproduction

From the repository root, run the sweep with ten seeds and four objects per scene.

```bash
cd warehouse_amr_platform
mkdir -p artifacts
PYTHONPATH=. python -m warehouse_amr_platform.vision_eval 10 4 artifacts/vision_sweep.json
PYTHONPATH=. python -m pytest tests -q
```

For a fixed scene specification, the level and seed determine the scene. Compare the stored hash across machines before comparing detections. The original test snapshot reported 18 checks in approximately 2.4 seconds. The current suite may include additional tests.
