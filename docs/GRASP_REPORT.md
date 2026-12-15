# UR5e contact and lift verification

The MuJoCo picking test checks tool contact, shelf clearance and sustained box displacement. With a 12 mm height offset, the arm reached within 0.1 mm of the commanded point but never touched the box. The controller reported `no_contact`.

![UR5e replay comparing a successful lift, missed contact and a shelf collision](img/pick_replay.gif)

## Three reference cases

Each case ran once with MuJoCo 4.0.1, a 2 ms timestep and seed 0. The [event log](pick_cases.jsonl) records configuration, approach selection, first contact, constraint state and box displacement. All durations use simulation time.

| Input | Contact | Weld | Final lift | Duration | Result |
| --- | --- | --- | ---: | ---: | --- |
| L0, clear approach | Cup touched the target box at step 626 | Active | 119.6 mm | 1.892 s | `ok` |
| L0, commanded point 12 mm higher | No contact, final tool error 0.1 mm | Inactive | −0.2 mm | 1.210 s | `no_contact` |
| L5, fixed vertical descent | Shelf contact at step 457 | Inactive | −0.2 mm | 0.914 s | `shelf_contact` |

Negative displacement reflects slight settling under gravity. The replay starts at step 360, samples every 12 steps and holds the final frame of each case. The lower camera angle in the middle panel shows the gap between the cup and the box. Each panel displays vertical displacement from the initial box position and progress relative to that case's total step count.

## Acceptance checks

The [previous implementation](https://github.com/cccjj55/nav2-mission-fsm/blob/028412291990d44feb84001c716d5b6f011224c8/warehouse_amr_platform/warehouse_amr_platform/pick_task.py#L298-L323) compared the cup position with itself after inverse kinematics converged. Any finite coordinate passed. It then moved the box center directly to the tool position, ignoring the box half-height and tool offset. Historical success rates and cycle times used that earlier criterion and are unsuitable for comparison.

The [current implementation](../warehouse_amr_platform/warehouse_amr_platform/pick_task.py) checks three stages.

1. **Contact and alignment.** The cylindrical collision geometry aligns with the wrist mount. The cup plane sits 24 mm from the flange. Suction requires contact with the target box in the current frame, a downward-facing tool and acceptable center and height errors. Contact with the shelf overhang stops execution immediately.
2. **Relative pose.** The controller records the wrist-to-box transform and activates a MuJoCo `weld` equality constraint. The box retains its free joint, and the solver updates its pose. The vertical lift command runs at 0.30 m/s.
3. **Sustained lift.** After a commanded 120 mm lift, all 120 consecutive samples (240 ms) must stay within ±5 mm of the target with a peak-to-peak range of at most 3 mm. The nominal case held 117.68–119.57 mm. Exceeding the step budget, leaving the hold window incomplete or encountering nonfinite values invalidates the run.

[Regression tests](../warehouse_amr_platform/tests/test_pick.py) cover an interrupted lift, insufficient height and unstable holds. Ray and inverse kinematics checks screen approach points only. Full-path feasibility still depends on collision checks during execution.

## Reproduction

Run these Bash commands from the repository root. The sparse checkout retrieves the [UR5e directory from MuJoCo Menagerie](https://github.com/google-deepmind/mujoco_menagerie/tree/c78175e250ba36b0c131b8886bdce64eb77bb22a/universal_robots_ur5e). The model and meshes retain their upstream licenses.

```bash
python -m pip install mujoco==4.0.1 numpy pillow pytest
git clone --filter=blob:none --sparse https://github.com/google-deepmind/mujoco_menagerie.git build/menagerie
git -C build/menagerie sparse-checkout set universal_robots_ur5e
git -C build/menagerie checkout c78175e250ba36b0c131b8886bdce64eb77bb22a
export UR5E_XML="$PWD/build/menagerie/universal_robots_ur5e/ur5e.xml"
cd warehouse_amr_platform
python -m pytest tests/test_pick.py -q
python -m warehouse_amr_platform.pick_replay "$UR5E_XML" --out pick_cases.jsonl
# Optional GIF output requires OpenGL. Headless Linux can use MUJOCO_GL=egl with compatible drivers.
python -m warehouse_amr_platform.pick_replay "$UR5E_XML" --out pick_cases.jsonl --gif pick_replay.gif
```

The [replay script](../warehouse_amr_platform/warehouse_amr_platform/pick_replay.py) exits with a nonzero status on an unexpected result. Platform CI pins the asset revision and checks that the files exist so a missing model cannot silently skip the arm tests.

## Scope

These three fixed cases exercise software decisions in simulation. The controller uses bounded kinematic inverse kinematics commands and target coordinates from scene metadata. The weld approximates ideal suction. Vacuum pressure, leakage, slip and payload limits are outside the model. The experiment measures neither physical cycle time nor real picking success, and it excludes end-to-end throughput from navigation through loading.
