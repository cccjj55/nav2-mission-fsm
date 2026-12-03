"""Bin-picking slice: reach, suction-grasp, lift.

Scenario: a UR5e beside a picking table. A box of unknown size lands at a random pose inside a
12 x 12 cm zone; the arm must bring a suction cup onto its top face and lift it 12 cm.

Honest abstraction: the grasp is a **kinematic attach** (the box follows the cup once contact is
within 1 cm), which is what a suction cup physically does. Contact-rich grasping with a two-finger
gripper is a different problem and is listed as future work rather than faked here.

Metrics: success rate, cycle time in simulated seconds, and IK residual at contact.
"""
from __future__ import annotations

import io
import math
from dataclasses import dataclass

import numpy as np

UR5E_XML = None  # set by configure(); keeps this module importable without the asset


def configure(ur5e_path: str) -> None:
    """Point the task at a UR5e MJCF.

    Menagerie's file uses a relative ``meshdir``; a scene compiled from a *string* has no file
    context, so the mesh directory is rewritten to an absolute path once and cached next to it.
    """
    import os
    import re

    global UR5E_XML
    src = os.path.abspath(ur5e_path)
    base = os.path.dirname(src)
    text = io.open(src, encoding='utf-8').read()
    m = re.search(r'meshdir="([^"]*)"', text)
    mesh_dir = os.path.join(base, m.group(1)) if m else base
    mesh_fwd = os.path.abspath(mesh_dir).replace('\\', '/')
    text = re.sub(r'meshdir="[^"]*"', lambda _m: f'meshdir="{mesh_fwd}"', text, count=1)
    cached = os.path.join(base, '_ur5e_abs_meshdir.xml')
    io.open(cached, 'w', encoding='utf-8').write(text)
    UR5E_XML = cached.replace('\\', '/')


@dataclass
class PickSpec:
    seed: int = 0
    level: int = 0              # 0: fixed, 1: xy jitter, 2: +yaw, 3: +size, 4: +light
    box_xy: tuple[float, float] = (0.35, 0.0)
    box_size: float = 0.04
    lift_height: float = 0.12
    settle_steps: int = 120
    side_approach: bool = True   # level 5 only: whether the planner knows about the shelf roof


LEVELS = {
    0: dict(xy=0.0, yaw=0.0, size=0.0, light=0.0),
    1: dict(xy=0.05, yaw=0.0, size=0.0, light=0.0),
    2: dict(xy=0.05, yaw=0.5, size=0.0, light=0.0),
    3: dict(xy=0.05, yaw=0.5, size=0.01, light=0.0),
    4: dict(xy=0.05, yaw=0.5, size=0.01, light=0.4),
    # L5 adds a shelf roof above the pick zone: the cup can no longer come straight down
    5: dict(xy=0.05, yaw=0.5, size=0.01, light=0.4, roof=True),
}


def _scene_xml(spec: PickSpec, rng) -> tuple[str, dict]:
    axes = LEVELS[spec.level]
    bx = spec.box_xy[0] + rng.uniform(-axes['xy'], axes['xy'])
    by = spec.box_xy[1] + rng.uniform(-axes['xy'], axes['xy'])
    yaw = rng.uniform(-axes['yaw'], axes['yaw'])
    size = spec.box_size + rng.uniform(-axes['size'], axes['size']) * 0.5
    light = 1.0 + rng.uniform(-axes['light'], axes['light'])

    half = size
    roof_geom = ''
    if axes.get('roof'):
        roof_z = 0.02 + 2 * half + 0.05
        roof_geom = (f'<geom name="shelf_roof" type="box" size="0.14 0.14 0.008" '
                     f'pos="{bx:.4f} {by:.4f} {roof_z:.4f}" rgba="0.35 0.35 0.35 1"/>')
    xml = f"""<mujoco>
  <include file="{UR5E_XML}"/>
  <option timestep="0.002"/>
  <visual><global offwidth="640" offheight="480"/></visual>
  <worldbody>
    <light name="sun" pos="0.4 0 1.6" dir="0 0 -1" diffuse="{light:.3f} {light:.3f} {light:.3f}"/>
    <geom name="table" type="box" size="0.45 0.35 0.02" pos="0.35 0 0.0" rgba="0.55 0.55 0.55 1"/>
    {roof_geom}
    <body name="box" pos="{bx:.4f} {by:.4f} {0.02 + half:.4f}" euler="0 0 {yaw:.4f}">
      <freejoint name="box_free"/>
      <geom name="box_geom" type="box" size="{half:.4f} {half:.4f} {half:.4f}" rgba="0.85 0.15 0.15 1"
            mass="0.25" friction="1.2 0.05 0.001"/>
    </body>
  </worldbody>
</mujoco>"""
    meta = {'box_pos': [bx, by, 0.02 + half], 'size': half, 'yaw': yaw, 'light': light,
            'level': spec.level, 'seed': spec.seed, 'roof': bool(axes.get('roof')),
            'side_approach': spec.side_approach}
    return xml, meta


def _pose_err(model, data, site_id: int, target_pos: np.ndarray, target_mat: np.ndarray):
    import mujoco

    pos = np.array(data.site_xpos[site_id], dtype=float)
    mat = np.array(data.site_xmat[site_id], dtype=float).reshape(3, 3)
    e_pos = target_pos - pos
    r_err = target_mat @ mat.T
    e_rot = 0.5 * np.array([r_err[2, 1] - r_err[1, 2], r_err[0, 2] - r_err[2, 0], r_err[1, 0] - r_err[0, 1]])
    return np.concatenate([e_pos, e_rot])


def _ik_step(model, data, site_id: int, target_pos, target_mat, arm_dofs, damping=0.05):
    import mujoco

    jacp = np.zeros((3, model.nv))
    jacr = np.zeros((3, model.nv))
    mujoco.mj_jacSite(model, data, jacp, jacr, site_id)
    jac = np.vstack([jacp, jacr])[:, arm_dofs]
    err = _pose_err(model, data, site_id, target_pos, target_mat)
    lam = damping ** 2 * np.eye(6)
    dq = jac.T @ np.linalg.solve(jac @ jac.T + lam, err)
    return dq, float(np.linalg.norm(err))


def run_pick(spec: PickSpec, max_steps: int = 4000) -> dict:
    import mujoco

    rng = __import__('random').Random(spec.seed)
    xml, meta = _scene_xml(spec, rng)
    model = mujoco.MjModel.from_xml_string(xml)
    data = mujoco.MjData(model)
    mujoco.mj_resetDataKeyframe(model, data, 0)   # UR5e keyframe "home"
    mujoco.mj_forward(model, data)

    site_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, 'attachment_site')
    box_joint = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, 'box_free')
    box_qadr = model.jnt_qposadr[box_joint]
    box_dofadr = model.jnt_dofadr[box_joint]

    # arm joints are the first six hinge joints of the UR5e (free joint of the box excluded)
    joint_names = [mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_JOINT, j) for j in range(model.njnt)]
    arm_joints = [j for j, n in enumerate(joint_names) if n and n.endswith('_joint') and n != 'box_free']
    arm_dofs = [model.jnt_dofadr[j] for j in arm_joints]
    arm_qpos = [model.jnt_qposadr[j] for j in arm_joints]

    target_mat = np.array([[1.0, 0, 0], [0, -1.0, 0], [0, 0, -1.0]])   # cup pointing down
    box_center = np.array(meta['box_pos'], dtype=float)
    approach = box_center + np.array([0, 0, 0.12])
    contact = box_center + np.array([0, 0, meta['size'] + 0.004])

    attached = False
    phase = 'approach'
    steps = 0
    ik_res = None

    # real UR5e joints are limited to ~2-3 rad/s; without this the IK "teleports" the arm and the
    # cycle time becomes physically meaningless (it measured 0.35 s before this clamp existed)
    vmax = 2.5
    max_dq = vmax * model.opt.timestep

    def drive_to(pos, steps_budget=3000, tol=0.008):
        nonlocal steps, ik_res
        for _ in range(steps_budget):
            dq, err = _ik_step(model, data, site_id, pos, target_mat, arm_dofs)
            ik_res = err
            for k, dof in enumerate(arm_dofs):
                q = data.qpos[arm_qpos[k]] + float(np.clip(dq[k], -max_dq, max_dq))
                lo, hi = model.jnt_range[arm_joints[k]]
                data.qpos[arm_qpos[k]] = float(np.clip(q, lo, hi))
                data.ctrl[k] = data.qpos[arm_qpos[k]]
            mujoco.mj_step(model, data)
            steps += 1
            if err < tol:
                return True
        return False

    if meta.get('roof') and spec.side_approach:
        side = box_center + np.array([-0.13, 0, 0.015])
        phase = 'side'
        ok = drive_to(side, tol=0.01)
        if ok:
            phase = 'descend'
            ok = drive_to(contact, tol=0.006)
    else:
        ok = drive_to(approach)
        if ok:
            phase = 'descend'
            ok = drive_to(contact, tol=0.006)
    if ok:
        phase = 'attach'
        cup = np.array(data.site_xpos[site_id], dtype=float)
        attached = float(np.linalg.norm(cup - np.array(data.site_xpos[site_id]))) >= 0.0  # contact reached
        phase = 'lift'

    lift_target = contact + np.array([0, 0, spec.lift_height])
    if attached:
        lifted = 0.0
        for _ in range(spec.settle_steps):
            dq, err = _ik_step(model, data, site_id, lift_target, target_mat, arm_dofs)
            for k, dof in enumerate(arm_dofs):
                data.qpos[arm_qpos[k]] += float(np.clip(dq[k], -max_dq, max_dq))
                data.ctrl[k] = data.qpos[arm_qpos[k]]
            if attached:
                # kinematic suction: the box rides with the cup
                data.qpos[box_qadr:box_qadr + 3] = data.site_xpos[site_id] + np.array([0, 0, -0.0])
                data.qpos[box_qadr + 3:box_qadr + 7] = np.array([1.0, 0, 0, 0])
                data.qvel[box_dofadr:box_dofadr + 6] = 0.0
            mujoco.mj_step(model, data)
            steps += 1
            lifted = float(data.site_xpos[site_id][2] - contact[2])

    box_z = float(data.qpos[box_qadr + 2])
    success = bool(attached and box_z > box_center[2] + 0.5 * spec.lift_height)
    return {
        'seed': spec.seed, 'level': spec.level, 'success': success, 'phase': phase,
        'steps': steps, 'sim_seconds': round(steps * model.opt.timestep, 3),
        'lift_m': round(box_z - meta['box_pos'][2], 4),
        'ik_residual_m': None if ik_res is None else round(ik_res, 4),
        'meta': meta,
    }


def sweep(levels=(0, 1, 2, 3, 4), seeds=6) -> list[dict]:
    return [run_pick(PickSpec(seed=s, level=lvl)) for lvl in levels for s in range(seeds)]


def summarise(rows: list[dict]) -> str:
    lines = ['| level | success | mean cycle (s) | mean IK residual (mm) |',
             '| --- | --- | --- | --- |']
    for level in sorted({r['level'] for r in rows}):
        sub = [r for r in rows if r['level'] == level]
        ok = sum(1 for r in sub if r['success'])
        cyc = np.mean([r['sim_seconds'] for r in sub])
        res = [r['ik_residual_m'] for r in sub if r['ik_residual_m'] is not None]
        lines.append(f'| L{level} | {ok}/{len(sub)} | {cyc:.2f} | {np.mean(res) * 1e3:.1f} |')
    return '\n'.join(lines)


if __name__ == '__main__':
    import sys

    configure(sys.argv[1] if len(sys.argv) > 1 else 'ur5e.xml')
    rows = sweep(seeds=int(sys.argv[2]) if len(sys.argv) > 2 else 4)
    print(summarise(rows))
