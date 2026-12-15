"""UR5e pick regression: contact-gated, idealised suction in MuJoCo.

A velocity-limited kinematic IK command drives the arm. Only an aligned cup/box contact
may activate a weld. The box remains a simulated free body throughout the episode.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

UR5E_XML = None  # set by configure(); keeps this module importable without the asset


def configure(ur5e_path: str) -> None:
    """Load a Menagerie UR5e into memory without modifying the source model."""
    from pathlib import Path
    from xml.etree import ElementTree as ET

    global UR5E_XML
    src = Path(ur5e_path).resolve()
    root = ET.parse(src).getroot()
    compiler = root.find('compiler')
    wrist = root.find(".//body[@name='wrist_3_link']")
    if compiler is None or wrist is None:
        raise ValueError('expected Menagerie UR5e with a compiler and wrist_3_link')
    compiler.set('meshdir', (src.parent / compiler.get('meshdir', '')).resolve().as_posix())
    # The mounting site is at +100 mm along local Y. Align the cup cylinder
    # with the same axis so its flat face sits 24 mm in front of the flange.
    if wrist.find("geom[@name='cup']") is None:
        cup = ET.Element('geom', name='cup', type='cylinder', size='0.028 0.012',
                         pos='0 0.112 0', quat='-1 1 0 0', rgba='0.15 0.15 0.15 1',
                         mass='0.05', contype='1', conaffinity='1')
        wrist.insert(0, cup)
    UR5E_XML = ''.join(ET.tostring(node, encoding='unicode') for node in root)


@dataclass
class PickSpec:
    seed: int = 0
    level: int = 0              # 0: fixed, 1: xy jitter, 2: +yaw, 3: +size, 4: +light
    box_xy: tuple[float, float] = (0.35, 0.0)
    box_size: float = 0.04
    lift_height: float = 0.12
    settle_steps: int = 120
    side_approach: bool = True   # plan with ray and IK checks, or use a fixed top approach
    standoff_m: float = 0.0   # positive tool height bias for negative controls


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
    if UR5E_XML is None:
        raise ValueError('call configure(path_to_ur5e_xml) before running a pick')
    axes = LEVELS[spec.level]
    bx = spec.box_xy[0] + rng.uniform(-axes['xy'], axes['xy'])
    by = spec.box_xy[1] + rng.uniform(-axes['xy'], axes['xy'])
    yaw = rng.uniform(-axes['yaw'], axes['yaw'])
    size = spec.box_size + rng.uniform(-axes['size'], axes['size']) * 0.5
    light = 1.0 + rng.uniform(-axes['light'], axes['light'])

    half = size
    roof_geom = ''
    if axes.get('roof'):
        # overhang: covers the box from the -x side and reaches just past its centre.
        # A full cover makes the scene infeasible (measured: every approach blocked), which tests
        # the refusal path but not the planner's ability to choose.
        roof_z = 0.02 + 2 * half + 0.05
        roof_cx = bx - 0.09
        roof_geom = (f'<geom name="shelf_roof" type="box" size="0.10 0.12 0.008" '
                     f'pos="{roof_cx:.4f} {by:.4f} {roof_z:.4f}" rgba="0.85 0.49 0.13 1"/>')
    xml = f"""<mujoco>
  {UR5E_XML}
  <option timestep="0.002"/>
  <visual><global offwidth="640" offheight="480"/></visual>
  <asset>
    <texture type="skybox" builtin="gradient" rgb1="0.05 0.10 0.16" rgb2="0.18 0.26 0.36"
             width="128" height="128"/>
  </asset>
  <worldbody>
    <light name="sun" pos="0.4 0 1.6" dir="0 0 -1" diffuse="{light:.3f} {light:.3f} {light:.3f}"/>
    <geom name="table" type="box" size="0.45 0.35 0.02" pos="0.35 0 0.0" rgba="0.30 0.39 0.47 1"/>
    {roof_geom}
    <body name="box" pos="{bx:.4f} {by:.4f} {0.02 + half:.4f}" euler="0 0 {yaw:.4f}">
      <freejoint name="box_free"/>
      <geom name="box_geom" type="box" size="{half:.4f} {half:.4f} {half:.4f}" rgba="0.06 0.68 0.72 1"
            mass="0.25" friction="1.2 0.05 0.001"/>
    </body>
  </worldbody>
  <equality>
    <weld name="suction" body1="wrist_3_link" body2="box" active="false" solref="0.005 1"/>
  </equality>
</mujoco>"""
    meta = {'box_pos': [bx, by, 0.02 + half], 'size': half, 'yaw': yaw, 'light': light,
            'level': spec.level, 'seed': spec.seed, 'roof': bool(axes.get('roof')),
            'side_approach': spec.side_approach}
    return xml, meta



def _unit(v):
    arr = np.asarray(v, dtype=float)
    return arr / (np.linalg.norm(arr) + 1e-12)


def _rot_from_dir(direction: np.ndarray) -> np.ndarray:
    """Cup frame whose z axis points along the approach direction.

    Must agree with the fixed top-down matrix used before planning existed (diag(1, -1, -1)),
    otherwise the planner picks a frame the arm cannot reach and every level fails.
    """
    d = _unit(direction)
    z = d
    up = np.array([0.0, 1.0, 0.0]) if abs(float(z[2])) > 0.95 else np.array([0.0, 0.0, 1.0])
    x = np.cross(z, up)
    x = x / (np.linalg.norm(x) + 1e-12)
    y = np.cross(z, x)
    return np.column_stack([x, y, z])


def plan_approach(model, data, site_id, box_center, size, arm_dofs, arm_qpos,
                  candidates=None, exclude_body=-1) -> dict:
    """Pick an approach the arm can actually execute.

    Two filters, in order:
      1. ray cast from the approach point toward the box - a shelf roof kills that direction
      2. IK feasibility from the *current* joint state - a direction can be geometrically clear and
         still be unreachable with the cup held level (this is what made the naive side approach
         fail with a 317 mm residual in v1)

    Returns the first candidate passing both, plus a diagnostic log of every candidate.
    """
    import mujoco

    top = np.array(box_center, dtype=float) + np.array([0.0, 0.0, size])
    if candidates is None:
        candidates = [
            ('top-down', [0.0, 0.0, -1.0]),
            ('front-30', [0.5, 0.0, -1.0]),
            ('left-30', [-0.5, 0.0, -1.0]),
            ('right-30', [0.0, 0.5, -1.0]),
            ('front-55', [0.82, 0.0, -0.57]),
            ('right-mid', [1.0, 0.0, -0.7]),
            ('right-flat', [1.0, 0.0, -0.35]),
        ]

    log = []
    for label, raw_dir in candidates:
        direction = _unit(raw_dir)
        approach = top - direction * 0.12
        geomid = np.array([-1], dtype=np.int32)
        # exclude the target box: hitting it is the goal, not an obstruction
        dist = mujoco.mj_ray(model, data, approach, direction, None, 1, exclude_body, geomid)
        if dist >= 0 and dist < 0.10:
            log.append((label, 'blocked', round(float(dist), 4)))
            continue

        rot = _rot_from_dir(direction)
        probe = mujoco.MjData(model)
        probe.qpos[:] = data.qpos
        mujoco.mj_forward(model, probe)
        residual = 1e9
        for _ in range(400):
            dq, residual = _ik_step(model, probe, site_id, approach, rot, arm_dofs)
            for k in range(len(arm_dofs)):
                q = probe.qpos[arm_qpos[k]] + float(np.clip(dq[k], -0.01, 0.01))
                lo, hi = model.jnt_range[int(np.where(model.jnt_qposadr == arm_qpos[k])[0][0])]
                probe.qpos[arm_qpos[k]] = float(np.clip(q, lo, hi))
            mujoco.mj_forward(model, probe)
            if residual < 0.004:
                break

        feasible = residual < 0.01
        log.append((label, 'feasible' if feasible else 'ik-fail', round(float(residual), 4)))
        if feasible:
            return {'label': label, 'direction': direction, 'approach': approach,
                    'rotation': rot, 'residual': float(residual), 'log': log}

    return {'label': 'none', 'direction': None, 'approach': None, 'rotation': None,
            'residual': None, 'log': log}


def _pose_err(model, data, site_id: int, target_pos: np.ndarray, target_mat: np.ndarray):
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


def stable_lift(heights, target):
    """All hold samples must be within 5 mm of the target with <= 3 mm variation."""
    return bool(len(heights) >= 2 and np.isfinite(heights).all()
                and min(heights) >= target - 0.005 and max(heights) <= target + 0.005
                and max(heights) - min(heights) <= 0.003)


def _weld_at_contact(model, data):
    """Lock the measured relative transform. The box stays a simulated free body."""
    import mujoco

    wrist, box = data.body('wrist_3_link'), data.body('box')
    rotation = wrist.xmat.reshape(3, 3).T
    eq = model.equality('suction').id
    model.eq_data[eq, 3:6] = rotation @ (box.xpos - wrist.xpos)
    relrot = rotation @ box.xmat.reshape(3, 3)
    mujoco.mju_mat2Quat(model.eq_data[eq, 6:10], relrot.ravel())
    data.eq_active[eq] = 1


def run_pick(spec: PickSpec, max_steps: int = 4000, *, observe=None) -> dict:
    import mujoco

    if spec.lift_height <= 0.005 or spec.settle_steps < 2:
        raise ValueError('require a lift above 5 mm and at least two hold samples')
    rng = __import__('random').Random(spec.seed)
    xml, meta = _scene_xml(spec, rng)
    model = mujoco.MjModel.from_xml_string(xml)
    data = mujoco.MjData(model)
    mujoco.mj_resetDataKeyframe(model, data, 0)   # UR5e keyframe "home"
    mujoco.mj_forward(model, data)

    site_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, 'attachment_site')
    box_joint = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, 'box_free')
    box_qadr = model.jnt_qposadr[box_joint]

    # arm joints are the first six hinge joints of the UR5e (free joint of the box excluded)
    joint_names = [mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_JOINT, j) for j in range(model.njnt)]
    arm_joints = [j for j, n in enumerate(joint_names) if n and n.endswith('_joint') and n != 'box_free']
    arm_dofs = [model.jnt_dofadr[j] for j in arm_joints]
    arm_qpos = [model.jnt_qposadr[j] for j in arm_joints]

    target_mat = np.array([[1.0, 0, 0], [0, -1.0, 0], [0, 0, -1.0]])   # cup pointing down
    box_center = np.array(meta['box_pos'], dtype=float)
    approach = box_center + np.array([0, 0, 0.12])
    ids = {name: model.geom(name).id for name in ('cup', 'box_geom')}
    roof = model.geom('shelf_roof').id if meta['roof'] else -1
    initial_z = float(data.qpos[box_qadr + 2])
    phase, reason = 'approach', 'timeout'
    steps = 0
    first_contact = shelf_contact = None
    attached = False
    ik_res = None
    max_dq = 2.5 * model.opt.timestep
    hold = []
    top = box_center + [0, 0, meta['size']]

    def advance(pos, rot):
        nonlocal steps, shelf_contact, ik_res, first_contact
        waypoint = pos
        if phase == 'descend':
            delta = pos - data.site_xpos[site_id]
            waypoint = data.site_xpos[site_id] + delta * min(1., 0.0006 / max(np.linalg.norm(delta), 1e-12))
        dq, _ = _ik_step(model, data, site_id, waypoint, rot, arm_dofs)
        lo, hi = model.jnt_range[arm_joints].T
        q = np.clip(data.qpos[arm_qpos] + np.clip(dq, -max_dq, max_dq), lo, hi)
        data.qpos[arm_qpos] = data.ctrl[:6] = q
        data.qvel[arm_dofs] = 0
        mujoco.mj_step(model, data)
        mujoco.mj_forward(model, data)  # contacts and site pose at the same state
        steps += 1
        ik_res = float(np.linalg.norm(data.site_xpos[site_id] - pos))
        touching = False
        for c in data.contact:
            if c.dist > 0:
                continue
            pair = {int(c.geom1), int(c.geom2)}
            if roof in pair and shelf_contact is None:
                shelf_contact = steps
            if pair == {ids['cup'], ids['box_geom']}:
                touching = True
                if first_contact is None:
                    first_contact = steps
        if observe:
            observe(model, data, phase, steps)
        return touching

    def move(pos, rot, tolerance):
        nonlocal reason
        while steps < max_steps:
            touching = advance(pos, rot)
            if shelf_contact is not None:
                reason = 'shelf_contact'
                break
            if phase == 'descend' and touching:
                return True
            if ik_res < tolerance and np.linalg.norm(_pose_err(model, data, site_id, pos, rot)[3:]) < 0.01:
                if phase != 'descend':
                    return True
                reason = 'no_contact'
                break
        return False

    plan = {'label': 'fixed', 'rotation': target_mat, 'approach': approach}
    if spec.side_approach:
        plan = plan_approach(model, data, site_id, box_center, meta['size'], arm_dofs, arm_qpos,
                             exclude_body=model.body('box').id)

    # The flange is 24 mm above the cup face. Leave a small preload for contact.
    contact = top + [0, 0, 0.0235 + spec.standoff_m]
    if plan['approach'] is None:
        reason = 'no_path'
    elif move(plan['approach'], plan['rotation'], 0.006):
        phase = 'descend'
        if move(contact, target_mat, 0.0002):
            # Require top-face alignment as well as an active contact with THIS box.
            delta = data.site_xpos[site_id] - data.body('box').xpos
            aligned = (np.linalg.norm(delta[:2]) < meta['size'] - 0.028 and
                       abs(delta[2] - meta['size'] - 0.024) < 0.003 and
                       data.site_xmat[site_id][8] < -0.999)
            if not aligned:
                reason = 'off_center'
            else:
                _weld_at_contact(model, data)
                attached = True
                phase = 'lift'
                start = data.site_xpos[site_id].copy()
                # Ramp the commanded lift at 0.30 m/s, then record a hold window.
                lift_steps = math.ceil(spec.lift_height / (0.30 * model.opt.timestep))
                for i in range(1, lift_steps + spec.settle_steps + 1):
                    if steps >= max_steps:
                        break
                    if i > lift_steps:
                        phase = 'hold'
                    goal = start + [0, 0, spec.lift_height * min(1.0, i / lift_steps)]
                    advance(goal, target_mat)
                    if shelf_contact is not None:
                        reason = 'shelf_contact'
                        break
                    if phase == 'hold':
                        hold.append(float(data.qpos[box_qadr + 2]) - initial_z)
                else:
                    reason = 'ok' if stable_lift(hold, spec.lift_height) else 'unstable_lift'

    box_z = float(data.qpos[box_qadr + 2])
    success = reason == 'ok'
    return {
        'reason': reason, 'cup_contact_step': first_contact, 'shelf_contact_step': shelf_contact,
        'weld_activated': attached, 'hold_samples': len(hold),
        'min_hold_m': round(min(hold), 5) if hold else None,
        'max_hold_m': round(max(hold), 5) if hold else None,
        'seed': spec.seed, 'level': spec.level, 'success': success, 'phase': phase,
        'steps': steps, 'sim_seconds': round(steps * model.opt.timestep, 3),
        'lift_m': round(box_z - initial_z, 4),
        'ik_residual_m': None if ik_res is None else round(ik_res, 4),
        'plan': {'label': plan.get('label'),
                 'residual': None if plan.get('residual') is None else round(float(plan['residual']), 4),
                 'log': plan.get('log', [])},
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
        residual = f'{np.mean(res) * 1e3:.1f}' if res else 'n/a'
        lines.append(f'| L{level} | {ok}/{len(sub)} | {cyc:.2f} | {residual} |')
    return '\n'.join(lines)


if __name__ == '__main__':
    import sys

    configure(sys.argv[1] if len(sys.argv) > 1 else 'ur5e.xml')
    rows = sweep(seeds=int(sys.argv[2]) if len(sys.argv) > 2 else 4)
    print(summarise(rows))
