"""Vision evaluation under domain randomisation.

Task: find every coloured cube in the rendered image, report where it is (pixels) and how far away
it is (metres from the depth buffer). Success is "detected within 20 px and depth within 5% of
ground truth" — a visual-servoing precondition, not a perception benchmark.

Nothing here is a neural network on purpose. A colour detector has a known failure mode
(colours drifting together under material jitter), so the degradation curve measures the scene
randomisation rather than the detector's training set.
"""
from __future__ import annotations

import json
import math
from dataclasses import dataclass

import numpy as np

from . import scene_gen


@dataclass
class Detection:
    colour: str
    found: bool
    px: tuple[float, float] | None
    depth: float | None
    error_px: float | None
    depth_error_pct: float | None


def _camera(model, cam_index: int = 0):
    """World pose of the camera: position and rotation matrix (3x3)."""
    import mujoco

    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    pos = np.array(data.cam_xpos[cam_index], dtype=float)
    mat = np.array(data.cam_xmat[cam_index], dtype=float).reshape(3, 3)
    fovy = float(model.cam_fovy[cam_index])
    return pos, mat, fovy


def project(world_xyz, cam_pos, cam_mat, width: int, height: int, fovy: float):
    """MuJoCo cameras look down -z in their own frame."""
    local = cam_mat.T @ (np.asarray(world_xyz, dtype=float) - cam_pos)
    if local[2] >= -1e-6:
        return None
    fy = 0.5 * height / math.tan(math.radians(fovy) * 0.5)
    fx = fy
    u = fx * local[0] / (-local[2]) + width / 2.0
    v = fy * local[1] / (-local[2]) + height / 2.0
    return float(u), float(v)


def rgb_to_hsv(rgb: np.ndarray) -> np.ndarray:
    """Vectorised RGB->HSV (h in [0,1)). Implemented here to keep the dependency list at numpy."""
    r, g, b = rgb[..., 0], rgb[..., 1], rgb[..., 2]
    mx = rgb.max(axis=-1)
    mn = rgb.min(axis=-1)
    diff = mx - mn + 1e-12
    h = np.zeros_like(mx)
    mask = mx == r
    h[mask] = ((g[mask] - b[mask]) / diff[mask]) % 6
    mask = mx == g
    h[mask] = (b[mask] - r[mask]) / diff[mask] + 2
    mask = mx == b
    h[mask] = (r[mask] - g[mask]) / diff[mask] + 4
    h = h / 6.0
    s = diff / (mx + 1e-12)
    v = mx
    return np.stack([h, s, v], axis=-1)


def detect(img: np.ndarray, colour: str, tolerance: float = 0.045) -> tuple[float, float] | None:
    """Hue-based detection: robust to lighting scale, sensitive to hue shifts (which is what
    material randomisation actually does)."""
    from .scene_gen import PALETTE

    hsv = rgb_to_hsv(img.astype(np.float32) / 255.0)
    base = np.array(PALETTE[colour], dtype=np.float32)
    target_h = float(rgb_to_hsv((base / max(base.max(), 1e-6))[None, None, :])[0, 0, 0])
    dh = np.abs(hsv[..., 0] - target_h)
    dh = np.minimum(dh, 1.0 - dh)          # hue wraps
    mask = (dh < tolerance) & (hsv[..., 1] > 0.35) & (hsv[..., 2] > 0.15)
    if mask.sum() < 20:
        return None
    ys, xs = np.nonzero(mask)
    return float(xs.mean()), float(ys.mean())


def evaluate(spec: scene_gen.SceneSpec) -> dict:
    import mujoco

    xml, meta = scene_gen.build(spec)
    model = mujoco.MjModel.from_xml_string(xml)
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)

    renderer = mujoco.Renderer(model, height=spec.height, width=spec.width)
    renderer.update_scene(data, camera=0)
    # MuJoCo returns frames in OpenGL convention (row 0 = bottom); flip to image convention
    img = np.asarray(renderer.render())[::-1]

    renderer.enable_depth_rendering()
    renderer.update_scene(data, camera=0)
    depth = np.asarray(renderer.render())[::-1]
    renderer.disable_depth_rendering()

    cam_pos, cam_mat, fovy = _camera(model)
    results = []
    for obj in meta['objects']:
        # ground truth is the *top face* centre: that is the surface the detector actually sees
        world = (obj['xy'][0], obj['xy'][1], 2.0 * obj['z'])
        expected_px = project(world, cam_pos, cam_mat, spec.width, spec.height, fovy)
        found_px = detect(img, obj['colour'])
        if expected_px is None or found_px is None:
            results.append(Detection(obj['colour'], False, found_px, None, None, None))
            continue
        err = math.hypot(found_px[0] - expected_px[0], found_px[1] - expected_px[1])
        depth_val = None
        depth_err = None
        u, v = int(round(found_px[0])), int(round(found_px[1]))
        if 0 <= v < depth.shape[0] and 0 <= u < depth.shape[1]:
            depth_val = float(depth[v, u])
            true_m = float(np.linalg.norm(np.asarray(world) - cam_pos))
            if true_m > 0:
                depth_err = abs(depth_val - true_m) / true_m * 100.0
        ok = err <= 20.0 and (depth_err is None or depth_err <= 5.0)
        results.append(Detection(obj['colour'], ok, found_px, depth_val, round(err, 2),
                                 None if depth_err is None else round(depth_err, 2)))

    ok = sum(1 for d in results if d.found)
    errs = [d.error_px for d in results if d.error_px is not None]
    return {
        'level': spec.level, 'seed': spec.seed, 'objects': len(results),
        'detected': ok, 'rate': round(ok / len(results), 3),
        'mean_error_px': round(float(np.mean(errs)), 2) if errs else None,
        'hash': meta['hash'], 'detections': [d.__dict__ for d in results],
    }


def sweep(levels=(0, 1, 2, 3, 4), seeds=8, objects=4) -> list[dict]:
    rows = []
    for level in levels:
        for seed in range(seeds):
            rows.append(evaluate(scene_gen.SceneSpec(seed=seed, objects=objects, level=level)))
    return rows


def summarise(rows: list[dict]) -> str:
    lines = ['| randomisation level | detected / objects | rate | mean pixel error |',
             '| --- | --- | --- | --- |']
    for level in sorted({r['level'] for r in rows}):
        sub = [r for r in rows if r['level'] == level]
        det = sum(r['detected'] for r in sub)
        total = sum(r['objects'] for r in sub)
        errs = [r['mean_error_px'] for r in sub if r['mean_error_px'] is not None]
        mean_err = f'{np.mean(errs):.1f} px' if errs else '—'
        lines.append(f'| L{level} | {det} / {total} | {det / total:.0%} | {mean_err} |')
    return '\n'.join(lines)


def main(argv: list[str]) -> int:
    seeds = int(argv[1]) if len(argv) > 1 else 8
    objects = int(argv[2]) if len(argv) > 2 else 4
    rows = sweep(seeds=seeds, objects=objects)
    print(summarise(rows))
    if len(argv) > 3:
        with open(argv[3], 'w', encoding='utf-8') as fh:
            json.dump(rows, fh, indent=2)
        print(f'\nwrote {argv[3]}')
    return 0


if __name__ == '__main__':
    import sys

    raise SystemExit(main(sys.argv))
