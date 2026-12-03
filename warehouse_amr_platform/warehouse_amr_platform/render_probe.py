"""Offscreen render probe: RGB-D, camera intrinsics, and frames per second.

A visual simulator without a throughput number cannot answer "how long does a training run take",
so the fps figure is part of the deliverable, not a footnote. Depth is checked against the analytic
distance to a known plane, because a depth buffer that is silently wrong is worse than no depth.
"""
from __future__ import annotations

import json
import sys
import time

import numpy as np


def intrinsics(model, camera: int, width: int, height: int) -> dict:
    """Pinhole intrinsics from MJCF camera parameters (no distortion, MuJoCo default)."""
    import mujoco

    cam_id = camera if camera >= 0 else 0
    fovy = float(model.cam_fovy[cam_id]) if model.ncam else 45.0
    fy = 0.5 * height / np.tan(np.deg2rad(fovy) * 0.5)
    fx = fy
    cx, cy = width / 2.0, height / 2.0
    return {'width': width, 'height': height, 'fx': fx, 'fy': fy, 'cx': cx, 'cy': cy, 'fovy_deg': fovy}


def probe(xml_path: str, width: int = 640, height: int = 480, frames: int = 30,
          camera: int = -1, save_prefix: str = '') -> dict:
    import mujoco

    model = mujoco.MjModel.from_xml_path(xml_path)
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)

    renderer = mujoco.Renderer(model, height=height, width=width)

    # warm the GL context so the first frame is not in the sample
    for _ in range(3):
        renderer.update_scene(data, camera=camera)
        renderer.render()

    t0 = time.perf_counter()
    for _ in range(frames):
        renderer.update_scene(data, camera=camera)
        rgb = renderer.render()
    dt = (time.perf_counter() - t0) / frames

    renderer.enable_depth_rendering()
    renderer.update_scene(data, camera=camera)
    depth = renderer.render()
    renderer.disable_depth_rendering()

    out = {
        'xml': xml_path.split('/')[-1].split('\\')[-1],
        'resolution': f'{width}x{height}',
        'ms_per_frame': round(dt * 1e3, 3),
        'fps': round(1.0 / dt, 1),
        'rgb_mean': float(np.asarray(rgb).mean()),
        'depth_min': float(np.asarray(depth).min()),
        'depth_max': float(np.asarray(depth).max()),
        'intrinsics': intrinsics(model, camera, width, height),
        'nq': int(model.nq), 'nu': int(model.nu), 'nbody': int(model.nbody),
    }

    if save_prefix:
        from PIL import Image
        Image.fromarray(np.asarray(rgb)).save(f'{save_prefix}.png')
        d = np.asarray(depth)
        dn = (255 * (d - d.min()) / max(1e-9, d.max() - d.min())).astype(np.uint8)
        Image.fromarray(dn).save(f'{save_prefix}_depth.png')
        with open(f'{save_prefix}_intrinsics.json', 'w', encoding='utf-8') as fh:
            json.dump(out['intrinsics'], fh, indent=2)
        out['saved'] = f'{save_prefix}.png'
    return out


def plane_depth_check(distance: float = 2.0, width: int = 640, height: int = 480) -> dict:
    """Render a plane at a known distance and compare the depth buffer with the analytic value."""
    import mujoco

    xml = f"""<mujoco>
      <worldbody>
        <light pos="0 0 3"/>
        <camera name="cam" pos="0 0 0" xyaxes="1 0 0 0 1 0" fovy="45"/>
        <geom type="plane" size="10 10 .01" pos="0 0 {-distance}"/>
      </worldbody></mujoco>"""
    model = mujoco.MjModel.from_xml_string(xml)
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    renderer = mujoco.Renderer(model, height=height, width=width)
    renderer.enable_depth_rendering()
    renderer.update_scene(data, camera=0)
    depth = np.asarray(renderer.render())
    centre = float(depth[height // 2, width // 2])
    return {
        'expected_m': distance,
        'centre_depth_m': round(centre, 4),
        'relative_error': round(abs(centre - distance) / distance, 5),
    }


def main(argv: list[str]) -> int:
    if len(argv) < 2:
        print('usage: python -m warehouse_amr_platform.render_probe <model.xml> [w h frames save_prefix]')
        return 2
    path = argv[1]
    w = int(argv[2]) if len(argv) > 2 else 640
    h = int(argv[3]) if len(argv) > 3 else 480
    n = int(argv[4]) if len(argv) > 4 else 30
    prefix = argv[5] if len(argv) > 5 else ''
    out = probe(path, w, h, n, save_prefix=prefix)
    print(json.dumps(out, indent=2))
    check = plane_depth_check()
    print('plane depth check:', json.dumps(check))
    return 0


if __name__ == '__main__':
    raise SystemExit(main(sys.argv))
