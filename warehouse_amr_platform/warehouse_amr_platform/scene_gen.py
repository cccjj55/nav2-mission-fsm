"""Procedural scene generation: one JSON spec + one seed -> a MuJoCo scene and its metadata.

The point is not to make pretty scenes. It is to make scenes that are (a) reproducible from a seed,
(b) describable in one file, and (c) randomised along named axes so a later evaluation can say
"detection rate fell from 100% to 62% when we jittered the camera" instead of "it feels fragile".
"""
from __future__ import annotations

import hashlib
import json
import random
from dataclasses import dataclass, field

PALETTE = {
    'red': (0.85, 0.12, 0.12),
    'green': (0.12, 0.70, 0.25),
    'blue': (0.15, 0.25, 0.85),
    'yellow': (0.90, 0.80, 0.15),
}

LEVELS = {
    0: dict(light=0.0, temperature=0.0, camera=0.0, material=0.0),
    1: dict(light=0.3, temperature=0.0, camera=0.0, material=0.0),
    2: dict(light=0.35, temperature=0.30, camera=0.0, material=0.20),
    3: dict(light=0.35, temperature=0.30, camera=2.0, material=0.35),
    4: dict(light=0.45, temperature=0.35, camera=2.0, material=0.55),
}


@dataclass
class SceneSpec:
    seed: int = 0
    objects: int = 4
    level: int = 0
    area: float = 0.45         # objects live in [-area, area]^2 on the floor
    camera_pos: tuple[float, float, float] = (0.0, 0.0, 2.0)   # top-down
    camera_fovy: float = 60.0
    width: int = 640
    height: int = 480
    extra: dict = field(default_factory=dict)

    def describe(self) -> dict:
        return {
            'seed': self.seed, 'objects': self.objects, 'level': self.level,
            'area': self.area, 'camera_pos': list(self.camera_pos),
            'camera_fovy': self.camera_fovy, 'resolution': [self.width, self.height],
        }


def _jitter_colour(rgb, amount, rng):
    """Blend the object toward a random colour. Blending (not just brightening) is what actually
    stresses a colour-based detector: brightness changes leave hue intact, hue mixing does not."""
    if amount <= 0:
        return tuple(rgb)
    other = (rng.random(), rng.random(), rng.random())
    a = rng.uniform(0.0, amount)
    return tuple(round(min(1.0, max(0.0, (1.0 - a) * c + a * o)), 4) for c, o in zip(rgb, other))


def build(spec: SceneSpec) -> tuple[str, dict]:
    rng = random.Random(spec.seed)
    axes = LEVELS[spec.level]

    names = list(PALETTE)
    rng.shuffle(names)
    objects = []
    for i in range(spec.objects):
        colour_name = names[i % len(names)]
        rgb = _jitter_colour(PALETTE[colour_name], axes['material'], rng)
        pos = (rng.uniform(-spec.area, spec.area), rng.uniform(-spec.area, spec.area))
        size = rng.uniform(0.045, 0.06)
        objects.append({
            'name': f'obj{i}', 'colour': colour_name, 'rgba': [round(c, 4) for c in rgb],
            'xy': [round(pos[0], 4), round(pos[1], 4)], 'size': round(size, 4),
            'z': round(size, 4),
        })

    light_scale = 1.0 + rng.uniform(-axes['light'], axes['light'])
    temp = rng.uniform(-axes['temperature'], axes['temperature'])
    base_rgb = (1.0, 1.0 * (1.0 + 0.3 * temp), 1.0 * (1.0 - 0.4 * temp))
    sun_rgb = [round(min(1.0, max(0.2, c * light_scale)), 4) for c in base_rgb]

    cam = list(spec.camera_pos)
    if axes['camera'] > 0:
        j = 0.02 * axes['camera']
        cam[0] += rng.uniform(-j, j)
        cam[1] += rng.uniform(-j, j)
        cam[2] += rng.uniform(-j, j)

    geoms = '\n'.join(
        f'<body name="{o["name"]}" pos="{o["xy"][0]} {o["xy"][1]} {o["z"]}">'
        f'<geom type="box" size="{o["size"]} {o["size"]} {o["size"]}" rgba="{o["rgba"][0]} {o["rgba"][1]} {o["rgba"][2]} 1"/>'
        f'</body>'
        for o in objects
    )

    xml = f"""<mujoco>
  <visual><global offwidth="{spec.width}" offheight="{spec.height}"/></visual>
  <worldbody>
    <light name="sun" pos="0 -1 3" dir="0 0 -1" diffuse="{sun_rgb[0]} {sun_rgb[1]} {sun_rgb[2]}"/>
    <camera name="cam" pos="{cam[0]:.4f} {cam[1]:.4f} {cam[2]:.4f}" xyaxes="1 0 0 0 1 0" fovy="{spec.camera_fovy}"/>
    <geom name="floor" type="plane" size="3 3 0.01" rgba="0.45 0.45 0.45 1"/>
    {geoms}
  </worldbody>
</mujoco>"""

    meta = {
        'spec': spec.describe(),
        'axes': axes,
        'objects': objects,
        'light': {'intensity_scale': round(light_scale, 4), 'diffuse': sun_rgb},
        'camera': {'pos': [round(c, 4) for c in cam], 'fovy': spec.camera_fovy,
                   'width': spec.width, 'height': spec.height},
        'hash': hashlib.sha256(xml.encode('utf-8')).hexdigest()[:16],
    }
    return xml, meta


def write(spec: SceneSpec, out_dir: str) -> dict:
    import os

    os.makedirs(out_dir, exist_ok=True)
    xml, meta = build(spec)
    xml_path = os.path.join(out_dir, f'scene_L{spec.level}_s{spec.seed}.xml')
    meta_path = os.path.join(out_dir, f'scene_L{spec.level}_s{spec.seed}.json')
    with open(xml_path, 'w', encoding='utf-8') as fh:
        fh.write(xml)
    with open(meta_path, 'w', encoding='utf-8') as fh:
        json.dump(meta, fh, indent=2, ensure_ascii=False)
    return {'xml': xml_path, 'meta': meta_path, 'hash': meta['hash']}
