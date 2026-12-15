"""Reproduce the three pick regressions and optionally render an aligned MuJoCo replay."""
import argparse
from dataclasses import asdict
import json
from pathlib import Path

import mujoco
from PIL import Image, ImageDraw, ImageFont

from .pick_task import PickSpec, configure, run_pick

CASES = [
    ('Nominal lift', PickSpec(), 'ok'),
    ('Tool bias +12 mm', PickSpec(standoff_m=0.012), 'no_contact'),
    ('Shelf overhang', PickSpec(level=5, side_approach=False), 'shelf_contact'),
]
W, H = 336, 286


def simulate(spec, render):
    track = []
    last = None

    def sample(model, data, phase, step):
        nonlocal last
        last = (model, data.qpos.copy(), phase, step)
        if step >= 360 and step % 12 == 0:
            track.append(last)

    row = run_pick(spec, observe=sample if render else None)
    if not render or last is None:
        return row, {}
    track.append(last)
    model = track[0][0]
    data = mujoco.MjData(model)
    camera = mujoco.MjvCamera()
    camera.lookat[:] = model.body('box').pos
    camera.lookat[2] = 0.154
    camera.distance, camera.azimuth, camera.elevation = 0.455, 112, (-2 if spec.standoff_m else -14)
    opts = mujoco.MjvOption()
    opts.geomgroup[3] = 0  # hide the robot's auxiliary collision shapes
    frames = {}
    with mujoco.Renderer(model, height=H, width=W) as renderer:
        for _, qpos, phase, step in track:
            data.qpos[:] = qpos
            mujoco.mj_forward(model, data)
            renderer.update_scene(data, camera=camera, scene_option=opts)
            frames[step] = (Image.fromarray(renderer.render()), phase,
                            1000 * (data.body('box').xpos[2] - model.body('box').pos[2]))
    return row, frames


def font(size, bold=False):
    for family in (('DejaVuSans-Bold.ttf', 'arialbd.ttf') if bold else ('DejaVuSans.ttf', 'arial.ttf')):
        try:
            return ImageFont.truetype(family, size)
        except OSError:
            pass
    return ImageFont.load_default(size=size)


def replay(results, dest):
    title, label, small = font(22, True), font(19, True), font(17)
    frames = []
    for step in range(360, max(row['steps'] for row, _ in results) + 12, 12):
        scene = Image.new('RGB', (W * 3 + 8, H + 155), '#0d1927')
        draw = ImageDraw.Draw(scene)
        draw.text((15, 12), 'UR5e    /    Pick regression', font=title, fill='#f7faff')
        draw.text((scene.width - 16, 16), 'MuJoCo    +    ideal weld      |      0.24x replay',
                  anchor='ra', font=small, fill='#b7cde4')
        for i, ((name, _, _), (row, track)) in enumerate(zip(CASES, results)):
            x = i * (W + 4)
            im, phase, lift = track[min(step, max(track))]
            scene.paste(im, (x, 91))
            done = step >= row['steps']
            status = {'ok': 'STABLE LIFT', 'shelf_contact': 'SHELF HIT',
                      'no_contact': 'NO CONTACT'}[row['reason']] if done else phase.upper()
            color = ('#71e8c9' if row['success'] else '#ffb56c') if done else '#b7cde4'
            draw.rectangle((x, 50, x + W - 1, 90), fill='#1c3046')
            draw.text((x + 16, 58), f'0{i+1}   {name}', font=label, fill='#eff6ff')
            draw.text((x + 15, H+101), status, font=label, fill=color)
            draw.text((x + W - 15, H+102), f'{lift:.1f} mm', font=small, fill='white', anchor='ra')
            draw.line((x+16, H+137, x+W-16, H+137), fill='#304559', width=4)
            draw.line((x+16, H+137, x+16+(W-32)*min(1,step/row['steps']), H+137), fill=color, width=4)
        frames.append(scene)
    frames[0].save(dest, save_all=True, append_images=frames[1:],
                   duration=[100]*(len(frames)-1)+[2000], loop=0, optimize=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('xml', help='Menagerie universal_robots_ur5e/ur5e.xml')
    parser.add_argument('--gif', type=Path, help='Optional offscreen render (requires OpenGL)')
    parser.add_argument('--out', type=Path, default=Path('pick_cases.jsonl'))
    args = parser.parse_args()
    configure(args.xml)
    results = []
    with args.out.open('w', encoding='utf8') as out:
        for name, spec, expected in CASES:
            row, track = simulate(spec, args.gif is not None)
            record = dict(case=name, mujoco=mujoco.__version__, spec=asdict(spec), result=row)
            print(json.dumps(record, allow_nan=False), file=out)
            print(name, row['reason'], row['lift_m'], flush=True)
            if row['reason'] != expected:
                raise RuntimeError(f'{name}: expected {expected}, got {row}')
            results.append((row, track))
    if args.gif:
        replay(results, args.gif)


if __name__ == '__main__':
    main()
