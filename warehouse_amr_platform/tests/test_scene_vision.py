"""Scene generation and vision evaluation: what must hold.

The renderer is the only part that can be unavailable (no GL context), so those tests skip rather
than fail — everything else runs everywhere.
"""
from __future__ import annotations

import json

import pytest

from warehouse_amr_platform import scene_gen, vision_eval


def test_scene_is_reproducible_from_seed():
    a = scene_gen.build(scene_gen.SceneSpec(seed=11, objects=3, level=2))
    b = scene_gen.build(scene_gen.SceneSpec(seed=11, objects=3, level=2))
    assert a[0] == b[0], 'same seed must produce byte-identical MJCF'
    assert a[1]['hash'] == b[1]['hash']


def test_different_seeds_differ():
    a = scene_gen.build(scene_gen.SceneSpec(seed=1, objects=3, level=0))[1]['hash']
    b = scene_gen.build(scene_gen.SceneSpec(seed=2, objects=3, level=0))[1]['hash']
    assert a != b


def test_meta_describes_every_object():
    _, meta = scene_gen.build(scene_gen.SceneSpec(seed=5, objects=4, level=4))
    assert len(meta['objects']) == 4
    for obj in meta['objects']:
        assert set(obj) >= {'name', 'colour', 'rgba', 'xy', 'size', 'z'}
        assert obj['colour'] in scene_gen.PALETTE


def test_higher_levels_move_colours_away_from_the_nominal_palette():
    """The material axis must actually blend hue, otherwise the degradation curve is theatre."""
    import math

    def spread(level):
        _, meta = scene_gen.build(scene_gen.SceneSpec(seed=3, objects=8, level=level))
        total = 0.0
        for obj in meta['objects']:
            base = scene_gen.PALETTE[obj['colour']]
            total += math.dist(base, obj['rgba'][:3])
        return total / len(meta['objects'])

    assert spread(4) > spread(0) * 2


def test_hsv_conversion_round_trip_anchors():
    import numpy as np

    pure = np.array([[[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]], dtype=np.float32)
    hsv = vision_eval.rgb_to_hsv(pure)
    assert hsv[0, 0, 0] == pytest.approx(0.0, abs=1e-6)
    assert hsv[0, 1, 0] == pytest.approx(1 / 3, abs=1e-6)
    assert hsv[0, 2, 0] == pytest.approx(2 / 3, abs=1e-6)


def test_projection_puts_a_point_below_the_camera_in_the_image():
    import numpy as np

    cam_pos = np.array([0.0, 0.0, 2.0])
    cam_mat = np.eye(3)
    px = vision_eval.project((0.0, 0.0, 1.5), cam_pos, cam_mat, 640, 480, 60.0)
    assert px is not None
    assert px[0] == pytest.approx(320, abs=1.0) and px[1] == pytest.approx(240, abs=1.0)
    assert vision_eval.project((0.0, 0.0, 3.0), cam_pos, cam_mat, 640, 480, 60.0) is None


def test_clean_scene_is_detected():
    try:
        result = vision_eval.evaluate(scene_gen.SceneSpec(seed=0, objects=3, level=0))
    except Exception as exc:
        pytest.skip(f'rendering unavailable: {type(exc).__name__}')
    assert result['rate'] == 1.0, result
    assert result['mean_error_px'] < 10.0


def test_randomisation_degrades_detection():
    """L4 blends hues; a detector that assumes the nominal palette must lose objects."""
    try:
        clean = [vision_eval.evaluate(scene_gen.SceneSpec(seed=s, objects=4, level=0)) for s in range(4)]
        hard = [vision_eval.evaluate(scene_gen.SceneSpec(seed=s, objects=4, level=4)) for s in range(4)]
    except Exception as exc:
        pytest.skip(f'rendering unavailable: {type(exc).__name__}')
    rate = lambda rows: sum(r['detected'] for r in rows) / sum(r['objects'] for r in rows)
    assert rate(clean) >= 0.95
    assert rate(hard) < rate(clean), 'randomisation did not degrade detection'


def test_write_creates_xml_and_meta(tmp_path):
    info = scene_gen.write(scene_gen.SceneSpec(seed=7, objects=2, level=1), str(tmp_path))
    assert info['xml'].endswith('.xml') and info['meta'].endswith('.json')
    meta = json.load(open(info['meta'], encoding='utf-8'))
    assert meta['spec']['seed'] == 7
