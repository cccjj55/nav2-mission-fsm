"""Pick task tests. They need a UR5e MJCF; set UR5E_XML to run them, otherwise they skip.

    export UR5E_XML=/path/to/universal_robots_ur5e/ur5e.xml   (MuJoCo Menagerie, Apache-2.0)
"""
from __future__ import annotations

import os

import pytest

from warehouse_amr_platform import pick_task

ASSET = os.environ.get('UR5E_XML', '')
needs_asset = pytest.mark.skipif(not ASSET or not os.path.exists(ASSET),
                                 reason='UR5E_XML not set; Menagerie asset required')


@pytest.fixture(scope='module', autouse=True)
def _configure():
    if ASSET and os.path.exists(ASSET):
        pick_task.configure(ASSET)


@needs_asset
def test_clean_pick_succeeds():
    r = pick_task.run_pick(pick_task.PickSpec(seed=0, level=0))
    assert r['success'], r
    assert r['ik_residual_m'] < 0.01, r


@needs_asset
def test_same_seed_same_trace():
    a = pick_task.run_pick(pick_task.PickSpec(seed=3, level=2))
    b = pick_task.run_pick(pick_task.PickSpec(seed=3, level=2))
    assert a == b


@needs_asset
def test_workspace_jitter_is_not_the_hard_part():
    """L4 moves the box up to 5 cm and yaws it; a 0.85 m arm should not care."""
    rows = [pick_task.run_pick(pick_task.PickSpec(seed=s, level=4)) for s in range(3)]
    assert sum(r['success'] for r in rows) >= 2


@needs_asset
def test_planner_refuses_the_fully_covered_scene():
    """L5's roof spans the whole pick zone, so every approach is blocked and 'refuse' is correct."""
    rows = [pick_task.run_pick(pick_task.PickSpec(seed=s, level=5, side_approach=True))
            for s in range(2)]
    assert all(r['plan']['label'] == 'none' for r in rows), rows
    assert all(any(entry[1] == 'blocked' for entry in r['plan']['log']) for r in rows)


@needs_asset
def test_cycle_time_is_physically_plausible():
    """Joint speed is clamped to 2.5 rad/s; a pick-and-lift must take more than a few hundred ms."""
    r = pick_task.run_pick(pick_task.PickSpec(seed=0, level=0))
    assert r['sim_seconds'] > 0.5


@needs_asset
def test_shelf_roof_costs_either_success_or_time():
    """With a roof the cup cannot descend vertically; something must give."""
    flat = [pick_task.run_pick(pick_task.PickSpec(seed=s, level=0)) for s in range(3)]
    roof = [pick_task.run_pick(pick_task.PickSpec(seed=s, level=5, side_approach=False))
            for s in range(3)]
    flat_ok = sum(r['success'] for r in flat) / len(flat)
    roof_ok = sum(r['success'] for r in roof) / len(roof)
    flat_time = sum(r['sim_seconds'] for r in flat) / len(flat)
    roof_time = sum(r['sim_seconds'] for r in roof) / len(roof)
    assert (roof_ok < flat_ok) or (roof_time > flat_time * 1.5), (flat_ok, roof_ok, flat_time, roof_time)
