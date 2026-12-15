"""Pick task tests. They need a UR5e MJCF; set UR5E_XML to run them, otherwise they skip.

    export UR5E_XML=/path/to/universal_robots_ur5e/ur5e.xml   (MuJoCo Menagerie)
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
    assert r['success'] and r['weld_activated'], r
    assert r['cup_contact_step'] and r['shelf_contact_step'] is None
    assert r['hold_samples'] == 120 and r['min_hold_m'] >= 0.115
    assert r['max_hold_m'] - r['min_hold_m'] <= 0.003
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
def test_planner_rejects_the_straight_down_approach_under_a_shelf():
    """With a collider on the tool, the top-down axis is blocked by the overhang: the log must say so."""
    r = pick_task.run_pick(pick_task.PickSpec(seed=0, level=5, side_approach=True))
    log = r['plan']['log']
    assert any(entry[0] == 'top-down' and entry[1] == 'blocked' for entry in log), log


@needs_asset
def test_tool_collider_makes_the_fixed_strategy_fail():
    """Before the cup had a collider the arm passed through the shelf and 'succeeded' 2/4 times."""
    rows = [pick_task.run_pick(pick_task.PickSpec(seed=s, level=5, side_approach=False))
            for s in range(2)]
    assert sum(r['success'] for r in rows) == 0, rows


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


@needs_asset
def test_reaching_an_empty_pose_does_not_attach_the_box():
    r = pick_task.run_pick(pick_task.PickSpec(standoff_m=0.012))
    assert r['ik_residual_m'] < 0.001
    assert r['reason'] == 'no_contact' and r['cup_contact_step'] is None
    assert not r['weld_activated'] and not r['success']
    assert abs(r['lift_m']) < 0.001


@needs_asset
def test_shelf_strike_stops_execution():
    r = pick_task.run_pick(pick_task.PickSpec(level=5, side_approach=False))
    assert r['reason'] == 'shelf_contact' and r['shelf_contact_step'] == r['steps']
    assert not r['weld_activated'] and not r['success']


@needs_asset
def test_interrupted_lift_cannot_pass():
    spec = pick_task.PickSpec()
    completed = pick_task.run_pick(spec)
    r = pick_task.run_pick(spec, max_steps=completed['steps'] - 1)
    assert r['weld_activated'] and r['lift_m'] > 0.06
    assert not r['success'] and r['reason'] == 'timeout'


@pytest.mark.parametrize('heights', [
    [], [0.12], [0.121, 0.116], [0.12, 0.10], [0.12, float('nan')], [0.15, 0.15],
])
def test_reject_unstable_missing_or_out_of_band_hold(heights):
    assert not pick_task.stable_lift(heights, 0.12)


def test_accept_stable_hold():
    assert pick_task.stable_lift([0.118, 0.119, 0.120], 0.12)
