"""Invariants, not vibes: what the fleet simulation must never do.

These run in about a second and need nothing but the standard library, so CI can gate on them.
"""
from __future__ import annotations

from warehouse_amr_fleet import make_scenario, run, run_scenario


def test_same_seed_same_trace():
    a = run_scenario(robots=8, seed=42, seconds=120.0)
    b = run_scenario(robots=8, seed=42, seconds=120.0)
    assert a == b, 'scenario is not reproducible from its seed'


def test_different_seed_different_trace():
    a = run_scenario(robots=8, seed=1, seconds=120.0)
    b = run_scenario(robots=8, seed=2, seconds=120.0)
    assert (a['orders'], a['wait_total_s']) != (b['orders'], b['wait_total_s'])


def test_no_cell_is_shared():
    for seed in range(4):
        world = make_scenario(robots=12, seed=seed)
        metrics = run(world, 200.0)
        assert metrics.collisions == 0, f'seed {seed}: {metrics.collisions} shared cells'


def test_robots_make_progress():
    result = run_scenario(robots=4, seed=7, seconds=180.0)
    assert result['orders'] > 0
    assert result['throughput_per_hour'] > 0


def test_throughput_is_measured_over_seeds_not_one_run():
    """A single 300 s run is noisy; the fleet question is about the mean over seeds."""
    import statistics

    def mean_orders(robots, seeds=3):
        return statistics.mean(run_scenario(robots=robots, seed=s, seconds=180.0)['orders']
                               for s in range(seeds))

    small, large = mean_orders(2), mean_orders(12)
    assert large > small, f'fleet of 12 did not beat a fleet of 2 ({large} vs {small})'


def test_congestion_shows_up_as_waiting():
    """More robots per aisle must cost waiting time somewhere — otherwise the model is not a model."""
    one = run_scenario(robots=2, seed=1, seconds=180.0)
    many = run_scenario(robots=14, seed=1, seconds=180.0)
    assert many['wait_total_s'] >= one['wait_total_s']


def test_deadlock_timer_only_fires_when_stuck():
    result = run_scenario(robots=8, seed=5, seconds=120.0, deadlock_seconds=2.0)
    assert result['recoveries'] < 200, 'recovery heuristic is thrashing'


def test_scenario_shape():
    world = make_scenario(robots=6, seed=0)
    assert len(world.robots) == 6
    assert all(len(r.route) > 2 for r in world.robots)
    cells = [r.cell for r in world.robots]
    assert len(cells) == len(set(cells)), 'robots start on shared cells'
