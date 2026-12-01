"""Run one scenario and turn the trace into the numbers a fleet manager cares about."""
from __future__ import annotations

from .scenarios import make_scenario
from .world import run


def run_scenario(robots: int, seed: int, seconds: float = 300.0, dt: float = 0.05,
                 deadlock_seconds: float = 5.0) -> dict:
    world = make_scenario(robots=robots, seed=seed, deadlock_seconds=deadlock_seconds)
    metrics = run(world, seconds, dt)
    out = metrics.as_dict()
    out.update({
        'robots': robots,
        'seed': seed,
        'seconds': seconds,
        # legs per simulated hour: the throughput number a warehouse actually plans against
        'throughput_per_hour': round(metrics.orders / (seconds / 3600.0), 1),
    })
    return out
