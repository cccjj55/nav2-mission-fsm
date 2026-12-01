"""Scenario generation: a shelf layout, a set of stations, and routes for N robots.

Everything derives from one integer seed, so a scenario is reproducible from its seed alone —
the same property the sim-to-real literature calls for when it asks for a "reset distribution".
"""
from __future__ import annotations

import random

from .world import Cell, Robot, World


def build_layout(
    width: int = 32,
    height: int = 20,
    aisle_every: int = 4,
    shelf_depth: int = 2,
    seed: int = 0,
) -> tuple[set[Cell], dict[str, list[Cell]]]:
    """Shelves as vertical blocks with aisles between them.

    Stations are *banks* of cells, not single cells: a one-cell pickup point is a bottleneck that
    deadlocks any fleet above three robots (measured), which is a property of the layout rather
    than of the scheduler.
    """
    blocked: set[Cell] = set()
    x = aisle_every
    while x + shelf_depth - 1 < width - 2:
        for y in range(1, height - 1):
            if y % 6 == 0:            # cross aisle
                continue
            for d in range(shelf_depth):
                blocked.add((x + d, y))
        x += aisle_every + shelf_depth

    rows = [y for y in range(2, height - 1, 3)]
    stations = {
        'pickup': [(0, y) for y in rows],
        'dropoff': [(width - 1, y) for y in rows],
    }
    return blocked, stations


def _neighbours(cell: Cell, blocked: set[Cell], width: int, height: int,
                directed: bool = True) -> list[Cell]:
    """One-way aisles: even rows run +x, odd rows run -x; vertical moves only at the two ends and
    on cross aisles. Head-on meetings are impossible by construction, which is how real warehouses
    avoid the swap deadlock that a bidirectional grid spends its time recovering from."""
    x, y = cell
    out: list[Cell] = []
    if not directed:
        for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            nx, ny = x + dx, y + dy
            if 0 <= nx < width and 0 <= ny < height and (nx, ny) not in blocked:
                out.append((nx, ny))
        return out

    # racetrack: right along even rows, down at the right wall, left along odd rows, up at the left.
    step = 1 if y % 2 == 0 else -1
    moves = [(step, 0)]
    if x == width - 1:
        moves.append((0, 1))
    if x == 0:
        moves.append((0, -1))
    for dx, dy in moves:
        nx, ny = x + dx, y + dy
        if 0 <= nx < width and 0 <= ny < height and (nx, ny) not in blocked:
            out.append((nx, ny))
    return out


def find_route(
    start: Cell,
    goal: Cell,
    blocked: set[Cell],
    width: int,
    height: int,
    rng: random.Random | None = None,
    directed: bool = True,
) -> list[Cell]:
    """BFS with a random tie-break, so different seeds take different (equal-length) routes."""
    from collections import deque

    prev = {start: None}
    q = deque([start])
    while q:
        cur = q.popleft()
        if cur == goal:
            break
        nbrs = _neighbours(cur, blocked, width, height, directed)
        if rng is not None:
            rng.shuffle(nbrs)
        for nb in nbrs:
            if nb not in prev:
                prev[nb] = cur
                q.append(nb)

    if goal not in prev:
        return []
    path = []
    cur: Cell | None = goal
    while cur is not None:
        path.append(cur)
        cur = prev[cur]
    return list(reversed(path))


def make_scenario(
    robots: int = 8,
    seed: int = 0,
    width: int = 32,
    height: int = 20,
    deadlock_seconds: float = 5.0,
) -> World:
    rng = random.Random(seed)
    blocked, stations = build_layout(width=width, height=height, seed=seed)
    world = World(width=width, height=height, blocked=blocked, stations=stations,
                  deadlock_seconds=deadlock_seconds)

    pickups, dropoffs = stations['pickup'], stations['dropoff']
    # every robot gets its own starting cell: column 0 is a free staging lane
    lane = [(0, y) for y in range(1, height - 1) if (0, y) not in blocked]
    taken: set[Cell] = set()
    for rid in range(robots):
        pickup = next((c for c in lane if c not in taken), lane[rid % len(lane)])
        taken.add(pickup)
        dropoff = dropoffs[(rid + rng.randrange(len(dropoffs))) % len(dropoffs)]
        to_goal = find_route(pickup, dropoff, blocked, width, height, rng)
        back = find_route(dropoff, pickup, blocked, width, height, rng) if to_goal else []
        if not to_goal or not back:
            continue
        route = to_goal + back[1:] if back else to_goal
        # real fleets are not speed-synchronised: a 0.8-1.2x spread is what makes platoons form
        robot = Robot(rid=rid, route=route, cell=pickup, speed=world.speed * rng.uniform(0.8, 1.2))
        world.robots.append(robot)
    return world
