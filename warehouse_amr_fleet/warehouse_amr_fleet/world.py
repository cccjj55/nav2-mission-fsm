"""Kinematic warehouse traffic simulation: occupancy, priorities, and a clock.

Why kinematic: the question is "how many orders per hour does a fleet move through these aisles",
which is a traffic question. Wheel dynamics add cost without changing the answer.

Conflict model:
  * the floor is a grid; a robot **occupies the cell it is heading into**
  * occupancy is updated live inside the tick, so two robots cannot both see the same free cell and
    both take it (the earlier version used a stale snapshot and produced 100-8000 "collisions")
  * a robot may enter the next cell only if no other robot holds it
  * robots are served in id order, so a seed reproduces a trace exactly
  * a deadlock is a cycle: everyone waits, nobody moves. Recovery is a backup maneuver — the
    lowest-id stuck robot steps back one cell if that cell is free. Freeing a cell while its owner
    still sits there is a teleport, not a recovery.

Occupancy and position are the same variable here (`Robot.cell`), which is what makes the invariant
checkable in one line instead of defended in prose.
"""
from __future__ import annotations

from dataclasses import dataclass, field

Cell = tuple[int, int]


@dataclass
class Robot:
    rid: int
    route: list[Cell]
    idx: int = 0
    cell: Cell | None = None
    progress: float = 0.0          # 0..1 along the edge toward route[idx+1]
    wait_s: float = 0.0
    waited_total_s: float = 0.0
    speed: float = 1.5             # cells/s, per robot
    travelled: float = 0.0
    legs: int = 0
    orders: int = 0
    finished: bool = False

    @property
    def next_cell(self) -> Cell | None:
        return self.route[self.idx + 1] if self.idx + 1 < len(self.route) else None


@dataclass
class Metrics:
    orders: int = 0
    legs: int = 0
    wait_total_s: float = 0.0
    recoveries: int = 0
    collisions: int = 0
    max_waiting: int = 0
    steps: int = 0
    travelled: float = 0.0

    def as_dict(self) -> dict:
        return {
            'orders': self.orders,
            'legs': self.legs,
            'wait_total_s': round(self.wait_total_s, 3),
            'mean_wait_s': round(self.wait_total_s / max(1, self.orders), 3),
            'recoveries': self.recoveries,
            'collisions': self.collisions,
            'max_waiting': self.max_waiting,
            'steps': self.steps,
        }


@dataclass
class World:
    width: int
    height: int
    blocked: set[Cell]
    stations: dict[str, list[Cell]]
    speed: float = 1.5             # cells per second
    deadlock_seconds: float = 5.0
    cyclic: bool = True
    robots: list[Robot] = field(default_factory=list)

    def occupied(self) -> dict[Cell, int]:
        return {r.cell: r.rid for r in self.robots if not r.finished and r.cell is not None}


def step(world: World, dt: float, metrics: Metrics) -> None:
    metrics.steps += 1
    occupied = world.occupied()

    # every robot is served in id order; occupancy is live, not a snapshot
    for r in world.robots:
        if r.finished or r.cell is None:
            continue

        nxt = r.next_cell
        if nxt is None:
            r.finished = True
            occupied.pop(r.cell, None)
            continue

        holder = occupied.get(nxt)
        if holder is not None and holder != r.rid:
            # head-on swap: the other robot wants exactly the cell I am standing on. Waiting cannot
            # resolve it, so the higher id yields immediately instead of after the deadlock timer.
            other = world.robots[holder]
            if other.next_cell == r.cell and other.rid < r.rid:
                back_idx = max(0, r.idx - 1)
                back_cell = r.route[back_idx]
                if back_cell != r.cell and back_cell not in occupied:
                    occupied.pop(r.cell, None)
                    r.idx = back_idx
                    r.cell = back_cell
                    r.progress = 0.0
                    occupied[back_cell] = r.rid
                    metrics.recoveries += 1
                    continue
            r.wait_s += dt
            r.waited_total_s += dt
            metrics.wait_total_s += dt
            continue

        # take the next cell: occupancy moves with the robot, never independently of it
        occupied.pop(r.cell, None)
        r.cell = nxt
        occupied[nxt] = r.rid

        r.progress += r.speed * dt
        r.travelled += r.speed * dt
        while r.progress >= 1.0:
            r.progress -= 1.0
            r.idx += 1
            r.legs += 1
            metrics.legs += 1
            if r.idx + 1 >= len(r.route):
                r.orders += 1
                metrics.orders += 1
                if world.cyclic:
                    start = r.route[0]
                    if start != r.cell and start in occupied:
                        # the loop start is busy: stay put and wait for it instead of teleporting in
                        r.idx = len(r.route) - 1
                        r.progress = 0.0
                        r.wait_s += dt
                        metrics.wait_total_s += dt
                        break
                    r.idx = 0               # route is a closed loop: last cell == route[0]
                    occupied.pop(r.cell, None)
                    r.cell = start
                    r.progress = 0.0
                    occupied[start] = r.rid
                else:
                    r.finished = True
                    occupied.pop(r.cell, None)
                break
        r.wait_s = 0.0

    active = [r for r in world.robots if not r.finished]
    waiting = [r for r in active if r.wait_s > 0.0]
    metrics.max_waiting = max(metrics.max_waiting, len(waiting))

    # invariant: one robot per cell, checked every tick rather than argued about
    seen: dict[Cell, int] = {}
    for r in active:
        if r.cell is None:
            continue
        if r.cell in seen:
            metrics.collisions += 1
        seen[r.cell] = r.rid

    if active and len(waiting) == len(active):
        stuck = [r for r in waiting if r.wait_s >= world.deadlock_seconds]
        if len(stuck) == len(active):
            victim = min(stuck, key=lambda r: r.rid)
            back_idx = max(0, victim.idx - 1)
            back_cell = victim.route[back_idx]
            if back_cell == victim.cell or back_cell not in occupied:
                if victim.cell is not None:
                    occupied.pop(victim.cell, None)
                victim.idx = back_idx
                victim.cell = back_cell
                victim.progress = 0.0
                occupied[back_cell] = victim.rid
            metrics.recoveries += 1
            for r in active:
                r.wait_s = 0.0


def run(world: World, max_seconds: float, dt: float = 0.05) -> Metrics:
    metrics = Metrics()
    for _ in range(int(max_seconds / dt)):
        step(world, dt, metrics)
        if all(r.finished for r in world.robots):
            break
    metrics.travelled = sum(r.travelled for r in world.robots)
    return metrics
