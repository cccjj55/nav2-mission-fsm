# Warehouse fleet capacity and parallel simulation

A Python traffic simulator measures completed routes and queueing on a fixed warehouse grid. Across six seeds per fleet size, increasing the fleet from 2 to 16 robots raised throughput from **96 to 730 completed routes per simulated hour**. Mean waiting time per completed route rose from 4.6 to 8.4 seconds.

[Reproduce the sweep](#reproduce-the-sweep) · [Operating assumptions](REQUIREMENTS_fleet.md) · [Simulation code](../warehouse_amr_fleet/warehouse_amr_fleet/world.py) · [Invariant tests](../warehouse_amr_fleet/tests/test_fleet.py)

## Scope

The motivating scenario is full-case picking in an electronics or e-commerce warehouse. Illustrative parameters include 2–3 m aisles, six pickup and six drop-off positions, vehicle speeds of 1.2–1.8 m/s and 40–120 incoming orders per hour. These values describe a hypothetical facility.

The simulator runs closed routes continuously. One completed loop counts as one order. The throughput figures measure traffic capacity under continuous demand. The model has no arrival queue or calibrated conversion from cells to meters.

| Reference approach | Design choice in this study |
| --- | --- |
| Warehouse modeling in FlexSim or AnyLogic | Publish the grid, rules and seeded inputs in Python so the sweep can run independently. |
| Multi-agent pathfinding, including conflict-based search (CBS) | Use one-way routes and local queues to study throughput and wait time. The experiment does not optimize joint paths. |
| Reinforcement learning for dispatch | Establish a deterministic scheduling baseline before introducing training cost or learned policies. |

## Fleet throughput

Each of the 30 scenarios runs for 300 simulated seconds. The [runner](../warehouse_amr_fleet/warehouse_amr_fleet/runner.py) divides route completions by simulated hours and total robot waiting time by completions. The table averages these quantities over seeds 0–5. The last two columns sum events across seeds.

| Robots | Mean orders per run | Orders/h | Mean wait per order | Recoveries | Shared cells |
| ---: | ---: | ---: | ---: | ---: | ---: |
| 2 | 8.0 | 96 | 4.60 s | 0 | 0 |
| 4 | 13.8 | 166 | 7.70 s | 0 | 0 |
| 8 | 29.3 | 352 | 7.46 s | 0 | 0 |
| 12 | 44.7 | 536 | 8.06 s | 0 | 0 |
| 16 | 60.8 | 730 | 8.42 s | 0 | 0 |

An eightfold fleet increase produced a 7.6-fold throughput increase. Throughput continued to rise through 16 robots. The sweep does not locate a saturation point or isolate the cause of the extra waiting.

## Traffic model

- **Layout.** The [scenario generator](../warehouse_amr_fleet/warehouse_amr_fleet/scenarios.py) places shelf blocks on a 32 × 20 grid. Traffic moves right on even rows, down the right edge, left on odd rows and up the left edge. This prevents opposing traffic on the same aisle.
- **Routes.** Robots start in distinct cells along the left staging lane. Breadth-first search constructs outbound and return routes. The seed controls drop-off choices, route tie-breaking and speed multipliers of 0.8–1.2 applied to 1.5 cells/s. Different speeds allow queues to form.
- **Occupancy.** Robots advance in ID order every 50 ms. Each robot reserves the cell it enters. The occupancy map follows `Robot.cell` and updates on each move. A check at the end of every tick counts shared cells.
- **Recovery.** If every active robot waits for at least 5 s, the lowest-ID robot attempts to back up one cell if available. Zero recovery events in this sweep do not guarantee that all possible layouts are deadlock-free.

## Parallel evaluation

The [benchmark](../warehouse_amr_fleet/warehouse_amr_fleet/bench.py) runs the same 30 cases serially and with a process pool. These historical wall times include process pool startup and teardown. The recorded speedups use unrounded timings.

| Simulated time per case | Serial | 12 workers | Speedup | Checksums |
| ---: | ---: | ---: | ---: | --- |
| 300 s | 1.49 s | 0.48 s | 3.08× | Match |
| 900 s | 10.84 s | 1.03 s | 10.56× | Match |

Longer jobs spread process startup and serialization costs over more simulated steps. The timings do not isolate each cost or predict performance on other machines.

For each result, the checksum includes fleet size, seed, orders and recoveries. The benchmark sorts rows by fleet size and seed before hashing, so completion order has no effect. A mismatch exits with status 1. Waiting times, shared-cell counts and full trajectories require separate checks.

## Earlier failure cases

| Prototype | Observation | Corrective change |
| --- | --- | --- |
| Single-cell station | Eight robots completed zero orders and triggered 54 stalls in 300 s. | Expand station banks to six cells. |
| Bidirectional grid | Separate reservations and positions produced 23–8,000 shared-cell events. | Derive occupancy from the robot's current cell and update it during each move. |
| Loop reentry | Sixteen robots produced 56 shared-cell events when returning to the start. | Check occupancy before reentry and wait if the start cell is busy. |

## Reproduce the sweep

Run from the repository root in Bash with Python and pytest installed.

```bash
cd warehouse_amr_fleet
PYTHONPATH=. python -m pytest tests -q
PYTHONPATH=. python -m warehouse_amr_fleet.bench \
    --robots 2,4,8,12,16 --seeds 6 --seconds 300 --workers 12 --out results/fleet.csv
PYTHONPATH=. python -m warehouse_amr_fleet.bench \
    --robots 2,4,8,12,16 --seeds 6 --seconds 900 --workers 12 --out results/fleet_900.csv
```

The [fleet workflow](../.github/workflows/fleet-ci.yml) runs eight tests and a smaller two-worker sweep on pushes and pull requests. CSV files are local outputs. Worker count affects wall time and should leave the selected counters unchanged.

## Limits and follow-up

This kinematic model omits slip, acceleration limits, charging and human interventions. It covers one layout and one ID-priority traffic rule. The measurements cannot support a hardware throughput estimate. Follow-up experiments include varying aisle widths and station counts, comparing FCFS, auctions and CBS, calibrating speed and turning radius on a vehicle, and reporting training costs for learned dispatchers.
