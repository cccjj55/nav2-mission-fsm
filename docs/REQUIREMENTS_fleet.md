# Fleet capacity study requirements

This study evaluates fleet size under a fixed warehouse layout. All operating assumptions below are synthetic. The [recorded results](PROJECT_BRIEF_fleet.md) come from a kinematic simulation. No customer, production facility or physical fleet supplied these data.

## Planning assumptions

A hypothetical electronics warehouse ships 8,000 cases per day using six automated guided vehicles. The 2027 planning target is a 40% increase to 11,200 cases per day. Only fleet size and dispatch rules may change. No new aisles or widening are allowed.

| Parameter | Planning assumption |
| --- | --- |
| Shifts | Two 8-hour shifts per day |
| Transport cycle | Pickup station, rack and drop-off station |
| Floor | One 32 × 20 grid with shelves two cells deep |
| Aisles | 2.4 m clear width, single-file travel |
| Stations | Six pickup positions and six drop-off positions |
| Vehicle speed | 1.2–1.8 m/s |
| Illustrative order arrivals | 40–120 orders/h |
| Simulation window | 300 s per case in the capacity sweep |

The simulator counts continuous route completions as orders. It does not model arrivals, order size, shift utilization or a physical distance per cell. Cases per day and completed routes per simulated hour therefore need separate baselines.

## Evaluation criteria

| ID | Requirement | Acceptance check | Recorded evidence |
| --- | --- | --- | --- |
| P1 | Quantify capacity at a fixed layout. | Run five fleet sizes with six seeds each. Report orders/h and mean wait per completed order. | 2 to 16 robots raised capacity from 96 to 730 orders/h and mean wait from 4.60 to 8.42 s. |
| P2 | Locate traffic conflicts. | Count shared cells on every tick and record recovery events. Require zero of both in the reference sweep. | All 30 cases satisfied these checks. |
| P3 | Detect inconsistent parallel results. | Compare the serial and process-pool checksums and fail on disagreement. | Both 300 s runs produced `c4e131db1632c95e` across all 30 cases. |
| P4 | Measure the effect of task duration. | Compare identical 30-case batches at 300 and 900 simulated seconds with 12 workers. | Historical wall-clock speedups were 3.08× and 10.56×, respectively. |

### Capacity target

The published sweep covers 2, 4, 8, 12 and 16 robots. Twelve robots achieved 536 simulated orders/h, about 5.6 times the two-robot rate. **The six-robot baseline is absent from this sweep.** The 40% target remains unverified. The study also lacks a calibrated mapping from simulated orders to shipped cases.

An additional sweep can compare candidate fleet sizes with six robots under the same model. Use a separate output file to preserve the reference data.

```bash
cd warehouse_amr_fleet
PYTHONPATH=. python -m warehouse_amr_fleet.bench \
    --robots 6,7,8,9,10,11,12,16 --seeds 6 --seconds 300 --workers 12 \
    --out results/fleet_baseline.csv
```

For this model, compare each candidate's mean hourly rate with 1.4 times the six-robot mean and report the corresponding waiting time. A production decision also needs real arrival and service data.

## Design decisions and verification

| Decision | Evidence | Verification |
| --- | --- | --- |
| One-way aisles and station banks | An early eight-robot case recorded 54 stalls in 300 s. Directed aisles eliminate head-on exchanges in the current layout. | Review the [layout generator](../warehouse_amr_fleet/warehouse_amr_fleet/scenarios.py) and the recovery column. |
| Live occupancy | Earlier versions recorded 23–8,000 shared-cell events when reservations and positions diverged. | [World updates](../warehouse_amr_fleet/warehouse_amr_fleet/world.py) derive occupancy from `Robot.cell`. [Tests](../warehouse_amr_fleet/tests/test_fleet.py) include `test_no_cell_is_shared`. |
| Reproducible batches | Fixed seeds control vehicle speeds, destination choices and route tie-breaking. | The [benchmark](../warehouse_amr_fleet/warehouse_amr_fleet/bench.py) hashes sorted fleet size, seed, orders and recoveries. Compare other fields separately. |
| Task duration sweep | Historical serial and parallel wall times were 1.49 and 0.48 s at 300 s, then 10.84 and 1.03 s at 900 s. | Repeat both [benchmark commands](PROJECT_BRIEF_fleet.md#reproduce-the-sweep) on the same host and record its CPU and process count. |

The Python grid model makes assumptions and seeds directly inspectable without a commercial simulation project. It provides a baseline for later comparisons with FlexSim or AnyLogic models, multi-agent pathfinding, learned dispatch and rigid-body simulation. Those alternatives were not benchmarked here.

## Deliverables

- [Fleet kernel](../warehouse_amr_fleet/warehouse_amr_fleet/world.py) with eight invariant tests and a [CI smoke test](../.github/workflows/fleet-ci.yml).
- [Capacity and timing tables](PROJECT_BRIEF_fleet.md) with fleet sizes, seed counts, durations, event counts and worker counts.
- Locally generated `results/fleet.csv` and `results/fleet_900.csv` with one row per scenario. Retain machine and runtime details alongside new measurements.

## Limits and extensions

The study uses one shelf layout and deterministic ID priority. It excludes wheel slip, acceleration, battery degradation, charging and human intervention. A wider study would vary aisle width, station count and fleet size, then compare FCFS, auction and CBS policies on the same workloads. Vehicle speed and turning-radius measurements would support calibration. A learned dispatcher would also require training costs and gains relative to FCFS.
