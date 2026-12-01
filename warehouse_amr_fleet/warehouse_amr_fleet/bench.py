"""Parallel sweep over scenarios: the same question, N seeds at once.

Two modes, because "parallel simulation" is not automatically faster:
  serial     one process, scenarios back to back
  processes  ProcessPoolExecutor over scenarios, chunked

The output includes the checksum of every result, so a parallel run that silently drops or reorders
work is caught rather than averaged away.
"""
from __future__ import annotations

import argparse
import csv
import hashlib
import json
import os
import statistics
import sys
import time
from concurrent.futures import ProcessPoolExecutor

from .runner import run_scenario

FIELDS = ['robots', 'seed', 'seconds', 'orders', 'legs', 'robots_finished', 'mean_wait_s',
          'wait_total_s', 'recoveries', 'collisions', 'max_waiting', 'throughput_per_hour']


def _one(args):
    robots, seed, seconds = args
    return run_scenario(robots=robots, seed=seed, seconds=seconds)


def sweep(robot_counts: list[int], seeds: int, seconds: float, mode: str, workers: int) -> tuple[list[dict], float]:
    jobs = [(r, s, seconds) for r in robot_counts for s in range(seeds)]
    t0 = time.perf_counter()
    if mode == 'serial':
        rows = [_one(j) for j in jobs]
    else:
        with ProcessPoolExecutor(max_workers=workers) as pool:
            rows = list(pool.map(_one, jobs, chunksize=max(1, len(jobs) // (workers * 4))))
    return rows, time.perf_counter() - t0


def checksum(rows: list[dict]) -> str:
    ordered = sorted(rows, key=lambda r: (r['robots'], r['seed']))
    blob = json.dumps([[r['robots'], r['seed'], r['orders'], r['recoveries']] for r in ordered])
    return hashlib.sha256(blob.encode()).hexdigest()[:16]


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument('--robots', default='4,8,12,16')
    ap.add_argument('--seeds', type=int, default=6)
    ap.add_argument('--seconds', type=float, default=300.0)
    ap.add_argument('--workers', type=int, default=os.cpu_count() or 1)
    ap.add_argument('--out', default='')
    ap.add_argument('--quick', action='store_true')
    args = ap.parse_args()

    robot_counts = [int(x) for x in args.robots.split(',')]
    if args.quick:
        robot_counts, args.seeds, args.seconds = [4, 8], 2, 60.0

    print(f'# {len(robot_counts)} fleet sizes x {args.seeds} seeds x {args.seconds:.0f} s sim, '
          f'{args.workers} workers')

    rows_serial, t_serial = sweep(robot_counts, args.seeds, args.seconds, 'serial', 1)
    rows_par, t_par = sweep(robot_counts, args.seeds, args.seconds, 'processes', args.workers)

    cs_serial, cs_par = checksum(rows_serial), checksum(rows_par)
    print(f'serial   {t_serial:7.2f} s   checksum {cs_serial}')
    print(f'process  {t_par:7.2f} s   checksum {cs_par}   speedup {t_serial / t_par:5.2f}x')
    if cs_serial != cs_par:
        print('FAIL: parallel run produced different results', file=sys.stderr)
        return 1

    print('\n| robots | orders/run (mean) | throughput/h | mean wait (s) | recoveries | collisions |')
    print('| --- | --- | --- | --- | --- | --- |')
    for r in robot_counts:
        sub = [x for x in rows_par if x['robots'] == r]
        orders = statistics.mean(x['orders'] for x in sub)
        thr = statistics.mean(x['throughput_per_hour'] for x in sub)
        wait = statistics.mean(x['mean_wait_s'] for x in sub)
        dl = sum(x['recoveries'] for x in sub)
        col = sum(x['collisions'] for x in sub)
        print(f'| {r} | {orders:.1f} | {thr:.1f} | {wait:.2f} | {dl} | {col} |')

    if args.out:
        os.makedirs(os.path.dirname(args.out) or '.', exist_ok=True)
        with open(args.out, 'w', newline='') as fh:
            w = csv.DictWriter(fh, fieldnames=FIELDS, extrasaction='ignore')
            w.writeheader()
            w.writerows(sorted(rows_par, key=lambda r: (r['robots'], r['seed'])))
        print(f'\nwrote {args.out}')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
