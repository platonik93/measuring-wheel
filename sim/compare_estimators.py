#!/usr/bin/env python3
"""Round 2: hub bias estimators vs fixed mount, incl. a continuous curved path (no stops),
plus attribution tests for the corner error (spin leak vs handle sway)."""
import json
import sys
import numpy as np
import wheel_mc as w

RUNS = int(sys.argv[1]) if len(sys.argv) > 1 else 150
paths = {'line_100m': w.build_path(w.PATHS['line_100m']),
         'rect_20x15': w.build_path(w.PATHS['rect_20x15']),
         'curve_ellipse': w.build_curve()}
variants = [('hub', 'zaru'), ('hub', 'online'), ('hub', 'online_leak'), ('fixed', None)]
METRICS = {'line_100m': ['dist_err_pct', 'cross_track_cm', 'elev_err_cm'],
           'rect_20x15': ['perim_err_pct_raw', 'area_err_pct_raw', 'misclosure_pct_of_perim', 'vertex_xy_err_cm_raw',
                          'area_err_pct_closed', 'vertex_elev_err_cm_closed'],
           'curve_ellipse': ['perim_err_pct_raw', 'area_err_pct_raw', 'misclosure_pct_of_perim', 'vertex_xy_err_cm_raw',
                             'area_err_pct_closed', 'vertex_elev_err_cm_closed']}


def run(sc, mount, bm, pk, seed, n=RUNS, sway=True):
    orig = w.smooth_time
    if not sway:
        w.smooth_time = lambda n_, s, t, r: orig(n_, s, t, r) * 0
    rng = np.random.default_rng(seed)
    rows = []
    for _ in range(n):
        est, tru = w.simulate(paths[pk], sc, mount, rng, bias_mode=bm)
        rows.append(w.line_metrics(est, tru) if pk.startswith('line') else w.loop_metrics(est, tru))
    w.smooth_time = orig
    return w.summarize(rows)


out = {}
for sk in ['hard_cal', 'grass_cal']:
    for pk in paths:
        for mount, bm in variants:
            key = f'{sk}|{mount}-{bm or "zaru"}|{pk}'
            out[key] = run(w.SCENARIOS[sk], mount, bm, pk, seed=11)
            print(key, ' '.join(f'{m}={out[key][m]["p95_abs"]:.3f}' for m in METRICS[pk]), flush=True)

# attribution on the rectangle: remove spin leak (perfect axle-misalignment calibration) and/or handle sway
print('\n--- attribution, hard_cal rect_20x15, p95 vertex_xy_err_cm_raw / misclosure % ---')
for leak in (True, False):
    for sway in (True, False):
        sc = dict(w.SCENARIOS['hard_cal'])
        if not leak:
            sc['mis_res'] = 0.0
        for mount, bm in [('hub', 'zaru'), ('hub', 'online'), ('hub', 'online_leak'), ('fixed', None)]:
            r = run(sc, mount, bm, 'rect_20x15', seed=5, n=max(50, RUNS // 2), sway=sway)
            key = f'attr|leak={leak}|sway={sway}|{mount}-{bm or "zaru"}'
            out[key] = r
            print(key, f'{r["vertex_xy_err_cm_raw"]["p95_abs"]:.1f} cm  {r["misclosure_pct_of_perim"]["p95_abs"]:.3f} %',
                  flush=True)
json.dump(out, open('results_round2.json', 'w'), indent=1)
