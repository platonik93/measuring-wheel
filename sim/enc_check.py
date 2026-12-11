"""Does encoder nonlinearity x residual spin leak explain the ZARU-only drift on long lines?"""
import numpy as np, wheel_mc as w
paths = {'line_100m': w.build_path(w.PATHS['line_100m']), 'rect_20x15': w.build_path(w.PATHS['rect_20x15']),
         'curve_ellipse': w.build_curve()}
sc = w.SCENARIOS['hard_cal']
for enc_nl in (0.5,):
    for pk, p in paths.items():
        for mount, bm in [('hub', 'zaru'), ('hub', 'online'), ('hub', 'zaru_leak'), ('fixed', None)]:
            rng = np.random.default_rng(21); r = []
            for _ in range(100):
                est, tru = w.simulate(p, sc, mount, rng, enc_nl=enc_nl, bias_mode=bm)
                m = w.line_metrics(est, tru) if pk.startswith('line') else w.loop_metrics(est, tru)
                r.append(m['cross_track_cm'] if pk.startswith('line') else m['vertex_xy_err_cm_raw'])
            print(f'enc_nl {enc_nl:4.2f} deg  {pk:13s} {mount}-{bm or "zaru":6s}  p95 {np.percentile(r, 95):6.1f} cm', flush=True)
