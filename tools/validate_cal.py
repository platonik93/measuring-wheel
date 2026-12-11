#!/usr/bin/env python3
"""
End-to-end check of the calibration pipeline against wheel_mc.py's physics and sensor model.

For each trial: draw a random "true" device (gyro/accel scale and bias, IMU tilt and mounting phase,
radial offset, encoder harmonics, puck imbalance, wheel radius), simulate the four calibration
procedures, write them as real .BIN logs in the firmware format, decode them, run wheel_cal, and
compare what was recovered with the truth. Finally, feed the residual errors back into wheel_mc
(R0 = 0.10 m) to see what field accuracy that calibration quality buys.

  python3 validate_cal.py --trials 12 --runs 100
"""
import argparse
import json
import os
import sys
import tempfile
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, '..', 'sim'))
import wheel_mc as w                     # noqa: E402
import wheel_cal as wc                   # noqa: E402
from wheel_log import write_bin, decode  # noqa: E402

ODR = 833.0
DEG = np.pi / 180
G = 9.80665
R_WHEEL = 0.10


# ------------------------------------------------------------------ motion script -> truth at IMU times
class Script:
    """Piecewise motion on a fine time grid: yaw psi, bogie pitch th, roll rho, wheel angle phi, position p."""
    def __init__(self, fs=4000.0):
        self.fs = fs
        self.psi, self.th, self.rho, self.phi, self.p = [0.0], [0.0], [0.0], [np.random.uniform(0, 6.28)], [np.zeros(3)]

    def _hold(self, n):
        for a in (self.psi, self.th, self.rho, self.phi, self.p):
            a.extend([a[-1]] * n)

    def rest(self, T):
        self._hold(int(T * self.fs))

    def set_attitude(self, th=None, rho=None):
        if th is not None:
            self.th[-1] = th
        if rho is not None:
            self.rho[-1] = rho

    def pivot(self, dpsi, T, slope=None):
        n = int(T * self.fs)
        s = 0.5 * (1 - np.cos(np.pi * np.arange(1, n + 1) / n))
        p0 = self.psi[-1]
        for k in range(n):
            ps = p0 + dpsi * s[k]
            self.psi.append(ps)
            if slope is not None:          # ground slope (mag, direction): pitch/roll follow heading
                mag, dirn = slope
                self.th.append(mag * np.cos(ps - dirn)); self.rho.append(-mag * np.sin(ps - dirn))
            else:
                self.th.append(self.th[-1]); self.rho.append(self.rho[-1])
            self.phi.append(self.phi[-1]); self.p.append(self.p[-1])

    def spin(self, w0, T, tau, imb, rng):
        """Lifted wheel: spun up by hand in 0.3 s, then coasts; imbalance torque at 1x."""
        n, dt = int(T * self.fs), 1 / self.fs
        ph, om = self.phi[-1], 0.0
        pimb = rng.uniform(0, 2 * np.pi)
        for k in range(n):
            tt = k * dt
            acc = (w0 / 0.3 if tt < 0.3 else -om / tau - 0.4 * np.sign(om)) - imb * np.sin(ph + pimb)
            om += acc * dt
            if tt > 0.3 and abs(om) < 0.5:
                om = 0.0
            ph += om * dt
            self.phi.append(ph)
        for a in (self.psi, self.th, self.rho, self.p):
            a.extend([a[-1]] * n)

    def roll(self, dist, v, r_eff_fn, rng, gait=0.12):
        """Roll forward `dist` m along the current heading."""
        T = dist / v + 0.8
        n = int(T * self.fs)
        tt = np.arange(1, n + 1) / self.fs
        wdw = np.clip(np.minimum(tt / 0.4, (T - tt) / 0.4), 0, 1)
        vv = v * wdw * (1 + gait * np.sin(2 * np.pi * 1.8 * tt))
        vv *= dist / (vv.sum() / self.fs)
        s = np.cumsum(vv) / self.fs
        u = np.array([np.cos(self.psi[-1]), np.sin(self.psi[-1]), np.tan(self.th[-1])])
        p0, ph0 = self.p[-1].copy(), self.phi[-1]
        phi = ph0 + np.cumsum(vv / r_eff_fn(s)) / self.fs
        for k in range(n):
            self.p.append(p0 + s[k] * u); self.phi.append(phi[k])
        for a in (self.psi, self.th, self.rho):
            a.extend([a[-1]] * n)

    def nudge(self, dphi, T=1.0):
        n = int(T * self.fs)
        s = 0.5 * (1 - np.cos(np.pi * np.arange(1, n + 1) / n))
        p0, ph0 = self.p[-1].copy(), self.phi[-1]
        u = np.array([np.cos(self.psi[-1]), np.sin(self.psi[-1]), 0])
        for k in range(n):
            self.phi.append(ph0 + dphi * s[k]); self.p.append(p0 + R_WHEEL * dphi * s[k] * u)
        for a in (self.psi, self.th, self.rho):
            a.extend([a[-1]] * n)

    def arrays(self):
        t = np.arange(len(self.phi)) / self.fs
        return t, np.array(self.psi), np.array(self.th), np.array(self.rho), np.array(self.phi), np.array(self.p)


# ------------------------------------------------------------------ a random "true" device
def draw_device(mode, rng):
    mis = rng.uniform(0.5, 1.0) * DEG
    ang = rng.uniform(0, 2 * np.pi)
    if mode == 'hub':
        ph = rng.uniform(-np.pi, np.pi)                     # puck can be keyed at any angle
        R_m = w.small_rot(mis * np.cos(ang), ph, mis * np.sin(ang))
    else:
        ph = rng.normal(0, 1.0) * DEG
        R_m = w.small_rot(rng.normal(0, 1.0) * DEG, ph, rng.normal(0, 1.0) * DEG)
    dm, da = rng.uniform(1e-3, 3e-3), rng.uniform(0, 2 * np.pi)
    harm = [(rng.uniform(0.2, 0.5) * DEG, rng.uniform(0, 6.3)), (rng.uniform(0.05, 0.2) * DEG, rng.uniform(0, 6.3)),
            (0.03 * DEG, rng.uniform(0, 6.3))]
    return dict(mode=mode, R_m=R_m, ph=ph, d=np.array([dm * np.cos(da), 0, dm * np.sin(da)]) if mode == 'hub' else np.zeros(3),
                s_g=rng.normal(0, 0.007, 3), b_g=rng.normal(0, 0.5 * DEG, 3), s_a=rng.normal(0, 0.005, 3),
                b_a=rng.normal(0, 10e-3 * G, 3), harm=harm, imb=2.0 if mode == 'hub' else 0.4,
                mu=rng.normal(0, 0.003), clk=rng.normal(0, 200e-6), imu_clk=rng.normal(0, 3000e-6))


def enc_error(dev, phi):
    return sum(A * np.sin((k + 1) * phi + p) for k, (A, p) in enumerate(dev['harm']))


def sense(script, dev, rng, path):
    """Truth -> IMU/encoder streams (wheel_mc sensor model) -> .BIN file."""
    t, psi, th, rho, phi, p = script.arrays()
    fs = script.fs
    R_WV = w.rot_z(psi) @ w.rot_y(-th) @ w.rot_x(rho)
    # IMU samples on the IMU's own clock
    t_imu = np.arange(0.5, t[-1] - 0.5, 1 / (ODR * (1 + dev['imu_clk'])))
    idx = np.clip(np.round(t_imu * fs).astype(int), 1, len(t) - 2)
    dt = 1 / fs
    # angular velocity of the bogie (body frame) and wheel rate, by central differences on the fine grid
    W = np.einsum('nji,njk->nik', R_WV[idx], (R_WV[idx + 1] - R_WV[idx - 1]) / (2 * dt))
    w_V = 0.5 * np.stack([W[:, 2, 1] - W[:, 1, 2], W[:, 0, 2] - W[:, 2, 0], W[:, 1, 0] - W[:, 0, 1]], 1)
    phid = (phi[idx + 1] - phi[idx - 1]) / (2 * dt)
    phidd = (phi[idx + 1] - 2 * phi[idx] + phi[idx - 1]) / dt ** 2
    a_c = (p[idx + 1] - 2 * p[idx] + p[idx - 1]) / dt ** 2
    a_c = w.movavg(a_c, 3)
    gvec = np.array([0, 0, G])
    if dev['mode'] == 'hub':
        Ry = w.rot_y(phi[idx])
        R_WB = R_WV[idx] @ Ry
        w_B = w.mtv(Ry, w_V)
        w_B[:, 1] += phid
        al_B = np.zeros_like(w_B); al_B[:, 1] = phidd
        d = dev['d']
        rot = np.cross(al_B, d) + np.cross(w_B, np.cross(w_B, d))
        f_B = w.mtv(R_WB, a_c + w.mv(R_WB, rot) + gvec)
        w_I, f_I = w_B @ dev['R_m'], f_B @ dev['R_m']
    else:
        w_I = w_V @ dev['R_m']
        f_I = w.mtv(R_WV[idx], a_c + gvec) @ dev['R_m']
    n = len(t_imu)
    gyro = w_I * (1 + dev['s_g']) + dev['b_g'] + rng.normal(0, w.GYRO_ND * np.sqrt(ODR / 2), (n, 3))
    acc = f_I * (1 + dev['s_a']) + dev['b_a'] + rng.normal(0, w.ACC_ND * np.sqrt(ODR / 2), (n, 3))
    # ESP clock (microseconds) for IMU samples and the IMU's own 25 us tick counter
    t_imu_us = (t_imu * (1 + dev['clk'])) * 1e6
    imu_ts = (t_imu * 1e6 / 25.0).astype(np.int64)
    # encoder at 1 kHz on the ESP clock with jitter, angle = truth + harmonic error
    te = np.arange(0.5, t[-1] - 0.5, 1e-3)
    te = te + rng.normal(0, 20e-6, len(te))
    ph_e = np.interp(te, t, phi)
    if dev['mode'] == 'hub':
        enc_meas = ph_e + enc_error(dev, ph_e)
    else:                                    # chip sees the magnet turn the other way; error follows the chip angle
        enc_meas = -ph_e + enc_error(dev, -ph_e)
    write_bin(path, 0 if dev['mode'] == 'hub' else 1, t_imu_us, gyro, acc, imu_ts,
              te * (1 + dev['clk']) * 1e6, enc_meas)


# ------------------------------------------------------------------ the four procedures
def proc_free_spin(dev, rng):
    s = Script()
    s.set_attitude(th=rng.normal(0, 1.5) * DEG, rho=rng.normal(0, 1.0) * DEG)    # bench not level
    s.rest(2.5)
    s.spin(28.0, 10.0, 6.0, dev['imb'], rng)
    s.rest(2.5)
    s.spin(-28.0, 10.0, 6.0, dev['imb'], rng)
    s.rest(2.5)
    return s


def proc_pivots(dev, rng):
    s = Script()
    slope = (0.5 * DEG, rng.uniform(0, 2 * np.pi))
    s.set_attitude(th=slope[0] * np.cos(-slope[1]), rho=-slope[0] * np.sin(-slope[1]))
    s.rest(2.0)
    for k in range(4):
        s.pivot(2 * np.pi * (1 if k % 2 == 0 else -1), 4.0, slope)
        s.rest(1.5)
        if dev['mode'] == 'hub':
            s.nudge(np.pi / 2)
            s.rest(1.5)
    return s


def proc_two_face(dev, rng):
    s = Script()
    slope = (1.5 * DEG, rng.uniform(0, 2 * np.pi))
    s.set_attitude(th=slope[0] * np.cos(-slope[1]), rho=-slope[0] * np.sin(-slope[1]))
    s.rest(3.5)
    s.pivot(np.pi, 2.5, slope); s.rest(3.5)
    s.pivot(-np.pi, 2.5, slope); s.rest(3.5)
    return s


def proc_radius(dev, rng, slip=0.0005):
    s = Script()
    r_true = R_WHEEL * (1 + dev['mu'])
    grid = np.arange(0, 40, 0.01)
    eps = w.ou_dist(grid, slip, 1.0, rng)
    s.set_attitude(th=0.01)
    s.rest(2.0)
    for _ in range(3):
        off = s.p[-1][0]
        s.roll(10.0, 1.1, lambda x, off=off: r_true * (1 + np.interp(x + off, grid, eps)), rng)
        s.rest(2.0)
    return s


# ------------------------------------------------------------------ one trial
def trial(mode, rng, tmp):
    dev = draw_device(mode, rng)
    res = {}
    paths = {k: os.path.join(tmp, f'{mode}_{k}.bin') for k in ('spin', 'piv', 'two', 'rad')}
    sense(proc_free_spin(dev, rng), dev, rng, paths['spin'])
    sense(proc_pivots(dev, rng), dev, rng, paths['piv'])
    sense(proc_two_face(dev, rng), dev, rng, paths['two'])
    sense(proc_radius(dev, rng), dev, rng, paths['rad'])
    d1 = decode(paths['spin'])
    res['diag'] = d1['diag']
    cal = wc.free_spin(d1)
    coarse = cal.get('phase', 0.0)
    cal.update(wc.pivots(decode(paths['piv'])))
    tf = wc.two_face(decode(paths['two']), cal)
    cal.update({k: v for k, v in tf.items() if k in ('phase', 'pitch_offset', 'roll_offset')})
    rad = wc.radius(decode(paths['rad']), cal)
    cal['radius_m'] = rad['radius_m']

    # ---- compare with truth
    grid = np.linspace(0, 2 * np.pi, 721)
    true_err = enc_error(dev, grid)
    if mode == 'frame':
        true_err = -enc_error(dev, -grid)                 # decoder negates frame-mode angles
    res['enc_harm_resid_deg'] = float(np.degrees(np.abs(true_err - wc.harm_eval(cal['enc_harm'], grid)).max()))
    res['enc_harm_true_deg'] = float(np.degrees(np.abs(true_err).max()))
    res['radius_err_pct'] = 100 * (cal['radius_m'] / (R_WHEEL * (1 + dev['mu'])) - 1)
    sg = cal['gyro_scale']
    if mode == 'hub':
        u = (1 + dev['s_g']) * (dev['R_m'].T @ np.array([0, 1, 0]))
        res['scale_y_err_pct'] = 100 * (cal['gyro_scale_y'] - (abs(u[1]) - 1))
        res['leak_err_deg'] = float(np.degrees(np.hypot(cal['leak'][0] - u[0], cal['leak'][1] - u[2])))
        res['scale_x_err_pct'] = 100 * (sg.get('x', np.nan) - dev['s_g'][0])
        res['scale_z_err_pct'] = 100 * (sg.get('z', np.nan) - dev['s_g'][2])
        res['phase_coarse_err_deg'] = float(np.degrees(np.angle(np.exp(1j * (coarse - dev['ph'])))))
        res['phase_err_deg'] = float(np.degrees(np.angle(np.exp(1j * (cal['phase'] - dev['ph'])))))
        dI = dev['R_m'].T @ dev['d']
        res['radial_offset_err_mm'] = float(1e3 * np.hypot(cal['radial_offset_m'][0] - dI[0], cal['radial_offset_m'][1] - dI[2]))
        res['acc_bias_err_mg'] = float(1e3 / G * np.hypot(cal['acc_bias_xz'][0] - dev['b_a'][0], cal['acc_bias_xz'][1] - dev['b_a'][2]))
    else:
        res['scale_z_err_pct'] = 100 * (sg.get('z', np.nan) - dev['s_g'][2])
        f0 = (dev['R_m'].T @ np.array([0, 0, G])) * (1 + dev['s_a']) + dev['b_a']
        res['pitch_zero_err_deg'] = float(np.degrees(cal['pitch_offset'] - np.arctan2(f0[0], np.hypot(f0[1], f0[2]))))
        res['roll_zero_err_deg'] = float(np.degrees(cal['roll_offset'] - np.arctan2(f0[1], f0[2])))
    return res


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--trials', type=int, default=12)
    ap.add_argument('--runs', type=int, default=100)
    ap.add_argument('--seed', type=int, default=3)
    a = ap.parse_args()
    rng = np.random.default_rng(a.seed)
    out = {}
    with tempfile.TemporaryDirectory() as tmp:
        for mode in ('hub', 'frame'):
            rows = [trial(mode, rng, tmp) for _ in range(a.trials)]
            keys = [k for k in rows[0] if k != 'diag']
            summ = {k: {'rms': float(np.sqrt(np.nanmean([r[k] ** 2 for r in rows]))),
                        'max_abs': float(np.nanmax([abs(r[k]) for r in rows]))} for k in keys}
            summ['decoder'] = {k: rows[0]['diag'][k] for k in rows[0]['diag']}
            out[mode] = summ
            print(f'\n== {mode} mode, {a.trials} random devices ==')
            for k in keys:
                print(f'  {k:24s} rms {summ[k]["rms"]:8.4f}   worst {summ[k]["max_abs"]:8.4f}')
            print('  decoder (trial 1):', {k: round(v, 4) if isinstance(v, float) else v for k, v in rows[0]['diag'].items()})

    # ---- close the loop: what does this calibration quality buy in the field?
    hub, frm = out['hub'], out['frame']
    sc = dict(w.SCENARIOS['hard_cal'])
    sc.update(sg_res=max(hub['scale_x_err_pct']['rms'], hub['scale_z_err_pct']['rms']) / 100,
              mis_res=hub['leak_err_deg']['rms'], phase_res=hub['phase_err_deg']['rms'],
              r_res=hub['radius_err_pct']['rms'] / 100)
    scf = dict(sc)
    scf.update(sg_res=frm['scale_z_err_pct']['rms'] / 100, phase_res=frm['pitch_zero_err_deg']['rms'],
               r_res=frm['radius_err_pct']['rms'] / 100)
    w.R0 = R_WHEEL
    enc_res = hub['enc_harm_resid_deg']['rms']
    print(f'\n== field accuracy with these residuals (R0 = {R_WHEEL} m, encoder residual {enc_res:.3f} deg, '
          f'{a.runs} runs, 95% bounds) ==')
    paths = {'line_100m': w.build_path(w.PATHS['line_100m']), 'rect_20x15': w.build_path(w.PATHS['rect_20x15']),
             'curve_ellipse': w.build_curve()}
    field = {}
    for label, mount, bm, scen in [('hub, stop-only bias', 'hub', 'zaru', sc), ('hub, rolling bias', 'hub', 'online', sc),
                                   ('frame', 'fixed', None, scf)]:
        for pk, path in paths.items():
            rr = np.random.default_rng(99)
            rows = []
            for _ in range(a.runs):
                est, tru = w.simulate(path, scen, mount, rr, enc_nl=enc_res if mount == 'hub' else frm['enc_harm_resid_deg']['rms'],
                                      bias_mode=bm)
                rows.append(w.line_metrics(est, tru) if pk.startswith('line') else w.loop_metrics(est, tru))
            s = w.summarize(rows)
            field[f'{label}|{pk}'] = s
            if pk.startswith('line'):
                print(f'  {label:20s} {pk:13s} dist {s["dist_err_pct"]["p95_abs"]:.3f}%  cross-track {s["cross_track_cm"]["p95_abs"]:5.1f} cm  '
                      f'elev {s["elev_err_cm"]["p95_abs"]:5.1f} cm')
            else:
                print(f'  {label:20s} {pk:13s} perim {s["perim_err_pct_raw"]["p95_abs"]:.3f}%  area raw {s["area_err_pct_raw"]["p95_abs"]:.3f}%  '
                      f'area closed {s["area_err_pct_closed"]["p95_abs"]:.3f}%  vertex {s["vertex_xy_err_cm_raw"]["p95_abs"]:5.1f} cm  '
                      f'elev closed {s["vertex_elev_err_cm_closed"]["p95_abs"]:.2f} cm')
    out['field'] = field
    json.dump(out, open(os.path.join(HERE, '..', 'sim', 'results', 'validate_results.json'), 'w'), indent=1)


if __name__ == '__main__':
    main()
