#!/usr/bin/env python3
"""
Four one-time calibrations for the measuring-wheel prototype. Each takes a decoded log (wheel_log.decode)
of one short procedure and returns a dict that is merged into cal.json.

  C1 free_spin   wheel lifted, frame still: rest 2 s, spin hard by hand, let it coast to a stop, rest 2 s;
                 then the same spinning the other way. Gives encoder harmonic table, spin-axis gyro scale,
                 axle-misalignment spin leak, IMU radial offset, accel bias, coarse encoder-to-IMU phase.
  C2 pivots      on a level-ish floor, 4 full 360 deg pivots about the instrumented wheel, rest 1.5 s
                 between; in hub mode roll the wheel about a quarter turn between pivots. Gives gyro
                 scale for the heading axes (x/z in hub mode, z in frame mode).
  C3 two_face    rest 3 s, pivot 180 deg about the instrumented wheel, rest 3 s, pivot back, rest 3 s.
                 Gives the pitch zero (encoder-to-IMU phase in hub mode, mount pitch in frame mode) and roll zero.
  C4 radius      roll a taped 10.000 m line 3 times, stopping 2 s on the start and end marks.
                 Gives the effective rolling radius for that surface.

Conventions match wheel_mc.py: rot_y(a) = [[c,0,s],[0,1,0],[-s,0,c]]; bogie frame V: x forward, y left
(axle), z up; hub demodulation f_V = rot_y(phi + phase) @ f_IMU.
"""
import json
import sys
import numpy as np
from scipy.interpolate import BSpline

G = 9.80665
NH = 4                                    # encoder harmonics kept (1st..4th)


def rot_y(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def harm_cols(phi):
    return np.column_stack([f(k * phi) for k in range(1, NH + 1) for f in (np.cos, np.sin)])


def harm_eval(coef, phi):
    return harm_cols(np.atleast_1d(phi)) @ np.asarray(coef) if coef is not None else 0 * phi


def phi_corrected(d, cal):
    return d['phi'] - harm_eval(cal.get('enc_harm'), d['phi'])


def smooth(x, n):
    k = np.ones(n) / n
    return np.convolve(x, k, 'same') if x.ndim == 1 else np.column_stack([np.convolve(c, k, 'same') for c in x.T])


def segments(mask, min_len):
    m = np.concatenate([[False], mask, [False]]).astype(int)
    st, en = np.where(np.diff(m) == 1)[0], np.where(np.diff(m) == -1)[0]
    return [(a, b) for a, b in zip(st, en) if b - a >= min_len]


def rests(d, min_s=0.8):
    """Stationary windows: wheel not turning and gyro quiet (no pivoting, no handling)."""
    fs = d['odr']
    spin = np.abs(np.gradient(smooth(d['phi'], 25), d['t']))
    n = int(0.25 * fs)
    gm = smooth(d['gyro'], n)
    gsd = np.sqrt(np.clip(smooth(d['gyro'] ** 2, n) - gm ** 2, 0, None).sum(1))
    quiet = (spin < 0.03) & (np.linalg.norm(gm, axis=1) < 0.05) & (gsd < 0.01)
    segs = segments(quiet, int(min_s * fs))
    trim = int(0.15 * fs)                                   # stay away from the edges of motion
    return [(a + trim, b - trim) for a, b in segs if b - a > 2 * trim + 10]


def bias_track(d, rs):
    """Gyro bias vs time: rest means, linearly interpolated between rests."""
    tc = np.array([d['t'][a:b].mean() for a, b in rs])
    bm = np.array([d['gyro'][a:b].mean(0) for a, b in rs])
    return np.column_stack([np.interp(d['t'], tc, bm[:, j]) for j in range(3)])


# ----------------------------------------------------------------------------------------------- C1
def free_spin(d, min_spin=None, knot_s=1.5):
    fs, t, gyr, acc = d['odr'], d['t'], d['gyro'], d['acc']
    if min_spin is None:                           # frame mode fits a smooth coast: stay fast, where
        min_spin = 8.0 if d['mode'] == 'hub' else 15.0   # wheel imbalance barely modulates the speed
    rs = rests(d)
    if len(rs) < 2:
        raise ValueError('free_spin: need a rest before and after each spin')
    b = bias_track(d, rs)
    w = gyr - b
    enc_rate = np.gradient(smooth(d['phi'], 9), t)
    spinning = np.abs(enc_rate) > 3.0
    out = {'procedure': 'C1 free spin', 'mode': d['mode'], 'n_rests': len(rs)}
    coast = []                                    # (i0, i1) from peak speed down to min_spin
    for a, bnd in segments(spinning, int(1.0 * fs)):
        pk = a + int(np.argmax(np.abs(enc_rate[a:bnd])))
        low = np.where(np.abs(enc_rate[pk:bnd]) < min_spin)[0]
        e = pk + (low[0] if len(low) else bnd - pk)
        if e - pk > int(1.5 * fs):
            coast.append((pk, e))
    if not coast:
        raise ValueError('free_spin: no coasting segment above %.0f rad/s found' % min_spin)
    out['n_coasts'] = len(coast)

    if d['mode'] == 'hub':
        # spin-axis gyro scale and sign vs encoder, over whole coasts (harmonics cancel)
        dts = np.gradient(t)                             # real sample spacing (IMU clock is not exactly 833 Hz)
        dph = [d['phi'][e] - d['phi'][a] for a, e in coast]
        num = sum(np.sign(p) * np.sum(w[a:e, 1] * dts[a:e]) for p, (a, e) in zip(dph, coast))
        k_y = num / sum(abs(p) for p in dph)             # = sign * (1 + s_y); spins both ways must not cancel
        out['gyro_y_sign'] = int(np.sign(k_y))
        out['gyro_scale_y'] = float(abs(k_y) - 1)
        rate = w[:, 1] / k_y                              # true wheel rate from the gyro
        # encoder harmonics: encoder angle minus gyro angle, per-coast offset+drift removed
        cols, ys = [], []
        for a, e in coast:
            pg = np.concatenate([[0], np.cumsum(rate[a:e - 1] * dts[a:e - 1])])
            err = (d['phi'][a:e] - d['phi'][a]) - pg
            tt = t[a:e] - t[a]
            cols.append((tt, d['phi'][a:e])); ys.append(err)
        nseg = len(coast)
        rows = []
        for i, (tt, ph) in enumerate(cols):
            Z = np.zeros((len(tt), 3 * nseg))            # per coast: offset, drift (bias), angle (scale)
            Z[:, 3 * i], Z[:, 3 * i + 1], Z[:, 3 * i + 2] = 1, tt, ph - ph[0]
            rows.append(np.hstack([Z, harm_cols(ph)]))
        sol, *_ = np.linalg.lstsq(np.vstack(rows), np.concatenate(ys), rcond=None)
        out['enc_harm'] = sol[3 * nseg:].tolist()
        # spin leak (axle misalignment): x/z gyro vs wheel rate while spinning
        m = spinning
        out['leak'] = [float(np.polyfit(rate[m], w[m, j], 1)[0]) for j in (0, 2)]
        # accel: gravity (rotating) + bias + radial offset (centripetal, tangential)
        ph = d['phi'] - harm_eval(out['enc_harm'], d['phi'])
        Om = smooth(rate, 5)
        al = np.gradient(Om, t)
        n = m.sum()
        c, s, o = np.cos(ph[m]), np.sin(ph[m]), np.ones(n)
        z = np.zeros(n)
        # unknowns: Ax Bx bx Az Bz bz dx dz
        Ax = np.column_stack([c, s, o, z, z, z, -Om[m] ** 2, al[m]])
        Az = np.column_stack([z, z, z, c, s, o, -al[m], -Om[m] ** 2])
        sol, *_ = np.linalg.lstsq(np.vstack([Ax, Az]), np.concatenate([acc[m, 0], acc[m, 2]]), rcond=None)
        out['acc_bias_xz'] = [float(sol[2]), float(sol[5])]
        out['acc_scale_x_over_z'] = float(np.hypot(sol[0], sol[1]) / np.hypot(sol[3], sol[4]))   # gravity amplitude ratio
        out['radial_offset_m'] = [float(sol[6]), float(sol[7])]
        # coarse encoder-to-IMU phase: makes the bench read level (refined by C3)
        f = acc[m] - np.array([sol[2], 0, sol[5]])
        f[:, 0] -= -Om[m] ** 2 * sol[6] + al[m] * sol[7]
        f[:, 2] -= -Om[m] ** 2 * sol[7] - al[m] * sol[6]
        fx = np.cos(ph[m]) * f[:, 0] + np.sin(ph[m]) * f[:, 2]
        fz = -np.sin(ph[m]) * f[:, 0] + np.cos(ph[m]) * f[:, 2]
        out['phase'] = float(-np.arctan2(fx.mean(), fz.mean()))
    else:
        # frame mode: the IMU does not spin; take the encoder harmonics from the smooth coast itself
        rows, ys, nb_tot, blocks = [], [], 0, []
        for a, e in coast:
            ii = np.searchsorted(d['enc_t'], [t[a], t[e]])
            tt, ph = d['enc_t'][ii[0]:ii[1]], d['enc_phi'][ii[0]:ii[1]]
            nk = max(1, int((tt[-1] - tt[0]) / knot_s))
            kn = np.concatenate([[tt[0]] * 3, np.linspace(tt[0], tt[-1], nk + 1), [tt[-1]] * 3])
            B = BSpline.design_matrix(np.clip(tt, tt[0], tt[-1] - 1e-9), kn, 3).toarray()
            blocks.append((B, ph, tt))
            nb_tot += B.shape[1]
        col0 = 0
        for B, ph, tt in blocks:
            Z = np.zeros((len(tt), nb_tot))
            Z[:, col0:col0 + B.shape[1]] = B
            col0 += B.shape[1]
            rows.append(np.hstack([Z, harm_cols(ph)])); ys.append(ph)
        sol, *_ = np.linalg.lstsq(np.vstack(rows), np.concatenate(ys), rcond=None)
        out['enc_harm'] = sol[nb_tot:].tolist()
    h = np.array(out['enc_harm'])
    out['enc_harm_peak_deg'] = float(np.degrees(np.abs(harm_eval(h, np.linspace(0, 2 * np.pi, 721))).max()))
    return out


# ----------------------------------------------------------------------------------------------- C2
def pivots(d):
    fs = d['odr']
    rs = rests(d)
    out = {'procedure': 'C2 pivots', 'mode': d['mode']}
    # A full pivot is a rotation of exactly 2*pi*n about some axis, whatever the slope, so the length of the
    # integrated gyro vector is known: |diag(1+s) u| * 2*pi*n. Linearised: (|m|/(2 pi n))^2 - 1 = 2 sum_j s_j u_j^2.
    # No accelerometer involved (its own scale errors would leak in).
    U, y = [], []
    for (a0, b0), (a1, b1) in zip(rs[:-1], rs[1:]):
        bias = 0.5 * (d['gyro'][a0:b0].mean(0) + d['gyro'][a1:b1].mean(0))
        m = ((d['gyro'][b0:a1] - bias) * np.gradient(d['t'])[b0:a1, None]).sum(0)   # integrated rotation, IMU frame
        turns = np.round(np.linalg.norm(m) / (2 * np.pi))
        if turns == 0:
            continue                                                  # a nudge (quarter turn of the wheel), not a pivot
        u = m / np.linalg.norm(m)
        U.append(2 * u ** 2); y.append((np.linalg.norm(m) / (2 * np.pi * turns)) ** 2 - 1)
    if len(U) < 2:
        raise ValueError('pivots: need at least 2 full pivots')
    U, y = np.array(U), np.array(y)
    out['n_pivots'] = len(U)
    axes = [j for j in ((0, 2) if d['mode'] == 'hub' else (2,)) if np.sum(U[:, j]) > 0.5]
    sol, *_ = np.linalg.lstsq(U[:, axes], y, rcond=None)
    sc = {'xyz'[j]: float(s) for j, s in zip(axes, sol)}
    out['gyro_scale'] = sc
    if d['mode'] == 'hub' and len(sc) < 2:
        out['warning'] = 'only one hub axis well observed: roll the wheel a quarter turn between pivots'
    return out


# ----------------------------------------------------------------------------------------------- C3
def two_face(d, cal):
    rs = rests(d, min_s=2.0)
    if len(rs) < 2:
        raise ValueError('two_face: need at least two 2 s rests separated by a 180 deg pivot')
    th, rh = [], []
    for a, b in rs:
        f = d['acc'][a:b].mean(0).copy()
        if d['mode'] == 'hub':
            bx, bz = cal.get('acc_bias_xz', [0, 0])
            f -= np.array([bx, 0, bz])
            f[0] /= cal.get('acc_scale_x_over_z', 1.0)
            f = rot_y(np.mean(d['phi'][a:b] - harm_eval(cal.get('enc_harm'), d['phi'][a:b])) + cal.get('phase', 0)) @ f
        th.append(np.arctan2(f[0], np.hypot(f[1], f[2])))
        rh.append(np.arctan2(f[1], f[2]))
    th, rh = np.array(th), np.array(rh)
    # consecutive faces are 180 deg apart: their mean is the offset, half their difference is the slope
    dth = float(np.mean(0.5 * (th[1:] + th[:-1])))
    drh = float(np.mean(0.5 * (rh[1:] + rh[:-1])))
    out = {'procedure': 'C3 two-face', 'mode': d['mode'], 'n_faces': len(rs),
           'ground_slope_deg': float(np.degrees(np.mean(np.abs(0.5 * (th[1:] - th[:-1]))))),
           'roll_offset': drh}
    if d['mode'] == 'hub':
        out['phase'] = float(cal.get('phase', 0) - dth)
    else:
        out['pitch_offset'] = dth
    return out


# ----------------------------------------------------------------------------------------------- C4
def radius(d, cal, length_m=10.0):
    rs = rests(d, min_s=1.0)
    ph = phi_corrected(d, cal)
    out = {'procedure': 'C4 radius', 'mode': d['mode'], 'length_m': length_m}
    r = []
    for (a0, b0), (a1, b1) in zip(rs[:-1], rs[1:]):
        dphi = ph[a1:b1].mean() - ph[a0:b0].mean()
        if abs(dphi) > 0.5 * length_m / 0.1:              # a real roll, not a nudge
            r.append(length_m / abs(dphi))
            out['forward_sign'] = int(np.sign(dphi))
    if not r:
        raise ValueError('radius: no roll between two rests found')
    out['runs_m'] = r
    out['radius_m'] = float(np.mean(r))
    out['radius_spread_pct'] = float(100 * np.std(r) / np.mean(r)) if len(r) > 1 else None
    return out


if __name__ == '__main__':
    import argparse
    from wheel_log import decode
    ap = argparse.ArgumentParser(description='Run one calibration on a log and merge it into cal.json')
    ap.add_argument('step', choices=['free_spin', 'pivots', 'two_face', 'radius'])
    ap.add_argument('log')
    ap.add_argument('--cal', default='cal.json')
    ap.add_argument('--length', type=float, default=10.0)
    ap.add_argument('--surface', default='pavement', help='radius preset name (C4)')
    a = ap.parse_args()
    try:
        cal = json.load(open(a.cal))
    except FileNotFoundError:
        cal = {}
    d = decode(a.log)
    key = d['mode']
    cm = cal.setdefault(key, {})
    if a.step == 'free_spin':
        r = free_spin(d)
    elif a.step == 'pivots':
        r = pivots(d)
    elif a.step == 'two_face':
        r = two_face(d, cm)
    else:
        r = radius(d, cm, a.length)
        cm.setdefault('radius_m', {})[a.surface] = r['radius_m']
    cm.update({k: v for k, v in r.items() if k not in ('procedure', 'mode', 'radius_m')})
    json.dump(cal, open(a.cal, 'w'), indent=1)
    print(json.dumps(r, indent=1))
