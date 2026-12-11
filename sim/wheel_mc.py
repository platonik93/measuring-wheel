#!/usr/bin/env python3
"""
Monte Carlo error budget for a carouseling measuring wheel.

Architecture simulated (the "converged" design):
  * Two in-line wheels on a bogie that follows the ground, handle on a free hinge.
  * Electronics puck (ISM330DHCX + 14-bit magnetic encoder) inside the rear wheel hub.
    Encoder reads hub angle relative to the bogie.
  * Distance  = r * encoder angle
  * Heading   = hub x/z gyros demodulated into the bogie frame with the encoder angle
                (bias is carouseled away while rolling); ZARU at every corner stop.
  * Slope     = hub gravity vector demodulated with encoder angle, averaged over one
                wheel revolution (accel bias carouseled away).
  * Loops     = Bowditch adjustment of XY misclosure, Z misclosure spread by distance.

Baseline "fixed": same IMU bolted to the bogie (not spinning), same encoder, same ZARU.

Everything is in SI units; angles in rad unless a name says _deg.
Run:  python3 wheel_mc.py --runs 150
"""
import argparse
import json
import numpy as np
from scipy.signal import lfilter

FS = 500.0
DT = 1.0 / FS
G = 9.80665
R0 = 0.08                      # wheel radius [m]
DEG = np.pi / 180.0
MG = 1e-3 * G

# ----------------------------------------------------------------- sensor datasheet-ish numbers
GYRO_ND = 5e-3 * DEG            # ISM330DHCX rate noise density, 5 mdps/sqrt(Hz) (HP mode)
GYRO_BI = 3.0 * DEG / 3600      # bias instability ~3 deg/h
ACC_ND = 70e-6 * G              # accel noise density (conservative)
ENC_LSB = 2 * np.pi / 16384     # 14-bit encoder
ONLINE_REVS = 20                # half-window (wheel turns) for online gyro-bias averaging


# ----------------------------------------------------------------- rotation helpers
def rot_x(a):
    c, s, o, z = np.cos(a), np.sin(a), np.ones_like(a), np.zeros_like(a)
    return np.stack([np.stack([o, z, z], -1), np.stack([z, c, -s], -1), np.stack([z, s, c], -1)], -2)


def rot_y(a):
    c, s, o, z = np.cos(a), np.sin(a), np.ones_like(a), np.zeros_like(a)
    return np.stack([np.stack([c, z, s], -1), np.stack([z, o, z], -1), np.stack([-s, z, c], -1)], -2)


def rot_z(a):
    c, s, o, z = np.cos(a), np.sin(a), np.ones_like(a), np.zeros_like(a)
    return np.stack([np.stack([c, -s, z], -1), np.stack([s, c, z], -1), np.stack([z, z, o], -1)], -2)


def small_rot(ax, ay, az):
    return rot_z(np.float64(az)) @ rot_y(np.float64(ay)) @ rot_x(np.float64(ax))


def ang_vel_body(R):
    """Body-frame angular velocity from a sequence of rotation matrices (central difference)."""
    dR = np.gradient(R, DT, axis=0)
    W = np.einsum('nji,njk->nik', R, dR)           # R^T dR
    return 0.5 * np.stack([W[:, 2, 1] - W[:, 1, 2], W[:, 0, 2] - W[:, 2, 0], W[:, 1, 0] - W[:, 0, 1]], 1)


def mv(R, v):   # R @ v rowwise
    return np.einsum('nij,nj->ni', R, v)


def mtv(R, v):  # R^T @ v rowwise
    return np.einsum('nji,nj->ni', R, v)


# ----------------------------------------------------------------- noise processes
def ou_time(n, sigma, tau, rng):
    a = np.exp(-DT / tau)
    w = rng.normal(0, sigma * np.sqrt(1 - a * a), n)
    w[0] = rng.normal(0, sigma)
    return lfilter([1.0], [1.0, -a], w)


def ou_dist(s, sigma, Lc, rng):
    """OU process indexed by travelled distance (constant while the wheel is stopped)."""
    step = min(0.01, Lc / 10)
    grid = np.arange(0, s[-1] + 2 * step, step)
    a = np.exp(-step / Lc)
    w = rng.normal(0, sigma * np.sqrt(1 - a * a), grid.size)
    w[0] = rng.normal(0, sigma)
    return np.interp(s, grid, lfilter([1.0], [1.0, -a], w))


def smooth_time(n, sigma, tau, rng):
    """Smooth (twice-filtered) random process: physically differentiable, unlike plain OU.
    Used for motions whose rates/accelerations feed the IMU (user roll sway)."""
    a = np.exp(-DT / tau)
    w = rng.normal(0, 1.0, n + int(10 * tau * FS))
    x = lfilter([1.0], [1.0, -a], lfilter([1.0], [1.0, -a], w))[-n:]
    return sigma * x / np.sqrt((1 + a * a) / (1 - a * a) ** 3)


def smooth_dist(s, sigma, Lc, rng):
    """Smooth random process indexed by distance (bogie rocking over bumps)."""
    step = min(0.005, Lc / 20)
    grid = np.arange(0, s[-1] + 2 * step, step)
    a = np.exp(-step / Lc)
    w = rng.normal(0, 1.0, grid.size + int(10 * Lc / step))
    x = lfilter([1.0], [1.0, -a], lfilter([1.0], [1.0, -a], w))[-grid.size:]
    x = sigma * x / np.sqrt((1 + a * a) / (1 - a * a) ** 3)
    return np.interp(s, grid, x)


def movavg(x, n):
    if n <= 1:
        return x
    k = np.ones(n) / n
    if x.ndim == 1:
        return np.convolve(x, k, mode='same')
    return np.stack([np.convolve(x[:, i], k, mode='same') for i in range(x.shape[1])], 1)


# ----------------------------------------------------------------- terrain & path
def terrain(x, y):
    """Gentle yard: 3 % / 1.5 % grade plus an 8 cm swale."""
    h = 0.03 * x + 0.015 * y + 0.08 * np.sin(x / 7) * np.cos(y / 9)
    hx = 0.03 + 0.08 / 7 * np.cos(x / 7) * np.cos(y / 9)
    hy = 0.015 - 0.08 / 9 * np.sin(x / 7) * np.sin(y / 9)
    return h, hx, hy


def build_path(verts, v0=1.2, gait_f=1.8, gait_a=0.12, ramp=0.6, stop=0.5, pivot=1.5, t_init=1.5, t_end=1.0):
    verts = np.asarray(verts, float)
    legs = np.diff(verts, axis=0)
    lens = np.hypot(legs[:, 0], legs[:, 1])
    heads = np.arctan2(legs[:, 1], legs[:, 0])
    X, Y, P, V, S = [], [], [], [], []
    zaru, vidx = [], [0]

    def add(x, y, p, v, st):
        X.append(x); Y.append(y); P.append(p); V.append(v); S.append(np.full(len(x), st))

    def n_of(T):
        return int(round(T * FS))

    def cur():
        return sum(len(a) for a in X)

    x0, y0 = verts[0]
    n = n_of(t_init)
    zaru.append((0, n))
    add(np.full(n, x0), np.full(n, y0), np.full(n, heads[0]), np.zeros(n), 0)
    vidx[0] = n - 1
    for i, (L, h) in enumerate(zip(lens, heads)):
        T = L / v0 + ramp
        n = n_of(T)
        t = np.arange(1, n + 1) * DT
        w = np.ones(n)
        m = t < ramp
        w[m] = 0.5 * (1 - np.cos(np.pi * t[m] / ramp))
        m = t > T - ramp
        w[m] = 0.5 * (1 - np.cos(np.pi * np.clip(T - t[m], 0, None) / ramp))
        v = v0 * w * (1 + gait_a * np.sin(2 * np.pi * gait_f * t + 0.7 * i))
        v *= L / (v.sum() * DT)
        s = np.cumsum(v) * DT
        add(x0 + s * np.cos(h), y0 + s * np.sin(h), np.full(n, h), v, 1)
        x0, y0 = verts[i + 1]
        vidx.append(cur() - 1)
        if i < len(lens) - 1:
            n = n_of(stop)
            zaru.append((cur(), cur() + n))
            add(np.full(n, x0), np.full(n, y0), np.full(n, h), np.zeros(n), 0)
            dpsi = (heads[i + 1] - h + np.pi) % (2 * np.pi) - np.pi
            n = n_of(pivot)
            tt = np.arange(1, n + 1) * DT
            add(np.full(n, x0), np.full(n, y0), h + dpsi * 0.5 * (1 - np.cos(np.pi * tt / pivot)), np.zeros(n), 2)
            n = n_of(stop)
            add(np.full(n, x0), np.full(n, y0), np.full(n, h + dpsi), np.zeros(n), 0)
    n = n_of(t_end)
    add(np.full(n, x0), np.full(n, y0), np.full(n, heads[-1]), np.zeros(n), 0)
    c = np.concatenate
    return dict(x=c(X), y=c(Y), psi=np.unwrap(c(P)), vh=c(V), state=c(S),
                zaru=zaru, vidx=np.array(vidx), verts=verts)


# ----------------------------------------------------------------- scenarios
SCENARIOS = {
    # one-time calibrations done: gyro scale (360 deg turn), axle misalignment (free spin),
    # encoder-to-IMU phase / mount pitch (out-and-back), wheel radius (tape on the same surface)
    'hard_cal': dict(label='Hard surface, calibrated', slip=(0.0005, 0.0005), r_res=0.0005, rock=0.1 * DEG,
                     bump=0.2, sg=0.007, sg_res=0.001, mis=(0.5, 1.0), mis_res=0.1, phase=1.0, phase_res=0.1,
                     ba=10 * MG, ba_res=1 * MG, enc_cal=False),
    'grass_cal': dict(label='Grass, calibrated (radius on same lawn)', slip=(0.002, 0.005), r_res=0.0015,
                      rock=0.6 * DEG, bump=1.0, sg=0.007, sg_res=0.001, mis=(0.5, 1.0), mis_res=0.1, phase=1.0,
                      phase_res=0.1, ba=10 * MG, ba_res=1 * MG, enc_cal=False),
    'hard_uncal': dict(label='Hard surface, out of the box (no calibration)', slip=(0.0005, 0.0005), r_res=0.003,
                       rock=0.1 * DEG, bump=0.2, sg=0.007, sg_res=None, mis=(0.5, 1.0), mis_res=None, phase=1.0,
                       phase_res=None, ba=10 * MG, ba_res=None, enc_cal=False),
}


# ----------------------------------------------------------------- one Monte Carlo run
def simulate(path, sc, mount, rng, therm=0.02 * DEG, enc_nl=0.5, debug=None, online_bias=True, zaru_aid=True, bias_mode=None):
    x, y, psi, vh, state = path['x'], path['y'], path['psi'], path['vh'], path['state']
    N = x.size
    t = np.arange(N) * DT
    h, hx, hy = terrain(x, y)
    slope = hx * np.cos(psi) + hy * np.sin(psi)
    v = vh * np.sqrt(1 + slope ** 2)                  # speed along the ground surface
    s = np.cumsum(v) * DT

    # --- truth: bogie attitude (terrain pitch + rocking on bumps, user-induced roll)
    theta = np.arctan(slope) + smooth_dist(s, sc['rock'], 0.15, rng)
    env = 0.2 + 0.8 * movavg((state == 1).astype(float), int(0.5 * FS))   # user holds still at stops
    rho = smooth_time(N, 1.5 * DEG, 0.5, rng) * env
    R_WV = rot_z(psi) @ rot_y(-theta) @ rot_x(rho)
    w_V = ang_vel_body(R_WV)

    # --- truth: wheel spin with random effective-radius variation (slip / grass)
    sig_slip = rng.uniform(*sc['slip'])
    mu = rng.normal(0, 0.003)                          # this surface's mean radius offset vs nominal
    r_eff = R0 * (1 + mu + ou_dist(s, sig_slip, 1.0, rng))
    phidot = v / r_eff
    phi = rng.uniform(0, 2 * np.pi) + np.cumsum(phidot) * DT

    # --- truth: hub centre acceleration (+ bumps on rough ground)
    p_c = np.stack([x, y, h], 1) + R0 * R_WV[:, :, 2]
    a_c = np.gradient(np.gradient(p_c, DT, axis=0), DT, axis=0)
    a_c[:, 2] += ou_time(N, sc['bump'], 0.03, rng) * (v / 1.2)
    gvec = np.array([0.0, 0.0, G])

    # --- IMU mounting: tilt misalignment + (hub only) phase offset vs encoder zero
    mis = rng.uniform(*sc['mis']) * DEG
    ang = rng.uniform(0, 2 * np.pi)
    ph = rng.normal(0, sc['phase'] * DEG)
    R_m = small_rot(mis * np.cos(ang), ph, mis * np.sin(ang))

    if mount == 'hub':
        Ry = rot_y(phi)
        R_WB = R_WV @ Ry
        w_B = mtv(Ry, w_V)
        w_B[:, 1] += phidot
        al_B = np.gradient(w_B, DT, axis=0)
        dm = rng.uniform(1e-3, 3e-3)
        da = rng.uniform(0, 2 * np.pi)
        d = np.array([dm * np.cos(da), 0.0, dm * np.sin(da)])
        rot_term = np.cross(al_B, d) + np.cross(w_B, np.cross(w_B, d))
        f_B = mtv(R_WB, a_c + mv(R_WB, rot_term) + gvec)
        w_I = w_B @ R_m
        f_I = f_B @ R_m
    else:
        d = np.zeros(3)
        w_I = w_V @ R_m
        f_I = mtv(R_WV, a_c + gvec) @ R_m

    # --- sensor errors
    s_g = rng.normal(0, sc['sg'], 3)
    b_g = rng.normal(0, 0.5 * DEG, 3)
    drift = rng.normal(0, therm / 100.0, 3) * t[:, None]          # thermal ramp
    rw = np.cumsum(rng.normal(0, GYRO_BI / np.sqrt(100 * FS), (N, 3)), 0)
    gyro = w_I * (1 + s_g) + b_g + drift + rw + rng.normal(0, GYRO_ND * np.sqrt(FS / 2), (N, 3))
    s_a = rng.normal(0, 0.005, 3)
    b_a = rng.normal(0, sc['ba'], 3)
    acc = f_I * (1 + s_a) + b_a + rng.normal(0, ACC_ND * np.sqrt(FS / 2), (N, 3))
    A1, A2 = rng.uniform(0.6, 1.0) * enc_nl * 0.7 * DEG, rng.uniform(0.6, 1.0) * enc_nl * 0.3 * DEG
    enc = phi + A1 * np.sin(phi + rng.uniform(0, 6.3)) + A2 * np.sin(2 * phi + rng.uniform(0, 6.3))
    enc = np.round(enc / ENC_LSB) * ENC_LSB

    # --- what the estimator knows from calibration
    if sc['sg_res'] is None:
        s_hat = np.zeros(3)
        Rm_hat = np.eye(3)
        acc_bias_hat = np.zeros(3)
        r_cal = R0 * (1 + rng.normal(0, sc['r_res']))             # nominal radius only
    else:
        s_hat = s_g + rng.normal(0, sc['sg_res'], 3)
        rr = sc['mis_res'] * DEG
        Rm_hat = R_m @ small_rot(rng.normal(0, rr), rng.normal(0, sc['phase_res'] * DEG), rng.normal(0, rr))
        acc_bias_hat = b_a + rng.normal(0, sc['ba_res'], 3)
        r_cal = R0 * (1 + mu + rng.normal(0, sc['r_res']))
    # radial offset of the IMU from the axle: measured in the free-spin calibration (residual 0.2 mm)
    d_hat = np.zeros(3) if sc['sg_res'] is None else d + np.array([rng.normal(0, 2e-4), 0, rng.normal(0, 2e-4)])
    if mount == 'hub':
        acc_bias_hat = np.zeros(3)      # hub design relies on carouseling, never calibrates accel bias

    # --- compensated (but not yet de-biased) gyro, accel, encoder
    w_raw = (gyro / (1 + s_hat)) @ Rm_hat.T
    f_hat = (acc - acc_bias_hat) @ Rm_hat.T
    phi_hat = np.maximum.accumulate(enc)
    if mount == 'hub' and np.any(d_hat):
        wsp = np.zeros((N, 3))
        wsp[:, 1] = movavg(np.gradient(phi_hat, DT), 10)      # spin rate from encoder
        asp = np.gradient(wsp, DT, axis=0)
        f_hat -= np.cross(asp, d_hat) + np.cross(wsp, np.cross(wsp, d_hat))
    Ryh = rot_y(phi_hat) if mount == 'hub' else np.broadcast_to(np.eye(3), (N, 3, 3))
    fV_inst = mv(Ryh, f_hat)

    # --- attitude-aided ZARU at each stop: gyro mean minus the roll/pitch change that gravity
    #     shows happened during the window (the user's sway is real motion, not bias)
    b_zaru = np.zeros((N, 3))
    for k, (i0, i1) in enumerate(path['zaru']):
        nxt = path['zaru'][k + 1][0] if k + 1 < len(path['zaru']) else N
        e = 25
        fa, fb = fV_inst[i0:i0 + e].mean(0), fV_inst[i1 - e:i1].mean(0)
        drho = np.arctan2(fb[1], fb[2]) - np.arctan2(fa[1], fa[2])
        dth = np.arctan2(fb[0], np.hypot(fb[1], fb[2])) - np.arctan2(fa[0], np.hypot(fa[1], fa[2]))
        T = (i1 - i0 - e) * DT
        motion_V = np.array([drho / T, -dth / T, 0.0]) if zaru_aid else np.zeros(3)
        Rk = Ryh[(i0 + i1) // 2]
        b_zaru[i0:nxt] = w_raw[i0:i1].mean(0) - Rk.T @ motion_V
    b_use = b_zaru

    vel = movavg(r_cal * np.gradient(phi_hat, DT), 25)
    a_fwd = np.gradient(vel, DT)

    if mount == 'hub':
        wgt = np.diff(phi_hat, prepend=phi_hat[0])

        def ang_avg(sig, half):
            """Average over wheel angle phi_hat +/- half (rad), weighted by rotation."""
            cw = np.concatenate([[0], np.cumsum(wgt)])
            lo = np.searchsorted(phi_hat, phi_hat - half, 'left')
            hi = np.searchsorted(phi_hat, phi_hat + half, 'right')
            den = cw[hi] - cw[lo]
            out = np.empty_like(sig)
            for j in range(sig.shape[1]):
                cf = np.concatenate([[0], np.cumsum(wgt * sig[:, j])])
                ct = np.concatenate([[0], np.cumsum(sig[:, j])])
                with np.errstate(invalid='ignore', divide='ignore'):
                    out[:, j] = np.where(den > 1e-9, (cf[hi] - cf[lo]) / den, (ct[hi] - ct[lo]) / (hi - lo))
            return out, den

        # online gyro bias while rolling: true x/z hub rates average to zero over whole turns,
        # so the turn-averaged reading is the bias (+ residual spin leak). ZARU when not rolling.
        if bias_mode is None:
            bias_mode = 'online' if online_bias else 'zaru'
        spin = movavg(np.gradient(phi_hat, DT), int(0.05 * FS))
        if bias_mode == 'online':
            half = ONLINE_REVS * 2 * np.pi
            b_roll, den = ang_avg(w_raw, half)
            rolling = (den > 1.8 * half) & (movavg(spin, int(0.2 * FS)) > 3.0)
            # rolling: turn-averaged reading (= bias + speed-dependent spin leak, lumped)
            # pivots: attitude-aided ZARU from the stop just before the pivot
            b_use = np.where(rolling[:, None], b_roll, b_zaru)
            b_use[:, 1] = b_zaru[:, 1]
        elif bias_mode == 'online_leak':
            # Gemini's proposal: per-window regression  w_xz = b + c * spin  (bias + spin leak),
            # subtract c*spin while rolling, HOLD the pure bias b through stops/pivots
            half = ONLINE_REVS * 2 * np.pi
            cw = lambda v: np.concatenate([[0], np.cumsum(wgt * v)])
            lo = np.searchsorted(phi_hat, phi_hat - half, 'left')
            hi = np.searchsorted(phi_hat, phi_hat + half, 'right')
            S0, S1, S2 = [cw(spin ** k)[hi] - cw(spin ** k)[lo] for k in (0, 1, 2)]
            det = S0 * S2 - S1 ** 2
            ok = (S0 > 1.8 * half) & (det > 1e-6 * np.maximum(S0, 1e-9) ** 2)
            b_use = b_zaru.copy()
            leak = np.zeros((N, 3))
            for j in (0, 2):
                Y0 = cw(w_raw[:, j])[hi] - cw(w_raw[:, j])[lo]
                Y1 = cw(spin * w_raw[:, j])[hi] - cw(spin * w_raw[:, j])[lo]
                with np.errstate(invalid='ignore', divide='ignore'):
                    b = (S2 * Y0 - S1 * Y1) / det
                    c = (S0 * Y1 - S1 * Y0) / det
                idx = np.maximum.accumulate(np.where(ok, np.arange(N), -1))
                have = idx >= 0
                b_use[have, j] = b[idx[have]]
                leak[have, j] = c[idx[have]] * spin[have]
            b_use = b_use + leak
        elif bias_mode == 'zaru_leak':
            # bias b from the (attitude-aided) stop readings; spin-leak coefficient c from the
            # turn-averaged reading while rolling:  mean(w) = b + c * mean(spin)  ->  1 unknown, no
            # b/c collinearity.  Leak is then removed in proportion to the instantaneous spin.
            half = ONLINE_REVS * 2 * np.pi
            cw = lambda v: np.concatenate([[0], np.cumsum(wgt * v)])
            lo = np.searchsorted(phi_hat, phi_hat - half, 'left')
            hi = np.searchsorted(phi_hat, phi_hat + half, 'right')
            S0 = cw(np.ones(N))[hi] - cw(np.ones(N))[lo]
            S1 = cw(spin)[hi] - cw(spin)[lo]
            ok = S0 > 1.8 * half
            idx = np.maximum.accumulate(np.where(ok, np.arange(N), -1))
            have = idx >= 0
            b_use = b_zaru.copy()
            for j in (0, 2):
                Y0 = cw(w_raw[:, j])[hi] - cw(w_raw[:, j])[lo]
                with np.errstate(invalid='ignore', divide='ignore'):
                    c = (Y0 / S0 - b_zaru[:, j]) / (S1 / S0)
                b_use[have, j] += c[idx[have]] * spin[have]
        else:   # 'zaru': stop readings only; carouseling handles everything while rolling
            b_use = b_zaru
        w_hat = w_raw - b_use
        wV = mv(Ryh, w_hat)
        fV = fV_inst.copy()
        fV[:, 0] -= a_fwd
        fV[:, 1] -= vel * wV[:, 2]          # remove centripetal accel of turning before reading roll
        fbar, _ = ang_avg(fV, np.pi)       # revolution-synchronous average of gravity
    else:
        w_hat = w_raw - b_use
        wV = w_hat
        fV = fV_inst.copy()
        fV[:, 0] -= a_fwd
        fV[:, 1] -= vel * wV[:, 2]
        fbar = movavg(fV, int(0.42 * FS))

    th_hat = np.arctan2(fbar[:, 0], np.hypot(fbar[:, 1], fbar[:, 2]))
    rho_hat = np.arctan2(fbar[:, 1], fbar[:, 2])
    q = -np.gradient(movavg(th_hat, int(1.0 * FS)), DT)
    psidot = (q * np.sin(rho_hat) + wV[:, 2] * np.cos(rho_hat)) / np.cos(th_hat)
    psidot[state == 0] = 0.0     # heading frozen while standing still (stop detection: encoder + gyro)
    psi_hat = psi[0] + np.concatenate([[0], np.cumsum(psidot[:-1])]) * DT
    ds = r_cal * np.diff(phi_hat, prepend=phi_hat[0])
    xe = x[0] + np.cumsum(ds * np.cos(th_hat) * np.cos(psi_hat))
    ye = y[0] + np.cumsum(ds * np.cos(th_hat) * np.sin(psi_hat))
    ze = h[0] + np.cumsum(ds * np.sin(th_hat))

    if debug is not None:
        debug.update(locals())
    vi = path['vidx']
    est = np.stack([xe[vi], ye[vi], ze[vi]], 1)
    tru = np.stack([x[vi], y[vi], h[vi]], 1)
    return est, tru


# ----------------------------------------------------------------- metrics
def shoelace(p):
    return 0.5 * abs(np.dot(p[:, 0], np.roll(p[:, 1], -1)) - np.dot(p[:, 1], np.roll(p[:, 0], -1)))


def bowditch(est):
    seg = np.hypot(*np.diff(est[:, :2], axis=0).T)
    cum = np.concatenate([[0], np.cumsum(seg)])
    mis = est[-1] - est[0]
    adj = est - np.outer(cum / cum[-1], mis)   # XY by Bowditch, Z by distance
    return adj


def line_metrics(est, tru):
    L = np.hypot(*(tru[-1, :2] - tru[0, :2]))
    Le = np.hypot(*(est[-1, :2] - est[0, :2]))
    u = (tru[-1, :2] - tru[0, :2]) / L
    d = est[-1, :2] - tru[-1, :2]
    cross = abs(-u[1] * d[0] + u[0] * d[1])
    dz = (est[-1, 2] - est[0, 2]) - (tru[-1, 2] - tru[0, 2])
    return {'dist_err_pct': 100 * (Le - L) / L, 'cross_track_cm': 100 * cross, 'elev_err_cm': 100 * dz,
            'elev_err_pct_of_len': 100 * dz / L}


def loop_metrics(est, tru):
    Pt = np.hypot(*np.diff(tru[:, :2], axis=0).T).sum()
    At = shoelace(tru[:-1, :2])
    out = {}
    for tag, e in (('raw', est), ('closed', bowditch(est))):
        P = np.hypot(*np.diff(e[:, :2], axis=0).T).sum()
        A = shoelace(e[:-1, :2])
        dz = (e[:, 2] - e[0, 2]) - (tru[:, 2] - tru[0, 2])
        out[f'perim_err_pct_{tag}'] = 100 * (P - Pt) / Pt
        out[f'area_err_pct_{tag}'] = 100 * (A - At) / At
        out[f'vertex_elev_err_cm_{tag}'] = 100 * np.max(np.abs(dz))
        out[f'vertex_xy_err_cm_{tag}'] = 100 * np.max(np.hypot(*(e[:, :2] - tru[:, :2]).T))
    out['misclosure_pct_of_perim'] = 100 * np.hypot(*(est[-1, :2] - est[0, :2])) / Pt
    out['z_misclosure_cm'] = 100 * (est[-1, 2] - est[0, 2])
    return out


def summarize(rows):
    keys = rows[0].keys()
    return {k: {'rms': float(np.sqrt(np.mean([r[k] ** 2 for r in rows]))),
                'p95_abs': float(np.percentile([abs(r[k]) for r in rows], 95)),
                'mean': float(np.mean([r[k] for r in rows]))} for k in keys}


def build_curve(a=12.0, b=8.0, v0=1.2, gait_f=1.8, gait_a=0.12, ramp=0.6, t_init=1.5, t_end=1.0, nvert=48):
    """Closed ellipse walked continuously (garden-bed outline): no stops except start and end."""
    u = np.linspace(0, 2 * np.pi, 20001)
    ex, ey = a * np.cos(u) - a, b * np.sin(u)
    se = np.concatenate([[0], np.cumsum(np.hypot(np.diff(ex), np.diff(ey)))])
    L = se[-1]
    T = L / v0 + ramp
    n = int(round(T * FS))
    t = np.arange(1, n + 1) * DT
    w = np.ones(n)
    m = t < ramp
    w[m] = 0.5 * (1 - np.cos(np.pi * t[m] / ramp))
    m = t > T - ramp
    w[m] = 0.5 * (1 - np.cos(np.pi * np.clip(T - t[m], 0, None) / ramp))
    v = v0 * w * (1 + gait_a * np.sin(2 * np.pi * gait_f * t))
    v *= L / (v.sum() * DT)
    s = np.clip(np.cumsum(v) * DT, 0, L)
    uu = np.interp(s, se, u)
    xs, ys = a * np.cos(uu) - a, b * np.sin(uu)
    ps = np.arctan2(b * np.cos(uu), -a * np.sin(uu))
    n0, n1 = int(t_init * FS), int(t_end * FS)
    x = np.concatenate([np.zeros(n0), xs, np.full(n1, xs[-1])])
    y = np.concatenate([np.zeros(n0), ys, np.full(n1, ys[-1])])
    psi = np.unwrap(np.concatenate([np.full(n0, ps[0]), ps, np.full(n1, ps[-1])]))
    vh = np.concatenate([np.zeros(n0), v, np.zeros(n1)])
    state = np.concatenate([np.zeros(n0, int), np.ones(n, int), np.zeros(n1, int)])
    targets = np.linspace(0, L, nvert + 1)
    vidx = np.concatenate([[n0 - 1], n0 + np.searchsorted(s, targets[1:-1]), [n0 + n - 1]])
    return dict(x=x, y=y, psi=psi, vh=vh, state=state, zaru=[(0, n0)], vidx=vidx, verts=None)


PATHS = {
    'line_100m': [(0, 0), (100, 0)],
    'rect_20x15': [(0, 0), (20, 0), (20, 15), (0, 15), (0, 0)],
}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--runs', type=int, default=150)
    ap.add_argument('--seed', type=int, default=1)
    ap.add_argument('--out', default='results.json')
    ap.add_argument('--scen', nargs='*', default=list(SCENARIOS))
    ap.add_argument('--mount', nargs='*', default=['hub', 'fixed'])
    ap.add_argument('--therm', type=float, default=0.02, help='thermal bias ramp sigma, deg/s per 100 s')
    ap.add_argument('--enc_nl', type=float, default=0.5, help='encoder nonlinearity peak, deg')
    a = ap.parse_args()
    paths = {k: build_path(v) for k, v in PATHS.items()}
    paths['curve_ellipse'] = build_curve()
    res = {}
    for sk in a.scen:
        sc = SCENARIOS[sk]
        for mount in a.mount:
            for pk, path in paths.items():
                rng = np.random.default_rng([a.seed, list(SCENARIOS).index(sk), ['hub', 'fixed'].index(mount),
                                            list(PATHS).index(pk)])
                rows = []
                for _ in range(a.runs):
                    est, tru = simulate(path, sc, mount, rng, therm=a.therm * DEG, enc_nl=a.enc_nl)
                    rows.append(line_metrics(est, tru) if pk.startswith('line') else loop_metrics(est, tru))
                res[f'{sk}|{mount}|{pk}'] = summarize(rows)
                print(f'{sk:11s} {mount:5s} {pk:10s} done', flush=True)
    with open(a.out, 'w') as f:
        json.dump(res, f, indent=1)


if __name__ == '__main__':
    main()
