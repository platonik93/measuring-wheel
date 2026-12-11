#!/usr/bin/env python3
"""
Wheel logger binary format (shared with firmware/wheel_logger/wheel_logger.ino) + decoder.

All records are little-endian, packed, and start with a 1-byte type.

  HDR  0xA0  <B 4s H B H H B H I f>   magic 'WHL1', version, mode(0 hub,1 frame), odr_hz,
                                      gyro_fs_dps, accel_fs_g, enc_hz, rtc_unix, ts_lsb_us
  FIFO 0x01  <B B Q> + n*7 bytes      nwords, esp_us at end of read, then raw ISM330DHCX FIFO words
                                      (tag byte + 6 data bytes each)
  ENC  0x02  <B Q 3s>                 esp_us, raw 24-bit MT6701 SSI frame, MSB first
  SYNC 0x03  <B Q Q I>                esp_us before, esp_us after, IMU TIMESTAMP register (25 us LSB)
  MARK 0x04  <B Q B B>                esp_us, source (1 button, 2 BLE), code
  STAT 0x05  <B Q I H H H B>          esp_us, ring overflow bytes, max FIFO words, enc CRC errors,
                                      enc all-zero frames, IMU FIFO overrun flag

MT6701 SSI frame (24 bits, MSB first): D[13:0] angle | Mg[3:0] status | CRC[5:0]
CRC-6: polynomial x^6 + x + 1 over the 18-bit D+Mg payload, MSB first, init 0
(init is not stated in the datasheet; decode() reports the pass rate so a wrong guess shows).
"""
import struct
import numpy as np

REC_HDR, REC_FIFO, REC_ENC, REC_SYNC, REC_MARK, REC_STAT = 0xA0, 0x01, 0x02, 0x03, 0x04, 0x05
F_HDR, F_FIFO, F_ENC, F_SYNC, F_MARK, F_STAT = '<B4sHBHHBHIf', '<BBQ', '<BQ3s', '<BQQI', '<BQBB', '<BQIHHHB'
SIZE = {t: struct.calcsize(f) for t, f in [(REC_HDR, F_HDR), (REC_FIFO, F_FIFO), (REC_ENC, F_ENC),
                                           (REC_SYNC, F_SYNC), (REC_MARK, F_MARK), (REC_STAT, F_STAT)]}
TAG_GYRO, TAG_ACC, TAG_TEMP, TAG_TS = 1, 2, 3, 4
G = 9.80665
GYRO_LSB = {125: 4.375e-3, 250: 8.75e-3, 500: 17.5e-3, 1000: 35e-3, 2000: 70e-3, 4000: 140e-3}   # dps/LSB
ACC_LSB = {2: 0.061e-3, 4: 0.122e-3, 8: 0.244e-3, 16: 0.488e-3}                                 # g/LSB


def crc6(payload18):
    crc = 0
    for i in range(17, -1, -1):
        fb = ((payload18 >> i) & 1) ^ ((crc >> 5) & 1)
        crc = (crc << 1) & 0x3F
        if fb:
            crc ^= 0x03
    return crc


def enc_frame(code14, mg=0):
    p = ((code14 & 0x3FFF) << 4) | (mg & 0xF)
    return (p << 6) | crc6(p)


def _tag(sensor, cnt):
    t = (sensor << 3) | ((cnt & 3) << 1)
    return t | (bin(t).count('1') & 1)


# ------------------------------------------------------------------ writer (synthetic logs / tests)
def write_bin(path, mode, t_imu_us, gyro_rad, acc_ms2, imu_ts, enc_t_us, enc_phi, temp_c=None,
              odr=833, gyro_fs=2000, acc_fs=4, enc_hz=1000, fifo_period_us=5000, sync_period_us=100000,
              marks=(), mg=None):
    """Write a log in the firmware's format. t_imu_us: ESP-clock time each IMU sample was taken,
    imu_ts: the IMU's own 25 us tick counter at each sample. Encoder angles in rad."""
    out = bytearray(struct.pack(F_HDR, REC_HDR, b'WHL1', 1, mode, odr, gyro_fs, acc_fs, enc_hz, 0, 25.0))
    gl = GYRO_LSB[gyro_fs] * np.pi / 180
    al = ACC_LSB[acc_fs] * G
    gq = np.clip(np.round(gyro_rad / gl), -32768, 32767).astype('<i2')
    aq = np.clip(np.round(acc_ms2 / al), -32768, 32767).astype('<i2')
    words = []                                   # (esp time the word is available, 7 bytes)
    for k in range(len(t_imu_us)):
        c = k & 3
        words.append((t_imu_us[k], bytes([_tag(TAG_TS, c)]) + struct.pack('<IH', int(imu_ts[k]) & 0xFFFFFFFF, 0)))
        words.append((t_imu_us[k], bytes([_tag(TAG_GYRO, c)]) + gq[k].tobytes()))
        words.append((t_imu_us[k], bytes([_tag(TAG_ACC, c)]) + aq[k].tobytes()))
        if temp_c is not None and k % 16 == 0:
            words.append((t_imu_us[k], bytes([_tag(TAG_TEMP, c)]) +
                          struct.pack('<hI', int(round((temp_c[k] - 25) * 256)), 0)))
    # encoder records
    code = np.round(np.mod(enc_phi, 2 * np.pi) / (2 * np.pi) * 16384).astype(int) % 16384
    events = []
    for i, (te, cd) in enumerate(zip(enc_t_us, code)):
        raw = enc_frame(int(cd), 0 if mg is None else int(mg[i]))
        events.append((te, struct.pack(F_ENC, REC_ENC, int(te), raw.to_bytes(3, 'big'))))
    # FIFO reads every fifo_period_us, sync every sync_period_us
    t0, t1 = int(min(t_imu_us[0], enc_t_us[0])), int(max(t_imu_us[-1], enc_t_us[-1])) + fifo_period_us
    wi = 0
    ts_lin = np.polyfit(t_imu_us, imu_ts, 1)
    for tr in range(t0 + fifo_period_us, t1, fifo_period_us):
        chunk = []
        while wi < len(words) and words[wi][0] <= tr:
            chunk.append(words[wi][1]); wi += 1
        for j in range(0, len(chunk), 36):
            part = chunk[j:j + 36]
            events.append((tr, struct.pack(F_FIFO, REC_FIFO, len(part), tr) + b''.join(part)))
        if (tr - t0) % sync_period_us < fifo_period_us:
            events.append((tr, struct.pack(F_SYNC, REC_SYNC, tr - 20, tr + 20, int(np.polyval(ts_lin, tr)) & 0xFFFFFFFF)))
    for tm, src, code_ in marks:
        events.append((tm, struct.pack(F_MARK, REC_MARK, int(tm), src, code_)))
    events.sort(key=lambda e: e[0])
    for _, b in events:
        out += b
    with open(path, 'wb') as f:
        f.write(out)


# ------------------------------------------------------------------ decoder
def decode(path):
    buf = open(path, 'rb').read()
    p, hdr = 0, None
    fifo_words, enc_t, enc_raw, syncs, marks, stats = [], [], [], [], [], []
    while p < len(buf):
        t = buf[p]
        if t not in SIZE:
            raise ValueError(f'unknown record type 0x{t:02x} at byte {p}')
        if t == REC_HDR:
            hdr = struct.unpack_from(F_HDR, buf, p); p += SIZE[t]
        elif t == REC_FIFO:
            _, n, tus = struct.unpack_from(F_FIFO, buf, p); p += SIZE[t]
            for j in range(n):
                fifo_words.append(buf[p + 7 * j:p + 7 * j + 7])
            p += 7 * n
        elif t == REC_ENC:
            _, tus, raw = struct.unpack_from(F_ENC, buf, p); p += SIZE[t]
            enc_t.append(tus); enc_raw.append(int.from_bytes(raw, 'big'))
        elif t == REC_SYNC:
            _, a, b, ts = struct.unpack_from(F_SYNC, buf, p); p += SIZE[t]
            syncs.append((0.5 * (a + b), ts, b - a))
        elif t == REC_MARK:
            _, tus, src, code = struct.unpack_from(F_MARK, buf, p); p += SIZE[t]
            marks.append((tus * 1e-6, src, code))
        elif t == REC_STAT:
            stats.append(struct.unpack_from(F_STAT, buf, p)[1:]); p += SIZE[t]
    if hdr is None:
        raise ValueError('no header record')
    _, magic, ver, mode, odr, gfs, afs, enc_hz, rtc, ts_lsb = hdr

    # --- FIFO words -> samples. Words of one output-data-rate slot share TAG_CNT.
    slots, cur, cur_cnt = [], None, None
    temps = []
    for w in fifo_words:
        sensor, cnt = w[0] >> 3, (w[0] >> 1) & 3
        if sensor == TAG_TEMP:
            temps.append((len(slots), struct.unpack('<h', w[1:3])[0] / 256 + 25)); continue
        if cur is None or cnt != cur_cnt or sensor in cur:
            if cur is not None:
                slots.append(cur)
            cur, cur_cnt = {}, cnt
        if sensor == TAG_TS:
            cur[TAG_TS] = struct.unpack('<I', w[1:5])[0]
        elif sensor in (TAG_GYRO, TAG_ACC):
            cur[sensor] = np.frombuffer(w[1:7], '<i2').astype(float)
    if cur:
        slots.append(cur)
    keep = [s for s in slots if TAG_GYRO in s and TAG_ACC in s]
    gyro = np.array([s[TAG_GYRO] for s in keep]) * GYRO_LSB[gfs] * np.pi / 180
    acc = np.array([s[TAG_ACC] for s in keep]) * ACC_LSB[afs] * G
    ts = np.array([s.get(TAG_TS, np.nan) for s in keep], float)
    idx = np.arange(len(ts))
    good = ~np.isnan(ts)
    ts = np.interp(idx, idx[good], np.unwrap(ts[good], period=2 ** 32))   # fill any missing stamps

    # --- IMU tick -> ESP microseconds (linear fit over SYNC records)
    sy = np.array(syncs)
    sync_ts = np.unwrap(sy[:, 1], period=2 ** 32)
    A = np.vstack([sync_ts, np.ones(len(sy))]).T
    (b, a), *_ = np.linalg.lstsq(A, sy[:, 0], rcond=None)
    t_imu = (b * ts + a) * 1e-6
    sync_resid_us = sy[:, 0] - (b * sync_ts + a)

    # --- encoder
    raw = np.array(enc_raw, dtype=np.int64)
    code = raw >> 10
    mg = (raw >> 6) & 0xF
    crc_ok = np.array([crc6(int(r >> 6)) == (r & 0x3F) for r in raw])
    zero = raw == 0
    valid = crc_ok & ~zero & ((mg & 0x8) == 0)
    et = np.array(enc_t, float)[valid] * 1e-6
    ephi = np.unwrap(code[valid] * 2 * np.pi / 16384)
    if mode == 1:
        ephi = -ephi            # frame mode: magnet spins, chip still -> opposite sign
    if len(et) == 0:                      # no usable encoder frames: keep IMU data, flag it
        et, ephi = np.array([t_imu[0], t_imu[-1]]), np.full(2, np.nan)
    phi_at_imu = np.interp(t_imu, et, ephi)
    return dict(mode=('hub', 'frame')[mode], odr=odr, t=t_imu, gyro=gyro, acc=acc, phi=phi_at_imu,
                enc_t=et, enc_phi=ephi, temps=temps, marks=marks, stats=stats,
                diag=dict(n_imu=len(t_imu), n_enc=len(raw), enc_crc_pass=float(crc_ok.mean()) if len(raw) else 0,
                          enc_zero=int(zero.sum()), enc_mg_flags=int(((mg & 0xB) != 0).sum()),
                          imu_clock_ppm=(b / ts_lsb - 1) * 1e6 if ts_lsb else 0.0,
                          sync_resid_us_max=float(np.abs(sync_resid_us).max()),
                          imu_gaps=int((np.diff(t_imu) > 1.5 / odr).sum())))


if __name__ == '__main__':
    import sys, json
    d = decode(sys.argv[1])
    print(json.dumps(d['diag'], indent=1))
