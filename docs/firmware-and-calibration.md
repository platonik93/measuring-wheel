# Measuring-wheel prototype: logger firmware + calibration tools

```
firmware/wheel_logger/wheel_logger.ino   ESP32-S3 raw logger (SD, IMU FIFO, MT6701 SSI, BLE, button, RTC)
tools/wheel_log.py                       binary log format (shared with firmware) + decoder
tools/wheel_cal.py                       the four calibrations -> cal.json
tools/validate_cal.py                    end-to-end test of decoder + calibrations against wheel_mc.py
wheel_mc.py                              Monte Carlo field-accuracy model (set R0 = 0.10 for the 200 mm wheel)
```

## Firmware

Arduino IDE 2.x or arduino-cli, board **Adafruit Feather ESP32-S3 No PSRAM**, Arduino-ESP32 core 3.x,
library **NimBLE-Arduino 2.x** (h2zero). Not yet compiled: check the first build for API differences
(NimBLE 1.x callback signatures, `rgbLedWrite` on core 2.x).

- Long-press the D12 button (1 s): start/stop logging. Short press: corner mark (wheel at rest).
- Phone: any BLE app (nRF Connect works) connects to `WheelLogger`. Write ASCII to the control
  characteristic `...0002...`: `S` start, `X` stop, `M` mark, `H` hub mode, `F` frame mode,
  `T1765400000` set the RTC (unix seconds). The status characteristic `...0003...` notifies once a second:
  `LOG HUB SD:OK IMU:OK MAG:OK t=42s ovf=0 /RUN0007.BIN`.
- Set the mode (`H`/`F`) every time you swap the puck. Frame mode flips the encoder sign in the decoder.
- LED: blue idle, green logging, red if SD, IMU or encoder (CRC, stuck-low, magnet field) is not OK.
- MT6701: MODE pin is not documented in our datasheet copy. If the status says `MAG:ERR` with the
  magnet in place, check how the breakout straps MODE (high is reported to select SSI/I2C).

Each run is `/RUNnnnn.BIN`. Check one with `python3 tools/wheel_log.py RUN0001.BIN`. It prints encoder CRC pass
rate, stuck-low frames, IMU clock error and gaps. `ovf` > 0 or `imu_gaps` > 0 means samples were lost.

## Calibration (once per mode; redo after any mechanical change)

Run each procedure as its own log, then:

```
python3 tools/wheel_cal.py free_spin RUN0001.BIN      # C1
python3 tools/wheel_cal.py pivots    RUN0002.BIN      # C2
python3 tools/wheel_cal.py two_face  RUN0003.BIN      # C3 (needs C1 first in hub mode)
python3 tools/wheel_cal.py radius    RUN0004.BIN --surface pavement   # C4, once per surface
```

Results accumulate in `cal.json`, separately for hub and frame mode.

| Step | What you do | What it measures | Validated residual (12 random devices) |
|---|---|---|---|
| C1 free spin | Lift the wheel, hold the frame still. Rest 2 s, spin hard, let it coast to a stop, rest 2 s, then the same spinning the other way | Encoder harmonic table, spin-axis gyro scale, axle-misalignment spin leak, IMU radial offset, accel bias, coarse encoder-to-IMU phase | hub: encoder 0.005° (from 0.46°), leak 0.0002°, radial offset 0.01 mm. frame: encoder 0.044° |
| C2 pivots | 4 full 360° pivots about the instrumented wheel, 1.5 s rest between. Hub mode: roll the wheel about a quarter turn between pivots | Gyro scale of the heading axes | 0.02% |
| C3 two-face | Rest 3 s, pivot 180° about the instrumented wheel, rest 3 s, pivot back, rest 3 s | Pitch zero (hub: encoder-to-IMU phase; frame: mount pitch) and roll zero | hub 0.011°, frame 0.001° |
| C4 radius | Roll a taped 10.000 m line 3 times, 2 s rest on each mark | Effective rolling radius for that surface | 0.014% |

Notes from validation:
- In hub mode, C1 uses the spin-axis gyro as the angle reference. A puck that is out of balance makes
  the lifted wheel speed up and slow down once per turn, which a "smooth coast" fit would misread as
  encoder error. Frame mode has no spinning gyro, so it fits a smooth coast above 15 rad/s. Spin the
  wheel hard and keep it balanced.
- C2 uses only the gyro: a full pivot is exactly 2π whatever the slope, so the accelerometer's own scale
  errors can't leak in.
- C3 in hub mode corrects for accel bias and x/z accel scale ratio from C1. Without that, the result
  was off by about 0.1°, which is 17 cm of elevation error per 100 m.

## Field accuracy with these calibration residuals (wheel_mc, R0 = 0.10 m, hard surface, 95% bounds)

| | 100 m line: distance / sideways / elevation | 20×15 rectangle: perimeter / area after closure | 63 m curve: area after closure |
|---|---|---|---|
| Hub, rolling bias | 0.031% / 12 cm / 4.8 cm | 0.029% / 0.059% | 0.064% |
| Hub, stop-only bias | 0.031% / 14 cm / 4.8 cm | 0.029% / 0.059% | 0.070% |
| Frame | 0.031% / 89 cm / 25 cm | 0.029% / 0.060% | 0.120% |

The model doesn't include grass, slip bias between surfaces, or real handle sway. The hub-vs-frame
test on the taped course is still the real answer.

## Format

See the docstring at the top of `tools/wheel_log.py`. The firmware structs in `wheel_logger.ino` must
match it byte for byte (there is a `static_assert` on the sizes).
