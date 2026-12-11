# Design notes (Claude ↔ Gemini review log)

All accuracy figures are 95% bounds from `sim/wheel_mc.py` unless stated. They come from simulation, not
hardware.

## 1. Why not a Moasure clone
Moasure double-integrates acceleration, so its error grows with time in motion. Its own docs say
"error increases with time, not distance", and it asks for a pause every 6–8 s. Specs: 2 PRO ±0.3% linear,
±0.5% perimeter, ±1% area, ±0.3% elevation, US$899.

## 2. Options considered
- **4-IMU custom PCB** (`hardware/`): the hardware is the easy 20%; drift needs stop detection, a
  Kalman filter and calibration.
- **Better IMUs** (Murata SCH16T, Epson M-G370, ADI ADIS16505): $85 to $900+ each, still integrating.
- **RTK GNSS** (SparkFun RTK Postcard ×2 with ESP-NOW corrections): about 2 cm outdoors, no indoor use, poor under trees.
- **Laser + IMU "pocket total station"**: about 1 cm at 10 m after calibration (revised up from 4 mm),
  needs line of sight and a camera viewfinder.
- **Wheel with the IMU in the hub (Gemini's idea)**: the wheel encoder removes double integration, and
  the spinning IMU averages out bias. **Chosen.**

## 3. Corrections made along the way
- A single-wheel fork can't measure slope (handle angle mixes in). Fixed with a two-wheel frame and hinged handle.
- Keep the encoder. Gravity-only wheel angle loses slope and suffers centripetal distortion.
- Carouseling only works while rolling. Corner pivots need a bias reading taken at the stop.
- Round 1 blamed handle sway for the hub's corner error. Gemini found the main cause was spin leak
  (axle misalignment) mixed into the rolling bias estimate. Sway is a smaller second cause. It is also
  what breaks Gemini's proposed bias + leak regression (437 cm p95 with sway, 14.6 cm without).
- New coupling: encoder harmonic error × spin leak → steady heading drift (73 cm per 100 m). Fixed by
  calibrating the encoder harmonics and the leak (now 12–14 cm).
- Hardware review: SD card alone on SPI2, IMU on SPI3, encoder bit-banged; stainless 8 mm ground
  axle; Feather SKU #5323, not #5885 (the w.FL antenna variant).
- MT6701 datasheet: CLK idles high (not SPI mode 1), the sampling edge is ambiguous, the MODE level and
  CRC init are not documented. The driver and decoder are written to cope.

## 4. Simulated results
| | Hub | Frame | Moasure 2 PRO |
|---|---|---|---|
| Distance, 100 m | 0.031% | 0.031% | ±0.3% |
| Area, rectangle after loop closure | 0.06% | 0.06% | ±1% |
| Elevation, open 100 m line | 4.8 cm | 25 cm | ±0.3% (30 cm) |
| Sideways drift, 100 m straight | 12–14 cm | 89 cm | n/a |

On grass the earlier rounds gave about 0.3% distance (≈ Moasure, ≈ Plott Carta's claimed ±0.2%), driven by
wheel slip and radius calibration. Real handle sway, slip between surfaces, and mechanical play are the
unknowns. That's what the hub-vs-frame A/B test on a taped 20 × 15 m course settles.

## 5. Open items
- Firmware not yet compiled (NimBLE 2.x API, Arduino-ESP32 3.x assumed).
- MT6701 MODE pin level and CRC init value to confirm on the bench.
- Patents: Moasure (3D Technologies Ltd) and Leica (point-to-point) need a freedom-to-operate search before any commercial use.
