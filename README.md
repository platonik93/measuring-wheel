# Measuring wheel: an open Moasure 2 alternative

A design study and prototype plan for a measuring device that beats the Moasure 2 PRO
(±0.3% linear, ±1% area, US$899) on price and accuracy. It was worked out in a
Claude ↔ Gemini cross-review.

**Where it landed:** a two-wheel frame with a hinged handle and one removable electronics puck
(ESP32-S3, ISM330DHCX IMU, MT6701 magnetic encoder, microSD). Distance comes from the wheel encoder
(no double integration), heading from the gyro, slope from gravity. One-time calibrations and closing
the loop do the heavy lifting. The puck mounts either in the wheel hub (IMU spins with the wheel, so
gyro and accel bias get averaged out) or on the frame, so the two can be compared on the same course.

## Contents

| Path | What it is |
|---|---|
| `docs/build-sheet.html` | Prototype build sheet: dimensioned drawing, hub/frame swap, BOM (~US$183), printed parts, wiring, test plan. Open in a browser. |
| `docs/design-notes.md` | Decisions and numbers from each review round, including what was wrong and corrected |
| `docs/firmware-and-calibration.md` | How to flash, log, and run the four calibrations |
| `firmware/wheel_logger/` | ESP32-S3 Arduino sketch (not yet compiled) |
| `tools/` | Log decoder, calibration routines, end-to-end validation |
| `sim/` | Monte Carlo accuracy model (`wheel_mc.py`) and the estimator comparisons, with saved results |
| `hardware/puck_pcb_v0.circuit.tsx` | Early tscircuit schematic of a custom 4-IMU puck PCB (placeholder footprints; superseded by the dev-board build) |

## Quick start

```
pip install numpy scipy
python3 sim/wheel_mc.py --runs 100            # field-accuracy model (set R0 = 0.10 in the file for the 200 mm wheel)
python3 tools/validate_cal.py --trials 12     # calibration pipeline vs the model
python3 tools/wheel_log.py RUN0001.BIN        # health check of a real log
```
