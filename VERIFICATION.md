# Prototype verification scope

The old release passed its original checksum check before migration. Hardware results from that release do not apply here.

## Mechanics

OpenSCAD generated six STL definitions. The deck's original hole grid touched strap slots tangentially and failed mesh validation. The revised pattern passed positive volume, watertightness and single-body checks. The 232 × 152 mm deck and the horn, ear and shaft datums require physical fit checks.

`python3 cad/check.py` checks front and rear left assemblies at three values per axis, including home and both limits (54 poses). The right assemblies mirror the left. No intersecting volume above 0.1 mm³ was detected among the sampled parts and simplified cases. This is a discrete grid, with no cross-leg, screw, horn, wire, payload or ear collision verification. There is no strength certification for the replacement parts.

## Motion

`make sim` loads the controller's gait functions and runs nine three-second MuJoCo cases. The model assumes 1.672 kg total, a level floor, approximate mass distribution, simplified foot contact and guessed servo gains. Its 6 V motor envelope uses 1.079 N·m stall and 7.48 rad/s no-load speed. These are limits, not continuous ratings.

| Mode | Forward displacement mm | Lateral displacement mm | Yaw ° | Peak N·m |
|---|---:|---:|---:|---:|
| Stand | −2.8 | 0 | 0 | 0.330 |
| Walk | 134.0 | 5.1 | −0.7 | 0.942 |
| Reverse | −184.1 | 5.2 | −0.9 | 1.052 |
| Left turn | −38.5 | 19.7 | 34.3 | 0.953 |
| Right turn | −30.9 | −15.8 | −36.1 | 0.963 |
| Side left | −28.6 | 93.3 | 5.2 | 1.030 |
| Side right | −35.8 | −87.9 | −7.8 | 1.023 |
| Lean left | −2.8 | 0.4 | 0.1 | 0.421 |
| Lean right | −2.8 | −0.4 | −0.1 | 0.421 |

The old cadence reached modeled stall during forward motion. The revised gait still has little torque margin, especially in reverse and side steps. Turning also produces translation. Keep the frame supported until current, temperature, tracking error and deflection have been measured. Refit the model using measured masses and actuator response before assessing walking performance.

## Electronics

`make test` checks CRC-16, parser recovery, bounds, sequence and clock wrap, locked boot, range filtering, single-channel jog, late frames, stop and IMU failure. A separate host-only copy enables the calibrated path for simulated UART arming, direction, loss of detection, duplicate packets, expiry and restart checks. The physical firmware stays locked.

No robot was flashed or energized. Verify oscillator and pulse widths, OE startup, regulator headroom and cooling, servo logic thresholds, ADC accuracy, camera orientation, detector accuracy, Wi-Fi, OTA recovery, maximum frame interval and link-loss timing on the actual boards. Also measure watchdog behavior during an I²C fault and loss of power to either MCU.
