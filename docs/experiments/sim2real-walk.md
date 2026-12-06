# Sim-to-real fine-tune of the walk policy (December 2026)

Simulation only. Goal: a walk policy that keeps working with the errors a hand-built robot adds, without walking worse.

## What training now models (`--sim2real`)

Training already randomized friction, torso mass and center of mass, joint friction, firmware P gain (2400–4000),
supply voltage, sensor noise, pushes and a 0-or-20 ms delay. `--sim2real` adds, per robot at reset:

| Error | Range used | How |
| --- | --- | --- |
| Joint zero (calibration) | ±2.5° per joint | Policy sees angle + offset; motor holds target − offset |
| IMU mounting tilt | up to 3° | Gravity and gyro rotated |
| Gyro bias | ±0.05 rad/s per axis | Added to the gyro input |
| Motor-command delay | 0–40 ms, 2 ms steps | Replaces the 0-or-20 ms delay |
| Motor strength | ×0.75–1.1 per motor | Torque and stall torque (motor spread, unmeasured XC330) |
| Firmware P gain | 2000–4800 | Widened from 2400–4000 |

Gear backlash is not modelled: the X330 encoder is on the output shaft, and at the motor's speed the slack closes in
under one 2 ms physics step, so it shows up as a sub-degree position error, which the joint-zero errors cover.
With every error at zero the environment is unchanged (the deploy walk replay still matches to 2e-5).

## Stress test (`scripts/stress_test.py`)

One launch, 49 groups of 16 robots on the same home-scene route (walk 0.17 m/s onto the 6 mm rug, turn 90°, walk off
its edge, stop). Each group gets one error at one size; the combined groups get several at once:

- mild: 10 ms, ±1° zeros, 1° IMU, ×0.95 motors, friction 0.8, +30 g
- moderate: 20 ms, ±2°, 2°, gyro 0.03, ×0.85, P 2400, 4.7 V, friction 0.6, +60 g
- harsh: 30 ms, ±3°, 3°, gyro 0.05, ×0.75, P 2000, 4.5 V, friction 0.45, +100 g, 2× noise

Robots standing at the end (of 16):

| Group | `paw-stride-v1` | `s2r_a` | `s2r_b` |
| --- | --- | --- | --- |
| Ideal robot | 16 | 16 | 16 |
| Delay 50 / 60 ms | 16 / 1 | 16 / 16 | 16 / 16 |
| Joint zeros ±4° / ±5° | 15 / 15 | 16 / 16 | 16 / 16 |
| IMU tilt up to 8°, motors down to ×0.6, P 1600–6400, 3.8 V, friction 0.2, +200 g | all 16 (P 1600: 15) | 16 | 16 |
| Gyro bias 0.2 rad/s | 16 | 16 | 14 |
| Push while walking 0.4 / 0.5 / 0.6 m/s | 14 / 12 / 7 | 14 / 12 / 8 | 14 / 12 / 9 |
| Combined mild / moderate / harsh | 16 / 13 / 0 | 16 / 15 / 3 | 16 / 16 / 3 |

Full tables (speed, turn error, drift) are produced by the script; `harsh` robots fall within 1–2 s and are not yet
covered (each of its errors alone is).

## Runs

- `s2r_a`: from `paw-stride-v1`, its exact `stride_e` settings plus the errors above, 1000 iterations.
- `s2r_b`: from `s2r_a`, plus `--yaw-tolerance 0.1` (yaw reward scale 0.2 → 0.1 rad/s), 600 iterations.

## Gait checks (ideal robot)

| | `paw-stride-v1` | `s2r_a` | `s2r_b` |
| --- | --- | --- | --- |
| Same-foot stride | 93 mm | 97 mm | 100 mm |
| Speed (0.17 commanded) | 0.169 | 0.175 | 0.181 |
| Side-to-side roll | ±3.0° | ±4.1° | ±4.5° |
| Straight 13 s, 10 of 10 | +70 mm sideways, −0.9° | +191 mm, +1.1° | +195 mm, +4.9° |
| Turn by 45 / 90 / −90° | 43.7 / 86.1 / −86.2 | 40.9 / 88.3 / −88.9 | 47.9 / 87.6 / −87.8 |
| Turn in place, 0.3 rad/s command | 31 / −31 °/s | 27 / −30 | 35 / −38 |
| Walk while turning (0.08 m/s, 14 °/s) | 11.7 / −9.8 °/s | 1.7 / −2.2 | 2.8 / −1.9 |

## Open problem: turning while walking

`paw-stride-v1` already tracked walking turns poorly except at large commands (12.6 °/s for 17 °/s, 4.2 for 11.5,
1.9 for 5.7). The sim-to-real runs drop them almost entirely. The yaw reward `exp(-((rate − command)/0.2)^2)` pays a
robot that ignores a 0.2 rad/s walking turn 37% of the term while foot-twist and yaw-acceleration penalties push
against turning; tightening the scale to 0.1 (`s2r_b`) improved heading hold but not walking turns. Turning by an
angle and turning in place, which the deploy runtime uses for steering, are unaffected. The same weakness to small
yaw commands explains the larger straight-line drift.
