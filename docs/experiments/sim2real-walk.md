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

## Round 2: IMU filter, timing, bumps, walking turns

New training errors (`--sim2real`): `--imu-filter-gain 0.02 0.3` (the policy's gravity comes from a complementary
filter: gyro-propagated, pulled toward the accelerometer, which feels every footstep jolt), `--latency-jitter-ms 10`
(each step's commands up to 10 ms later than the robot's base delay, never out of order), `--stale-reads 0.05`
(a step repeats the previous sensor reading), and `--floor-bumps 5` (40 boxes 1–5 mm high round the start, cloned
with the home scene; per-robot layouts as global colliders froze GPU PhysX at 1024 robots). Two new rewards:
`--walk-turn-weight` (gait-averaged yaw rate vs a walking turn command, 0.15 rad/s scale) and `--drift-wide-weight`
(gait-averaged sideways speed, 3 cm/s scale). The stress test gains IMU-filter, jitter and missed-read groups and a
`--bumps` floor (150 boxes, rug removed so the route crosses them).

- `s2r_c`: from `s2r_b`, new errors, 800 iterations.
- `s2r_d`: as `s2r_c` plus `--walk-turn-weight 2`.
- `s2r_e`: from `s2r_d`, plus `--drift-wide-weight 3`, mirrored bump layout, delay 0–50 ms, motors ×0.65–1.1.

| | `paw-stride-v1` | `s2r_b` | `s2r_c` | `s2r_d` | `s2r_e` |
| --- | --- | --- | --- | --- | --- |
| Walk-turn 0.08 m/s, 14.3 °/s command (L / R) | 11.4 / −9.5 | 3.0 / −2.1 | 1.9 / −1.0 | 11.9 / −11.0 | 6.5 / −3.9 |
| Walk-turn 0.17 m/s, 17.2 °/s | 12.7 | 4.2 | 2.7 | 16.1 | 13.7 |
| Straight 13 s, sideways | +70 mm | +195 | +365 | +376 | +142 |
| Stride / speed / roll | 93 mm / 0.169 / ±3.0° | 100 / 0.181 / ±4.5° | 103 / 0.187 / ±4.7° | 100 / 0.181 / ±5.1° | 93 / 0.170 / ±5.6° |
| Stress: IMU filter gain 0.3 (standing of 16) | 10 | 3 | 16 | 16 | 16 |
| Stress: delay 50 / 60 ms | 16 / 0 | 16 / 16 | 15 / 0 | 16 / 12 | 0 / 0 |
| Stress: motors ×0.6 | 16 | 16 | 14 | 1 | 16 |
| Stress: combined moderate / + IMU and timing | 14 / 9 | 14 / 16 | 14 / 13 | 16 / 14 | 10 / 10 |

5 mm bumps cost every policy little (the 6 mm rug edge is harder). A fast IMU attitude estimate (gain ≥ 0.3, i.e.
mostly accelerometer) knocked over the policies not trained with one when they stepped off the rug: the robot needs an
IMU with proper fusion (or a slow filter), and `s2r_c` onward tolerate it anyway. The walk-turn reward restored
walking turns (`s2r_d`) but turns under ~6 °/s are still mostly ignored. `s2r_e` fixed the sideways drift and the weak
motors but lost delay tolerance (even inside its training range), walking turns and stride length: not used.

`s2r_d` is now the walk: [`policies/paw-stride-v2`](../../policies/paw-stride-v2/README.md), with its own turn-in-place
table ([`controls/turn_rate_stride_v2.py`](../../controls/turn_rate_stride_v2.py)).
