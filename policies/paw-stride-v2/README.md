# Paw stride v2 (sim-to-real fine-tune of `paw-stride-v1`)

Research checkpoint, **simulation only, not run on hardware**. Run `s2r_d` on `v2_direct_paw`, 0.55 s gait cycle, same
inputs and outputs as [`paw-stride-v1`](../paw-stride-v1/README.md) (the deploy runtime is unchanged).

Trained from `paw-stride-v1` in three stages (`s2r_a` → `s2r_b` → `s2r_d`, 2400 iterations in all) with the errors a
hand-built robot adds, drawn per robot at reset: joint zeros ±2.5°, IMU mounting tilt up to 3°, gyro bias 0.05 rad/s,
motor-command delay 0–40 ms plus up to 10 ms jitter, 5% missed sensor reads, motor strength ×0.75–1.1, firmware P gain
2000–4800, an IMU tilt estimate from a complementary filter (gain 0.02–0.3, so footstep jolts reach it) and floor
bumps up to 5 mm. A walking-turn reward restored turning while walking. Details and the runs that were not used:
[sim-to-real report](../../docs/experiments/sim2real-walk.md).

| Measure (ideal robot) | `paw-stride-v1` | `paw-stride-v2` |
|---|---|---|
| Same-foot stride, from contacts | 93 mm | 100 mm |
| Speed (0.17 commanded) | 0.169 m/s | 0.181 m/s |
| Side-to-side roll | ±3.0° | ±5.1° |
| Straight 13 s, 10 of 10 survived | +70 mm sideways | +376 mm (+298 to +418), +5° heading |
| 45 / 90 / −90° turns | 43.7 / 86.1 / −86.2° | 44.7 / 90.0 / −88.4° |
| Walk while turning, 0.08 m/s at 14.3°/s | 11.4 / −9.5°/s | 11.9 / −11.0°/s |
| Walk while turning, 0.17 m/s at 17.2°/s | 12.7°/s | 16.1°/s |

Stress test (`scripts/stress_test.py`, 16 robots per group, walk onto the 6 mm rug, turn 90°, walk off its edge):

| Robots standing (of 16) | `paw-stride-v1` | `paw-stride-v2` |
|---|---|---|
| IMU tilt estimate gain 0.3 / 1.0 (mostly accelerometer) | 10 / 0 | 16 / 16 |
| Delay 50 / 60 ms | 16 / 0 | 16 / 12 |
| Combined moderate (20 ms, ±2° zeros, 2° IMU, gyro bias 0.03, ×0.85 motors, P 2400, 4.7 V, friction 0.6, +60 g) | 14 | 16 |
| Combined moderate + IMU filter, jitter and missed reads | 9 | 14 |
| Combined harsh | 0 | 0 |
| Motors ×0.6 (below the trained ×0.75) | 16 | 1 |

Known weaknesses: it crabs sideways on straight walks (about 3 cm/s, +376 mm in 13 s), rolls more than `paw-stride-v1`, ignores walking turns under about 6°/s, and has little margin past the
trained delay and motor ranges. `paw-stride-v1` stays in `policies/` and in the deploy bundles as a fallback.

- **Pushes while walking** (sudden speed change, directions spread over 16 robots): of 0.3 / 0.4 / 0.5 / 0.6 m/s:
  16 / 13 / 12 / 7 stayed up (`paw-stride-v1`: 16 / 14 / 12 / 6).
- **Turning in place has a dead zone.** Commands of 0.16 / 0.20 / 0.25 / 0.30 / 0.40 rad/s gave 0.080 / 0.159 / 0.274 /
  0.397 / 0.636 left and 0.037 / 0.111 / 0.233 / 0.396 / 0.734 right; ±0.12 and below barely turn.
  [`controls/turn_rate_stride_v2.py`](../../controls/turn_rate_stride_v2.py) inverts the measured map: wanted 0.17 /
  0.30 / 0.50 rad/s gave 0.170 / 0.300 / 0.503 left and 0.167 / 0.291 / 0.518 right. The slowest turns it can give
  are 0.08 rad/s left and 0.04 right. Turning by a set angle is not affected.
- **Deploy:** exported to `deploy/bundles/paw-stride-v2` and used as the runtime's walk; the walk replay matches the
  training environment (largest difference: input 2e-5, action 4e-5, joint target 6e-6).

```bash
SNU_GOM_MODEL=v2_direct_paw "$SNU_GOM_PYTHON" scripts/play.py --checkpoint policies/paw-stride-v2/model.pt --seconds 13 --episodes 10 --headless
```
