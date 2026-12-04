# Paw stride v1 (0.17 m/s, even 93 mm strides)

Research checkpoint, **simulation only, not run on hardware**. Run `stride_e` on `v2_direct_paw` (curved paw contact), 0.55 s gait cycle.

Trained in stages from `paw_walk_d`: `fluid_a` and `fluid_b` (no backward knees, left-right mirror loss, foot mass 43-110 g, tilt weight 30),
`stride_c` and `stride_d` (contacts must follow the gait clock, so each foot steps once per cycle), then `stride_e` (tilt weight 100, drift weight 6).

| Measure | `paw_walk_d` (before) | `stride_e` |
|---|---|---|
| Same-foot stride, measured from contacts | 37 mm | 93 mm |
| Left / right step ahead of the other foot | about 0 / 25 mm | 46 / 43 mm |
| Speed | 0.132 m/s | 0.169 m/s |
| Side-to-side roll | ±1.5° | ±3.0° |
| Knee bending backwards | left knee up to 30° | none |
| Straight walk, 10 of 10 survived | 2.00 m in 15 s, +20 mm | 2.14 m in 13 s, +70 mm (+9 to +113) |
| 45 / 90 / −90° turns | 90° gave 98.9° | 43.7 / 86.1 / −86.2° |

Gait numbers come from one demo route. Follow-up checks:

- **Sideways pushes while walking depend on the moment in the step, not on the side.** At four push times (3.00, 3.14, 3.28, 3.42 s) the largest
  survived push was 0.3 / 0.4 / 0.6 / 0.4 m/s to the left and 0.6 / 0.5 / 0.3 / 0.4 m/s to the right (one trial per size).
- **Continuous turning in place overshoots.** Commands of 5.7 / 11.5 / 17.2 / 22.9 deg/s left gave 9.8 / 20.8 / 31 / 41 deg/s; 5.7 / 11.5 / 17.2 / 22.9
  right gave 6.6 / 18 / 31 / 42. `controls/turn_rate.py` inverts the measured map: wanted 0.17 / 0.3 / 0.5 rad/s gave 0.17 / 0.30 / 0.50 left and
  0.17 / 0.30 / 0.50 right. The slowest steady left turn is 0.13 rad/s (7.6 deg/s); a command of 0.05 rad/s does not turn at all. Turning by a set angle is not affected.
- **Switching to `paw-crouch-v1` and back** without a blend: 64/64 nominal, 62/64 randomized.

Not tested: a separate sweep of heavier feet (training covered 43-110 g).

```bash
SNU_GOM_MODEL=v2_direct_paw "$SNU_GOM_PYTHON" scripts/play.py --checkpoint policies/paw-stride-v1/model.pt --seconds 13 --episodes 10 --headless
```
