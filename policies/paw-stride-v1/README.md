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

Gait numbers come from one demo route. Known weaknesses: a sideways push to the left while walking is survived only up to 0.3 m/s (one trial
per size), and a continuous 0.3 rad/s turn in place turns at about 31 deg/s instead of 17. Not tested: heavier feet, crouch switching.

```bash
SNU_GOM_MODEL=v2_direct_paw "$SNU_GOM_PYTHON" scripts/play.py --checkpoint policies/paw-stride-v1/model.pt --seconds 13 --episodes 10 --headless
```
