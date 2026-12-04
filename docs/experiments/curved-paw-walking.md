# Curved-paw walking: longer, even strides (`paw-stride-v1`)

**Simulation only.** Robot model `v2_direct_paw`. Isaac Sim 5.1 / Isaac Lab, RSL-RL PPO, 1024 robots, Dynamixel motor model at
5 V with firmware P 3200. Dates: 3-4 December 2026.

![paw-stride-v1 walking](../media/paw-walk.gif)

## Why a new foot

The direct-mount robot models (`v2_direct`, `v2_direct_rom`) touch the floor with a flat 36 x 49 mm box under each foot. The
real robot has the curved bear paws (`meshes/v2/paw_shell.stl`). `v2_direct_paw` is `v2_direct_rom` with the paw underside's convex
hull as the foot contact. Masses, joints and standing height are unchanged. Walks trained on the flat foot are kept for comparison
only.

## What was wrong with the first curved-paw walk

`paw-walk-v1` (`paw_walk_d`) walked and turned, but looked stuttery. Measuring foot contacts, not speed x gait period, showed why:

- **Short, uneven steps.** Same-foot stride 37 mm. The right foot landed about 25 mm ahead of the left; the left landed level with the right.
- **About four footfalls per gait cycle instead of two**, some only 0.02 s off the floor.
- **The left knee bent backwards**, up to 30 deg. The right knee never did, so it was not needed for balance.

Earlier stride figures for the flat-foot walks (82 and 103 mm) were speed x gait period, not measured. Measured, they were 41 and 50 mm.

## What changed in training

All options are off by default in [env.py](../../snu_gom_walk/env.py) and [train.py](../../scripts/train.py).

| Option | What it does |
| --- | --- |
| `--knee-min-flex 0.08` | Keeps both knees at least 0.08 rad on their natural bending side |
| `--mirror-loss 1.0` | Left-right symmetry loss in PPO ([symmetry.py](../../snu_gom_walk/symmetry.py)); no mirrored data added |
| `--contact-weight 5`, `--extra-step-penalty 0.2` | Contacts must follow the gait clock: one footfall per foot per cycle |
| `--bounce-penalty 0.1`, `--bounce-air 0.14` | Penalty for a touchdown after less than 0.14 s in the air |
| `--stride-scale 0.025`, `--stride-weight 4` | Reward for longer foot placement |
| `--surge-weight 100` | Penalty on forward speed varying within a cycle |
| `--foot-mass-range 0 0.067` | Feet 43-110 g, because the printed paw's weight is not known |
| `--tilt-weight 30`, then `100` | Less tilt penalty first (smoother), then raised again in the last stage to cut roll |

Stages, each starting from the previous weights: `fluid_a`, `fluid_b` (knees, mirror loss, foot mass, tilt 30), `stride_c`,
`stride_d` (gait-clock contacts), `stride_e` (tilt 100, stronger drift reward). `stride_e` is saved as
[`policies/paw-stride-v1`](../../policies/paw-stride-v1/README.md).

## Results

Gait numbers come from one demo route per run; survival from 10 straight trials of 13 s.

| Run | Gait cycle | Speed | Stride (same foot) | Left / right step | Roll | Straight walk | 45 / 90 / -90 deg turns |
|---|---|---|---|---|---|---|---|
| `paw_walk_d` (before) | 0.65 s | 0.132 m/s | 37 mm | 0 / 25 mm | ±1.5° | 2.00 m in 15 s, +20 mm | 90 gave 98.9 |
| `stride_d` | 0.55 s | 0.171 m/s | 94 mm | 41 / 50 mm | ±5.2° | 2.16 m, +164 mm | 42.5 / 88.3 / -88.9 |
| **`stride_e`** | 0.55 s | 0.169 m/s | **93 mm** | **46 / 43 mm** | ±3.0° | 2.14 m, +70 mm, 10/10 | 43.7 / 86.1 / -86.2 |

- No backward knee bend in any of the new runs.
- Forward-speed variation within a walk fell from 0.027 to 0.019 m/s (standard deviation).
- Trade-off: more roll than `paw_walk_d` (±3.0° against ±1.5°) and more side-to-side sway (±15 mm against ±3.5 mm). Longer, even
  steps were the priority.

### Pushes

Largest survived sudden sideways push while walking, one trial per size, at four moments in the step:

| Push at | 3.00 s | 3.14 s | 3.28 s | 3.42 s |
|---|---|---|---|---|
| To the left | 0.3 m/s | 0.4 | 0.6 | 0.4 |
| To the right | 0.6 m/s | 0.5 | 0.3 | 0.4 |

So the weak spot depends on the timing within the step, not on the side. Standing, it survived 0.5-0.6 m/s in every direction.

### Turning in place

The policy turns in place about 1.8 x faster than commanded, and a command of 0.05 rad/s does not turn it at all.
[controls/turn_rate.py](../../controls/turn_rate.py) maps a wanted rate to the command: wanted 0.17 / 0.30 / 0.50 rad/s gave
0.17 / 0.30 / 0.50 both ways. The slowest steady left turn is 0.13 rad/s. Turning by a set angle is not affected.

### Switching to crouching

Switching to `paw-crouch-v1` and back without blending: 64/64 nominal, 62/64 with randomized physics. See
[greeting motions](../../expressions/README.md) for walking in, greeting and walking on.

## Foot weight

The model foot is 43 g. The paw STL already contains the foot plate, so the two must not be added. Estimates for the printed paw are
35 g (TPU, 15% infill) to 92 g (near-solid PLA). `paw_walk_d` rerun with 43-110 g feet did not fall; `stride_e` was trained with
43-110 g feet. A weighed print would settle it.

## Not done yet

- Heavier-foot sweep for `stride_e` on its own.
- Anything on hardware.
