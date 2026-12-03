# v2_direct walking (December 2026)

[How the policy works and how it got here](../RL.md)

**Simulation only.** Nothing here has run on a real robot. / **시뮬레이션 결과만** 있으며 실물에서는 실행하지 않았습니다.

![Walk, turn right 90°, walk, turn left 45°, walk while turning, stop](../media/route.gif)

`v2_direct_cadence` on `v2_direct_rom` (recorded Isaac Sim 5.1 physics, replayed in Isaac Sim 6.2; the head shell is added for display).

## Result of `v2_direct_cadence`, the gentlest walk

Checkpoint: [policies/cadence-walk-v1](../../policies/cadence-walk-v1/README.md). Command 0.1 m/s, gait period 0.55 s, trained with
Dynamixel motor models at 5 V, randomized physics, mild pushes and a 6 mm carpet edge.

| Measure | v2_direct_walk (previous) | v2_direct_cadence |
| --- | --- | --- |
| Side-to-side torso roll | ±4.7° | **±1.8°** |
| Speed in the demo route | 0.096 m/s | 0.100 m/s |
| 20 s straight walk, 10 walks | 1.96 m, 156 mm drift to one side | 2.01 m, 89 mm drift to the other side |
| Turn 30 / 45 / 90° | 28.9 / 44.5 / 84.6° | 30.0 / 43.8 / 90.6° |
| Same-foot stride, measured from contacts | not measured (about 67 mm was speed × cycle) | 37 mm (the 55 mm given earlier was speed × cycle) |

Largest tested push it survived (sudden torso speed change, forward / back / left / right, m/s): standing 0.5 / 0.3 / 0.5 / 0.6,
walking 0.4 / 0.4 / 0.5 / 0.6.

## On the wider joint limits (`v2_direct_rom`)

One 26 s trial of the same checkpoint, without retraining, on `v2_direct_rom` with the corrected XC330-M288-T motor model:
it completed the route at 0.104 m/s with ±1.8° roll. The ankle used up to 34°; the old limit was 25°. One trial and two
changes at once, so this does not show which change mattered. See
[what changed and why](../../snu_gom_description/docs/v2_direct_rom/CHANGES.md).

## Runs after it

![0.13 m/s walk, turns and stop on v2_direct_rom](../media/walk-flat.gif)

*`rom_walk_d` at 0.13 m/s, recorded Isaac Sim 5.1 physics replayed in Isaac Sim 6.2; the head shell is for display.*

| Run | Robot, foot | Command | Demo speed | Roll | Straight walk | Turns (commanded → measured, °) | Push standing (f/b/l/r) | Push walking (f/b/l/r) |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| `v2_direct_cadence` | v2_direct, flat | 0.10 | 0.100 | ±1.8° | 2.01 m in 20 s, +89 mm | 30/45/90 → 30.0/43.8/90.6 | 0.5/0.3/0.5/0.6 | 0.4/0.4/0.5/0.6 |
| `v2_direct_stride_b` | v2_direct, flat | 0.13 | 0.125 | ±1.7° | 2.51 m in 20 s, +23 mm | 45/60 → 50.5/65.0 | 0.4/0.3/0.6/0.6 | 0.4/0.5/0.5/0.6 |
| **`rom_walk_a`** ([policy](../../policies/rom-walk-v1/README.md)) | v2_direct_rom, flat | 0.13 | 0.131 | ±1.9° | 2.58 m in 20 s, +29 mm | 30/45/60/90/−90 → 28.1/48.3/64.3/88.6/−85.4 | 0.4/0.4/0.6/0.6 | 0.5/0.4/0.5/0.6 |
| `rom_walk_b` | v2_direct_rom, flat | 0.16 | 0.157 | ±2.0° | 2.32 m in 15 s, +53 mm | 30/45/60/90/−90 → 28.6/48.6/65.1/88.8/−82.6 | 0.4/0.3/0.6/0.6 | 0.5/0.4/0.5/0.6 |
| `rom_walk_c` (0.65 s cycle) | v2_direct_rom, flat | 0.13 | 0.126 | ±1.8° | 2.52 m in 20 s, +48 mm | 30/45/60/90/−90 → 35.9/41.3/64.8/87.2/−88.1 | 0.4/0.5/0.6/0.6 | 0.5/0.5/0.4/0.6 |
| **`rom_walk_d`** (+ stronger tilt penalty, [policy](../../policies/rom-walk-v2/README.md)) | v2_direct_rom, flat | 0.13 | 0.126 | **±1.0°** | 2.54 m in 20 s, +55 mm | 30/45/60/90/−90 → 33.5/42.4/63.0/86.0/−88.6 | 0.4/0.3/0.6/0.6 | 0.5/0.4/0.5/0.6 |
| `rom_walk_e` (0.65 s cycle, stronger tilt penalty, [policy](../../policies/rom-walk-fast-v1/README.md)) | v2_direct_rom, flat | 0.16 | 0.158 | ±1.2° | 2.36 m in 15 s, +83 mm | 30/45/60/90/−90 → 32.5/44.3/61.5/96.6/−90.6 | 0.5/0.4/0.6/0.6 | 0.4/0.5/0.5/0.6 |
| `paw_walk_a` | v2_direct_paw, curved | 0.13 | 0.131 | ±2.0° | 2.62 m in 20 s, −75 mm | 30/45/60/90/−90 → 32.5/48.1/59.4/87.6/−93.8 | 0.4/0.6/0.5/0.5 | 0.5/0.5/0.5/0.6 |
| `paw_walk_b` | v2_direct_paw, curved | 0.16 | 0.159 | ±2.0° | 2.34 m in 15 s, +46 mm | 30/45/60/90/−90 → 28.3/48.2/62.4/89.6/−81.6 | 0.6/0.6/0.5/0.5 | 0.5/0.4/0.5/0.6 |
| `paw_walk_c` (0.65 s cycle) | v2_direct_paw, curved | 0.13 | 0.137 | ±1.9° | 2.05 m in 15 s, −33 mm | 30/45/60/90/−90 → 29.9/42.3/62.7/87.4/−92.2 | 0.5/0.2/0.5/0.5 | 0.6/0.6/0.4/0.5 |
| `paw_walk_d` (+ stronger tilt penalty) | v2_direct_paw, curved | 0.13 | 0.132 | ±1.5° | 2.00 m in 15 s, +20 mm | 30/45/60/90/−90 → 29.4/52.0/69.0/98.9/−92.0 | 0.5/0.5/0.5/0.5 | 0.5/0.5/0.6/0.5 |
| `paw_walk_e` (0.65 s cycle) | v2_direct_paw, curved | 0.16 | 0.157 | ±1.8° | 2.34 m in 15 s, +20 mm | 30/45/60/90/−90 → 29.5/42.3/59.9/87.0/−96.0 | 0.4/0.5/0.5/0.5 | 0.6/0.4/0.4/0.6 |

Pushes are the largest sudden torso speed change in m/s survived (0.1–0.6 tested, one trial each). Straight walks are 10 of 10 survived.
Some runs are tested for 15 s because a 20 s walk reaches the back wall of the home scene (2.76 m) and ends the trial there. Roll and
speed are from one demo route each. Runs tried and not listed: `v2_direct_polish_a` (flatter, but 30° became 40°) and
`v2_direct_stride_a` (0.65 s gait cycle: ±1.2° roll at 0.091 m/s, 1.87 m in 20 s).

**Longer strides and less roll.** Correction, 3 December: a 0.65 s cycle instead of 0.55 s did **not** lengthen the real stride. The 72 and 82–89 mm given
here earlier were speed × cycle; contact recordings show 48 mm (`rom_walk_a`) and 41 mm (`rom_walk_d`), because the robot takes about four steps per cycle. Adding the stronger tilt penalty cut the roll on the flat foot to ±1.0° in one demo run, with turns off by up to 4.0° (45° to 42.4°,
90° to 86.0°). On the curved foot it reached ±1.5° but overshot turns by up to 9°.

## Foot contact shape

**The walks on `v2_direct` and `v2_direct_rom` stand on a flat pad, not on the curved paw underside.** The 30 November direct-mount
package gives the foot a 36 × 49 mm flat contact box, with a flat-bottomed rim 1.5 mm higher. The `--paw-collision mesh` option has no effect
on these models because the package has no mesh of the outer paw. The older `v2` robot used the real paw's convex hull (flat middle
about 39 × 54 mm, rounded rim).

`v2_direct_paw` is an experiment (local branch, not merged) with the `v2` paw underside on the same robot. Masses and joints are unchanged.
In these first tests it walks about as well as the flat foot, and it survived somewhat larger front and back pushes when standing. One
trial per push size is too few to call that a clear gain. The real robot's foot decides which model is right.

## Known limits

- Hip and knee motors use datasheet figures with estimated friction and inertia, not a measured XC330 model.
- Heat, backlash, gear strength and cables are not modelled. The soft outer shell is not in the physics.
- Set the Dynamixel position P gain to about 3200 and the D gain to 0 to match the simulation. The factory values differ.
- Getting up from the floor does not work; see [hardware readiness](hardware-readiness-v2.md).
