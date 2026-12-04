# v2_direct walking (December 2026)

[How the policy works and how it got here](../RL.md)

**Simulation only.** Nothing here has run on a real robot. / **시뮬레이션 결과만** 있으며 실물에서는 실행하지 않았습니다.

![Walk, turn right 90°, walk, turn left 45°, walk while turning, stop](../media/route.gif)

`v2_direct_cadence` on `v2_direct_rom` (recorded Isaac Sim 5.1 physics, replayed in Isaac Sim 6.2; the head shell is added for display).

## Result of `v2_direct_cadence`, the best flat-foot walk (superseded by [curved-paw walking](curved-paw-walking.md))

Checkpoint: [policies/cadence-walk-v1](../../policies/cadence-walk-v1/README.md). Command 0.1 m/s, gait period 0.55 s, trained with
Dynamixel motor models at 5 V, randomized physics, mild pushes and a 6 mm carpet edge.

| Measure | v2_direct_walk (previous) | v2_direct_cadence |
| --- | --- | --- |
| Side-to-side torso roll | ±4.7° | **±1.8°** |
| Speed in the demo route | 0.096 m/s | 0.100 m/s |
| 20 s straight walk, 10 walks | 1.96 m, 156 mm drift to one side | 2.01 m, 89 mm drift to the other side |
| Turn 30 / 45 / 90° | 28.9 / 44.5 / 84.6° | 30.0 / 43.8 / 90.6° |
| Stride | about 67 mm | about 55 mm |

Largest tested push it survived (sudden torso speed change, forward / back / left / right, m/s): standing 0.5 / 0.3 / 0.5 / 0.6,
walking 0.4 / 0.4 / 0.5 / 0.6.

## On the wider joint limits (`v2_direct_rom`)

One 26 s trial of the same checkpoint, without retraining, on `v2_direct_rom` with the corrected XC330-M288-T motor model:
it completed the route at 0.104 m/s with ±1.8° roll. The ankle used up to 34°; the old limit was 25°. One trial and two
changes at once, so this does not show which change mattered. See
[what changed and why](../../snu_gom_description/docs/v2_direct_rom/CHANGES.md).

## Runs after it

- `v2_direct_polish_a` (finished): flatter (±1.4° roll) but overshoots small turns (30° became 40.2°). Not adopted.
- `v2_direct_polish_b`, `v2_direct_stride_a` (0.65 s gait cycle) and `v2_direct_stride_b` (0.13 m/s): finished, evaluation still running
  when this was written, 2 December 2026, 23:00 KST.
- Crouch (`--task crouch`, up to 52.6 mm lower on `v2_direct_rom`): works in its first tests, see the [crouch report](crouch-v1.md).

## Known limits

- Hip and knee motors use datasheet figures with estimated friction and inertia, not a measured XC330 model.
- Heat, backlash, gear strength and cables are not modelled. The soft outer shell is not in the physics.
- Set the Dynamixel position P gain to about 3200 and the D gain to 0 to match the simulation. The factory values differ.
- Getting up from the floor does not work; see [hardware readiness](hardware-readiness-v2.md).
