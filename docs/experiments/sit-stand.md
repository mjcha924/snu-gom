# Sitting down and standing up (`v2_direct_paw`)

**Simulation only.** 5–6 December 2026. Code: [skills/sitstand.py](../../skills/sitstand.py). Policy:
[paw-sitdown-v1](../../policies/paw-sitdown-v1/README.md).

![Sit-down policy: standing to a teddy-bear sit](media/sit-stand/sitdown.gif)

## Results

| Skill | Result (randomized physics) |
| --- | --- |
| **Sit down** from standing | **128/128** seated, median 0.8 s, peak seat force 1.4× body weight, no head contact |
| Sit down from a crouch | 119/128 seated |
| Stand up from a crouch (hip 84–144 mm) | 100% (`standup_c`, training metric) |
| Stand up from part way down to sitting | Only near the squat end (table below) |
| **Stand up from sitting** | **0%** |
| **Stand up from a fall landing** (belly, side, back) | **0%** after 1600 iterations (`standup_b`) |

## Where standing up stops working

The stand-up policy started from poses blended between the deepest balanced squat (knee 115°) and the sitting pose (knee about
5–25°), with the robot still. Here is the share standing after 5 s, against the starting knee angle (256 robots, `standup_c`,
2500 iterations):

| Starting knee angle | 10–70° | 70–80° | 80–90° | 90–115° |
| --- | --- | --- | --- | --- |
| Standing after 5 s | 0/146 | 19/30 | 21/21 | 59/59 |

This matches [the static check](getup-statics.md). Below the deepest balanced squat, the centre of mass is behind the paws.
From rest, the robot tips back onto its bottom, and the policy has not found a way to rock forward out of it. The arms (15 g
each) and head move too little mass to help.

## What was tried, in order

| Run | Change | Result |
| --- | --- | --- |
| `sit_a` | One policy for both commands | Learned to lie down: lying on the back put the torso above sitting height |
| `sit_b` | Height rewards only while upright | Fell at once: exploration noise of about 0.8 rad on the hips and knees |
| `sit_c` | Exploration noise std 0.15 | Still fell: one early fall left the robot lying for the rest of the 12 s episode |
| `sit_d` | Episode ends when a robot that started upright falls | Stood reliably. Could not sit: the reduced hip scale capped the hip near 77° |
| `sit_e` | Full-range pitch actions, crouch starts | Stood from crouches (94%). Ignored the sit command: standing paid more |
| `sitdown_a`/`b` | Separate sit-down policy (as Microduck) | Splayed the legs; then stopped at the deepest squat |
| `sitdown_c` | Starts along the squat-to-sit path | **Sits** ([paw-sitdown-v1](../../policies/paw-sitdown-v1/README.md)) |
| `standup_a`–`c` | Separate stand-up policy; crouch, landing and path starts | Stands from crouches; not from sitting or lying |

## Options for standing up

- **More hip or knee flexion:** +20° at the hip lowers the deepest balanced squat from 90 to 77 mm, which closes part of the gap.
  This needs more clearance between the thigh and the belly.
- **Belly first, with the head as a prop (Microduck style):** not yet trained as a dedicated skill with its own start curriculum.
  The landing-start run included face-down poses but did not rise from any of them.
- **A person stands it up:** sit-down and the protective fall work without this.
