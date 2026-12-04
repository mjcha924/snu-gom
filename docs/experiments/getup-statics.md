# Get-up feasibility: static torque and balance (`v2_direct_paw`)

**Calculation only, no training, no hardware.** 4 December 2026. Script: [tools/getup_statics.py](../../tools/getup_statics.py).

## Question

Earlier get-up training (`hardware-readiness-v2.md`) never rose. Are the motors too weak, or is the problem elsewhere?

## Method

The script tries symmetric poses with both paws flat on the floor. It sweeps torso lean 0–85°, hip pitch −25–120° and knee
0–135° in 5° steps, and solves the ankle angle that keeps the paws flat. It keeps only poses whose centre of mass is at least
10 mm inside the paw's front and back edges. For each pose it computes each leg joint's holding torque, with the weight
shared equally between the paws. The stall torques at 5 V are 0.93 N·m for the XC330 (hip pitch, knee) and 0.54 N·m for the XL330
(the rest). It does not model moving fast, contact other than the paws, or self-collision beyond the URDF joint limits.

## Results

| Case | Lowest balanced squat (hip axis above floor) | Highest load on any joint |
| --- | --- | --- |
| Standing straight | 152 mm | 36% of stall (hip roll) |
| Current joint limits | **90 mm** (lean 20°, hip 100°, knee 115°, ankle −35°) | 33% |
| Arms forward 60°, head down 25° | 90 mm | 33% |
| Ankle limit +15° | 90 mm | 33% |
| Hip pitch limit +20° (to 120°) | 77 mm | 33% |
| Knee limit +20° (to 135°) | 68 mm | 36% |

- **Torque is not the limit.** Along the whole squat-to-stand path, hip pitch and knee need at most 32% of XC330 stall and the ankle
  31% of XL330 stall, so there is about a 3× margin for moving quickly. The hip roll figure (31–36%) is the same as when standing.
  It assumes the centre of pressure is mid-paw, so it is an upper estimate.
- **Balance is the limit.** Below a 90 mm hip height, the centre of mass falls behind the paws. The hip pitch limit (100°, CAD
  clearance between thigh and belly) and the knee limit (115°) set this, not the ankle. The arms (15 g each) and head barely
  move the centre of mass.
- **The floor is far below that.** The thigh is 68 mm long and the shank 63 mm. The bottom of the torso frame is 14 mm *above* the hip
  axis, so sitting puts the hip axis only about 15–20 mm above the floor (without the shell). That leaves a 70 mm gap below the
  lowest balanced squat, with no slow path through it: the robot has to rock forward onto its paws with some speed. An RL
  policy must discover this; Microduck's sit-to-stand and belly-to-stand do the same.

## What this means

Getting up is not ruled out by motor strength. It needs a quick rock onto the paws from sitting, or from the belly with the head
or arms as a prop. More hip or knee flexion would shrink the gap: +20° at the hip lowers the squat to 77 mm. The shell shape at
the bottom and belly will change the sitting and lying poses, so the shell collision model matters before training.

## Next

Train a sit-to-stand policy with Microduck-style staged starts, then belly-to-stand, then back via a roll to the belly.
