# Crouch on v2_direct_rom (3 December 2026)

**Simulation only.** / **시뮬레이션 결과**입니다.

![Crouch to 53 mm, stand, half crouch, full crouch, stand](../media/crouch.gif)

Isaac Sim 5.1 physics, replayed in Isaac Sim 6.2; the head shell is for display. Policy: [crouch-v1](../../policies/crouch-v1/README.md).
Code: [crouch.py](../../snu_gom_walk/crouch.py), [crouch_reference.py](../../snu_gom_walk/crouch_reference.py).

The policy adds small corrections to a planned crouch path that keeps the centre of mass over the feet. The torso leans forward up to
10°; with an upright torso the ankle limit stops the crouch at 28 mm.

| 16 s test: 52.6 mm, stand, 25 mm, 52.6 mm, stand | Nominal (3 trials) | Randomized (3 trials) |
| --- | --- | --- |
| Completed | 3/3 | 3/3 |
| Height error, mean / worst | 0.3 / 1.5 mm | 0.3–0.5 / 1.7 mm |
| Both feet on the floor | 100% | 100% |
| Horizontal drift at the end | under 1 mm | 2–3 mm |

Randomized means friction, mass, voltage, motor P gain, sensor noise and action delay, as in training.

| Largest push survived (sudden torso speed change, one trial each, 0.1–0.6 m/s tested) | Forward | Back | Left | Right |
| --- | --- | --- | --- | --- |
| Standing | 0.2 | 0.2 | 0.5 | 0.6 |
| Fully crouched | 0.2 | 0.2 | 0.6 | 0.6 |

Training pushes went up to 0.2 m/s, and this task has no reward for stepping to recover.

**Limits**

- The legs share the load unevenly: at the bottom, mean hip torque is about 0.20 N·m left and 0.05 N·m right, knee 0.17 and 0.25 N·m.
  Holding it could heat one side more. The largest hip, knee or ankle torque was about 0.31 N·m in the nominal trials.
- The outer mascot shell is not in the physics. A rigid leg shell would meet the belly shell well before this depth
  ([estimate](../../snu_gom_description/docs/v2_direct_rom/CHANGES.md)).
- XC330 friction and inertia are estimates. Heat, backlash and cables are not modelled.

## Switching between walking and crouching (3 December 2026)

![Walk, stop, crouch, stand up, walk again](../media/walk-crouch-walk.gif)

*`rom_walk_d` (rom-walk-v2) in the clip.* `tools/skill_switch.py` runs a walk, stops, crouches 49 mm, stands up and walks on
by swapping the two saved policies. The first four rows use [rom-walk-v1](../../policies/rom-walk-v1/README.md). Physics on a flat floor, randomized as in training.

| At each switch | Robots that finished the whole route |
| --- | --- |
| Swap policies in one step | 68 of 128 |
| Cross-fade the joint targets over 0.4 s | 126 of 128 |
| Cross-fade over 1.0 s, first seed | 127 of 128 |
| Cross-fade over 1.0 s, two other seeds | 512 of 512 |
| Same with [rom-walk-v2](../../policies/rom-walk-v2/README.md), two seeds | 510 of 512 |
| Curved-foot test robot (`paw_walk_d` and its own crouch), two seeds | 504 of 512 |

The falls in the one-step swap were all forward, right after the switch to the crouch policy, and they also happened when the robot
was told to stay standing. The crouch policy alone survived 128 of 128 randomized robots, so the cause was the jump from the walk's
standing pose, which the crouch policy had not trained from. The cross-fade runs both policies for a second.

## Stronger pushes did not help

Two 600-update retrainings with pushes up to 0.4 m/s (it was 0.2): on the flat foot, the largest push survived was the same in all
eight cases as in the table above. On a curved-foot test version, standing pushes survived were 0.1 m/s forward and 0.4 m/s backward, and
crouched front/back stayed at 0.2 m/s. Both versions still survived 128 of 128 randomized crouches. The robot keeps its feet planted and has no
reward for stepping, so recovering from front and back pushes would need a different task. `crouch-v1` was not replaced.
