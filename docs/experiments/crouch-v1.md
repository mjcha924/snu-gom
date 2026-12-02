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
