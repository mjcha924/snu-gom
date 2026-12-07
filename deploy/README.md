# Robot runtime (`deploy/`)

Runs the trained policies on the robot: every 20 ms it reads the motors and IMU, builds each policy's input exactly as
in training, runs the network, and turns its output into joint targets. On the robot it needs only Python and numpy:
no torch, no Isaac Sim.

**Not run on hardware yet.** The motor interface is a placeholder until the board and bus are chosen. Everything else
has been checked against the training environment, step by step (below).

```
  sensors ──> Controller ──> active skill: observe -> network -> act ──> joint targets ──> motors
  (RobotIO)   picks walk / crouch / sit / fall,          (GaitSkill or BodySkill)          (RobotIO)
              hands over, catches falls
```

## Layout

| Path | What it is |
| --- | --- |
| `gom_runtime/` | The code that goes on the robot (numpy only) |
| `gom_runtime/controller.py` | Requests (`walk`, `turn`, `stop`, `crouch`, `greet`, `sit`, `resume`), handovers, fall detector |
| `gom_runtime/skills.py` | One policy plus what ran around it in training: inputs, action mapping, filter, speed and joint limits |
| `gom_runtime/scripted.py` | Scripted head, arm swing, steering and greetings, ported from the training environment |
| `gom_runtime/hardware.py` | `RobotIO` (what the hardware must provide), `Calibration`, `EchoIO` (stand-in robot for a PC) |
| `gom_runtime/loop.py` | Fixed-rate loop with sensor and deadline checks; slow move to the start pose |
| `bundles/` | One folder per policy: `spec.json` + `weights.npz`, written by `export.py`. `expressions.json`: greetings |
| `export.py` | Policy folders → bundles (needs torch and the robot model, not Isaac Sim) |
| `check_replay.py` | Records an Isaac Lab episode into `replays/` and compares the runtime with it |
| `replay.py` | The comparison itself (numpy only; also run by `tests/walking/test_deploy.py` in CI) |
| `dry_run.py` | Runs the controller with no robot attached; prints mode changes and the time per step |
| `calibration.example.json` | Template for the per-robot motor and IMU measurements (refused until marked measured) |

Policies used (`ROLES` in `controller.py`): walk `paw-stride-v2` (`paw-stride-v1` is also exported, as a fallback), crouch and greetings `paw-crouch-v1`, sit
`paw-sitdown-v1`, fall `paw-fall-v1`.

## Checked against training

`check_replay.py` ran each policy in its own training environment (Isaac Lab, evaluation settings, no randomization)
and recorded every step. `replay.py` gives the runtime the same sensor readings and compares. Largest difference over
the episode:

| Episode | Steps | Policy input | Action | Joint target (rad) |
| --- | --- | --- | --- | --- |
| Walk 0.17 m/s, turn 90°, walk while turning, stop (`paw-stride-v2`) | 600 | 2e-5 | 4e-5 | 6e-6 |
| Crouch 53 mm and back up | 350 | 4e-6 | 2e-6 | 2e-6 |
| Sit down from standing | 200 | 2e-7 | 7e-7 | 3e-7 |
| Protective fall, 0.8 m/s forward push | 150 | 2e-7 | 1e-5 | 2e-7 |

The differences are float32 rounding. This covers the input scaling and order, the network, the action mapping,
filter, speed and joint limits, the scripted head and arms, heading hold, turning by an angle with the gait clock
realigned, and the crouch table.

Not covered by the replays:

- **Greetings** (head and arm offsets over the crouch policy, the head offset hidden from the policy): ported from
  `scripts/express.py` and unit-tested, but not replayed.
- **Handovers between policies and the fall detector:** tested on `EchoIO` only (modes, limits, speed limits).
  The fall thresholds in `Settings` are placeholders: tune them by pushing the walk policy in simulation.
- **Anything physical:** motor response, delay, IMU noise and drift, calibration.

## When something changes

Everything the runtime knows about a policy is computed by `export.py` from the policy's `config.json` and the robot
model. Nothing is copied by hand.

| Change | Do |
| --- | --- |
| Retrained or new policy | Put it in `policies/`, add it to `DEFAULT_POLICIES` in `export.py` and `ROLES` in `controller.py`, run `export.py` |
| Robot model, joint limits, stance | Retrain, then `export.py`. Export refuses a policy whose robot model has changed since training |
| Training environment code (inputs, action mapping, head, arms, steering) | Port the change to `gom_runtime/`, re-record with `check_replay.py`, run the tests |
| A training setting the runtime does not implement | `export.py` stops with the setting's name |
| Greetings (`expressions/motions.py`) | `export.py` |
| Turn-rate tables (`controls/turn_rate*.py`, one per walk policy) | `export.py` |
| Motors, board, IMU | Write a `RobotIO` for them; nothing else changes |

`tests/walking/test_deploy.py` re-exports into a temporary folder and fails if the committed bundles are stale.

## Commands

```bash
python deploy/export.py                                   # policies -> bundles
python deploy/dry_run.py                                  # no robot: does it load, how long does a step take
python deploy/replay.py deploy/replays/*.npz              # runtime vs recorded training episodes
SNU_GOM_MODEL=v2_direct_paw SNU_GOM_SHELL=<shell folder> python deploy/check_replay.py --scenario walk   # re-record (Isaac Sim)
```

On this PC a control step takes about 0.1 ms. Run `dry_run.py` on the robot's computer too.

## Before the first run on the robot

1. **Motor interface:** implement `RobotIO.read`, `write` and `hold` for the chosen board (see `DynamixelIO`).
   Training used position mode, firmware P gain 3200 (trained over 2400–4000), I and D gains 0, no profile velocity.
2. **Calibration:** copy `calibration.example.json` outside the repository, measure each motor's ID, zero, direction
   and free travel, and the IMU mounting, then set `"measured": true`.
3. **IMU:** the runtime needs the torso orientation (a quaternion from an orientation filter) and gyro, in the torso
   frame. Only tilt and changes of heading are used.
4. **Timing:** measure the read-compute-write time. Training allowed up to one 20 ms step of delay.
5. **Bring-up order:** one motor; robot hanging (compare joint traces with simulation); crouch policy on a harness;
   walking on a harness; the fall policy last, onto a mat.

```python
from gom_runtime import Calibration, Controller, ramp_to, run

io = MyRobotIO(Calibration("calibration.json"))            # your RobotIO
controller = Controller.from_folder("deploy/bundles")
ramp_to(io, controller.start_pose(), seconds=3.0)           # robot supported
controller.start(io.read())
run(io, controller, on_step=lambda c, t: c.walk(0.15) if abs(t - 5.0) < 1e-6 else None)
```
