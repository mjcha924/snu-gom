# Protective fall (`v2_direct_paw`)

**Simulation only.** 5 December 2026. Code: [skills/fall.py](../../skills/fall.py), evaluation: `scripts/sit_eval.py --task fall`.

![Stiff robot vs protective fall policy, 1.0 m/s pushes](media/protective-fall/protective-fall.gif)

## Question

When a push is too big to recover from, can the robot fall in a way that spares its head and motors, instead of falling over
stiffly?

## Method

- **Episodes:** each starts standing, with a sudden push of 0.4–1.0 m/s in a random direction and up to 15° of tilt the same way.
  Episodes last 3 s.
- **Controls:** the policy moves the legs, neck pitch/yaw and arms at 50 Hz. It uses the 5 V hardware motor model with
  randomized physics.
- **Rewards:**
  - keep the head off the floor, and land it softly when it touches;
  - land the torso softly;
  - keep motors below 80% of stall torque and no-load speed;
  - be at rest after 1.5 s.

  No landing pose is prescribed.
- **Collision:** the mascot shell is included as convex hulls. The shell files are not in this repository; set
  `SNU_GOM_SHELL` to use them.
- **Training:**
  - `fall_a`: 1500 iterations, 1024 robots.
  - `fall_b`: 1000 more iterations starting from `fall_a`, with heavier penalties: head contact ×3, head impact ×5, motor
    torque ×4 above 70% of stall.
- **Baseline ("stiff"):** the same push, with every joint held at the standing pose.

Each cell below is 32 robots with randomized physics. The pushes are fixed: 0.6 or 1.0 m/s, in five directions (0° = forward,
90° = to the robot's left, 180° = backward).

## Results (`fall_b`)

| Push | Stiff: head touched | Stiff: peak head force, median / max | Policy: head touched | Policy: peak head force, median / max | Peak torso force, median: stiff → policy |
| --- | --- | --- | --- | --- | --- |
| 0.6 m/s forward | 32/32 | 0.7 / 22.4 × weight | **0/32** | 0 / 0 | 8.8 → 6.5 × |
| 0.6 m/s forward-left | 32/32 | 0.6 / 21.3 | **1/32** | 0 / 7.7 | 11.0 → 4.9 |
| 0.6 m/s left | 23/32 | 0.6 / 10.9 | **2/32** | 0 / 10.9 | 2.7 → 3.9 |
| 0.6 m/s back-left | 32/32 | 0.6 / 17.2 | 30/32 | 0.6 / 7.4 | 4.5 → 2.1 |
| 0.6 m/s backward | 32/32 | 0.5 / 19.3 | 32/32 | 1.0 / 11.8 | 19.7 → 1.3 |
| 1.0 m/s forward | 32/32 | 0.7 / 22.8 | **6/32** | 0 / 2.9 | 12.0 → 4.7 |
| 1.0 m/s forward-left | 32/32 | 0.8 / 13.9 | **4/32** | 0 / 1.1 | 9.1 → 3.4 |
| 1.0 m/s left | 32/32 | 1.9 / 15.5 | 24/32 | 0.5 / 18.2 | 7.3 → 4.5 |
| 1.0 m/s back-left | 32/32 | 0.7 / 19.1 | 32/32 | 1.7 / 16.1 | 10.9 → 2.5 |
| 1.0 m/s backward | 32/32 | 0.6 / 21.0 | 32/32 | 0.8 / 11.6 | 20.8 → 4.0 |

- **Forward and sideways:** pushed forward, the policy drops to its knees; pushed sideways, it lands on its side. Either way
  it holds the head up. The head
  stays off the floor in 94–100% of 0.6 m/s falls, against 0–28% for the stiff robot.
- **Backward:** the head still reaches the floor because it is the rearmost part of a robot lying on its back. It arrives
  more gently: the worst case is about 12× weight instead of about 20×. The torso lands much more softly (1.3–4 × weight instead
  of about 20×).
- **Motors:** the peak motor load is about 1.1× stall in every case, stiff or policy. This peak comes from the impact pushing
  the joints back, which the policy cannot avoid. The motor penalty mainly limits the effort the policy itself commands.
- **First policy:** `fall_a` already kept the head clear in most forward falls. Its full numbers are in
  [data/protective-fall](data/protective-fall/).

## Limits and next steps

- The push is a clean velocity kick from standing still. On hardware, the fall policy would take over from walking when tilt
  or tilt rate passes a threshold, which this test does not model.
- The backward fall needs the head shell to take a light hit. A softer head shell, or tucking the chin harder, are the
  remaining options.
- Not tested on hardware.
