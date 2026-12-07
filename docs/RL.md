# How SNU GOM learned to walk / 스누곰 강화학습

[Home](../README.md) · [Experiment reports](experiments/README.md) · [Setup and training](../HEADLESS_TRAINING.md) · [Current walk policy](../policies/paw-stride-v2/README.md)

**Everything here is simulation only.** No policy has run on a real robot. / **모두 시뮬레이션 결과**이며 실물에서 실행한 정책은 없습니다.

![The current walk: straight, turn right 90°, straight, turn left 45°, walk while turning, stop](media/paw-route.gif)

*Walk policy `paw-stride-v1` (the current walk, `paw-stride-v2`, is its sim-to-real fine-tune) on `v2_direct_paw`, the robot on its curved paws. Recorded Isaac Sim 5.1 physics, replayed in Isaac Sim 6.2. The head shell is for display.*

**Contents:** [The policy](#the-policy) · [What it is rewarded for](#what-it-is-rewarded-for) · [Making the simulation harder](#making-the-simulation-harder) · [Progression](#progression) · [What did not work](#what-did-not-work) · [Papers and open source](#papers-and-open-source) · [Next](#next) · [한국어 요약](#한국어-요약)

## The policy

A small neural network reads the robot's sensors 50 times a second and outputs a position target for each of the 10 leg joints.
A model of the Dynamixel motors turns the targets into torque, and physics runs at 500 Hz.

```mermaid
flowchart LR
    C["Command<br/>forward speed, turn"] --> O["Observation<br/>45 numbers"]
    S["IMU and joint sensors"] --> O
    O --> P["Policy<br/>128-128-64 network, 50 Hz"]
    P --> F["Smoothing, joint<br/>and speed limits"]
    F --> M["Motor model<br/>5 V, P gain 3200"]
    M --> R["Robot physics<br/>500 Hz"]
    R --> S
```

| Observation | Numbers |
| --- | --- |
| Torso rotation speed, gravity direction | 3 + 3 |
| Command: forward, sideways, turn rate | 3 |
| Joint angles and speeds (10 leg, 2 neck) | 12 + 12 |
| Previous action | 10 |
| Gait clock (sine, cosine); off when standing | 2 |

- **Arms and head are scripted.** The policy does not control them: the arms swing opposite the legs, and the neck holds the gaze with a small glance and nod.
- **Training sees more than the robot does.** The critic, used only in training, also gets true torso velocity, height, foot contacts, foot heights and torques (63 numbers).
- **Heading comes from outside the policy.** A heading loop turns the heading error into a turn command. On hardware that would use the IMU.

| PPO setting | Value |
| --- | --- |
| Robots in parallel | 1024, 32 steps each per update |
| Network | 128-128-64, ELU, normalized observations |
| Discount, GAE lambda, clip | 0.99, 0.95, 0.2 |
| Learning rate | 0.0003, adapted to a KL target of 0.01 |
| Hardware | One RTX 5080 |

<img src="media/crowd.gif" alt="1024 robots training at once" width="480">

*All 1024 robots near the end of the first dynamic walking run.*

Code: [env.py](../snu_gom_walk/env.py) (observations, rewards), [agent.py](../snu_gom_walk/agent.py) (PPO), [bam_actuator.py](../snu_gom_walk/bam_actuator.py) (motors).

## What it is rewarded for

| Goal | Reward or penalty |
| --- | --- |
| Follow the command | Match forward and sideways speed and heading; low average drift over one gait cycle |
| Take real steps | Contacts that follow the gait clock, foot lift, foot placement, time in the air, one foot down at a time |
| Stay level | Upright torso plus a strong quadratic tilt penalty (weight 100) |
| Walk evenly | Longer foot placement; one footfall per foot per gait cycle; penalties for quick re-touchdowns, speed surges within a step and knees bending backwards; a left-right mirror loss in PPO |
| Turn by stepping | Follow a turn plan tied to the footsteps; penalties for twisting a planted foot and for extra steps |
| Be gentle on motors | Penalties for jerky actions, torque and working near the torque limit |
| Stand still | Penalty for joint motion when told to stop |

For one second after a training push, the footstep rewards are switched off so the robot may step to catch itself.

## Making the simulation harder

| What varies in training | Range |
| --- | --- |
| Floor friction (static) | 0.4–1.3 |
| Torso mass, centre of mass | −80 to +120 g, ±10 mm |
| Motor friction and rotor inertia | 0.8–1.25 × |
| Supply voltage | 0.9–1.05 × 5 V |
| Motor P gain | 2000–4800 |
| Motor strength (torque) | 0.75–1.1 × per motor |
| Joint zero (calibration) error | ±2.5° per joint |
| IMU | Mounting tilt up to 3°, gyro bias ±0.05 rad/s, tilt from a complementary filter (accelerometer gain 0.02–0.3) |
| Sensor noise, motor-command delay | Noise on; delay 0–40 ms per robot plus up to 10 ms per step; 5% of steps repeat the last reading |
| Pushes (sudden torso speed change) | Up to 0.4 m/s standing, 0.1 m/s walking, every 5–10 s |
| Floor | 6 mm rug edge, 40 bumps 1–5 mm high |
| Foot mass | 43–110 g (the printed paw's weight is not known) |

These ranges are planning guesses, not measurements of the real robot. They are the settings of the current walk.

## Progression

<table>
<tr>
<td width="33%"><img src="media/stage1-sliding.gif" alt="First policy slides"></td>
<td width="33%"><img src="media/stage2-scripted-fall.gif" alt="Scripted gait falls"></td>
<td width="33%"><img src="media/stage3-first-steps.gif" alt="First alternating steps"></td>
</tr>
<tr>
<td><b>1. Sliding.</b> The first policy stays up but never lifts a foot (v1, November).</td>
<td><b>2. Scripted gait.</b> With no policy, a slow planned gait falls in about 2 s (v2, half speed).</td>
<td><b>3. First real steps.</b> Quick dynamic steps, 1.05 m in 10 s (30 November).</td>
</tr>
<tr>
<td><img src="media/rug.gif" alt="Crossing a rug edge"></td>
<td><img src="media/turn.gif" alt="Turning 90 degrees"></td>
<td><img src="media/walk.gif" alt="Current level walk"></td>
</tr>
<tr>
<td><b>4. Rug and motor model.</b> Steps onto a 6 mm rug. This version had a simulation-only neck roll motor.</td>
<td><b>5. Turning by angle.</b> Turns in place by a commanded angle using footsteps.</td>
<td><b>6. Level walk.</b> Side-to-side roll cut from ±4.7° to ±1.8° (2 December). Clips 5 and 6 show this policy.</td>
</tr>
<tr>
<td colspan="2"><img src="media/paw-walk.gif" alt="Curved-paw walk with even strides"></td>
<td><img src="media/greetings.gif" alt="Greeting motions"></td>
</tr>
<tr>
<td colspan="2"><b>9. Curved paws, even strides.</b> 93 mm strides, no backward knees (4 December).</td>
<td><b>Greetings.</b> Scripted arms and head on top of the crouch policy.</td>
</tr>
</table>

| Stage | What changed | Result | Report |
| --- | --- | --- | --- |
| 1. Early v1 runs | Velocity rewards, then scripted and IK references | Sliding or standing, one foot lift followed by a fall | [Index](experiments/README.md) |
| 2. Why it failed | Tested the scripted gait without a policy | With flat feet and no ankle roll, the legs cannot shift the body sideways enough for a slow, balanced step | [Dynamic walking](experiments/dynamic-walking-v2.md) |
| 3. Dynamic walk | 0.3 s steps, realistic joint speeds, falls allowed, step rewards, looser speed tolerance | 20/20 trials of 20 s, 2.08 m on average, 7° RMS roll | [Dynamic walking](experiments/dynamic-walking-v2.md) |
| 4. Hardware models | Motor models, rug raised 2 → 4 → 6 mm, then randomization, then pushes, noise and delay | 20/20 on the rug, 2.06 m, but veers 22° in 20 s | [Hardware readiness](experiments/hardware-readiness-v2.md) |
| 5. Steering | Turning and heading commands from the first stage; turns tied to footsteps | Heading error 0.4° in 20 s at the 6 mm rug stage | [Code](../snu_gom_walk/env.py) |
| 6. New torso | Fine-tuned for `v2_direct`, the direct-mount torso | ±4.7° roll, 1.96 m in 20 s | [v2_direct walking](experiments/v2-direct-walking.md) |
| 7. `cadence` | Strong tilt penalty and a faster 0.55 s gait cycle | ±1.8° roll, 2.01 m in 20 s, turns of 30/45/90° gave 30.0/43.8/90.6°. Measured stride only 41–50 mm | [v2_direct walking](experiments/v2-direct-walking.md) |
| 8. Curved paws | Same training on `v2_direct_paw`, the robot standing on its real paw shape | ±1.5° roll, but short uneven steps (37 mm stride), extra footfalls and a left knee bending backwards | [Curved-paw walking](experiments/curved-paw-walking.md) |
| 9. `stride_e` (`paw-stride-v1`) | Knee limit, mirror loss, contacts tied to the gait clock, stride reward, random foot mass | Even 93 mm strides (46 / 43 mm steps), 0.17 m/s, ±3.0° roll, no backward knees | [Curved-paw walking](experiments/curved-paw-walking.md) |
| **10. `s2r_d` (`paw-stride-v2`), current** | Build errors (joint zeros, IMU mounting and filter, gyro bias, 0–40 ms delay with jitter, missed reads, motor strength), 5 mm bumps, walking-turn reward | **Combined moderate build errors: 16/16 stay up (was 14/16)**; walking turns 11–12°/s for 14°/s; 100 mm strides, 0.18 m/s, ±5.1° roll | [Sim-to-real walk](experiments/sim2real-walk.md) |

Stages 4–10 start from earlier weights instead of from scratch. The ± roll figures are 1.41 × RMS, so 7° RMS in stage 3 is about
±10°. The stages used different robots and floors, so treat the trend as approximate.

## What did not work

<table>
<tr>
<td width="50%"><img src="media/getup-back.gif" alt="Failed get-up from the back"></td>
<td width="50%"><img src="media/getup-front.gif" alt="Failed get-up from the front"></td>
</tr>
<tr><td>Get-up attempt from its back</td><td>Get-up attempt from its front</td></tr>
</table>

- **Getting up from the floor fails** in every trial so far. One known flaw: the height reward is zero below 110 mm, but the robot
  rests about 20 mm up when face down. It is paused until there is a model of the outer shell.
- **Standing still was too profitable.** With a tight speed tolerance (0.025 m/s), a robot that ignored a 0.1 m/s command got almost
  no reward and no hint to move. Later, drift rewards also paid for standing still until they were tied to forward speed.
- **All the randomization at once** made the walk collapse. Adding it in stages worked.
- **Steering added late** made the robot stop before the rug. Steering had to be there from the first stage.
- **A curved "rocker" sole** (50 mm radius) rocked but never stepped. The real paw shape did.
- **The factory motor P gain of 400 is too soft.** In simulation the robot collapses; 3200 worked.
- **A wrong floor size** dropped about 60% of the robots into the void and spoiled several runs before it was found.

## Papers and open source

**Used directly in the code or tools**

| Project | How we use it |
| --- | --- |
| [Isaac Lab](https://github.com/isaac-sim/IsaacLab) and Isaac Sim | Physics, parallel environments, randomization |
| [RSL-RL](https://github.com/leggedrobotics/rsl_rl) | The PPO training code ([PPO paper](https://arxiv.org/abs/1707.06347)) |
| [Rhoban BAM](https://github.com/Rhoban/bam) (Apache-2.0) | Fitted XL330 motor model, pinned to one commit. The XC330 uses the same equations with datasheet figures and estimated friction |
| RSL-RL symmetry module ([Mittal et al., ICRA 2024](https://arxiv.org/abs/2403.04359)) | Left-right mirror loss for even steps in the current walk; we use the loss only, without mirrored training data |
| [Placo](https://github.com/Rhoban/placo) (MIT) | Walk planner that showed the legs cannot shift the body sideways with flat feet |

**Ideas we adapted**

| Source | What we took | What differs |
| --- | --- | --- |
| [BD-X, Grandia et al., RSS 2024](https://www.roboticsproceedings.org/rss20/p103.html) | Same five-joint leg without ankle roll. Gait clock and foot contacts as rewards, ending episodes on body contact instead of on any lean, separate policies per skill | BD-X tracks artist-made motion. Our style reward copied one of our own earlier walks; the later walks were trained without it, starting from a walk that had it |
| [Learning to Walk in Minutes, Rudin et al.](https://proceedings.mlr.press/v164/rudin22a.html) | Many robots in parallel on one GPU; raising difficulty in stages | Their robot is a quadruped; our stages are chosen by hand |
| [DeepMimic, Peng et al., 2018](https://xbpeng.github.io/projects/DeepMimic/index.html) | The idea of rewarding closeness to a reference motion | Used in the v1 runs and in the style stages before the current walk; dropped in the last stage |
| [Open Duck Mini](https://github.com/apirrone/Open_Duck_Mini), its [training code](https://github.com/apirrone/Open_Duck_Playground) and [reference generator](https://github.com/apirrone/Open_Duck_reference_motion_generator) | Position targets around a home pose, limited target speed, action delay, careful motor modelling, Placo as a reference tool | Different motors and geometry; no Open Duck weights or motion are used |
| [Microduck RL](https://github.com/pollen-robotics/microduck_rl) | 50 Hz policy, explicit standing commands, foot clearance and contact rewards | It trains in MuJoCo; we use Isaac Lab |

**Studied, not used yet:** [Olaf, Müller et al.](https://arxiv.org/abs/2512.16705v2) for soft shells, quieter footsteps and motor temperature.

More: [detailed BD-X and Olaf guide](PAPER_NOTES_BD-X_OLAF.md) · [full reading list](RESEARCH.md).

## Next

1. Fewer falls at the switch from walking to crouching (5 in 256 with randomized physics).
2. A higher wave with the body shell on: the tilted shoulder brings the hand in front of the face, so the arm shell meets the head
   from about 65° forward. A 15° or 0° shoulder bracket would let the arm go straight up.
3. Weigh a printed paw and retest with that foot mass.
4. Getting up, once there is a shell model.
5. Before any hardware test: measure the real motors, set P to about 3200 and D to 0 to match the simulation, and check current and temperature.

## 한국어 요약

- **정책:** 45개 관측값을 받아 초당 50번 다리 관절 10개의 목표 각도를 내는 작은 신경망(128-128-64)입니다. 팔과 머리는 스크립트로 움직입니다.
- **학습:** Isaac Lab에서 로봇 1024대를 동시에 시뮬레이션하고 RSL-RL의 PPO로 학습합니다. 마찰, 질량, 전압, 모터 게인, 센서 잡음, 지연, 밀기를 무작위로 바꿉니다.
- **발전 과정:** 미끄러짐 → 스크립트 보행 실패 → 빠른 동적 걸음 → 모터 모델과 6 mm 카펫 → 각도 지정 회전 → 좌우 흔들림 ±4.7°에서 ±1.8°로 감소 → 실제 곰 발바닥 모양으로 교체 → 고른 93 mm 보폭(`paw-stride-v1`) → 실물 제작 오차를 넣은 미세조정(현재 정책 `paw-stride-v2`).
- **인사 동작:** 팔과 머리는 스크립트로, 균형은 웅크리기 정책이 잡습니다. 손 흔들기, 경례, 인사, 까꿍 등.
- **아직 안 되는 것:** 넘어진 뒤 일어서기는 모든 시도가 실패했습니다.
- **직접 사용한 오픈소스:** Isaac Lab, RSL-RL, Rhoban BAM, Placo. **참고한 연구:** BD-X, Learning to Walk in Minutes, DeepMimic, Open Duck Mini, Microduck. Olaf는 읽었지만 아직 적용하지 않았습니다.
