# 2026-12-01 Toward hardware: neck roll, motor models, carpet, get-up / 실물 준비: 목 롤·모터 모델·카펫·일어서기

- Owner / reviewer / 담당자·검토자: mjcha924 / —
- Git commit / robot revision / CAD named version: `4ac2448`–`406ab68` and later / v2 URDF / FINAL ASSEMBLY v2
- Environment, versions and equipment / 환경·버전·장비: RTX 5080 / Isaac Sim 5.1 + Isaac Lab, RSL-RL PPO / simulation only
- Hypothesis and success criteria / 가설·성공 기준: the dynamic walking policy can be made calmer (head), ready for Dynamixel motor dynamics, physical uncertainty and a carpeted home floor, and a separate policy can get up after a fall.
- Commands / 실행 명령: see the run commands below and `reports/overnight/queue_robust_curriculum.sh` (not committed; generated logs)
- Seed, repetitions and duration / seed·반복 횟수·시간: seed 42; 1024 robots; evaluations are single 10 s replays unless stated

All results are simulation only. 모든 결과는 시뮬레이션 결과입니다.

## Neck roll motor / 목 롤 모터

`--neck-roll` adds a sim-only XL330 (18 g) between the neck pitch joint and the head, turning about the
forward axis; head stabilization drives it to cancel torso roll. The policy does not observe it.

| 10 s at 0.1 m/s | Before | With neck roll |
| --- | --- | --- |
| Torso roll RMS | 7.4° | 7.4° |
| Head roll RMS | 7.4° (rolls with the torso) | **3.5°** |
| Head pitch / yaw RMS | 0.3° / 0.4° | 0.3° / 0.4° |

The residual is lag in the soft simulated neck actuator (stiffness 1 N·m/rad). In the model the neck
roll link made the head non-adjacent to the neck yaw link, so their collision boxes collided; the neck
yaw box is dropped in this variant. 목 롤 모터로 머리 롤이 7.4° → 3.5° RMS로 절반이 됐습니다.

## Arm swing / 팔 흔들기

`--natural-arms`: sinusoidal shoulder swing opposite the same-side leg, scaled by commanded speed and
eased in and out when starting or stopping, with a 6 rad/s shoulder limit (the provisional 1 rad/s
allowed only ~4° of swing). A first version filtered the oscillation itself and halved it (±8°); fixed
in `1170fd9` (envelope-only easing).

## Hardware motor model (BAM) / 실물 모터 모델

`--actuator-model hardware`: firmware-P Dynamixel equations for every joint: the pinned BAM M1 fit for
the XL330s and the same equations with datasheet-derived constants for the XC330s (an estimate, not a
fit). Zero-policy standing and zero-shot walking under this model:

| Firmware position P gain | Stand still, 5 s | Walking policy, 10 s |
| --- | --- | --- |
| 400 (Dynamixel default) | collapses at 1.3 s | — |
| 800 | collapses at 3.6 s | — |
| 1600 | stands (1.0° knee sag) | falls at 2.8 s |
| **3200** | stands (0.4° sag) | **walks 10 s, 0.68 m** |

**Hardware note: the default P gain is far too soft for SNU-GOM; plan on ~3200** (control table allows
up to 16383), and validate it on the bench with current and temperature limits.
**실물 참고: 기본 P 게인(400)은 너무 약합니다. 약 3200을 기준으로 하고 전류·온도를 확인하세요.**

## Carpet / 카펫

`--carpet` turns the home-scene rug into a real collider (6 mm, friction 1.0/0.9, compliant pile).
The walking policy trained on hard floor **trips on the 6 mm edge**: it walks until the paw front meets
the edge and is pushed back (fall at 2.2 s); friction and pile softness make no difference.
Training with the carpet at 6 mm, the policy learned not to fall but stalled at the edge stepping in
place, even with a 2.5 cm swing-height target. A thickness curriculum works: at 2 mm it walks across
the whole 0.6 m rug (up and back down) after 100 updates; then 4 mm and 6 mm.
평평한 바닥에서 학습한 정책은 6 mm 카펫 모서리에 걸려 넘어집니다. 두께 커리큘럼(2 → 4 → 6 mm)으로 넘는 법을 학습합니다.

## Bug found: floor too small for 1024 home-scene robots / 버그: 바닥 크기

The floor was a fixed 100 × 100 m box; 1024 robots at the home scene's 5 m spacing span ~160 m, so
~60% spawned off the floor and fell in 7 steps. This silently broke every 1024-robot home-scene run
until `406ab68`. 바닥이 100 m로 고정되어 1024대 중 약 60%가 바닥 밖에서 떨어졌습니다(`406ab68`에서 수정).

## Get up after a fall / 넘어진 뒤 일어서기

`--task getup` (`snu_gom_walk/getup.py`): separate policy, legs + shoulders (12 actions), starts on the
back, front or a side.

| Run | Torques | Result |
| --- | --- | --- |
| `v2_getup` (420 updates) | sim caps XL 0.15 / XC 0.27 N·m | stays down |
| `v2_getup_strong` (610 updates) | near stall XL 0.45 / XC 0.8 N·m, lying-baseline reward | stays standing when started upright; 0% rise from back/front |

| `v2_getup_curriculum` (reverse curriculum, 500 updates) | near stall | starts mid-fall at ~7–13° tilt; noise-free replays fall 12/12; never advanced past the first tilt level |

Sitting up from the back needs ~0.35 N·m per hip pitch (torso + head ~0.9 kg, CoM ~8 cm from the hip),
above the sim caps. With stall torques the policy flails without a strategy, and even catching a small
fall was not learned. Note: the per-step `standing_from_*` training metric counts tilted robots as
standing before they fall, so it overstates recovery; judge get-up by noise-free replays. Next: a keyframed get-up
motion to imitate (BD-X-style episodic policy) or a reverse curriculum from near-upright fallen states.
일어서기는 아직 실패했습니다. 다음은 키프레임 동작 모방 또는 역방향 커리큘럼입니다.

## Robustness curriculum / 강건성 커리큘럼

Full domain randomization at once (pushes, sensor noise, action delay, friction, masses, voltage) made
the walking policy fall within 1.4–3.3 s and PPO did not recover. The curriculum: hardware motors +
carpet (2 → 4 → 6 mm), then physical randomization (`--randomize --randomize-physics-only`), then
disturbances (`--randomize`).

| Stage | Adds | Result (10 s replays, home scene, 0.6 m rug) |
| --- | --- | --- |
| A 2 mm / 4 mm / 6 mm | hardware motors (P gain 3200), carpet curriculum | crosses the whole rug: 0.97 / 0.96 / 0.99 m, no falls |
| B | physical randomization | 3/3 with randomization on: 0.98–1.00 m, no falls |
| C (`policies/robust-walk-v1`) | pushes, sensor noise, 20 ms delay | **5/5 with full randomization on: 0.98–1.07 m, no falls** |

`scripts/play.py`, 20 trials × 20 s in the home scene with the 0.6 m × 6 mm rug, hardware motors,
noise-free ([eval JSON](data/robust-walk-v1-eval-20x20s-home-carpet.json)): **20/20 survive**, 2.06 m mean
(2.02–2.08) at a 0.1 m/s command, peak sole lift 18.6 mm, both feet down 14.5%, peak torque 0.97 N·m
(near XC330 stall). It veers: +263 mm sideways (155–442) and +21.8° heading per 20 s, so a heading
correction is needed (the policy does not observe absolute heading).
A first attempt (`--heading-hold`: yaw-rate command = 1.5 × heading error, fine-tuned 600 updates) fixes
the heading (+0.2°, 21 mm sideways per 20 s) but regresses walking: 0.12 m in 20 s, the robot stops in
front of the rug because the step-up disturbs its heading. Not adopted.

| Drift correction (fine-tune from robust-walk-v1, 20 × 20 s) | Forward | Heading | Sideways |
| --- | --- | --- | --- |
| none (`robust-walk-v1`) | 2.06 m | +21.8° | +263 mm |
| heading hold, gain 1.5, cap 0.4 rad/s | 0.12 m (stops before the rug) | +0.2° | +21 mm |
| heading hold, gain 0.5, cap 0.15 rad/s | 1.53 m | +0.9° | −261 mm (crabs) |
| + lateral hold (0.5 × offset, cap 0.03 m/s) | 0.11 m (stops before the rug) | +9.3° | −4 mm |
| omnidirectional commands (`--omni-commands`), no hold (5 × 20 s) | 0.11 m (stops before the rug) | +5.0° | −100 mm |
| omnidirectional + heading and lateral hold (5 × 20 s) | 0.49 m | +10.8° | −10 mm |

Every fine-tune that changed the commands (outer-loop holds or random steering commands) lost the
carpet step-up, which was learned late in the curriculum. Next: rerun the whole curriculum with
steering commands from the first stage (2 mm carpet), so steering and stepping up are learned together.
직진만 학습한 정책에 방향·옆 보정을 나중에 더하면 카펫 앞에서 멈춥니다. 처음부터 무작위 옆·회전 명령으로 학습해야 합니다.
20회 × 20초: 20/20 성공, 2.06 m, 다만 20초당 왼쪽 263 mm·방향 +21.8° 틀어짐(방향 보정 필요).

Final policy, nominal: 0.101 m/s, torso roll 10° RMS but **head roll 1.9° RMS** (the stiff
hardware-modelled neck roll motor cancels most of it), both feet down 19% of the time. Walk then stop:
stands still with 2 mm drift and **leg joint speed 0.004 rad/s** (the chatter is gone).
최종 정책: 전체 무작위화 5/5 넘어짐 없음(10초 0.98–1.07 m), 머리 롤 1.9° RMS, 정지 시 떨림 없음.

Rendering: Isaac Sim 5.1's RTX renderer crashes on driver 595, so rollouts are replayed kinematically in
Isaac Sim 6.2 (home scene and rug rebuilt, generated robot USD) with `link_poses.py` and
`isaac_replay.py` in the companion tools folder (not in this repository).

Record successful simulator execution separately from successful standing/walking.
시뮬레이션 실행 성공과 기립/보행 성공을 별개로 기록합니다.
