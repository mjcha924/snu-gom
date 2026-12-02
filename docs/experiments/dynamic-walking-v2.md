# 2026-11-30 Dynamic walking on v2 / v2 동적 보행

- Owner / reviewer / 담당자·검토자: mjcha924 / —
- Git commit / robot revision / CAD named version: `70ed338` (policy `policies/dynamic-walk-v1`) / v2 URDF (arms, long hip roll links) / FINAL ASSEMBLY v2
- Environment, versions and equipment / 환경·버전·장비: RTX 5080 / Isaac Sim 5.1 + Isaac Lab, RSL-RL 5.0.1 PPO / simulation only (no hardware)
- Hypothesis and success criteria / 가설·성공 기준: the slow scripted support gait cannot balance on v2; a dynamic gait with no reference, realistic joint speeds and step rewards can. Success = alternating qualified touchdowns at the commanded speed without falls in noise-free replay.
- Commands, initial pose, floor, battery / 실행 명령·초기 자세·바닥·배터리: see [policy README](../../policies/dynamic-walk-v1/README.md); stance knee 0.45 rad; flat floor (friction 0.8/0.7); no battery model beyond mass
- Seed, repetitions and duration / seed·반복 횟수·시간: seed 42; 1024 robots × 1500 PPO updates (48 min); evaluation 20 × 20 s

![The trained policy walking, front view](media/dynamic-walking-v2/walk-front.png)

[Side view MP4](media/dynamic-walking-v2/walk-side.mp4) · [Front view MP4](media/dynamic-walking-v2/walk-front.mp4) · [1024 robots at the end of training](media/dynamic-walking-v2/crowd-1024-end.mp4) · [Before: shuffling policy](media/dynamic-walking-v2/before-shuffle-front.mp4) · [Before: scripted gait falls](media/dynamic-walking-v2/before-scripted-gait-falls-front.mp4)

## Summary / 요약

**English.** For the first time SNU-GOM v2 walks in simulation with alternating steps:
1.05 m in 10 s at a 0.1 m/s command, 35 alternating touchdowns, no falls, no ankle roll
and the real paw shape. Earlier policies never lifted a foot. The cause was the scripted
gait, not the rewards: with flat soles and no ankle roll the legs cannot move the body
sideways over the standing foot, so a slow, balanced lean is impossible and the scripted
gait falls within ~2 s. The working recipe walks dynamically instead (quick 0.3 s steps),
with near-datasheet joint speeds, falls allowed during training and rewards for real steps.
**Simulation only**: joint speed limits are raised, the floor is flat and nothing has run
on hardware.

**한국어.** SNU-GOM v2가 처음으로 시뮬레이션에서 좌우 발을 번갈아 딛으며 걷습니다:
0.1 m/s 명령에서 10초 동안 1.05 m, 교대 착지 35회, 넘어짐 없음(발목 롤 없음, 실제 발바닥 형상).
이전 정책이 발을 들지 못한 원인은 보상이 아니라 스크립트 보행이었습니다. 발바닥이 평평하고
발목 롤이 없으면 다리가 몸통을 지지발 위로 옆으로 옮길 수 없어 느린 균형 이동이 불가능하고,
스크립트 보행은 약 2초 안에 넘어집니다. 해결책은 동적 보행(0.3초의 빠른 걸음), 데이터시트에
가까운 관절 속도, 학습 중 넘어짐 허용, 실제 걸음 보상입니다. **시뮬레이션 결과일 뿐이며**
관절 속도 한계를 높였고 평지에서만 시험했으며 실제 로봇에서는 실행하지 않았습니다.

## Why the earlier policies shuffled / 이전 정책이 발을 끌던 이유

| Test (no policy unless stated) / 시험 | Result / 결과 |
| --- | --- |
| Scripted support gait alone, 132 g feet (`scripts/probe_reference_load.py`) | Falls at 2.1 s; the "lifting" foot keeps 30–40% of body weight; body shifts ~6 mm sideways (≥33 mm needed) |
| Same, 75 g feet (`--paw-mass 0.035`) | Falls at 1.3 s; swing load dips to 8% only briefly |
| Static lean with both hip rolls, then fold the lighter leg (`scripts/probe_weight_shift.py`) | Every tilt ≥ 5.7° topples (body tilt reaches 45°, no non-foot contact); 2.9° holds but the lighter foot keeps ~30% |
| Same with hip roll limit 0.30 N·m (2×) | Identical: torque is not the limiter |
| Same with the real paw underside (`--paw-collision mesh`) | Stands; still topples at ~6–8° |
| PPO stages following the script (stand → follow gait → reward lift → lighter paws) | All survive, 0 qualified touchdowns, max sole lift ≤ 1.3 mm |
| Placo ZMP walk (`tools/placo_gait.py`) | Plans 89 mm lateral CoM sway; solved motion achieves **0.4 mm** |

The Placo result is purely kinematic: with both soles flat, five-joint legs without ankle
roll cannot translate the hips sideways relative to the feet. Following the scripted gait
meant falling, so PPO learned to suppress it.

Placo 결과는 순수 기구학 결과입니다. 두 발바닥이 평평하면 발목 롤 없는 5축 다리는 엉덩이를
발에 대해 옆으로 옮길 수 없습니다. 스크립트를 따르면 넘어지므로 PPO는 이를 억제하도록 학습했습니다.

![Placo kinematic gait: feet step, body stays centred](media/dynamic-walking-v2/placo-flat-feet-no-sway.png)

## What changed / 변경 사항

All options are opt-in and sim-only; defaults reproduce earlier runs.
모든 옵션은 선택 사항이며 시뮬레이션 전용입니다. 기본값은 이전 실행을 재현합니다.

| Option / 옵션 | Purpose / 목적 |
| --- | --- |
| `--datasheet-speed` | Leg speed limits XL330 6.0 / XC330 4.5 rad/s instead of the provisional 1 rad/s (datasheet no-load ≈ 10.8 / 8.5 rad/s at 5 V; corrected 2026-12-02). A 0.3 s step needs ~4 rad/s. |
| `--paw-collision mesh` | Convex hull of the paw underside (flat ~44 × 56 mm pad + rounded rim, ≤ 64 vertices) instead of the 36 × 49 mm sole box (`snu_gom_walk/paw_hull.py`) |
| `--rocker-radius R` | Optional BD-X-style sole curved across the width (tested at 50 mm) |
| `--relaxed-termination` | End only on non-foot contact, base < 8 cm or tilt > 75° (BD-X ends on torso/head contact) |
| `--step-rewards` | Air time per touchdown (> 80 ms), single support while moving, 0.1 m/s velocity tolerance |
| `--paw-mass M` | Paw shell mass override (TPU at ~15% infill ≈ 35 g vs the 92 g estimate) |
| `tools/placo_gait.py` | Placo (Rhoban, MIT) walk-pattern generator for the v2 URDF; own venv |

The velocity-tracking tolerance mattered: at 0.025 m/s, a robot standing still under a
0.1 m/s command earned ~1e-7 of the reward and had no gradient toward moving.

속도 추종 허용 오차가 중요했습니다. 0.025 m/s에서는 0.1 m/s 명령을 받은 정지 로봇이 보상의
~1e-7만 받아 움직일 방향 정보가 없었습니다.

## Results / 결과

Training (1024 robots, statistics include exploration noise) / 학습 통계:

| Update | Forward speed (cmd 0.1) | Alternating touchdowns / robot / s | Episode length |
| --- | --- | --- | --- |
| 106 | 0.014 m/s | ~0.03 | 9.9 s |
| 203 | 0.080 m/s | ~1.9 | 9.9 s |
| 409 | 0.089 m/s | ~1.0 | 10 s |
| 1499 | 0.091 m/s | ~0.35 | 10 s |

Noise-free 10 s replays / 노이즈 없는 10초 재생:

| Checkpoint | Forward | Sideways | Touchdowns L/R | One foot down | Both feet down |
| --- | --- | --- | --- | --- | --- |
| update 400 | 1.08 m | −42 mm | 19 / 21 | 95% | 5% |
| update 1499 (`dynamic-walk-v1`) | 1.05 m | −97 mm | 17 / 18 | 98% | 2% |

Evaluation, `scripts/play.py`, 20 trials × 20 s, flat floor, noise-free / 평가(20회 × 20초):

| Trial / 시행 | Success / 성공 | Distance & time / 거리·시간 | Current, voltage, temperature / 전류·전압·온도 | Tether/human intervention / 줄·사람 개입 | Logs / 로그 |
| --- | --- | --- | --- | --- | --- |
| 1–20 (sim) | 20 / 20 survived, walking | 2.08 m mean (2.07–2.10) in 20 s = 0.104 m/s at 0.1 m/s command; speed error 0.014 m/s | not modelled | none (simulation) | [eval JSON](data/dynamic-walking-v2-eval-20x20s.json) |

- Peak sole lift 16.8 mm (min over trials 16.5 mm); both feet down 1.7% of the time.
- Qualified touchdowns (strict clearance + air-time check): 12.1 per trial (8–20); 4.8 alternating pairs.
- Drift: −243 mm sideways per 20 s, always to the right; heading −3.5° (−6.2 to −0.7°).
- Peak torque 0.27 N·m (the sim XC330 limit); peak measured joint speed 8.2 rad/s, above the
  6 rad/s cap (PhysX overshoot, needs checking before hardware).

- 최고 발바닥 높이 16.8 mm, 양발 접지 1.7%. 엄격한 착지 판정 기준 시행당 12.1회(8–20), 교대 4.8쌍.
- 20초당 오른쪽으로 −243 mm 이동, 방향 −3.5°. 최대 토크 0.27 N·m, 측정 최대 관절 속도 8.2 rad/s
  (제한 6 rad/s 초과, PhysX 오버슈트로 실물 전 확인 필요).

Sole comparison from scratch, same recipe / 같은 조건의 발바닥 비교: the real paw underside walks
by update ~200; a 50 mm rocker sole rocks onto one foot but never lifts the other (0 air time,
exploration collapsed to 0.08 by update 208, stopped). The current paws do not need a rocker.

실제 발바닥은 약 200회 업데이트에서 걷기 시작했고, 50 mm 로커 발바닥은 한쪽으로 기울기만 하고
반대 발을 들지 못했습니다(공중 시간 0, 208회에 탐색 0.08로 수렴, 중단). 현재 발 형상으로 충분합니다.

## Follow-ups: calmer gait, walk/stop, short hip link / 후속: 안정된 보행·정지·짧은 엉덩이 링크

Fine-tunes from `dynamic-walk-v1` (commits `f9764d5`, `495c5c1`). Metrics are from 10 s noise-free
replays at 0.1 m/s (`tools/gait_metrics.py`); "stopped" is 1–6 s after the command drops to 0 at 6 s.
`dynamic-walk-v1`에서 이어 학습했습니다. 0.1 m/s 노이즈 없는 10초 재생 기준이며, 6초에 정지 명령 후 1–6초 구간을 정지로 측정했습니다.

| Policy / 정책 | Speed | Torso roll RMS (p2p) | Sideways sway | Both feet down | Leg joint speed, stopped |
| --- | --- | --- | --- | --- | --- |
| `dynamic-walk-v1` | 0.105 m/s | 7.1° (20.9°) | 1.6 mm | 2% | — (never stops) |
| + natural rewards, head stabilization, walk/stop | 0.100 m/s | 7.7° (23.8°) | 4.5 mm | 10% | 1.02 rad/s |
| + action filter (α 0.5), 1.2 cm lift | 0.102 m/s | 7.5° (21.8°) | 1.9 mm | 11% | 0.56 rad/s |
| + action-rate weight 1.0 (latest) | 0.104 m/s | 7.4° (22.3°) | 10.1 mm | 5% | 0.45 rad/s |
| v1 short hip link (`--hip-pitch-shift -0.006`), same paws | 0.100 m/s | 7.2° (20.7°) | 3.9 mm | 2% | — |

- **Walk then stop works**: after the stop the robot plants both feet and stands still (no measurable
  drift, roll < 0.1°). [Front](media/dynamic-walking-v2/walk-then-stop-front.mp4) ·
  [side](media/dynamic-walking-v2/walk-then-stop-side.mp4).
- **The side-to-side motion is torso roll** (~±10° per step); the body barely translates. Every variant
  rolls 7.1–7.7° RMS: without ankle roll, rocking is how a foot gets lifted, so roll penalties fight
  stepping. Pitch and heading wobble are already < 0.5°; there is no neck roll joint, so head
  stabilization cannot level the head.
- **Leg chatter**: the policy flipped knee targets every 50 Hz step at the 4.5 rad/s rate limit
  (dominant 25 Hz). Filtering plus a 10× action-rate penalty cut standing leg-joint speed from
  1.02 to 0.45 rad/s RMS; the left knee still dithers ~5°.
- **Short hip link**: 20/20 trials, 1.99 m in 20 s, +153 mm drift, +7° heading, 10.6 mm lift; it
  learned faster early but the final gait and roll match v2. No gait reason to return to it.

- **걷기 후 정지 성공**: 정지 후 양발을 딛고 멈춰 섭니다(이동 측정 불가 수준, 롤 0.1° 미만).
- **좌우 흔들림은 몸통 롤**(걸음당 약 ±10°)이며 몸통 이동은 거의 없습니다. 모든 변형이 7.1–7.7° RMS로
  같습니다. 발목 롤이 없으면 몸을 흔들어야 발을 들 수 있어 롤 감소 보상이 걸음과 충돌합니다. 피치·방향
  흔들림은 0.5° 미만이며 목 롤 관절이 없어 머리를 수평으로 유지할 수 없습니다.
- **다리 떨림**: 정책이 50 Hz마다 무릎 목표를 최대 속도로 뒤집었습니다(25 Hz). 필터와 10배 동작 변화
  벌점으로 정지 시 다리 관절 속도가 1.02 → 0.45 rad/s RMS로 줄었고 왼쪽 무릎은 아직 약 5° 흔들립니다.
- **짧은 엉덩이 링크**: 20/20 성공, 20초 1.99 m, 최종 보행과 롤은 v2와 같습니다. 되돌릴 보행상 이유가 없습니다.

## Failures and next changes / 실패 사례와 다음 변경

- Rocking (~7.5° roll RMS) is intrinsic without ankle roll: accept it as character, or add a neck
  roll motor so the head stays level (testable in simulation first).
- Remaining chatter (left knee) needs a stand-still joint-speed penalty or stronger smoothing.
- Sideways drift (≈ 0.24 m per 20 s, always to the right) and heading drift need a heading/lateral correction.
- Before hardware: BAM actuator models, push and friction randomization, motor temperature and
  current limits, and a check that 6 / 4.5 rad/s under load is realistic for XL330 / XC330.

- 발목 롤이 없으면 흔들림(롤 약 7.5° RMS)은 본질적입니다. 캐릭터로 받아들이거나 머리를 수평으로 유지할 목 롤
  모터를 추가할 수 있습니다(먼저 시뮬레이션으로 확인 가능).
- 남은 떨림(왼쪽 무릎)은 정지 시 관절 속도 벌점이나 더 강한 평활화가 필요합니다.
- 20초당 약 0.24 m의 오른쪽 이동과 방향 틀어짐 보정이 필요합니다.
- 실물 전: BAM 액추에이터 모델, 외란·마찰 무작위화, 모터 온도·전류 한계, 부하 시 6 / 4.5 rad/s가
  XL330 / XC330에 현실적인지 확인이 필요합니다.

Record successful simulator execution separately from successful standing/walking.
시뮬레이션 실행 성공과 기립/보행 성공을 별개로 기록합니다.
