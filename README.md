<div align="center">

# SNU GOM · 스누곰

**A 44 cm bear robot that walks, greets people and interacts at home.**

<img src="docs/media/paw-stride-v2-walk.gif" alt="SNU GOM walking on its curved paws in simulation" width="600">

[How it learned to walk](docs/RL.md) · [Experiments](docs/experiments/README.md) · [Greeting motions](expressions/README.md) · [Setup and training](HEADLESS_TRAINING.md)

[English](#english) · [한국어](#한국어)

</div>

<table>
<tr>
<td width="50%"><img src="docs/media/greetings.gif" alt="Bow, peekaboo, happy bounce and high wave"></td>
<td width="50%"><img src="docs/media/paw-stride-v2-route.gif" alt="Walking a route with turns"></td>
</tr>
<tr>
<td align="center">Greetings: bow, peekaboo, happy bounce, wave</td>
<td align="center">Walk, turn right 90°, walk, turn left 45°, walk while turning, stop</td>
</tr>
</table>

*All clips are simulation, not a real robot, shown without the outer body shell. 모든 영상은 시뮬레이션이며 외피 없이 보여 줍니다.*

<a id="english"></a>

## Status (7 December 2026)

Everything below is **simulation only**. No policy has run on a real robot.

| Skill | Status |
| --- | --- |
| Walk and stop | Works: 0.18 m/s, 100 mm strides, ±5.1° side-to-side roll, 10/10 straight walks of 13 s (drifts about 3 cm/s sideways). Trained with the errors a hand-built robot adds ([sim-to-real report](docs/experiments/sim2real-walk.md)) |
| Turn | Works: by an angle (45 / 90 / −90° gave 44.7 / 90.0 / −88.4°), in place at a set rate with a [correction table](controls/turn_rate_stride_v2.py), and while walking (14°/s gave 11–12°/s) |
| Pushes | Walking: a sudden 0.3 m/s speed change in any direction: 16/16 stay up; 0.5 m/s: 12/16. Standing: 0.5–0.6 m/s |
| Crouch | Works: down to 53 mm lower, separate policy. Switching from walking and back: 64/64, 62/64 with randomized physics |
| Greetings | Works: wave, salute, bow, peekaboo, happy bounce, curious look; arms and head scripted, crouch policy balances ([details](expressions/README.md)) |
| Get up from the floor | Does not work; paused until there is a model of the outer shell |
| Real robot | Not tried. The [robot runtime](deploy/README.md) reproduces the training environment step by step; the motor interface waits for the board choice |

Details: [curved-paw walking report](docs/experiments/curved-paw-walking.md) · [current walk policy](policies/paw-stride-v2/README.md) · [policy and progression](docs/RL.md)

## The robot

| Part | Current model (`v2_direct_paw`) |
| --- | --- |
| Size | About 44 cm tall, 27 cm across the arms, 19 cm front to back (with the body shell) |
| Joints | 14: five per leg (hip yaw, roll, pitch, knee, ankle pitch), neck yaw and pitch, one shoulder per arm. No ankle roll |
| Feet | Curved bear paws: the paw underside is the contact shape |
| Motors | 4 XC330-M288-T (hip pitch, knee), 10 XL330-M288-T (the rest), on regulated 5 V |
| Mass | 1.245 kg estimated from CAD and allowances, not weighed |
| Control | Legs: policy at 50 Hz. Arms and head: scripted. Physics at 500 Hz |

Choose a model with `SNU_GOM_MODEL`:

| Name | What it is |
| --- | --- |
| `v2_direct_paw` | **Current.** `v2_direct_rom` standing on the curved paws |
| `v2_direct_rom` | Direct-mount torso, [joint limits from CAD clearance](snu_gom_description/docs/v2_direct_rom/CHANGES.md), flat foot box |
| `v2_direct` | Direct-mount torso with the belly mechanism, flat foot box |
| `v2` (default) | Earlier robot with arms |
| `v1` | First supplied model, no arms |

Joint effort and speed limits in the URDF files are placeholders. The motor model used for training is in
[bam_actuator.py](snu_gom_walk/bam_actuator.py); motor and wiring notes are in [ELECTRONICS.md](docs/ELECTRONICS.md). On hardware,
set the motor P gain to about 3200 and D to 0 to match the simulation.

## Policies

| Policy | What it does |
| --- | --- |
| [`paw-stride-v2`](policies/paw-stride-v2/README.md) | **Current walk.** Walks, stops and turns; trained with build errors (delay, joint zeros, IMU) |
| [`paw-stride-v1`](policies/paw-stride-v1/README.md) | Previous walk: smoother (±3.0° roll), less tolerant of build errors. Kept as a fallback |
| [`paw-crouch-v1`](policies/paw-walk-v1/README.md) | Crouch and stand; also balances the greeting motions |
| [`paw-walk-v1`, `paw-walk-fast-v1`](policies/paw-walk-v1/README.md) | Earlier curved-paw walks (shorter, uneven steps) |
| [`cadence-walk-v1`](policies/cadence-walk-v1/README.md) and older | Flat-foot and earlier robots, kept for comparison |

## Get started

```bash
git clone https://github.com/mjcha924/snu-gom.git
cd snu-gom
```

All meshes are included. Follow [HEADLESS_TRAINING.md](HEADLESS_TRAINING.md) to install Isaac Sim 5.1, then:

```bash
export SNU_GOM_MODEL=v2_direct_paw
python scripts/play.py --checkpoint policies/paw-stride-v2/model.pt --seconds 13 --episodes 10 --headless
python scripts/express.py --motion bow --crouch policies/paw-crouch-v1/model.pt --out reports/express/bow
```

## Where things are

| Folder | Contents |
| --- | --- |
| [snu_gom_description/](snu_gom_description/) | Robot models: URDF, meshes, masses, joint tables |
| [snu_gom_walk/](snu_gom_walk/) | Training environments: walking, crouching, getting up |
| [expressions/](expressions/README.md), [controls/](controls/) | Scripted greeting motions; turn-rate correction |
| [scripts/](scripts/) | Train, play, greet and check |
| [policies/](policies/) | Saved policies, each with its own README |
| [docs/RL.md](docs/RL.md) | The policy, how it progressed, papers and open source behind it |
| [docs/experiments/](docs/experiments/README.md) | Reports, newest first |
| [docs/](docs/) | Electronics, human-robot interaction, mechanical design, research notes |
| [hardware/](hardware/), [firmware/](firmware/) | Parts list and electronics, firmware. The [parts list](hardware/bom/README.md) is based on older assumptions |
| [docs/legacy/](docs/legacy/README.md), [robot/](robot/), [motion/](motion/), [simulation/](simulation/), [assets/](assets/) | Earlier designs, kept for history. Do not mix with the current robot |

[WALKING_TRAINING_PLAN.md](WALKING_TRAINING_PLAN.md) is the November plan, kept as background. Contributions: [CONTRIBUTING.md](CONTRIBUTING.md).

---

<a id="한국어"></a>

## 현재 상태 (2026-12-07)

아래는 모두 **시뮬레이션 결과**이며, 실물 로봇에서 실행한 정책은 없습니다.

| 기능 | 상태 |
| --- | --- |
| 걷기·정지 | 가능: 0.18 m/s, 100 mm 보폭, 좌우 흔들림 ±5.1°, 13초 직진 10/10 성공(옆으로 초당 약 3 cm 밀림). 실물 제작 오차를 넣어 학습 ([보고서](docs/experiments/sim2real-walk.md)) |
| 회전 | 가능: 각도 지정(45 / 90 / −90° 명령에 44.7 / 90.0 / −88.4°), [보정표](controls/turn_rate_stride_v2.py)로 속도 지정 제자리 회전, 걸으면서 회전(14°/s 명령에 11–12°/s) |
| 밀기 | 걷는 중 아무 방향 0.3 m/s 충격에 16/16, 0.5 m/s에 12/16 버팀. 서 있을 때 0.5–0.6 m/s |
| 웅크리기 | 가능: 최대 53 mm까지 낮춤(별도 정책). 걷기와 전환 64/64, 무작위 물리 62/64 |
| 인사 동작 | 가능: 손 흔들기, 경례, 인사(절), 까꿍, 신나서 통통 튀기, 갸웃거리기 ([설명](expressions/README.md)) |
| 넘어진 뒤 일어서기 | 아직 안 됨. 외피 모델이 나올 때까지 보류 |
| 실물 로봇 | 시도하지 않음. [로봇 런타임](deploy/README.md)은 학습 환경과 매 스텝 같은 결과를 냅니다. 모터 인터페이스는 보드를 정한 뒤 작성합니다 |

## 로봇

현재 모델은 `v2_direct_paw`입니다. 키 약 44 cm, 관절 14개(다리당 5개, 목 2개, 어깨 2개), 발목 롤 없음, 곰 발바닥 곡면이 바닥에
닿습니다. 고관절 pitch와 무릎에 XC330-M288-T 4개, 나머지에 XL330-M288-T 10개를 5 V로 씁니다. 질량은 CAD 기반 추정값 1.245 kg이며
실측값이 아닙니다. 다리는 학습된 정책이, 팔과 머리는 스크립트가 움직입니다.

## 시작하기

저장소를 clone한 뒤 [설치·학습 안내](HEADLESS_TRAINING.md)를 따르세요. 메시 파일은 모두 포함되어 있습니다.
보고서는 [docs/experiments](docs/experiments/README.md), 정책은 [policies](policies/), 강화학습 설명은 [docs/RL.md](docs/RL.md#한국어-요약),
이전 설계는 [docs/legacy](docs/legacy/README.md)에 있습니다. 기여 방법은 [CONTRIBUTING.md](CONTRIBUTING.md)를 참고하세요.
