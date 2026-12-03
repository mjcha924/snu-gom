<div align="center">

# SNU GOM · 스누곰

**A small bear-inspired robot that walks, looks at people and interacts at home.**

<img src="docs/media/walk-flat.gif" alt="SNU GOM walking at 0.13 m/s in simulation" width="560">

[How it learned to walk](docs/RL.md) · [Experiments](docs/experiments/README.md) · [Setup and training](HEADLESS_TRAINING.md) · [Contributing](CONTRIBUTING.md)

[English](#english) · [한국어](#한국어)

</div>

<table>
<tr>
<td width="33%"><img src="docs/media/turn.gif" alt="Turning 90 degrees"></td>
<td width="33%"><img src="docs/media/rug.gif" alt="Stepping onto a rug"></td>
<td width="33%"><img src="docs/media/walk-crouch-walk.gif" alt="Walk, crouch, walk again"></td>
</tr>
<tr>
<td align="center">Turns by a commanded angle</td>
<td align="center">Steps onto a 6 mm rug (earlier robot and policy)</td>
<td align="center">Walks, crouches, stands up and walks on</td>
</tr>
</table>

*All clips are simulation, not a real robot. 모든 영상은 시뮬레이션입니다.*

<a id="english"></a>

## Status (3 December 2026)

Everything below is **simulation only**. No policy has run on a real robot.

| Skill | Status |
| --- | --- |
| Walk and stop | Works: 0.13 m/s, about ±1.0° side-to-side roll in a demo run, measured same-foot stride of about 41 mm, 2.54 m in 20 s with 55 mm sideways drift (10 of 10 walks) |
| Turn in place by an angle | Works: 30 / 45 / 90° commands gave 33.5 / 42.4 / 86.0° |
| Small pushes | Stays up for sudden speed changes of 0.3–0.6 m/s, depending on direction |
| Faster walk | 0.158 m/s at about ±1.2° roll, measured same-foot stride of about 50 mm (10 of 10 for 15 s); overshoots a 90° turn by 7° ([policy](policies/rom-walk-fast-v1/README.md)) |
| Crouch | Works: follows a commanded height down to 53 mm lower ([report](docs/experiments/crouch-v1.md)). Separate policy. Walk → crouch → walk works in simulation with a 1 s cross-fade between the policies |
| Get up from the floor | Does not work; paused until there is a model of the outer shell |
| Real robot | Not tried |

Details: [policy, progression and sources](docs/RL.md) · [v2_direct walking report](docs/experiments/v2-direct-walking.md) · [current walk](policies/rom-walk-v2/README.md) · [gentlest walk at 0.10 m/s](policies/cadence-walk-v1/README.md)

## The robot

| Part | Current model (`v2_direct_rom`) |
| --- | --- |
| Joints | 14: five per leg (hip yaw, roll, pitch, knee, ankle pitch), neck yaw and pitch, one shoulder per arm. No ankle roll. |
| Motors | 4 XC330-M288-T (hip pitch, knee), 10 XL330-M288-T (the rest), on regulated 5 V |
| Mass | 1.245 kg estimated from CAD and allowances, not weighed |
| Control | Policy at 50 Hz, physics at 500 Hz |

Choose a model with `SNU_GOM_MODEL`:

| Name | What it is |
| --- | --- |
| `v2_direct_rom` | Newest, [URDF file](snu_gom_description/urdf/snu_gom_v2_direct_rom_relative.urdf). Same as `v2_direct` with [joint limits from CAD clearance](snu_gom_description/docs/v2_direct_rom/CHANGES.md) |
| `v2_direct` | Direct-mount torso with the belly mechanism; the 0.10 m/s `cadence` walk was trained on it |
| `v2` (default) | Earlier robot with arms |
| `v1` | First supplied model, no arms |

Joint effort and speed limits in the URDF files are placeholders. The motor model used for training is in
[bam_actuator.py](snu_gom_walk/bam_actuator.py), and the motor and wiring notes are in [ELECTRONICS.md](docs/ELECTRONICS.md).

## Get started

```bash
git clone https://github.com/mjcha924/snu-gom.git
cd snu-gom
```

All meshes are included. Follow [HEADLESS_TRAINING.md](HEADLESS_TRAINING.md) to install Isaac Sim 5.1 and train.

## Where things are

| Folder | Contents |
| --- | --- |
| [snu_gom_description/](snu_gom_description/) | Robot models: URDF, meshes, masses, joint tables |
| [snu_gom_walk/](snu_gom_walk/) | Training environments: walking, crouching, getting up |
| [scripts/](scripts/) | Train, play and check |
| [policies/](policies/) | Saved policies, each with its own README |
| [docs/RL.md](docs/RL.md) | The policy, how it progressed, papers and open source behind it |
| [docs/experiments/](docs/experiments/README.md) | Reports, newest first |
| [docs/](docs/) | Electronics, human-robot interaction, mechanical design, research notes |
| [hardware/](hardware/), [firmware/](firmware/) | Parts list and electronics, firmware. The [parts list](hardware/bom/README.md) is based on older assumptions |
| [docs/legacy/](docs/legacy/README.md), [robot/](robot/), [motion/](motion/), [simulation/](simulation/), [assets/](assets/) | Earlier designs, kept for history. Do not mix with the current robot |

[WALKING_TRAINING_PLAN.md](WALKING_TRAINING_PLAN.md) is the November plan, kept as background.

---

<a id="한국어"></a>

## 현재 상태 (2026-12-03)

아래는 모두 **시뮬레이션 결과**이며, 실물 로봇에서 실행한 정책은 없습니다.

| 기능 | 상태 |
| --- | --- |
| 걷기·정지 | 가능: 0.13 m/s, 좌우 흔들림 시연 1회에서 약 ±1.0°, 측정 보폭(같은 발 기준) 약 41 mm, 20초에 2.54 m, 옆으로 55 mm (10회 모두 성공) |
| 각도 지정 제자리 회전 | 가능: 30 / 45 / 90° 명령에 33.5 / 42.4 / 86.0° |
| 약한 밀기 | 방향에 따라 0.3–0.6 m/s의 갑작스러운 속도 변화까지 버팀 |
| 더 빠른 보행 | 시뮬레이션 0.158 m/s, 좌우 흔들림 약 ±1.2°, 측정 보폭(같은 발 기준) 약 50 mm (15초 10회 모두 성공). 90° 회전은 약 7° 더 돎 ([정책](policies/rom-walk-fast-v1/README.md)) |
| 웅크리기 | 가능: 명령한 높이로 최대 53 mm까지 낮춤 ([보고서](docs/experiments/crouch-v1.md)). 보행과 별도 정책이며, 1초 동안 두 정책을 섞어 전환하면 시뮬레이션에서 걷기 → 웅크리기 → 걷기가 됨 |
| 넘어진 뒤 일어서기 | 아직 안 됨. 외피 모델이 나올 때까지 보류 |
| 실물 로봇 | 시도하지 않음 |

자세한 내용: [강화학습 소개](docs/RL.md#한국어-요약) · [v2_direct 보행 보고서](docs/experiments/v2-direct-walking.md) · [현재 보행 정책](policies/rom-walk-v2/README.md)

## 로봇

현재 모델은 `v2_direct_rom`입니다. 관절 14개(다리당 5개, 목 2개, 어깨 2개), 발목 롤 없음. 고관절 pitch와 무릎에 XC330-M288-T 4개,
나머지에 XL330-M288-T 10개를 5 V로 씁니다. 질량은 CAD 기반 추정값 1.245 kg이며 실측값이 아닙니다.
`SNU_GOM_MODEL`로 `v2_direct_rom`, `v2_direct`, `v2`(기본값), `v1` 중에서 고릅니다.
관절 한계 변경 이유는 [CHANGES.md](snu_gom_description/docs/v2_direct_rom/CHANGES.md)에 있습니다.

## 시작하기

저장소를 clone한 뒤 [설치·학습 안내](HEADLESS_TRAINING.md)를 따르세요. 메시 파일은 모두 포함되어 있습니다.
보고서는 [docs/experiments](docs/experiments/README.md), 정책은 [policies](policies/), 이전 설계는 [docs/legacy](docs/legacy/README.md)에 있습니다.
기여 방법은 [CONTRIBUTING.md](CONTRIBUTING.md)를 참고하세요.
