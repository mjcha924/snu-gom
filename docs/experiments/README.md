# Experiment reports / 실험 보고서

Newest first. All results are **simulation only** unless a report says otherwise. / 최신순. 별도 표시가 없으면 모두 시뮬레이션 결과입니다.

| Report | What it shows | Robot |
| --- | --- | --- |
| [Sim-to-real walk](sim2real-walk.md) | Current walk (`paw-stride-v2`): the walk retrained with build errors (delay, joint zeros, IMU filter, motor strength); stress test | v2_direct_paw |
| [Sitting down and standing up](sit-stand.md) | Sits down from standing in 0.8 s (128/128); stands from crouches but not yet from sitting or lying | v2_direct_paw |
| [Protective fall](protective-fall.md) | A policy that falls safely: head kept off the floor in forward and side falls, softer landings | v2_direct_paw |
| [Get-up feasibility](getup-statics.md) | Static torque and balance for rising from a squat: motors have a 3× margin; balance below 90 mm hip height is the limit | v2_direct_paw |
| [Curved-paw walking](curved-paw-walking.md) | Previous walk (`paw-stride-v1`): even 93 mm strides on the curved paws, push timing, turn-rate correction | v2_direct_paw |
| [Greeting motions](../../expressions/README.md) | Wave, salute, bow, peekaboo and more, balanced by the crouch policy | v2_direct_paw |
| [Crouch](crouch-v1.md) | Crouches to a commanded height and stands back up | v2_direct_rom |
| [v2_direct walking](v2-direct-walking.md) | Flat-foot walk: level, turns by angle, resists small pushes | v2_direct, v2_direct_rom |
| [Hardware readiness](hardware-readiness-v2.md) | Motor models, randomization, carpet edge, failed get-up attempts | v2 |
| [Dynamic walking](dynamic-walking-v2.md) | First alternating steps, turning, steering | v2 |
| [BAM actuators](bam-actuators.md) | XL330 motor model adapter | v1 |
| [Hip spacing proposal](hip-spacing-proposal.md) | Clearance idea, not applied | v1 |
| [Flat-floor recovery](flat-recovery.md) | Why scripted weight shifts failed | v1 |
| [Walking stall diagnosis](walking-stall-diagnosis.md) | Why early rewards favoured standing | v1 |
| [Reduced imitation weight (v7A)](reference-weight-v7a.md) | Near-standing, not walking | v1 |
| [Stepping v5 diagnostics](stepping-v5-diagnostics.md) | One foot lifts, then falls | v1 |
| [Support v4](support-v4.md) · [Stepping v2](stepping-v2.md) | Earlier guided stepping | v1 |
| [First Isaac baseline](isaac-headless-baseline.md) | Slides without lifting its feet | v1 |

New report: copy [TEMPLATE.md](TEMPLATE.md).
