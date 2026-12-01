# Robust walk v1 (hardware-ready candidate)

Research checkpoint, **simulation only, not yet run on hardware**. Walks and stops on v2 with
Dynamixel motor models, randomized physics, pushes, sensor noise and control delay, including a
6 mm carpet edge. See [the experiment report](../../docs/experiments/hardware-readiness-v2.md).

Training chain (each stage `--init-from` the previous): dynamic-walk-v1 → walk/stop + natural rewards
→ action smoothing → neck roll + arm swing → hardware motors + carpet 2 / 4 / 6 mm → physics
randomization → full randomization (this checkpoint, 800 updates).

| Test (10 s, 0.1 m/s command, home scene with 0.6 m × 6 mm rug) | Result |
| --- | --- |
| Full randomization on (5 trials) | 5/5 no falls, 0.98–1.07 m |
| Nominal | 0.101 m/s, head roll 1.9° RMS (torso 10°), both feet down 19% |
| Walk, then stop at 6 s | stands still: 2 mm drift, leg joint speed 0.004 rad/s |

Key settings: `--actuator-model hardware --bam-kp 3200` (BAM M1 XL330 + datasheet XC330 estimate,
5 V, firmware P gain 3200 - the Dynamixel default 400 cannot hold the robot up), `--neck-roll`
(sim-only extra neck motor), `--natural-arms`, `--smooth-actions --action-rate-weight 1.0`,
`--randomize`, `--scene home --carpet --carpet-length 0.6`, `--paw-collision mesh`.

```bash
"$SNU_GOM_PYTHON" scripts/play.py --checkpoint policies/robust-walk-v1/model.pt --seconds 20 --episodes 20 --headless
```

The neck roll joint does not exist on the current CAD; without it, set `neck_roll` off and expect the
head to roll with the torso. Load only trusted checkpoints. If source hashes change, use the
introducing commit (`git log --diff-filter=A -- policies/robust-walk-v1/model.pt`).
