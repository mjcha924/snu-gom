# Dynamic walk v1 (first stepping policy)

Research checkpoint, **simulation only, not a validated hardware controller**.
First SNU-GOM v2 policy that walks with alternating steps on flat ground.
No ankle roll, no reference gait; real paw underside collision.

Trained from scratch: 1024 environments, seed 42, 1500 PPO updates (49.2 M
transitions, 48 min on an RTX 5080). TorchScript action equivalence passes.
See the [experiment report](../../docs/experiments/dynamic-walking-v2.md).

Recipe (all opt-in flags of `scripts/train.py`, defaults unchanged):

```bash
python -u scripts/train.py --task walk --speed 0.1 --gait-period 0.6 --foot-clearance 0.02 \
  --stance-knee 0.45 --xc330-effort 0.27 --datasheet-speed --relaxed-termination --step-rewards \
  --saturation-penalty 1.0 --paw-collision mesh --entropy-coef 0.01 \
  --num-envs 1024 --iterations 1500 --record-training-steps 400 --headless
```

- `--datasheet-speed`: sim-only leg speed limits XL330 6.0 / XC330 4.5 rad/s
  (provisional URDF value 1.0 rad/s; datasheet no-load ~10.8 / ~6.8 rad/s at 5 V).
- `--xc330-effort 0.27`: sim-only effort limit for hip pitch and knee (XC330-M288-T).
- `--paw-collision mesh`: each sole box replaced by a convex hull of the paw
  underside (flat pad + rounded rim), built by `snu_gom_walk/paw_hull.py`.
- `--relaxed-termination`: episodes end only on non-foot contact, base < 8 cm or tilt > 75°.
- `--step-rewards`: air time per touchdown (> 80 ms) and single support while moving;
  0.1 m/s velocity-tracking tolerance (was 0.025 m/s, which gave a standing robot no gradient).

Evaluation (20 trials × 20 s, flat, noise-free): 20/20 survive, 2.08 m mean in 20 s
(0.104 m/s at a 0.1 m/s command), peak sole lift 16.8 mm, both feet down 1.7% of the
time, −243 mm sideways drift per 20 s (always right), heading −3.5°. 10 s replay:
35 alternating touchdowns (17 L / 18 R).

```bash
"$SNU_GOM_PYTHON" scripts/play.py --checkpoint policies/dynamic-walk-v1/model.pt --seconds 20 --episodes 20 --headless
```

Load only trusted checkpoints. If source hashes change, use the introducing commit found
with `git log --diff-filter=A -- policies/dynamic-walk-v1/model.pt`; do not bypass the
source/model/settings checks.
