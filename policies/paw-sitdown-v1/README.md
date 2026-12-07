# Sit-down and protective fall policies (`v2_direct_paw`)

Research checkpoints, **simulation only, not run on hardware**. Both control legs, neck pitch/yaw and arms (14 actions) at 50 Hz, with
the 49-number observation from [skills/sitstand.py](../../skills/sitstand.py). They were trained with the mascot shell as collision
hulls. Those shell files are not in this repository: set `SNU_GOM_SHELL` to the folder that holds them.

| Folder | Run | What it does |
|---|---|---|
| `paw-sitdown-v1` | `sitdown_c` | Standing to a teddy-bear sit (legs out front). With randomized physics: seated in 128/128 robots from standing in a median 0.8 s, landing at 1.4× body weight; 119/128 from a crouch |
| `paw-fall-v1` | `fall_b` | Falls safely after a push it cannot recover from. See [the report](../../docs/experiments/protective-fall.md) |

- **Action mapping:** `paw-sitdown-v1` maps hip pitch, knee and ankle to the full joint range (`skill_actions: full_pitch` in its
  config). `paw-fall-v1` uses a symmetric 1.2 rad hip and knee scale (`sit_leg_scale: 1.2`). The evaluation script reads both
  settings from `config.json`.
- **Command input:** `paw-sitdown-v1` only ever saw command 1 (sit). Give it the sit command from the start. Standing back up
  needs a different policy, which is still in training.

```bash
SNU_GOM_MODEL=v2_direct_paw SNU_GOM_SHELL=<shell folder> python scripts/sit_eval.py --checkpoint policies/paw-sitdown-v1/model.pt \
  --start standing --schedule "[[0,1]]" --seconds 5 --envs 64 --out /tmp/sitdown
SNU_GOM_MODEL=v2_direct_paw SNU_GOM_SHELL=<shell folder> python scripts/sit_eval.py --task fall --checkpoint policies/paw-fall-v1/model.pt \
  --push 1.0 0 --envs 32 --seconds 3 --out /tmp/fall
```

Load only trusted checkpoints.
