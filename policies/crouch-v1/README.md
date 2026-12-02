# Crouch v1

Research checkpoint, **simulation only, not run on hardware**. Moves to a commanded height with both feet planted, up to 52.6 mm
lower, and stands back up. Results: [crouch report](../../docs/experiments/crouch-v1.md).

Trained from scratch on `v2_direct_rom`, 1024 robots, 800 updates, code as in commit `17f642d`. `model.pt` is the RSL-RL checkpoint,
`policy_jit.pt` the TorchScript export, `config.json` the full settings. It is a separate policy from the walk.
Switching between the two works in simulation when their joint targets are cross-faded over 1 s (`tools/skill_switch.py`). Load only trusted checkpoints.
