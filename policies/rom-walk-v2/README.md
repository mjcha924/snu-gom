# ROM walk v2 (0.13 m/s, flattest)

Research checkpoint, **simulation only, not run on hardware**. Walks at 0.13 m/s with a 0.65 s gait cycle (measured same-foot stride about 41 mm), turns
in place by a commanded angle and stops. Results: [v2_direct walking](../../docs/experiments/v2-direct-walking.md).

Trained on `v2_direct_rom` in two steps from `rom-walk-v1`: 600 updates with the 0.65 s gait cycle (`rom_walk_c`), then 500 updates with
a stronger tilt penalty (`--tilt-weight 250`, was 100). The `snu_gom_walk` code was last changed in commit `2c28faf`. `model.pt` is
the RSL-RL checkpoint, `policy_jit.pt` the TorchScript export, `config.json` the full settings (the starting checkpoint's path was shortened).

**The feet in this model touch the floor with a flat box, not the curved paw.** See
[foot contact shape](../../docs/experiments/v2-direct-walking.md#foot-contact-shape). Load only trusted checkpoints.

```bash
SNU_GOM_MODEL=v2_direct_rom "$SNU_GOM_PYTHON" scripts/play.py --checkpoint policies/rom-walk-v2/model.pt --seconds 20 --episodes 10 --headless
```
