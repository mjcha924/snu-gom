# ROM walk v1 (0.13 m/s)

Research checkpoint, **simulation only, not run on hardware**. Walks at 0.13 m/s (0.55 s cycle), turns in place by a commanded angle and stops.
Results: [v2_direct walking](../../docs/experiments/v2-direct-walking.md).

Trained on `v2_direct_rom`, 500 updates starting from `v2_direct_stride_b`, with the corrected XC330-M288-T motor model. The
`snu_gom_walk` code was last changed in commit `2c28faf`. `model.pt` is the RSL-RL checkpoint, `policy_jit.pt` the TorchScript export,
`config.json` the full settings (the starting checkpoint's local path was shortened).

**The feet in this model touch the floor with a flat box, not the curved paw.** See
[foot contact shape](../../docs/experiments/v2-direct-walking.md#foot-contact-shape). Load only trusted checkpoints.

```bash
SNU_GOM_MODEL=v2_direct_rom "$SNU_GOM_PYTHON" scripts/play.py --checkpoint policies/rom-walk-v1/model.pt --seconds 20 --episodes 10 --headless
```
