# ROM walk fast v1 (0.16 m/s)

Research checkpoint, **simulation only, not run on hardware**. Walks at 0.16 m/s with a 0.65 s gait cycle (measured same-foot stride about 50 mm), turns in
place by a commanded angle and stops. Fine-tuned for 500 updates from `rom-walk-v2` at the higher speed. It overshoots a 90° turn by
about 7°. Results: [v2_direct walking](../../docs/experiments/v2-direct-walking.md). The `snu_gom_walk` code was last changed in commit `2c28faf`.

**The feet in this model touch the floor with a flat box, not the curved paw.** Load only trusted checkpoints.

```bash
SNU_GOM_MODEL=v2_direct_rom "$SNU_GOM_PYTHON" scripts/play.py --checkpoint policies/rom-walk-fast-v1/model.pt --seconds 15 --episodes 10 --headless
```
