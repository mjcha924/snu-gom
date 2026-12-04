# Cadence walk v1 (best flat-foot walk; the current walk is [paw-stride-v1](../paw-stride-v1/README.md))

Research checkpoint, **simulation only, not run on hardware**. Walks, turns in place by a commanded angle and stops.
Results: [v2_direct walking](../../docs/experiments/v2-direct-walking.md).

Trained on `v2_direct` at commit `26ba403`, 400 updates starting from `v2_direct_walk`. `model.pt` is the RSL-RL checkpoint,
`policy_jit.pt` the TorchScript export, `config.json` the full settings (the starting checkpoint's local path was shortened).

`scripts/play.py` refuses a checkpoint whose saved source hashes do not match, so check out that commit first:

```bash
git checkout 26ba403
SNU_GOM_MODEL=v2_direct "$SNU_GOM_PYTHON" scripts/play.py --checkpoint <path to>/model.pt --seconds 20 --episodes 10 --headless
```

Load only trusted checkpoints.
