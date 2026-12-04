# Curved-paw policies (walk v1, fast walk v1, crouch v1)

Research checkpoints, **simulation only, not run on hardware**. All three use `v2_direct_paw`: the direct-mount robot standing on the
convex hull of the supplied curved paw (`meshes/v2/paw_shell.stl`, identical to the 30 November belly package), not the flat sole box.

| Folder | Run | What it does |
|---|---|---|
| `paw-walk-v1` | `paw_walk_d` | 0.13 m/s, 0.65 s gait cycle; roll ±1.5° in one demo run; a commanded 90° turn gave 98.9° |
| `paw-walk-fast-v1` | `paw_walk_e` | 0.16 m/s, 0.65 s gait cycle; roll ±1.8° in one demo run; a commanded 90° turn gave 87.0° |
| `paw-crouch-v1` | `paw_crouch` | Crouch and stand, separate policy; switching with a 1 s blend from `paw_walk_d` finished 504/512 |

`model.pt` is the RSL-RL checkpoint, `policy_jit.pt` the TorchScript export, `config.json` the full settings (checkpoint paths shortened).

## Foot weight is not settled

The model's foot link is 42.7 g, from the direct-mount package. The paw STL is 78.3 cm3 and already contains the v2 foot plate (48.1 of its
48.9 cm3 overlaps), so paw and plate must not be added together. The existing mass table puts the paw at 92 g (near-solid PLA); an earlier
note estimates about 35 g in TPU at 15% infill.

`paw_walk_d` was rerun, without retraining, with 43, 75, 92 and 110 g feet (inertia scaled with mass, centre of mass unchanged). No robot
fell without a push, and speed stayed at 0.131-0.134 m/s. At every weight, the largest survived backward push while standing was 0.3 m/s.
The other directions survived at least 0.5 m/s. That is one trial per push size. An earlier 43 g trial gave 0.5 m/s for
the backward push, so single trials vary. Turns, crouching and the fast walk were not tested with heavier feet.

Load only trusted checkpoints.

```bash
SNU_GOM_MODEL=v2_direct_paw "$SNU_GOM_PYTHON" scripts/play.py --checkpoint policies/paw-walk-v1/model.pt --seconds 15 --episodes 10 --headless
```
