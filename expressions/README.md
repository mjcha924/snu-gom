# Greeting motions

**Simulation only, not run on hardware.** `motions.py` scripts the two one-joint arms, head yaw and pitch, and body height. The crouch
policy (`policies/paw-crouch-v1`) balances the legs. Robot model: `v2_direct_paw`.

| Motion | What it does | Standing, randomized physics |
|---|---|---|
| `wave` | Small dip, right arm waves, head turns toward it | 256/256 |
| `salute` | Dip, arm up, chin up, nod | 256/256 |
| `bow` | Arms back, body sinks 35 mm, head down (인사) | 256/256 |
| `happy_bounce` | Bounces 18 mm with alternating arms | 256/256 |
| `peekaboo` | Crouches 48 mm behind its arms, peeks both ways, pops up | 256/256 |
| `curious` | Lowers 20 mm, looks both ways, double nod | 256/256 |
| `wave_high`, `salute_high` | Arm to 90 deg, hand above the shoulder; **bare printed arm only** | 256/256 each |

Every motion also finished 64/64 in nominal physics. Walk, stop, greet, walk on with `paw-stride-v1` (wave, bow and peekaboo tested):
64/64 nominal, 251/256 randomized. All five falls are 1.0-1.4 s after the handover from walking to crouching. Switching directly did
best; with the wave, cross-fading over 0.3, 1 and 2 s gave 241, 242 and 180 of 256. Standing 1, 2 or 4 s after stopping before the handover gave 254, 251 and 251 of 256, too close to call.

## The head offset must be hidden from the policy

In training the neck pitch always mirrored the torso pitch, so the policy treats a nod as the body tipping. With the scripted head angle
visible (`--show-neck`), salute, bow, happy_bounce and peekaboo fell 64/64. `scripts/express.py` subtracts the scripted neck offset and its
speed from the policy's observation. The real robot's control loop must do the same.

## Arm range

The shoulder axis is tilted 30 deg, so a forward swing also brings the hand up and inward. The URDF limit of +-60 deg is a placeholder.
CAD check, first angle where the arm is within 5 mm of the head, over nine head poses: mascot arm shell 65-90 deg, bare printed arm 105-135 deg.
At 100 deg the bare hand still touched the head's collision shape in simulation during the nod (about 10 N), so the high motions stop at 90.
They widen the shoulder limit in simulation only. Cables and screws are not in the check.

```bash
SNU_GOM_MODEL=v2_direct_paw "$SNU_GOM_PYTHON" scripts/express.py --motion bow --crouch policies/paw-crouch-v1/model.pt --out reports/express/bow
# walk in, greet, walk on: add --walk policies/paw-stride-v1/model.pt
```
