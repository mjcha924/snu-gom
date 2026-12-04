# v2_direct_rom: pitch joint limits from CAD clearance (2026-12-02)

Select with `SNU_GOM_MODEL=v2_direct_rom`. Only joint limits differ from `v2_direct`. Meshes, masses, inertias,
joint frames and motors are identical. `v2_direct` is unchanged, so its checkpoints stay valid.
To fine-tune a `v2_direct` checkpoint on this model, use `--transfer-model`.

**Seeing the head:** the supplied direct-mount package has no head shell visuals. `snu_gom_v2_direct_rom_full_relative.urdf` adds the
v2 head shell, ears and nose as visuals only. Masses, collisions and joints are identical, so train with the normal file. The new
head support plate pokes through the old shell at the front and back.

## What changed (degrees)

| Joint | v2_direct | v2_direct_rom | Why |
|---|---|---|---|
| hip pitch, both (+ = leg forward) | -45 .. 45 | **-25 .. 100** | Backward: parts start touching at about 25-26 deg. Forward: first contact about 110 deg (knee motor and belly). |
| left knee (+ = normal bend) | -60 .. 60 | **-60 .. 115** | First contact about 125 deg (knee motor and shank spacer). |
| right knee (- = normal bend) | -60 .. 60 | **-115 .. 60** | Same as left; the joint axis is mirrored. |
| ankle pitch, both | -25 .. 25 | **-45 .. 45** | First contact about 75 deg back, 85 deg forward. |

The old values were placeholders (`PREVIEW_ONLY_CONFIRM`, "NOT checked mechanical limits"), not hardware limits.
Hip yaw, hip roll, neck and shoulders were not studied and are unchanged.

## Spacers ("h connectors"): kept

- The thigh spacer does touch the hip motor when the leg swings back. But the green hip roll-to-pitch link also
  touches the inner thigh plate at about 30 deg, so removing the spacer alone gains only a few degrees.
- The spacer ties the two thigh side plates together. Removing it would probably make the thigh less stiff (not analysed).
- The shank spacer only touches at about 125 deg of knee bend, so it limits nothing useful.
- Option for a later CAD revision, if more backward swing is wanted: move the thigh spacer 8 mm toward the knee
  (its own first contact moves from about -35 to -55 deg in a 5 deg sweep of the left leg, still clear of the knee
  motor) AND trim the inner thigh plate / green link. The URDF keeps the current parts until the CAD is changed.

## How it was checked

Overlap volume of the URDF visual meshes (growth over the neutral pose). First contacts: 5 deg steps, left leg, 5 mm3
threshold; backward hip refined in 1 deg steps on both legs. Combined poses: 126 per leg over hip, knee and ankle pitch
(hip -25..100, knee -60..115, ankle -45..45), each leg against itself and the torso.

- All poses with a straight or normally bent knee are clear.
- **Known clash inside the limits:** hip 75 deg or more forward with the knee bent the wrong way (30-60 deg); the foot
  or shank hits the belly/torso. Simulation self-collision is enabled, but collision shapes are simpler than the CAD.
- The reverse knee range (60 deg) was kept because the current walk uses up to about 31 deg of it on the left knee.

Static crouch estimate (feet flat, balanced, both legs sharing load): body drop 20 mm with the old limits, 57 mm with
hip 80 / knee 105 / ankle 25, 70 mm with hip 90 / knee 120 / ankle 30. 120 deg of knee is slightly beyond the new
limit. These figures did not keep the robot balanced over its feet with a level torso; the crouch task reaches 28 mm upright and
52.6 mm with a 10 deg forward lean. Knee torque is about 0.28-0.29 N.m per leg, against an ESTIMATED 0.92 N.m XC330 stall torque. Holding it for long
may heat the motor.

## Not checked

Cables, screws, print tolerances, left leg against right leg, pitch combined with hip roll or yaw, and
real hardware. Effort (0.15 N.m) and velocity (1 rad/s) in the URDF are still placeholders; training uses the
hardware motor model instead.

## Mascot shell: likely the tighter limit (estimate, 2026-12-02)

The shell is NOT in this URDF's collision shapes, and the limits above ignore it. Checked separately with convex hulls of
the mascot CAD parts (mascot_2.1.1), left leg, both leg shell pieces assumed rigid and fixed to the foot link:

- The upper leg shell overlaps the belly shell from about hip 20 deg forward / knee 20 deg, and increasingly in deeper
  crouches (hip 45 / knee 45: about 14 cm3; hip 90 / knee 110: over 100 cm3).
- Backward hip to -25 deg is clear with the knee straight or at 60 deg. Knee 60 deg with the hip at 0 is clear.
- Each arm shell already overlaps the body shell slightly at neutral (about 1.1 cm3) and more when turned one way
  (left: positive, right: negative shoulder angle).

So a deep crouch, sitting and getting up need the shell to be soft, cut away, or split at the thigh. Where the leg shells
attach and what they are made of are assumptions, not design facts. Walking poses with hip flexion above about 20 deg
may already touch. Get-up training must add collision for the body, belly, arm, leg and head shells.
