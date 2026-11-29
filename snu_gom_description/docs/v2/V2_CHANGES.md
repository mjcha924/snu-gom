# SNU GOM v2 model: arms + longer hip roll links

**Status: preview model, built and checked geometrically; the walking code
loads it by default, but it has not been run in Isaac Sim yet.** The v1 model
(`urdf/snu_gom_preview*.urdf`, `meshes/*.stl`, `config/*.csv`) is unchanged,
so existing policies and their recorded hashes stay reproducible.

| | v1 (current sim model) | v2 |
| --- | --- | --- |
| URDF | `urdf/snu_gom_preview_relative.urdf` | `urdf/snu_gom_v2_relative.urdf` (ROS: `urdf/snu_gom_v2.urdf`) |
| Actuated joints | 12 (10 leg + 2 neck) | **14** (+ `left/right_shoulder_joint`) |
| Rigid bodies | 13 | 15 (+ `left/right_arm_link`) |
| Hip roll→pitch link | 52.7 mm | **58.7 mm**; hip pitch joint and everything below **6.0 mm farther out per side** |
| Feet | foot plate + 15 g paw allowance | foot plate + **CAD paw shell** (now the ground contact, ~9 mm lower) |
| Estimated mass | 1.193 kg | **1.437 kg** (arms ≈ +90 g, paw shells ≈ +154 g net) |
| Hip yaw-link ↔ thigh, ±20° roll / ±45° pitch | intersects | **no contact, ≥ 2.73 mm** |

![v1 vs v2 front](media/v1_vs_v2_front.png)

## Sources

- `source/v2/final_assembly.urdf`: raw Onshape export "FINAL ASSEMBLY v2"
  (with arms), kept exactly as received. This export still had the **old
  short** hip links.
- `source/v2/skeleton_01_v2-1.step`: revised hip skeleton. **Not committed**:
  the repo keeps CAD in Onshape (`.gitignore`), and `hip_patch.json`
  records its SHA-256 instead. Its two green
  parts are the longer hip roll→pitch links. The only other change is that
  each hip pitch servo sits 6.0 mm farther out.
- `source/v2/hip_patch.json`: output of `tools/v2_hip_patch.py`.
  - The STEP frame is registered onto the export frame from 11 unchanged
    parts (0.50 mm max centroid residual).
  - Each side is then re-anchored on its hip-yaw group (0.14 mm RMS).
  - Each new link is written into its raw link frame.
  - The measured pitch-joint shift is −6.003 mm (right) and +6.003 mm
    (left), applied as a pure lateral move. The STEP hip sits about 0.5° off
    the export pose, and that sub-millimetre pose noise is dropped.

## Problems in the raw export, and what v2 does

| Problem in `final_assembly.urdf` | v2 |
| --- | --- |
| Masses use a density of 1 kg/m³ (robot total 0.84 **g**) | Per-part masses in `config/v2/component_masses.csv`; inertia tensors scaled to match |
| No collision geometry | 39 part-aligned boxes; each foot's first box is the paw shell's flat sole pad (see "Paw-shell soles") |
| Every leg joint `continuous`, no limits; effort/velocity = 1 | `revolute` with limits from `config/v2/joint_parameters.csv` |
| Boards, right shoulder servo and both arms attached by planar mates (two ±10 km prismatic joints + spin) | Boards and servos fixed. Each arm's spin becomes the shoulder revolute: its axis lies exactly on the servo horn axis (checked against the leg XL330s) |
| Paw shells hang off the ankle servo on their own free spin joint, so the export left each at an arbitrary pitch | Fixed to the foot and **seated flush**: each shell is rotated about the ankle axis until its flat sole pad is parallel to the foot plate's underside (left 4.21°, right 2.11°; residual 0.000°). **In Onshape, fasten the shells to the feet** so a re-export gets this right |
| Hip roll→pitch links are the old short version | Replaced from the revised STEP; pitch joints moved 6.0 mm |
| Raw names are auto-generated (`errored_part2___솔리드_모서리…`, `right_1__body1`, `평면_8_2`), with Korean/Chinese characters | Every body has a part name (`left_hip_yaw_to_roll_bracket`, `right_paw_shell`, …) |
| Raw names **reshuffle between exports**: in v2, `xl3302_v1_1__body1` became the left shoulder servo (it was the left knee servo in v1), and the foot names swapped | `config/v2/part_names.csv` stores each part's expected position. The build fails if any raw body is more than 0.5 mm from it |
| CAD left/right labels are **viewer-relative**: `04_left_torso_rail` and the STEP's 左髋 ("left hip") are on the robot's right | Names use the robot frame: +X forward (nose), +Y robot left, +Z up |
| Each neck servo is split into 15 separate bodies, 6 of them on `root` | Merged into the neck rigid bodies; visuals kept as `neck_*_motor_part_NN` |
| ROS 1 launch file for package `final_assembly` | Not used; meshes use `package://snu_gom_description/meshes/v2/` |

## Naming

- **Joints:** `<side>_<hip_yaw|hip_roll|hip_pitch|knee_pitch|ankle_pitch|shoulder>_joint`
  and `neck_yaw_joint` / `neck_pitch_joint`. The leg and neck names are the
  same as v1.
- **Rigid links** (the body moved by its incoming joint):
  - `base_link` (torso + pelvis)
  - `neck_yaw_link`, `head_link`
  - per side: `<side>_hip_yaw_link`, `<side>_hip_roll_link`,
    `<side>_thigh_link`, `<side>_shank_link`, `<side>_foot_link`,
    `<side>_arm_link`
- **Visuals:** one per part, named after the part. `docs/v2/part_name_map.csv`
  lists part → visual → mesh → raw link → raw mesh.
- **Shared meshes:** a mesh reused on both sides drops the side prefix (for
  example `paw_shell.stl`). The leg plates, spacers and hip servos use
  shape names: `leg_side_plate.stl`, `leg_spacer.stl`, `hip_xl330_motor.stl`.

## Rebuild

From `snu_gom_description/`, with numpy and scipy:

```bash
python tools/build_v2.py                 # rebuild from the repo (config/v2 edits)
python tools/v2_check_collision_boxes.py # neutral-pose box overlaps
```

Optional, with `trimesh`, `rtree` and `python-fcl` (plus `cadquery-ocp` for
the importer):

```bash
python tools/v2_clearance.py --urdf urdf/snu_gom_v2_relative.urdf --out docs/v2/clearance.json
python tools/v2_hip_patch.py --raw-meshes <unzipped final_assembly/meshes>   # only for a new hip STEP
python tools/build_v2.py --raw-meshes <unzipped final_assembly/meshes>       # only for a new export
```

For a **new Onshape export**:
1. Replace `source/v2/final_assembly.urdf`.
2. Build with `--raw-meshes`.
3. If the geometry check fails, update `raw_link` in
   `config/v2/part_names.csv`. Do not just relax the check.

## Verification (`docs/v2/VALIDATION.txt`, `docs/v2/clearance.json`)

- **Part matching:** all 82 export bodies matched the part table (worst
  0.007 mm).
- **Kinematics:**
  - The v2 URDF reproduces the patched export at 21 poses × 87 visuals
    (max error 6e-12).
  - A rebuild from repo files alone is byte-identical.
- **Inertia:** every rigid body is positive definite and satisfies the
  triangle inequality.
- **Collision boxes:** no overlapping boxes between non-adjacent bodies at
  the neutral pose.
- **Hip clearance:** CAD mesh vs mesh, hip-yaw link vs thigh, 5° roll × 15°
  pitch grid:

  | Hip roll | v1 min gap | v2 min gap (L / R) |
  | --- | --- | --- |
  | ±20° (current limit) | intersects | **2.73 / 2.88 mm** |
  | ±25° | intersects | 1.25 / 1.38 mm |
  | ±30° | intersects | contact |

  The ±20° result matches the earlier 6 mm proposal (2.73 mm), which predicted
  it from a hypothetical shift of the old geometry.
- **Arms:** collision-free from about −115° to +125° (closest body: the head,
  16 mm at 0°). These figures are with the neck held neutral.

## Paw-shell soles (measured from `meshes/v2/paw_shell.stl`)

- **The sole is flat, not rounded.** Its ground contact is one flat
  rectangular pad, **36 × 49 mm** (1764 mm²), and it is the lowest point
  of the shell. A rounded rim surrounds it: about 2 mm higher 5 mm past the
  pad edge and 5–6.5 mm higher at the shell's outer edge (70.5 × 85 mm).
- **Correction to an earlier build.** The first seating step averaged every
  downward-facing triangle, rim included. That left each shell tilted about
  1° against its foot plate (right 1.05°, left 1.13°), so only a 4 mm strip
  touched the ground and the sole looked rounded. Seating now uses the
  largest flat downward face of each part, and the residual is 0.000°.
- **Collision boxes, per foot.**
  1. **Sole box (listed first):** the 36 × 49 mm pad footprint, with its
     bottom on the pad. The walking code reads its corners for the support
     polygon, sole heights and slip.
  2. **Rim box:** the full 70.5 × 85 mm shell footprint, with its bottom
     10.2 mm above the pad (the lowest point of the shell's outline). In sim
     the rim only touches if the foot tips past about 30°; the real rim
     touches at about 15–20°. Both are far beyond walking tilts.
  3. **Foot plate box:** unchanged.
- **Why it matters for sim-to-real.** The old single box covered the whole
  shell footprint, about 3.4× the real pad area, with a lateral half-width
  of 35 mm instead of 18 mm. The policy could have learned to balance on
  edges the real foot does not have.
- **Remaining offset.** The foot plate's underside is itself tilted relative
  to the foot frame, so at the symmetric 0.30 rad stance the pads sit about
  0.5–0.8° off level (heel–toe height difference ≤ 0.9 mm). The robot
  settles onto them in sim. A per-side ankle trim would remove this.

## Walking code (`snu_gom_walk`)

- **Model selection:** `model.py` picks the model from `SNU_GOM_MODEL`, which
  can be `v2` (the default) or `v1`. Model hashes, and so the Isaac USD cache
  folder and the checkpoint guards, follow the selected model and its config
  folder.
- **Policy interface unchanged:** 10 leg actions, with legs and neck observed
  (45 observations).
- **Shoulders: scripted arm swing.** They are in `ARM_JOINTS`, driven by an
  `arms` actuator group with the neck's gains, and are not actions and not
  observed. While walking, `snu_gom_walk/arm_swing.py` swings each arm with
  the *opposite* foot's fore-aft target, so an arm is forward while its own
  leg is back.
  - Amplitude: `arm_swing_amplitude` = 0.25 rad (14°), `train.py --arm-swing`
    (0 holds the arms still). It is capped to stay under 90% of the shoulder
    velocity limit (1.0 rad/s), so a 1.2 s gait period swings 0.126 rad.
  - It ramps in over the first 2 s, like the reference, and is zero when
    standing.
  - Direction comes from the URDF (`model.arm_forward_signs()`): a positive
    angle moves the left arm forward and the right arm back.
  - The `pose` penalty now covers only the observed joints, so the policy is
    not charged for the scripted swing (unchanged for v1).
  - **Expect little balance benefit.** Each swinging arm is about 13 g (under
    1% of the robot), with its centre of mass about 22 mm from the shoulder
    axis. The servo and bracket stay on the torso. The swing is for a
    natural-looking gait. Heavier arms would be a hardware change.
- **Reference fix:** the IK reference's soft body-height target is now
  relative to the stance height. It was the absolute 0.156 m tuned on v1;
  the result on v1 is unchanged.
- **v2 numbers:**
  - Standing initial height 0.172 m (v1 0.164)
  - Total mass 1.437 kg
  - Feet 6 mm farther out per side
- **Tests:** `tests/walking` passes under both `SNU_GOM_MODEL=v2` and `=v1`
  (44 tests each; the 4 arm-swing tests skip on v1).
- **Old checkpoints:** `scripts/play.py` refuses any checkpoint whose model or
  source hashes differ, so v1 checkpoints are replayed from their original
  commit.

## Not done / decisions left

- **Walking code now loads v2 by default** (`SNU_GOM_MODEL=v1` selects the
  old model; see "Walking code" below). Nothing has been run in Isaac Sim on
  v2 yet: run `scripts/check_model.py`, then `scripts/check_stand.py`, then
  the stepping diagnostics before any PPO. Checkpoints trained on v1 do not
  carry over.
- **Hip roll limit is still ±20°.** v2 would allow about ±25° at 1.2 mm
  clearance; widening is a choice, not something this check certifies.
- **Shoulder limits are a ±60° preview window**, not checked mechanically and
  not swept together with neck motion.
- **Paw shell mass (~92 g each) is the largest new uncertainty.** It assumes
  the same printed-shell density as the head shell. Weigh a print or use the
  slicer's figure, then edit `config/v2/component_masses.csv`.
- **Servo models for the arms** are inferred from the CAD body (XL330-M288-T).
  Servo IDs and signs are unassigned.
- **Not checked here:** leg-against-leg contact (both hips rolled inward at
  20° makes the feet cross), the strength of the longer links, and
  physics-engine import.
