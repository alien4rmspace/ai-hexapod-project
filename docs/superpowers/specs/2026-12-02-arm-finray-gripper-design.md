# Arm: the Fin-Ray gripper — Design

Status: full design, 2026-12-02, builder-checked, approved by the user ("Approve"). It amends D1, D5,
D6 and D8 of `2026-12-02-so101-arm-design.md` and builds on `2026-12-02-arm-grip-and-sts3250-design.md`
(branch `arm-grip-sts3250`). Calls marked **(my call)** are the controller's.

## Intent

The user asked for a gripper that closes evenly, so items are easier to grab. After weighing ways to
do that (Approaches, below), they chose an existing design instead: GauravMM's "SO101 Robot Arm Fin-Ray
Gripper" from MakerWorld. Its motion is the stock SO-101's: one jaw is fixed and the other swings on the
gripper servo. But its fingers are soft TPU with slanted ribs, and they bend round whatever they squeeze
(the Fin-Ray effect). The designer reports that it grips odd, thin and fragile shapes much better than
the stock jaws. The robot's job is picking trash off the ground: cans, bottles, wrappers, cups.

The user has the file at `C:\Users\CIA\Downloads\SO101+Fin-Ray+Gripper.3mf`.

## What the file holds (measured)

- A Bambu Studio 2.04 project, created 2025-12-03. Designer GauravMM; licence "MakerWorld Exclusive
  License"; MakerWorld design id `USb79c437c1394c3`. 1,548,415 bytes, sha256
  `8d124f8226e50da1bc47462f7dee930f6dbfc1aa9a8b8952ede28a113e959a3f`.
- **Plate 1** (PLA in the designer's profile):
  - `Fixed Jaw`: 65.2 × 52.0 × 49.4 mm, 48.6 cm³.
  - `Moving Jaw`: 20.0 × 40.0 × 48.0 mm, 11.6 cm³.
- **Plate 2** (TPU): four blade plates. Each is a ribbed triangle 68 mm long, 28.3 mm across its base
  and 10 mm thick (6.54 cm³). Two plates make one finger (the photo in the file,
  `Auxiliaries/.thumbnails/thumbnail_middle.png`). Each plate has two bolt holes at its base. Eight
  M3×20 bolts hold the plates to the jaws (the designer's note).
- **Frames.** Each jaw is the stock part cut short, still in the stock part's own frame. Bambu centres
  each object; the file's `source_offset` (`Metadata/model_settings.config`) undoes that:
  - `Fixed Jaw` + (−2.6, 1.78, 24.65) mm sits exactly on the base of the stock
    `wrist_roll_follower_so101_v1` mesh. The stock part runs up to z = 105.4 mm; the new one stops at
    z = 49.4, where the stock finger begins.
  - `Moving Jaw` + (0, −10.0, 0) mm sits on the stock `moving_jaw_so101_v1` mesh. The stock part runs
    out to y = −82 mm; the new one stops at y = −30.
  - Checked by drawing each over its stock mesh.
- **Print profile:** 0.2 mm layers, 6 walls, 25 % infill. TPU of 70A to 95A; the designer shows 70A
  and calls it "a little on the soft side".
- **Calibration note:** set the gripper's closed end with the jaws pressed together until the fingers'
  ridges mesh, so it can pick up thin sheets.

## Goals

- The arm in the CAD, both MuJoCo models (the sim's and the URDF's) and the BOM carries the Fin-Ray
  gripper: its jaws and blades, their masses, the tool point, the gripper's range and the collision
  shapes.
- Every existing arm check and test passes with it, or the failure goes to the user (Anti-goals).
- The constants that depend on the gripper are re-measured:
  - `ARM_COLLISION` for the two gripper links;
  - `ARM_STOW_DEG`, if the stow no longer passes;
  - the pick script's opening (`PICK_OPEN`) and the comments that quote jaw sizes;
  - `cad/out/mass_properties.json`.
- The build reports the heaviest item the arm can hold at the pick zone's far corners with the new
  gripper.
- The project still works from a clean clone without the 3MF. Committed measured numbers stand in,
  and the checks that need the meshes skip, as they do today without the SO-101 STEPs.

## Non-goals

- Even closing. The user chose the Fin-Ray gripper, which closes on one side.
- Modelling the fingers' bending. The CAD and the sim treat the blades as rigid. The sim's grasp
  stays the weld (spec D6).
- Changing the Fin-Ray parts. The user prints the designer's files as they are.
- Keeping the stock gripper as a switchable option **(my call)**. The robot has one gripper, and git
  history keeps the stock version.
- The arm camera.

## Anti-goals

- **Re-sharing the designer's files.** The 3MF and anything cut from it (meshes, STLs, STEPs) stay
  out of git.
- **Silently relaxing a spec to make the heavier gripper pass.** That means the pick zone, the 150 g
  item, the stow rules or the torque caps. If a hard check fails, stop and give the user the numbers.

## Approaches considered

1. **Sliding parallel jaws (rack and pinion).** A gear on the servo drives two toothed bars, and each
   jaw slides on two 4 mm steel rods in LM4UU bearings.
   - Gains: both jaws close evenly, the faces stay parallel and the tips stay level. Holding a 150 g
     item takes about 3 % of the servo's stall torque.
   - Costs: rods, bearings and pads to buy (about $10–15). It would be 105 mm wide against today's
     65 mm, and 30–40 g heavier.
   - This was the controller's recommendation for even closing.
2. **Worm-driven parallel fingers.** One worm sits between two finger gears.
   - Gains: it holds the grip with the servo off.
   - Costs: about 2 s to close, the servo's multi-turn mode, TPU pads, and the most parts. A worm
     driving sliding jaws would take 10–15 s, so that was ruled out.
3. **Geared swinging fingers.** Fewest parts, but the jaw faces tilt on wide items and the tips
   travel about 7 mm along the arm as they close.
4. **Four-bar parallel fingers.** Parallel pads with no rods, but the most pivots and the most play.
5. **Our own Fin-Ray fingers on the sliding jaws.** Even closing plus wrapping, but the most work.
6. **The Fin-Ray gripper as it is. Chosen by the user.**
   - Gains: it's proven on the SO-101 and uses the same servo and joint. The only new things to buy
     are TPU filament and eight bolts.
   - Costs: it closes on one side.

## The design

### F1. The file **(my call)**

- Copy the user's 3MF to `cad/vendor/finray/SO101_Fin-Ray_Gripper.3mf`, and gitignore
  `cad/vendor/finray/`.
- Add a row to `cad/vendor/MANIFEST.md` with the file, the part, its source (MakerWorld, the title,
  the designer and the design id), "downloaded by the user", its size, its sha256, the licence and
  its status. `cad.vendor_fetch` can't fetch it (MakerWorld needs a login), so its status reads
  "user download", like the Jetson's STEP.
- Add a stdlib-only reader, `cad/finray.py`, using zipfile and ElementTree like `cad/so101.py`.
  - It returns each part's triangles in mm, in the stock mesh frames (F2).
  - The file's build and component transforms are Bambu's print layout, so the reader ignores them.
  - The four blade plates are two meshes in each of `3D/Objects/object_3.model` and `object_4.model`;
    the reader picks meshes by object id.
  - `finray_present()` says whether the file is there, like `so101.assets_present()`.

### F2. Where the parts sit

- **The jaws.** Each sits in its stock mesh's frame by the source offsets above, so the official mesh
  poses in `so101_new_calib.xml` place them:
  - the Fixed Jaw where `wrist_roll_follower_so101_v1` is, on the `gripper` body;
  - the Moving Jaw where `moving_jaw_so101_v1` is, on the `moving_jaw_so101_v1` body.

  The gripper joint, its axis and the gripper STS3215 don't change.
- **The blade plates.** Each sits on its jaw by its two bolt holes: the plate's holes are matched to
  the jaw's. Where the holes allow more than one fit (a plate flipped, say), the designer's photo
  decides, and the choice is written down.
- The poses are stored in `params.py` as measured constants, with a test that re-measures the hole
  match whenever the file is present.

### F3. The gripper's range

- **Closed end.** The angle where the rigid moving blades first touch the fixed blades (the ridge
  tips), measured from the meshes to 0.1°. It replaces the official −10°.
  - On the real arm the user calibrates a little further, with the ridges pressed into mesh. The
    sim's rigid fingers stop at first touch.
  - The stow's "gripper closed" becomes this angle.
- **Open end.** The official 100°, unless the moving jaw or its blades hit the gripper body (the
  Fixed Jaw or the gripper servo) first. Then it is the last angle that clears.
- **Report:** the gap between the fingertips, and the gap at the grasp point, at the open end. The
  user asked about a 75 mm opening earlier.

### F4. The tool point **(my call)**

- **Today:** the official `gripperframe` site sits on the stock fixed jaw's tip, on its inner face.
  A held item's centre is `GRASP_OFFSET` (20 mm) from it along the closing axis.
- **New:** the same orientation (x the approach axis, z the closing axis), moved onto the fixed
  finger's inner face (the ridged face toward the moving finger). It sits `FINRAY_GRIP_DEPTH` back
  from the fingertip along the approach axis.
  - `FINRAY_GRIP_DEPTH` is set so the fingertips clear the ground by `ARM_TIP_CLEAR` at a pick.
    `ARM_TIP_CLEAR` is a new `params.py` constant, 3 mm. At a pick the held item's centre is
    `ARM_PICK_TOOL_Z` (20 mm) up and the gripper leans 20° off vertical (the closing axis stays level,
    so both tips are at one height).
  - Why: Fin-Ray fingers wrap round what presses along their face, not at their tip. Left at the tip,
    the tool point would hold a 40 mm item level with the fingertips.
  - The tool point is only a reference. The 3 mm applies to D6's pick of the 40 mm item, which this
    change keeps. A later pick for flat trash (a wrapper) can aim the tips onto the ground, which D6
    allows for the jaws. That pick is not part of this change.
- **One override.** `cad.so101.site("gripperframe")` returns the new pose, from `params.py`.
  Everything that reads the site follows: `hexapod.arm`'s tool point, the sim's `arm_tool` and
  `arm_grasp` sites, the URDF's `arm_tool`, and `cad.arm.held_item_point`.
- **Tests that pin the old site** compare against the new one from now on:
  - `test_fk_matches_the_official_model` and `test_holding_torques_match_mujoco` (the site's pose);
  - `test_approach_axis_runs_out_of_the_jaws`, whose 0–10 mm band past the tool point becomes the
    band round `FINRAY_GRIP_DEPTH`.

### F5. Masses **(my call)**

- Build the two gripper links' inertials from their parts instead of taking the official ones:
  - **`gripper`:** the gripper STS3215 (its STEP at its official mesh pose, as
    `cad.mass_report.vendor_inertial` does), the Fixed Jaw, the fixed finger's two plates and their
    four bolts.
  - **`moving_jaw_so101_v1`:** the Moving Jaw, its two plates and their four bolts.
- Printed parts follow `cad.part.effective_density`'s rule at the designer's profile (6 walls, 25 %
  infill, `PRINT_LINE_W`): the jaws in PETG, the plates in TPU.
- **Measured now:** Fixed Jaw 55.5 g, Moving Jaw 14.7 g, plates 7.9 g each (31.7 g). That's about
  102 g of plastic plus about 13 g of bolts. The official model's two printed parts weigh about 44 g:
  the 87 g gripper body less its 55 g servo, plus the 12 g jaw. **So the gripper comes out about
  70 g heavier than today's model.**
  - Part of that gap is the official model's light printed parts (about 0.58 g/cm³ effective).
    Stock parts printed with 6 walls would be heavier too.
  - The checks use the model, so the model's numbers are what count.
  - The gripper links use the profile the user will actually print, while the other arm links keep
    the official, lighter inertials. That makes the checks err on the safe side.
  - If the extra mass makes a hard check fail, the first remedy offered to the user is printing the
    PETG jaws with fewer walls. The TPU plates keep the designer's profile, because their stiffness
    is what makes the Fin-Ray effect work.
- The inertials are stored in `params.py` as measured constants, with a test that re-measures them
  whenever the file is present.

### F6. Collision shapes

- Refit `ARM_COLLISION["gripper"]` and `ARM_COLLISION["moving_jaw_so101_v1"]` to the Fin-Ray meshes
  by today's rule:
  - one bounding box per mesh in its link's frame, the gripper servo's box unchanged;
  - each jaw split into finger and root where the two boxes' volume is least.
- One addition: each finger box's inner face lies within 1 mm of its blades' inner face. A box may
  turn to lie along its finger, which the shapes' quaternion already allows and the URDF takes as
  rpy. The fingers taper, so square boxes would close on empty corners before the faces met the item.
- `test_collision_primitives_cover_the_meshes` re-measures them against the Fin-Ray meshes by its
  existing rules: every vertex within 1 mm, and at most 2.5× the meshes' hull volume.
- The stow screen's vectorised kernel (`cad.arm_screen`) takes only square boxes today. Either extend
  it to turned boxes, or fit each finger with square boxes that still meet the 1 mm rule (builder's
  call).

### F7. The CAD's solids

- `cad.arm.link_solids` gives the two gripper links' Fin-Ray parts as solids built from their meshes
  (build123d), in place of the stock STEPs. The gripper STS3215 stays its STEP.
- `JAW_MESHES` names the Fin-Ray parts (both jaws and all four plates). They stay exempt from the
  ground in the pick sweep.
- The stow screen (`cad.arm_screen`) works on the `ARM_COLLISION` boxes, so F6 covers it.

### F8. The sim

- **Visuals.** The Fin-Ray meshes, written as STLs into the model's asset folder when the model is
  built (gitignored). Without the 3MF, the `ARM_COLLISION` boxes, as today when meshes are missing.
- The joint range, inertials, sites and collision shapes follow from F3 to F6.
- **The scripted pick (`hexapod.arm.PickScript`).**
  - Choose `PICK_OPEN` again: the smallest opening at which the open fingers clear the item's
    footprint plus `PICK_JAW_MARGIN`.
  - Re-measure the comments that quote jaw sizes (the tips "6.4 mm past the tool point", "64 mm
    apart").
- **Known sim artefact:** the moving jaw's box wedging on the item's top edge (decisions doc, Task 6).
  Check whether the new boxes still do it, and report.

### F9. Checks to re-run

- **The stow (D5):**
  - clearance, the stow box, and torque against each joint's own servo (`arm-grip-sts3250`'s
    per-joint cap);
  - if `ARM_STOW_DEG` no longer passes, re-run `stow_search` under the same rules and take its
    result.
- **The pick (D6):** the pick clearance, the lidar shadow, the held torque and the heaviest item, the
  CoM margin, the body's drift, and the scripted pick in the sim.
- **The mass (D8):** regenerate `mass_properties.json`.
- A hard failure stops the work, and the user gets the numbers (Anti-goals).

### F10. BOM, printing and assembly **(my call on materials)**

- **BOM.** The Fin-Ray Fixed Jaw and Moving Jaw replace `Wrist_Roll_Follower_SO101` and
  `Moving_Jaw_SO101`. Add the four TPU blade plates and eight M3×20 socket cap screws (DIN912, from
  the parts sheet's assortment), plus whatever nuts the holes take (the builder reads the holes).
- **Materials.**
  - The jaws in PETG, the project's rule for printed parts. The designer used PLA.
  - The plates in 95A TPU, which a P1P feeds reliably. Softer TPU grips better but is harder to print.
- **Printing.** The user prints from the designer's 3MF in Bambu Studio, with its profile, switching
  plate 1 to PETG. The repo's own print export leaves these parts out: they aren't ours to export.
- **Assembly.** A README step:
  1. Bolt the plates on.
  2. Calibrate the gripper's closed end with the jaws pressed together until the ridges mesh.
  3. Calibrate the open end as before.
- **The parts sheet.** The user's Google Sheet needs TPU filament (if they don't have it) and the
  bolts. Edit it only if the user asks.

### F11. Sequencing **(my call)**

- Build this after `arm-grip-sts3250`. A session is working on that branch now.
- Both changes touch `cad/so101.py`'s `links()`, `params.py`, `cad/arm.py` and the torque checks.
  The heavier gripper also needs the STS3250's margin on the shoulder lift.
- Branch `arm-finray`, in its own worktree, off `arm-grip-sts3250`'s tip once that work is done, or
  off `main` if the user has merged it by then.
- Three other unmerged branches overlap this work:
  - `sim-cad-looks` rewrites how the sim draws parts (`hexapod/model_builder.py`'s `_add_arm`, STLs
    in `cad/out/sim_visuals`). F8 uses whichever pipeline is in the base branch when the work
    starts.
  - `feat/body-closed-box` (nose walls round the arm pad) and `leg-redesign` (new femur, tibia and
    coxa bracket) change what the stow and the pick are checked against.
- The last task rebases onto `main` as it stands then and re-measures what those branches move:
  `ARM_STOW_DEG`, the pick clearance, the lidar shadow and `mass_properties.json`. The merge order
  stays the user's.

## Left to the builder

- How the holes are matched and to what tolerance; how solids are made from the meshes, and whether
  to cache them if the sweeps get slow; how the STL assets are written.
- Function and module names beyond those above, and how the tests are laid out.

## Risks

- **Torque.** The gripper adds about 70 g at the end of the arm.
  - The shoulder lift is an STS3250 now (2.45 N·m sustained), but the elbow and the wrist flex are
    still STS3215s (0.97 N·m).
  - The heaviest item at the far corners was 174 g before the STS3250. It could drop. Under 150 g,
    stop and ask (Anti-goals).
- **The stow.** The fixed finger changes shape, and the stow cleared by only 8 mm. The stowed elbow
  already needs 0.239 N·m of its 0.243 N·m cap (25 % of the STS3215's sustained torque). With 70 g
  more at the wrist, `stow_search` will almost certainly have to find a new `ARM_STOW_DEG`. Only if
  no pose passes the D5 rules does the work stop for the user.
- **Width.** Each finger is two 10 mm plates. The sweeps and the lidar shadow cover it.
