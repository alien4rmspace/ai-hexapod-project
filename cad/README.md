# Hexapod CAD

A build123d model of the hexapod's printed parts: six legs (coxa bracket, femur, tibia, TPU foot cap), a body of
two PETG plates with a battery rail, an electronics deck and a lidar mast, and a two-part base (`arm_base` and
`arm_base_collar`) that holds a LeRobot SO-101 arm on the top plate's arm pad. The arm carries our own twin-jaw
gripper, a wrist camera on a printed bracket, and a rest pad it folds onto while the robot walks. Every number lives in
[`params.py`](params.py), which the MuJoCo sim in [`hexapod/`](../hexapod) imports too, so the CAD and the sim
share one geometry. The build checks the design, writes a STEP file per part to print, and writes the masses the sim
walks on.

Every design decision and its trade-off is listed in
[the decisions summary](../docs/superpowers/specs/2026-11-26-hexapod-cad-decisions.md). The design itself is in
[the CAD spec](../docs/superpowers/specs/2026-11-24-hexapod-cad-design.md), and the arm's in
[the SO-101 arm spec](../docs/superpowers/specs/2026-12-02-so101-arm-design.md). The arm's later changes have specs of
their own: [the twin-jaw gripper](../docs/superpowers/specs/2026-12-03-arm-twin-jaw-gripper-design.md) (with its
[Fin-Ray blades](../docs/superpowers/specs/2026-12-02-arm-finray-gripper-design.md)),
[the wrist camera](../docs/superpowers/specs/2026-12-03-arm-wrist-camera-design.md) and
[the folded stow](../docs/superpowers/specs/2026-12-04-arm-stow-fold-design.md). The calls made on the arm, and what
else was possible, are in [the arm's decisions](../docs/superpowers/specs/2026-12-02-so101-arm-decisions.md).

## Build

**First put `STS3215_03a.step` in `cad/vendor/`.** Git doesn't carry it. It is the STS3215 servo from TheRobotStudio's
SO-ARM100 repository (Apache-2.0):
<https://github.com/TheRobotStudio/SO-ARM100/blob/main/STEP/SO100/STS3215_03a.step>. Save it under that name (the
manifest, [`vendor/MANIFEST.md`](vendor/MANIFEST.md), gives its size and sha256). Without it the build models the
STS3215 as its datasheet box, and three print STEPs change: `femur_x6.step`, `body_top_x1.step` and
`body_servo_pad_x6.step`. Their case-screw pads are trimmed to the servo's housing. Trimmed to the box, they stop at
its face instead of filling the housing's recess round the screw mouths, so they differ from the validated prints:
the servo pad loses about a fifth of its volume. The robot's mass also drops by about 5 g. The build prints a
WARNING line saying so at its start and end, and its "print STEPs trimmed to the vendor STEPs (R47)" row reads FAIL.
Print only from a build that has the STEP.

**For the arm, also run `python -m cad.vendor_fetch so101`.** It fetches the SO-101's official STEP files and meshes
into `cad/vendor/so101/` (TheRobotStudio's SO-ARM100, Apache-2.0), checks each against the sha256 in the manifest, and
fetches nothing that is already there. Git carries only the arm's official MuJoCo model,
`cad/vendor/so101/so101_new_calib.xml`, which gives its links, joints and masses. Without the STEPs, the arm's hard
rows that need them fail, each saying what is missing and the command, so the build stops after the checks. Without
the meshes, the URDF draws the arm as its collision boxes. The build's first lines say which it found (`so101:`).

**Then write the gripper's, the camera's and the rest pad's meshes.** Each command below writes STL files into
`cad/vendor/so101/assets/`, which git ignores. Run them after the fetch above: the gripper's parts and the pad are
built from the SO-101's STEPs.

1. **The Fin-Ray blades.** Copy the designer's file, `SO101+Fin-Ray+Gripper.3mf` (GauravMM's "SO101 Robot Arm Fin-Ray
   Gripper" on MakerWorld), to `cad/vendor/finray/SO101_Fin-Ray_Gripper.3mf`. Then run `python -m cad.finray`. It
   checks the file's size and sha256 against the manifest. Git carries neither the file nor anything cut from it: its
   licence doesn't allow sharing.
2. **The gripper's palm and jaws:** `python -m cad.twin_jaw`. Run it again whenever a gripper part changes, or the sim
   shows the old shapes.
3. **The wrist camera and its bracket.** Save Orbbec's STEP as `cad/vendor/gemini_336.step` (see
   [Vendor files](#vendor-files)), then run `python -m cad.wrist_camera`.
4. **The rest pad:** `python -m cad.arm_rest`. It also prints the rest's measurements.

Without the blades' or the camera's STLs, the arm's hard rows that need them fail and name the command. Without the
others, only the URDF and the sim are affected: they draw that part as its collision boxes.

```powershell
pip install -r requirements.txt -r requirements-cad.txt
python -m cad.build
```

Python 3.13, build123d 0.13.0 and MuJoCo. The build takes about 6½ minutes, most of it the checks. It:

1. builds every part and says, for each bought part, whether it used the vendor STEP or a datasheet box, and what
   it has of the SO-101's files;
2. runs every check (`cad/checks.py`);
3. writes one STEP per printed part in its print pose, `cad/out/step/<part>_x<count>.step` (the arm's printed parts
   in `cad/out/step/arm/`), and the whole robot at the walking stance with the arm stowed,
   `cad/out/step/hexapod_walk.step`;
4. writes the mass report, `cad/out/mass_report.md`, and refreshes `cad/out/mass_properties.json` if the CAD changed
   (see [The mass file](#the-mass-file));
5. lists the URDF and MuJoCo model, with the arm, that the checks wrote into `cad/urdf/` (see [MuJoCo](#mujoco));
6. renders the robot, its arm stowed, and each part as printed into `cad/out/renders/`;
7. rewrites the [bill of materials](#bill-of-materials) below.

It ends with a PASS/FAIL table. **Hard** rows must pass; the others report a number. If a hard check fails, the
build names it (the row names the part), stops after the checks and exits with 1, writing nothing but the URDF and
MJCF the URDF row wrote into `cad/urdf/`. A part that can't be built, or a check that raises, is a failing hard row
too ("checks ran: ..." names the check and the error). Print only from a build that ends `build PASS`. Six
reported rows read FAIL today and don't stop anything (see [The arm](#the-arm) for the arm's four):
- the battery's travel against the first 60 mm target;
- the ground clearance in the low stance;
- the arm's pan servo plugs against its shoulder, which rest on an unmeasured plug size;
- the arm's collar against slipping on its tower, about 1 % over an estimate of its bolts' grip;
- the grams the gripper would need to lose for the stowed camera to look 15° down: no pose reaches 15°, so this row
  stays FAIL;
- the gripper's mass against the parts it replaced.

`python -m cad.build --checks-only` runs the checks and stops: it writes only what the checks write, the URDF and MJCF
in `cad/urdf/`. `python -m cad.checks` prints the same table on its own (and writes the same). Each module also has
its own command: `python -m cad.render cad.parts.femur` (one part, five views), `python -m cad.leg`,
`python -m cad.body`, `python -m cad.assembly` and `python -m cad.urdf`. The CAD tests are `python -m pytest
tests/cad`; they skip when build123d isn't installed. The re-measure tests that take minutes (the camera's pose, the
gripper's range, the wrist roll's range, the stow search) carry a `slow` marker: `python -m pytest -m "not slow"` skips
them, and a plain run still runs everything.

Everything in `cad/out/` and `cad/urdf/` is generated and kept out of git, except `cad/out/mass_properties.json`.

## Vendor files

Bought parts come from their vendor STEP files in `cad/vendor/`, which git doesn't carry. The list, with sources and
what each is waiting for, is in [`vendor/MANIFEST.md`](vendor/MANIFEST.md). Until a STEP is there, the build uses a
datasheet box of the same size and mass and says so: in its first lines, in the *Model* column of the bought parts
below, and in the mass report. After adding a STEP, set its alignment in `VENDOR` (`params.py`) as the manifest
says, run the build, and commit the mass file it rewrites. The SO-101's files are fetched by a command instead,
`python -m cad.vendor_fetch so101` (see [Build](#build)). They don't change the mass file. The arm's link masses come
from its official model, with the STS3250's extra 19.5 g on the shoulder, and from the measured constants for the
gripper, the camera and the rest pad in `params.py` (`TWIN_INERTIALS`, `CAMERA_INERTIAL`, `ARM_REST_INERTIAL`).

Two of the arm's files come from elsewhere, and git carries neither (see [Build](#build) for the commands that read
them):
- **The Fin-Ray gripper's 3MF**, `cad/vendor/finray/SO101_Fin-Ray_Gripper.3mf`, which the user downloaded from
  MakerWorld. Its licence doesn't allow sharing, so nothing cut from it is committed either.
- **The wrist camera's STEP**, `cad/vendor/gemini_336.step`: the Orbbec Gemini 336, from Orbbec's "Download CAD Files
  (Gemini 330 Series)" page, downloaded with the user's yes. Its licence isn't stated, so it isn't shared.
  `cad.wrist_camera` reads it, not the `VENDOR` mechanism, and checks its size and sha256.

The manifest lists both, with their sizes and sha256.

A missing STEP changes more than the masses and the model when printed parts are trimmed to it
(`STEP_SHAPED_PRINTS` in `cad/vendor_parts.py`). Today that is the STS3215's: see [Build](#build). A STEP that
loads as several solids is fused into one (or its largest is taken), and one with no solid of positive volume is
ignored for the box; the build warns, naming the file.

## Printing

- **Before you print the legs.** The servo housings are located only by their far-end case screws. The pockets leave
  `SERVO_CLEAR` (0.5 mm) per side and the plate's hub hole `PITCH_HORN_CLEAR` (0.5 mm), the femur's knee cavity is
  open below, and the coxa servo has nothing at its output end. The review estimates about 1–2 mm of slop at the
  foot from this, and about 65 N of radial load on the coxa servo's output shaft (130 N at the ×2 shock factor).
  The planned fix comes with the femur rework that the STS3250 measurements trigger: slip-fit walls at the output
  end, a locating lip at the open knee cavity, and a printed cradle round the coxa servo's output end.
- **Files.** Slice the STEP files in `cad/out/step/` as they lie, and the arm's in `cad/out/step/arm/`: each part is
  already in its print pose, its flat face on the bed. There are no STL files to print from. The one exception is
  the gripper's Fin-Ray blades, printed from the designer's 3MF (below).
- **Materials.** PETG for every part except these, which are TPU: the six foot caps, the arm's rest pad and the
  gripper's four blades.
- **Settings.** Each part has a print class with its walls and infill (`PRINT_SETTINGS`), listed in the table
  below: the legs 5 walls and 40 % infill, the frame parts 3 walls and 20 %, the feet 3 walls and 15 %. The gripper's
  palm and jaws and the camera bracket print at the legs' class, and the rest pad at the feet's. The mass model
  assumes 0.42 mm lines. These settings set the masses the sim uses, so print with them.
- **The arm base:** `arm_base` × 1 and `arm_base_collar` × 1, PETG at the frame settings. The base prints on its
  flange, the collar on its underside. The rest of the SO-101 is printed and bought as its own guide says (the arm's
  servos are bought as 12 V parts: 5 × STS3215-C018 and 1 × STS3250 on the shoulder lift), but not its stock base,
  and not its gripper body or moving jaw (`Wrist_Roll_Follower_SO101`, `Moving_Jaw_SO101`): our gripper replaces
  them. The pan servo is held by crush ribs: small ribs in the tower and collar stand `FIT_CRUSH` (0.2 mm a side)
  proud of the servo's outline, and the servo crushes them as it goes in. Print the collar first and try it on the
  servo: the right crush depends on your printer.
- **The gripper:** `gripper_palm`, `gripper_jaw_a` and `gripper_jaw_b`, one each, PETG at 5 walls and 40 %.
  - **The blades** come from the designer's 3MF, not from our STEPs. Open `cad/vendor/finray/SO101_Fin-Ray_Gripper.3mf`
    in Bambu Studio and print its four blade plates with its own profile (6 walls, 25 % infill) in 95A TPU. Softer
    TPU grips better, but it is harder to feed. Don't print the 3MF's two jaws: our three parts replace them.
- **The camera bracket,** `wrist_cam_bracket`, PETG at 5 walls and 40 %. It prints on its plate's top face.
- **The rest pad,** `arm_rest_pad`, TPU at the feet's class. One print holds both of its pads.
- **Supports.** Every part outside the gripper and the camera bracket is posed to print without supports. Holes
  lying along the bed, 6 mm and up, have a teardrop roof. What is left is bridges and short overhangs; the longest
  bridge is the coxa bracket's, about 26 mm across its servo pocket. These four need supports:
  - `gripper_palm` prints standing on its cut face and needs supports throughout, as the stock gripper body does,
    under the camera bosses' head too;
  - `gripper_jaw_a`: under its blade slots and its horn hub;
  - `gripper_jaw_b`: under its blade slots' roofs and one ear, 3 mm off the bed;
  - `wrist_cam_bracket`: under the foot's wings on either side of the web.
- **The two plates are 249 mm across, on a 250 mm usable bed** (256 mm less a 3 mm margin). PETG warps on a sheet
  that size: use a brim of 3 mm at most (a wider one, such as a 5 mm automatic brim, runs past the 256 mm bed), and
  an enclosure or a draft shield.
- **Fits.** Bearing seats and the foot cap are a 0.2 mm press fit; sliding fits 0.3 mm; M3 holes 3.4 mm. If your
  printer runs tight or loose, print one tibia first and try a 623 in its seat.
- **Measure before printing:** a Feetech bus plug and lead (their sizes are estimates; the cable slots allow
  0.35 mm), and your STS3250 if you have its drawing (it is a placeholder, see [Estimates](#estimates-and-open-items)).
  Measure its rear boss as how far it stands proud of the housing's back face (`idler_boss_h`): the "STS3250 rear
  boss clears the holder arm" row checks it against the 3 mm gap behind the housing (`PITCH_BACK_GAP`).

## Bill of materials

<!-- BOM:START -->
<!-- Written by `python -m cad.build` from the CAD: edits between the BOM markers are overwritten. -->

### Printed parts

Each STEP in `cad/out/step/` holds one part in its print pose: slice it as it lies. The arm's are in `cad/out/step/arm/`.

| Part | Count | Material | Print settings | Size as printed (mm) | Mass each (g) | STEP |
|---|---|---|---|---|---|---|
| femur | 6 | PETG | 5 walls, 40% infill | 154.0 x 63.2 x 34.0 | 110.6 | `femur_x6.step` |
| coxa_bracket | 6 | PETG | 5 walls, 40% infill | 106.0 x 63.1 x 50.0 | 85.5 | `coxa_bracket_x6.step` |
| tibia | 6 | PETG | 5 walls, 40% infill | 192.1 x 65.2 x 24.4 | 77.9 | `tibia_x6.step` |
| foot_cap | 6 | TPU | 3 walls, 15% infill | 24.0 x 24.0 x 28.0 | 5.8 | `foot_cap_x6.step` |
| body_bottom | 1 | PETG | 3 walls, 20% infill | 249.0 x 249.0 x 8.0 | 210.7 | `body_bottom_x1.step` |
| body_top | 1 | PETG | 3 walls, 20% infill | 245.5 x 249.0 x 8.0 | 129.7 | `body_top_x1.step` |
| body_spacer | 6 | PETG | 3 walls, 20% infill | 36.0 x 36.0 x 10.0 | 9.3 | `body_spacer_x6.step` |
| body_servo_pad | 6 | PETG | 3 walls, 20% infill | 10.5 x 31.0 x 5.1 | 1.9 | `body_servo_pad_x6.step` |
| battery_rail | 1 | PETG | 3 walls, 20% infill | 75.0 x 100.0 x 19.0 | 20.8 | `battery_rail_x1.step` |
| battery_latch | 1 | PETG | 3 walls, 20% infill | 24.9 x 9.4 x 6.0 | 1.5 | `battery_latch_x1.step` |
| battery_cap | 2 | PETG | 3 walls, 20% infill | 7.6 x 109.6 x 55.6 | 17.6 | `battery_cap_x2.step` |
| deck | 1 | PETG | 3 walls, 20% infill | 180.0 x 180.0 x 32.0 | 56.2 | `deck_x1.step` |
| lidar_mast | 1 | PETG | 3 walls, 20% infill | 73.0 x 44.0 x 45.7 | 31.5 | `lidar_mast_x1.step` |
| arm_base | 1 | PETG | 3 walls, 20% infill | 66.0 x 52.0 x 28.2 | 23.2 | `arm/arm_base_x1.step` |
| arm_base_collar | 1 | PETG | 3 walls, 20% infill | 53.7 x 44.6 x 18.0 | 12.9 | `arm/arm_base_collar_x1.step` |
| wrist_cam_bracket | 1 | PETG | 5 walls, 40% infill | 54.4 x 35.1 x 71.7 | 10.0 | `arm/wrist_cam_bracket_x1.step` |
| gripper_palm | 1 | PETG | 5 walls, 40% infill | 65.2 x 64.0 x 38.5 | 45.7 | `arm/gripper_palm_x1.step` |
| gripper_jaw_a | 1 | PETG | 5 walls, 40% infill | 35.4 x 52.9 x 48.0 | 20.4 | `arm/gripper_jaw_a_x1.step` |
| gripper_jaw_b | 1 | PETG | 5 walls, 40% infill | 37.2 x 52.9 x 45.0 | 19.7 | `arm/gripper_jaw_b_x1.step` |
| arm_rest_pad | 1 | TPU | 3 walls, 15% infill | 20.5 x 61.1 x 5.0 | 2.1 | `arm/arm_rest_pad_x1.step` |

`gripper_palm`, `gripper_jaw_a`, `gripper_jaw_b` and `arm_rest_pad` are cut from the SO-101's official STEPs (run python -m cad.vendor_fetch so101): the build makes them, and this BOM, only with those. The gripper's masses are `TWIN_PART_MASSES_G`.

`arm_rest_pad` is one print of its 2 pads, one per cheek of `upper_arm` (its mass is the pair's): bond them to the cheeks with `ARM_REST_PAD_BOND`, flexible polyurethane adhesive (shoe-repair type).

### Fin-Ray gripper (printed from the designer's 3MF)

Print the blades from `cad/vendor/finray/SO101_Fin-Ray_Gripper.3mf` in Bambu Studio with its own profile, in TPU 95A. Our `gripper_palm`, `gripper_jaw_a` and `gripper_jaw_b` replace the 3MF's two jaws, so don't print those. These blades are not in `cad/out/step/` (not ours to export).

| Part | Count | Material | Print settings | Mass each (g) |
|---|---|---|---|---|
| blade plate | 4 | TPU 95A | 6 walls, 25% infill | 7.9 |

The blade's mass is the committed `FINRAY_PART_MASSES_G` (measured from the 3MF at the designer's profile, `cad.finray_fit.part_masses_g`). The twin-jaw gripper comes to 132.5 g (`twin_jaw.gripper_mass_g`: the palm, the two jaws, the 4 blades, 8 M3 x 20 and jaw B's pin; not its servo), against the 114.6 g of the Fin-Ray parts it replaces (`TWIN_MASS_TARGET_G`).

Filament for one robot, from the mass model: 2328 g of PETG, 68 g of TPU (the 4 blade plates' 31.6 g among it); add some for brims and purging.

### Fasteners

M3 only: socket head cap screws (ISO 4762, 5.5 mm head) and hex nuts (ISO 4032, 2.4 mm), and for the gripper's pin a nyloc nut (4 mm) and plain washers. Lengths are the stocked ones (`M3_LENGTHS`) that span each joint.

| Item | Count | Goes in |
|---|---|---|
| M3 x 6 | 2 | wrist_cam_bracket 2 |
| M3 x 8 | 14 | body_spacer 12, wrist_cam_bracket 2 |
| M3 x 10 | 46 | femur 6, coxa_bracket 6, tibia 6, body_bottom 8, body_spacer 12, battery_rail 4, lidar_mast 4 |
| M3 x 12 | 5 | battery_latch 1, arm_base 4 |
| M3 x 20 | 8 | Fin-Ray gripper: its finger plates into the jaws' centre ribs (no nuts) |
| M3 x 20 (jaw B's pin) | 1 | gripper_palm: the gripper's pin, through its two bosses and jaw B's hub into the nyloc |
| M3 x 35 | 6 | deck 4, arm_base 2 |
| M3 hex nut | 71 | femur 6, coxa_bracket 6, tibia 6, body_bottom 8, body_top 8, body_spacer 24, battery_rail 5, lidar_mast 4, arm_base 2, gripper_palm 2 |
| M3 nyloc nut (ISO 10511) | 1 | gripper_palm: the gripper's pin |
| M3 washer (ISO 7089) | 2 | gripper_palm: the gripper's pin, one each side of jaw B's hub |

Arm mount: 4 of those nuts sit in the pockets under the top plate's arm pad (`body_top`), for `arm_base`'s 4 screws down through its flange. `arm_base_collar`'s 2 through-bolts go down `arm_base`'s side walls into its 2 nuts.

`wrist_cam_bracket`: 2 M3 x 6 into the camera's back holes, 2 M3 x 8 down into the nuts in `gripper_palm`'s bosses (2 of the hex nuts).

Not listed: the servos' own horn and case screws (they come with the servos), the bus leads, zip ties, wiring, medium threadlocker.

### Bearings

| Item | Count | Goes in |
|---|---|---|
| 623 ball bearing (3 x 10 x 4) | 18 | femur 6, coxa_bracket 6, tibia 6 |

### Bought parts

Counted as the CAD places them, plus the arm's parts that it doesn't place: five servos (all but the pan servo in `arm_base`) and the wrist camera. *Model* is what this build used: a vendor STEP, or the datasheet box that stands in until it arrives (`cad/vendor/MANIFEST.md`).

| Part | Count | Mass each (g) | Model | Numbers from |
|---|---|---|---|---|
| sts3215 | 17 (12 in the legs; 5 in the arm: shoulder_pan in `arm_base`, elbow_flex, wrist_flex, wrist_roll, gripper) | 55 | STEP STS3215_03a.step | datasheet 45.2 x 24.7 x 35, 55 g; geometry from the SO-ARM100 STEP |
| sts3250 | 7 (6 in the legs; 1 in the arm: shoulder_lift) | 74.5 | datasheet box: no STEP | placeholder from STS3215, unverified; retailer 45.22 x 24.72 x 35, 74.5 g |
| d500 | 1 | 45 | datasheet box: ldrobot_d500.step isn't in cad/vendor/ | vendor (Waveshare D500 wiki); STEP pending |
| battery | 1 | 690 | datasheet box: no STEP | brief |
| jetson | 1 | 175 | datasheet box: jetson_orin_nano_devkit.step isn't in cad/vendor/ | estimate until the NVIDIA STEP and NVIDIA's mass figure |
| esp32 | 1 | 10 | datasheet box: no STEP | estimate |
| servo_adapter | 1 | 20 | datasheet box: no STEP | estimate |
| buck_servo | 1 | 60 | datasheet box: no STEP | estimate |
| buck_jetson | 1 | 25 | datasheet box: no STEP | estimate |
| bno085 | 1 | 3 | datasheet box: no STEP | estimate |
| kill_switch | 1 | 20 | datasheet box: no STEP | estimate |
| fuse | 1 | 10 | datasheet box: no STEP | estimate |
| xt60 | 2 | 4 | datasheet box: no STEP | estimate |
| gemini_336 | 1 (the arm's: the wrist camera, on `wrist_cam_bracket`) | 99 | Orbbec STEP (`cad.wrist_camera`) | Orbbec's store and Seeed's wiki: 90 x 25 x 30.7 mm, 99 g; geometry from Orbbec's STEP, read by cad.wrist_camera |
| USB 3 A-to-C cable | 1 | not in the mass model | an estimate; nothing is bought | the camera to a Jetson USB-A port: at least 1.6 m (its route along the arm with a slack loop at each joint, `wrist_camera.cable_length_mm`, is 1570 mm), its C end a right-angle plug (ruling P14) whose head is at most 5 mm thick, to fit the camera's +x notch (C1), its cable turned toward the camera's back. Or one right-angle USB-C adapter with such a head on a long enough cable (the adapter adds the cable's straight plug to the head's length) |
| so101 | 1 | 707 | official meshes, the twin-jaw gripper's with its Fin-Ray blades, the wrist camera's and the rest pad's in the URDF; official STEPs in the checks, STEP and renders | TheRobotStudio SO-ARM100, `so101_new_calib.xml`: the SO-101 follower arm's printed links, its stock base unused (`arm_base` replaces it), the gripper links rebuilt as the twin-jaw gripper with Fin-Ray blades (F5), with the wrist camera and its bracket. 707 g is the links with their five servos (official inertials, the STS3250 added), the gripper's printed parts, blades, screws and pin, the camera on its bracket with their screws and nuts, and the rest pad: the servo rows above count those servos for buying, and the printed rows `gripper_palm`, `gripper_jaw_a`, `gripper_jaw_b`, `wrist_cam_bracket`, `arm_rest_pad`, the blade plates and the `gemini_336` row are inside this mass too; don't add their mass again. The pan servo isn't in it: its mass counts in the STS3215 row |
<!-- BOM:END -->

The XT60 count is the pack's plug and the body's socket. The *so101* row is the SO-101 follower arm's printed links,
built as its own guide says, less its stock base (`arm_base` and `arm_base_collar` replace it) and less its gripper
body and moving jaw (our gripper replaces them). Its servos are counted in the rows above, bought as 12 V parts: the
STS3215 count has the 12 in the legs and 5 in the arm (the pan servo in `arm_base`, then the elbow, wrist flex, wrist
roll and gripper), and the STS3250 count has the 6 in the legs and the arm's shoulder lift. The row's 707 g is
everything that turns on the pan:
- the links with five of those servos, all but the pan servo (the official model's inertials, with the STS3250's
  extra 19.5 g on the shoulder; the official model puts the pan servo in its stock base);
- our gripper: its three printed parts, its four blades, its eight blade screws and jaw B's pin with its nut and
  washers;
- the camera on its bracket, with their four screws and the two boss nuts;
- the rest pad.

So when you add up the weights, don't add those five servos again, nor the rows for the gripper's parts, the
bracket, the pad, the blades and the camera; but do count the pan servo's 55 g. The arm's own screws and leads come
with its servos. The arm's servo adapter, a second Waveshare board in the room the deck
keeps for it over the first, isn't counted yet (see [Electronics](#electronics)).

## Assembly

You need a 2.5 mm hex key for the M3 socket head screws, zip ties, tape, and medium (blue) threadlocker.

A **strap** or **tie** below is a zip tie up to 4 mm wide. The slots it passes are 4 × 2 mm (`DECK_TIE_SLOT`,
`FEMUR_TIE_SLOT`), and the channels for it under the plates are 1.5 mm deep (`TIE_STRAP_RECESS`), sized for a tie
about 1.1 mm thick. A board's strap goes over the board, down through the slot on each side of it, and closes
under the deck.

**Before you start:**

- **Give each servo its bus ID.** Every Feetech servo ships as ID 1, and the 18 on the bus need one each. Connect them
  one at a time to the servo adapter and set the ID with Feetech's software (FD) or your own tool, then label the
  servo. Number them in the sim's order, `LEG_NAMES` × `JOINT_NAMES` in `hexapod/config.py` (the MuJoCo actuators'
  order), plus one:

  | Leg | coxa (STS3215) | femur (STS3250) | tibia (STS3215) |
  |---|---|---|---|
  | LF | 1 | 2 | 3 |
  | LM | 4 | 5 | 6 |
  | LR | 7 | 8 | 9 |
  | RF | 10 | 11 | 12 |
  | RM | 13 | 14 | 15 |
  | RR | 16 | 17 | 18 |

  The arm's six are on a bus of their own, so their IDs are 1–6 again: see [The SO-101](#the-so-101).
- **Centre every servo** before its horn goes on. With the servos centred as each rider slides on, a servo's centre
  is the sim's joint zero: coxa straight out, femur level, tibia square to the femur (knee 90°).

### Every joint: the order of the screws (R23)

The yaw, hip and knee joints are built the same way. A *holder* carries the servo; a *rider* turns with the horn:
its hub bolts to the horn, and its other cheek runs on a 623 bearing on an M3 axle through the holder.

1. **Seat the servo** in its holder with its supplied case screws. Push its horn onto the spline **without** the
   centre screw. Slide the axle's M3 nut into its side slot in the holder.
2. **Plug the bus leads on** through the holder's window once the servo is seated (fitted first, the plugs would
   catch the holder).
3. **Press a 623** into the rider's bearing seat, flush with the cheek's inner face.
4. **Slide the rider on** along its direction: the bracket onto the body at zero yaw, toward the body; the femur
   onto the bracket, level, toward the bracket's spine; the tibia onto the femur from below, hanging straight down
   (knee 90°). It has 0.3 mm of play along the axle.
5. **Axle screw first.** Fit the M3 × 10 axle through the rider's lip, the bearing and the holder, into the nut,
   and tighten it.
6. **Horn screws next.** Fit and tighten the four supplied horn screws through the rider's counterbores. They pull
   the horn up its spline to the hub.
7. **Centre screw last.** Fit the horn's centre screw through the hole in the rider's hub with a drop of medium
   threadlocker. **Snug it only**: torqued, it would pull the horn down against the bearing.

### One leg

1. **Coxa bracket.** Thread a zip tie through the bracket's tie pair at the knee lead's exit (it runs behind the
   arm, in the 3 mm gap the servo closes). Slide the STS3250 in from the open end and fit its four case screws; horn
   on, no centre screw; the femur axle's nut into the arm's slot from the open end.
2. **The STS3250's leads.** Plug both on through the bracket's window. Lay them into the slot along the bracket's
   outer (-y) face: the knee lead runs toward the spine under the tie pair and leaves the slot just past it; close
   the tie over it. The coxa lead runs on through the spine's slot and is tied to the spine's inner face at its two
   tie pairs.
3. **The knee lead on the femur**, with the knee servo still out: from the bracket, up the femur's -y face just
   past the hip box, along its top face (tied through the three tie pairs), over the edge into the last bay,
   through the far-end wall's slot, and into the arm's groove from inside the servo pocket, the plug end out through
   the window. No plug passes a closed hole: every slot is open on one side for laying the lead in.
4. **Knee servo.** Slide the knee STS3215 into the femur from its open end; four case screws; horn on, no centre
   screw; the knee axle's nut into the arm's slot from below. Plug the knee lead on through the window.
5. **Knee.** The tibia slides on from below at knee 90°, then the joint order above. The femur carries the knee
   axle.
6. **Foot.** Slide the cap bolt's nut into the side slot in the tibia's spigot, press the TPU cap onto the spigot
   until its rim meets the shoulder, and fit the M3 × 10 cross-bolt through the cap into the nut.
7. **Hip.** The femur slides onto the bracket, level, then the joint order above. The knee lead between the
   bracket's tie and the femur's first tie is the hip's slack loop: leave it free.

### Body

1. **Nuts first.** Each spacer wall's two columns take two nuts each, slid into their slots from the column ends
   (four per wall). The six coxa axle nuts slide into the bottom plate's slots from its edge; any time before the
   brackets go on.
2. **Bottom plate, top face up.**
   - The IMU's two nuts into the pockets under the floor (tape them), then the BNO085 with two M3 × 10 from above.
   - Stand the six spacer walls on it and bolt each from below, two M3 × 10. Leave these a little loose until
     the legs are on (step 11).
   - **Battery rail:** its four fixing nuts into the bosses' slots and the latch's pivot nut into the rear block's
     side slot. Set the rail on the bay floor over its slots and fit four M3 × 10 up from below. Snug them with the
     rail fully forward.
   - **Latch:** the M3 × 12 through the paddle into the pivot nut, paddle up.
   - **Fuse** on the floor beside the body's XT60 socket, so the unfused battery lead stays short. Hold it down with
     tape or a zip tie; no seat is modelled. Its leads go to the socket and to the kill switch; give the socket's
     lead slack for the rail's travel.
3. **Each hip.** Set a servo pad where the coxa servo's far end goes. Stand the coxa STS3215 on it, its connector
   over the plate's window, and fit its two far-end bottom case screws from below, through the plate and the pad.
4. **Body bus leads.** Plug each from below through the window (the leg's +y plug) and lay it inward in its groove
   under the servo.
5. **Under the top plate.** The arm pad's four nuts into the pockets under the pad, taped in: they hold the arm
   base (see [The SO-101](#the-so-101)) and are hard to reach once the plate is on. The four deck-post nuts into
   the bosses' side slots.
6. **Top plate.** Lower it onto the six servo tops and the walls, its hub holes over the horn splines. Thread each
   body lead's free plug up through it as it goes down: the middle legs' through the window by the centre, the
   corner legs' through the openings on the side strips. Bolt it to the walls from above, twelve M3 × 8, and fit
   each servo's two far-end top case screws.
7. **Coxa horns** onto their splines through the top plate, servos centred, no centre screws.
8. **Deck, on the bench.**
   - The mast: four M3 × 10 up through the deck into the foot's nut pockets (drop the nuts in from above).
   - The kill switch in its cradle; its strap goes over the switch, down outside each wall, through the slots, and
     across under the deck.
   - The D500 on the mast's seat. The seat has four M3 clearance holes (3.4 mm) on the estimated pattern
     (`D500_HOLE_PITCH`).
   - Strap the ESP32 under the deck and the boards beside the Jetson (servo adapter, servo buck) before the Jetson
     goes on: their straps pass under its edge. Then the Jetson, and the Jetson's buck. The deck has four M3
     clearance holes (3.4 mm) for the Jetson on the estimated pattern (`JETSON_HOLE_PITCH`).
   - Screws for the Jetson and the D500: M3 screws and nuts of a length to suit the board (the deck is 3 mm thick,
     the mast's seat 4 mm), or the board's own standoffs. Their length depends on the board's mounting thickness,
     which isn't known yet, so they aren't in the BOM. Check both patterns against your boards first.
9. **Deck onto the body.** Plug the six body leads into the servo adapter (see [Electronics](#electronics)), lay
   the bundle into the notch in the deck's front edge, lower the deck onto its posts and fit four M3 × 35 from the
   top into the nuts under the top plate.
10. **Legs onto the body** (the yaw joint). Plug the leg's coxa lead onto the coxa servo's free connector from
    below, through the window. Bring it out onto the plate beside the servo's -y side, run it along the servo and tie it
    through the pair past the servo's near end (the strap runs in the channel under the plate). The rest is the
    slack loop in front of the servo. Then slide the bracket on at zero yaw, toward the body: its hub through the top
    plate's slot onto the horn, its bearing arm under the bottom plate. Fit the M3 × 10 axle from below, then the
    joint order above.
11. **Tighten the spacer walls' bottom bolts** once all six brackets turn freely: the bottom plate isn't keyed to
    the servos, so it settles where the six axles put it.
12. **The arm** (below).
13. **Battery** (below).

### The SO-101

Build the arm as TheRobotStudio's guide says, with the servos bought as 12 V parts (5 × STS3215-C018 and 1 ×
STS3250 on the shoulder lift), all but two pieces:
- its stock base (`Base_SO101` and `Base_motor_holder_SO101`): `arm_base` and `arm_base_collar` take their place and
  hold its pan servo, the arm's `shoulder_pan` STS3215;
- its gripper body and moving jaw: our palm and two jaws take their place (steps 6 to 11 below), on the stock
  gripper servo.

**Before you start:** give the arm's six servos IDs 1–6 in joint order: `shoulder_pan` 1, `shoulder_lift` 2,
`elbow_flex` 3, `wrist_flex` 4, `wrist_roll` 5, `gripper` 6, the order of the sim's arm actuators (18–23). They are on
a bus of their own (see [Electronics](#electronics)), so their IDs 1–6 don't clash with the legs' 1–18 (which also start at 1).

1. **Pan servo into the base.** Plug the arm's bus lead (from the second servo adapter) into either of the pan
   servo's connectors, on its underside, and lay the lead into the slot along the middle of `arm_base`'s tower, out
   of its rear face. Press the servo into the tower by hand, output shaft up and its far end to the rear, keeping it
   square: the tower's ribs drag on its housing, and it closes the slot's top. Fit its two far-end bottom case screws
   (supplied) up through the flange's underside into its case: their heads sit in counterbores under the seat. The
   ribs and these screws hold the servo; the collar's ribs keep its output end from rocking. The other connector takes the stock arm's lead up to `shoulder_lift`.
2. **Collar.** Slide `arm_base`'s two nuts into the slots in its side walls from the channels in its rear face.
   Press `arm_base_collar` down over the servo's output end (its ribs drag too) and fit its two M3 × 35
   through-bolts down the side walls into the nuts. Then rock the pan servo in the base and collar by hand: it
   should not move. Without the ribs the collar's pocket would leave 0.5 mm a side of play (`SERVO_CLEAR`), about
   5 mm at the gripper (spec D2). If a rib is too tight to press in, scrape it with a blade. If something still
   moves, see what:
   - **the servo rocks inside the collar or the tower:** its ribs are too loose. Reprint that part with
     `FIT_CRUSH` + 0.1 mm;
   - **the collar shifts on the tower:** its bolts' clamp isn't holding it, and more crush won't help. The fix is a
     locating step between the collar and the tower (see [The arm](#the-arm)).
3. **Base onto the pad.** Set the base on the arm pad and fit four M3 × 12 down through the flange's counterbores
   into the pad's nuts under the top plate. Run the lead from the base's rear face back to the second servo adapter
   on the deck. Keep it rearward, in the slot: the shoulder's sweep was checked against the lead on that route
   (2.4 mm clear at worst).
4. **Shoulder onto the pan horn.** Centre the pan servo, then fit the stock arm's shoulder (`Rotation_Pitch_SO101`,
   with the rest of the arm on it) onto the pan horn as the stock arm's guide says, pointing straight forward: pan 0
   faces forward (+x).
5. **Before powering, turn the pan by hand** through its whole range, ±104° (`ARM_PAN_RANGE_DEG`), with the leads
   plugged in. At ±105° the shoulder's bracket touches the pan servo's connector pins, so set ±104° as the servo's
   limit too. The plugs on those pins aren't measured. With the estimated plug size (`BUS_PLUG`), placed where
   the stock arm puts its plugs, the shoulder overlaps them at every pan angle, by up to 1.7 mm, so the build's "arm
   pan servo plugs vs shoulder" row reads FAIL. Either the estimate is too large or the plugs rub; check by hand,
   and measure a plug if they do.

**The gripper.** It sits where the stock gripper body and moving jaw go, on the same wrist-roll horn and the same
gripper servo. See [The arm](#the-arm) for how it works.

6. **Palm and servo.** Fit the gripper STS3215 into `gripper_palm`'s servo pocket, and the palm onto the wrist-roll
   servo's horn, as the stock guide does with its gripper body: the palm keeps that body's servo pocket and horn
   seat. The palm turns 0.272 mm from the wrist's bracket as the wrist rolls, the stock body's own gap. If your palm
   prints oversize it can rub there, so roll the wrist by hand before powering it.
7. **Jaw A** goes on the gripper servo's horn with the horn's screws, as the stock moving jaw does: it keeps that
   jaw's horn seat.
8. **The blades.** Set two blades in each jaw's two slots, their ridged edges facing the other jaw, tips down. Each
   blade takes two M3 × 20, through the jaw's outer ear and the blade into the tapped holes of the jaw's centre rib
   (no nuts): 4 screws a jaw, 8 in all.
9. **Jaw B on its pin.** Slide the M3 nyloc nut into the slot in the palm's inner pin boss. Set jaw B's hub between
   the palm's two pin bosses, with an M3 washer on each side of it. Mesh its gear teeth with jaw A's so the two jaws
   stand at the same angle, as mirror images: closed, their blades meet along the middle. One tooth off shows as
   about 17° between them. Push the pin, an M3 × 20, through the outer boss from the palm's gear side, through the
   washers and the hub, into the nyloc, and tighten it until its head seats. The bosses stand 0.2 mm wider than the
   hub and its washers, so the nut doesn't clamp the hub: jaw B must turn freely. With 9 M3 × 20 in the bill (8 for
   the blades, 1 for the pin), this is the ninth.
10. **Calibrate the gripper.** Set its closed end with the jaws pressed together until the blades' ridges meet. Then
    set the open end: the CAD's is 96°, just short of where jaw B's blade carrier meets the palm's top plate, at
    about 96.6°.
11. **Set the wrist roll's limits** to −92° and 97° in the servo (`TWIN_WRIST_ROLL_DEG`). A degree past either end, a
    closed jaw comes within 1 mm of the wrist's bracket, and further on its gear sector hits it. The camera's
    clearance to the wrist was also checked only between them. The stow's −90° and the picks' −87.2° are inside.

**The wrist camera** (an Orbbec Gemini 336) rides on the palm's +y face, the side away from the gears.

12. **Nuts.** Slide an M3 nut into each of the two camera bosses on the palm's +y face. Their slots open sideways,
    away from each other. The one on jaw A's side opens toward jaw A, with at least 7 mm of room at any gripper
    angle.
13. **Camera onto its bracket.** Screw the camera's back to the bracket's plate with two M3 × 6 into its two back
    holes. Those holes take only 3 mm of thread: never use a longer screw. Turn the camera so its USB-C end is on jaw
    B's side.
14. **Bracket onto the palm:** two M3 × 8 through its foot into the bosses' nuts.
15. **The cable.** Plug a right-angle USB-C (USB 3) plug into the camera and turn its cable toward the camera's back,
    up toward the wrist. Its head must be at most 5 mm thick to fit the notch round the camera's port. A straight
    plug sticks out too far: stowed, the camera would reach past the 60 mm either side of the robot's centre line
    that the folded arm keeps to. Run the cable up the arm, tied along each link with zip ties through existing holes or
    small printed clips. Leave a slack loop of about 30 mm radius at each joint: the wrist roll, the wrist flex,
    the elbow, the shoulder lift and the pan. Then take it out of the base's rear face, over the deck, to one of the
    Jetson's USB-A ports, the way the pan servo's lead runs. That route measures 1570 mm, so the cable must be at least
    1.6 m long.

**The rest pad.**

16. **Bond the two pads** to the upper arm's two cheeks with a flexible polyurethane adhesive, the shoe-repair type
    (`ARM_REST_PAD_BOND`). Each pad's back is cut to its own cheek, so it fits in one place: where the forearm's
    wrist-servo holder lands as the elbow folds. No official part is cut or drilled. Let the bond cure before the
    arm folds onto it.
17. **Before the robot walks,** set the stowed arm's torque limits as [The arm](#the-arm) says, under "On the robot".

### Battery

- **Out:** switch off at the kill switch (the rear edge of the deck, facing back). Set the rear legs straight out
  (coxa 0). Lift or tip the robot, reach up through the bottom plate's window just ahead of the battery bay, on the
  robot's right of centre, and pull the body's XT60 socket forward off the pack's plug. From behind, back the
  latch's pivot screw off about a turn and swing the paddle a quarter turn so it lies flat under the pack. Slide the
  pack out backwards between the rear legs. The build checks this pose: the pack clears every leg until it is behind
  the robot ("battery slides out past the rear legs"). It also slides out with the rear legs swung up to about 28°
  rearward, but not at their full 42° ("battery slides out: rear coxa limit").
- **In:** slide it in to the rail's front stop, swing the paddle up and snug its screw, plug the XT60 from below,
  switch on.
- **Balancing:** loosen the rail's four fixing screws from under the robot, slide rail and pack anywhere in their
  34 mm of travel, and tighten them. The rear legs' swing limits the travel (`BATT_RAIL_TRAVEL`), so it is less than
  the 60 mm first asked for. With the arm folded, the rail cannot centre the CoM: it
  would need the battery at x −153 mm, past the rail's −86 to −52. At −86 the CoM is at x 9.1 mm (the "CoM:
  arm_battery_rearmost" row), and the tripod's margin is 113.9 mm.

## Joint ranges

- **Coxa ±42°** (`COXA_RANGE_DEG`, your call, R36). With a neighbour at its stride's end, legs would touch at 43.5°
  in the walk stance and at 43° in the tall one (in the low one, not before 45°). Never drive a coxa past its limit:
  set the limit in the servo too.
- **Femur −60° to +90°** from level.
- **Knee 28° to 160°** (included angle; R26). Below about 27° the tibia meets the femur.
- **The coupled limit (R27):** with the femur at −60° the knee folds only to 34.5°, or the foot cap runs into the
  bracket's bearing arm under the yaw axis. It eases as the femur rises (32° at −55°, 29° at −50°) and is gone from
  about −48°. The sim's per-joint limits and the URDF can't express it; the gait keeps the femur above +16°.
- Angles: the knee here is the included angle, 90° plus the sim's tibia angle.
- **Arm pan ±104°** (`ARM_PAN_RANGE_DEG`, measured; the official ±110° narrowed): one degree more and the shoulder's
  bracket touches the pan servo's connector pins. Set it in the servo too, and see
  [The SO-101](#the-so-101) for the plugs.
- **Arm wrist roll −92° to 97°** (`TWIN_WRIST_ROLL_DEG`, measured; the official −157° to 163° narrowed): a degree
  further either way, a closed jaw comes within 1 mm of the wrist's bracket. Set it in the servo too.
- **Arm gripper −4.8° (closed) to 96° (fully open)** (`TWIN_GRIPPER_RANGE_DEG`, measured): our gripper's own range
  (see [The arm](#the-arm)). Jaw B follows it, turned the other way.
- The arm's other joints keep their official ranges.

## Electronics

- **The bus:** each leg is a chain, body → coxa STS3215 → STS3250 → knee STS3215, so one lead crosses the hip and
  none the knee. The leads are stock Feetech leads with a plug at each end; every cable path is a slot open on one
  side, so nothing needs crimping.
- **The servo adapter** (Waveshare) probably has about 2 bus ports for the 6 leg chains, so you'll need a bus hub
  or spliced leads. This is unconfirmed: check your board.
- **The arm's bus** is a second one: a second Waveshare servo adapter, in the room the deck keeps for it over the
  first, drives the arm's six servos, IDs 1–6. Its lead runs from the base's rear face to the pan servo, and the
  stock arm's leads chain the rest. How many ports that board has is unverified too. The second adapter isn't in the
  BOM or the masses yet.
- **The arm's power:** the same 12 V servo rail as the legs (spec D3). The sim and the checks model all six arm
  servos as 12 V parts (the legs' STS3215 and, on the shoulder lift, an STS3250), and every arm torque figure
  here assumes it. Buy them as 12 V parts: 5 × STS3215-C018 and 1 × STS3250. A 7.4 V STS3215 gives about 2/3 of
  that torque, about 0.65 N·m sustained, and needs a 7.4 V rail of its own: don't put one on the 12 V rail. With
  them, the 150 g pick under [The arm](#the-arm) would still hold (the elbow needs 0.592 N·m of the 0.65), but the
  stow would not: the wrist flex needs 0.221 N·m, over its 25 % cap of 0.16.
- **The wrist camera** runs on one USB 3 cable to one of the Jetson's USB-A ports, which also powers it (under 3 W).
  The cable must be at least 1.6 m long, with a right-angle USB-C plug at the camera (see
  [The SO-101](#the-so-101), step 15).
- **Power:** the XT60 unplugs from below the robot; the fuse sits beside it on the floor; the kill switch is at the
  rear, on the deck's back edge.
- The ESP32 hangs under the deck, below the Jetson; the IMU sits on the floor near the centre; the lidar's lead runs
  down inside the mast.

## The arm

The SO-101's links, joints and masses are its official MuJoCo model's, with the STS3250's extra 19.5 g on the
shoulder (`cad/so101.py` reads `cad/vendor/so101/so101_new_calib.xml`); the checks use its official STEPs for its
shape. Its stock base is replaced by `arm_base` and `arm_base_collar`, and its stock gripper body and moving jaw by our
twin-jaw gripper. It also carries a wrist camera and a rest pad. The gripper's, the camera's and the pad's masses are
measured from their parts (`TWIN_INERTIALS`, `CAMERA_INERTIAL`, `ARM_REST_INERTIAL`). The numbers below are the
build's: hard rows must hold, the others report. The sim's are from `hexapod/` (`python view.py --pick 300 0`, see the
[root README](../README.md#the-arm)).

- **Base (D2).** The pan output is 54.2 mm over the pad (`ARM_BASE_PAN_Z`; the stock base's is 64.8), the lowest at
  which the shoulder's sweep clears the base's flange by 2 mm (`ARM_SWEEP_CLEAR`) over the pan's ±104°. The pan
  lead's route into the base clears the sweep by 2.4 mm. The arm and its base weigh 798 g. Of that, 707 g turns on
  the pan: the SO-101's links with their five servos (the shoulder lift's STS3250 included), our gripper with its
  blades, the camera on its bracket, and the rest pad. The other 91 g is the base with its pan servo.
- **The pan servo's grip (G1).** Crush ribs in the tower and the collar hold the pan servo with no play, so the
  arm's tipping goes into the printed walls, not into its two far-end screws.
  - At 2× the worst pick's tipping (1.58 N·m pitch, 0.39 roll), the ribs' bearing stress is at most 40.8 MPa, on
    the tower's rear ribs, within PETG's in-layer yield of 47 (`PETG_YIELD_MPA`; hard). The collar's near end takes
    27.1 MPa, the tower's sides 20.3 and the collar's sides 6.7.
  - The pan servo's own twist at its stall (2.94 N·m) puts at most 40.4 MPa on the tower's side ribs, 125 N a side
    over the 23.5 mm between the collar's side ribs and the tower's. Reported: it is an upper bound, since the end
    ribs and the servo's case screws share that twist.
  - The collar takes 252 N sideways at worst. Its two bolts' clamp must hold that by friction, about 250 N from two
    estimates (`M3_CLAMP_N`, `PETG_FRICTION`). That is about 1 % over, so the row reads FAIL; it is reported, not
    hard, because both figures are estimates. If the collar shifts on the tower, the fix is a locating step between
    them, not more crush.
- **The gripper.** Our twin-jaw gripper takes the place of the stock gripper body and moving jaw. Its parts are
  `gripper_palm`, `gripper_jaw_a` and `gripper_jaw_b`, with four Fin-Ray blades (TPU, from the designer's file).
  - **How it works.** The palm keeps the stock body's servo pocket and wrist seat. Jaw A turns on the gripper servo's
    horn, as the stock moving jaw did. Jaw B turns on an M3 pin in the palm, 41.4 mm from the servo's shaft. A gear
    sector on each jaw, on the palm's −y side, ties the two 1:1. So jaw B turns as far as jaw A, the other way, and
    the jaws stay mirror images about a plane 0.5 mm off the wrist's twist axis.
  - **The gears:** module 2 mm, 21 teeth on the full circle, a 6 mm face, each tooth thinned 0.15 mm for backlash.
    At the servo's full stall (2.94 N·m), on one jaw alone, a tooth takes 45.9 MPa, within PETG's 47.
  - **The blades** bend round what they hold; two sit in each jaw, ridged edges facing the other jaw.
  - **Range:** −4.8° to 96° (`TWIN_GRIPPER_RANGE_DEG`). At −4.8° the blades meet. At 96° it is fully open: jaw B's
    blade carrier meets the palm's top plate at about 96.6°.
  - **The tool point** (`TWIN_TOOL_POS`) is on the jaws' mirror plane, midway across the blades and 10.7 mm back
    from the fingertips (`FINRAY_GRIP_DEPTH`). That depth keeps the lower fingertip 5 mm off the ground at every
    pick (`ARM_TIP_CLEAR`).
  - **The opening.** The widest item it can grip at the tool point's depth is about 127 mm across, with the gripper
    at 35°. Past that the blades swing up out of that level. Fully open, the fingertips are 222 mm apart, and the
    blades' nearest points 83.5 mm.
  - **Its mass** is 132.5 g: the palm 45.7 g, the jaws 20.4 and 19.7 g, the four blades 31.6 g, the eight blade
    screws 12.8 g and jaw B's pin with its nut and washers 2.3 g. Not its servo. The Fin-Ray gripper's printed parts
    and screws it replaced weighed 114.6 g. Its row reports the difference and reads FAIL; that is not a stop.
- **The wrist camera:** an Orbbec Gemini 336 (99 g), 111.8 g with its bracket, screws and nuts.
  - **Where it sits.** On a printed bracket (`wrist_cam_bracket`) raised off the palm's +y face, the side away from
    the gears, like the LeRobot SO-101's wrist-camera mount. Its 90 mm length runs across the jaws, its two depth
    imagers centred over the jaws' mirror plane (the colour lens is 11 mm off it). Its inner face stands 65 mm from
    the wrist's twist axis. The top of the camera, its plug and the bracket is level with the wrist-flex axis. It
    looks down along the fingers, leaning 20° toward the gap between them (`CAMERA_POSE`, `CAMERA_TILT_DEG`).
  - **The grasp view.** At every pick, the fingers may hide at most a quarter of the colour lens's view of the gap
    between the jaws and of the item (`CAMERA_RGB_HIDE_MAX`). At worst they hide 8.7 % of the gap and 9.7 % of the
    item. The item is 112.9 mm from the colour lens, past the depth imagers' 100 mm minimum.
  - **The open view.** With the jaws fully open, nothing of the gripper or the wrist shows in the colour lens's
    frame, at any wrist roll. The depth imagers see 3.1 % of their frames covered.
  - **The look-ahead, stowed.** The camera looks straight ahead, 20.3° below horizontal. It sees all 112 points of a
    100 mm grid on the ground from 0.5 to 2 m past the front feet, within 300 mm of the centre line.
  - **Clearances.** With its bracket, its plug, the cable's first 30 mm and the screw heads, it clears the wrist by
    3.75 mm over the roll's −92° to 97°, and the jaws by 12.1 mm (3 mm required, `ARM_STOW_CLEAR`). The camera
    with its plug and cable, without the bracket, clears the wrist by 26.5 mm.
  - **The plug.** A right-angle USB-C plug, its cable turned along the camera's back (see
    [The SO-101](#the-so-101), step 15). With it, the stowed camera stays within 48.3 mm of the centre line. A
    straight plug would put it past the 60 mm band.
- **Stowed (D5, as the fold design amends it):** `ARM_STOW_DEG` (0, −70, 88.28, −18, −90, 96)° (`shoulder_pan` to
  `gripper`). The arm folds, its forearm lying on a TPU rest pad, and the gripper is fully open. The robot walks with
  it so.
  - **The fold:** the elbow sits at 88.28° (`ARM_REST_SEAT_DEG`), where the forearm's wrist-servo holder lands on the
    pad. The camera looks ahead and down, and the elbow's weight goes into the pad. Bare, the holder would meet the
    upper arm at 90.72°.
  - **The camera:** it looks 20.3° below horizontal at the stow. The ranking aims at 15° (`ARM_STOW_LOOK_DEG`), but at
    wrist roll −90° the camera is 20° (`CAMERA_TILT_DEG`) below the gripper's approach, and the approach points down.
    So 15° is out of reach, and the user accepted about 20° on 2026-12-06. The approach axis points ahead, 0.28° down.
    The weight row ("grams off the gripper for a 15 deg camera") reads "no 15 deg pose" with the least pitch, 20.3°.
    That line is permanent while the tilt is 20°.
  - **The reach:** the gripper ends 28.1 mm past the front feet (x 261.0 mm, the feet at 232.9). 80 mm is allowed
    (`ARM_STOW_FRONT_REACH`). Every other part stays behind the front feet.
  - **The open jaws** stand out to |y| 111.9 mm, past the 60 mm band (`ARM_STOW_HALF_Y`) every other part keeps to
    (the widest is the camera, at 48.3 mm). The user chose this on 2026-12-06. Past 60 mm, the jaws' lowest point
    is 153.6 mm high, over the legs' top (128.8 mm) plus 3 mm, and the exact sweep holds them clear of the legs over
    the gait. The limit is `ARM_STOW_JAW_HALF_Y` (120 mm). Mind what rides beside the robot.
  - **Clearances:** the arm clears the body, deck, Jetson, mast and the legs over the walk gait by at least 3 mm
    (`ARM_STOW_CLEAR`). The forearm touches the pad and nothing else: its nearest other solid is 3.58 mm away, the
    forearm's `under_arm` against the upper arm.
  - **The rest pad** (`cad/parts/arm_rest_pad.py`, TPU, the foot class): two cheek pads on the upper arm, printed as one
    part and bought as one set. Each is 4 mm thick (`ARM_REST_PAD_T`, over `MIN_WALL`): 20.5 × 9.2 mm and 20.5 × 11.3
    mm. Their backs are cut from the upper arm's own cheeks, and they are bonded with a flexible polyurethane adhesive
    (`ARM_REST_PAD_BOND`). No official part is cut, drilled or reprinted. `python -m cad.arm_rest` writes its STL.
    - The forearm's rounded edges land on the pads' inner corners, not on their faces. That is a few newtons on TPU. The
      pads may take a set, and printed outer face down those edges are the first layer's and may flare.
    - With the shoulder lift above 65° (`ARM_REST_LIFT_MAX_DEG`) a pad comes within 2 mm of the shoulder. It touches the
      shoulder's lift-servo holder from 91°. No pick goes above 61.1°. A software lift limit is the user's call.
  - **The torque with the rest:** the elbow's gravity torque is 0.798 N·m, and the pad pushes back with 8.7 N (6.1 to
    11.3 N would keep every servo inside its cap). So the elbow holds nothing at the seat. The other servos hold
    `shoulder_lift` 0.260 N·m (43 % of its cap of 0.6125), `wrist_flex` 0.221 N·m (91 % of 0.2426, the thinnest), and
    `wrist_roll`, `gripper` and `shoulder_pan` almost nothing. The caps are 25 % of each servo's sustained torque
    (`ARM_STOW_TORQUE_FRAC`).
  - **On the robot:** while stowed, set each arm servo's torque limit to `stow_torque_fractions()` of its stall
    (0.0825 for the STS3215s, 0.125 for the STS3250), through the torque-limit register. Put them back to full before
    unfolding. Unfold the elbow first (30° open off the seat), and fold back in reverse. Command the elbow at the seat,
    never past it.
  - **The robot's CoM** with it is at (13.72, 0.26, 46.37) mm at the walk stance, and the tripod's stability margin is
    109.8 mm (113.0 without the arm). With the battery rearmost on its rail (x −86 mm), the CoM is at x 9.1 mm and the
    margin 113.9 mm. The rail can't centre the CoM now: it would need the battery at x −153 mm, past the rail's end.
  - In the sim, at the tripod's top speed (0.16 m/s), the stowed arm sits on its rest in every step after the first
    second and touches nothing else. Its joints stay within 0.48° of the stow with full limits, and 0.69° with the stow
    caps, both worst at the landing. The wrist flex's mean torque is 0.221 N·m (91 % of its cap). The elbow servo
    carries about 0.127 N·m (52 % of its cap) because the sim's contact is soft: the forearm sinks about 0.25° into the
    pad.
  - The pick leaves the fold elbow-first: the elbow opens 30° (`PICK_UNFOLD_DEG`), then the rest of the arm moves. The
    path from the stow to the pick clears the robot by 8.0 mm at worst (the shoulder's bracket to the top plate), and
    its closest arm-to-arm pair is 3.01 mm, at the stow.
- **Pick (D6).** The zone is ground points at x 260–340 mm and y −60 to 60 mm (27–107 mm ahead of the front feet),
  at the walk stance with all six feet down.
  - All 25 points of a 5 × 5 grid over it are reachable, the tool point 20 mm over the ground and the gripper
    leaning at most 20° from straight down (30 allowed).
  - The gripper opens to 25° for the pick. Its blades are then at least 61.9 mm apart from the tool point's level up
    to the item's top, and the item spans up to 57.8 mm across the jaws.
  - A 150 g item needs 0.592 N·m at worst, at `elbow_flex`, of its STS3215's sustained 0.970. The heaviest item it
    can hold at the zone's far corners is 487 g, limited by the same servo.
  - The CoM stays 196.3 mm inside the six feet while picking (50 required). The arm keeps 3.11 mm clear of the robot
    and of itself (2 required; only the jaws may touch the ground). The closest pair is the wrist and jaw B.
  - In the sim, the scripted pick at the zone's centre and two opposite corners lifts the item 79.6 to 79.8 mm. The
    body drifts 0.84 mm at most and tilts less than 0.1° (5 mm and 2° allowed).

## Strength and stiffness

- **Beam theory, not FEA** (`cad/stiffness.py`). The femur and the tibia are beams, each cut into sections that
  count only the printed skin (the walls); infill counts for nothing.
- **Left out:** the bracket's and the servos' give (taken as rigid), shear, the twist of the femur's U-channel, the
  TPU cap and the joints' play.
- **Also left out: how the servos sit in their pockets.** They are held only by their far-end case screws (see
  [Before you print the legs](#printing)): about 1–2 mm of foot slop, and about 65 N (130 N at ×2) of radial load on
  the coxa servo's output shaft, by the review's estimate. None of it is in the deflection figure. The planned fix
  is in the femur rework the STS3250 measurements trigger.
- **The load:** the heaviest foot's share of the robot's weight with the SO-101 stowed on it, × 2 for shock
  (`SHOCK_FACTOR`), or the brief's 33 N if that were larger. The foot must deflect less than 1 mm
  (`DEFLECTION_MAX`); the build's table gives the number.
- **The femur's neck (R43).** About 110 mm from the hip, where the knee hub's hole meets the bus-plug window, the
  femur is thinnest. The build reports the bending stress there. The femur prints flat, so that stress runs along
  the layers, the strong way. If a femur ever cracks there, the fix is to stop the plug window short of x 107.5.

## Thin walls on purpose

The walls are at least 3 mm (`MIN_WALL`) except where a servo or bearing sets them. Each is named in `params.py`:

- **R15:** the spacer boss under each 623's inner race: 0.8 mm round the M3 hole (the race sets its size).
- **R16:** about 1.9 mm beside the case-screw holes where the pads are trimmed to the STS3215's bottom bump, and
  2.45 mm in the hub between the horn's centre-screw hole and its screw holes.
- **R20:** about 1.25 mm in the horn cheek between the centre-screw hole and the horn screws' counterbores
  (squeezed under the screw heads).
- **R24:** the nut slots' faces are 2.1 mm: the brief's 2 mm rule round nuts, not the 3 mm minimum.
- **G1:** the pan servo's crush ribs are `CRUSH_RIB_W` (1.0 mm) wide. They are small on purpose: the servo crushes
  them by `FIT_CRUSH`.

## Assumptions

- **Masses:** a printed part is a solid skin of its print class's walls (0.42 mm lines) round infill at the class's
  fraction, at PETG 1.27 or TPU 1.21 g/cm³. Bought parts weigh their `VENDOR` mass, spread through their STEP or box.
  The SO-101's links weigh what its official model says (their inertials, servos included), with the STS3250's
  extra 19.5 g on the shoulder; its base is ours, and so are its gripper, camera bracket and rest pad, measured from
  their parts.
- **The gripper's blades** are rigid in the CAD and the sim. The real TPU blades bend round what they hold, so the
  real closed end is a little past the CAD's: set it by hand ([The SO-101](#the-so-101), step 10).
- **The blades' masses** (7.9 g each) are measured from the designer's 3MF at its own print profile (6 walls, 25 %
  infill).
- **`M3X20_MASS_G`** (1.6 g, a steel M3 × 20 socket head screw) is an estimate.
- **The camera's mass** is its listed 99 g, spread through its STEP. Its plug and cable aren't in it.
- **Jaw B follows jaw A** through a mimic joint in the sim and the URDF: its angle is always exactly minus the
  gripper's. Those models leave out the gears and their backlash.
- **Fasteners, bearings and wiring** aren't modelled as parts; `MASS_WIRING_ALLOWANCE_G` (150 g) covers them,
  spread over the body.
- **The foot** is a sphere of `FOOT_R` (12 mm) centred on the tibia's axis `TIBIA_LEN − FOOT_R` from the knee; it
  touches the ground `FOOT_R` below its centre. The sim's foot is the same sphere.
- **Fit clearances** are on the diameter, added to the nominal size.
- **The six legs are identical**, so every leg's links weigh the same.
- **The sim walks at one stance reach** at every body height (85 mm out); the CAD also checks the brief's low and
  tall poses at their own reaches (100 mm and 81 mm out, at 94 mm and 129 mm high).
- **Estimated masses** are marked "estimate" in `VENDOR` (see below).

## Estimates and open items

- **STS3250-C002** (the femur servo): a parametric placeholder copied from the STS3215 until its drawing or caliper
  measurements arrive (R11). Every number is marked UNVERIFIED in `params.py`.
- **Jetson Orin Nano:** a 100 × 79 × 60 mm box; its mass is an estimate; its hole pattern (`JETSON_HOLE_PITCH`) is the
  old Nano dev kit's. Check it before printing the deck.
- **LDROBOT D500:** a box; its scan height (`D500_SCAN_H`, 24 mm) and hole pattern are estimates.
- **Buck converters:** no part chosen; their boxes are envelopes.
- **The arm's pan servo plugs** (`BUS_PLUG`, the same unmeasured estimate as the legs'): they decide whether the
  pan's ±104° holds with its leads plugged in. Check by hand before powering ([The SO-101](#the-so-101)).
- **The arm's servos:** modelled as 12 V parts, 5 × STS3215-C018 and 1 × STS3250 on the shoulder lift (spec D3);
  see [Electronics](#electronics) for the 7.4 V servos.
- **The STS3250's housing, horn and rear shaft** are taken equal to the STS3215's. Caliper them before printing the
  motor holder and the upper arm.
- **`FIT_CRUSH`** depends on the printer. Print the collar first and try it on the servo.
- **Estimated masses** in `VENDOR`: the Jetson, ESP32, servo adapter, both bucks, BNO085, kill switch, fuse and
  XT60. The servo adapter's ports, the IMU's holes and the bus plug and lead sizes are estimates too.
- **Supplied servo screws:** the horn screws are taken as M3 and the case screws as M2 self-tappers; their lengths
  aren't checked.
- **Not analysed:** the deck's rear overhang (about 89 mm, carrying the mast, the lidar and the kill switch), and
  the coxa lead's slack loop at the front hips, which nothing holds in (its room is only kept free).
- **The arm's collar slip:** the collar takes 252 N sideways at worst, against its two bolts' friction, about 250 N
  from two estimates: about 1 % over, on a reported row. If it slips on the real arm, the fix is a locating step
  between the collar and the tower. Whether to add it now is your call.
- **The pan servo's tower ribs** take 40.8 MPa at twice the worst pick's tipping, of PETG's 47: the grip's thinnest
  margin.
- **The stowed wrist flex** holds 0.221 N·m while the robot walks, 91 % of its stow cap of 0.243 N·m.
- **The stowed elbow in the sim** carries about 0.127 N·m, 52 % of its stow cap, where the CAD's statics give 0. The
  sim's contact is soft, so the forearm sinks about 0.25° into the pad.
- **The rest pad and the shoulder lift:** above a lift of 65° (`ARM_REST_LIFT_MAX_DEG`) a pad comes within 2 mm of
  the shoulder, and from 91° it touches it. No pick goes above 61.1°. A software limit on the lift is your call.
- **The robot's CoM** with the arm stowed is at x +13.7 mm, and the tripod's stability margin is 109.8 mm (it was
  120 mm with the arm's earlier stow and gripper). The battery rail can't bring the CoM back to the centre: that
  would need the battery at x −153 mm, past the rail's end.
- **The camera's plug and cable** aren't in its mass, and the right-angle plug's size (`CAMERA_PLUG_RA`) is an
  estimate: measure the one you buy.

## MuJoCo

- The sim builds its own model and takes its masses from `cad/out/mass_properties.json`.
- For the CAD itself in MuJoCo, load **`cad/urdf/hexapod_cad.xml`**, not the URDF beside it: the base and coxa
  contacts, and the base and arm shoulder's, are excluded only in the MJCF (R44). The build writes both.
- **The arm in them** (spec D9), named as the sim names it: `base_link` carries the arm base (its two parts and the
  pan servo); then the SO-101's links `arm_<link>` on their joints `arm_<joint>`, in the official frames, with the
  official model's inertials (with the STS3250's extra 19.5 g on the shoulder) and the pan's ±104°. Our gripper's
  three links (the palm's, jaw A's and jaw B's) carry inertials measured from its parts. The camera's is added to
  the palm's link, and the rest pad's to the upper arm's.
  - `arm_jaw_b`, jaw B's link, turns on a joint of its own that mimics the gripper's at −1 (in the MJCF, a joint
    equality).
  - `arm_tool` is a frame without mass at the tool point, on the jaws' mirror plane, 10.7 mm back from the
    fingertips.
  - `wrist_cam` is a frame without mass at the camera's colour lens, its z axis along the view. The sim has a
    camera there, `arm_wrist_cam`.
  - The arm collides as the boxes fitted to its meshes (`ARM_COLLISION`), as in the sim. It is drawn with its meshes,
    copied into `cad/urdf/meshes/`, when they are in `cad/vendor/so101/assets/`, and with those boxes when they
    aren't.
- **The URDF row** checks that both models have the 25 joints (the legs' 18, the arm's 6 and jaw B's), no actuators
  and the CAD's mass with the arm (5317.0 g), and that the MJCF has no contact at qpos 0 and the three stances, the
  arm at 0 and stowed.

## Changing params.py

- **Derived values follow by themselves.** A value whose comment gives a formula is computed from it in
  `params.py`: for example `PITCH_HUB_D`, `PITCH_ARM_T`, `ARM_PAD_HALF`, `ARM_PAD_RIB_Y`, `BODY_FRONT_TAB_Y`, the arm
  pad's walls in `BODY_SPACERS`, `DECK_POST_D`, `BUS_CABLE_W`, `BATT_RAIL_TRAVEL` and the yaw stack's heights. The
  part counts (`PART_COUNTS`) come from `LEG_NAMES` and `BODY_SPACERS`, and the screws and nuts from each part, so
  the print list and the BOM follow too.
- **Measured values are outputs stored as inputs.** When one stops holding, the row that guards it prints the value
  to set:

  | Value | Row |
  |---|---|
  | `LIDAR_SCAN_Z` | "lidar scan plane clear" (hard) |
  | `BATT_REAR_LIMIT_X` (and with it `BATT_RAIL_TRAVEL`) | "battery rail travel and limits (R29)" (hard) |
  | `KNEE_MIN_AT_FEMUR_MIN` | "knee floor at the femur's floor (R27)", "R27 boundary pose vs body" |
  | `COMPONENT_POS` | "components don't overlap", "body parts only touch", "airflow over the Jetson and bucks" and "arm keep-out empty" list the placements whose comments' rules now give other values; "ESP32 near the Jetson" and "IMU near the centre" say where to move them |

  Other hand-set numbers (positions, sizes) are design calls: when one stops fitting, a hard row fails and names
  the part.
- **Then rebuild:** run `python -m cad.build`. It regenerates `cad/out/mass_properties.json`, since its hash of
  `params.py` no longer matches. Set any measured value the table reports and build again. Commit `params.py`, the
  new mass file and the README together. Until the mass file is rebuilt, the sim warns that it is out of date.

## The mass file

`cad/out/mass_properties.json` is committed: the sim reads it, and it carries a hash of `params.py`. **Regenerate it
after any change to `params.py` or after adding vendor STEPs:** run the build, then commit the file. The build
rewrites it only when it is stale, or when its numbers changed and this machine has every vendor STEP it was written
with (R45), so repeated builds don't dirty git, and a clone without the STEPs leaves it alone. The table's
"mass_properties.json numbers vs this CAD" row says which bought parts came from a STEP and which from a box.
