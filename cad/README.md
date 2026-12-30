# Hexapod CAD

A build123d model of the hexapod's printed parts: six legs (coxa bracket, femur and its belly plate, a two-piece
tibia, TPU foot cap), a body of two ASA plates with a battery rail and an electronics deck, and a pan turntable unit
that drops into the top plate's arm pad and carries a LeRobot SO-101 arm on two 6808 bearings, its pan servo hanging
under the plate. The Jetson rides on the deck in its printed case, the case's cover held down by eight magnets instead
of screws. The arm carries our own twin-jaw gripper, a wrist camera on a printed bracket, and a rest pad it folds onto
while the robot walks. Every number lives in [`params.py`](params.py), which the MuJoCo sim in
[`hexapod/`](../hexapod) imports too, so the CAD and the sim share one geometry. The build checks the design, writes
a STEP file per part to print, and writes the masses the sim walks on.

Every design decision and its trade-off is listed in
[the decisions summary](../docs/superpowers/specs/2026-11-26-hexapod-cad-decisions.md). The design itself is in
[the CAD spec](../docs/superpowers/specs/2026-11-24-hexapod-cad-design.md), and the arm's in
[the SO-101 arm spec](../docs/superpowers/specs/2026-12-02-so101-arm-design.md). The arm's later changes have specs of
their own: [the twin-jaw gripper](../docs/superpowers/specs/2026-12-03-arm-twin-jaw-gripper-design.md) (with its
[TPU claws](../docs/superpowers/specs/2026-12-06-arm-claw-gripper-design.md), which replaced the
[Fin-Ray blades](../docs/superpowers/specs/2026-12-02-arm-finray-gripper-design.md)),
[the wrist camera](../docs/superpowers/specs/2026-12-03-arm-wrist-camera-design.md),
[the folded stow](../docs/superpowers/specs/2026-12-04-arm-stow-fold-design.md) and
[the pan turntable](../docs/superpowers/specs/2026-12-10-arm-turntable-drop-in-design.md). The calls made on the
arm, and what else was possible, are in
[the arm's decisions](../docs/superpowers/specs/2026-12-02-so101-arm-decisions.md). The deck's have specs too:
[its electronics](../docs/superpowers/specs/2026-12-06-deck-electronics-design.md) and
[the Jetson's case on it](../docs/superpowers/specs/2026-12-06-jetson-case-magnet-mount-design.md).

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

**Then write the gripper's, the camera's, the rest pad's and the pan turntable's meshes.** Each command below writes
STL files into `cad/vendor/so101/assets/`, which git ignores. Run them after the fetch above: the gripper's palm and
jaws, the pad and the new shoulder bracket are built from the SO-101's STEPs (the claw is drawn from `params.py`
alone).

1. **The gripper's palm, jaws and claw:** `python -m cad.twin_jaw`. Run it again whenever a gripper part changes, or
   the sim shows the old shapes.
2. **The wrist camera and its bracket.** Save Orbbec's STEP as `cad/vendor/gemini_336.step` (see
   [Vendor files](#vendor-files)), then run `python -m cad.wrist_camera`.
3. **The rest pad:** `python -m cad.arm_rest`. It also prints the rest's measurements.
4. **The pan turntable's shoulder bracket and turning parts** (the hub, the clamp ring, the spacer and the upper
   disc, which the shoulder link carries): `python -m cad.turntable`.

Without the camera's STLs, the arm's hard rows that need them fail and name the command. Without the
others, only the URDF and the sim are affected: they draw that part as its collision boxes.

**For the Jetson's case, copy your case download in.** Copy the case's cover, `Orin_nano_case_main (1).3MF`, to
`cad/vendor/orin_case/Orin_nano_case_main.3MF`. The build checks the file's size and sha256 (the manifest gives both)
and writes the cover with its magnet pockets beside the print STEPs, `cad/out/step/jetson_case_cover_x1.3mf`: that is
the file you print (see [Printing](#printing)). `python -m cad.jetson_case` writes it alone, without the rest of the
build. Git carries neither, since the case names no licence. Without the file, the build puts a
stand-in on the deck, the cover's 114 × 103 mm box with a post at each ear (its "Jetson case cover" row says which it
used). The cover still weighs its measured `CASE_COVER_MASS_G`, and the build doesn't rewrite the committed mass file
from the stand-in (see [The mass file](#the-mass-file)).

```powershell
pip install -r requirements.txt -r requirements-cad.txt
python -m cad.build
```

Python 3.13, build123d 0.13.0 and MuJoCo. The build takes about 18 minutes, most of it the checks. It:

1. builds every part and says, for each bought part, whether it used the vendor STEP or a datasheet box, and what
   it has of the SO-101's files;
2. runs every check (`cad/checks.py`);
3. writes one STEP per printed part in its print pose, `cad/out/step/<part>_x<count>.step` (the arm's printed parts
   in `cad/out/step/arm/`), the two magnet coupons that test the Jetson case's magnet fit (`cad/out/step/test/`), the
   Jetson case's magnet cover as a 3MF, `cad/out/step/jetson_case_cover_x1.3mf` (only with your case download), and
   the whole robot at the walking stance with the arm stowed, `cad/out/step/hexapod_walk.step`;
4. writes the mass report, `cad/out/mass_report.md`, and refreshes `cad/out/mass_properties.json` if the CAD changed
   (see [The mass file](#the-mass-file));
5. lists the URDF and MuJoCo model, with the arm, that the checks wrote into `cad/urdf/` (see [MuJoCo](#mujoco));
6. renders the robot, its arm stowed, and each part as printed into `cad/out/renders/`, and writes the parts the
   MuJoCo sim draws, coloured as the renders, into `cad/out/sim_visuals/` (`cad/sim_visuals.py`: one mesh per sim
   link and colour, for looks only);
7. rewrites the [bill of materials](#bill-of-materials) below.

It ends with a PASS/FAIL table. **Hard** rows must pass; the others report a number. If a hard check fails, the
build names it (the row names the part), stops after the checks and exits with 1, writing nothing but the URDF and
MJCF the URDF row wrote into `cad/urdf/`. A part that can't be built, or a check that raises, is a failing hard row
too ("checks ran: ..." names the check and the error). Print only from a build that ends `build PASS`. Five
reported rows read FAIL today and don't stop anything:
- the battery's travel against the first 60 mm target;
- the ground clearance in the low stance;
- the tibia joint's nuts at the servos' stall, 7 % over ASA's allowable, which the user accepted with the legs in ASA
  (2026-12-28; [Strength and stiffness](#strength-and-stiffness));
- a can or a bottle carried standing (the lying ones and the box pass);
- the body's structure mass against its 15 % cut, which the user traded for twist (see
  [Strength and stiffness](#strength-and-stiffness)).

The arm's pan servo plugs against its shoulder read FAIL until the pan turntable unit (2026-12-12): the stock shoulder
bracket's U wrapped round the plugs. Now the unit's carrier hangs the servo down through the plate, its plugs under
the plate, where the shoulder touches neither. The gripper's mass against the parts it replaced read FAIL before the
claw gripper (2026-12-06) and passes now. The grams the gripper would need to lose for the stowed camera's aim read
FAIL while the aim was 15°, which no pose reaches; at the user's 30° (2026-12-07) it passes, 0 g. The collar's slip,
which passed only just, retired with the old base.

`python -m cad.build --checks-only` runs the checks and stops: it writes only what the checks write, the URDF and MJCF
in `cad/urdf/`. `python -m cad.checks` prints the same table on its own (and writes the same). Each module also has
its own command: `python -m cad.render cad.parts.femur` (one part, five views), `python -m cad.leg`,
`python -m cad.body`, `python -m cad.assembly`, `python -m cad.urdf` and `python -m cad.sim_visuals`. The CAD tests
are `python -m pytest tests/cad`; they skip when build123d isn't installed. The re-measure tests that take minutes (the
camera's pose, the gripper's range, the wrist roll's range, the stow search) carry a `slow` marker: `python -m pytest
-m "not slow"` skips them, and a plain run still runs everything.

Everything in `cad/out/` and `cad/urdf/` is generated and kept out of git, except `cad/out/mass_properties.json`.

## Vendor files

Bought parts come from their vendor STEP files in `cad/vendor/`, which git doesn't carry. The list, with sources and
what each is waiting for, is in [`vendor/MANIFEST.md`](vendor/MANIFEST.md). Until a STEP is there, the build uses a
datasheet box of the same size and mass and says so: in its first lines, in the *Model* column of the bought parts
below, and in the mass report. After adding a STEP, set its alignment in `VENDOR` (`params.py`) as the manifest
says, run the build, and commit the mass file it rewrites. The SO-101's files are fetched by a command instead,
`python -m cad.vendor_fetch so101` (see [Build](#build)). They don't change the mass file. The arm's link masses are
measured constants in `params.py`: the stock links as printed, the shoulder, the gripper, the camera and the rest pad
(`STOCK_LINK_INERTIALS`, `SHOULDER_INERTIAL`, `TWIN_INERTIALS`, `CAMERA_INERTIAL`, `ARM_REST_INERTIAL`). The
shoulder's is built from its parts: the new bracket, the stock motor holder, the STS3250 and the pan turntable's
turning half (`python -m cad.turntable --inertial` measures it).

One of the arm's files comes from elsewhere, and git doesn't carry it (see [Build](#build) for the command that reads
it):
- **The wrist camera's STEP**, `cad/vendor/gemini_336.step`: the Orbbec Gemini 336, from Orbbec's "Download CAD Files
  (Gemini 330 Series)" page, downloaded with the user's yes. Its licence isn't stated, so it isn't shared.
  `cad.wrist_camera` reads it, not the `VENDOR` mechanism, and checks its size and sha256.

The manifest lists it, with its size and sha256.

It also lists the Jetson case's cover, `cad/vendor/orin_case/Orin_nano_case_main.3MF`: your own download of the
"Orin_nano_case" design (see [Build](#build)). It names no designer or licence, so neither it nor the magnet cover
made from it is shared (`.gitignore`: `cad/vendor/orin_case/`, and `cad/out/`, which holds the cover).
`cad.jetson_case` reads it, not the `VENDOR` mechanism, and checks its size and sha256. The numbers measured from it
are `params.py`'s `CASE_*`, so a clone without it still builds.

A missing STEP changes more than the masses and the model when printed parts are trimmed to it
(`STEP_SHAPED_PRINTS` in `cad/vendor_parts.py`). Today that is the STS3215's: see [Build](#build). A STEP that
loads as several solids is fused into one (or its largest is taken), and one with no solid of positive volume is
ignored for the box; the build warns, naming the file.

## Printing

- **Files.** Slice the STEP files in `cad/out/step/` as they lie, and the arm's in `cad/out/step/arm/`: each part is
  already in its print pose, its flat face on the bed. There are no STL files to print from. The one 3MF there,
  `jetson_case_cover_x1.3mf`, is the Jetson case's cover, in its print pose too.
- **Materials.** The body prints in **Polymaker ASA**: the two plates and their walls, the fuse panel, the servo pads,
  the battery rail, latch and caps, the deck, its four post tubes and the adapter frame (`BODY_MATERIAL`,
  `BODY_PART_NAMES`). So do the Jetson case's cover and the camera bracket (`wrist_cam_bracket`, as you printed it,
  2026-12-07) and, since 2026-12-28, the arm: the pan turntable unit, the new shoulder bracket and the gripper's palm
  (`ARM_MATERIAL`), and the legs: the coxa bracket, the femur, the belly plate, the tibia and its shank
  (`LEG_MATERIAL`; PETG before). Only **four small parts of the arm** are PETG:
  - `gripper_jaw_a` and `gripper_jaw_b`: one gear tooth can take the servo's full stall. Its bending stress is 28.6
    MPa, but it peaks near 55 in a spot at the root smaller than a printed line. That is over either plastic's strength
    along its layers (PETG's 47, ASA's 43), so the jaws keep the stronger one;
  - `arm_pan_disc` × 2: ASA is stiffer along its layers, and discs of it would push the pan servo about 21 N sideways
    (20 allowed) and 15.5 N along its axis (12.5).

  The six foot caps, the arm's rest pad and the gripper's two claws are TPU. ASA's figures (`params.py`, from
  Polymaker's technical data sheet and its "Technical Data at a Glance" page, read 2026-12-04): density 1.13 g/cm³
  (`ASA_DENSITY`), Young's modulus 1965 MPa (`ASA_E`, the Z direction's: the walls print upright, and the shell model
  has one E for every direction; X-Y reads 2379), tensile strength 30 MPa (`ASA_STRENGTH_MPA`, Z 32 ± 1.8 at its low
  end; X-Y 43.8), Poisson's ratio 0.35 (`ASA_NU`, a typical value: Polymaker lists none). The arm's and the legs' ASA
  parts are held to half of that 30 across their layers (`ARM_LAYER_MPA`, `LEG_LAYER_MPA`, 15).
- **Settings.** Each part has a print class with its walls and infill (`PRINT_SETTINGS`), listed in the table below:
  the legs 5 walls and 40 % infill, the frame parts 4 walls and 20 % (3 until 2026-12-05), the feet 3 walls and 100 %
  (solid since R72; 15 % before), each with 5 top and 3 bottom layers of 0.2 mm (`PRINT_TOP_LAYERS`,
  `PRINT_BOTTOM_LAYERS`). The pan turntable unit's parts, the shoulder bracket, the gripper's palm and jaws and the
  camera bracket print at the legs' class, the rest pad at its own, 3 walls and 15 % (`PRINT_SETTINGS["pad"]`), and
  the gripper's claws at theirs, 4 walls and 25 % (`PRINT_SETTINGS["claw"]`). The SO-101's stock links print at 3
  walls and 20 % (`PRINT_SETTINGS["arm_link"]`, the user's, 2026-12-28). The mass model assumes 0.42 mm lines. These
  settings set the masses the sim uses, so print with them.
- **Print the legs with their 5 walls.** The strength checks count only the walls' skin (5 × 0.42 mm), and every
  figure here, the masses included, is for 5 walls. With bar A (R64) the strength rows also pass at 4 walls, with
  less margin (the femur's LC2 peak 11.5 MPa of 14.3, the tibia's LC3 5.1 of 10; at 3 walls 12.2 and 6.2), but the
  stiffness and the sim's masses would change. Before the bar, at 4 walls the femur's neck read 32.6 MPa at LC3,
  over the 31.3 PETG allows (measured at ff186a8).
- **The pan turntable unit:** `arm_pan_housing`, `arm_pan_carrier`, `arm_pan_hub`, `arm_pan_clamp` and the
  coupling's `arm_pan_horn_adapter`, `arm_pan_disc` (× 2: one part for both discs), `arm_pan_spacer` and
  `arm_pan_nut_keeper`, with the new shoulder bracket, `arm_shoulder_bracket`: ASA at the legs' class, but the two
  discs, which are PETG.
  Each STEP lies in its print pose: the housing on its flange, the carrier on its rear face, the hub upside down on its
  top face, the clamp ring on its foot, the discs flat face down, the spacer and the keeper on their top faces, the
  horn adapter on its plate, and the bracket upright on its flange. The rest of the SO-101 is printed and bought as
  its own guide says (the arm's servos are bought as 12 V parts: 5 × STS3215-C018 and 1 × STS3250 on the shoulder
  lift), but not its stock base (`Base_SO101`, `Base_motor_holder_SO101`), not its shoulder bracket
  (`Rotation_Pitch_SO101`: `arm_shoulder_bracket` is cut from it), and not its gripper body or moving jaw
  (`Wrist_Roll_Follower_SO101`, `Moving_Jaw_SO101`): our gripper replaces them. The shoulder's stock motor holder
  (`Motor_holder_SO101_Base`) is the guide's shape too.
  - **The stock SO-101 parts in ASA** (`Motor_holder_SO101_Base`, `Upper_arm_SO101`, `Under_arm_SO101`,
    `Motor_holder_SO101_Wrist`, `Wrist_Roll_Pitch_SO101`):
    - **Print the last four at 3 walls and 20 % infill** (`cad.stock_links`). They come to 134 g: the upper arm 53.8,
      the lower arm 41.9, the wrist holder 12.9 and the wrist 25.5. The sim carries those masses. At 5 walls and 25 %
      they would weigh 175 g, and the extra would come off what the arm can lift.
    - `Motor_holder_SO101_Base`, which holds the shoulder lift's STS3250, stays at 5 walls and 40 %, about 15 g.
    - The SO-101's guide names PLA+ only, at 15 % infill, and no check here covers these parts' strength. Print its
      `Gauge_0.STL` in ASA and try it on an STS3215 first.
  - **The housing's fit test, before the housing:** `turntable_housing_fit_test` in `cad/out/step/test/`, a 58.2 mm
    ring 10 mm tall, about 7 g, cut from the housing itself (`cad.housing_coupon`). Print it as it lies, in ASA at the
    housing's settings (5 walls, 40 %), with the same filament preset. Then press a 6808 in from the top by its outer
    ring:
    - **Right:** it goes in square with firm thumb pressure or a light squeeze in a vice, sits flat on the ledge,
      doesn't fall out when you turn the ring over, and still spins freely.
    - **Too tight** (it won't start, or it turns rough once in) or **too loose** (it drops in, or rocks): measure the
      ring's bore, drawn at 52.2 mm, and its outside, drawn at 58.2. Both small by the same share is shrinkage: set
      the filament's shrinkage in the slicer and print the ring again. Otherwise change the fit (`FIT_PRESS`, which
      every bearing seat here shares).
    - To get the bearing back out, push on its outer ring through the three slots in the floor, a little at each in
      turn.
    - The housing's lower seat has the same bore, but it opens on the bed: its first layers may need a knife run round
      them.
  - **The fits to try first.** The hub's two seats are a light press in the bearings' 40 mm bore, printed at that
    size (`TT_HUB_SEAT_D`: a printed outside comes out at or a little over nominal, but ASA shrinks more than PETG, so
    this one may come out loose); the housing's are the bearing seats' `FIT_PRESS`. The carrier holds the servo by
    crush ribs (`FIT_CRUSH`, 0.2 mm a side) and the clamp ring squeezes the upper race through crush ribs too. Print
    the hub and the carrier first and try them on a 6808 and on the servo: the right fit depends on your printer.
- **The gripper:** `gripper_palm`, ASA, and `gripper_jaw_a` and `gripper_jaw_b`, PETG, one each, at 5 walls and 40 %.
  - **The claws,** `gripper_claw`: one part, printed twice (one per jaw), in 95A TPU at 4 walls and 25 % infill. Each
    lies on its side as its STEP has it, its outline flat on the bed, so its walls and ribs print as perimeters, with
    no supports. Softer TPU grips better, but it is harder to feed.
  - **Print one claw first and squeeze-test it on a 150 g item before printing the pair; the claw's bend isn't
    modelled.**
- **The camera bracket,** `wrist_cam_bracket`, ASA at 5 walls and 40 % (PETG until 2026-12-07). It prints on its
  plate's top face, so the plate's two screw holes stand upright and print round. Their head recesses open on the
  bed: each recess's floor is a short bridge 2 mm up.
- **The rest pad,** `arm_rest_pad`, TPU at 3 walls and 15 %. One print holds both of its pads.
- **The foot caps,** `foot_cap`, TPU printed solid (R72): the tip wears first, and it should wear through rubber, not
  into infill. Print one with the first leg, check its fit, and drag it over your floor before printing the rest. The
  cap and `tibia_shank` changed together: a shank printed with the old pointed spigot takes the new cap once 3 mm is
  filed off the point.
- **Supports.** Every part but the gripper's palm and jaws, the camera bracket and the shoulder bracket is posed to
  print without supports. Holes lying along the bed, 6 mm and up, have a teardrop roof. What is left is bridges and
  short overhangs; the longest bridge is the coxa bracket's, about 26 mm across its servo pocket. One flat overhang is
  left on purpose: the hub's race face, a 1.5 mm ring round its tube that faces down as it prints (turntable R11).
  Printed upright, the hub would bridge 33.8 mm under its web, and a support under the ring would fill the lower
  bearing's seat; any droop there shows as the hub's axial play. These five need supports:
  - `gripper_palm` prints standing on its cut face and needs supports throughout, as the stock gripper body does,
    under the camera bosses' head too;
  - `gripper_jaw_a`: under its near ear, which spans the claw's slot, under its far ear, 3 mm off the bed, and under
    its horn hub;
  - `gripper_jaw_b`: under its near ear, which spans the claw's slot, and under its far ear, 3 mm off the bed;
  - `wrist_cam_bracket`: under the foot's wings on either side of the web;
  - `arm_shoulder_bracket`: where the stock part needs them, under its top plate over the nuts' slot and under the
    STS3250's cradle. Its flange, on the bed, needs none.
- **Print one tibia shank first.** Its lattice's diagonals on the idler face (up in the print) are flat bridges of
  up to 16.9 mm, at the 17 mm the new parts allow (`PRINT_BRIDGE_MAX`). Check that they print clean before you
  print the other five.
- **Print one coxa bracket first,** fit its servos and femur, and lever the femur hard by hand up, down and
  sideways; look for whitening or a crack at the inside corner under the top arm before printing the other five.
  That corner is the bracket's weakest spot, filleted (R65) but still short of the margins the legs' other parts
  have, and no build row checks the bracket's strength.
- **The two plates are 249 × 246.5 mm, on a 250 mm usable bed** (256 mm less a 3 mm margin). ASA warps more than
  PETG on a sheet that size: print both plates in an enclosed printer, and use a brim of 3 mm at most (a wider one,
  such as a 5 mm automatic brim, runs past the 256 mm bed) and a draft shield.
- **The top plate carries the body's walls** and prints on its top face, walls up, no supports: about 237.6 × 246.5 ×
  42 mm. The walls stiffen its sheet against curl, but the enclosed printer matters most here: ASA warps
  more than PETG, and this plate stands about 42 mm tall, walls up. The brim advice still applies. It takes about
  195 g of ASA (the BOM's body_top row, 3 g of it the coxa servos' cradles) against the old flat top plate's 129.7 g
  of PETG, and 42 mm of layers instead of 8: expect roughly twice that plate's print time, or more (your slicer gives
  the real figure). The bottom plate prints on its top face, as before.
  - **Print it again for the pan turntable** (2026-12-12): its arm pad now has the unit's window, six nut pockets
    under the unit's flange bolts, and no 20 mm cable hole. A top plate printed before then doesn't take the unit.
- **The fuse panel** (`fuse_panel`) prints on its underside, plug up. Its counterbores' steps and the strap's channel
  are short bridges.
- **The deck** (`deck`) prints right side up, on its flat underside: the Jetson's 1 mm recess, the four magnet
  pockets, the posts' counterbores and the PDB's countersinks all open upward. Its posts are separate tubes now, so
  nothing hangs under it.
- **The post tubes** (`deck_post`, four, 12 mm across and 29 mm long) stand on their ends.
- **Print the magnet coupons first,** `magnet_deck_coupon` and `magnet_cover_coupon` in `cad/out/step/test/`, in ASA,
  pockets up. Glue a 6 × 2 mm magnet into the deck coupon's pocket: it should stand 1 mm proud. Turn the cover coupon
  over onto it: it should sit flat, the proud magnet in its pocket with a little play. Then glue a second magnet into
  the cover coupon as step 9.3 of [Body](#body) does the cover's: stand it on the deck coupon's proud magnet first, so
  it flips to attract, and glue it that way up, a piece of thin film between them. With it in, the coupon should
  still sit flat. If either fit is wrong, change the pocket (`CASE_DECK_POCKET`, `CASE_COVER_POCKET`) before you print
  the deck or the cover, then re-run the build and the case's tests (see
  [Changing params.py](#changing-paramspy)).
- **The Jetson case's cover** prints rim up, as it lies in the 3MF the build writes beside the STEPs,
  `cad/out/step/jetson_case_cover_x1.3mf` (see [Build](#build)), in ASA at the frame's settings. It is a 3MF, not a
  STEP, because the case is a mesh; your slicer opens both. Its
  own overhangs are as the case's designer drew them; the magnet ears add none (a 45° cone over each). The case's
  base isn't printed: the deck takes its place.
- **Fits.** Bearing seats and the foot cap are a 0.2 mm press fit; sliding fits 0.3 mm; M3 holes 3.4 mm, but 3.2 for
  the servos' horn screws and 2.2 for their case screws, so a joint has less room to shift if a screw relaxes. The
  turntable hub's seats, an outside fit, are the 6808s' bore, 40 mm, as drawn. If your printer runs tight or loose,
  print one tibia first and try a 623 in its seat, and the hub on a 6808 before the rest of the turntable unit.
- **Measure before printing:** a horn screw and a case screw from each servo model, STS3215 and STS3250. The holes assume
  M3 and M2. If a screw is thicker, change `HORN_SCREW_CLEAR` or `SERVO_SCREW_CLEAR` to its size plus 0.2 mm; if a hole only
  prints tight, open it with a 3.2 or 2.2 mm drill. Then a Feetech bus plug and lead (their sizes are estimates; the
  cable slots allow 0.35 mm), and your STS3250 if you have its drawing (it is a placeholder, see
  [Estimates](#estimates-and-open-items)).
  Measure its rear boss as how far it stands proud of the housing's back face (`idler_boss_h`): the "STS3250 rear
  boss clears the holder arm" row checks it against the 3 mm gap behind the housing (`PITCH_BACK_GAP`).

## Bill of materials

<!-- BOM:START -->
<!-- Written by `python -m cad.build` from the CAD: edits between the BOM markers are overwritten. -->

### Printed parts

Each STEP in `cad/out/step/` holds one part in its print pose: slice it as it lies. The arm's are in `cad/out/step/arm/`.

| Part | Count | Material | Print settings | Size as printed (mm) | Mass each (g) | STEP |
|---|---|---|---|---|---|---|
| femur | 6 | ASA | 5 walls, 40% infill | 154.0 x 63.2 x 34.0 | 83.7 | `femur_x6.step` |
| coxa_bracket | 6 | ASA | 5 walls, 40% infill | 106.0 x 63.2 x 50.0 | 65.7 | `coxa_bracket_x6.step` |
| tibia | 6 | ASA | 5 walls, 40% infill | 102.6 x 65.2 x 24.0 | 33.9 | `tibia_x6.step` |
| tibia_shank | 6 | ASA | 5 walls, 40% infill | 34.3 x 122.6 x 26.1 | 25.9 | `tibia_shank_x6.step` |
| foot_cap | 6 | TPU | 3 walls, 100% infill | 24.0 x 24.0 x 28.0 | 7.1 | `foot_cap_x6.step` |
| belly_plate | 6 | ASA | 5 walls, 40% infill | 31.5 x 45.9 x 3.7 | 3.4 | `belly_plate_x6.step` |
| body_bottom | 1 | ASA | 4 walls, 20% infill | 249.0 x 246.5 x 8.0 | 156.9 | `body_bottom_x1.step` |
| body_top | 1 | ASA | 4 walls, 20% infill | 237.6 x 246.5 x 42.0 | 194.6 | `body_top_x1.step` |
| body_servo_pad | 6 | ASA | 4 walls, 20% infill | 10.5 x 31.0 x 5.1 | 1.6 | `body_servo_pad_x6.step` |
| battery_rail | 1 | ASA | 4 walls, 20% infill | 75.0 x 100.0 x 19.0 | 20.2 | `battery_rail_x1.step` |
| battery_latch | 1 | ASA | 4 walls, 20% infill | 24.9 x 9.4 x 6.0 | 1.3 | `battery_latch_x1.step` |
| battery_cap | 2 | ASA | 4 walls, 20% infill | 7.6 x 109.6 x 55.6 | 15.6 | `battery_cap_x2.step` |
| deck | 1 | ASA | 4 walls, 20% infill | 122.3 x 180.0 x 3.0 | 33.9 | `deck_x1.step` |
| deck_post | 4 | ASA | 4 walls, 20% infill | 12.0 x 12.0 x 29.0 | 3.0 | `deck_post_x4.step` |
| adapter_frame | 1 | ASA | 4 walls, 20% infill | 54.8 x 34.8 x 14.1 | 3.5 | `adapter_frame_x1.step` |
| fuse_panel | 1 | ASA | 4 walls, 20% infill | 49.0 x 39.6 x 13.0 | 10.4 | `fuse_panel_x1.step` |
| wrist_cam_bracket | 1 | ASA | 5 walls, 40% infill | 57.8 x 36.3 x 73.7 | 11.1 | `arm/wrist_cam_bracket_x1.step` |
| arm_pan_housing | 1 | ASA | 5 walls, 40% infill | 69.1 x 77.8 x 42.2 | 36.2 | `arm/arm_pan_housing_x1.step` |
| arm_pan_carrier | 1 | ASA | 5 walls, 40% infill | 14.1 x 53.5 x 51.7 | 10.3 | `arm/arm_pan_carrier_x1.step` |
| arm_pan_hub | 1 | ASA | 5 walls, 40% infill | 43.0 x 43.0 x 30.0 | 16.3 | `arm/arm_pan_hub_x1.step` |
| arm_pan_clamp | 1 | ASA | 5 walls, 40% infill | 46.0 x 46.0 x 3.2 | 0.7 | `arm/arm_pan_clamp_x1.step` |
| arm_pan_disc | 2 | PETG | 5 walls, 40% infill | 32.0 x 32.0 x 2.0 | 0.8 | `arm/arm_pan_disc_x2.step` |
| arm_pan_spacer | 1 | ASA | 5 walls, 40% infill | 32.0 x 32.0 x 12.6 | 7.2 | `arm/arm_pan_spacer_x1.step` |
| arm_pan_horn_adapter | 1 | ASA | 5 walls, 40% infill | 35.8 x 32.0 x 15.1 | 5.8 | `arm/arm_pan_horn_adapter_x1.step` |
| arm_pan_nut_keeper | 1 | ASA | 5 walls, 40% infill | 32.0 x 10.9 x 3.4 | 0.7 | `arm/arm_pan_nut_keeper_x1.step` |
| gripper_palm | 1 | ASA | 5 walls, 40% infill | 65.2 x 64.0 x 38.5 | 34.1 | `arm/gripper_palm_x1.step` |
| gripper_jaw_a | 1 | PETG | 5 walls, 40% infill | 36.4 x 52.8 x 48.0 | 18.3 | `arm/gripper_jaw_a_x1.step` |
| gripper_jaw_b | 1 | PETG | 5 walls, 40% infill | 35.6 x 52.6 x 39.5 | 14.7 | `arm/gripper_jaw_b_x1.step` |
| gripper_claw | 2 | TPU | 4 walls, 25% infill | 24.4 x 67.4 x 20.0 | 11.2 | `arm/gripper_claw_x2.step` |
| arm_rest_pad | 1 | TPU | 3 walls, 15% infill | 20.5 x 61.1 x 5.0 | 1.7 | `arm/arm_rest_pad_x1.step` |
| arm_shoulder_bracket | 1 | ASA | 5 walls, 40% infill | 70.7 x 46.3 x 47.0 | 38.7 | `arm/arm_shoulder_bracket_x1.step` |

`gripper_palm`, `gripper_jaw_a`, `gripper_jaw_b`, `arm_rest_pad` and `arm_shoulder_bracket` are cut from the SO-101's official STEPs (run python -m cad.vendor_fetch so101): the build makes them, and this BOM, only with those. `gripper_claw` is drawn from params (`cad.claw`), so it needs none. The gripper's masses are `TWIN_PART_MASSES_G`.

`arm_rest_pad` is one print of its 2 pads, one per cheek of `upper_arm` (its mass is the pair's): bond them to the cheeks with `ARM_REST_PAD_BOND`, flexible polyurethane adhesive (shoe-repair type).

`arm_pan_disc` x 2: one part for both of the pan coupling's flexure discs, the lower and the upper.

Jetson case cover (not a part of the table: its mesh is the case download's, never committed): print `cad/out/step/jetson_case_cover_x1.3mf`, which the build writes beside the STEPs from the case download in `cad/vendor/orin_case/`, in ASA, 67.6 g without its magnets. The case's base isn't printed.

### Claw gripper (our own TPU claws)

`gripper_claw` is printed twice, one claw per jaw, in TPU 95A lying on its side with no supports: slice `cad/out/step/arm/gripper_claw_x2.step` as it lies. Our `gripper_palm` is ASA, `gripper_jaw_a` and `gripper_jaw_b` PETG.

The twin-jaw gripper comes to 103.0 g (`twin_jaw.gripper_mass_g`: the palm, the two jaws, the 2 claws, 4 M3 x 35 and jaw B's pin; not its servo), against 120.9 g for the Fin-Ray gripper it replaces on the same slicer rule (`TWIN_FINRAY_SLICER_G`) and the 114.6 g of the Fin-Ray parts it replaces (`TWIN_MASS_TARGET_G`).

Filament for one robot, from the mass model: 1911 g of ASA, 67 g of TPU, 35 g of PETG; add some for brims and purging.

### Fasteners

M3 only: socket head cap screws (ISO 4762, 5.5 mm head) and hex nuts (ISO 4032, 2.4 mm), plain washers (ISO 7089), countersunk screws (ISO 10642) and heat-set inserts where listed, and for the gripper's pin a nyloc nut (4 mm). Lengths are the stocked ones (`M3_LENGTHS`) that span each joint.

| Item | Count | Goes in |
|---|---|---|
| M3 x 6 | 8 | belly_plate 6, wrist_cam_bracket 2 |
| M3 x 8 | 8 | deck 2, wrist_cam_bracket 2, arm_pan_spacer 2, arm_pan_horn_adapter 2 |
| M3 x 10 | 59 | femur 6, coxa_bracket 6, tibia_shank 6, body_bottom 34, battery_rail 4, arm_pan_hub 3 |
| M3 x 10 countersunk (ISO 10642) | 4 | deck 4 |
| M3 x 12 | 11 | battery_latch 1, fuse_panel 4, arm_pan_housing 6 |
| M3 x 16 | 14 | tibia 12, arm_pan_carrier 2 |
| M3 x 20 (jaw B's pin) | 1 | gripper_palm: the gripper's pin, through its two bosses and jaw B's hub into the nyloc |
| M3 x 25 | 6 | adapter_frame 4, arm_pan_spacer 2 |
| M3 x 35 | 4 | twin gripper: its claws, through the jaws' near ears into the far ears' tapped bores (no nuts) |
| M3 x 40 | 4 | deck 4 |
| M3 hex nut | 116 | femur 6, coxa_bracket 6, tibia_shank 18, body_bottom 12, body_top 36, battery_rail 5, deck 10, adapter_frame 8, arm_pan_housing 2, arm_pan_hub 2, arm_pan_spacer 4, arm_pan_nut_keeper 2, gripper_palm 2, arm_shoulder_bracket 3 |
| M3 washer (ISO 7089) | 14 | tibia 12, gripper_palm 2 |
| M3 heat-set insert, OD 5 x 4 mm | 6 | femur 6 |
| M3 nyloc nut (ISO 10511) | 1 | gripper_palm: the gripper's pin |
| 6 x 2 mm N52 disc magnet | 8 | deck 4 (glued, 1 mm proud), Jetson case cover 4 (glued at assembly) |

`gripper_palm`'s 2 washers are the gripper's pin's, one each side of jaw B's hub.

Arm mount: 6 of those nuts sit in the pockets under the top plate's arm pad (`body_top`), for `arm_pan_housing`'s 6 flange screws down through its flange into them.

Pan turntable unit (its steps: [The pan turntable unit](#the-pan-turntable-unit)): `arm_pan_carrier`'s 2 M3 x 16 up through its lugs into `arm_pan_housing`'s 2 nuts; `arm_pan_hub`'s 3 M3 x 10 up through its web into `arm_shoulder_bracket`'s 3 nuts. The coupling's: `arm_pan_spacer`'s 2 M3 x 8 (the A' screws) up into `arm_pan_hub`'s 2 A' nuts, and its 2 M3 x 25 (the B/B' bolts) down through the upper `arm_pan_disc`, the spacer and the lower disc, a B' nut and a B nut on each (4 of the hex nuts); `arm_pan_horn_adapter`'s 2 M3 x 8 (the A screws) up into the 2 A nuts held in `arm_pan_nut_keeper`. The pan servo's horn goes on `arm_pan_horn_adapter` with its own screws, its centre screw left out, and the servo hangs in `arm_pan_carrier` by its far pair of top case screws.

`wrist_cam_bracket`: 2 M3 x 6 into the camera's back holes, 2 M3 x 8 down into the nuts in `gripper_palm`'s bosses (2 of the hex nuts).

Not listed: the servos' own horn and case screws (they come with the servos), the bus leads, zip ties, wiring, a threadlocker for plastics (Loctite 425), two-part epoxy for the magnets, double-sided foam tape for the diode box, the kit's optional 1 mm foam pad.

### Bearings

| Item | Count | Goes in |
|---|---|---|
| 623 ball bearing (3 x 10 x 4) | 18 | femur 6, coxa_bracket 6, tibia 6 |

The pan turntable's 2 6808-2RS bearings (40 x 52 x 7 mm) are in the bought parts below (`6808`): pressed into `arm_pan_housing`, `arm_pan_hub` pressed up through them.

### Bought parts

Counted as the CAD places them, plus the arm's parts that it doesn't place: five servos (all but the pan servo in the pan turntable unit) and the wrist camera. *Model* is what this build used: a vendor STEP, or the datasheet box that stands in until it arrives (`cad/vendor/MANIFEST.md`).

| Part | Count | Mass each (g) | Model | Numbers from |
|---|---|---|---|---|
| sts3215 | 17 (12 in the legs; 5 in the arm: shoulder_pan in the pan turntable unit, elbow_flex, wrist_flex, wrist_roll, gripper) | 55 | STEP STS3215_03a.step | datasheet 45.2 x 24.7 x 35, 55 g; geometry from the SO-ARM100 STEP |
| 6808 | 2 (the arm's: the pan turntable's two bearings, in `arm_pan_housing`) | 25 | datasheet box: no STEP | AXK 6808-2RS listing 40 x 52 x 7; mass a typical 6808's; unverified |
| sts3250 | 7 (6 in the legs; 1 in the arm: shoulder_lift) | 74.5 | datasheet box: no STEP | placeholder from STS3215, unverified; retailer 45.22 x 24.72 x 35, 74.5 g |
| battery | 1 | 690 | datasheet box: no STEP | brief |
| jetson | 1 | 175 | datasheet box: no STEP | estimate: the case's inside at the rim, an envelope wanted as is (no STEP of the kit); the height to its ceiling, unmeasured |
| urt2 | 2 | 12.5 | datasheet box: no STEP | Evelta listing (Feetech FE-URT-2): 55.8 x 36.6 x 11.5 mm and 12.5 g; M3 holes 48.8 x 28.8 |
| pdb | 1 | 11 | datasheet box: no STEP | GetFPV and Flymod listings (Matek PDB-XPW): 36 x 58 x 10.5 mm and 11 g with its XT60PW socket; M3 holes 30.5 x 30.5 |
| jetson_diode | 1 | 8 | datasheet box: no STEP | estimate: the XL0401 ideal diode (15 x 12.8 x 3.4, an OnBuy listing) beside its 1000 uF 35 V capacitor lying down; the parts sheet's Weight tab gives 5 to 10 g |
| bno085 | 1 | 3 | datasheet box: no STEP | estimate |
| fuse | 1 | 10 | datasheet box: no STEP | estimate |
| xt60 | 2 | 4 | datasheet box: no STEP | estimate |
| gemini_336 | 1 (the arm's: the wrist camera, on `wrist_cam_bracket`) | 99 | Orbbec STEP (`cad.wrist_camera`) | Orbbec's store and Seeed's wiki: 90 x 25 x 30.7 mm, 99 g; geometry from Orbbec's STEP, read by cad.wrist_camera |
| USB 3 A-to-C cable | 1 | not in the mass model | an estimate; nothing is bought | the camera to a Jetson USB-A port: at least 1.6 m (its route along the arm with a slack loop at each joint, `wrist_camera.cable_length_mm`, is 1558 mm), its C end a right-angle plug (ruling P14) whose head is at most 5 mm thick, to fit the camera's +x notch (C1), its cable turned toward the camera's back. Or one right-angle USB-C adapter with such a head on a long enough cable (the adapter adds the cable's straight plug to the head's length) |
| so101 | 1 | 759 | official meshes, the twin-jaw gripper's with its claws, the wrist camera's and the rest pad's in the URDF; official STEPs in the checks, STEP and renders | TheRobotStudio SO-ARM100, `so101_new_calib.xml`: the SO-101 follower arm's printed links, its stock base and shoulder bracket (`Rotation_Pitch_SO101`) unused (the pan turntable unit and `arm_shoulder_bracket` replace them), the gripper links rebuilt as the twin-jaw gripper with our TPU claws, with the wrist camera and its bracket. 759 g is the links with their five servos (the stock links as printed in ASA at 3 walls and 20% infill, `STOCK_LINK_INERTIALS`, and the shoulder's, `SHOULDER_INERTIAL`, built from its parts: `arm_shoulder_bracket`, the stock motor holder, the STS3250 and the turntable's turning half, with the 6808s' inner rings and its screws and nuts), the gripper's printed parts, claws, screws and pin, the camera on its bracket with their screws and nuts, and the rest pad: the servo rows above count those servos for buying, and the printed rows `gripper_palm`, `gripper_jaw_a`, `gripper_jaw_b`, `gripper_claw`, `wrist_cam_bracket`, `arm_rest_pad`, `arm_shoulder_bracket`, `arm_pan_hub`, `arm_pan_clamp`, `arm_pan_spacer` and the upper `arm_pan_disc`, the claws, the `gemini_336` row and 23.4 g of the `6808` row (the inner rings) are inside this mass too; don't add their mass again. The pan servo isn't in it: its mass counts in the STS3215 row |
<!-- BOM:END -->

The XT60 count is the pack's plug and the body's socket. The *so101* row is the SO-101 follower arm's printed links,
built as its own guide says, less its stock base and shoulder bracket (the pan turntable unit and
`arm_shoulder_bracket` replace them) and less its gripper body and moving jaw (our gripper replaces them). Its servos
are counted in the rows above, bought as 12 V parts: the STS3215 count has the 12 in the legs and 5 in the arm (the
pan servo in the pan turntable unit, then the elbow, wrist flex, wrist roll and gripper), and the STS3250 count has
the 6 in the legs and the arm's shoulder lift. The row's 758 g is everything that turns on the pan:
- the links with five of those servos, all but the pan servo (the stock links as printed, `STOCK_LINK_INERTIALS`, and
  the shoulder's, `SHOULDER_INERTIAL`, which is built from its parts: the new bracket, the stock motor holder, the
  STS3250, and the turntable's turning half, which is the hub, the clamp ring, the spacer, the upper disc, the two
  bearings' inner rings and their screws and nuts);
- our gripper: its three printed parts, its two claws, their four M3 × 35 and jaw B's pin with its nut and washers;
- the camera on its bracket, with their four screws and the two boss nuts;
- the rest pad.

So when you add up the weights, don't add those five servos again, nor the rows for the gripper's parts, the camera
bracket, the pad, the claws, the camera, the shoulder bracket, the hub, the clamp ring, the spacer and one of the two
discs, nor the inner rings' 23.4 g of the two 6808s' 50 g; but do count the pan servo's 55 g and the unit's fixed
parts (the housing, the carrier, the horn adapter, the lower disc and the keeper). The arm's own screws and leads come
with its servos. The arm's URT-2, on the adapter frame over the legs' board, is in the *urt2* row with the legs' (see
[Electronics](#electronics)).

The *jetson* row is the dev kit alone, modelled as its case's inside at the rim: an envelope wanted as is, so no STEP
of the kit is used. Its case isn't bought: you print its cover from your own download (the note under the printed
parts; 67.6 g of ASA, 70.96 g with its eight magnets, which the mass model counts as a body solid), and the deck
takes the place of its base. The eight 6 × 2 mm N52 magnets are in the fasteners table, and the epoxy that holds
them is listed under it.

## Assembly

You need a 2.5 mm hex key for the M3 socket head screws (a short L key for the tibia's joint bolts), a 2 mm hex key
for the PDB's countersunk screws, zip ties, tape, double-sided foam tape, two-part epoxy, a threadlocker made for
plastics (Loctite 425), and a soldering iron with an M3 insert tip for the femurs' heat-set inserts. The arm's pan
coupling also needs a 5.5 mm spanner and a slim 5.5 mm nut driver (see
[The pan turntable unit](#the-pan-turntable-unit)).

**The threadlocker is Loctite 425,** a thin, low-strength super glue for screws in metal and plastic. Don't use Loctite
243 or another ordinary "medium" threadlocker: it can crack plastics such as ASA. Go by the name on the bottle, not the
colour: both are blue.

- **Try it first.** The 425 data sheet doesn't name ASA. Put a drop on a scrap print with a screw in it, and look for
  cracks a day later.
- **One screw at a time.** It grips within about two minutes, so put one small drop on a screw's thread, fit and tighten
  that screw, then go on to the next. Keep it off the plastic and the bearings.
- **Let it cure for a day** before the robot walks.
- **Keep acetone and glue removers away from the prints:** acetone dissolves ASA. If a screw needs cleaning, take it out
  and clean it away from the robot.

A **strap** or **tie** below is a zip tie up to 4 mm wide. The slots it passes are 4 × 2 mm (`FEMUR_TIE_SLOT`), and
the channels for it under the plates are 1.5 mm deep (`TIE_STRAP_RECESS`), sized for a tie about 1.1 mm thick. The
fuse's strap goes over the fuse, down through the slot on each side of it, and closes under its panel.

**Before you start:**

- **Give each servo its bus ID.** Every Feetech servo ships as ID 1, and the 18 on the bus need one each. Connect them
  one at a time to a URT-2 and set the ID with Feetech's software (FD) or your own tool, then label the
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
   - **Try each screw in its hole first,** the case screws here and the horn screws in step 6. The holes are snug (2.2
     and 3.2 mm), and a screw must turn freely in the print, so that its head pulls the parts together. If one threads
     into the plastic, open that hole with a 2.2 or 3.2 mm drill. The same goes for the pan servo's screws.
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
7. **Centre screw last.** Fit the horn's centre screw through the hole in the rider's hub with a drop of the
   threadlocker. **Snug it only**: torqued, it would pull the horn down against the bearing.

### One leg

1. **Coxa bracket.** Thread a zip tie through the bracket's tie pair at the knee lead's exit (it runs behind the
   arm, in the 3 mm gap the servo closes). Slide the STS3250 in from the open end and fit its four case screws; horn
   on, no centre screw; the femur axle's nut into the arm's slot from the open end.
   - The case screws carry the servo's reaction here (R65), so each head has 4 mm of bracket under it, 1 mm more
     than elsewhere. Check each screw still bites about 3 mm into the servo's case;
     if not, use M2 self-tappers 1 mm longer.
2. **The STS3250's leads.** Plug both on through the bracket's window. Lay them into the slot along the bracket's
   outer (-y) face: the knee lead runs toward the spine under the tie pair and leaves the slot just past it; close
   the tie over it. The coxa lead runs on through the spine's slot and is tied to the spine's inner face at its two
   tie pairs.
3. **Heat-set insert,** in the bare femur: the knee lead's groove runs just above it, so set it before the lead goes
   in. The belly plate's M3 insert (5 mm across, 4 mm long) goes up into its hole in the ceiling of the rebate in
   the arm's underside, with the soldering iron and its M3 tip, square to the face, until it is flush with the
   ceiling. Left proud, it stops the plate's ear seating.
4. **The knee lead on the femur**, with the knee servo still out: from the bracket, up the femur's -y face just
   past the hip box, along its top face (tied through the three tie pairs), over the edge into the last bay,
   through the far-end wall's slot, and into the arm's groove from inside the servo pocket, its plug end lying in
   the window (it goes on in step 5; nothing passes through the window). No plug passes a closed hole: every slot is
   open on one side for laying the lead in.
5. **Knee servo.** Slide the knee STS3215 into the femur from its open end, over the crush ribs under the top
   flange; four case screws; horn on, no centre screw; the knee axle's nut into the arm's slot from below. Plug the
   knee lead on through the window. The window is closed below by a bar (bar A); nothing passes through it: the lead
   lies into it from the groove and the plug goes on along its pins. Dry-fit it once on the first print.
6. **Tibia.** It is two prints: the yoke (`tibia`) and the lattice shank (`tibia_shank`). Bolt them together first:
   - slide an M3 nut into each of the two slots in the shank's top block;
   - set the shank's key into the pocket in the yoke's end;
   - fit the two M3 × 16 joint bolts, a washer under each head, down the yoke's channel into the nuts, with a drop
     of the threadlocker on each bolt's thread (not on the plastic): plastic creeps under a bolt's preload. The
     slots take a plain 2.4 mm nut; a nyloc nut is too tall for them.

   A short 2.5 mm L key reaches the bolts, its short arm out the open back. Tighten each snug, then stop: an M3
   driven hard crushes the plastic round its nut's slot, and the threadlocker, not the torque, keeps it from backing
   off. These nuts are the leg's most loaded spot in ASA: go easy, and look for crushed plastic when you re-check them.
7. **Foot.** Slide the cap bolt's nut into the slot in the shank's spigot, press the TPU cap onto the spigot until
   its rim meets the shoulder, and fit the cross-bolt through the cap into the nut.
8. **Knee.** The tibia, shank and cap on, slides on from below at knee 90°, then the joint order above. The femur
   carries the knee axle.
9. **Belly plate,** with the tibia on and the knee at 90° or more (step 8 leaves it at 90°). Folded tighter, the
   tibia is in the plate's way as it goes on. The plate closes the knee box under the servo and is the servo's floor.
   - Tilt the plate about 10°, its ear's edge down, and hook its lip (the other long edge) into the groove along
     the inside of the femur's knee plate.
   - Swing it up into its seat: the ear goes into the rebate in the arm's underside, and the crush ribs on the
     rebate's ends press on the ear's ends.
   - The lip's ends meet the groove's stops line to line. If a print runs long and the lip won't go in, shave its
     ends.
   - Fit the M3 × 6 up through the ear's counterbore into the insert. The key's long arm goes straight up to it.
   - Tighten it snug, then stop. Driven hard, it can turn the insert in its 2.1 mm wall of plastic or crush the ear.
10. **Hip.** The femur slides onto the bracket, level, then the joint order above. The knee lead between the
    bracket's tie and the femur's first tie is the hip's slack loop: leave it free.

**After the first hour of walking,** and whenever a joint feels loose, check the screws that hold each leg together.
First switch the robot off and set its body on a stand, so no leg carries weight. Then check, one screw at a time:

- at the yaw, the hip and the knee: the four horn screws, the horn's centre screw and the axle screw;
- the tibia's two joint bolts and the belly plate's screw.

Turn each one gently clockwise. If it doesn't move, it is fine. If one of the horn or axle screws or the belly plate's
does, snug it again. If a centre screw or a joint bolt does, its threadlocker has let go: take it out, scrape or brush its
thread clean away from the robot, refit it with a fresh drop, and let that cure for a day.

### Body

1. **Nuts first.** The six coxa axle nuts slide into the bottom plate's slots from its edge; any time before the
   brackets go on. The walls' nuts go into the top plate (step 5).
2. **Bottom plate, top face up.**
   - The IMU's two nuts into the pockets under the floor (tape them), then the BNO085 with two M3 × 10 from above.
   - **Battery rail:** its four fixing nuts into the bosses' slots and the latch's pivot nut into the rear block's
     side slot. Set the rail on the bay floor over its slots and fit four M3 × 10 up from below. Snug them with the
     rail fully forward.
   - **Latch:** the M3 × 12 through the paddle into the pivot nut, paddle up.
   - **Fuse** on its panel (`fuse_panel`), in the floor just ahead of the body's XT60 socket, so the unfused battery
     lead stays short.
     - The panel's four nuts go into the pockets on the floor's top face round the fuse's opening. Tape them.
     - Stand the fuse on the panel's plug and strap it down with a zip tie through the slot either side of it. The
       strap runs across the channel under the panel.
     - Offer the panel up from below into the opening and fit four M3 × 12 up through it into the nuts.
     - Its leads go to the socket and up to the PDB under the deck. Leave both 30 mm of slack, so the panel can drop
       out with the fuse on it (see [Changing the fuse](#changing-the-fuse)), and give the socket's lead slack for the
       rail's travel too.
3. **Each hip.** Set a servo pad where the coxa servo's far end goes. Stand the coxa STS3215 on it, its connector
   over the plate's window, and fit its two far-end bottom case screws from below, through the plate and the pad.
4. **Body bus leads.** Plug each from below through the window (the leg's +y plug) and lay it inward in its groove
   under the servo.
5. **Under the top plate.** Set it upside down on the bench, on its top face, walls up (as it printed).
   - The arm pad's six nuts into the pockets under the pad, round its window, taped in: they hold the pan turntable
     unit's flange (see [The pan turntable unit](#the-pan-turntable-unit)) and are hard to reach once the plate is
     on. Keep the tape off the window.
   - The four deck-post nuts into the side slots of the bosses under the plate, at the posts' holes.
   - A nut into each of the walls' 26 foot bosses, slid into its slot from the boss's open side, and taped over:
     the plate goes on walls down.
   - Each W4 (the battery bay's walls) has three more bosses under the plate, over its foot bolts. They are spares
     for a later deck bolted down onto the plate and take no nuts now.
6. **Top plate.** Turn it walls down and lower it square over the laid leads, onto the six servo tops and the
   bottom plate, its hub holes over the horn splines and the walls' feet onto the plate.
   - Keep it level as it goes down: the gaps are tight by design. The bay walls (W4) pass 0.25 mm beside the rear
     legs' servo pads, the tightest gap here, and arch 0.5 mm over them; the side boxes' outer walls (W5, W6) pass
     0.42 mm beside the corner legs' pads. ASA shrinks as it cools, so a rub at the rear pads is likely. If a wall
     rubs at a pad, lift the plate off and dress that wall with a file rather than force it.
   - Under the plate, each hip has a cradle: two cheeks that hang either side of the coxa servo's output end, a crush
     rib on each. They slide down over the housing's flat sides as the plate goes on, so press it down evenly.
   - Thread each body lead's free plug up through its opening as it goes: the middle legs' through their risers in
     the main box, the corner legs' through the openings in the side boxes. The fuse's lead to the PDB goes up
     through the battery leads' pass beside the fuse.
   - No bolts go in from above. Fit the walls' 26 foot bolts up from below, M3 × 10 through the bottom plate's
     counterbored holes into the nuts. Leave them a little loose until the legs are on (step 11).
   - Fit each servo's two far-end top case screws.
7. **Coxa horns** onto their splines through the top plate, servos centred, no centre screws.
8. **Deck, on the bench.** The legs' URT-2, the adapter frame's bolts, the boards that hang under the deck and the
   deck's magnets go on here: a fitted deck leaves only 29 mm under it. The arm's URT-2 and its frame wait: they cover
   the rear-right post's screw head, so they go on after the deck is screwed down (step 9).
   - **The legs' URT-2.** Set it on the deck beside the Jetson case's place, on the robot's right (-y), its ports
     forward by the notch, over its four holes. Fit two M3 × 8 up from under the deck through its front holes, nuts
     on top.
   - **The adapter frame's bolts.** Fit its four M3 × 25 up from under the deck: the front two through the legs'
     board's rear holes, the rear two through the deck alone. Run a nut down each onto the deck's top (the front two
     onto the legs' board) and tighten it firmly: it holds the bolt in the deck until the frame goes on. Every head
     sits under the deck, in the room it keeps over the pack.
   - **The PDB** hangs under the deck, behind the left front post's tube, turned with its XT60PW toward the middle
     (-y). Fit its four M3 × 10 countersunk screws (ISO 10642) down through the deck's countersinks, a nut on each
     under the deck as a spacer, then the board on the four screws and a nut under it on each. The heads sit flush
     with the deck's top, at the edge of the cover's rim. Check the hole pattern against your board first: where the
     holes sit on it is an estimate.
   - **The diode box** (the XL0401 and its 1000 µF capacitor, lying down) is taped under the deck with double-sided
     foam tape, on the solid pad just right of the centre line, ahead of the battery bay. It is taped, not screwed:
     it sits under the case's recess, which nothing may pass through.
   - **The deck's magnets.** Glue the four 6 × 2 mm magnets into the deck's pockets with epoxy, all the same way up:
     take each from the same end of one stack. Each stands 1 mm proud. Let them cure before the deck goes on.
9. **The deck onto the body, then the arm's board and the Jetson,** in this order:
   1. **Tubes and deck.** Stand the four post tubes on the top plate over the posts' holes. Plug the six body leads
      into the legs' URT-2 (see [Electronics](#electronics)) and the fuse's lead into the PDB's XT60PW from the
      middle (16 mm along the board is kept free for the plug, `PDB_PLUG_ROOM`). Lay the bundle into the notch in the
      deck's front edge and lower the deck straight down onto the tubes: the boards under it clear the tubes only on
      the way straight down, and the PDB passes 2 mm from the left front post's tube. Fit the four M3 × 40 from the
      top, through the counterbores, the tubes and the top plate, into the nuts under it, and drive them all now.
      Each head sits 1 mm down in its counterbore and stands 2 mm proud of the deck. The two on the left (+y) stand
      in the room kept for the Jetson's port plugs, 26 to 31 mm off the case's port face: a 2 mm bump under the
      plugs' cables (heads aren't modelled).
   2. **The arm's URT-2.** Set the adapter frame over the four bolt tips, its tubes down onto the lower nuts, then the
      arm's URT-2 on the frame's rails, and fit the four nuts on top. If a top nut turns its bolt, tighten that
      bolt's lower nut first; if that doesn't hold, swap the bolts and lower nuts for M3 hex standoffs.
   3. **The cover's magnets.** Lay a piece of thin film or tape over each deck magnet, so squeezed-out epoxy can't
      bond the cover to the deck, and stand a loose magnet on each: it flips to attract. Put a little epoxy on the
      floor of each of the cover's four pockets, not enough to run down onto the deck magnet. Lower the cover onto the
      deck, the proud magnets into its pockets and its rim flat on the deck, and let it cure. Each cover magnet is
      then glued in the right way round, over its deck magnet. Lift the cover off and peel the film away. Lower and
      lift it straight: its rear right (-x, -y) ear passes about 0.49 mm from the edge of the arm's URT-2 above it,
      about 1.4 mm from the adapter frame's inner rear tube and about 1.2 mm from that tube's lower nut.
   4. **The Jetson.** Lift the cover off, set the kit's flat bottom in the deck's 1 mm recess with its ports to the
      left (+y), plug its leads in and put the cover back on: the magnets pull it down and locate it. If the kit
      rattles in the case, put a 1 mm foam pad between its top and the cover's ceiling, clear of the fan.
10. **Legs onto the body** (the yaw joint). Plug the leg's coxa lead onto the coxa servo's free connector from
    below, through the window. Bring it out onto the plate beside the servo's -y side, run it along the servo and tie it
    through the pair past the servo's near end (the strap runs in the channel under the plate). The rest is the
    slack loop in front of the servo, up to the spine's two ties. The plates don't cover it (no fan since
    2026-12-04): leave enough slack to swing the leg ±42° without pulling, and keep the loop level with the plates,
    clear of the bracket's arms above and below. Then slide the bracket on at zero yaw, toward the body: its hub
    through the top plate's slot onto the horn, its bearing arm under the bottom plate. Fit the M3 × 10 axle from
    below, then the joint order above.
11. **Tighten the walls' foot bolts** from below once all six brackets turn freely: the bottom plate isn't keyed
    to the servos or the walls, so it settles where the six axles put it.
12. **The arm** (below).
13. **Battery** (below).

### The SO-101

Build the arm as TheRobotStudio's guide says, with the servos bought as 12 V parts (5 × STS3215-C018 and 1 ×
STS3250 on the shoulder lift), all but three pieces:
- its stock base (`Base_SO101` and `Base_motor_holder_SO101`): the pan turntable unit takes its place and hangs its
  pan servo, the arm's `shoulder_pan` STS3215, under the arm pad (see
  [The pan turntable unit](#the-pan-turntable-unit));
- its shoulder bracket (`Rotation_Pitch_SO101`): `arm_shoulder_bracket` takes its place, on the unit's hub. It is the
  stock bracket cut below its top plate with a flange under it, so the stock motor holder and the shoulder-lift
  STS3250 go on it with their own screws, as the guide says;
- its gripper body and moving jaw: our palm and two jaws take their place (steps 6 to 11 below), on the stock
  gripper servo.

**Before you start:** give the arm's six servos IDs 1–6 in joint order: `shoulder_pan` 1, `shoulder_lift` 2,
`elbow_flex` 3, `wrist_flex` 4, `wrist_roll` 5, `gripper` 6, the order of the sim's arm actuators (18–23). They are on
a bus of their own (see [Electronics](#electronics)), so their IDs 1–6 don't clash with the legs' 1–18 (which also start at 1).

1. **The pan turntable unit,** built and checked on the bench as [The pan turntable unit](#the-pan-turntable-unit)
   says: the bearings and the hub in the housing, the new shoulder bracket on the hub, the coupling, and the pan servo
   in its carrier with both its leads plugged in.
2. **Unit into the pad.** Lower the unit through the arm pad's window, servo first and straight down, its leads up
   the carrier's slot, and set its flange on the pad. Fit six M3 × 12 down through the flange's counterbores into the
   pad's nuts under the top plate. Run the bus lead from the flange's rear edge back to the arm's URT-2 on the deck.
3. **The shoulder.** Fit the stock motor holder (`Motor_holder_SO101_Base`) and the shoulder-lift STS3250 on
   `arm_shoulder_bracket` with their own screws, then the rest of the arm, as the stock guide says. Take the pan
   servo's second lead, the one out of the carrier's slot above the flange, up to `shoulder_lift`, with a slack loop
   for the pan's ±104°, as the stock arm runs its pan-to-shoulder lead.
4. **Pan zero** faces forward (+x). The bracket went on pointing straight forward with the pan servo centred (the
   unit's step 8); LeRobot's calibration sets the exact zero, so the spline's nearest tooth will do.
5. **Before powering, turn the pan by hand** through its whole range, ±104° (`ARM_PAN_RANGE_DEG`), with the leads
   plugged in, and set ±104° as the servo's limit too. The shoulder now clears the unit, its plugs and its leads over
   the official ±110°, but the lead's slack loop is sized for ±104° and isn't modelled: watch that it neither pulls
   nor catches.

**The gripper.** It sits where the stock gripper body and moving jaw go, on the same wrist-roll horn and the same
gripper servo. See [The arm](#the-arm) for how it works.

6. **Palm and servo.** Fit the gripper STS3215 into `gripper_palm`'s servo pocket, and the palm onto the wrist-roll
   servo's horn, as the stock guide does with its gripper body: the palm keeps that body's servo pocket and horn
   seat. The palm turns 0.272 mm from the wrist's bracket as the wrist rolls, the stock body's own gap. If your palm
   prints oversize it can rub there, so roll the wrist by hand before powering it.
7. **Jaw A** goes on the gripper servo's horn with the horn's screws, as the stock moving jaw does: it keeps that
   jaw's horn seat.
8. **The claws.** Seat each claw's root in its jaw's slot, between the slot's two ears, its ridged gripping face
   toward the other jaw, tip down. The two claws are the same part: jaw B's is jaw A's turned over. Each claw takes
   two M3 × 35, from the near ear (the one away from the gear band) through the claw's root into the tapped bore in
   the far ear (no nuts): 2 screws a claw, 4 in all. Each threads 9 mm into the far ear and stops 1.5 mm short of its
   outer face.
9. **Jaw B on its pin.** Slide the M3 nyloc nut into the slot in the palm's inner pin boss. Set jaw B's hub between
   the palm's two pin bosses, with an M3 washer on each side of it. Mesh its gear teeth with jaw A's so the two jaws
   stand at the same angle, as mirror images: closed, their claws meet tip to tip in the middle. One tooth off shows
   as about 18° between them. Push the pin, an M3 × 20, through the outer boss from the palm's gear side, through the
   washers and the hub, into the nyloc, and tighten it until its head seats. The bosses stand 0.2 mm wider than the
   hub and its washers, so the nut doesn't clamp the hub: jaw B must turn freely. It is the bill's only M3 × 20.
10. **Calibrate the gripper.** Set its closed end with the jaws pressed together until the claws' tips meet (the
    CAD's closed end is −4.5°, the tips 0.12 mm apart). Then set the open end: the CAD's is 96°, the last whole
    degree before jaw B's claw carrier meets the palm's top plate (it touches by 97°).
11. **Set the wrist roll's limits** to −92° and 97° in the servo (`TWIN_WRIST_ROLL_DEG`). A degree past either end, a
    closed or nearly closed jaw comes within 1 mm of the wrist's bracket, and further on its gear sector hits it. The camera's
    clearance to the wrist was also checked only between them. The stow's and the picks' −87.2° are inside.

**The wrist camera** (an Orbbec Gemini 336) rides on the palm's +y face, the side away from the gears.

12. **Nuts.** Slide an M3 nut into each of the two camera bosses on the palm's +y face. Their slots open sideways,
    away from each other. The one on jaw A's side opens toward jaw A, with at least 7 mm of room at any gripper
    angle.
13. **Camera onto its bracket.** Screw the camera's back to the bracket's plate with two M3 × 6 into its two back
    holes, their heads down in the plate's recesses. Those holes take only 3 mm of thread: never use a longer screw. Turn the camera so its USB-C end is on jaw
    B's side.
14. **Bracket onto the palm:** two M3 × 8 through its foot into the bosses' nuts.
15. **The cable.** Plug a right-angle USB-C (USB 3) plug into the camera and turn its cable toward the camera's back,
    up toward the wrist. Its head must be at most 5 mm thick to fit the notch round the camera's port. A straight
    plug sticks out too far: stowed, the camera would reach past the 60 mm either side of the robot's centre line
    that the folded arm keeps to. Run the cable up the arm, tied along each link with zip ties through existing holes or
    small printed clips. Leave a slack loop of about 30 mm radius at each joint: the wrist roll, the wrist flex,
    the elbow, the shoulder lift and the pan (the pan's loop outside the turntable's housing). Then take it down to
    the plate at the unit's rear edge and over the deck to one of the Jetson's USB-A ports, the way the pan servo's
    lead runs. That route measures 1558 mm, so the cable must be at least 1.6 m long.

**The rest pad.**

16. **Bond the two pads** to the upper arm's two cheeks with a flexible polyurethane adhesive, the shoe-repair type
    (`ARM_REST_PAD_BOND`). Each pad's back is cut to its own cheek, so it fits in one place: where the forearm's
    wrist-servo holder lands as the elbow folds. No official part is cut or drilled. Let the bond cure before the
    arm folds onto it.
17. **Before the robot walks,** set the stowed arm's torque limits as [The arm](#the-arm) says, under "On the robot".

### The pan turntable unit

The unit holds the arm on two 6808-2RS bearings in `arm_pan_housing`, and the pan servo only turns it: the bearings
take the arm's weight and its tipping. The pan servo hangs in `arm_pan_carrier` under the housing, and its horn
drives `arm_pan_hub` through a coupling of two thin flexure discs (`arm_pan_disc`) and a spacer, nested in the hub's
bore. Build it on the bench, then drop it into the arm pad (step 2 of [The SO-101](#the-so-101)). The screws and nuts
by part are in the BOM's "Pan turntable unit" line. Tools: a 2.5 mm hex key, a 5.5 mm spanner and a slim 5.5 mm nut
driver, 8.3 mm across or less (`TT_NUT_DRIVER_D`). That size clears the hub's bore with no margin, so a thinner one is
better. The calls marked "turntable R…" here and below are the turntable's rulings, each listed with its reason in
[§20 of the SO-101 arm decisions](../docs/superpowers/specs/2026-12-02-so101-arm-decisions.md#20-the-pan-turntable-2026-12-12).

Everything inside the hub's bore is reached from below, through the housing, before the carrier and the servo go in.

1. **Bearings into the housing.** Press the lower 6808 up into its seat from below, through the flange, onto its
   ledge, and the upper one down into its seat from the top, onto its ledge. Press on the outer rings only. The lower
   one starts square in the 1 mm lead-in at the flange's underside (deburr that edge if the first layer flared) and
   goes 18.2 mm up the Ø52.2 bore to its seat, so push it with something that reaches about 19 mm up the bore and
   bears on the outer ring alone: a thin-walled tube under 52 mm outside and over 48 mm inside (the ledge's own
   bore, `TT_LEDGE_D`), for example.
2. **Hub up through both bearings** (turntable R8). Press `arm_pan_hub` up from below, top first, through the lower
   bearing's inner race and on into the upper one's, until its shoulder stops under the lower inner race. Back the
   upper inner race from above while you press: the upper outer race has no ledge over it, so pressing the hub through
   would push that bearing out of its seat. Until the bracket is on, the hub's press fits are all that hold the pair.
3. **Clamp ring.** Slide `arm_pan_clamp` over the hub's top, foot down, onto the upper inner race.
4. **The A' nuts before the bracket.** Put an M3 nut into each of the two slots under the hub's web, through the
   empty bore from below: offer each up beside its boss, to under the web, and slide it along its channel into the
   slot, where it rests on the slot's floor. Do it now: once the hub's bolts are in, their heads stand in the way.
5. **The shoulder bracket.** Set `arm_shoulder_bracket`'s flange on the hub's top, its holes over the hub's. Fit
   three M3 × 10 up through the hub's web from below into its three nuts: each nut goes in sideways along the slot
   under the bracket's top plate and drops into its pocket in the flange. Hold each nut there with a thin blade until
   its screw bites. Tightening them seats the flange on the hub and flattens the clamp ring's crush ribs, which clamp
   the upper inner race.
6. **The coupling** (turntable R18's order; `cad/pan_coupling.py` says it in full):
   1. On the bench: two M3 × 8 (the A' screws) head down into `arm_pan_spacer`'s grooves. The upper `arm_pan_disc`
      goes on top, its raised B' bosses on the spacer and its A' holes over the A' screws. Put the two M3 × 25 (the
      B/B' bolts) down through both and a B' nut on each under the spacer's pads. Tighten them with the key in the
      bolt and the spanner on the nut.
   2. Offer it up into the hub's bore, the A' screws under the web pads' holes. Put the key up each key hole, push the
      A' screw into its nut, and tighten it.
   3. Set `arm_pan_nut_keeper` on the lower disc's flat top, its peg in the disc's open centre, and drop the two A
      nuts into its pockets. Offer the lower disc up, raised A bosses down, its B holes over the bolts' ends and its B
      bosses against the B' nuts. Put the B nuts on from below with the slim nut driver and snug them, no tighter
      than the B' nuts, which hold the bolts from turning.
   4. On the bench: the servo's horn onto `arm_pan_horn_adapter`, its own screws down from the top (the disc's links
      cover them once it's in). Offer the adapter up under the lower disc, its pads on the raised A bosses. Push the
      two M3 × 8 (the A screws) up the notches with the key into the keeper's nuts and tighten them. The screws' heads
      pass the horn's rim with nothing to spare; an A screw can also slide in sideways, between the horn's face and
      its seat.
7. **Servo into the carrier.** Plug both of the pan servo's bus leads into its two connectors, under it. Press the
   servo up into `arm_pan_carrier` from below, output up, its far end to the rear block, the leads running back under
   it and up the rear block's slot: the walls' crush ribs drag on its case. Fit its far pair of top case screws (the
   supplied self-tappers) down through the carrier's top into the case. The near pair stays out: their heads would sit
   in the coupling's room.
8. **Carrier and servo up into the housing.** Centre the pan servo (it sets the pan's zero; LeRobot's calibration
   sets the exact one), with the bracket pointing straight ahead. Drop the carrier's two nuts into the pockets on the
   flange's top. Bring the carrier and servo up into the housing from below, the spline into the horn, and fit two
   M3 × 16 up through its lugs into the nuts. The horn's centre screw is left out, so the servo can slide off its
   spline for a swap. The bus leads leave the slot above the flange, at its rear edge.
9. **Twist the hub by hand against the held servo** before the arm goes on. It should feel solid, with no play: the
   coupling's twist is calculated, not measured (see [Estimates and open items](#estimates-and-open-items)).

**Swapping the pan servo.** The bearings stay in the housing, and the coupling in the hub's bore, throughout. The
robot stays switched off until the unit is back in, so the arm never holds itself up: prop it.

0. **Switch the robot off, then set the arm to zero by hand and prop it there** (turntable R23). Shut the Jetson down
   and switch the robot off at the XT60, as [Battery](#battery) says: unplugging the arm's bus lead with the 12 V bus
   on would be a hot unplug. Then set the arm's other joints to zero by hand and prop it there, with a block under the
   forearm or a second pair of hands: unpowered, the SO-101 won't hold a pose. At zero its upper arm stands upright
   and its forearm and gripper reach straight out ahead, past the front feet; left free, it folds back over the flange
   bolts or drops onto the deck. Stowed, the arm stands over every flange bolt. At zero, pan 0 clears the four side
   and rear bolts, at (90, ±33) and (73, ±28.5). For each front bolt, at (107, ±28.5), turn the arm 10° or more away
   from it: pan + (the arm swings toward −y) for the left one (y +28.5), pan − for the right one (y −28.5).
1. Unplug the bus lead at the arm's URT-2 and the camera's cable at the Jetson, both on the deck. The pan-to-STS3250
   lead goes up with the unit.
2. Undo the flange's six bolts, turning the arm away from each front one as step 0 says, and lift the unit out with
   the arm, straight up. Keep it upright, the arm still supported: stand it on its flange over two blocks 45 mm tall
   or more, one under each side of the flange, the servo hanging free between them (it and its leads hang about
   41 mm below the flange), or hold it. Don't lay it down: the servo hangs below the flange, and the carrier's two
   nuts sit in pockets open on the flange's top, so once their screws are out (step 3) they drop out of a unit on
   its side.
3. Unbolt the carrier's two M3 × 16 from below and slide the carrier and the servo down off the horn's spline. The horn
   stays on the coupling's adapter, and the keeper, its A nuts and the B nuts aren't touched. The carrier's two nuts
   now lie loose in their pockets.
4. Unplug the servo and unscrew it from its carrier.
5. Reverse to refit: centre the new servo before its spline goes into the horn, with the bracket pointing straight
   ahead (step 8 of the unit; the hub turns freely while the servo is out). Keep the arm propped until the unit is
   bolted down, its leads are plugged in and the robot is back on with the arm's servos holding. Steps 1 to 6 of the
   unit don't come apart for a swap; only a disc or the spacer needs the coupling out, in the reverse of step 6.

### Changing the fuse

The fuse rides on a panel bolted under the floor, so the top plate stays on.
1. Set the body on a stand, legs clear of the floor.
2. Undo the panel's four bolts from below.
3. Lower the panel with the fuse strapped on it. Its leads' 30 mm of slack let it drop clear of the floor.
4. Swap the fuse.
5. Refit the panel: offer it up into the opening and fit the four bolts.

### Battery

- **Out:** set the rear legs straight out (coxa 0) and shut the Jetson down. Lift or tip the robot, reach up through
  the bottom plate's window just ahead of the battery bay, on the robot's right of centre, and pull the body's XT60
  socket forward off the pack's plug: that switches the robot off (it has no kill switch). From behind, back the
  latch's pivot screw off about a turn and swing the paddle a quarter turn so it lies flat under the pack. Slide the
  pack out backwards between the rear legs. The build checks this pose: the pack clears every leg until it is behind
  the robot ("battery slides out past the rear legs"). It also slides out with the rear legs swung up to about 28°
  rearward, but not at their full 42° ("battery slides out: rear coxa limit").
- **In:** slide it in to the rail's front stop, swing the paddle up and snug its screw, plug the XT60 from below:
  that switches the robot on.
- **Balancing:** loosen the rail's four fixing screws from under the robot, slide rail and pack anywhere in their
  34 mm of travel, and tighten them. The rear legs' swing limits the travel (`BATT_RAIL_TRAVEL`), so it is less than
  the 60 mm first asked for. With the arm folded, the rail cannot centre the CoM: it
  would need the battery at x −170.2 mm, past the rail's −86 to −52. At −86 the CoM is at x 12.3 mm (the "CoM:
  arm_battery_rearmost" row), and the tripod's margin is 111.1 mm.

## Joint ranges

- **Coxa ±42°** (`COXA_RANGE_DEG`, your call, R36). With a neighbour at its stride's end, legs would touch at 45°
  in the walk stance and at 44.5° in the tall one (in the low one, not before 45°; 43.5° and 43° with the 180 mm
  tibia). Never drive a coxa past its limit: set the limit in the servo too.
- **Femur −60° to +90°** from level.
- **Knee 26° to 160°** (included angle; R26, R67). The one-piece tibia met the femur below about 27°; the two-piece
  one clears it down to about 17.5°. At the gait poses checked, the 210 mm tibia's low stance folds the knee to
  26.8°, so the range opened from 28° to 26° (R67). Between those poses the swing asks for more at full speed
  (about 22° at walk, 16° low, in tripod), and the knee is held at 26°, on purpose (your call; decisions,
  section 8.1). Set the limit in the servo too.
- **The coupled limit (R27):** with the femur at −60° the knee folds only to 36.5°, or the foot cap meets the body's
  bottom plate (R67: the body sets it now). The leg alone would fold to 33.5°, where the shank's foot end meets the
  bracket's bearing arm under the yaw axis; that limit eases as the femur rises (32.5° at −55°, 30.5° at −50°) and is
  gone from about −40°. The sim's per-joint limits and the URDF can't express it; the gait keeps the femur above
  +37°.
- Angles: the knee here is the included angle, 90° plus the sim's tibia angle.
- **Arm pan ±104°** (`ARM_PAN_RANGE_DEG`; the official ±110° narrowed): kept from the old arm base, where one degree
  more put the stock shoulder bracket on the pan servo's connector pins, so the arm's poses hold. On the pan
  turntable the shoulder clears over the whole ±110° (the "arm pan range (D2)" row); the pan-to-shoulder lead's
  slack loop is sized for ±104°. Set it in the servo too.
- **Arm wrist roll −92° to 97°** (`TWIN_WRIST_ROLL_DEG`, measured; the official −157° to 163° narrowed): a degree
  further either way, a closed or nearly closed jaw comes within 1 mm of the wrist's bracket. Set it in the servo too.
- **Arm gripper −4.5° (closed) to 96° (fully open)** (`TWIN_GRIPPER_RANGE_DEG`, measured): our gripper's own range
  (see [The arm](#the-arm)). Jaw B follows it, turned the other way.
- The arm's other joints keep their official ranges.

## Electronics

- **The bus:** each leg is a chain, body → coxa STS3215 → STS3250 → knee STS3215, so one lead crosses the hip and
  none the knee. The leads are stock Feetech leads with a plug at each end; every cable path is a slot open on one
  side, so nothing needs crimping.
- **The bus adapters:** two Feetech URT-2s on the Jetson's USB, the legs' bus on one and the arm's on the other;
  the Jetson runs both with Feetech's SDK (nothing needs an ESP32). The legs' board lies on the deck on the Jetson's
  right, its ports forward by the lead notch; the arm's sits on the printed adapter frame over it, one hole pitch
  back, and the two share two bolts. Where the ports are on the board is an estimate (`ADAPTER_PORTS`): check yours.
- **The legs' bus** has six chains for the board's ports (two in the CAD, an estimate), so you'll need a bus hub or
  spliced leads, which also bring the PDB's servo power into each chain. Neither is placed in the CAD.
- **The arm's bus** drives the arm's six servos, IDs 1–6. Its lead runs from the arm's URT-2 to the pan turntable
  unit's rear edge and down its carrier's slot to the pan servo; the pan servo's second lead comes back up the slot
  to the shoulder-lift STS3250, and the stock arm's leads chain the rest.
- **Power:** the pack feeds a Matek PDB-XPW hung under the deck (no buck converters). Its outputs feed the left legs,
  the right legs, the arm and the Jetson at the pack's 12.0 to 13.8 V (the Jetson's barrel jack takes 9 to 20 V), and
  its 5 V BEC the sensors. The Jetson's feed runs through an XL0401 ideal diode and a 1000 µF capacitor, in a box
  taped under the deck, which hold it up when the servos dip the pack. The servo groups' and the 5 V line's
  capacitors, the anti-spark module and the USB cables aren't placed in the CAD.
- **The Jetson** (the Orin Nano dev kit) rides in its printed case at the deck's front, its ports to the left (+y),
  the case 0.5 mm left of the centre line (`CASE_Y`). The build keeps the room off the case's port face free for its
  plugs, 38.0 mm out to the deck's edge, and 10 mm of air over the cover's fan window (`AIRFLOW_GAP`).
- **The arm's power:** the same 12 V servo rail as the legs (spec D3). The sim and the checks model all six arm
  servos as 12 V parts (the legs' STS3215 and, on the shoulder lift, an STS3250), and every arm torque figure
  here assumes it. Buy them as 12 V parts: 5 × STS3215-C018 and 1 × STS3250. A 7.4 V STS3215 gives about 2/3 of
  that torque, about 0.65 N·m sustained, and needs a 7.4 V rail of its own: don't put one on the 12 V rail. With
  them, the 150 g pick under [The arm](#the-arm) would still hold (the elbow needs 0.569 N·m of the 0.65), but the
  stow would not: the wrist flex needs 0.207 N·m, over its 25 % cap of 0.16.
- **The wrist camera** runs on one USB 3 cable to one of the Jetson's USB-A ports, which also powers it (under 3 W).
  The cable must be at least 1.6 m long, with a right-angle USB-C plug at the camera (see
  [The SO-101](#the-so-101), step 15).
- **On and off:** at the XT60, which unplugs from below the robot (there's no kill switch since 2026-12-06); the fuse
  sits just ahead of it, on a panel in the floor that drops out from below.
- The IMU sits on the floor near the centre and talks I2C to the Jetson's 40-pin header.
- **No lidar.** It came off on 2026-12-04, with its mast: the camera on the arm's wrist is to be the robot's only
  sensor, looking ahead while the arm is stowed.

## The arm

The SO-101's links, joints and masses are its official MuJoCo model's (`cad/so101.py` reads
`cad/vendor/so101/so101_new_calib.xml`), but the shoulder's mass; the checks use its official STEPs for its shape.
Its stock base is replaced by the pan turntable unit, its stock shoulder bracket by `arm_shoulder_bracket`, and its
stock gripper body and moving jaw by our twin-jaw gripper. It also carries a wrist camera and a rest pad. The
shoulder's, the gripper's, the camera's and the pad's masses are measured from their parts (`SHOULDER_INERTIAL`,
`TWIN_INERTIALS`, `CAMERA_INERTIAL`, `ARM_REST_INERTIAL`). The numbers below are the build's: hard rows must hold, the
others report. The sim's are from `hexapod/` (`python view.py --pick 300 0`, see the
[root README](../README.md#the-arm)), measured with the Jetson's case (R70) on the deck, before the turntable.

- **The pan turntable unit** (2026-12-12, the
  [turntable spec](../docs/superpowers/specs/2026-12-10-arm-turntable-drop-in-design.md); its steps:
  [The pan turntable unit](#the-pan-turntable-unit)). Two 6808-2RS in `arm_pan_housing` carry
  the arm's weight and its tipping, and the pan servo, hanging in `arm_pan_carrier` under the plate, only turns it,
  through a coupling of two flexure discs and a spacer. The pan output stays 54.2 mm over the pad
  (`ARM_BASE_PAN_Z`), so the arm's poses hold.
  - **Mass.** The arm and the unit weigh 894 g. Of that, 758 g turns on the pan: the SO-101's links with their five
    servos (the shoulder lift's STS3250 included), the new shoulder bracket and the unit's turning half (the hub, the
    clamp ring, the spacer, the upper disc and the bearings' inner rings, 59 g with their screws and nuts), our
    gripper with its claws, the camera on its bracket, and the rest pad. The other 135 g is the unit's fixed half
    with the pan servo and the bearings' outer rings. The old base and its servo weighed 92 g, and the shoulder 120 g
    against 187 g now.
  - **The loads,** at twice the worst pick's tipping (3.15 N·m): 186 N radial on each bearing (its static rating,
    3450 N, unverified; reported); the seats 0.51 MPa and the upper ledge 0.057 (15 allowed); the hub's bolts 225 N
    at worst and the flange's 53 N (500 allowed, `M3_CLAMP_N`); the new bracket's section at its cut 2.65 MPa (15).
  - **The coupling** (`cad/pan_coupling.py`, `TT_DISCS`: bolt circle 12.75 mm, links 10.0 × 1.0 mm, spacer 17 mm):
    it twists 0.247° at the pan servo's sustained 0.97 N·m (0.25 allowed; hard), pushes the servo 15.85 N sideways
    at 0.3 mm of offset (20; hard) and 11.74 N over its ±0.5 mm of float (12.5, the user's call; reported), and takes
    25.4 MPa at the servo's stall (47; hard), 9.14 MPa of it cyclic (15.67).
  - **Clearances.** The servo sits in its carrier 0.500 mm off it (0.5 wanted, `SERVO_CLEAR`; hard) but at its four
    crush ribs, which crush it as designed, and its far case screws' pads, which bear on its top. It passes the
    plate's window 0.800 mm off its walls (0.5 wanted); under the plate it, its plugs and its leads clear everything
    else by 1.000 mm or more (1 wanted), the leads over the bottom plate the closest. What turns clears what doesn't
    by 1.000 mm (1 wanted). The shoulder's sweep clears the unit by 3.000 mm over the pan's ±104° (2 wanted,
    `ARM_SWEEP_CLEAR`; the bracket over the upper bearing at pan +88°), and would clear the official ±110°. With the
    arm's other joints at zero, each of the flange's six bolts can be reached from above at some pan angle, for a
    swap.
- **The gripper.** Our twin-jaw gripper takes the place of the stock gripper body and moving jaw. Its parts are
  `gripper_palm`, ASA, `gripper_jaw_a` and `gripper_jaw_b`, PETG, and two TPU claws, `gripper_claw`, drawn from
  `params.py` alone (`cad/claw.py`). The claws replaced the Fin-Ray blades on 2026-12-06 (the
  [claw design](../docs/superpowers/specs/2026-12-06-arm-claw-gripper-design.md)), to make the gripper lighter.
  - **How it works.** The palm keeps the stock body's servo pocket and wrist seat. Jaw A turns on the gripper servo's
    horn, as the stock moving jaw did. Jaw B turns on an M3 pin in the palm, 41.4 mm from the servo's shaft. A gear
    sector on each jaw, on the palm's −y side, ties the two 1:1. So jaw B turns as far as jaw A, the other way, and
    the jaws stay mirror images about a plane 0.5 mm off the wrist's twist axis.
  - **The gears:** module 2 mm, 20 teeth on the full circle, a 6 mm face, each tooth thinned 0.15 mm for backlash and
    rounded 0.6 mm in its root corners. At the servo's full stall (2.94 N·m), on one jaw alone, a tooth's bending
    stress is 28.6 MPa, within PETG's 47 (its peak in the root corner is higher: see Materials under
    [Printing](#printing)). **Change both jaws together:** jaws from before 2026-12-29 have 21 teeth and don't mesh with these.
  - **Jaw A's shoulder.** The plate the servo turns joins the block that holds the claw through a solid shoulder, 21.4 mm
    wide and 7 mm tall (`gripper_jaw_a.shoulder`). A jaw A without it (from before 2026-12-29) holds there by an edge
    0.14 to 1.2 mm thick: don't load it, print the new one.
  - **The claws.** One per jaw, in the style of Seeed Studio's SO-ARM101 Pro Flexible Gripper: the stock SO-101
    moving jaw's finger outline, stretched so its tip lands where the blades' did, a TPU shell (a back wall and a
    ridged gripping wall, 1.68 mm, joined at the tip) with five ribs across inside (1.26 mm), over a root block. They
    are meant to bend round what they hold. Each is 20 mm wide along the hinge (`CLAW_WIDTH`), its root seated in a
    slot in its jaw and held by two M3 × 35 that thread 9 mm into the jaw's far ear. Jaw B's claw is the same part as
    jaw A's, turned a half turn, so the two are mirror images and the item centres between them.
  - **Where they touch.** Closed, the claws meet tip to tip on the mirror plane, as the stock jaws pinch at their
    tips, and their faces open 16.8° toward the palm. At the 40 mm item's hold (the gripper at 19.1°) each face
    stands 15.3° off the mirror plane (`CLAW_HOLD_FACE_DEG`), as near parallel as the wall round the front screw
    allows, and its top, near the palm, touches first.
  - **Range:** −4.5° to 96° (`TWIN_GRIPPER_RANGE_DEG`). The claws meet at −4.54° (`CLAW_MEET_AT_DEG`), so at −4.5°
    their tips are 0.12 mm apart. At 96° it is fully open: jaw B's claw carrier touches the palm's top plate by 97°.
  - **The tool point** (`TWIN_TOOL_POS`) is on the jaws' mirror plane, midway across the claws and 10.8 mm back from
    the fingertips (`CLAW_GRIP_DEPTH`). That depth keeps the lower fingertip 5 mm off the ground at every pick
    (`ARM_TIP_CLEAR`): 5.07 mm, the sim's finger boxes the lowest (the claws themselves 6.43).
  - **The hold.** With the sim's friction (1.0) and gripper torque cap (2.94 N·m), the 150 g item is held 22.1 times
    over at the claw's 90.4 mm lever (`TWIN_HOLD_MARGIN` asks 2; hard). Counting the faces' 15.3° V, which tends to
    push the item out toward the tips, it is 15.49 times: worked out in `TWIN_HOLD_LEVER`'s comment, and no build row
    checks it.
  - **The opening.** The widest item it can grip at the tool point's depth is about 132 mm across, with the gripper
    at 39°. Past that the claws swing up out of that level. Fully open, the fingertips are 222 mm apart, and the
    claws' nearest points 82.9 mm.
  - **Its mass** is 103.0 g, on the slicer rule: the palm 34.1 g, the jaws 18.3 and 14.7 g, the two claws 11.2 g
    each, their four M3 × 35 11.2 g and jaw B's pin with its nut and washers 2.3 g. Not its servo. The Fin-Ray
    gripper it replaces weighs 120.9 g on the same rule (`TWIN_FINRAY_SLICER_G`; the hard row: lighter, like for
    like), and the original Fin-Ray gripper's printed parts and screws 114.6 g (reported; it passes now).
  - **Its bend isn't modelled.** The CAD and the sim take the claws as rigid. Print one claw first and squeeze-test
    it on a 150 g item before printing the pair.
- **The wrist camera:** an Orbbec Gemini 336 (99 g), 112.9 g with its ASA bracket, screws and nuts.
  - **Where it sits.** On a printed bracket (`wrist_cam_bracket`) raised off the palm's +y face, the side away from
    the gears, like the LeRobot SO-101's wrist-camera mount. Its 90 mm length runs across the jaws, its two depth
    imagers centred over the jaws' mirror plane (the colour lens is 11 mm off it). Its inner face stands 65 mm from
    the wrist's twist axis. The top of the camera, its plug and the bracket is level with the wrist-flex axis. It
    looks down along the fingers, leaning 20° toward the gap between them (`CAMERA_POSE`, `CAMERA_TILT_DEG`).
  - **The bracket's plate.** 5 mm thick, so the web joins it on more (`CAMERA_PLATE_T`). Its two holes are 46 mm
    apart, the spacing a test plate fitted on the camera (`CAMERA_HOLE_SPACING`; Orbbec's model and drawing say 45).
    The screws' heads sit 2 mm down in recesses (`CAMERA_HEAD_SINK`), so the plate and the heads stand no taller
    than with the 3 mm plate, and the camera sits where it did.
  - **The grasp view.** At every pick, the fingers may hide at most a quarter of the colour lens's view of the gap
    between the jaws and of the item (`CAMERA_RGB_HIDE_MAX`). With the claws, at worst they hide none of the gap and
    3.3 % of the item, and at the grip they block 7.3 % (8.7 %, 9.7 % and 12.0 % with the blades). The item is
    112.2 mm from the colour lens, past the depth imagers' 100 mm minimum.
  - **The open view.** With the jaws fully open, nothing of the gripper or the wrist shows in the colour lens's
    frame, at any wrist roll. The depth imagers see 2.7 % and 2.6 % of their frames covered.
  - **The look-ahead, stowed.** The camera looks straight ahead, 30.3° below horizontal, its frame level. It sees all
    112 points of a 100 mm grid on the ground from 0.5 to 2 m past the front feet, within 300 mm of the centre line,
    and the ground from 206 mm past them (its frame's far edge 7.5 m out).
  - **Clearances.** With its bracket, its plug, the cable's first 30 mm and the screw heads, it clears the wrist by
    3.75 mm over the roll's −92° to 97°, and the jaws by 12.1 mm (3 mm required, `ARM_STOW_CLEAR`). The camera
    with its plug and cable, without the bracket, clears the wrist by 26.5 mm.
  - **The plug.** A right-angle USB-C plug, its cable turned along the camera's back (see
    [The SO-101](#the-so-101), step 15). With it, the stowed camera stays within 45.0 mm of the centre line. A
    straight plug would put it past the 60 mm band.
- **Stowed (D5, as the fold design amends it):** `ARM_STOW_DEG` (0, −83, 88.28, 5, −87.21, 96)° (`shoulder_pan` to
  `gripper`). The arm folds, its forearm lying on a TPU rest pad, and the gripper is fully open. The robot walks with
  it so.
  - **The lift, −83°, is the user's choice (2026-12-07, `ARM_STOW_LIFT_DEG`).** The search's own pick was −70°: at one
    camera pitch it takes the lowest CoM, and lowering the fold raises the gripper's end a little. −83° is the lowest
    whole degree that keeps 3 mm from the Jetson's 10 mm air gap (−84° comes 1.83 mm near). It lays the fold 13°
    flatter and the elbow 23 mm lower, and eases the shoulder from 0.231 to 0.191 N·m (at the 20° camera; 0.203 at
    the 30°, and 0.193 with the arm in ASA). The search
    ranks the user's lift first and leaves its clearance to the exact rule: the screen's boxes come 2.95 mm from the
    air gap there, the solids 3.05. Those figures are the kit's old box's air, before R70: the case's air sits lower,
    and the stowed arm's nearest pair is now its own (Clearances, below).
  - **The fold:** the elbow sits at 88.28° (`ARM_REST_SEAT_DEG`), where the forearm's wrist-servo holder lands on the
    pad. The camera looks ahead and down, and the elbow's weight goes into the pad. Bare, the holder would meet the
    upper arm at 90.72°.
  - **The camera:** it looks 30.3° below horizontal at the stow, straight ahead, nearest the ranking's aim of 30°
    (`ARM_STOW_LOOK_DEG`, the user's choice of 2026-12-07, so it sees what the robot walks up to). The ground shows
    from 206 mm past the front feet (304 mm at 20°), and the 0.5–2 m look-ahead holds, its frame's far edge 7.5 m
    out. The steepest that passes every rule is about 34°, where the open jaws come down to the legs' top + 3 mm; the
    look-ahead alone would allow 37°. The pick zone (27–107 mm past the feet) needs about 45° or more: the pick's
    unfold sees it. The approach axis points ahead, 10.3° down. The aim was 15°, out of reach (the camera is 20°,
    `CAMERA_TILT_DEG`, below the approach, which must point down), and the user took about 20° on 2026-12-06; the
    weight row ("grams off the gripper for a 30 deg camera") now passes, 0 g.
  - **The wrist roll:** −87.21°, the level root nearest −90° (`cad.arm.stow_rolls_deg`, as the picks' −87.2°). The
    official SO-101 model's wrist_roll joint turns the gripper 2.79° about the roll axis at 0, so at a bare −90° the
    jaws and the camera sat rolled about 3° (its frame tilted, its aim 1° off ahead). The search's rolls are ±90° and 0
    from the level gripper; the user chose it on 2026-12-07.
  - **The reach:** the gripper ends 16.2 mm past the front feet (x 249.1 mm, the feet at 232.9). 80 mm is allowed
    (`ARM_STOW_FRONT_REACH`). Every other part stays behind the front feet.
  - **The open jaws** stand out to |y| 111.3 mm, past the 60 mm band (`ARM_STOW_HALF_Y`) every other part keeps to
    (the widest is the camera, at 45.0 mm). The user chose this on 2026-12-06. Past 60 mm, the jaws' lowest point
    is 153.6 mm high (157.1 at the earlier −70° stow and 20° camera), over the legs' top (136.0 mm) plus 3 mm, and the exact sweep holds them clear of the legs over
    the gait. The limit is `ARM_STOW_JAW_HALF_Y` (120 mm). Mind what rides beside the robot.
  - **Clearances:** the arm clears the body, deck, Jetson and the legs over the walk gait by at least 3 mm
    (`ARM_STOW_CLEAR`). The nearest pair is the arm's own: the shoulder's servo 5.54 mm from the forearm's wrist
    holder. The Jetson's 10 mm air gap (`AIRFLOW_GAP`), 3.05 mm under the upper arm over the kit's old box, sits
    further off over the case (R70). The forearm touches the pad and nothing else: its nearest other solid is 3.58 mm away, the forearm's `under_arm`
    against the upper arm.
  - **The rest pad** (`cad/parts/arm_rest_pad.py`, TPU, the "pad" class): two cheek pads on the upper arm, printed as one
    part and bought as one set. Each is 4 mm thick (`ARM_REST_PAD_T`, over `MIN_WALL`): 20.5 × 9.2 mm and 20.5 × 11.3
    mm. Their backs are cut from the upper arm's own cheeks, and they are bonded with a flexible polyurethane adhesive
    (`ARM_REST_PAD_BOND`). No official part is cut, drilled or reprinted. `python -m cad.arm_rest` writes its STL.
    - The forearm's rounded edges land on the pads' inner corners, not on their faces. That is a few newtons on TPU. The
      pads may take a set, and printed outer face down those edges are the first layer's and may flare.
    - With the shoulder lift above 65° (`ARM_REST_LIFT_MAX_DEG`) a pad comes within 2 mm of the shoulder. It touches the
      shoulder's lift-servo holder from 91°. No pick goes above 61.4°. A software lift limit is the user's call.
  - **The torque with the rest:** the elbow's gravity torque is 0.774 N·m, and the pad pushes back with 8.4 N (5.8 to
    11.1 N would keep every servo inside its cap). So the elbow holds nothing at the seat. The other servos hold
    `shoulder_lift` 0.193 N·m (49 % of its cap of 0.392; 41 % of 0.490 until 2026-12-12, when the STS3250's sustained
    torque went from 40 % of stall to its rated 32 %), `wrist_flex` 0.207 N·m (85 % of 0.2426, the thinnest; 82 % at
    the 20° camera, as the camera tipped down sits further ahead of the wrist), and `wrist_roll`, `gripper` and
    `shoulder_pan` almost nothing. The caps are 25 % of each servo's sustained torque (`ARM_STOW_TORQUE_FRAC`).
  - **On the robot:** while stowed, set each arm servo's torque limit to `stow_torque_fractions()` of its stall
    (0.0825 for the STS3215s, 0.08 for the STS3250), through the torque-limit register. Put them back to full before
    unfolding. Unfold the elbow first (30° open off the seat), and fold back in reverse. Command the elbow at the seat,
    never past it.
  - **The robot's CoM** with it is at (17.30, −0.17, 50.85) mm at the walk stance, and the tripod's stability margin
    is 106.7 mm (114.1 without the arm; 108.6 before the pan turntable added 127 g, most of it on the pan axis, 90 mm
    ahead of the centre). With the battery rearmost on its rail (x −86 mm), the CoM is at x 12.3 mm and the margin
    111.1 mm. The rail can't centre the CoM now: it would need the battery at x −170.2 mm, past the rail's end.
  - In the sim at the tripod's top speed (0.16 m/s), the stowed arm sits on its rest in every step after the first
    second and touches nothing else. Its joints stay within 0.39° of the stow with full limits, and 0.47° with the
    stow caps, both the wrist flex. The wrist flex's mean torque is 0.209 N·m (86 % of its cap). The elbow servo
    carries about 0.118 N·m (49 % of its cap) because the sim's contact is soft: the forearm sinks about 0.25° into
    the pad. The Jetson's case (R70, 77.8 g) moves none of these figures. (Re-measured 2026-12-28 with the arm and the
    legs in ASA, at the sim's rotor inertia of 0.0280 kg·m² and the STS3250's 32 %.)
  - The pick leaves the fold elbow-first: the elbow opens 30° (`PICK_UNFOLD_DEG`), then the rest of the arm moves. The
    paths from the stow to the pick clear over the whole zone. Their closest box gap is at the stow itself: the
    shoulder's box 5.34 mm from the forearm's (before R70, the upper arm's box 2.95 mm from the Jetson's air gap).
- **Carry** (`cad/carry.py`, `ARM_CARRY_DEG`; design `docs/superpowers/specs/2026-12-11-arm-carry-pose-design.md`
  with its 2026-12-12 amendment, results in decisions section 19). The arm holds 150 g (`ARM_ITEM_MASS_G`) in closed
  jaws, the forearm raised off its rest: pan 0°, lift −85°, elbow −10°, wrist flex 89°, wrist roll −87.21°, gripper
  −4.5° (the closed end). No folded pose passed every rule, so the search grids the elbow too and the user chose this
  raised pose. The required items are the pick's box (60 × 40 × 40 mm), a lying soda can (Ø66 × 122) and a lying
  500 ml bottle (Ø65 × 205), each centred on the tool point. A standing can and bottle are measured and reported,
  not required. The caps are 50 % of each servo's sustained torque (`ARM_CARRY_TORQUE_FRAC`): 0.485 N·m, and
  0.784 for the STS3250. The build prints eight rows:
  - `arm carry clear (carry rule 1)` (hard): every arm part and each item keeps `ARM_STOW_CLEAR` (3 mm) from the body,
    deck, Jetson case, arm base, itself and the legs, the item's holders aside; the forearm keeps it from the
    rest's pad too, since nothing holds it on the pad. The text gives the closest gap (3.50 mm, forearm to upper
    arm).
  - `arm carry camera looks ahead (carry rule 2)` (hard): the camera's pitch (14.0° down), and for each item the
    share of the 112 look-ahead ground points hidden by the item and the jaws: the box 76.8 %, the can 95.5 %, the
    bottle 95.5 %. It passes when the camera looks ahead and every point lies in its view (0 out of view, 0 blocked
    by the robot). The share is reported, not limited.
  - `arm carry inside its box (carry rule 3)` (hard): the stow's box with the item counted: nothing under the top
    plate (lowest z 45.15 mm, the plate at 37.15), the arm within |y| 60 mm but the jaw links (within 120 mm), and
    the reach past the front feet (gripper −64.2 mm; items −53.9, −37.8, −33.9 mm; 80 allowed).
  - `arm carry holding torque (carry rule 4)` (hard): each item's holding torque at its centre with no rest force
    against the carry caps. The wrist flex is the worst, 0.442 N·m of 0.485 (91 %); the elbow 0.346 (71 %), the
    shoulder lift 0.403 of 0.784 (51 %).
  - `arm carry grip (carry rule 5)` (hard): the squeeze 150 g needs at 2 g with friction 0.5 and the claws' 74.2 mm
    lever, 0.437 N·m, against the gripper's carry cap of 0.485 N·m.
  - `arm carry CoM margin (carry rule 6)` (hard): the CoM with the item inside the six feet's polygon, 224.5 mm
    (50 required).
  - `arm carry: what each item hides of the camera's view` (reported): the hidden shares again, with the standing
    can and bottle (90.2 % each), and where each item and the jaws sit in the RGB image as angles from the optical
    axis (for the SLAM mask): the box across −33.2 to 18.8°, up/down −27.5 to 1.5°; the can −34.9 to 21.3° and
    −27.5 to 14.7°; the bottle −34.8 to 21.1° and −27.5 to 27.5°, the whole height of the image. These bound every
    point of the item and of every jaw link's part in view: their triangles clipped to the view, not only their
    corners (a lying bottle's corners all lie on its end caps, out of view).
  - `arm carry: standing items` (reported, reads FAIL): each standing item's verdict per rule. The can fails
    the torque (wrist flex 0.501 N·m against 0.485), the bottle the torque (0.562) and the box (its front end at x
    343.3 mm, past the front feet's 232.9 plus 80; its centre is at x 238.0). Both pass the look, the clearances and
    the CoM.
  - In the sim (`python -m pytest tests/test_arm_specs.py -k "carry or carries"`): with the bottle in the jaws on
    the carry caps, the tripod's top-speed walks, forward and sideways, keep every arm joint within 0.79° of the
    carry pose, with the tool point's peak acceleration 1.07 g (2 g allowed; the walks assert it). The end-to-end
    pick carries the box, the lying can and the lying bottle, each ending 0.66 m ahead; the arm touches nothing but
    the item and the ground with its jaws, and its rest while stowed.
    `python -m pytest tests/cad/test_carry.py -m slow` re-runs the search that gives `ARM_CARRY_DEG`.
- **Pick (D6).** The zone is ground points at x 260–340 mm and y −60 to 60 mm (27–107 mm ahead of the front feet),
  at the walk stance with all six feet down.
  - All 25 points of a 5 × 5 grid over it are reachable, the tool point 20 mm over the ground and the gripper
    leaning at most 20° from straight down (30 allowed).
  - The gripper opens to 22° for the pick (`PICK_OPEN`). Its claws are then at least 62.5 mm apart from the tool
    point's level up to the item's top, and the item spans up to 57.8 mm across the jaws.
  - A 150 g item needs 1.325 N·m at worst, at `shoulder_lift`, 85 % of its STS3250's sustained 1.568 (the servo's
    rated 16 kg·cm, 32 % of stall; taken as 40 %, 1.96, until 2026-12-12), and 0.567 N·m at `elbow_flex`, of its
    STS3215's sustained 0.970. The heaviest item it can hold at the zone's far corners is 259 g (260 g until the stock
    links' heavier print; 437 g at the 40 %), limited by `shoulder_lift`.
  - The CoM stays 190.6 mm inside the six feet while picking (50 required). The arm keeps 3.13 mm clear of the robot
    and of itself (2 required; only the jaws may touch the ground). The closest pair is the wrist and jaw B.
  - In the sim, the scripted pick at the zone's centre and two opposite corners lifts the item 79.8 to 79.9 mm. The
    body drifts 0.72 mm at most and tilts less than 0.1° (5 mm and 2° allowed), with the Jetson's case as without it. The sim's fingers are rigid boxes over the claws, and they pinch the item's top edges (spec F8);
    the claws' bend isn't simulated.

## Strength and stiffness

- **Beam theory, not FEA** (`cad/stiffness.py`, on the legs' ASA: `LEG_E`, `LEG_G`, `LEG_LAYER_MPA`,
  `LEG_ALONG_MPA`). The femur and the tibia are beams, each cut into sections that count only the printed skin (the walls); infill counts for nothing.
  - Each section bends both ways. Its twist comes from a stress-function (Prandtl) solve on its skin
    (`cad/torsion.py`); the femur's hip clevis and its beam twist as pairs of plates.
  - The tibia's lattice shank, between its two blocks, is taken from its chords' and diagonals' formulas instead,
    with a buckling check on its chords and on the diagonals of all four faces.
  - The femur's sections take the belly plate fused on over the span where it is held without play, x 84.5–106
    (R57).
- **Left out:** the bracket's and the servos' give (taken as rigid, but for the knee servo's housing below), shear
  except in the femur's truss web and the lattice, the TPU cap and the joints' play. The coxa bracket's strength and
  the body cradle's aren't modelled; the bracket's figures are a one-off study's (R65): its weakest spot, the inside
  corner under the horn arm, now filleted, held about 1.7 times its walking load and 1.2 times the stall load
  across the layers in PETG, short of the 3 and 1.5 asked. In ASA expect less, about 1.3 and 0.9: the makers' own
  sheets put ASA's strength across the layers at about three quarters of PETG's (32 MPa for 42.8).
- **How the servos sit** (R60): crush ribs now grip each servo, where the old leg held it only by its far-end case
  screws. The knee servo sits between ribs under the femur's top flange and on the belly plate, the STS3250 on ribs
  in the bracket's pocket, and the coxa servo's output end in its cradle under the top plate. Of the three, only the
  knee servo's housing counts in the figures, and only where said below.
- **Three load cases** (`cad/loads.py`, R51), each at the walk and the low stance:
  - **LC1, standing and walking:** the heaviest foot's share of the robot's weight with the SO-101 stowed on it,
    × 2 for shock (`SHOCK_FACTOR`), or the brief's force if that is larger. The two are close: the heaviest foot's
    19.5 N × 2 is 38.9 N straight down, and the brief's, `FEMUR_LOAD_NM` at the low stance's 85 mm reach (R67) × 2,
    is 38.8. The foot must deflect less than 1 mm (`DEFLECTION_MAX`, hard): 0.19 mm at walk and low.
  - **LC2, bumpy ground:** LC1 plus 16.3 N sideways, twice the sim's peak. The stress must stay under the fatigue
    allowable (hard): the femur's peak is 10.6 MPa at walk and 10.0 low, of 14.3, the closest of the legs' stress
    rows; the tibia's 2.1 and 2.4, of 5.0 (across the layers, in its cheeks). The foot's sideways deflection has a
    2.6 mm target (reported; 2 mm before the 210 mm tibia, R67): 2.28 mm at walk, 2.29 low.
  - **LC3, the stall envelope:** both pitch servos at stall in all four sign pairs, plus the coxa's side-load cap
    (17.8 N at both: the low stance's foot is as far out as the walk's). The stress must stay under the ultimate
    allowable (hard): the femur's peak is 12.7 MPa at walk and 12.0 low, of 28.7; the tibia's 4.9, of 10. The
    lattice's chords and diagonals take at least 5.5 times their LC3 force × 1.5 before they buckle.
  - **The one miss: the shank joint's nuts.** With both servos at stall each nut bears 30.8 MPa on the shank, 7 %
    over the 28.7 allowed in ASA (PETG allowed 31.3). The user accepted it with the switch (2026-12-28). It still
    leaves 1.4 times to ASA's 43 MPa, short of the 1.5 asked. "strength: shank nut bearing (LC3)" reports it as a
    FAIL. The hard "strength: shank joint (LC3)" row holds the washers to the allowable (18.0 MPa) and the nuts to
    `SHANK_NUT_ACCEPTED_MPA`, 31, so a change that loads them more stops the build.
  - **Allowables:** printed ASA's strength along the layers (43 MPa) or across them (15, half its data sheet's Z
    figure), ÷ 3 for LC2 and ÷ 1.5 for LC3.
- **The knee servo's housing in torsion** (R55). Gripped top and bottom by its crush ribs, the knee servo's housing
  helps close the femur's knee box against twisting. The model counts it as a tube of 2 mm walls at a shear modulus
  of 1000 MPa (`STS3215_HOUSING_WALL`, `STS3215_HOUSING_G`: both estimates).
  - The sideways figures above count it. Without it, if the ribs were loose, they are 5.76 mm at walk and 5.25 low
    (6.30 / 5.74 in PETG). The old 180 mm leg, in PETG with no housing counted, gave 6.40 / 5.67 on this model
    (spec: 6.07 / 5.38).
  - With the plate taken as fused only over its screw-held ear, they are 6.56 / 5.94 without the housing and
    2.31 / 2.32 with it (the "belly plate: LC2 sideways, fused over the ear only" row).
  - The strength rows never count the housing.
- **The femur's neck** (R59, which supersedes R43; R64). About 110 mm from the hip, where the knee hub's hole meets
  the bus-plug window, the femur is thinnest, and it carries the femur's peak stress in every case.
  - Bar A (your call, R64): the window is cut at its nominal 9 × 24 mm and a 3.5 mm bar (`FEMUR_PLUG_BAR_T`) closes
    it below, so the neck has a bottom chord. The window's corners are rounded at 2 mm
    (`FEMUR_PLUG_WINDOW_R`, R74). Under LC3 it reads 12.7 MPa at walk and 12.0 low, of 28.7 (×2.25 and ×2.39) with the
    210 mm tibia; with square corners it read 13.3 and 12.5 (R67; 13.4 and 11.8 at 180 mm), and before the bar 31.2 at
    180 mm, over it, and 31.5 at 210. Under LC2, 10.6 and 10.0 of 14.3 (×1.35 and ×1.44), the femur's lowest margin.
  - The solver reads the twisting shear up to 20 % low on the femur's 2.1 mm skin (the neck study). With it raised
    20 %, the neck still passes: LC3 ×1.83, LC2 ×1.06 at walk (the study's figures, at the 180 mm tibia in PETG,
    ×2.00 and ×1.16, scaled to ASA's 43 MPa).
  - The belly plate doesn't reach it. No fixing fits past x 110.5, where the plate's hub slot and the plug window
    leave no wall to fix it to.
  - The femur prints flat, so the bending runs along the layers, the strong way.
  - The hard LC3 row guards it: a change that weakens the neck fails the build, and a test pins the bar.
- **The belly plate's hold** (R58, reported). At the stall envelope, the knee box's twist pushes 21.5 N along each of
  the plate's edges. The lip's and the ear's ends carry it by bearing on the femur (17.7 MPa at worst, of 28.7). The
  two +x stops they bear on are thin walls, 1.5 and 2.3 mm: σ_eq 7.0 and 5.8 MPa, of 10 across the layers. The
  rebate's carries the ear's crush ribs' standing preload too, 43 N at full flow pressure (they crush 0.1 mm,
  `BELLY_EAR_CRUSH`, half the servos' ribs); since bar A it is the end of the bar under the plug window, which takes
  part of it. Were its root to take all of it, σ_eq 8.3. The screw's clamp alone would hold 20 N.

- **The body's shell model** (`cad/body_stiffness.py`, on the FE solver `cad/shell_fe.py`), in the body's material
  (`BODY_MATERIAL`, ASA: `ASA_E`, `ASA_NU`, `ASA_STRENGTH_MPA`; the legs' beam check above reads the legs' own figures). The two plates and the
  walls between them are flat shells sampled from the built solids, counting the printed skins only. The fuse panel
  is a grid of its own, joined to the floor by rigid joints at its bolts only. Its load cases are
  the twist, each hip at the walk and low stances, the arm pad (stowed and at the pick corner) and the battery floor.
  The build reports each as a ratio to today's two-plate body, whose numbers are recorded in `params.py`
  (`BODY_BASELINE_*`, measured on b2d4da5, a PETG body: every ratio compares the ASA body against today's PETG one); a value no softer than its baseline (to a relative 1e-9) passes. Also
  reported: the peak stress against `ASA_STRENGTH_MPA` (30 MPa) and the structure's
  mass against `BODY_STRUCTURE_BASELINE_G`.
- **Which material each check uses:** the body's shell model, ASA (`ASA_E` 1965 MPa, the Z direction's);
  the baselines, today's PETG body; the legs' beam check (R42), the legs' ASA.
- **The numbers the build prints** (the `body stiffness:` and `body: structure mass` rows): twist 37.02 N*m/deg,
  3.67 x the baseline 10.10 (goal 3 x); the worst hip 0.42 of its baseline (RM walk), the arm pad 0.12 (pick) and the
  battery floor 0.53 (worst tripod LM RF RR), all at 1.00 or less. The twist, hips, arm pad and battery floor are hard
  rows: the build fails if any is softer than its goal. The peak stress is 6.1 MPa (body_top, hip RM walk) against
  `ASA_STRENGTH_MPA` 30. The structure is 371.7 g in ASA against the goal of at most 307.4 g (15 % under the PETG
  baseline of 361.6 g), so the mass row reads FAIL and stays reported: 2.8 % over the baseline, not under it. The pan
  turntable's window and the pad's new outline (2026-12-12) took 0.7 g off it (372.4 g before) and stiffened the twist
  from 36.48 and the pad from 0.16. The
  baselines were measured again at the frame's 4 walls with the slicer skin (R68: was 8.00 N*m/deg and 407.6 g, the
  structure then reading 389.8 g, a 4.4 % cut; the old rule weighed the baseline's big flat plates the heaviest). The
  371.7 g and the 37.02 N*m/deg need the STS3215's vendor STEP (`STS3215_03a.step`): the top plate and the servo pads
  are trimmed to it (`STEP_SHAPED_PRINTS`); before the turntable, a fresh clone without it read 370.4 g and 36.43
  against 372.5 and 36.47 (not measured since). Without the arm's STEPs the arm pad isn't measured, and its row reads
  "skipped" and is reported. Twist and mass could not both be met, and the user
  chose twist over mass on 2026-12-04: keep twist at 3 x or more, trim walls for weight, and print the body in
  Polymaker ASA.
- **The body model leaves out:** the deck, the battery and the rail as structure, the fasteners' slip and the servo
  housings' give. The servo housings are rigid.
- **Model limits** (BR17, BR28 and the other BR numbers, here and in the code, are the closed-box body's rulings:
  each is listed with its reason and its cost in
  [the closed-box decisions](../docs/superpowers/specs/2026-12-02-body-closed-box-decisions.md)):
  - The model bonds each wall to both plates along its whole foot. In the build the walls are printed with the top
    plate and only bolted at the feet. One named case is W3's +y foot: a stretch of about 28 mm from the floor's XT60
    opening edge (y about 1) to its first boss is bonded in the model, while only its far end is bolted (BR17).
  - The tie rule moves the twist ratio (BR28). Strict ties (a wall node ties only where it lies over plate
    material; the slack fallback only for a wall with no such node): 29.09 N*m/deg, 3.63 x the baseline 8.00. Slack ties
    on every wall: 29.34 N*m/deg, 2.78 x the baseline's slack-tie 10.55. (Both measured before the fan came off,
    2026-12-04; strict ties now read 36.47, 3.61 x, against the baseline measured again at 4 walls, R68; the slack-tie pair wasn't
    measured again.) The baseline gains more from slack ties than
    this body, so the gain over the baseline reads 3.63 x or 2.78 x by the rule, and the 3 x goal is judged on the
    strict one (the user kept it on 2026-12-04, seeing both).
  - The main box is no longer a closed cell after the wall trim. W1 stops at x 25, so W3's ends join no wall, and a
    jog gap leaves W1 and the nose sides unjoined at x 65..68. The twist now rides on the side boxes and the plates.
    The spec's "at the middle hips: the main box alone" no longer describes the body.
- **The arm pad's stowed pose is reported only** (BR14): its deg/(N*m) moves 63 % between the mesh and 0.75 of
  it (its tilt is tiny and mostly the force's), while the pick pose holds within 3 %, so only the pick pose is judged.

## Thin walls on purpose

The walls are at least 3 mm (`MIN_WALL`) except where a servo, a bearing or a fit sets them. Each is named in
`params.py` or in its part's docstring:

- **R15:** the spacer boss under each 623's inner race: 0.8 mm round the M3 hole (the race sets its size).
- **R16:** about 2 mm beside the case-screw holes where the pads are trimmed to the STS3215's bottom bump, and
  2.55 mm in the hub between the horn's centre-screw hole and its screw holes.
- **R20:** about 1.25 mm in the horn cheek between the centre-screw hole and the horn screws' counterbores
  (squeezed under the screw heads).
- **R24:** the nut slots' faces are 2.1 mm: the brief's 2 mm rule round nuts, not the 3 mm minimum.
- **Crush ribs (R60, turntable R13):** each is `CRUSH_RIB_W` (1.0 mm) across its root, small on purpose:
  crushed by design (`FIT_CRUSH`). The pan servo's in the turntable's carrier, the six on the clamp ring that clamp
  the upper bearing's inner race, the knee servo's, the STS3250's in the bracket, the coxa servo's in its cradle, and
  the four on the ends of the femur's rebate that hold the belly plate's ear.
- **The heat-set insert's skin:** 2.1 mm of femur either side of the insert's 5 mm outside (a boss on the arm's
  servo-side face gives the inner one), under the 3 mm minimum. It is the links' 5-wall skin.
- **Round the belly plate's seat** (R58), named in the femur's and the plate's docstrings:
  - 1.55 mm under the plate-side lower case screw's through-hole, where its pad is trimmed to the plate's top;
  - the groove's top, 1.2 mm (diagonally) off that screw's counterbore;
  - the plate's counterbore for its screw's head, which leaves a 0.65 mm rim of ear along x;
  - the groove's +x stop, 1.5 mm of wall before the hub slot, and the rebate's +x stop, 2.3 mm of arm before the plug
    window (tied below to the bar under the window). These two carry the plate along x, so the "belly plate:
    retention at LC3" row checks them.
- **The coxa bracket's fillet over its upper spine window** (R65), named in the bracket's docstring: fused after the
  windows, the fillet under the horn arm closes the top 3 mm of the window's inner opening (z 32.15 to 35.15), the
  spine open behind it: a flap 0.6 to 2.8 mm thick over y 7 to 21. It stays: it is the solid the study's FE judged,
  it carries no corner load (the solid spine and the window's frame back its edges), and it prints as a vertical
  fin.
- **Round the Jetson's case** (the case design's call, following yours not to thicken the deck). The recess's floor
  and the deck magnets' pockets' floors are 2 mm, and so is the deck under each post screw's head. Each deck
  magnet's pocket is 1.26 mm from the recess's corner, and the front two 1.3 mm from the deck's front edge. The
  cover's pockets keep 1.2 mm of wall round them (`CASE_POCKET_WALL`), in a case whose own walls are about 2 mm.
- **In the pan turntable unit** (the turntable's rulings, named in each part's docstring and listed with their
  reasons in [§20 of the SO-101 arm decisions](../docs/superpowers/specs/2026-12-02-so101-arm-decisions.md#20-the-pan-turntable-2026-12-12)):
  - the clamp ring's foot, 1.35 mm wide, between the hub inside it and the bearing's seal outside (turntable R17), and
    its top face, 2.85 mm round its bore (turntable R19). The ring carries only its ribs' clamp, about 100 N, in
    compression;
  - the hub's race face, the 1.5 mm ring round its tube under the lower inner race, which prints as a flat overhang
    (turntable R11; see [Printing](#printing));
  - the horn adapter's pads, which stop at the coupling's room and leave 1.55 mm outside each A screw's hole;
  - the spacer's body, 1.55 mm outside its bolt and key holes, for the same reason: the coupling's room is the discs'
    bosses' reach, so its wall matches a boss's own;
  - the A-nut keeper's pockets, whose two outer flats run from about 1.3 mm of wall to none where the coupling's room
    cuts them (turntable R18);
  - the coupling's discs are 1.0 mm thick by design: their links are the flexures.

## Assumptions

- **Masses:** a printed part is a solid skin round infill at its print class's fraction, the skin laid as a slicer
  lays it in the part's print pose: its print class's walls (0.42 mm lines) on its sides, 5 top and 3 bottom layers of
  0.2 mm on its faces within 45° of flat (`cad.part.effective_density`; until 2026-12-05 every face took the walls,
  which read the bottom plate 35 % heavy). Checked against OrcaSlicer: the bottom plate 156.9 g against its 162
  (`SLICED_BODY_BOTTOM_G`), the top plate 195.5 g against its 178.0 (`SLICED_BODY_TOP_G`: its thin hanging walls read
  heavy), the pair 3.6 % heavy. Densities: PETG 1.27, ASA 1.13 and TPU 1.21 g/cm³ (the body, the legs and the arm ASA;
  the gripper's jaws and the coupling's discs PETG; the feet, the rest pad and the gripper's claws TPU). Bought parts
  weigh their `VENDOR` mass, spread through their STEP or box; a 6808's 25 g is split between its inner and outer
  rings by volume, the inner turning with the shoulder. The SO-101's upper arm, lower arm and wrist are built from
  their printed parts at 3 walls and 20 % and their servos (`STOCK_LINK_INERTIALS`), and the shoulder from its parts:
  the new bracket, the stock motor holder, the STS3250 and the turntable's turning half. Its base is our turntable
  unit, and its gripper, camera bracket and rest pad are ours too, measured from their parts.
- **The gripper's parts** (the palm, the jaws and the claws) are on the slicer rule like the rest
  (`TWIN_PART_MASSES_G`). The hard row compares the gripper with the Fin-Ray gripper's figure on the same rule,
  120.9 g (`TWIN_FINRAY_SLICER_G`).
- **The gripper's claws** are rigid in the CAD and the sim (the sim's fingers are boxes fitted over them). The real
  TPU claws are meant to bend round what they hold, and their bend isn't modelled: print one claw first and
  squeeze-test it on a 150 g item before printing the pair. The real closed end may be a little past the CAD's: set
  it by hand ([The SO-101](#the-so-101), step 10).
- **The Fin-Ray figures** the gripper's two mass rows compare with, 120.9 g and 114.6 g (`TWIN_FINRAY_SLICER_G`,
  `TWIN_MASS_TARGET_G`), are recorded, not re-measured: the blades in them (7.9 g each, `FINRAY_PART_MASSES_G`) were
  weighed from the designer's file, which no build step reads now.
- **`M3X20_MASS_G`** (1.6 g, a steel M3 × 20 socket head screw) is an estimate, and so are the claws' M3 × 35 (2.8 g
  each, from it per mm: `M3_SCREW_G_PER_MM`).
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
  tall poses at their own reaches (85 mm and 81 mm out, at 110 mm and 129 mm high; the low pose was 100 mm out and
  94 mm high before the 210 mm tibia, R67).
- **Estimated masses** are marked "estimate" in `VENDOR` (see below).

## Estimates and open items

- **STS3250-C002** (the femur servo): a parametric placeholder copied from the STS3215 until its drawing or caliper
  measurements arrive (R11). Every number is marked UNVERIFIED in `params.py`. The coxa bracket's windows and its
  crush ribs, and the femur's hip box, are drawn from it: they are final once it is measured.
- **The Jetson Orin Nano dev kit:** a box the size of its case's inside at the rim less 0.3 mm a side (103.0 × 90.5
  mm, `CASE_KIT_CLEAR`), its corners rounded like the recess's. Its height, 32.77 mm, is the case's inside ceiling
  plus the 1 mm recess: the kit's own height isn't measured. Its mass (175 g) is an estimate. If it rattles in the
  case, see [Body](#body), step 9.4.
- **The deck's boards:** the URT-2 and the PDB-XPW are their listings' sizes and masses. The PDB's board (taken as
  36 mm square, `PDB_BOARD`, with a 1.6 mm PCB, `PDB_PCB_T`) and where its four holes sit on it are estimates: check
  them against your board before printing the deck. The diode box (the XL0401 beside its capacitor lying down,
  28 × 25 × 13 mm, 8 g) is an estimate. Their underside parts aren't modelled.
- **Tight spots round the Jetson's case:** the legs' URT-2 sits 1.6 mm off the case, not the 2 mm wanted: it would
  otherwise leave less than `MIN_WALL` of deck outside its outer bolts (the "URT-2s beside the case" row reports the
  gap). The cover's rear right ear passes the edge of the arm's URT-2, over it, about 0.49 mm away as the cover
  lowers and lifts (see [Body](#body), step 9.3; the hard "Jetson case cover lifts off" row wants 0.3 mm,
  `CASE_LIFT_CLEAR`): the case sits 0.5 mm left of the centre line for it (`CASE_Y`). The adapter frame's inner rear
  tube stands about 1.4 mm off that ear, and that tube's lower nut about 1.2 mm (nuts aren't modelled). The two left
  post screws' heads stand 2 mm proud in the room kept for the Jetson's port plugs. The PDB hangs 2 mm off the left
  front post's tube, so the deck goes down straight (see [Body](#body), step 9.1).
- **Six calls made while planning the Jetson's case,** for you to check (each with its reason in
  [the decisions](../docs/superpowers/specs/2026-11-26-hexapod-cad-decisions.md#112-calls-made-while-planning-r70),
  R70):
  1. the post screws stay M3 × 40 socket heads in 1 mm counterbores, with no washer, their heads 2 mm proud;
  2. no spigot: the screws locate the deck and the tubes;
  3. the post tubes are 12 mm across: at 10 mm one would stand on less than 100 mm² of bed;
  4. the PDB hangs under the deck turned 90°, its XT60PW toward the middle, on nut spacers and four flush countersunk
     screws;
  5. the diode box lies down under the deck, taped, so nothing passes through the recess;
  6. the legs' URT-2 sits 1.6 mm off the case, not 2 mm, to keep `MIN_WALL` of deck round its outer bolts.
- **The magnets' pull** isn't analysed. A pair of 6 × 2 mm N52 discs pulls roughly 1 kg (unverified), against a cover
  of 70.96 g with its magnets.
- **The magnets and the IMU:** the eight N52 magnets, all the same way up, sit about 90 to 117 mm from the BNO085, so
  its magnetometer reads them, and reads them differently with the cover off. `hexapod/` doesn't read the
  magnetometer today.
- **The battery leads' pass** through the top plate (`BATT_LEAD_PASS`, 20 × 10 mm, beside the fuse): sized for the
  fuse's lead up to the PDB with its XT60 plug. Check your plug passes before printing the top plate.
- **The arm's pan servo plugs** (`BUS_PLUG`, the same unmeasured estimate as the legs'): with the stock shoulder
  bracket gone they clear the shoulder, but they and their leads set how low the servo's nose hangs under the plate
  (1.000 mm off the bottom plate at the closest, the leads). Measure a plug before printing the turntable unit.
- **The arm's servos:** modelled as 12 V parts, 5 × STS3215-C018 and 1 × STS3250 on the shoulder lift (spec D3);
  see [Electronics](#electronics) for the 7.4 V servos.
- **The STS3250's housing, horn and rear shaft** are taken equal to the STS3215's. Caliper them before printing the
  new shoulder bracket (`arm_shoulder_bracket`), the motor holder and the upper arm.
- **`FIT_CRUSH`** depends on the printer. Print the turntable's carrier first and try it on the servo.
- **The pan turntable unit** (section 7 of the
  [turntable spec](../docs/superpowers/specs/2026-12-10-arm-turntable-drop-in-design.md), and the calls made building
  it):
  - **The 6808-2RS:** its size, rating and mass come from the AXK listing only: 25 g each is a typical 6808's
    (`BEARING_6808_MASS_G`), and its static rating, 3450 N, is SKF's 61808 standing in (`BEARING_6808_C0_N`).
  - **The inner ring's land:** the hub's shoulder and the clamp ring's foot stop at 43 mm across, the inner ring's
    abutment (`TT_RACE_FACE_D`, turntable R17), since the 2RS seal lies outside it. Measure the land on the bearings
    in hand: a face that reaches past it rides the seal.
  - **The hub's seats:** a light press at the bore's nominal 40.0 mm (`TT_HUB_SEAT_D`, turntable R14), since a printed
    outside comes out at or a little over its size. It is unverified until printed. Pressing the hub up through both
    bearings drags the lower inner race over the upper seat on its way.
  - **The clamp ring's ribs:** about 100 N of clamp at their nominal crush (`clamp_n`), an estimate before creep. Over
    the stack's tolerance the crush runs from 0 to about 0.7 mm, and at 0.5 mm the ribs push about 370 N. Above about
    113 N, plus the seats' press friction, the ribs take a set and play opens.
  - **The coupling's twist** is calculated, not measured: 0.247° at the pan servo's sustained torque against the
    0.25° allowed, with the bolted joints, the hub's web and the horn adapter taken as rigid. Its links are nearly as
    wide as they are long, so the beam formulas are rough. Twist the hub by hand against the held servo before the
    arm goes on (step 9 of [The pan turntable unit](#the-pan-turntable-unit)).
  - **The A-nut keeper:** the A screws' tightening torque goes through its pockets and peg onto the lower disc's
    1.0 mm link edges (about 35 N on a peg corner), and it can lift 1.0 mm off the disc, so it may rattle. Neither is
    analysed.
  - **The horn's spline:** the servo has to slide off it for a swap, with the centre screw left out. The force that
    takes isn't known.
  - **The leads:** up the carrier's slot the checks model the pan servo's two bus leads as one ribbon, one lead's
    size (`BUS_LEAD`). Two stack 3.0 mm deep in the 4.15 mm slot.
  - **The cable loop over ±104°:** the pan-to-STS3250 lead's slack loop isn't modelled. Check it by hand, with the
    leads fitted, before powering the arm.
- **Estimated masses** in `VENDOR`: the Jetson, the diode box, BNO085, fuse and XT60. So is a magnet's 0.42 g
  (`MAGNET_MASS_G`, from NdFeB's density). The URT-2's ports, the IMU's holes and the bus plug and lead sizes are
  estimates too.
- **Supplied servo screws:** the horn screws are taken as M3 and the case screws as M2 self-tappers; their lengths
  aren't checked. The coxa bracket's case screws have 4 mm of bracket under their heads (R65): see its assembly
  step for the length check.
- **The torsion model** is checked against textbook sections, not against a printed part. A sideways push on the
  first printed leg (a luggage scale at the foot, a dial gauge) would confirm the 2 mm under LC2.
- **Not analysed:** the coxa leads' slack loops, which hang free between their zip ties (no fan over them since
  2026-12-04): whether one can drop into a bracket's arm as the leg swings (their room is only kept free); and the
  strength of the body's cradle cheeks.
  The coxa bracket's is a one-off study's (R65), not a build check.
- **The stowed wrist flex** holds 0.207 N·m in the CAD's statics, 85 % of its stow cap of 0.243 N·m (0.209 N·m, 86 %,
  while the robot walks in the sim; 82 % with the camera at 20°: the 30° look costs it).
- **The stowed elbow in the sim** carries about 0.118 N·m, 49 % of its stow cap, where the CAD's statics give 0. The
  sim's contact is soft, so the forearm sinks about 0.25° into the pad.
- **The rest pad and the shoulder lift:** above a lift of 65° (`ARM_REST_LIFT_MAX_DEG`) a pad comes within 2 mm of
  the shoulder, and from 91° it touches it. No pick goes above 61.4°. A software limit on the lift is your call.
- **The robot's CoM** with the arm stowed is at x +17.3 mm, and the tripod's stability margin is 106.7 mm (108.6 mm
  before the pan turntable, 108.2 mm before the Jetson's case, 107.7 mm at the −70° stow, 120 mm with the arm's
  earlier stow and gripper). The battery rail can't bring the CoM back to the centre: that would need the battery at
  x −170.2 mm, past the rail's end.
- **The camera's plug and cable** aren't in its mass, and the right-angle plug's size (`CAMERA_PLUG_RA`) is an
  estimate: measure the one you buy.

## MuJoCo

- The sim builds its own model and takes its masses from `cad/out/mass_properties.json`.
- For the CAD itself in MuJoCo, load **`cad/urdf/hexapod_cad.xml`**, not the URDF beside it: the base and coxa
  contacts, and the base and arm shoulder's, are excluded only in the MJCF (R44). The build writes both.
- **The arm in them** (spec D9), named as the sim names it: `base_link` carries the pan turntable unit's fixed half
  (the housing, the carrier, the horn adapter, the lower disc, the keeper, the bearings' outer rings and the pan
  servo); then the SO-101's links `arm_<link>` on their joints `arm_<joint>`, in the official frames, with
  the inertials of the stock links as printed and the pan's ±104°. The shoulder's link carries the new bracket and the
  unit's turning half, its inertial built from its parts (`SHOULDER_INERTIAL`). Our gripper's
  three links (the palm's, jaw A's and jaw B's) carry inertials measured from its parts. The camera's is added to
  the palm's link, and the rest pad's to the upper arm's.
  - `arm_jaw_b`, jaw B's link, turns on a joint of its own that mimics the gripper's at −1 (in the MJCF, a joint
    equality).
  - `arm_tool` is a frame without mass at the tool point, on the jaws' mirror plane, 10.8 mm back from the
    fingertips.
  - `wrist_cam` is a frame without mass at the camera's colour lens, its z axis along the view. The sim has a
    camera there, `arm_wrist_cam`.
  - The arm collides as the boxes fitted to its meshes (`ARM_COLLISION`), as in the sim. It is drawn with its meshes,
    copied into `cad/urdf/meshes/`, when they are in `cad/vendor/so101/assets/`, and with those boxes when they
    aren't.
- **The URDF row** checks that both models have the 25 joints (the legs' 18, the arm's 6 and jaw B's), no actuators
  and the CAD's mass with the arm (4912.7 g), and that the MJCF has no contact at qpos 0 and the three stances, the
  arm at 0 and stowed.

## Changing params.py

- **Derived values follow by themselves.** A value whose comment gives a formula is computed from it in
  `params.py`: for example `PITCH_HUB_D`, `PITCH_ARM_T`, `ARM_PAD_HALF`, `ARM_PAD_RIB_Y` and `BODY_FRONT_TAB_Y`
  (from the walls' table, `BODY_WALLS`), `BODY_WALL_BOSS_H`, `BUS_CABLE_W`, `BATT_RAIL_TRAVEL` and the
  yaw stack's heights. The part counts (`PART_COUNTS`) come from `LEG_NAMES`, and the screws and nuts from each
  part, so the print list and the BOM follow too.
- **Measured values are outputs stored as inputs.** When one stops holding, the row that guards it prints the value
  to set:

  | Value | Row |
  |---|---|
  | `BATT_REAR_LIMIT_X` (and with it `BATT_RAIL_TRAVEL`) | "battery rail travel and limits (R29)" (hard) |
  | `KNEE_MIN_AT_FEMUR_MIN` | "R27 boundary pose vs body" (the body sets it since R67), and "knee floor at the femur's floor (R27)" when the leg alone needs more |
  | `COMPONENT_POS` | "components don't overlap", "body parts only touch", "airflow over the Jetson" and "arm keep-out empty" list the placements whose comments' rules now give other values; "IMU near the centre" says where to move it |

  Other hand-set numbers (positions, sizes) are design calls: when one stops fitting, a hard row fails and names
  the part.
- **The Jetson case's `CASE_*` values marked "measured" come from your case's mesh** (`cad.jetson_case`; each comment
  names the function that measures it), and no build row re-measures them. After changing the case, its file or any
  `CASE_*` value, run the build (or `python -m cad.jetson_case`) to write the cover again, then its tests,
  `python -m pytest tests/cad/test_jetson_case.py`: they re-measure the mesh and fail on a constant that no longer
  matches. Without the mesh they skip.
- **Then rebuild:** run `python -m cad.build`. It regenerates `cad/out/mass_properties.json`, since its hash of
  `params.py` no longer matches. Set any measured value the table reports and build again. Commit `params.py`, the
  new mass file and the README together. Until the mass file is rebuilt, the sim warns that it is out of date.

## The mass file

`cad/out/mass_properties.json` is committed: the sim reads it, and it carries a hash of `params.py`. **Regenerate it
after any change to `params.py` or after adding vendor STEPs:** run the build, then commit the file. The build
rewrites it only when it is stale, or when its numbers changed and this machine has every vendor STEP it was written
with (R45), and the Jetson case's mesh if it was written with that, so repeated builds don't dirty git, and a clone
without them leaves it alone. The table's "mass_properties.json numbers vs this CAD" row says which bought parts came
from a STEP and which from a box, and whether the case's cover came from your mesh or its stand-in.
