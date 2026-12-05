# Hexapod CAD

A build123d model of the hexapod's printed parts: six legs (coxa bracket, femur and its belly plate, a two-piece
tibia, TPU foot cap), a body of two PETG plates with a battery rail, an electronics deck and a lidar mast, and a
two-part base (`arm_base` and `arm_base_collar`) that holds a LeRobot SO-101 arm on the top plate's arm pad. Every
number lives in [`params.py`](params.py), which the MuJoCo sim in [`hexapod/`](../hexapod) imports too, so the CAD
and the sim share one geometry. The build checks the design, writes a STEP file per part to print, and writes the
masses the sim walks on.

Every design decision and its trade-off is listed in
[the decisions summary](../docs/superpowers/specs/2026-11-26-hexapod-cad-decisions.md). The design itself is in
[the CAD spec](../docs/superpowers/specs/2026-11-24-hexapod-cad-design.md), and the arm's in
[the SO-101 arm spec](../docs/superpowers/specs/2026-12-02-so101-arm-design.md).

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
`cad/vendor/so101/so101_new_calib.xml`, which gives its links, joints and masses. Without the STEPs, five of the arm's
hard rows fail, each saying what is missing and the command, so the build stops after the checks. Without the meshes,
the URDF draws the arm as its collision boxes. The build's first lines say which it found (`so101:`).

```powershell
pip install -r requirements.txt -r requirements-cad.txt
python -m cad.build
```

Python 3.13, build123d 0.13.0 and MuJoCo. The build takes about 15 minutes, most of it the checks. It:

1. builds every part and says, for each bought part, whether it used the vendor STEP or a datasheet box, and what
   it has of the SO-101's files;
2. runs every check (`cad/checks.py`);
3. writes one STEP per printed part in its print pose, `cad/out/step/<part>_x<count>.step`, and the whole robot at
   the walking stance with the arm stowed, `cad/out/step/hexapod_walk.step`;
4. writes the mass report, `cad/out/mass_report.md`, and refreshes `cad/out/mass_properties.json` if the CAD changed
   (see [The mass file](#the-mass-file));
5. lists the URDF and MuJoCo model, with the arm, that the checks wrote into `cad/urdf/` (see [MuJoCo](#mujoco));
6. renders the robot, its arm stowed, and each part as printed into `cad/out/renders/`;
7. rewrites the [bill of materials](#bill-of-materials) below.

It ends with a PASS/FAIL table. **Hard** rows must pass; the others report a number. If a hard check fails, the
build names it (the row names the part), stops after the checks and exits with 1, writing nothing but the URDF and
MJCF the URDF row wrote into `cad/urdf/`. A part that can't be built, or a check that raises, is a failing hard row
too ("checks ran: ..." names the check and the error). Print only from a build that ends `build PASS`. Three
reported rows read FAIL today and don't stop anything: the battery's travel against the first 60 mm target, the
ground clearance in the low stance, and the arm's pan servo plugs against its shoulder, which rest on an unmeasured
plug size (see [The arm](#the-arm)).

`python -m cad.build --checks-only` runs the checks and stops: it writes only what the checks write, the URDF and MJCF
in `cad/urdf/`. `python -m cad.checks` prints the same table on its own (and writes the same). Each module also has
its own command: `python -m cad.render cad.parts.femur` (one part, five views), `python -m cad.leg`,
`python -m cad.body`, `python -m cad.assembly` and `python -m cad.urdf`. The CAD tests are `python -m pytest
tests/cad`; they skip when build123d isn't installed.

Everything in `cad/out/` and `cad/urdf/` is generated and kept out of git, except `cad/out/mass_properties.json`.

## Vendor files

Bought parts come from their vendor STEP files in `cad/vendor/`, which git doesn't carry. The list, with sources and
what each is waiting for, is in [`vendor/MANIFEST.md`](vendor/MANIFEST.md). Until a STEP is there, the build uses a
datasheet box of the same size and mass and says so: in its first lines, in the *Model* column of the bought parts
below, and in the mass report. After adding a STEP, set its alignment in `VENDOR` (`params.py`) as the manifest
says, run the build, and commit the mass file it rewrites. The SO-101's files are fetched by a command instead,
`python -m cad.vendor_fetch so101` (see [Build](#build)); they don't change the mass file, which takes the arm's
masses from its official model.

A missing STEP changes more than the masses and the model when printed parts are trimmed to it
(`STEP_SHAPED_PRINTS` in `cad/vendor_parts.py`). Today that is the STS3215's: see [Build](#build). A STEP that
loads as several solids is fused into one (or its largest is taken), and one with no solid of positive volume is
ignored for the box; the build warns, naming the file.

## Printing

- **Files.** Slice the STEP files in `cad/out/step/` as they lie: each part is already in its print pose, its flat
  face on the bed. There are no STL files to print from.
- **Materials.** PETG for every part except the six foot caps, which are TPU.
- **Settings.** Each part has a print class with its walls and infill (`PRINT_SETTINGS`), listed in the table
  below: the legs 5 walls and 40 % infill, the frame parts 3 walls and 20 %, the feet 3 walls and 15 %. The mass
  model assumes 0.42 mm lines. These settings set the masses the sim uses, so print with them.
- **Print the legs with their 5 walls.** The strength checks count only the walls' skin (5 × 0.42 mm), and every
  figure here, the masses included, is for 5 walls. With bar A (R64) the strength rows also pass at 4 walls, with
  less margin (the femur's LC2 peak 11.5 MPa of 15.7, the tibia's LC3 5.1 of 9.3; at 3 walls 12.2 and 6.2), but the
  stiffness and the sim's masses would change. Before the bar, at 4 walls the femur's neck read 32.6 MPa at LC3,
  over the 31.3 allowed (measured at ff186a8).
- **The arm base:** `arm_base` × 1 and `arm_base_collar` × 1, PETG at the frame settings. The base prints on its
  flange, the collar on its underside. The rest of the SO-101 is printed or bought as its kit, but not its stock
  base.
- **No supports.** Every part is posed to print without supports. Holes lying along the bed, 6 mm and up, have a
  teardrop roof. What is left is bridges and short overhangs; the longest bridge is the coxa bracket's, about
  26 mm across its servo pocket.
- **Print one tibia shank first.** Its lattice's diagonals on the idler face (up in the print) are flat bridges of
  up to 16.9 mm, at the 17 mm the new parts allow (`PRINT_BRIDGE_MAX`). Check that they print clean before you
  print the other five.
- **Print one coxa bracket first,** fit its servos and femur, and lever the femur hard by hand up, down and
  sideways; look for whitening or a crack at the inside corner under the top arm before printing the other five.
  That corner is the bracket's weakest spot, filleted (R65) but still short of the margins the legs' other parts
  have, and no build row checks the bracket's strength.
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

Each STEP in `cad/out/step/` holds one part in its print pose: slice it as it lies.

| Part | Count | Material | Print settings | Size as printed (mm) | Mass each (g) | STEP |
|---|---|---|---|---|---|---|
| femur | 6 | PETG | 5 walls, 40% infill | 154.0 x 63.2 x 34.0 | 99.7 | `femur_x6.step` |
| coxa_bracket | 6 | PETG | 5 walls, 40% infill | 106.0 x 63.2 x 50.0 | 77.6 | `coxa_bracket_x6.step` |
| tibia | 6 | PETG | 5 walls, 40% infill | 102.6 x 65.2 x 24.0 | 38.4 | `tibia_x6.step` |
| tibia_shank | 6 | PETG | 5 walls, 40% infill | 34.1 x 95.2 x 26.1 | 23.3 | `tibia_shank_x6.step` |
| foot_cap | 6 | TPU | 3 walls, 15% infill | 24.0 x 24.0 x 28.0 | 5.7 | `foot_cap_x6.step` |
| belly_plate | 6 | PETG | 5 walls, 40% infill | 31.5 x 45.9 x 3.7 | 4.5 | `belly_plate_x6.step` |
| body_bottom | 1 | PETG | 3 walls, 20% infill | 249.0 x 249.0 x 8.0 | 210.7 | `body_bottom_x1.step` |
| body_top | 1 | PETG | 3 walls, 20% infill | 245.5 x 249.0 x 12.0 | 133.1 | `body_top_x1.step` |
| body_spacer | 6 | PETG | 3 walls, 20% infill | 36.0 x 36.0 x 10.0 | 9.3 | `body_spacer_x6.step` |
| body_servo_pad | 6 | PETG | 3 walls, 20% infill | 10.5 x 31.0 x 5.1 | 1.9 | `body_servo_pad_x6.step` |
| battery_rail | 1 | PETG | 3 walls, 20% infill | 75.0 x 100.0 x 19.0 | 20.8 | `battery_rail_x1.step` |
| battery_latch | 1 | PETG | 3 walls, 20% infill | 24.9 x 9.4 x 6.0 | 1.5 | `battery_latch_x1.step` |
| battery_cap | 2 | PETG | 3 walls, 20% infill | 7.6 x 109.6 x 55.6 | 17.6 | `battery_cap_x2.step` |
| deck | 1 | PETG | 3 walls, 20% infill | 180.0 x 180.0 x 32.0 | 56.2 | `deck_x1.step` |
| lidar_mast | 1 | PETG | 3 walls, 20% infill | 73.0 x 44.0 x 45.7 | 31.5 | `lidar_mast_x1.step` |
| arm_base | 1 | PETG | 3 walls, 20% infill | 66.0 x 52.0 x 28.2 | 23.2 | `arm_base_x1.step` |
| arm_base_collar | 1 | PETG | 3 walls, 20% infill | 53.7 x 44.6 x 18.0 | 12.8 | `arm_base_collar_x1.step` |

Filament for one robot, from the mass model: 2053 g of PETG, 34 g of TPU (add some for brims and purging).

### Fasteners

M3 only: socket head cap screws (ISO 4762, 5.5 mm head) and hex nuts (ISO 4032, 2.4 mm), and plain washers (ISO 7089) and heat-set inserts where listed. Lengths are the stocked ones (`M3_LENGTHS`) that span each joint.

| Item | Count | Goes in |
|---|---|---|
| M3 x 6 | 6 | belly_plate 6 |
| M3 x 8 | 12 | body_spacer 12 |
| M3 x 10 | 46 | femur 6, coxa_bracket 6, tibia_shank 6, body_bottom 8, body_spacer 12, battery_rail 4, lidar_mast 4 |
| M3 x 12 | 5 | battery_latch 1, arm_base 4 |
| M3 x 16 | 12 | tibia 12 |
| M3 x 35 | 6 | deck 4, arm_base 2 |
| M3 hex nut | 81 | femur 6, coxa_bracket 6, tibia_shank 18, body_bottom 8, body_top 8, body_spacer 24, battery_rail 5, lidar_mast 4, arm_base 2 |
| M3 washer | 12 | tibia 12 |
| M3 heat-set insert, OD 5 x 4 mm | 6 | femur 6 |

Arm mount: 4 of those nuts sit in the pockets under the top plate's arm pad (`body_top`), for `arm_base`'s 4 screws down through its flange. `arm_base_collar`'s 2 through-bolts go down `arm_base`'s side walls into its 2 nuts.

Not listed: the servos' own horn and case screws (they come with the servos), the bus leads, zip ties, wiring, medium threadlocker.

### Bearings

| Item | Count | Goes in |
|---|---|---|
| 623 ball bearing (3 x 10 x 4) | 18 | femur 6, coxa_bracket 6, tibia 6 |

### Bought parts

Counted as the CAD places them. *Model* is what this build used: a vendor STEP, or the datasheet box that stands in until it arrives (`cad/vendor/MANIFEST.md`).

| Part | Count | Mass each (g) | Model | Numbers from |
|---|---|---|---|---|
| sts3215 | 13 (12 + the arm's pan servo, in `arm_base`; the SO-101 kit supplies all six of the arm's servos) | 55 | STEP STS3215_03a.step | datasheet 45.2 x 24.7 x 35, 55 g; geometry from the SO-ARM100 STEP |
| sts3250 | 6 | 74.5 | datasheet box: no STEP | placeholder from STS3215, unverified; retailer 45.22 x 24.72 x 35, 74.5 g |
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
| so101 | 1 | 485 | official meshes in the URDF; official STEPs in the checks, STEP and renders | TheRobotStudio SO-ARM100, `so101_new_calib.xml`: the SO-101 follower arm kit; the mass is its links' (official inertials), its stock base unused (`arm_base` replaces it) |
<!-- BOM:END -->

The XT60 count is the pack's plug and the body's socket. The *so101* row is the SO-101 follower arm, bought as its
kit and built as its own guide says, less its stock base: `arm_base` and `arm_base_collar` replace it. The kit brings
the arm's six STS3215s, so the 13th STS3215 above, the arm's pan servo, is one of them; it also brings the arm's own
screws and leads. The arm's servo adapter, a second Waveshare board in the room the deck keeps for it over the first,
isn't counted yet (see [Electronics](#electronics)).

## Assembly

You need a 2.5 mm hex key for the M3 socket head screws (a short L key for the tibia's joint bolts), zip ties, tape,
medium (blue) threadlocker, and a soldering iron with an M3 insert tip for the femurs' heat-set inserts.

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
   - The case screws carry the servo's reaction here (R65), so their holes are snug (2.2 mm) and each head has 4 mm
     of bracket under it, 1 mm more than elsewhere. Check each screw still bites about 3 mm into the servo's case;
     if not, use M2 self-tappers 1 mm longer. Each should turn freely in the bracket's hole and pull its head down:
     if one threads into the bracket instead, open that hole with a 2.2 mm drill.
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
     of medium threadlocker on each bolt's thread (not on the plastic): PETG creeps under a bolt's preload. The
     slots take a plain 2.4 mm nut; a nyloc nut is too tall for them.

   A short 2.5 mm L key reaches the bolts, its short arm out the open back. Tighten each snug, then stop: an M3
   driven hard crushes the PETG round its nut's slot, and the threadlocker, not the torque, keeps it from backing off.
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
   - Tighten it snug, then stop. Driven hard, it can turn the insert in its 2.1 mm wall of PETG or crush the ear.
10. **Hip.** The femur slides onto the bracket, level, then the joint order above. The knee lead between the
    bracket's tie and the femur's first tie is the hip's slack loop: leave it free.

**After the first hour of walking,** re-check each leg's two joint bolts and its belly plate's screw.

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
   corner legs' through the openings on the side strips. Under the plate, each hip has a cradle: two cheeks that
   hang either side of the coxa servo's output end, a crush rib on each. They slide down over the housing's flat
   sides as the plate goes on, so press it down evenly. Bolt it to the walls from above, twelve M3 × 8, and fit each
   servo's two far-end top case screws.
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

Build the arm from its kit as TheRobotStudio's guide says, all but its stock base (`Base_SO101` and
`Base_motor_holder_SO101`): `arm_base` and `arm_base_collar` take their place and hold its pan servo, the arm's
`shoulder_pan` STS3215.

**Before you start:** give the arm's six servos IDs 1–6 in joint order: `shoulder_pan` 1, `shoulder_lift` 2,
`elbow_flex` 3, `wrist_flex` 4, `wrist_roll` 5, `gripper` 6, the order of the sim's arm actuators (18–23). They are on
a bus of their own (see [Electronics](#electronics)), so their IDs 1–6 don't clash with the legs' 1–18 (which also start at 1).

1. **Pan servo into the base.** Plug the arm's bus lead (from the second servo adapter) into either of the pan
   servo's connectors, on its underside, and lay the lead into the slot along the middle of `arm_base`'s tower, out
   of its rear face. Stand the servo on the tower, output shaft up and its far end to the rear, so it closes the
   slot's top. Fit its two far-end bottom case screws (supplied) up through the flange's underside into its case:
   their heads sit in counterbores under the seat. These hold the servo; the collar keeps its output end from
   rocking. The other connector takes the stock arm's lead up to `shoulder_lift`.
2. **Collar.** Slide `arm_base`'s two nuts into the slots in its side walls from the channels in its rear face.
   Lower `arm_base_collar` over the servo's output end and fit its two M3 × 35 through-bolts down the side walls into
   the nuts. After the first print, rock the pan servo in the base and collar by hand. The collar's pocket has
   0.5 mm a side of play (`SERVO_CLEAR`), which is about 5 mm at the gripper (spec D2). If the servo moves, shim it
   or reprint the collar tighter.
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
  the 60 mm first asked for. It is enough for the SO-101: with the arm stowed, the battery at x −63.8 mm, inside the
  rail's −86 to −52, would centre the CoM (the "CoM: arm_battery_rearmost" row).

## Joint ranges

- **Coxa ±42°** (`COXA_RANGE_DEG`, your call, R36). With a neighbour at its stride's end, legs would touch at 43.5°
  in the walk stance and at 43° in the tall one (in the low one, not before 45°). Never drive a coxa past its limit:
  set the limit in the servo too.
- **Femur −60° to +90°** from level.
- **Knee 28° to 160°** (included angle; R26). The one-piece tibia met the femur below about 27°; the two-piece one
  clears it down to about 17.5°, and the range is unchanged.
- **The coupled limit (R27):** with the femur at −60° the knee folds only to 34.5°, or the foot cap runs into the
  bracket's bearing arm under the yaw axis. It eases as the femur rises (32° at −55°, 29° at −50°) and is gone from
  about −48°. The sim's per-joint limits and the URDF can't express it; the gait keeps the femur above +16°.
- Angles: the knee here is the included angle, 90° plus the sim's tibia angle.
- **Arm pan ±104°** (`ARM_PAN_RANGE_DEG`, measured; the official ±110° narrowed): one degree more and the shoulder's
  bracket touches the pan servo's connector pins. Set it in the servo too, and see
  [The SO-101](#the-so-101) for the plugs. The arm's other joints keep their official ranges.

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
  servos as the legs' 12 V STS3215, and every arm torque figure here assumes it. If your kit's servos are the
  7.4 V STS3215, they give about 2/3 of that torque and need a 7.4 V rail of their own: don't put them on the 12 V
  one. With them, the stow's holding margin and the 150 g pick under [The arm](#the-arm) no longer hold.
- **Power:** the XT60 unplugs from below the robot; the fuse sits beside it on the floor; the kill switch is at the
  rear, on the deck's back edge.
- The ESP32 hangs under the deck, below the Jetson; the IMU sits on the floor near the centre; the lidar's lead runs
  down inside the mast.

## The arm

The SO-101's links, joints and masses are its official MuJoCo model's (`cad/so101.py` reads
`cad/vendor/so101/so101_new_calib.xml`); the checks use its official STEPs for its shape. Its stock base is
replaced by `arm_base` and `arm_base_collar`. The numbers below are the build's: hard rows must hold, the others
report. The sim's are from `hexapod/` (`python view.py --pick 300 0`, see the [root README](../README.md#the-arm)).

- **Base (D2).** The pan output is 54.2 mm over the pad (`ARM_BASE_PAN_Z`; the stock base's is 64.8), the lowest at
  which the shoulder's sweep clears the base's flange by 2 mm (`ARM_SWEEP_CLEAR`) over the pan's ±104°. The pan
  lead's route into the base clears the sweep by 2.4 mm. The arm and its base weigh 576 g: 485 g of SO-101 links
  and 91 g of base with its pan servo.
- **Stowed (D5):** `ARM_STOW_DEG` (0, −70, 45, −95, 0, −10)° (`shoulder_pan` to `gripper`), the gripper closed. The
  robot walks with it so.
  - It clears the body, deck, Jetson, mast and the legs over the walk gait by 8.0 mm (3 required).
  - Its foremost point is at x 157.5 mm, behind the front feet at 232.9, and it stays within |y| ≤ 35.5 mm (60
    allowed).
  - Holding it takes 0.239 N·m at `elbow_flex`, just inside the 25 % allowance (0.243 of the sustained 0.970).
  - The robot's CoM with it is at (1.73, 0.34, 48.36) mm at the walk stance, and the tripod's stability margin is
    120.3 mm (112.6 without the arm).
  - In the sim, at the tripod's top speed (0.16 m/s), the stowed arm's joints stay within 0.47° of the stow, and it
    touches nothing (measured before the leg redesign changed the legs' masses; not re-run since).
- **Pick (D6).** The zone is ground points at x 260–340 mm and y −60 to 60 mm (27–107 mm ahead of the front feet),
  at the walk stance with all six feet down.
  - All 25 points of a 5 × 5 grid over it are reachable, the tool point 20 mm over the ground and the gripper
    leaning at most 20° from straight down (30 allowed).
  - A 150 g item needs 0.918 N·m at worst, at `shoulder_lift`, of the STS3215's sustained 0.970 (0.890 in the sim,
    measured before the leg redesign).
    The heaviest item it can hold at the zone's far corners is 174 g.
  - The CoM stays 207 mm inside the six feet while picking (50 required), and the arm keeps 8 mm from the robot
    (2 required; only the jaws may touch the ground).
  - In the sim, the scripted pick lifts the item 79.6 mm; the body drifts 1.05 mm at most and tilts less than 0.1°
    (5 mm and 2° allowed). These were measured before the leg redesign changed the legs' masses, and not re-run since.
- **Lidar shadow (D4): reported, not solved.** The shoulder is in the lidar's scan plane in every arm pose, so the
  arm blocks 18.7° of the lidar's view straight ahead when stowed, and 19.3° at worst while picking. Keeping the scan
  plane clear would take a mast about 36 mm taller with the arm stowed stretched out forward, 340 mm ahead of the front
  feet, or a mast about 500 mm tall. The alternative is the lidar at the front of the body, ahead of the arm base,
  which moves the blind sector to the rear: a layout change, left for later.

## Strength and stiffness

- **Beam theory, not FEA** (`cad/stiffness.py`). The femur and the tibia are beams, each cut into sections that
  count only the printed skin (the walls); infill counts for nothing.
  - Each section bends both ways. Its twist comes from a stress-function (Prandtl) solve on its skin
    (`cad/torsion.py`); the femur's hip clevis and its beam twist as pairs of plates.
  - The tibia's lattice shank, between its two blocks, is taken from its chords' and diagonals' formulas instead,
    with a buckling check on its chords and on the diagonals of all four faces.
  - The femur's sections take the belly plate fused on over the span where it is held without play, x 84.5–106
    (R57).
- **Left out:** the bracket's and the servos' give (taken as rigid, but for the knee servo's housing below), shear
  except in the femur's truss web and the lattice, the TPU cap and the joints' play. The coxa bracket's strength and
  the body cradle's aren't modelled; the bracket's figures are a one-off study's (R65): its weakest spot, the inside
  corner under the horn arm, now filleted, holds about 1.7 times its walking load and 1.2 times the stall load
  across the layers, short of the 3 and 1.5 asked.
- **How the servos sit** (R60): crush ribs now grip each servo, where the old leg held it only by its far-end case
  screws. The knee servo sits between ribs under the femur's top flange and on the belly plate, the STS3250 on ribs
  in the bracket's pocket, and the coxa servo's output end in its cradle under the top plate. Of the three, only the
  knee servo's housing counts in the figures, and only where said below.
- **Three load cases** (`cad/loads.py`, R51), each at the walk and the low stance:
  - **LC1, standing and walking:** the heaviest foot's share of the robot's weight with the SO-101 stowed on it,
    × 2 for shock (`SHOCK_FACTOR`), or the brief's 33 N if that were larger: 39.0 N, straight down. The foot must
    deflect less than 1 mm (`DEFLECTION_MAX`, hard): 0.31 mm at walk, 0.28 low.
  - **LC2, bumpy ground:** LC1 plus 16.3 N sideways, twice the sim's peak. The stress must stay under the fatigue
    allowable (hard): the femur's peak is 11.3 MPa at walk and 10.7 low, of 15.7; the tibia's 2.2 and 2.1, of 4.7
    (across the layers, in its cheeks). The foot's sideways deflection has a 2 mm target (reported): 1.56 mm at
    walk, 1.67 low.
  - **LC3, the stall envelope:** both pitch servos at stall in all four sign pairs, plus the coxa's side-load cap
    (17.8 N walk, 16.3 N low). The stress must stay under the ultimate allowable (hard): the femur's peak is
    13.4 MPa at walk and 11.8 low, of 31.3; the tibia's 4.5, of 9.3. The lattice's chords and diagonals take at
    least 5.2 times their LC3 force × 1.5 before they buckle, and the shank joint's nuts bear 24.6 MPa, of 31.3.
  - **Allowables:** printed PETG's strength along the layers (47 MPa) or across them (14), ÷ 3 for LC2 and ÷ 1.5 for
    LC3.
- **The knee servo's housing in torsion** (R55). Gripped top and bottom by its crush ribs, the knee servo's housing
  helps close the femur's knee box against twisting. The model counts it as a tube of 2 mm walls at a shear modulus
  of 1000 MPa (`STS3215_HOUSING_WALL`, `STS3215_HOUSING_G`: both estimates).
  - The sideways figures above count it. Without it, if the ribs were loose, they are 5.56 mm at walk and 5.18 low.
    The old leg, with no housing counted, gave 6.40 / 5.67 on this model (spec: 6.07 / 5.38).
  - With the plate taken as fused only over its screw-held ear, they are 6.47 / 5.98 without the housing and
    1.60 / 1.70 with it (the "belly plate: LC2 sideways, fused over the ear only" row).
  - The strength rows never count the housing.
- **The femur's neck** (R59, which supersedes R43; R64). About 110 mm from the hip, where the knee hub's hole meets
  the bus-plug window, the femur is thinnest, and it carries the femur's peak stress in every case.
  - Bar A (your call, R64): the window is cut at its nominal 9 × 24 mm and a 3.5 mm bar (`FEMUR_PLUG_BAR_T`) closes
    it below, so the neck has a bottom chord. Under LC3 it reads 13.4 MPa at walk and 11.8 low, of 31.3 (×2.34 and
    ×2.65); before the bar it read 31.2 (×1.00). Under LC2, 11.3 and 10.7 of 15.7 (×1.39 and ×1.46), the femur's
    lowest margin.
  - The solver reads the twisting shear up to 20 % low on the femur's 2.1 mm skin (the neck study). With it raised
    20 %, the neck still passes: LC3 ×2.00, LC2 ×1.16 at walk.
  - The belly plate doesn't reach it. No fixing fits past x 110.5, where the plate's hub slot and the plug window
    leave no wall to fix it to.
  - The femur prints flat, so the bending runs along the layers, the strong way.
  - The hard LC3 row guards it: a change that weakens the neck fails the build, and a test pins the bar.
- **The belly plate's hold** (R58, reported). At the stall envelope, the knee box's twist pushes 22 N along each of
  the plate's edges. The lip's and the ear's ends carry it by bearing on the femur (18.1 MPa at worst, of 31.3). The
  two +x stops they bear on are thin walls, 1.5 and 2.3 mm: σ_eq 7.1 and 5.8 MPa, of 9.3 across the layers. The
  rebate's carries the ear's crush ribs' standing preload too, 43 N at full flow pressure (they crush 0.1 mm,
  `BELLY_EAR_CRUSH`, half the servos' ribs); since bar A it is the end of the bar under the plug window, which takes
  part of it. Were its root to take all of it, σ_eq 8.4. The screw's clamp alone would hold 20 N.

## Thin walls on purpose

The walls are at least 3 mm (`MIN_WALL`) except where a servo, a bearing or a fit sets them. Each is named in
`params.py` or in its part's docstring:

- **R15:** the spacer boss under each 623's inner race: 0.8 mm round the M3 hole (the race sets its size).
- **R16:** about 1.9 mm beside the case-screw holes where the pads are trimmed to the STS3215's bottom bump, and
  2.45 mm in the hub between the horn's centre-screw hole and its screw holes.
- **R20:** about 1.25 mm in the horn cheek between the centre-screw hole and the horn screws' counterbores
  (squeezed under the screw heads).
- **R24:** the nut slots' faces are 2.1 mm: the brief's 2 mm rule round nuts, not the 3 mm minimum.
- **Crush ribs (R60):** each is `CRUSH_RIB_W` (1 mm) across its root and crushed by design: the knee servo's, the
  STS3250's in the bracket, the coxa servo's in its cradle, and the four on the ends of the femur's rebate that hold
  the belly plate's ear.
- **The heat-set insert's skin:** 2.1 mm of femur either side of the insert's 5 mm outside (a boss on the arm's
  servo-side face gives the inner one), under the 3 mm minimum. It is the links' 5-wall skin.
- **Round the belly plate's seat** (R58), named in the femur's and the plate's docstrings:
  - 1.45 mm under the plate-side lower case screw's through-hole, where its pad is trimmed to the plate's top;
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

## Assumptions

- **Masses:** a printed part is a solid skin of its print class's walls (0.42 mm lines) round infill at the class's
  fraction, at PETG 1.27 or TPU 1.21 g/cm³. Bought parts weigh their `VENDOR` mass, spread through their STEP or box.
  The SO-101's links weigh what its official model says (their inertials, servos included); its base is ours.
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
  measurements arrive (R11). Every number is marked UNVERIFIED in `params.py`. The coxa bracket's windows and its
  crush ribs, and the femur's hip box, are drawn from it: they are final once it is measured.
- **Jetson Orin Nano:** a 100 × 79 × 60 mm box; its mass is an estimate; its hole pattern (`JETSON_HOLE_PITCH`) is the
  old Nano dev kit's. Check it before printing the deck.
- **LDROBOT D500:** a box; its scan height (`D500_SCAN_H`, 24 mm) and hole pattern are estimates.
- **Buck converters:** no part chosen; their boxes are envelopes.
- **The arm's pan servo plugs** (`BUS_PLUG`, the same unmeasured estimate as the legs'): they decide whether the
  pan's ±104° holds with its leads plugged in. Check by hand before powering ([The SO-101](#the-so-101)).
- **The arm's servos:** modelled as the legs' 12 V STS3215 (spec D3); see [Electronics](#electronics) for the
  7.4 V kit servos.
- **Estimated masses** in `VENDOR`: the Jetson, ESP32, servo adapter, both bucks, BNO085, kill switch, fuse and
  XT60. The servo adapter's ports, the IMU's holes and the bus plug and lead sizes are estimates too.
- **Supplied servo screws:** the horn screws are taken as M3 and the case screws as M2 self-tappers; their lengths
  aren't checked. The coxa bracket's case screws have 4 mm of bracket under their heads (R65): see its assembly
  step for the length check.
- **The torsion model** is checked against textbook sections, not against a printed part. A sideways push on the
  first printed leg (a luggage scale at the foot, a dial gauge) would confirm the 2 mm under LC2.
- **Not analysed:** the deck's rear overhang (about 89 mm, carrying the mast, the lidar and the kill switch), the
  coxa lead's slack loop at the front hips, which nothing holds in (its room is only kept free), and the strength of
  the body's cradle cheeks. The coxa bracket's is a one-off study's (R65), not a build check.

## MuJoCo

- The sim builds its own model and takes its masses from `cad/out/mass_properties.json`.
- For the CAD itself in MuJoCo, load **`cad/urdf/hexapod_cad.xml`**, not the URDF beside it: the base and coxa
  contacts, and the base and arm shoulder's, are excluded only in the MJCF (R44). The build writes both.
- **The arm in them** (spec D9), named as the sim names it: `base_link` carries the arm base (its two parts and the
  pan servo); then the SO-101's links `arm_<link>` on their joints `arm_<joint>`, in the official frames, with the
  official inertials and the pan's ±104°; and `arm_tool`, a frame without mass at the official gripperframe site,
  the tool point. The arm collides as the boxes fitted to its meshes (`ARM_COLLISION`), as in the sim. It is drawn
  with its official meshes, copied into `cad/urdf/meshes/`, when they are in `cad/vendor/so101/assets/`, and with
  those boxes when they aren't.
- **The URDF row** checks that both models have the 24 joints, no actuators and the CAD's mass with the arm
  (4908.8 g), and that the MJCF has no contact at qpos 0 and the three stances, the arm at 0 and stowed.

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
