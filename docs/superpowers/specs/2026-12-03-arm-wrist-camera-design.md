# Wrist camera: the Orbbec Gemini 336 on the Fin-Ray gripper

Status: approved by the user (2026-12-03); builder check done, its questions answered below.
Changed by: `2026-12-03-arm-twin-jaw-gripper-design.md`, its section "The wrist camera": both jaws now move,
the gripper body is our part (the palm), and the bracket bolts to the palm. Where the two differ, that section wins.
Amended by `2026-12-04-arm-stow-fold-design.md`:
- C4's ranking: the camera's pitch nearest 15° down, then the CoM. There is no lidar shadow.
- C6's remedies: the arm folds onto a rest pad, and the gripper gets lighter later.

Amended 2026-12-05 (see "Decisions, 2026-12-05" under Design): the camera moves to an SO-101-style raised mount on
the gripper's +y face (C2), the grasp view becomes the colour lens's quarter rule (C3), and the stow opens the jaws
(C4). Later that day the user moved the camera out to 65 mm and asked for a colour frame clear of the gripper with the
jaws open (M3, M8; ruling P17). The twin-jaw section was changed to match, so the two agree on these.
Builds on: `2026-12-02-arm-finray-gripper-design.md` (the Fin-Ray gripper, branch `arm-finray`). That spec also
lists "the arm camera" as a non-goal; this spec takes it on.

## Intent

The parts sheet lists an Orbbec Gemini 336 RGB-D camera for the arm, "covers grasping and looking ahead". The software
plan is YOLO detection, the Orbbec ROS 2 driver and MoveIt. The user decided:

- **The camera goes on the wrist**, so it sees what the jaws are about to grab and can guide them in.
- **While walking, the folded arm points the camera ahead** so it scans for trash.
- **The gripper opening and closing must not block the camera's view.**

Nothing on any branch mounts the camera today: the body top has only the arm pad and its 20 mm cable hole.

## Goals

- A printed bracket that holds the camera on the gripper, made from the Fin-Ray parts' existing features.
- A camera position and aim, measured against two view rules: the grasp view (C3) and the look-ahead view (C4).
- The camera's mass, collision shape and a simulated wrist camera in the sim and the URDF.
- The stow found again with the camera on, under D5's rules plus the look-ahead rule; the pick re-checked.
- The cable's route and length, in the BOM and the README.

## Non-goals

- Perception software, drivers and calibration (hand-eye calibration included).
- Changing the Fin-Ray parts. The user prints the designer's files as they are; the bracket uses what they have.
- A camera on the body or the arm base.
- A rest on the body for the folded arm (see Anti-goals and C6).

## Anti-goals

- **Never relax the pick zone, `ARM_ITEM_MASS_G` (150 g), the D5 stow rules or the torque caps** to make a check pass
  (the Fin-Ray spec's anti-goal 2 holds here). A hard failure stops the work, and the user gets the numbers.
- **No vendor file downloads without the user's yes** (Orbbec's STEP or drawing). Until then the camera is its
  datasheet box.
- **Nothing cut from the Fin-Ray 3MF is committed** (MakerWorld Exclusive License), renders included.

## Constraints

- The camera, from Orbbec's store and Seeed's wiki:
  - 90 × 25 × 30.7 mm (sources differ by about 0.7 mm on the 30.7), 99 g;
  - mounting: bottom 1 × 1/4-20 UNC (4.0 N·m max), back 2 × M3 45 mm apart (0.4 N·m max);
  - RGB field of view 86° × 55°, depth 90° × 65°;
  - depth from 0.10 m, best 0.26–3 m;
  - one USB 3.0 Type-C port for data and power (under 3 W); the box has a USB-A to USB-C cable. The Jetson's ports are
    USB-A.
- The gripper (gripper link frame, mm; measured on this branch):
  - the fingers point along −z; the fixed finger's ridged face is at x ≈ −14 (tool point (−14.14, 0.3, −102.78));
  - the wrist-roll axis is the frame's z axis, through its origin; the fixed fingertip is 109 mm from the origin;
  - the fixed jaw and its plates fill x −35.2..30, y −28..24, z −108.4..1;
  - the moving jaw turns about an axis along y through (20.2, 18.8, −23.4) and sweeps, from −16.5° to 100°,
    x −14.5..110.5, **y −24.1..23.9**, z −113.7..−9: everything it ever occupies stays within |y| ≤ 24.1.
- The fixed jaw's existing holes that could carry a bracket (measured as bores in its mesh, gripper frame):
  - two Ø3.2 mm holes through the +y side wall (y 20.5..24.0), at x 3.1 and −5.0, z −23.4;
  - the plate bolts' M3 clearance holes through both side walls, at x −31.2 and −19.2, z −43.9.
- D5 (stow) and D6 (pick) from the SO-101 arm spec, with the per-joint caps from `arm-grip-sts3250`.
- `params.py` stays stdlib-only, every number named with a comment, measured ones marked "measured"; regenerate
  `mass_properties.json` after each edit.

## Approaches

**Where on the wrist** (the user chose the wrist; this is where on it):

1. **Beside the fixed jaw, outside the moving jaw's sweep (chosen).** The moving jaw only ever moves within
   |y| ≤ 24.1 mm, so a camera beside the gripper at |y| > 28 mm is never in its path. Looking along the fingers, it sees
   the gap between them edge-on.
2. **Behind the fixed jaw (−x).** The moving jaw never swings there, but the fixed jaw's body (x −35..−14) stands
   between the camera and the gap, so the camera would see mostly the jaw. Rejected.
3. **On the moving-jaw side (+x).** The moving jaw swings through it, up to x 110 mm. Rejected by the user's rule.
4. **At the wrist end, above the gripper's servo.** The wrist link and the forearm fold there, and the jaw body blocks
   the gap. Rejected.

**How it joins the work:**

1. **Into `arm-finray`, before its Task 8 (chosen).** Task 8 searches for a new stow anyway; doing it once with the
   camera's mass, shape and look-ahead rule avoids a second search and a second re-measure. One session runs both: the
   Fin-Ray plan's Task 8 is held, this design's tasks go in before it, and the Fin-Ray Tasks 8–10 (stow and pick
   re-measure, BOM and docs, rebase onto `main`) then cover the camera too.
2. **A separate branch after `arm-finray` merges.** The stow and pick get re-measured twice.
3. **A parallel branch now.** It would conflict with `arm-finray` in `params.py`, `cad/arm.py` and the stow tests.

## Design

### C1. The camera as a part **(my call)**

- `VENDOR["gemini_336"]`: 99 g, its solid from Orbbec's STEP.
  - **Downloaded with the user's yes (2026-12-03):** `Gemini336_CAD_Files_V2.0.zip` (5,873,395 B, sha256
    `d507d80a…36f7`) from Orbbec's "Download CAD Files (Gemini 330 Series)" page. V2.0 is the housing without front rubber
    feet. It holds a 2D drawing (PDF, DWG) and `[3D][STP]Gemini 336 Asm with FOV_V2.0_20241107.stp` (19.7 MB, sha256
    `79ee563a…2051`), saved as `cad/vendor/gemini_336.step` (gitignored by `cad/vendor/*.step`); `MANIFEST.md` gets its
    row.
  - **What it shows** (STEP frame, mm; 20 solids, 89.5 × 25.0 × 30.7 mm housing):
    - the optical axis is +z; the front window is at z ≈ 12, the back at z −18.7;
    - the two depth imagers sit at x ±25 (50 mm baseline), the RGB camera at x ≈ +11, all on y 0;
    - the back's two M3 holes are 45 mm apart and **take only 3 mm of thread** (the drawing's max insertion depth);
    - the bottom's 1/4-20 takes 5 mm; two M2 holes beside the USB-C port are for a cable-lock clip;
    - **the USB-C port is on the +x end**, so the plug and its cable leave along the camera's 90 mm length. Since
      2026-12-05 a right-angle plug turns the cable at the plug, along the camera's back (C8, ruling P14).
  - The loader keeps the camera's solids and drops anything that is only a field-of-view marker, if the STEP's FOV
    geometry loads as solids or faces.
- `CAMERA_*` constants in `params.py` for its pose on the gripper (C2) and the view rules' numbers (C3, C4).

### C2. Position and the bracket

- **Side (the user's, 2026-12-05):** on the gripper's +y face, the side away from the gear band (on −y), like the
  LeRobot SO-101's wrist-camera mount. It rolls with the gripper.
  - The camera's 90 mm length runs across the jaws (along the closing axis, x), its 25 mm across (y).
  - Its two depth imagers are centred on the jaws' mirror plane; the colour (RGB) lens is then 11 mm off it.
  - Its lens looks along the fingers (−z), tilted down toward the fingertips (about the gripper's x) by a measured
    angle, 0–30° (expected about 20°).
- **Height (my call):** raised toward the wrist. The package's top (the camera, its plug's right-angle head and the
  bracket) sits at the wrist-flex axis's height in the gripper frame, measured from the model (61.1 mm).
  - Above that, the forearm swings past as the wrist flexes, and C5's roll clearance doesn't check it.
  - The cable leaves the head along the camera's back and runs on up past that height toward the wrist, as it must to
    reach the arm. Its first straight run is held by the clearances (C5), and C8's slack loop at the wrist flex covers
    its bending **(my call, 2026-12-05)**.
  - The search lowers the package from there until it clears the wrist link at every wrist-roll angle in the joint's
    range (−92° to 97° since the twin jaw).
- **Stand-off (the user's, 2026-12-05, ruling P17):** the camera's inner face 65 mm from the wrist-roll axis, along
  the gripper's y (`CAMERA_STANDOFF_Y`).
  - Why: there, with the jaws fully open, nothing of the gripper or the wrist shows in the colour lens's frame (M8,
    C3), the clear view the user asked for. The grasp view is also better than at 55 mm (Decisions, P17).
  - The cost: about 1 N·cm more on the wrist roll, from the camera sitting 10 mm further out.
  - It clears the wrist's roll by 26.5 mm, room for the bracket's screws and the cable.
  - Record: it was 55 mm first (my call), the spot the user was first shown and approved, clearing the roll by
    16.5 mm. There the open fingers and the gripper body still covered 1.2% and 2.1% of the colour frame.
  - Closer stand-offs clear the roll too (45 mm: 6.5 mm), but the fingers hide more of the item from the depth imagers.
- The item at the grasp is expected about 112 mm from the lens (measured at 65 mm and a 19° tilt; it was 104–108 mm at
  55 mm and 20°), past the 0.10 m depth minimum. The check reports the distance.
- The camera, its USB-C plug and the plug's cable stay within D5's |y| ≤ 60 mm in the stow, like the rest of the arm.
  The right-angle plug (C8) is what makes that possible, with the wrist rolled near ±90° in the stow (the camera above
  or below the gripper).
  - Measured at the stow's fold, the camera, the plug's head and the cable's first run reach a torso |y| of 48.3 and
    48.7 mm at rolls of +90° and −90°, and 44.9 mm at best (−87.5°). That was at the 55 mm stand-off; at 65 mm (P17)
    the best is 44.9 mm too.
  - With a straight plug and its bend they reached 66.5 mm at best, over every roll.
  - At pan 0 the lift, elbow and wrist flex don't change this: they all turn about axes along the body's y.
- **Which end the port faces:** the camera may be turned 180° about its optical axis so its USB-C end points toward
  the cable's route up the arm (the image is then upside down, which software rotates) **(my call)**.
- **The bracket** (PETG, the standard print class) **(my call, 2026-12-05)**: a printed part, built in the gripper
  link's frame. It has:
  - a plate on the camera's back face (the face toward the wrist), screwed into the camera's two back M3 holes. The M3
    screws are the plate plus at most 3 mm long, so they never bottom out in the camera's 3 mm threads;
  - a raised web or arm from the plate down to two M3 bosses on the palm's +y face, with the nuts in the bosses (the
    twin-jaw spec's G3).

  Its rules:
  - nothing above the package's top (the height above);
  - it hides no ray from any lens to the gap or the item (C3's rays);
  - it stays out of the colour lens's frame with the jaws fully open (M8, C3). Since P17 it reaches 65 mm out from the
    roll axis to the camera, not 55;
  - it clears both jaws by 3 mm at every degree, and the wrist at every roll (C5);
  - strength: under the camera's and its own weight at 5 g in any direction, the bending stress at the web's root stays
    within half of PETG's printed yield. The half covers loading across the layers, since the print orientation is the
    builder's.

  Screws and nuts from the parts sheet; the BOM lists them.

### C3. The grasp view (hard)

Rays are cast from the RGB lens and from both depth imagers (their centres, from C1). The item is the `ARM_ITEM_SIZE`
box at the grasp point, posed relative to the gripper as at each of the 25 pick poses **(my call)**.

The rules (the user's, 2026-12-05; they replace "blocks no ray"). No raised pose hides zero rays from any lens:
looking down along the fingers, they always hide a sliver.

- **The gap:** at every whole degree of the gripper's range where the fingers are apart (their faces at least 4 mm
  apart, one ray-grid step), the fingers hide at most a quarter of the colour lens's rays to the gap between them, from
  the tool point to 30 mm past the fingertips.
- **The item:** for each pick, at every whole degree from the opening where its item first fits between the jaws up to
  fully open, the fingers hide at most a quarter of the colour lens's rays to the item **(my call: each pick on its
  own, not pooled)**.
- **The grip:** unchanged. At the grip, the two fingers together block at most a quarter of the item rays **(my call
  on the quarter)**.
- **In view:** every gap point is inside every lens's field of view, at the degrees where the fingers are apart.
- **Reported, not pass/fail:** the depth imagers' hidden shares (gap and item, the worst degree and over all degrees),
  and each lens's item points outside its view.
- **Clear when open (the user's, 2026-12-05, M8; ruling P17):** with the jaws at the open end of the gripper's range
  (fully open, 96°; the stow's `open_gripper_deg()`), no ray from the colour lens meets:
  - the gripper body (the palm);
  - either finger, at the open end;
  - the wrist link, at any roll of the wrist's range (−92° to 97°), sampled every 10° and at both ends.

  The rays are a grid over the colour lens's whole field of view (86° × 55°), edges included, at most 0.5° apart
  (P18), each from just in front of the lens (C3's
  ray start) out to 2 m. The depth imagers' shares of their own frames are reported, not pass/fail. The search checks
  this after the clearances and before the grasp view, and the built bracket is held to it too (C2).

The camera's pose (its tilt and port, and a lower height if the roll clearance needs it) is the measured result that
passes. Among the poses that pass, the search takes, in order **(my call)**:
1. the fewest item points out of view, summed over the three lenses, at the picks;
2. then the smallest worst per-degree item share hidden from either depth imager;
3. then the smaller tilt;
4. then the port toward −x.

The check reports the item's distance from the lens at the grasp (expected about 112 mm at 65 mm, past the 0.10 m
minimum; reported, not a pass/fail rule).

### C4. The look-ahead view (hard, a new stow rule)

In the stowed pose:

- the gripper is fully open **(my call, 2026-12-05, answering the user)**. The camera rides on the gripper, so the
  wrist can't move the fingers out of its view, but opening the jaws does: at the first 55 mm stand-off the fingers
  covered 17.9% of the colour frame closed and 1.3% fully open (96°). At 65 mm, fully open, nothing of the gripper
  shows in the colour frame (M8, C3). The stow search tries the open gripper first and falls back to closed only if
  the open jaws break a stow rule; it reports which it took. The pick's approach opening (25°) is unchanged;
- the camera looks forward: its optical axis within 15° of the body's +x in plan view, pointing down;
- the ground ahead, from 0.5 m to 2.0 m past the front feet line and within ±0.3 m of the centreline, lies inside the RGB
  view and no part of the robot blocks a ray to it (the fingers may show elsewhere in the frame) **(my call on these
  numbers)**.
- The legs count in the same poses D5's stow clearance already uses (`stow_leg_poses`: the walk gait at every coxa
  angle) **(my call)**. If that leaves no stow, the search reports it with the looser reading (the walk stance alone)
  as an option for the user.

`stow_search` adds this to D5's rules. Among the poses that pass everything, it ranks as today: the smallest lidar
shadow, then the lowest CoM.

### C5. Clearances

- The camera and bracket clear the moving jaw by at least `ARM_STOW_CLEAR` (3 mm) at every degree of its range.
- At the picks: the camera and bracket touch nothing (D6: only the jaws may touch the ground).
- In the stow: D5's 3 mm clearance holds for them like the rest of the arm.

### C6. Masses and torques

- The gripper link's inertial adds the camera (its box, 99 g), the bracket (at its print class) and its screws, combined
  as in the Fin-Ray spec's F5.
- All D5 and D6 torque checks re-run with it. Picking is expected to pass (about 57 % of the sustained limit at the
  worst point, against 47 % without the camera; static estimate).
- Since P17 the camera sits 10 mm further out from the roll axis (65 mm, not 55): about 1 N·cm more on the wrist roll.
  The torque checks above measure it.
- The stow is the risk: at today's stow the elbow would need about 0.37 N·m against its 0.243 cap. If `stow_search`
  finds no pose that meets every rule, the work stops and the user gets the numbers and the options:
  - lighter PETG jaws (fewer walls; the Fin-Ray spec's F5 remedy);
  - a rest on the body that the folded arm sits on, which changes D5's "touch nothing" rule — the user's decision.

### C7. The sim and the URDF

- A collision box for the camera and bracket on the gripper link (`ARM_COLLISION`), covering their solids.
- A MuJoCo camera `wrist_cam` at the lens, along its optical axis, with the RGB vertical field of view (55°), so the sim
  renders what the robot sees. A test renders one frame from it.
- The URDF gets the camera as a fixed link with its mass, and a `wrist_cam` frame at the lens.

### C8. The cable

- USB-A to USB-C from the camera to the Jetson: along the arm's links with zip ties through existing holes or small
  printed clips, a slack loop at each joint sized for that joint's whole range, outside the turntable (the turntable
  design's fallback: the cable is too stiff for its coil chamber), then out of the arm base's rear onto the deck to a
  Jetson USB-A port, the way the pan servo's lead runs **(my call)**. The arm pad's 20 mm pass-through is covered by the
  arm base's flange on this branch, and the Jetson sits on the deck right behind the base.
- The BOM states the length needed, measured along that path plus the loops. If the boxed cable is too short, the BOM
  names a longer USB 3 A-to-C cable (an estimate to check; nothing is bought).
- **The camera takes a right-angle (90°) USB-C plug** (ruling P14) **(my call, 2026-12-05)**.
  - Its head sits in the +x end's notch and turns the cable along the camera's back (away from the lens, up toward
    the wrist). USB-C is reversible, so either 90° variant can be turned to face that way.
  - It is required, not an option. A straight plug and its bend reached 87.5 mm along the gripper's x, which put the
    camera outside D5's |y| ≤ 60 mm at every wrist roll in the stow (C2).
  - The check models the head and the cable's first straight run as part of the camera's collision shape. The cable
    bends up the arm above the camera, where the slack loops above cover it.
  - The BOM names a right-angle USB-C (USB 3) cable or adapter, its cable turned toward the camera's back. Its head
    must fit the +x end's notch: C1 measured that a 12 × 7 mm overmould meets the housing slightly, and a 5 mm thick
    one clears.

### C9. Checks and docs

- New rows in `--checks-only`: the grasp view (C3), the look-ahead view (C4, inside the stow rows), the camera
  clearances (C5); the existing arm rows re-run (stow, pick, torques, heaviest item, CoM margin, lidar shadow).
- Measured constants get re-measure tests whose failure messages name the constant.
- BOM: the bracket, its screws, the cable. The README's arm section: the camera, its view rules and the cable.
- The decisions doc records the calls marked here as mine.

### Decisions, 2026-12-05 (the raised mount)

**Why.** The pose search's first measurements found that the camera "beside the jaws" can't pass C3:
- one depth imager sits 36 mm off the jaws' mirror plane and looks across a finger;
- the item at the grasp is 20–42 mm from the lens, so no lens's view holds it.

**The user's words:**
- "it should be placed back of the wrist and elevated and slightly angled like lerobot so-101 camera mount";
- shown the measured options, they chose the two depth lenses centred over the colour lens centred ("your pick"), with
  the quarter rule below;
- then: "can't the wrist it retract its gripper so that it doesn't get in the way of the camera while it's not
  grabbing items?". The camera rides on the gripper, so the wrist can't move the fingers out of its frame, but opening
  the jaws does. That became the open stow (M7).

**The decisions.** They are labelled M1–M8 so they don't clash with the SO-101 arm spec's D1–D10.
- **M1 (the user's):** the +y face, raised, the depth pair centred, tilted toward the fingertips, rolling with the
  gripper (C2).
- **M2 (my call):** the package's top at the wrist-flex axis's height, lowered only if the roll clearance needs it
  (C2).
- **M3 (the user's, ruling P17):** the inner face 65 mm from the roll axis (C2). It was 55 mm (my call) until the
  user chose 65 later the same day.
- **M4 (the user's):** the colour lens's quarter rule, each pick on its own; the depth imagers reported (C3).
- **M5 (my call):** the search's ranking among the passing poses (C3).
- **M6 (my call):** the bracket, its plate, web, bosses and rules, the 5 g strength rule included (C2).
- **M7 (my call, answering the user):** the stow opens the jaws, closed only as a fallback (C4).
- **M8 (the user's, ruling P17):** clear when open. With the jaws fully open, the gripper body, the fingers and the
  wrist stay out of the colour lens's frame (C3).

**Measured** (the controller's spikes on the real meshes, at the first 55 mm stand-off; a record, see P17 below for
65 mm). The pose is side +y (the gear band is on −y) and the port
toward −x. The camera's origin, the depth imagers' midpoint, is on the tool point's x. The inner face is 55 mm off the
roll axis, and the package's top is at the wrist-flex axis (61.1 mm):
- Roll clearance 16.5 mm (at a 45 mm stand-off: 6.5; at 50: 11.5). Jaw clearance 41–44 mm.
- Tilt 20°: the whole item lies in all three lenses' views at the grasp, 104–108 mm from the lens. At tilt 10° part of
  it is out of view, about 95 mm away.
- The share of rays the fingers hide at tilt 20°, the worst degree (picks pooled):
  - colour lens: gap 11.6%, item 12.0%;
  - depth imagers: gap 36% and 26%, item 15% and 15%.
- Over all degrees: colour item 0.55%; depth 4.5% and 1.4%.
- Each pick on its own, the worst degree:

  | tilt | colour item | depth items | where |
  |---|---|---|---|
  | 15° | 10.7% | 15.3%, 14.7% | pick 2 at its fit, 16° |
  | 20° | 12.0% | 15.3%, 14.7% | pick 2 at its fit, 16° |
  | 25° | 12.0% | 16.7%, 15.3% | pick 2 at its fit, 16° |

  The worst gap shares are 11.6% (colour), 36.2% and 26.1% (depth) at all three tilts. The colour share stays under a
  quarter for each pick, so M4 reads each pick on its own.
- The colour lens centred instead (the option not taken): colour gap 6.5% and item 10%; depth items 24% and 11%; the
  far imager's 9.3% over all degrees.
- Side −y is bad: the gear band blocks rays to the item from a high camera.
- No raised pose hides zero rays from any lens: looking down along the fingers, they always hide a sliver.
- The fingers' share of each lens's whole frame (1° grid, 2 m rays):
  - colour lens: closed 17.9%, 20° open 15.3%, 45° 12.3%, 70° 6.6%, fully open (96°) 1.3% (3.4% with the palm);
  - depth imagers: 17–18% closed, 3.6–5.9% fully open.

**What changed from "beside the jaws":**
- The side is fixed at +y; it was the search's pick of the two.
- The height was "as far toward the wrist as the roll allows", searched down from the gripper link's top. It is now
  the package's top at the wrist-flex axis.
- The stand-off was a 4 mm gap off the widest gripper part. It is now 65 mm from the roll axis (55 mm until P17).
- The depth pair is on the mirror plane, not the colour lens.
- The rule that no finger blocks any ray to the gap or the item is now the colour lens's quarter. The depth imagers'
  shares are reported.
- The item was expected under the depth minimum (75–80 mm). It is now about 112 mm away, past it (105 mm at 55).
- The bracket is raised on a web to the palm's bosses, and has a strength rule.
- The stow opens the jaws.
- With the jaws open, the colour frame must be clear of the gripper and the wrist (M8).
- Approaches, "Where on the wrist": approach 1 ("beside the fixed jaw") is no longer the choice; M1's raised mount on
  the +y face replaces it. That section stays as it was written.
- "Left to the builder": the camera's side and the height rule are now fixed (M1, M2). The search measures the tilt,
  the port, and a lower height only if the roll needs it.

**Later the same day: the right-angle plug (ruling P14).** At the 55 mm stand-off, the straight plug and its bend
kept the camera outside D5's |y| ≤ 60 mm at every wrist roll in the stow (66.5 mm at best). A right-angle plug turns
the cable along the camera's back. The camera, the head and the cable's first run then reach 44.9 mm at best, and
48.3–48.7 mm at rolls of ±90° (C2, C8).
- With the head in place of the straight plug and its bend, the height rule (M2) puts the camera 1.7 mm higher.
- The head and the cable's first run keep the roll clearance at 16.5 mm and the jaw clearance at 42.5 mm.
- M2's top leaves the cable's run out (C2). Counted in, its 30 mm would put the camera 25.2 mm lower, the item about
  84 mm from the lens and partly out of every lens's view.

**Later still: 65 mm and a clear frame when open (ruling P17).** The user asked: "is there a spot we can put the
camera where it won't see the wrist or jaw when retracted? So that the camera gets a clear view when it needs to
unobstructed". The controller measured each lens's whole frame with the jaws fully open (96°), on a 1° grid with 2 m
rays. The shares covered, fingers / gripper body:
- The wrist link is in no lens's view at any spot or roll.
- At 55 mm and tilt 19°: colour 1.2% / 2.1%; depth 5.9% / 5.5% and 3.7% / 6.1%.
- At 65 mm and tilt 19°: colour 0 / 0; depth 0.6% / 0.8% and 0.4% / 1.1%. All three lenses are clear up to tilt 16°.
  At tilt 24° the colour frame is 1.2% / 2.2%.
- At 75 mm all three lenses are clear up to tilt 19°.

The grasp view under C3's rules:
- 65 mm, tilt 19° passes:
  - colour gap hidden 0.087, item 0.093; depth item 0.113 and 0.157; grip 0.120;
  - 272 of 3750 colour item points out of view, none for the depth imagers;
  - the item 112 mm from the lens; roll clearance 26.5 mm; stow band 44.9 mm.
- 75 mm, tilt 19° passes: colour item 0.080, grip 0.085, 772 colour item points out of view.
- Staying at 55 mm with a tilt of 8° or less clears the frame, but the item is then 94 mm away and 1430 colour item
  points are out of view. Rejected.

The user chose 65 mm ("Yes, 65 mm") and the rule (M3, M8). It costs about 1 N·cm more on the wrist roll.

## Left to the builder

- The bracket's exact shape and which of the C2 attachments it uses, read from the parts.
- The camera's side, height and tilt: the measured pose that passes C3 and C5.
- The cable's clip points and loop sizes.
- Reading the camera's lenses, holes and port from Orbbec's CAD (C1), or estimating them if there is no download.
