# Wrist camera: the Orbbec Gemini 336 on the Fin-Ray gripper

Status: approved by the user (2026-12-03); builder check done, its questions answered below.
Changed by: `2026-12-03-arm-twin-jaw-gripper-design.md`, its section "The wrist camera": both jaws now move,
the gripper body is our part (the palm), and the bracket bolts to the palm. Where the two differ, that section wins.
Amended by `2026-12-04-arm-stow-fold-design.md`:
- C4's ranking: the camera's pitch nearest 15° down, then the CoM. There is no lidar shadow.
- C6's remedies: the arm folds onto a rest pad, and the gripper gets lighter later.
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
    - **the USB-C port is on the +x end**, so the plug and its cable leave along the camera's 90 mm length.
  - The loader keeps the camera's solids and drops anything that is only a field-of-view marker, if the STEP's FOV
    geometry loads as solids or faces.
- `CAMERA_*` constants in `params.py` for its pose on the gripper (C2) and the view rules' numbers (C3, C4).

### C2. Position and the bracket

- **Side:** beside the fixed jaw, on the side whose bracket clears the moving jaw (C5); the camera's 90 mm length along
  the closing axis (x), its 25 mm across (y), its lens facing along the fingers (−z), tilted toward the gap by a measured
  angle, 0–30°.
- **Height:** as far toward the wrist (+z) as clearing the wrist link at every wrist-roll angle allows (the full
  official roll range is kept; no joint limit changes) **(my call)**. The item will likely sit under the 0.10 m depth
  minimum at the grasp (an estimate puts it at 75–80 mm); the user accepted that the arm finishes the last stretch on the
  colour image. The check reports the distance.
- The camera, its USB-C plug and the plug's cable bend stay within D5's |y| ≤ 60 mm in the stow, like the rest of the
  arm.
- **Which end the port faces:** the camera may be turned 180° about its optical axis so its USB-C end points toward
  the cable's route up the arm (the image is then upside down, which software rotates) **(my call)**.
- **The bracket** (PETG, the standard print class): a printed part that fixes to the fixed jaw's existing features
  and takes the camera by its two back M3 holes (preferred) or its 1/4-20.
  - The M3 screws into the camera are the bracket's wall plus at most 3 mm long, so they never bottom out in its
    3 mm threads.
  - Preferred: the two Ø3.2 mm holes in the +y side wall, with longer screws, if they are through-holes the bracket can
    use; else the plate bolts' heads, with longer M3 bolts from the parts sheet's assortment (6–25 mm); else a clamp
    round the jaw body.
  - No drilling, cutting or reprinting of the Fin-Ray parts.
  - Screws and nuts from the parts sheet; the BOM lists them.

### C3. The grasp view (hard)

Rays are cast from the RGB lens and from both depth imagers (their centres, from C1). The item is the `ARM_ITEM_SIZE`
box at the grasp point, posed relative to the gripper as at each of the 25 pick poses **(my call)**.

- **The gap:** at every whole degree of the gripper's range (−16.5° to 100°) where the finger faces are apart, the
  moving jaw blocks no ray to the gap between them, from the tool point to 30 mm past the fingertips.
- **The item:** at every whole degree from the opening where the moving finger first touches the item box up to fully
  open (the angles at which the item fits between the jaws), the moving jaw blocks no ray to the item **(my call)**.
- The fixed jaw blocks at most a quarter of the rays to the item **(my call on the quarter)**.

The camera's pose (side, height, tilt) is the measured result that passes. The check reports the item's distance from
the lens at the grasp (expected near the 0.10 m minimum; reported, not a pass/fail rule).

### C4. The look-ahead view (hard, a new stow rule)

In the stowed pose:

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
- The plug leaves along the camera's length (C1), so the check models the plug and a bend at the USB-C end as part of
  the camera's collision shape. The BOM suggests a right-angle USB-C plug, which keeps that reach short (an option, not
  required).

### C9. Checks and docs

- New rows in `--checks-only`: the grasp view (C3), the look-ahead view (C4, inside the stow rows), the camera
  clearances (C5); the existing arm rows re-run (stow, pick, torques, heaviest item, CoM margin, lidar shadow).
- Measured constants get re-measure tests whose failure messages name the constant.
- BOM: the bracket, its screws, the cable. The README's arm section: the camera, its view rules and the cable.
- The decisions doc records the calls marked here as mine.

## Left to the builder

- The bracket's exact shape and which of the C2 attachments it uses, read from the parts.
- The camera's side, height and tilt: the measured pose that passes C3 and C5.
- The cable's clip points and loop sizes.
- Reading the camera's lenses, holes and port from Orbbec's CAD (C1), or estimating them if there is no download.
