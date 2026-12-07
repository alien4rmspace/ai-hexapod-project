# Claw gripper: our own TPU claws on the twin jaws

Status: the user asked for it on 2026-12-06 and said "Looks right" to the playback. Each design call marked **(my call)**
is mine, for the user to check. The user's own choices are quoted.
Builds on: `2026-12-03-arm-twin-jaw-gripper-design.md` (the gear-coupled jaws, kept) and replaces the Fin-Ray blades of
`2026-12-02-arm-finray-gripper-design.md`. Touches the re-measured numbers of `2026-12-03-arm-wrist-camera-design.md` and
`2026-12-04-arm-stow-fold-design.md`. Branch `arm-finray` after Task 10 (main merged in: 73d173c..30a5f74).

## Intent

The user: "also after merging, lets implement a lighter gripper. Instead of having two pairs of finray claws, why don't
we use the original so-101 grippers, but make them open and close from both sides instead of just one side of the
mandible moving". The twin jaws already open from both sides. The new part is what holds the item: in place of the four
Fin-Ray blades (two per jaw), one claw per jaw.

The user's choices along the way:
- "TPU pads", then "use SO-ARM101 Pro Flexible Gripper", then **"Draw our own claws"**: our own claws in the style of
  Seeed Studio's SO-ARM101 Pro Flexible Gripper. That is a curved TPU claw in the SO-101 jaw's outline, a shell with ribs
  inside, so it bends round what it holds.
- Both jaws keep moving through the gear pair.

Why lighter matters here:
- The gripper is the heaviest thing at the far end of the arm: 132.5 g today.
- The stowed wrist holds at 92 % of its stow cap while walking, the thinnest margin in the stow.
- With the arm stowed, the robot's centre of mass sits 16 mm forward (tripod margin 107.8 mm, against 113.7 without
  the arm).
- The far-corner pick's heaviest item fell to 415 g on main's STS3250 rating.

Every gram taken off the tip helps all four.

A side gain: the blades come from a MakerWorld file under an Exclusive License, which can't be committed, so a fresh
clone can't build them. Claws drawn in code build anywhere.

## Goals

- One TPU claw per jaw, drawn in code from params, jaw B's the mirror image of jaw A's. They ride on today's twin
  jaws: the gear pair, the pin, the palm and the jaws' hubs as built.
- A gripper lighter than today's, compared like for like (K6, hard).
- Every hard check passing on the new gripper, every measured number re-measured, nothing relaxed.
- No build or check path reads the Fin-Ray 3MF (K8).

## Non-goals

- Changing the gear pair, the pin, the palm, the camera mount, or the gripper servo.
- Buying Seeed's gripper (see Approaches).
- Simulating how the claw bends. The sim keeps rigid boxes for the fingers, as it does for the blades today (F8). The
  real test of the bend is a printed claw in the user's hand.
- Splitting `arm.py`, `twin_jaw.py` or `wrist_camera.py` (R46's split is its own piece of work).

## Anti-goals

- **Never relax the pick zone, `ARM_ITEM_MASS_G` (150 g), D5, the torque caps, the stow caps or the stow rules** to make
  a check pass. A hard failure on real geometry stops the work, and the user gets the numbers.
- **Not heavier.** If the drawn gripper doesn't come out lighter (K6), the work stops and the user gets the numbers.
- **No off-centre grip.** The claws must mirror each other, so the item still centres on the wrist's twist axis.
- **Nothing from the Fin-Ray 3MF in git**, as before. The user's local copies (`cad/vendor/finray/`, their Downloads)
  are left alone on disk.
- **No vendor downloads without the user's yes.** Nothing here needs one: the official SO-101 STEPs are already
  fetched.

## Constraints (measured on the merged branch, mm)

Frames: the gripper frame is the gripper link's. Each jaw's mesh frame has z along its hinge and −y toward the tip.
Jaw A's hinge is the servo shaft at (20.2, ·, −23.4); jaw B's is the pin, 2 × 20.7 along −x from it.

- **Today's fingers.**
  - Each is two Fin-Ray blades side by side. Across the gripper's y they span −13.6..13.4, so 27 mm wide.
  - Each blade's plate sits in an 11 mm slot of the jaw's carrier, held by two M3×20 screws. The screws tap into the
    carrier's centre rib; there are no nuts.
  - The carrier runs mesh z −21..21 (42 mm along the hinge) and from the hub cut (y −15) to about y −29.
- **Tips.**
  - At gripper 0, the blades' lowest point is z −113.375 (`twin_jaw.tip_z_mm`).
  - Their farthest point from the hinge is 90.33 mm (`TWIN_HOLD_LEVER` 90.4).
- **Grip point.**
  - The grip depth is 10.7 mm back from the tips (`FINRAY_GRIP_DEPTH`).
  - The tool point is `TWIN_TOOL_POS` (−0.5, −0.1, −102.68).
- **Angles.**
  - Range (−4.8, 96.0): closed where the blades meet, open where the palm stops jaw B's carrier.
  - Travel (−5, 100): what the gear sectors cover.
  - Wrist roll window (−92, 97).
- **Mass, walls-everywhere rule: 132.54 g.**
  - Palm 45.7, jaw A 20.4, jaw B 19.7.
  - Four blades 31.6.
  - Eight M3×20 12.8.
  - Pin stack 2.34.
- **Mass, R68 slicer rule.** The palm and jaws come to 38.3, 19.3 and 16.7, so the same gripper is about 120.8 g (R53).
- **Hold.** The margin is μτ / (L m g) = 22.1 at μ 1.0, τ 2.94 N·m (the sim's gripper cap) and L 90.4 mm. The least it
  may be is `TWIN_HOLD_MARGIN` 2.0.
- **The stock SO-101 moving jaw** (`Moving_Jaw_SO101.step`).
  - Solid: 20.7 cm³.
  - Mesh bbox: x −12.3..10, y −82..10, z −24..24.
  - Its finger reaches 82 mm from the hinge, 8 mm short of the blades.
- **Seeed's flexible gripper.**
  - $7.90, PLA + TPU.
  - Two claw fingers, each held by two countersunk M3×32 with nuts.
  - No CAD, weights or sizes published.

## Approaches

1. **Rigid PETG jaws in the stock SO-101 finger shape, with TPU pads.** Offered; the user first chose "TPU pads", then
   moved on.
   - Lightest: near 100 g.
   - But rigid fingers don't wrap round an item; the pads only add friction.
2. **Buy Seeed's SO-ARM101 Pro Flexible Gripper.**
   - (a) Mount its fingers on our gear-coupled jaws. That waits for the parts and their measurements.
   - (b) Fit it as Seeed intends. That brings back one fixed jaw and drops the both-sides motion.
   - Either way: no files, an unknown mass, and possibly not mirror-image fingers.
3. **Draw our own mirrored TPU ribbed claws in that style on the twin jaws.** Chosen by the user: "Draw our own claws".

Keeping the Fin-Ray blades is the status quo the user asked to leave.

## Design

### K1. The claws (the user's: own claws, Seeed's style, TPU, ribbed; the rest **my call**)

- **One claw per jaw.** Jaw B's is jaw A's mirrored, the same mirror that makes jaw B from jaw A (`twin_jaw.MIRROR`), so
  the claws meet on the mirror plane and the item centres there.
- **Side outline**, in the plane square to the hinge:
  - It follows the stock SO-101 moving jaw's finger: its back curve and its taper to the tip.
  - It is stretched along its length so the tip lands where today's blade tips are (K3).
  - The outline is a handful of points in params, taken once from `Moving_Jaw_SO101.step` and recorded as measured. So
    the claw itself builds from params alone, on a fresh clone.
- **Inside, as Seeed's and as a Fin-Ray:**
  - a gripping wall, facing the other claw;
  - a back wall along the outline;
  - the two walls joined at the tip;
  - ribs across between them.
  - Pressing the gripping wall bends the claw round the item.
- **Where they touch: tip to tip.** This follows the user's "the original so-101 grippers": the stock jaws pinch at their
  tips. Fully closed, the two claws meet tip to tip on the mirror plane, and their gripping faces open into a slight V
  back toward the palm. At the angle that holds the 40 mm item, the gripping faces are near parallel, so the item is
  squeezed along the faces rather than at a corner. A tip pinch also picks up thin, small trash.
- **The stock finger alone doesn't reach the mirror plane.** Its gripping face sits at mesh x −8.3 (the lip at −12.3),
  and the plane is 20.7 mm from each hinge. So the claw keeps the stock back curve and grows 8 to 12 mm toward the other
  claw on its gripping side. (Measured by the builder check from `moving_jaw_so101_v1.stl`.)
- **Gripping face:** fine ridges across it, as on the blades' ridged edge. No separate pads.
- **Width:** about 20 mm along the hinge, against today's 27 mm. It is centred where the two blades' middle is today
  (mesh z 0).
- **Material and printing:**
  - TPU 95A, as the blades.
  - It prints lying on its side, with the outline in the bed's plane, so the walls and ribs print as perimeters, with
    no supports.
  - Every wall and rib is at least two extrusion lines thick.

### K2. The mount **(my call)**

- **A root block** at the claw's base seats in one slot of the jaw's carrier, which today has two. The carrier narrows to
  the claw's width plus an ear each side.
- **Two M3 screws per claw:** four in all, against eight today.
  - They run along the hinge, through the near ear and the claw's root, into a tapped hole in the far ear. That is how
    today's screws tap into the centre rib; there are no nuts.
  - They sit on today's two bore lines (mesh x ±6, y −25.5) unless the root needs them elsewhere.
  - Each is a stock length that the stack sets.
- **The far ear's thread** is at least as long as today's tapped engagement (6 mm).

### K3. Where the tips go **(my call)**

At gripper 0:
- each claw's lowest point is within 2 mm of today's −113.375;
- its farthest point from the hinge is within 2 mm of today's 90.4 mm. A longer lever only lowers the hold margin, and
  that margin, not this window, is the hard limit (K5).

That keeps the reach to the ground, the camera's view of the grip and the stow band near today's.

The grip depth (today `FINRAY_GRIP_DEPTH`, renamed for the claws) and the tool point are re-measured by today's method:
- the lower tip clears the ground by `ARM_TIP_CLEAR` at every pick pose;
- the tool point lies on the mirror plane, midway across the claws' width.

### K4. Closing and opening

- **Closed.** The tips are shaped so the claws meet on the mirror plane between −4.9° and −4.1°. `TWIN_TRAVEL_DEG`
  takes its closed end from the meeting angle rounded down to a whole degree, so a meeting in that window keeps today's
  travel (−5, 100). Then the gear sectors, the servo keep-out and the palm's swing room stay as built. **(my call)**
- **If the tips can't land in that window together with K3,** the travel's closed end moves by whole degrees. The gear
  sectors, the keep-out and the swing room are then re-derived by today's code and re-measured. That is extra measuring,
  not a stop. **(my call)**
- The closed end and the range are re-measured by today's functions, with the claws in place of the blades.
- **Open.** It is re-measured. The narrower carrier may let jaw B open past today's 96°. The pick's open angle
  (`PICK_OPEN`) must still clear the 40 mm item all the way up its side.

### K5. The grip (hard)

- The hold margin is at least `TWIN_HOLD_MARGIN` (2.0), with the lever re-measured on jaw A's claw. With K3's lever it
  stays near 22.
- The gear teeth's rows re-run unchanged: the servo's torque, not the finger, sets their load.
- The F8 wedge note is re-recorded: how the sim's rigid finger boxes meet the item at the five pick points.

### K6. Masses (hard and reported)

- **The rule.** Every printed part of the gripper is weighed by R68's slicer rule (`effective_density`):
  - the palm and the jaws move off `printed_density` (R53);
  - the claws use their own print class.
- **Hard:** the claw gripper weighs less than the Fin-Ray twin-jaw gripper on the same rule. That figure (about 120.8 g)
  is recorded as a measured param before the blades go.
- **My estimate: about 103–106 g.** The real number comes once the claws are drawn.
  - The playback said "about 115 g" on the old walls-everywhere rule. The rule change alone takes about 12 g off both the
    old and the new gripper.
- **Reported, kept:** the row against 114.6 g, the original one-sided Fin-Ray gripper. It should now pass.
- **Also re-measured:** the three links' inertials (`TWIN_INERTIALS`), `cad/out/mass_properties.json` and the READMEs'
  masses.

### K7. The sim and the URDF

- **Finger boxes.** Each jaw link's finger box is re-fitted over its claw (`fit_collision`), with its inner face on the
  gripping face's ridge crests (the best plane through them, since the face may curve slightly), as the blades' boxes
  sit on theirs. The boxes still cover the meshes (every vertex within
  1 mm, at most 2.5 × the hulls' volume).
- **Meshes.** The jaws' meshes in the sim and the URDF carry the claws, built from the parts as built, in place of the
  blade meshes.
- **The pinned touch (R52).** That is the right-front foot 0.28 mm into jaw B's finger box, at the low stance, coxa 42,
  knee 160. It is re-measured on the new boxes. A box-only touch stays pinned only while the meshes clear by
  `ARM_SWEEP_CLEAR`; if the touch goes, so does the pin.

### K8. Retiring the Fin-Ray code **(my call, in the playback)**

- **What goes.** `cad/finray.py`, the 3MF-reading parts of `cad/finray_fit.py`, and their tests.
- **What stays, moved.** `finray_fit`'s general geometry moves unchanged to a neutral module, and its callers import it
  from there. The callers are `twin_jaw`, `wrist_camera`, `arm_rest` and the jaw parts. The geometry is:
  - `mesh_distance`, `_tri_distance`, `_point_tri`, `_clip_z`, `_mesh_of`, `_box`;
  - `HORN_SEAT_MM`, `RANGE_STEP_DEG`, `OPEN_DEG`, `PICK_DEPTH_STEP_MM`;
  - whatever else the callers read.
- **Params.**
  - Those measured from the 3MF that nothing reads any more go: `FINRAY_PLATE_POSES`, `FINRAY_BLADE_MOUNT`,
    `TWIN_PLATE_POSES`, `FINRAY_BLADES`, `FINRAY_BOLTS`.
  - Those still read keep their numbers as recorded figures, their comments saying so. `FINRAY_PART_MASSES_G` stays for
    the 114.6 g row.
- **Docs.** The vendor manifest and the READMEs stop asking for the 3MF. The design, plan and ledger history isn't
  rewritten.

### K9. Re-measured, never relaxed

- **The camera:**
  - the jaws' clearance to it over the roll (12.10 mm today);
  - the grasp view's blocked share (at most `CAMERA_GRIP_BLOCK_MAX`);
  - the open frame;
  - the stowed band.
- **The wrist roll's window** (`TWIN_WRIST_ROLL_DEG`), at `TWIN_WRIST_CLEAR`.
- **The stow:**
  - every rule;
  - `ARM_STOW_DEG` searched again if today's pose fails. The user's "(a)" still holds: open jaws may pass the 60 mm band
    above the legs' top + 3 and within ±120.
  - the stow caps;
  - the stowed walk in the sim (the wrist flex at 92 % of its cap today).
- **The pick:**
  - 25 of 25 points;
  - the pick poses;
  - the unfold and above paths over the zone;
  - the scripted 150 g pick in the sim at (300, 0), (340, 60) and (260, −60);
  - `PICK_OPEN`.
- **The robot:** its centre of mass, the tripod margin, and the heaviest item at the far corners (415 g today).
- **R54's parked minors join this work:**
  - the STS3250 docstring at `tests/test_arm_kinematics.py:262`;
  - `printed_density`'s docstring;
  - the BOM's two ISO 7089 washer rows made one;
  - the arm-pad stiffness rows' margins stated.

### K10. Checks, BOM and docs

- **Rows.** Rows that name the blades name the claws. The build's counts of hard and reported rows are updated where they
  are quoted.
- **BOM.**
  - Two TPU claws.
  - Four M3 screws, at their length.
  - No blades, no M3×20.
- **Docs.**
  - `cad/README.md`'s gripper text and `README.md`'s masses.
  - The decisions doc gets a section: the user's choices, my calls, the new numbers.
- **Hand-over to the user:** print one claw first and squeeze-test it on a 150 g item before printing the pair. The
  claw's bend isn't modelled.

## When the work stops for the user

- A hard check fails on real geometry.
- The gripper isn't lighter like for like (K6).
- The hold margin falls under 2.0.

## Order of work

- On `arm-finray`, after Task 10.
- If the user merges `arm-finray` into main first, the work goes on a fresh branch from main instead.
- Integration stays the user's call.
- About the size of the twin-jaw build:
  - the claw part and its mount;
  - the Fin-Ray retirement;
  - then the re-measures.

## Left to the builder

- The claw's wall and rib thicknesses, rib count and angle, and the ridges' pitch, within K1.
- The root block's shape, the ears' thickness, and the screw length.
- The neutral module's name.
- The claws' print class.
- How the outline's points are taken from the stock jaw.
