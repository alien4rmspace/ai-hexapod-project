# The stowed arm folds on itself, gripper forward (design)

Date: 2026-12-04. Branch: `arm-finray`. Amended 2026-12-06 for the user's two decisions of that day (below): the jaws'
own |y| band, and the stowed camera at about 20° down.

This design amends:
- D4, D5 and D7 of `2026-12-02-so101-arm-design.md`;
- C4's ranking and C6's remedies in `2026-12-03-arm-wrist-camera-design.md`;
- the stow step (Step 2) of the Fin-Ray plan's Task 8.

The twin-jaw spec's G7 target is unchanged (see "The gripper's weight").

## Intent

- **The lidar is gone.** The user dropped it on 2026-12-04, so the wrist camera is the robot's only sensor. While the
  robot walks, the stowed arm must point the gripper and its camera forward, as in the LeRobot SO-101 rest photo, so
  the camera sees the ground ahead.
- **Today's stow overloads the elbow** once the camera's ~110 g (camera and bracket) is on the gripper:
  - it needs about 0.37 N·m against the elbow's 0.243 N·m stow cap;
  - it points the camera at the sky.
- **The SO-101's own rest pose solves both.** The forearm folds back and rests on the arm, so the elbow servo holds
  almost nothing, and the wrist turns the gripper forward.

## The user's decisions (2026-12-04)

- **The fold.** The arm sits on itself while walking, like the original SO-101. The user asked what the load would be
  "if the arm just sat on itself", then chose it.
- **About 15° down, so the camera sees farther.** The user picked this over the 35°-down variant, which passes today.
  The reason is the camera's view, so this design aims the 15° at the camera's optical axis (see rule 2). On
  2026-12-06 it proved out of reach with the camera as mounted; the user accepted about 20° (below).
- **The gripper gets lighter later.** The user asked "what if we make the gripper lighter later?", then chose this
  stow from the table that priced it at about 40 g. "Later" puts the weight cuts outside this design's work (see "The
  gripper's weight").
- **The stock servos stay** ("as is for now"). The user was shown the STS3250 swaps at the elbow and at the wrist and
  did not take them.
- **The folded gripper reaches past the front feet line.** At the chosen pose it was measured 75 mm past it with the
  Fin-Ray gripper. The user was shown 47–75 mm (and "about 5–8 cm") before choosing.

## The user's decisions (2026-12-06)

The stow plan's pre-flight scan measured the as-built camera mount (camera plan C3–C8) against these rules. It found
two conflicts. The user saw a render of the first and was asked to take option (a), letting the open jaws stick out
past 60 mm when stowed, and to accept the camera at about 20° down. The answer: "Yes, go with (a)".

- **The open jaws may stand past the 60 mm band, above the legs (option (a)).**
  - The camera allows only wrist roll −90: that roll alone points it ahead and down. At +90 it hangs into the
    shoulder (0.0–0.3 mm); at 0 it breaks the |y| band and the look's yaw.
  - At roll −90 the jaws open across the torso's y. Measured on the parts: |y| 38.2 mm closed, 60.7 at 30°, 111.9
    fully open.
  - Closed, or open under about 58°, they come 2.2–2.6 mm from the wrist, inside the 3 mm clearance. Closed, the
    blades also hide 12–44 of the look-ahead's 112 ground points. Fully open they're 10.2 mm off and hide none.
  - |y| ≤ 60 needs 29° or less; the 3 mm needs about 58° or more. No opening meets both.
  - So the jaw links get a band of their own (rule 4). The rest of D5 stands: the 3 mm clearance, the gripper's
    80 mm reach past the front feet, and the top plate as the floor.
  - The other options were: the wrist-to-jaw pairs at 1 mm with the jaws at 29° or less (the view likely still
    blocked); closed jaws with C4 relaxed as well; or reworking the camera mount (C3–C8).
- **The stowed camera looks about 20° down, not 15°.**
  - At roll −90 the camera looks `CAMERA_TILT_DEG` (20°) below the gripper's approach axis, and rule 2 makes the
    approach point down. So 20° is its least pitch (19.98° with the approach level).
  - No gripper weight changes that. Only a smaller tilt (C3–C8) or an approach above level (a rule 2 change) would.
  - The ranking still aims at 15°, so it takes the passing pose nearest it: about 20°. The look-ahead passes there.

## Measured when chosen (2026-12-04)

These figures are from the sim and statics on `arm-finray`:
- the Fin-Ray gripper (the twin jaw isn't in the model yet);
- the camera as a 110 g point at an estimated spot beside the fixed jaw;
- walking at 0.10 m/s on the tripod gait.

| Fold: lift −80°, elbow seated at 90.8°, wrist 4°, tip 15° down | Static (N·m) | Walking, mean / peak (N·m) | Stow cap (N·m) |
|---|---|---|---|
| Shoulder lift | 0.287 (no help from the rest) | 0.225 / 0.270 | 0.613 |
| Elbow | rests | 0.009 / 0.012 | 0.243 |
| Wrist flex | **0.287** | **0.284 / 0.313** | 0.243 |

- **The wrist:** about 38 g off at mid-jaw (or 46 g at the camera) brings it to the cap. At the tip 35° down it holds
  0.239 statically today.
- **Without the camera,** every servo is within its cap. The wrist then holds 0.18.
- **The lift:** at −100° the upper arm hits the Jetson and its airflow box; at −80° it clears.
- **The camera's view:** the camera sits about 28 cm above the ground. A rough check puts 0.5–2.0 m ahead inside its
  55° vertical view; C4's ray check decides.
- **The seat:** in the sim the forearm settles at 90.8° on the arm's collision boxes. The real parts' contact is not
  measured yet.
- **Settling:** the arm stays within 0.1° of its pose while walking.

## Goals

- A stowed pose, `ARM_STOW_DEG`, found by the search under the rules below: the fold, with the gripper forward.
- **The rest:** a printed TPU pad where the folded forearm meets the arm, so the fold is a designed contact and not two
  printed parts grinding.
- **The weight gap:** the grams the gripper would need to shed for a 15°-down camera, reported for the later weight
  work. Where no pose can reach 15° (roll −90, as built: the camera is about 20° down at the least), the report says
  so and gives the least pitch instead.
- The sim walks with the arm seated on its rest. The servos are commanded so they never fight it.
- The scripted pick still starts from and returns to the stow, and still passes.

## Non-goals

- **Servo swaps.** The STS3250 at the elbow or the wrist was measured and not chosen.
- **Removing the lidar hardware** (mast, BOM, params). A separate session does that on its own branch. This design
  retires only the arm's lidar-shadow rule (below).
- Perception software, and camera drivers or calibration.

## Anti-goals

- **Never relax** the pick zone, `ARM_ITEM_MASS_G` (150 g), or the torque caps (25 % of each servo's sustained
  torque).
  - D5 changes only as written here, which is the user's decision.
  - A hard failure stops the work, and the user gets the numbers.
- **No servo ever pushes the arm into its rest at full torque.** The first sim run did this: commanding the elbow
  past the contact saturated it at 2.94 N·m.
- **No cutting, drilling or reprinting of the official SO-101 parts** for the rest. The pad attaches to them as they
  are **(my call)**.

## The rules (replace D5's)

The stowed pose must meet all of these.

1. **Touch only the rest.**
   - D5's 3 mm clearance (`ARM_STOW_CLEAR`) holds everywhere except between the folded forearm and the pad it lands
     on.
   - It holds against everything this branch's CAD has: self, body, deck, Jetson, the legs at every
     `stow_leg_poses` pose, and the lidar mast.
   - The mast stays an obstacle until the separate lidar-removal branch merges. The search runs again after that
     merge **(my call: the safe side)**.
   - The gripper is fully open **(my call, 2026-12-05, answering the user: the camera plan's ruling P13)**.
     - The user asked whether the wrist could move the gripper out of the camera's way while it isn't grabbing. The
       camera rides on the gripper, so the wrist can't, but opening the jaws does: at the camera's first 55 mm
       stand-off the fingers covered 17.9% of the colour frame closed and 1.3% fully open (96°). At 65 mm (the camera
       plan's ruling P17, the camera spec's M8), fully open, nothing of the gripper or the wrist shows in it.
     - The search tries the gripper fully open first. It falls back to closed only if the open jaws break a stow
       rule, and the report says which it took.
     - At roll −90 the closed jaws come within 3 mm of the wrist, so in practice the stow is open (2026-12-06,
       above).
     - The scripted pick's approach opening (`PICK_OPEN`, 25°) is unchanged.
2. **Point forward.**
   - The gripper's approach axis lies within 15° of +x in plan view and points down, at any pitch.
   - The 15° target is on the camera's optical axis (C8's `look_axis`): `ARM_STOW_LOOK_DEG` = 15 down, the user's
     choice (see the ranking) **(my call to measure it on the camera, from the user's reason "so the camera sees
     farther")**. It is the ranking's aim, not a rule; as built, the stow lands at about 20° (2026-12-06).
   - The camera sits on the gripper's +y face, raised toward the wrist (the camera spec's C2, amended 2026-12-05).
     It looks along the jaws, tilted toward them about the gripper's x by C3's measured tilt (`CAMERA_TILT_DEG`,
     20°).
     - With the wrist rolled +y up (roll −90), its axis sits the tilt below the gripper's approach axis. Since the
       approach axis points down, the camera then looks at least the tilt down: about 20°.
     - With +y down (roll +90), the axis sits the tilt above the approach axis, so a gripper tipped the tilt plus
       15° down would carry a camera looking 15° down. But there the camera hangs into the shoulder, so no stow
       uses it (2026-12-06).
     - At rolls in between, part of the tilt turns sideways.
     - The search still tries every roll.
3. **The camera looks ahead.** C4 holds unchanged as a hard rule: the ground from 0.5 to 2.0 m past the front feet
   line, within ±0.3 m, lies in the RGB view and is unblocked. The legs count in `stow_leg_poses`.
4. **The box.**
   - Every arm part stays above the top plate.
   - Every arm part but the jaw links stays within |y| ≤ 60 mm (`ARM_STOW_HALF_Y`, unchanged).
   - **The jaw links** (both jaws with their Fin-Ray blades; not the palm, the camera or its bracket) have a band of
     their own, the user's decision of 2026-12-06:
     - past ±60 mm only above the legs' highest point plus the clearance, `leg_max_z() + ARM_STOW_CLEAR`
       (128.8 + 3 mm), which keeps them off the legs;
     - and within ±`ARM_STOW_JAW_HALF_Y` = 120 mm **(my call: the measured 111.9 fully open, plus 8)**.
     - Measured at the fold's lifts with the camera at 20–25°: the open jaws ride at z 144–160, 10–23 mm past the
       front feet line. The stowed arm is then about 225 mm wide at the jaws, still inside the front feet
       (|y| 172.5).
   - The camera keeps inside the 60 mm band only with its right-angle USB-C plug (the camera plan's ruling P14) and
     the wrist rolled near ±90°, which puts the camera above or below the gripper.
     - Measured at the fold: 48.3 mm and 48.7 mm at rolls of +90° and −90°, 44.9 mm at best (−87.5°). That was at
       the camera's 55 mm stand-off; at 65 mm (ruling P17) the best is 44.9 mm too.
     - At roll 0 the camera sits out past the band on the gripper's +y face. At +90 it meets the shoulder, so the
       stow is at −90.
     - The search's rolls include ±90° (`STOW_ROLLS_DEG`).
   - Behind the front feet line (x ≤ `stow_front_x()`) for every part except the gripper link and what rides on it:
     the jaws, blades, camera and bracket.
   - Those may reach up to `ARM_STOW_FRONT_REACH` = 80 mm past the line **(my call: the measured 75 mm, plus 5 mm
     for the twin jaw and the camera)**.
   - The row reports the actual reach.
5. **Holding torque.** A static check, with the rest in it:
   - The rest pushes on the forearm along the pad's normal, with any force F ≥ 0.
   - The pose passes if some F makes every arm servo's holding torque (gravity less F's share at each joint) at most
     its stow cap.
   - The camera's and the bracket's masses are in the gripper link (C6).
   - For a rest that bridges only the elbow (forearm on upper arm), this reduces to two conditions:
     - the elbow's gravity torque pushes into the rest by at least `ARM_STOW_SEAT_MIN_NM` = 0.05 N·m **(my call: so
       walking bounces don't lift it off)**;
     - every other servo is within its cap.
6. **Walking (amends D7).** The sim walks at the tripod gait's top speed twice **(my call)**.
   - **For demand,** the arm servos run at their normal force range:
     - the stowed arm's joints stay within 5° of the stow (as today);
     - they touch nothing but the rest;
     - the forearm stays on the pad: contact force > 0 in at least 95 % of control steps after the first second;
     - every arm servo's mean torque is within its stow cap.
   - **For the stowed limits,** each arm servo is limited to its stow cap (below): every arm joint stays within 1° of
     the stow, and the forearm stays seated as above. So a servo that needs more than its cap shows up as sag.

## The search and its ranking

- **D4 is retired (no lidar).** The arm's shadow code, its checks rows and the shadow ranking go:
  - `shadow_intervals`, `lidar_shadow_deg`, `pick_shadow`, `STOW_SHADOW_TOL_DEG`, `LIDAR_SHADOW_SLAB`'s use;
  - the shadow's own tessellation (`SHADOW_TESS`, `_shadow_meshes`): the look-ahead tessellates on its own;
  - the "lidar shadow" rows.

  The separate lidar-removal session keeps `LIDAR_SCAN_Z`, `LIDAR_XY` and `LIDAR_SHADOW_SLAB` for this code. Once
  this branch drops the code, those three are free to go.
- **The poses searched:**
  - pan 0, and the gripper fully open, then closed only if no open pose passes (rule 1). The ranking below runs
    among the poses of the opening taken, so an open pose beats a closed one nearer 15°;
  - the elbow at the seat: the angle where the folding forearm meets the pad;
  - lift, wrist flex and wrist roll over a grid.
- **Ranking (my call):** among the poses that pass every rule, the one whose camera axis pitch is closest to 15°
  down, then the lowest arm CoM.
  - If no pose with the camera at 15° ± the grid step passes, the search takes the passing pose closest to 15°. As
    built, no pose reaches 15° at all: at roll −90 the camera is about 20° down at the least (2026-12-06), so the
    stow lands near 20°.
  - The report says which pose it took. Where a 15° pose exists and fails only on holding torque, it also says how
    many grams the gripper would have to shed for the best one to pass, so the later weight work has its number.
  - Where none exists, it says so instead of giving grams: "no 15° pose: the camera is ≥ <least>° down at roll −90
    (CAMERA_TILT_DEG 20)".
- If nothing passes at all, the search stops and reports the closest pose and its numbers.

## The rest (the pad)

- **Where:** the builder measures, on the STEP solids, where the folding forearm first meets the arm as the elbow
  closes. The SO-101 rest photo has it lying on the upper arm; the sim's boxes meet the shoulder.
- **What:** a TPU pad (the Fin-Ray blades' TPU) on the proximal part at that spot, at least `MIN_WALL` thick. It is held
  on without changing the official part: a clip-on shape, or a bonded pad with its bonding face matched to the part
  **(my call on TPU; the builder picks clip or bond)**.
- **The seat angle** is where the forearm meets the pad's face, measured with the pad in place.
- **Not past the official limit:** the seat must be inside the elbow's official range (≤ 96.8°). If the real parts
  meet nowhere inside it, the pad's thickness makes the seat.

## Commanding the stow (sim, and the README for the robot)

- **While stowed,** each arm servo's torque limit is its stow cap. In the sim this is the arm actuators' force range;
  on the robot it is the STS3215's torque-limit register.
  - So no servo can push the arm into its rest harder than its cap. Gravity and the rest carry the rest of the load.
- **The elbow** is commanded at its measured seat, with no press past it **(my call)**.
  - Gravity already pushes the forearm into the rest: about 0.6 N·m at the elbow before the camera, 0.86 with it.
    Rule 5 requires at least 0.05.
  - The sim's servo stiffness is about 0.59 N·m per degree, so even a 1° press would hold the elbow at its full cap
    for the whole walk.
  - The torque limit is then only a guard against a seat commanded slightly wrong.
- **Unfolding:** the pick script's move out of the stow first opens the elbow off the rest, then moves the other
  joints, and folds in the reverse order on the way back **(my call; the builder sets the waypoint)**. Before the move
  out of the stow, the torque limits go back to full.

## The gripper's weight (later, by the user's word)

- **This design's work makes no weight cuts.** The user said "later". The twin-jaw spec's G7 target ("no heavier than
  the 114.6 g it replaces", reported) is unchanged.
- **The stow work reports the number instead.** It gives the grams the gripper would have to shed for the best
  15°-camera pose to pass rule 5 (see the ranking).
- **As built there is no such pose (2026-12-06).** At roll −90 the camera is about 20° down at the least, whatever the
  gripper weighs, so the report says "no 15° pose" with the least pitch. A lighter gripper no longer buys a 15°
  camera; only a smaller camera tilt (C3–C8) would. Weight cuts still lower the wrist's load.
- **The ~40 g figure is today's gripper's.** It was measured on the Fin-Ray gripper with the camera tipped 15° down
  with the gripper. For the twin jaw, the 4 blades (31.6 g) and their 8 steel M3×20 screws (12.8 g) are fixed, so
  40 g off the 114.6 g would leave about 30 g for the palm, both jaws and jaw B's pin. Jaw A alone is 20.4 g, so that
  is out of reach.
- **Realistic levers** for the later work (the camera-tilt roll of rule 2 is out: at +90 the camera meets the
  shoulder):
  - lighter blade screws (nylon or aluminium M3 would save most of the 12.8 g);
  - fewer walls and less infill in the palm and jaws (the Fin-Ray spec's F5 remedy);
  - a lighter camera bracket;
  - the STS3250 wrist the user was shown.
- **The geared jaws stay PETG** whatever happens. ASA's printed strength (about 36–44 MPa) is under the teeth's
  45.9 MPa at full stall.

## Order of the work

1. The twin-jaw tasks (G4–G13) run as planned.
2. The camera tasks (C0–C10) run as planned. C8's look-ahead rule enters `stow_passes`.
3. This design's tasks run next: the pad, the rules, the search, the sim's stowed torque limits and the walking check.
4. Then the Fin-Ray Task 8 pick re-check runs. Its stow step is replaced by this design's search.

## Approaches considered

All were measured on 2026-12-04, with the camera on.

1. **A printed cradle on the deck under today's stow.** The user approved this first. Dropped:
   - the camera must look forward;
   - forward-looking poses put their rest points 100–300 mm above the plate.
2. **A tall forward pose behind the feet, with an STS3250 elbow.** 8.5 % margin at best, the tip 35–40° down, walking
   peaks over the cap.
3. **The fold, with an STS3250 wrist.** Comfortable (estimated wrist load under half its 0.61 N·m cap) for +$28.30 and
   +19.5 g. Not chosen: the user keeps the stock servos.
4. **The fold with the tip 35° down, stock.** Passes today by 2 %, but the camera looks less far.
5. **The fold with the tip 15° down and a ~40 g lighter gripper. Chosen by the user.** Amended by the user on
   2026-12-06: the camera at about 20°, the open jaws past 60 mm above the legs (see that day's decisions).
6. **Printing the arm in ASA.** Saves about 37 g of the arm, which is about 4 % on these loads. Not a fix.

## Left to the builder

- The pad's exact place, shape, thickness and how it holds on (clip or bond).
- The search grid's steps.
- The unfold waypoint.
- How the sim's controller switches the arm's torque limits.
- The checks rows' wording.
