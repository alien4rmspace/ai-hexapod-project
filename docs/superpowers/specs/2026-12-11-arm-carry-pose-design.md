# The arm carries an item folded, with caps for its weight (design)

Date: 2026-12-11. Base: `main` at 3f790e1 (the −83° stow, the 30° camera, the Jetson's case).

Amended 2026-12-12: built on 2f08862, which puts the STS3250 shoulder lift at its rated 32 % of stall, 1.568 N·m
sustained (was 1.96). Its stow cap is now 0.392 N·m and its carry cap 0.784 N·m; the shoulder figures below that
cite 0.98, 0.49 or "98 % of its cap" predate it (with 150 g at the stow it now needs 122 % of its stow cap).

This design adds a second folded pose, the carry, beside the stow of `2026-12-04-arm-stow-fold-design.md`. It amends
nothing in that design: the empty stow, its rules and its 25 % caps stay as they are. It reuses the stow's rules and
search wherever it can, and says below what differs.

## Amendment 2026-12-12: the raised carry

No seated pose passes. With the camera seeing every look-ahead point, a lying can or bottle sits 14 or 19 mm past the
front reach or under the top plate, and the closed claws break the reach too (the search's screen kept 0 of 101,270
poses). Measured before the user's choice, against this design's exact rules (scratch, not the build's code):

| Option | Passes | Ground ahead hidden: box / can / bottle | Most-loaded servo, of its carry cap |
|---|---|---|---|
| On the rest, front reach 110 mm (not 80) | (0, −95, 88.28, 2, −87.21) | 46 / 90 / 89 % | wrist flex 92 % |
| On the rest, out-of-view ground counted as hidden | none | | |
| **Off the rest, the elbow searched** | (0, −85, −10, 89, −87.21) | 77 / 95.5 / 95.5 % | wrist flex 92 % |

The wrist camera looks between the jaws, so a held item sits in the middle of its view. Inside the box rules the
lying bottle never hides less than 86.6 %. The user chose the raised carry ("Raised carry", 2026-12-12), and, shown
that it hides about 95 %, kept it **("i meant raised carry anyway")** over a holder on the deck or a body camera.
The robot walks to the bin seeing little of the ground ahead with a can or bottle in hand.

What changes below (each **my call** unless marked):
- **The search:** the elbow is no longer pinned at the seat. It is gridded every `STOW_STEP_DEG` (5°) over its range,
  like the lift **(the user's: "the arm raised off its rest")**.
- **Rule 1:** off the seat, the forearm also keeps `ARM_STOW_CLEAR` from its rest pad (`cad.arm_rest._fold_pairs`
  with the pad). Nothing holds it there, so touching the pad would be a collision.
- **Rule 4:** holding torque without the rest. `rest_hold` off the seat takes no rest force: every arm servo's
  gravity torque, with the item at its centre, within its carry cap. The seat push no longer applies. The search
  ranks by the same load, now with no rest force.
- **Rule 7, the sim:** no seated share. The only contacts allowed are the item's with the gripper and the jaw links.
  The 5° (full limits) and 1° (carry caps) bands stay.
- **In and out:** the elbow first going in, last coming out. Going in, at the unfold pose the elbow opens to the
  carry's −10°, then the other joints move; coming out, the other joints go back to the unfold pose's angles, then
  the elbow. **Changed 2026-12-12 after the final review (ruling R15):** this line first gave the stow's order (the
  elbow last going in, first coming out), and that drove a lying can or bottle into the arm's own shoulder (the
  bottle into the upper arm too) on the way in and out. The reversed order touches nothing with the box, the can or
  the bottle. Also from the final review (ruling R16): coming out, the full limits come back on every servo but the
  gripper, which stays on its carry cap, commanded to its closed end, until the release. "Getting in and out of the
  carry" below predates both.
- **The anti-goal on pushing into the rest** doesn't apply to the carry, since nothing rests.

## Intent

- **The job.** The robot picks up a piece of trash, walks to a known place by SLAM, and drops the item into a bin. The
  user: "I just need it to be carrying in an efficient position. It will use slam to navigate to a known area and drop
  the item in like a trashcan."
- **Why the stow can't carry.** With 150 g (`ARM_ITEM_MASS_G`) at the tool point, the stow needs the wrist flex at
  0.447 N·m, 184 % of its 0.243 N·m stow cap (46 % of its sustained torque), and the shoulder lift at 98 % of its cap.
  No push from the rest brings every servo within its cap. The stow also holds the jaws fully open on purpose
  (SR10), so it can't hold anything.
- **The user's point:** "with the arm stowed carrying an item, it should have different thresholds than without an
  item since there's extra weight." So the carry has caps of its own, sized for the item.
- **The wrist camera is the only forward sensor** (the lidar is gone), and it rides on the gripper, looking toward the
  jaws. So whatever the jaws hold sits in its view in every pose. The carry pose is chosen with that in mind.

## The user's decisions (2026-12-11)

- **Different torque thresholds while carrying** (above).
- **Real trash shapes too,** not only the pick's 60 × 40 × 40 mm box: a soda can (66 mm across, 122 long) and a
  500 ml bottle (65 across, 205 long), each at up to 150 g. Real empties weigh far less (about 15 g and 25 g), so
  150 g is the cautious case.
- **A carry search** (approach 1 below), over a closed-jaw stow or tucking the item back over the body.
- **A partly hidden view while carrying** (approach A below): "Partly hidden view". As offered to the user: the search
  takes the folded pose where the item hides the least, then the one easiest on the servos, with caps of 50 % of each
  servo's sustained torque, and SLAM is set to ignore the fixed patch of image the item covers.

## What was measured before the choice (2026-12-11)

A throwaway scan (not the build's code): the elbow on its rest at the seat (88.28°), the lift and wrist flex every 5°,
the wrist roll at −87, −42, 3, 48 and 93°, pan 0. A pose counted when the camera's axis looked ahead and every
look-ahead ground point (C4: 0.5–2.0 m past the front feet, ±0.3 m; 112 points) lay in the RGB view, which 389 seated
poses did. The item's own triangles were the only blocker: not the arm, the legs, the body or the closed jaws. Its
centre sat at the tool point. Holding torque is `cad.arm_rest.rest_hold` with 150 g, at the rest's force that leaves
the elbow holding nothing.

| Item, centred at the tool point | Ground hidden at best | Its most-loaded arm servo there (% of sustained) |
|---|---|---|
| Box 60 × 40 × 40 (the pick's) | 0 % (23 poses) | 40 % |
| Can lying across the jaws | 15 % | 48 % |
| Bottle lying across the jaws | 36 % | 46 % |
| Can standing (along the approach axis) | 1 % | 48 % |
| Bottle standing | 3 % | 48 % |

With the elbow off its rest, lying items still hid 3–7 % at best, and the poses that cleared standing items loaded
the servos more (48–53 %).

Also measured that day:
- **The legs with 150 g held** at the stowed tool point, walking at each gait's top speed: every leg servo within its
  sustained torque and under stall. The thinnest is the tripod sideways: knee 92 % of sustained (91 % without the
  item), femur peak 97 % of stall (unchanged).
- **The jaws' gap** at the claws' grip depth (10.8 mm back from the tips): 16 mm at 0°, 77.5 mm at the pick's 22°
  opening, so a 66 mm can or bottle fits between them.
- **How high the gripper reaches,** pointing down, 50 mm or more past the front feet: 419 mm above the ground (for
  the drop, later).

## Approaches

**How to find the carry pose** (the user chose 1):
1. **A carry search, built from the stow search.** The forearm stays on its rest, the jaws close on the item, and
   the search grids the lift, wrist flex and wrist roll, checking each pose with every item in the jaws. It costs the
   most work but is the only one that keeps both the servos easy and the camera useful.
2. **The stow with the jaws closed and the caps raised.** No search, but the item sits in the camera's view and, for
   the bottle, past the front reach. It would likely fail the camera check.
3. **Tuck the item back over the body.** Easiest on the servos, but the camera would look at the deck, so SLAM loses
   its view while walking. Ruled out.

**What the camera must see while carrying** (the user chose A):
- **A. A partly hidden view.** The held item and the jaws on it may hide part of the look-ahead ground; the search
  takes the pose where they hide the least. No new hardware, the item stays in hand ready to drop. A lying bottle
  hides about a third of the near ground.
- **B. The full view, with the forearm off its rest.** Clears the view only for standing items, and those poses leave
  the stowed arm's box and load the servos more (48–53 %). Ruled out.
- **C. A tray on the deck.** The arm drops the item into it, stows as now (full view, 25 % caps), and takes it back
  out at the bin, or a tilting tray dumps it. Best for SLAM and the servos, but a new part, two more arm moves per
  trip, and the deck's room and the arm's reach to it unchecked. Not chosen.

## Goals

- One carry pose, `ARM_CARRY_DEG`, measured by a search and re-checked by a hard check, as the stow's is.
- Carry caps: each arm servo's torque limit while carrying, sized for 150 g, written to the robot's torque-limit
  registers the way the stow caps are.
- The sim walks carrying, and the build reports what the item hides of the camera's view, for the SLAM setup.

## Non-goals

- **Picking cans and bottles.** The pick (spec D6) stays the box's. Approaching and grasping a can or bottle, which
  can roll, is a later pick design. This design only says how each item sits in the jaws once held (below), so the
  later pick has a target.
- **The drop.** Reaching over a bin's rim and letting go is a later design. The gripper reaches 419 mm above the
  ground pointing down just past the front feet, so a tall kitchen bin is out of reach.
- **SLAM itself.** The build reports where the item sits in the image; setting SLAM up to ignore it is the robot's
  software, outside the CAD.

## Anti-goals

- **Never change the empty stow.** `ARM_STOW_DEG`, `ARM_STOW_TORQUE_FRAC` (0.25) and the stow's rules stay. The robot
  stows with nothing in the jaws exactly as today.
- **Never let the robot's own parts hide the view.** Only the held item and the jaws closed on it may hide ground
  points. The arm's other parts, the legs, the body and the arm base hide nothing, as in the stow's rule 3.
- **No servo ever pushes the arm into its rest at full torque,** here as in the stow: the carry caps are torque
  limits, and the elbow is commanded at the seat, no press.
- **Never relax** the pick zone, `ARM_ITEM_MASS_G` (150 g) or the 3 mm clearance.
- **A hard failure stops the work,** and the user gets the numbers: which item breaks which rule, by how much.

## The items

Each held item has a mass of `ARM_ITEM_MASS_G` (150 g) at its centre, and sits in the jaws as follows. The tool frame
is `hexapod.arm.tool_transform`'s: x the approach axis, z the jaws' closing axis.

| Item | Size (mm) | How it sits in the jaws |
|---|---|---|
| Box | 60 × 40 × 40 (`ARM_ITEM_SIZE`) | As the pick holds it: 40 across the closing, centred at the grasp point. |
| Can | Ø66 × 122 | Lying across the jaws: its axis along the tool frame's y, its centre at the grasp point. |
| Bottle | Ø65 × 205 | Lying across the jaws, the same way. |

- **The grasp point** is the tool point (`GRASP_OFFSET` is 0), where the pick holds the box's centre **(my call: the
  same for every item, so one rule places them all; the sim's weld also needs the item's centre within
  `ARM_GRASP_RADIUS`, 15 mm, of it)**.
- **The jaws' angle on each item** is where the claws first touch it as the gripper closes, measured on the claws'
  meshes with the item's solid at the grasp point **(my call, from the builder check)**. Not `cad.claw.hold_deg`: its
  first contact is the face's top, about 53 mm above the tool point, so for an item centred at the tool point it
  gives an angle where nothing touches (about 48° for the can). The pick closes to about 13–14° on the box; a 66 mm
  cylinder is first touched at about 19°, some 80 mm from the hinge (the builder check's hand figures; the build
  measures them).
- **Commanded closed, not to the contact.** While carrying, the gripper's target is its closed end
  (`closed_gripper_deg`), so the servo pushes against the item up to its carry cap, and the cap sets the squeeze. A
  position servo held at the contact angle would squeeze almost nothing **(my call)**. The closed jaws' solids in
  rules 1–3 sit at each item's contact angle.
- **Standing cans and bottles are measured and reported, not required** **(my call)**. Held 20 mm below its top end, a
  standing can's centre sits 41 mm past the grasp point along the approach axis and a bottle's 82.5 mm, far past the
  front reach and into the camera's view. Trash on the ground mostly lies on its side, and a pick that knocks a
  standing item over is the later pick design's call. The build reports the standing can's and bottle's numbers at
  the chosen carry pose, `ARM_CARRY_DEG`, and which rules they break there; it runs no search of their own **(my
  call: the later pick design searches if it takes standing items)**.
- Each item is a plain box or a closed cylinder; there's no bottle neck or label.

## The rules

The carry pose must meet all of these, with each required item (box, can, bottle, lying) in the jaws in turn.

1. **Touch only the rest, and the item only what holds it.**
   - The stow's rule 1 holds unchanged for the arm: `ARM_STOW_CLEAR` (3 mm) everywhere except the forearm on its
     pad, against the body, deck, Jetson case, the arm base, itself, and the legs at every `stow_leg_poses` pose.
   - The item keeps the same 3 mm from all of those, except the gripper link and the two jaw links with their claws,
     which hold it.
2. **The camera looks ahead** (the stow's rule 3, changed for the item).
   - Its RGB optical axis passes `wrist_camera.look_axis_ok` (down, and within `CAMERA_LOOK_YAW_MAX_DEG` of +x), and
     every look-ahead ground point lies in its view.
   - Nothing of the robot hides a ground point, the legs read over the walk gait as in the stow, **except the held
     item and the jaws closed on it**. What they hide is the pose's hidden share, for the ranking and the report.
   - The stow's rule 2 (the approach axis forward) is dropped for the carry **(my call: it is there for the camera,
     and this rule holds the camera itself)**.
3. **The box** (the stow's rule 4, with the item counted as part of the gripper).
   - Every arm part and the item stay above the top plate.
   - Every arm part but the jaw links stays within |y| ≤ `ARM_STOW_HALF_Y` (60 mm). The jaw links and the item have
     the jaws' band: past 60 mm only above the legs' top plus the clearance, and within `ARM_STOW_JAW_HALF_Y`
     (120 mm). The bottle lying across the jaws at roll ±90 spans ±102.5, inside it.
   - Behind the front feet line except the gripper link, what rides on it and the item, which may reach up to
     `ARM_STOW_FRONT_REACH` (80 mm) past it **(my call: the stow's limits, item included)**.
4. **Holding torque with the rest** (the stow's rule 5, with the item and the carry caps).
   - `cad.arm_rest.rest_hold(q, 0.150)`, but against the carry caps (below): some rest force F ≥ 0 keeps every arm
     servo within its carry cap, and the elbow's gravity pushes into the rest by `ARM_STOW_SEAT_MIN_NM` (0.05 N·m) or
     more.
   - The elbow is at the seat, `ARM_REST_SEAT_DEG`, as in the stow.
   - (Superseded by the 2026-12-12 amendment: the raised carry takes no rest force and has no seat push. Every arm
     servo's gravity torque, with the item at its centre, stays within its carry cap, and the elbow is off the seat.)
5. **The grip holds the item.** A static check: the gripper servo at its carry cap squeezes the item hard enough to
   hold 150 g at `ARM_CARRY_GRIP_G` = 2 g, with friction `ARM_CARRY_GRIP_MU` = 0.5 between the TPU claws and the item
   **(my call on both: TPU is grippy, 0.5 is on the low side)**.
   - The 2 g is the total, gravity included: 1 g of the walk's jolts on top of gravity **(my call)**.
   - Both jaws turn one-for-one with the gripper servo, so each claw pushes torque / (2 × lever), the lever being the
     contact's measured distance from the hinge at the item's contact angle.
   - The friction must carry the item's weight times 2: torque ≥ 2 × lever × (0.150 × 2 × 9.81) / (2 × 0.5).
     At the claw's full 90.4 mm reach, the worst lever, that is 0.53 N·m, 55 % of the gripper's sustained torque; at
     about 80 mm, 0.47 N·m.
   - The sim welds a held item to the jaws, so it can't test the grip: this check stands in for it. The sim reports
     the tool point's peak acceleration on the walk, gravity included, each step's averaged over a 50 ms window so
     the foot strikes' single-step spikes don't count **(my call)**. It is a reported row, not a hard check; past
     2 g, the report says so and the user decides.
6. **Stable.** The CoM, with the item at the carry pose, projects at least 50 mm inside the six-foot support polygon
   (D6's margin) **(my call)**.
7. **Walking** (the stow's rule 6, carrying). In the sim, at the tripod gait's top speed, forward and then sideways:
   - **On full limits, for demand:** the arm's joints stay within 5° of the carry pose, nothing is touched but the
     rest and the item in the jaws, the forearm stays seated (rest contact force > 0 in at least 95 % of control steps
     after the first second), and every arm servo's mean torque is within its carry cap.
   - **On the carry caps:** every arm joint stays within 1° of the carry pose, and the forearm stays seated as above.
   - (Superseded by the 2026-12-12 amendment: no seated share. The forearm is off its rest, and the only contacts
     allowed are the item's with the gripper and the jaw links. The 5° and 1° bands stay.)
   - With the bottle lying, the biggest item and the largest inertia, welded in the jaws from the start **(my call:
     every item weighs the same, so one walk covers the load; the static rules cover the others' clearances)**.
   - **End to end once, with the box:** the scripted pick, then the fold to the carry pose (below) instead of
     lowering it, the carry caps, the tripod walk forward, then unfold, lower, release and stow. Nothing touched on the
     way but the rest, the ground by the jaws, and the item by the jaws.
   - The leg servos' loads on these walks are reported against their sustained torque, as the stowed walk's are.

## The carry caps

- `ARM_CARRY_TORQUE_FRAC` = 0.50: each arm servo's carry cap is half its sustained torque (0.485 N·m for the STS3215s,
  0.784 for the STS3250 shoulder lift since 2f08862), twice the stow's 0.25 **(the user's, as offered: "with 50 %
  caps")**.
- **The gripper's** is the larger of that and what rule 5 needs, and at most its sustained torque **(my call: the
  grip, not the weight, sets it)**.
- Written to the servos' torque-limit registers as fractions of stall, as the stow caps are
  (`hexapod.arm.stow_torque_fractions`'s twin).

## The search and its ranking

- **The poses:** pan 0; the elbow at the seat (superseded by the 2026-12-12 amendment: the elbow is gridded every
  `STOW_STEP_DEG` over its range, like the lift); the lift every `STOW_STEP_DEG` (5°) and the wrist flex every
  `STOW_FLEX_STEP_DEG` (1°) over their ranges, as the stow's; the wrist roll every 15° over ±90° from the level
  gripper **(my call: the scan's best rolls fell between the stow's −90, 0 and 90)**; the jaws at each item's contact
  angle.
- **A cheap screen first, then the exact rules,** as the stow search does (`stow_screen`, then the rules dearest
  last). The builder decides how to fold the item into the screen's boxes.
- **Ranking (the user's, as offered: least hidden, then easiest on the servos):**
  1. the hidden share of the worst required item, poses within `ARM_CARRY_HIDE_TOL` = 5 percentage points of the
     least counting as equal **(my call: about 6 of the 112 ground points, so the servos get a say)**;
  2. the most-loaded arm servo's holding torque over its carry cap, the worst required item, at the rest's force that
     leaves the elbow holding nothing (superseded by the 2026-12-12 amendment: no rest force, so the plain holding
     torque over the carry cap);
  3. the lowest arm CoM;
  4. q, so the result is repeatable.
- If nothing passes, the search stops and reports the closest pose: which item breaks which rule, by how much.

## Getting in and out of the carry

- **`ARM_CARRY_DEG`** holds six angles like `ARM_STOW_DEG`; its gripper angle is the closed end, the target (above).
- **In:** after the pick lifts the item, the arm goes to the pick's unfold pose with the jaws still closed on it, then
  to the carry pose, the elbow last, onto the rest (the stow's SR7 order). Once it has settled, each arm servo's torque
  limit goes to its carry cap, and the gripper's target to its closed end.
- **Out:** full limits, then the elbow first off the rest, to the unfold pose; then the drop (a later design) or, in
  the sim's end-to-end run, lower, release and stow.
- The empty stow is unchanged: after the release the arm stows and the stow caps go back.

## What the build reports

- The carry pose, its camera pitch and its reach past the front feet.
- Per item (the standing ones too): the hidden share of the look-ahead ground, and where the item and the jaws sit in
  the RGB image (the corners of their footprint, as angles from the optical axis), for the SLAM mask.
- Per arm servo: its holding torque at the carry pose with 150 g, and its carry cap.
- The grip: the squeeze needed and what the gripper's carry cap gives.
- The sim's walks: the arm's sag on the carry caps, the seated share, the tool point's peak acceleration, and the leg
  servos' loads.

## Docs

- **The arm decisions doc** (`2026-12-02-so101-arm-decisions.md`) gets a section with the results.
- **The robot's README** (`README.md`, beside the stow caps) gets "Commanding the carry": the poses in and out, and
  the carry caps as register fractions.
- **The CAD README** gets the carry's check rows and what the build reports.

## Constraints

- The arm turntable (branch `arm-turntable`, designed, not built) would move the arm's base. If it lands, the carry
  search re-runs, as the stow's would.
- Everything that reads the STEPs needs them fetched (`FETCH`), as the stow's rules do.

## Left to the builder

- Where the code lives: beside the stow's (`cad/arm.py` is large; a module of its own is fine).
- How the item goes into the screen's boxes and the look-ahead's blockers.
- How the sim's item gets the cylinder shapes, and how a run starts with an item welded in the jaws.
- The exact form of the image footprint report.
