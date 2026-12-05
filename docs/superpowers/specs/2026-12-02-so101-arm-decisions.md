# SO-101 arm: decisions made while you were away

Date: 2026-12-02. Branch: `arm`. Companion to the design
(`2026-12-02-so101-arm-design.md`) and the plan (`../plans/2026-12-02-so101-arm.md`).

You asked for three things:
- "Make a new base for the so-101 arm to bolt onto the hexapod";
- "everything should go into mujoco sim so that we can make sure everything tests properly for our
  given specs";
- "decide for me and give me a summary of what you decided vs other recommendations you would've
  given".

This page is that summary. Each entry gives what I decided and why, what I'd otherwise have
recommended, and what switching would cost. Ruling labels (R-A…) match the build log in
`.superpowers/sdd/2026-12-02-so101-arm/progress.md`.

**Status:**
- All 7 planned steps are built. Each passed an independent review, and a final review of the whole branch passed after one round of fixes.
- `python -m cad.build`: all 132 required checks pass (130 when `arm` was built; `arm-grip-sts3250` added the hard crush-rib and rib-stress rows, §5). Three information-only rows fail, all known: the battery's travel, ground clearance at the low stance, and the pan plug estimate.
- `python -m pytest tests`: 766 passed, 3 skipped (750 when `arm` was built).
- On a copy of the repo without the downloaded vendor files, the tests that need them skip and the rest pass.
- The videos `videos/arm_pick.mp4` and `videos/arm_walk.mp4` are recorded. They're gitignored.
- Nothing is merged or pushed.

---

## 1. Read this first

1. **Which servos come in your SO-101 kit decides whether the specs hold.** Everything here assumes the 12 V STS3215, the same model as the legs (D3). The 7.4 V kit servos give about two-thirds of the torque. With them, the shoulder could not hold 150 g at the pick zone's far edge (it needs 0.918 N·m against about 0.65 sustained), and the arm would need its own 7.4 V rail. Buy the 12 V kit, or tell me and I'll re-run the numbers for 7.4 V. *Update:* the arm's servos are now bought as 12 V parts, not as a kit, and the shoulder lift is an STS3250 (see §5).
2. **The `arm` branch also carries one battery-cap commit.** I branched `arm` from `7c9120f`, the first commit of your `feat/battery-cap` work, not from `main`. That branch has moved on since. If `arm` merges first, that early version of the battery caps lands on `main`, and merging `feat/battery-cap` afterwards conflicts in `cad/README.md` and `cad/checks.py`. The order is your call; the options are at the end of my summary message.
3. **Before you print and power the arm:**
   - check that the pan turns to ±104° by hand with its lead plugged in;
   - dress the pan lead rearward into the base's slot;
   - rock the pan servo in the printed base and collar; its crush ribs should hold it (§5). If the servo still rocks, reprint with `FIT_CRUSH` + 0.1 mm (this replaces shimming it). If instead the collar shifts on the tower, more crush won't help: the fix is a locating step between them.
   The second Waveshare servo adapter for the arm's bus is not in the BOM yet.

---

## 2. The design decisions (D1–D10)

| # | What I decided | What I'd otherwise have recommended | Cost to switch |
|---|---|---|---|
| D1 | Arm data from the official SO-101 MuJoCo model, committed as text (14 KB XML and its Apache-2.0 LICENSE), parsed by a stdlib module. Meshes (16.5 MB) and STEPs (6.3 MB) stay out of git and are fetched by `python -m cad.vendor_fetch so101`. Collisions are primitive shapes fitted to the meshes. | Hand-copying the numbers into Python, or committing the meshes. | Low: the parser is one module. |
| D2 | Two printed parts: `arm_base` (flange on the existing 4×M3 pad, holds the pan servo's far end) and `arm_base_collar` (wraps the output end inside the stock holder's envelope, M3 bolts and nuts). Pan axis on the pad centre, facing forward. Base as low as the shoulder link allows: the pan output is 54.2 mm above the pad, against the stock 64.8. At that height the bracket's lower arm passes exactly 2.0 mm (the clearance rule) over the 6 mm flange. Pan range narrowed from the official ±110° to **±104°**: at ±105° the shoulder bracket touches the pan servo's own connector pins. | Print the stock `Base_motor_holder` (it uses self-tappers into plastic, against the M3-only rule); one part with supports; one part holding only the far end (lets the arm rock about 5 mm at the gripper). | Medium: a reprint of two parts. |
| D3 | The arm's six servos use the project's STS3215 model (12 V, 2.94 N·m), the same as the legs, on the same 12 V rail via the second Waveshare adapter. | The official model's tuning (3.35 N·m), so arm and legs would behave differently in one sim. Note: the 7.4 V kit servos give about 2/3 of the torque and need their own rail. | Low in the sim; a wiring change on the robot. |
| D4 | The lidar stays where it is. The arm's shadow on the scan is reported, not solved: 18.7° straight ahead at the stow (about ±9.4°; the shoulder servo and upper arm), 19.3° at worst over the pick zone. | Move the lidar to the front of the body, ahead of the arm, so the blind sector is at the rear. A taller mast (about +36 mm with the arm stretched forward, or about 500 mm over an upright stow) is worse. | High: a layout change of the deck and mast. |
| D5 | The walking pose `ARM_STOW_DEG` comes from a search: no contact with ≥ 3 mm clearance, above the top plate, behind the front feet, within ±60 mm sideways, ≤ 25 % of sustained torque; then the smallest lidar shadow (shadows within 0.5° count as equal), then the lowest CoM. Result: pan 0, shoulder lift −70°, elbow 45°, wrist flex −95°, roll 0, gripper closed: the upper arm laid back, the forearm folded forward over it, the wrist pointing down. Clear by 8 mm, at most 157 mm forward (the front feet are at 233), 36 mm sideways, 576 g with its base. | Pick a stow by eye; or the strict rule with no 0.5° band, which picks the upper arm straight up (0.4° less shadow, CoM 51 mm higher). | Low: one constant, re-checked. |
| D6 | Pick zone x 260–340 mm, y ±60 mm (27–107 mm ahead of the front feet), at the walk stance; 150 g item; gripper within 30° of straight down; CoM ≥ 50 mm inside the feet; body drift ≤ 5 mm / 2°. After the lift the arm puts the item back and lets go: there's no bin yet. | A larger zone or a heavier item (300 g still fits at x = 360), picking from the low stance, or carrying the item while walking (needs a bin and a carry pose). | Low for the numbers; carrying needs new design. |
| D7 | The arm is on by default in the sim; every existing walking test passes with it; at tripod top speed the stowed arm stays within 5° and touches nothing. | — | — |
| D8 | The 1 kg stand-in arm is gone. The mass report uses our base plus the real arm's links at the stow. | — | — |
| D9 | Both MuJoCo models (the sim and the CAD export) carry the arm. | — | — |
| D10 | `hexapod/arm.py` holds the IK and a scripted pick; `view.py` / `record.py` gain `--pick X Y` (mm) and `--no-arm`. No keyboard teleop of the arm. | Keyboard teleop. | Low. |

---

## 3. Calls made while building (rulings)

- **R-A:** the STEP map covers every mesh except the Waveshare plate, including the stock base meshes, because the collar's envelope is measured from the stock holder's STEP.
- **R-B:** one naming for the arm base's mass data in `mass_properties.json`: `arm_base` and `arm_base_box` (`center`, `half_size`), like the torso's.
- **R-C:** `total_mass` in the JSON stays the robot without the arm; the sim adds the arm when it's on, and the CAD export's mass is the sum.
- **R-D:** the sim's arm API is in SI: `RobotConfig(arm_item=(x, y))` in metres and `set_arm_targets` in radians. The pick takes mm, both `--pick X Y` and `PickScript(sim, (x, y))`, because the plan's pick tests were written in mm.
- **R-E:** the "stdlib only" test runs a fresh Python subprocess from the repo root.
- **R-F:** every change to `params.py` regenerates and commits `mass_properties.json`, so the hash check and the sim stay fresh.
- **Task 2:** `shoulder_sweep_report(pan_z=None)`, so a test can prove one height 0.5 mm lower fails; the collar's envelope is stored in `params.py` as measured, so the parts build without the STEPs.
- **Task 2, pan servo clearance:** the shoulder bracket is checked only for contact against its own pan servo, not for the 2 mm rule. The stock bracket rides 0.3–1.2 mm off that servo by design, and the closest point is 0.116 mm at −104°. Every other obstacle gets the 2 mm rule: our base, the top plate, deck, Jetson, spacers, buck converters, servo adapter, and all six coxa brackets at the walk stance. *Alternative:* none without redesigning the stock bracket.
- **Task 2, pan range:** narrowed to ±104° by the servo's connector pins. The bus plug pushed onto those pins isn't measured yet, so the real limit may be a few degrees less. *Check on the real arm:* turn the pan by hand to each end with the lead plugged in, before powering it.
- **Task 2, the pan servo's cable (from the review):** I split what is ours from what is stock.
  - The lead's run from the servo's plugs into our base is our design. It must clear the turning shoulder by the 2 mm rule, and the build fails if it doesn't.
  - The plugs themselves sit where the stock arm puts them. Their size is still the project's estimate, waiting on your Feetech lead measurement. With that estimate the stock shoulder bracket touches both plugs at every pan angle. The worst overlap is 1.7 mm deep at −104°. The real stock arm works with its plugs fitted, so the estimate is most likely too large or bent the wrong way for this servo. Still, look at how much room the plugs have when you assemble the arm.
  - The lead's run into our base clears the shoulder by 2.4 mm, but only if the lead is **laid back toward the base's slot** as it leaves the plug. Hanging straight down, it would pass about 1.2 mm from the bracket's hub. Assembly note: dress the lead rearward into the slot.
  - So the plugs get an information-only row, not a failing check.
  - *Alternative:* make the plugs a failing check now. The build would then fail until the plug is measured, with nothing the code could fix.
- **Task 2, the cable pass-through:** the base's flange covers the top plate's arm cable hole. The pan servo's lead goes to the deck through the base's own slot instead.
- **Task 3, how the gripper reaches down:** it leans **20° outward** from straight down at every pick point. Straight down, holding 150 g at the zone's far corners (x 340, y ±60), the shoulder-lift servo would need 1.04 N·m, over its 0.97 N·m sustained limit. Leaning 20° brings the wrist nearer the shoulder: 0.918 N·m at the pick's grasp pose (5 % margin; the sim measures 0.890). That's the thinnest margin in the arm.
  - The spec allows up to 30° of lean, so 10° is left.
  - *What I'd otherwise have recommended:* pull the zone's far edge in from 340 to about 320 mm, or set the design item at 120 g. Either gives the shoulder real headroom. I kept the spec's numbers because they pass.
- **Task 3, the arm's collision shapes in the sim:** 15 boxes, 2–3 per link, fitted once to the official collision meshes. They cover every mesh vertex at 1.26 times the meshes' volume. A test re-measures that fit whenever the meshes are present. The jaws are split so the gap between them stays open for grasping.
- **For the scripted pick (Task 6):** the official "tool point" sits on the fixed jaw's inner face, not between the jaws. A 40 mm item held against that jaw has its centre 20 mm away. The sim's grasp therefore measures from that held-item centre, and the pick aims it at the item.
- **Task 4, choosing the walking pose:** every pose that passes D5's rules blocks between 18.3° and 19.9° of the scan, because the shoulder servo sits in the scan plane in all of them. Taking the strictly smallest shadow would stand the upper arm straight up, 51 mm higher, to save 0.4°. I count shadows within 0.5° as equal and take the lowest of those. *Alternative:* the strict rule (one constant, `STOW_SHADOW_TOL_DEG = 0`).
- **Task 4, the stow's holding torque:** the chosen stow needs 0.239 N·m at the elbow, just under D5's 25 % cap (0.243). The lowest poses lean on the elbow, so the search settles near the cap. The sim's walking test checks the arm stays put.
- **The heaviest item (Tasks 4 and 6):** the scripted pick closes the jaws sideways, so the item's centre, 20 mm across the jaws from the tool point, is no further out than the tool point. At the zone's far corners the arm then holds 174 g within its sustained torque (150 g needs 0.918 of 0.970 N·m; the sim measures 0.890). An earlier figure of 151 g assumed the jaws closing straight outward, which the pick doesn't do.
- **Task 4, stricter clearance:** the stow and the pick poses also stay 3 mm clear of the body's keep-out boxes (the Jetson's airflow, the deck's cable runs), not just its solids.
- **Task 4, the robot with the arm:** 576 g of arm and base moves the CoM to (1.7, 0.3, 46.3) mm; the reported tripod stability margin goes from 113 mm without the arm to 120 mm with it.
- **Task 5, the arm can hit things in the sim:** the plan put the arm's collision shapes in the robot's collision group. In this sim, parts in that group never touch each other, so the arm could have passed through a leg unseen. I gave the arm its own collision setting: it now collides with the legs, with itself, with the ground and with the item, but not with the body's box, which is only a rough ground shape. Walking at top speed, on bumps and with a 1 kg payload, the stowed arm touches nothing and stays within 0.54° of its pose.
- **Task 5, the sim's payload block:** the sim shows extra payload as an 80 × 80 × 60 mm block on top of the body. The stowed arm stands where that block is, so the block is now ignored for arm contacts, like the body's own box. It is a mass stand-in, not a part.
- **Task 5, the stow on two joint limits:** in the walking pose the wrist (−95°) and the gripper (closed, −10°) sit on their range ends. In the sim the limit takes about 0.05 N·m off the wrist servo's reading. The CAD's static check of holding torque is the one that counts. *Check on the real arm:* the real wrist servo holds that pose itself, since nothing physical stops it at −95°.
- **Task 6, how the pick grips:** the jaws close sideways across the item's 40 mm side, with the closing axis level. They come down with the fixed jaw 1.5 mm clear of the item, and closing slides the item a few mm onto it. Coming down aimed exactly at the item would land that jaw on top of it. The grasp is still judged from the held item's centre, within 15 mm.
- **Task 6, the CAD and the sim check the same poses:** the build's pick checks (clearance against the real parts, holding torque, heaviest item, CoM, lidar shadow) use the same grasp poses as the sim's script.
- **Task 6, results in the sim:** at the zone centre and two far corners the item rises 79.6 mm, the body moves at most 1.05 mm and tilts under 0.1°, and no servo's 1-second average passes its sustained limit (worst: shoulder lift at 93 % of it, at x 340, y 60). Walking at top speed (0.16 m/s) the stowed arm moves at most 0.47° and touches nothing.
- **Task 6, a sim artefact:** the moving jaw's collision shape is a box fitted round a curved finger, so it closes on the item's top edge and wedges. The weld still holds the item, and the gripper servo carries 25 % of stall against its 33 % limit. A real gripper won't wedge this way.
- **Task 7, the CAD export:** the URDF and `hexapod_cad.xml` carry the arm (24 joints, 5.09 kg with the arm, against 4.52 kg without). The build checks it for self-contact with the arm straight and stowed in every leg pose. The pan joint is limited to ±104°.
- **Task 7, the BOM:** it lists the base's M3 screws and nuts and the SO-101 kit. Its STS3215 count of 13 is the 12 leg servos plus the arm's pan servo, and the row says the kit supplies all six arm servos.
- **Task 7, the second servo adapter:** it stays out of the BOM and the masses for now. Its port count is unverified, so the board may change, and the deck already reserves its space. It weighs about 20 g. *Alternative:* add it as a vendor part now (one entry and a mass rebuild).
- **Final review, a `ready` pose:** the design listed a named `ready` pose beside the stow. The pick goes straight from the stow to above the item, so I dropped `ready` from the design rather than add an unused pose.
- **Final review, the legs against the arm base:** the legs' clearance checks now include the arm base, collar and pan servo, which they had left out.

---

## 4. Left open, and not verified

- **Not checked on real hardware:**
  - the pan servo's bus plug, still the project's estimate; the build's plug row fails on that estimate;
  - the collar's play;
  - the arm kit's servo voltage;
  - the second adapter's port count.
  Everything here is CAD and simulation.
- **Not checked automatically:** the arm's path *between* pick poses. The final reviewer replayed 324 poses from three sim picks through the CAD's collision check: nothing touched, closest 8 mm. A slow test that does this on every run is a follow-up.
- **Follow-ups I'd suggest after merging:**
  - pin `cad.vendor_fetch`'s download links to a fixed upstream commit, so an upstream edit can't break a fresh fetch; finding that commit needs a network lookup, so it's yours to OK;
  - add a test that pins the bare robot's model text exactly (the reviewer checked it by hand: identical to `main`);
  - add the second Waveshare adapter as a vendor part once its port count is known.
- **Minor review findings left as they are:** about 30, triaged by the final reviewer as fine to leave: wording, small duplications, file sizes, internal helpers. The few that could mislead a builder or a fresh clone were fixed in the last commit.
- **Fixed in the last commit, found on a fresh copy of the repo without the downloaded vendor files:** 8 older body tests failed without `cad/vendor/STS3215_03a.step` instead of skipping. They failed the same way on `main`, so this predates the arm. They now skip, and every arm test skips or passes as it should. The build's arm checks fail with the "run python -m cad.vendor_fetch so101" message.
- Still outstanding from before this work: the Jetson STEP, the D500 model (needs your yes), STS3250 measurements (R48 femur rework), the Feetech lead measurement, and the Waveshare adapter's port count.

---

## 5. Addendum: grip and STS3250 (branch `arm-grip-sts3250`)

Design: `2026-12-02-arm-grip-and-sts3250-design.md`; plan: `../plans/2026-12-02-arm-grip-and-sts3250.md`. Written
after the fact, from the build log; nothing here is merged or pushed.

- **The turntable draft: not pursued.** `2026-12-02-arm-turntable-design.md` would have put the arm's weight on two
  6808 bearings in a printed turntable and left the pan servo to turn it only. You kept the original two-part base
  after a builder check found the coupling's problem: a single disc stiff enough in twist is about 1,000–2,000 N/mm
  stiff sideways, so 0.2–0.5 mm of offset would push the shaft with 200–1,000 N. The fixes were two discs with a
  floating spacer (8–12 mm taller) or a servo free to float in the base, and the height rise was about +22 to +32 mm.
  The draft stays as a record.
- **The crush ribs (G1).** The servo's fit in the base and collar had 0.5 mm a side of play (`SERVO_CLEAR`). Small
  ribs now stand `FIT_CRUSH` (0.2 mm a side) proud of the pockets and the servo crushes them as it goes in. The shape
  is `CRUSH_RIB_W` 1.0 mm, `CRUSH_RIB_H` 0.7 mm and `CRUSH_RIB_LEAD` 2.0 mm.
  - Collar: 6 ribs, 18 mm long: 2 per side at servo x 0 and 15 mm, and 2 at the near (output) end, at y ±6 mm.
  - Tower: 8 ribs, 7.1 mm long: 2 per side at servo x 29.5 and 32.5 mm, and 4 on the rear wall at y ±5 and ±9 mm,
    beside the lead slot.
  - All 14 ribs crush the servo's STEP at 1.000 of their designed volume. *Check on the real parts:* print the collar
    first and try it on the servo, since the right crush depends on the printer. If a rib is too tight, scrape it; if
    the servo still rocks, reprint with `FIT_CRUSH` + 0.1 mm.
- **Tower ribs: a ruling.** The design said ribs of full height. The STS3215's housing has a chamfered bottom edge
  (`ARM_PAN_BOTTOM_CHAMFER`, 1.5 mm), so full-height ribs crushed only 0.82 of their designed volume. The tower's
  ribs now stop 1.5 mm above the seat. The far-end rib station moved from x 33.5 to 32.5 mm, because the housing's
  corner starts to round at about x 33.2 mm.
- **Rib stress: `PETG_YIELD_MPA`, not `PETG_STRENGTH_MPA`.** The design compared the ribs' bearing stress with
  `PETG_STRENGTH_MPA` (14 MPa, the layer-bond strength). The ribs stand upright and are pushed sideways, along their
  layers, so the plan compares with the printed in-layer yield, `PETG_YIELD_MPA` (47 MPa, same Prusament datasheet).
  Against 14 MPa the tower's rear ribs and the collar's near-end ribs would fail; against 47 they pass. *Alternative:*
  hold to 14 MPa and redesign the ribs larger. *Cost:* new geometry and a reprint.
  - The worst pick tips the pan with (Mx, My) = (0.24, 1.09) N·m. At ×2 shock and dz 12.55 mm the stresses are: tower
    rear 28.1 MPa, collar near end 18.7, tower sides 12.5 each, collar sides 4.1 each.
  - Each rib's bearing area is its exact section on the housing's face. Over the lead-in the rib's apex rises from the
    wall, so the crushed face narrows to nothing there. The plan's formula counted that stretch at full width, about
    0.07 mm² too much per rib, and gave the tower's rear 26.8 MPa (from the final review).
  - This row is hard, though the design called the new rows "reported (hard if a printed part could fail)": a rib
    stressed past yield is a printed part failing, so it is the design's own exception (the controller's ruling).
  - **The pan servo's own twist:** a reported row, "pan servo grip: rib stress at the pan's stall twist (G1)". G1 says
    the ribs stop the servo twisting about the pan axis. At its stall, 2.94 N·m, its reaction is a couple between the
    collar's side ribs (mean servo x 7.5 mm) and the tower's (31 mm), 23.5 mm apart: 125 N a side. That is 40.4 MPa
    on the tower's smaller side ribs against 47, and 13.4 on the collar's. No shock factor: stall is the ceiling. It is
    an upper bound, since the end ribs and the case screws share the twist, so the row is reported (from the final
    review).
  - Collar slip: 173.9 N against 250 N needed, from 2 M3 bolts × `M3_CLAMP_N` 500 N (an estimate) × `PETG_FRICTION`
    0.25 (an estimate). This row is reported, not a hard check. If the collar slips on the real arm, the fix is a
    locating step.
- **The STS3250 on the shoulder lift.** Each arm joint now has its own servo spec (`hexapod.config.arm_servo(joint)`;
  `ARM_LIFT_SERVO = "sts3250"`): the STS3250 has 4.90 N·m stall and holds 0.50 of it, 2.45 N·m sustained; the STS3215 has
  2.94 N·m stall and holds 0.33 of it, 0.9702 N·m sustained (both at 12 V). The shoulder link
  carries the STS3250's extra 19.5 g at the lift servo's centre (74.5 g against 55 g).
- **Per-joint caps.** The arm's torque checks compare each joint with its own servo's sustained torque (2.45 N·m on
  the shoulder lift, 0.9702 elsewhere). The stow cap is 25 % of each joint's own sustained torque. The heaviest item
  the arm can hold is now set by the elbow flex, about 0.705 kg, no longer by the shoulder lift. The 150 g pick's
  worst joint is still the shoulder lift, at 0.918 of its 2.45 N·m (0.375 of its limit), with the elbow flex close
  behind at 0.353 of 0.970 (0.364). The test `test_holding_150g_every_zone_point`'s guard against a vacuous run went
  from 0.5 to 0.3, because the shoulder lift now carries about 0.37 of its larger limit.
- **Figures in §2 and §3 that this supersedes.** They stay as written, as the record of that build. With the STS3250:
  the arm and its base weigh 596 g (505 g of links, 91 g of base), not 576 g; the stow's CoM is (2.12, 0.33, 46.62) mm
  and the tripod margin 120.0 mm; the 150 g pick's worst torque is 0.918 N·m at `shoulder_lift` of its 2.45 N·m
  sustained (0.897 in the sim); the heaviest item at the far corners is 705 g, limited by `elbow_flex`, not 174 g; the
  CAD export's robot with the arm weighs 5.11 kg (5114.4 g), not 5.09.
- **The stow: unchanged.** The stow search was re-run with the new caps and returned the same pose. `ARM_STOW_DEG`:
  old `(0.0, -70.0, 45.0, -95.0, 0.0, -10.0)`, new `(0.0, -70.0, 45.0, -95.0, 0.0, -10.0)`.
- **The BOM's servo counts.** The arm's servos are bought as 12 V parts, not as a kit. STS3215: 17 (12 in the legs;
  5 in the arm: shoulder_pan in `arm_base`, elbow_flex, wrist_flex, wrist_roll, gripper). STS3250: 7 (6 in the legs;
  1 in the arm: shoulder_lift). The *so101* row is the arm's printed links. Its 505 g is the links with their five
  servos, all but the pan servo (the official inertials, with the STS3250's extra 19.5 g; the official model puts the
  pan servo in its stock base, which `links()` leaves out). So the row says not to add those five servos' mass to it,
  and that the pan servo's still counts (from the final review: a reader adding up the BOM would count about 295 g
  twice). The CAD places only the pan servo; `cad.build.arm_servo_parts()` counts the other five.
- **Not verified:**
  - the STS3250's housing, horn and rear shaft are taken equal to the STS3215's, so caliper them before printing the
    motor holder and upper arm;
  - `FIT_CRUSH` depends on the printer;
  - the slip row's friction and clamp force are estimates;
  - **the ribs hold the pitch one way only.** The collar's ribs bear on the servo's near end at the top, and the
    tower's on its rear at the bottom, so they hold a top-forward pitch. A top-backward pitch unloads both, and that
    moment goes to the two far-end self-tappers again. The ribs' own preload is a top-backward couple those screws
    carry too. Every static moment tips it forward today (+0.51 to +0.72 N·m at the picks without the item, +0.04 at
    the stow), so it holds, but a reversal while walking stowed could still clunk. *Option:* ribs on the collar's
    far-end wall too, for an opposed pair at the top. No geometry change on this branch (the controller's ruling).
- **This branch's results,** after the final review's fixes: `python -m cad.build` passes all 132 hard checks and 30
  of 33 reported rows. The three that read FAIL are the known ones: the battery's travel, ground clearance at the low
  stance, and the pan plug estimate. `python -m pytest tests`: 766 passed, 3 skipped.
