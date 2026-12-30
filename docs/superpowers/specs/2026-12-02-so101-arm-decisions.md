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
`.superpowers/sdd/2026-12-02-so101-arm/progress.md`. Sections 6–9, added on `arm-finray` on 2026-12-06, each name
their own design, plan and build log, and use those logs' labels. Section 11, added on `arm-claws` on 2026-12-07, does
the same, and §12 records its merge with `main`. Sections 13 and 14, added on `stow-lift-83` on 2026-12-07, record
your −83° lift and 30° camera with the Fin-Ray gripper's figures, and §15 their merge with `main` and the stow's
figures on the claws. §16 records that stow's merge with the Jetson's case on the deck (R70, branch `jetson-case`),
and §17 the sim's stow and pick figures re-run with the case. §18 corrects the sim's rotor inertia and the STS3250's
sustained torque, and §19 adds the carry pose (branch `arm-carry`). §20, added on `arm-turntable` on 2026-12-12,
records the pan turntable that replaced the arm's base and its shoulder bracket, and §21 its merge with `main`,
with the walks re-run on it. §22 (2026-12-28) prints the arm in ASA, weighs its stock links as printed and adds the
housing's fit test.

**Status today (2026-12-28: the arm in ASA, §22, and the legs too; branch `arm-asa`, with `main`'s `7cba982` merged in):**
- The arm prints in ASA but for the gripper's two jaws and the coupling's two discs, which stay PETG. The stock links
  print at 3 walls and 20 % infill, and the sim weighs them so. Print the housing's fit test before the housing.
- The legs are in ASA too, with `main`'s blunt foot spigot and solid caps: the CAD decisions' sections 13 and 14 (R72,
  R73). The robot weighs 4913 g with the arm.
- `python -m cad.build`: all 194 hard checks pass, and 40 of 45 reported rows: `main`'s four FAILs and the shank
  joint's nuts, a miss you accepted with the legs in ASA.
- `python -m pytest`, run in parallel groups: 1642 passed, 1 skipped.
- Carrying the bottle, the tripod's femur walking sideways now stays under its sustained limit, at 99.5 %.

**Status on `main` before that (2026-12-19: the pan turntable, §20, merged with `main`'s carry, §19, §21):**
- The arm stands on the pan turntable (§20) and carries an item in the raised carry pose (§19). On your "Merge
  locally", `main` (`777dffa`) was merged into `arm-turntable`, and `main` was moved forward to the merge (§21).
- `python -m cad.build` on the merge: all 194 hard checks pass, and 40 of 44 reported rows. The four FAILs: the
  battery's travel, ground clearance at the low stance, the body's structure mass and the carry's standing items.
- `python -m pytest` on the merge: 1626 passed, 1 skipped (as before the merge), in 71 min.
- **The one new finding:** carrying the bottle, the tripod's femur walking sideways goes past its sustained
  limit, its 1 s RMS to 100.5 % (99.5 % before the turntable). Stowed, every servo stays under, 99.4 % at most.
- Nothing is pushed: GitHub's `main` is `78079c6`.

**Status on `arm-turntable` before the merge (2026-12-12: the pan turntable, §20; the record):**
- The arm stands on a drop-in turntable unit: two 6808 bearings carry it and the pan servo only turns it, through a
  two-disc coupling. `arm_base`, `arm_base_collar` and the stock shoulder bracket are gone; `arm_shoulder_bracket` is
  cut from the stock one. The top plate needs a reprint for the unit's window.
- `python -m cad.build`: all 188 hard checks pass, and 39 of 42 reported rows. The pan plug row passes now; the three
  FAILs are the battery's travel, ground clearance at the low stance and the body's structure mass.
- `python -m pytest`: 1559 passed, 1 skipped (the STS3250's missing STEP, as on `main`). Nothing is pushed or
  merged.

**Status on `main` before that (2026-12-10: the stow of §15 merged with the Jetson's case, §16, and the sim re-run with
the case, §17):**
- The arm and its stow are §15's. On your "Merge to main", `main` (`42ebe02`, the stow) was merged into
  `jetson-case`, and `main` was fast-forwarded to the merge (§16). The Jetson's case moves the robot's CoM and the
  stowed arm's nearest item, not the arm. Re-run with the case, the sim's stowed walk and picks are as before (§17).
- `python -m cad.build` on the merge: all 171 hard checks pass (168 and R70's three), and 40 of 44 reported rows, with
  the four FAILs below. The robot is 4939.9 g with the arm. The same on §17's re-run.
- `python -m pytest tests -m "not slow"` on the merge: 1484 passed, 1 skipped (the slow four deselected):
  `jetson-case`'s 1483 and `main`'s one new test since the split, `test_stow_rolls_are_level`. The same on §17's re-run.
- GitHub's `main` is `78079c6`, pushed 2026-12-10; §17's re-run isn't pushed.

**Status on `stow-lift-83` before that (2026-12-08: your −83° stow and 30° camera, §13 and §14, merged with `main`,
§15; the record):**
- The stow is `ARM_STOW_DEG` (0, −83, 88.28, 5, −87.21, 96)°: your −83° lift (§13) and the camera 30° down, its frame
  level (§14), now on the claw gripper (§11). `main` (`78d02bc`) was merged in (§15). This branch isn't merged into
  `main`.
- `python -m cad.build` on the merge: all 168 hard checks pass, and 38 of 42 reported rows. The four reported rows that
  read FAIL are known: the battery's travel (34 of 60 mm), ground clearance at the low stance (90 of 100 mm), the pan
  plug estimate and the body's structure mass (372.5 g: you chose twist over mass on 2026-12-04). The 30° camera's
  grams row passes, 0 g.
- `python -m pytest` on the merge: 1460 passed, 2 skipped (1456 on `main`; the four more are this branch's).
- Nothing of it is pushed; GitHub's `main` is `78d02bc`.

**Status on `main` before that merge (2026-12-07: the claw gripper, §11, merged with `main`, §12; the record):**
- The twin jaws now carry two TPU claws drawn in code (§11), in place of the four Fin-Ray blades (§6, §7). The wrist
  camera (§8), the folded stow (§9) and the merge of `main` (§10) stand, re-measured on the claws. On your "Merge
  locally", `main` (`fc9c7d0`: the Apache-2.0 licence, the commit-hash map, the deck's R69 work and the camera
  bracket's 46 mm holes, 5 mm plate and ASA) was merged into `arm-claws`, and `main` was fast-forwarded to the merge
  (§12).
- `python -m cad.build` on the merge: all 168 hard checks pass, and 37 of 42 reported rows (170 hard on `arm-claws`
  before it: `main`'s deck drops five rows and adds three, §12). The five reported rows that read FAIL are known: the
  battery's travel (34 of 60 mm), ground clearance at the low stance (90 of 100 mm), the pan plug estimate, the 15°
  camera's grams row (no 15° pose; the camera sits at 20.3°, §9) and the body's structure mass (372.5 g: you chose
  twist over mass on 2026-12-04).
- `python -m pytest` on the merge: 1456 passed, 2 skipped (1451 on `arm-claws` before it; the five more are `main`'s).
- Pushed to GitHub on 2026-12-07 (`78d02bc`).

**Status on `arm-claws` before the merge of `main` (2026-12-07; the record):**
- `python -m cad.build` at `43e29a1`: 170 of 170 hard checks, 37 of 42 reported rows, the same five FAILs. The
  collar's slip (243 N against 250) and the gripper's mass (106.9 g against the 114.6 g of the Fin-Ray gripper) read
  FAIL before the claws and pass with them.
- `python -m pytest` at `43e29a1`: 1451 passed, 2 skipped (1450 passed, 2 skipped at `8d50296`, the claws'
  re-measure, Task 7). `d5c8d4a`, after it, changed only this page.

**Status after the merge of `main` (branch `arm-finray`, 2026-12-06, §10; the record):**
- `python -m cad.build`: 167 hard checks pass, 35 of 42 reported rows; seven reported FAILs, the collar's slip
  (252 N against 250) and the gripper's mass (132.5 g against 114.6) among them.
- `python -m pytest`: 1446 passed, 2 skipped at `f718081` (1104 passed, 3 skipped at `fb58d60`, before the merge).

**Status when `arm` was built (the record):**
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
   The second Waveshare servo adapter for the arm's bus is not in the BOM yet. *Update (§12):* the arm's bus adapter
   is now the second URT-2, on the deck's adapter frame, in the BOM's *urt2* row.
4. **Added on `arm-finray` (2026-12-06): what needs your hand.**
   - **The collar's slip.** At twice the worst pick's tipping, the collar takes 252 N sideways. Its two bolts'
     friction is about 250 N, from two estimates (`M3_CLAMP_N`, `PETG_FRICTION`), so it is about 1 % over, on a
     reported row (Fin-Ray ruling R36). If the collar shifts on the real arm, the fix is a locating step between the
     collar and the tower. Adding it now is your call.
   - **A software limit on the shoulder lift.** Above a lift of 65° (`ARM_REST_LIFT_MAX_DEG`) the rest pad comes
     within 2 mm of the shoulder, and from 91° it touches it. No pick goes above 61.4°, and the joint keeps its
     official ±100° (S2-3). Whether to cap the lift at 65° in software is your call.
   - **The stowed wrist flex.** It holds 0.211 N·m, 87 % of its stow cap of 0.243 N·m (0.212 N·m while the robot
     walks in the sim): the thinnest margin of the stow (82 % at the 20° camera; 96 % with the Fin-Ray gripper, §14;
     §15). Whether that is enough on the real arm is your call.
   - **The stowed elbow in the sim.** It carries about 0.120 N·m, 50 % of its stow cap, where the CAD's statics give
     0. The sim's contact is soft: the forearm sinks about 0.25° into the pad. Whether that matters is your call.
     Both sim figures hold with the Jetson's case (77.8 g, §16), re-run in §17.
   - **The robot's CoM.** With the arm stowed it is at x +15.2 mm, and the tripod's stability margin is 108.6 mm (it
     was 120 mm with the old stow, 109.8 mm before the merge of `main`, §10; §11 to §16 moved it). The battery rail
     can't re-centre it: that needs the battery at x −156.0 mm, and the rail runs from −86 to −52 mm.
   - **On the real arm, before powering:** set the wrist roll's limits to −92° and 97° (`TWIN_WRIST_ROLL_DEG`; S31,
     S34). Past them a jaw's gear sector reaches the wrist's bracket, and the camera's clearance was checked only
     inside them. While stowed, set the stow torque limits (§9).
   - **Merging `sim-bam-armature` (ruling R40).** Its commit `c9543c3` also adds `ARM_STEP_DIR` and `is_arm_part`,
     which Task 9a ported here. Merging that branch into this one conflicts in `cad/build.py` and
     `tests/cad/test_build.py`. Keep `arm-finray`'s side: it has the same names, folder and prefixes, and
     `c9543c3`'s test, as a superset.
     *Done:* `main` brought `sim-bam-armature` in at the merge of 2026-12-06 (§10), and `arm-finray`'s side was kept.
   - **After the merge of `main` (§10).** The heaviest item at the zone's far corners is now 415 g, not 487: `main`
     rates the STS3250 for 40 % of its stall sustained (1.96 N·m), and the shoulder lift now limits it. 150 g still
     holds, at 70 % of the shoulder lift's sustained torque. *Update (§18):* the STS3250 is now rated at 32 %
     (1.568 N·m), its rated load. Two calls of mine there are yours to overturn: the
     gripper's palm and jaws keep the old mass rule, and one sim-only contact at a pose the robot doesn't use is
     pinned in a test (§10).
5. **Added on `arm-claws` (2026-12-07): the claw gripper (§11).**
   - **Before printing the pair:** print one claw first and squeeze-test it on a 150 g item before printing the
     pair; the claw's bend isn't modelled.
   - **Item 4's figures, re-measured on the claws and the merge of `main` (§12):** the collar's slip is 244 N
     against its bolts' 250 N, so it now passes, just. The stowed wrist flex holds 0.199 N·m, 82 % of its stow cap
     (83 % in the sim). The stowed elbow carries 0.116 N·m in the sim, 48 %. The robot's CoM with the arm stowed is
     at x +16.3 mm, the tripod's margin 107.7 mm, and the battery would have to sit at x −161.8 mm to re-centre it.
     The heaviest item at the far corners is 437 g (*§18:* 260 g on the STS3250's rated load). The gripper's palm and jaws are now on the slicer rule (§11), so that call of mine in §10 is settled.
     *Update (§15):* those stow figures were at the −70° stow; at your −83° stow with the 30° camera they are item 4's.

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

---

## 6. Fin-Ray gripper (2026-12-02)

Design: `2026-12-02-arm-finray-gripper-design.md`. Build log: `.superpowers/sdd/2026-12-03-arm-finray-gripper/progress.md`
(rulings R1–R40, labelled "Ruling R…"; its task reports beside it). **The twin-jaw gripper (§7) replaced its two jaws
(ruling R29): only its four TPU blades remain.** The figures below are the record of the Fin-Ray jaws. *Update:* the
claws (§11) replaced the blades on `arm-claws`, and the Fin-Ray code is retired.

- **What changed.** You asked for a gripper that closes evenly, and chose GauravMM's "SO101 Robot Arm Fin-Ray
  Gripper" from MakerWorld. Its Fixed Jaw and Moving Jaw (the stock gripper body and moving jaw, cut short) took the
  stock gripper's place, with four TPU blade plates, two per finger, on eight M3 × 20. Its 3MF stays local (its
  licence doesn't allow sharing); committed measured constants stand in for it. It amended D1, D5, D6 and D8.
  *Otherwise:* sliding parallel jaws, a worm drive, or geared swinging fingers (the spec's approaches). *Cost to
  switch:* it is switched: §7.
- **The range (Task 3, R3, R15):** −16.5° to 100°: the blades first touch at −16.6°, and the jaws open to the official
  100° with at least 1.35 mm to spare. The closed end replaced the official −10°; you calibrate it with the ridges
  meshed.
- **The tool point (Task 5, R18, R19):** on the fixed finger's ridged face, `FINRAY_GRIP_DEPTH` 5.6 mm back from the
  fingertips, at (−14.14, 0.3, −102.78) mm in the gripper frame. `ARM_TIP_CLEAR` went from 3 to 5 mm: the sim's
  settle and sag ate 3 mm, and the floor then carried the arm.
- **The masses (Task 6, R4):** Fixed Jaw 55.5 g, Moving Jaw 14.7 g, each blade 7.9 g: 70.7 g more at the hand, and
  575.2 g of arm above its base.
- **The stow (Task 6, R35):** with the heavier hand, D5's stow failed its torque rule at the elbow, 0.293 N·m against
  its 0.243 cap. That led to the folded stow (§9), which replaced D5's search; Task 8 didn't re-run it.
- **`PICK_OPEN` (Task 7, R24, R26, R27):** 39°. The opening is the narrowest gap over the whole height the open
  fingers pass the item, from the tool point's level to the item's top, not at the tool point alone. That gave 26°,
  where the moving finger landed on the item's top edge and shoved it 13.3 mm. *Cost:* the jaws opened 13° wider
  (39° against 26°).
  The twin jaws open 25° (§7).
- **The heaviest item (Task 6):** 640 g at the tool point at the zone's far corners, limited by `elbow_flex` at its
  sustained torque, at (340, 60) mm. It was measured with the Fin-Ray jaws, while the old stow was still in place.
  With the twin jaws it is 487 g (§7).
- **The wedge (spec F8, R25),** measured in the sim at 39°, at 5 pick points:
  - *"down":* the moving finger touches the item at none of them (at 26° it hit the top edge at the 4 corners and
    pushed the item 7.5–13.3 mm). At (300, 0) the fixed finger's box grazes the top edge, 0.23 mm deep, and moves
    the item 2.5 mm.
  - *"close":* every finger contact is within 0.9 mm of the item's top face: the moving box 4.06–4.32 mm deep, the
    fixed 3.39–3.45 mm. The rigid boxes pinch the top edges in a V, because they lie along the blades' ridge-crest
    line, which leans about 7.5° inward.
  - The pick still completes: the weld holds, only the item is touched, and the gripper servo holds 17–18 % of
    stall (33 % sustained).
  - Recorded, no box change: spec F8 asks only for a report, and the sim's grasp is a weld anyway (D6). Real blades
    bend.

---

## 7. Twin-jaw gripper (2026-12-03)

Design: `2026-12-03-arm-twin-jaw-gripper-design.md`. Plan: `../plans/2026-12-03-arm-twin-jaw-gripper.md` (D1, D2,
R1–R15). Build log: `.superpowers/sdd/2026-12-03-arm-twin-jaw-gripper/progress.md` (rulings "Ruling S…"); hand-over:
`task-G13-report.md` there.

You showed a gear-coupled claw on 2026-12-03 and said "just dive in", so every design call here is mine. It replaces
the Fin-Ray jaws and keeps the blades (Fin-Ray ruling R29). It was built before the camera and the stow (R30).
*Update:* the gear pair, the pin and the palm stand; the jaws now carry the claws (§11).

**The spec's calls (all mine):**
- **Approach 1, the photo's gear pair with pivoting jaws.** Jaw A on the servo horn, jaw B on a pin, a 1:1 pair of
  gear sectors. *Otherwise:* the photo's full linkage with parallel pads (four more pins and two to four more links
  at the wrist, rejected for weight), or a pinion reduction (keeps the squeeze, adds a part and doubles the backlash;
  the fallback had the grip check failed). *Cost to switch:* a new palm and jaws.
- **G1, the mechanism.** Jaw A turns on the servo shaft, where the moving jaw did: the gripper joint is unchanged. Jaw
  B turns on a parallel pin 2R along −x. The jaws mirror each other about x = 20.2 − R.
- **G2, where they meet.** R starts at 20.2 mm (the mirror plane on the wrist's twist axis) and grows in 0.5 mm steps
  until the pin's bosses clear the servo: 20.7 mm, so the mirror plane is 0.5 mm off the axis (S4). The gears are
  the smallest module that passes the tooth check.
- **G3, the palm.** Built from the official `Wrist_Roll_Follower_SO101.step`: its wrist seat and servo pocket kept,
  its finger cut away, jaw B's pin bosses and the camera's two bosses added. The cut is at z −37.5
  (`TWIN_PALM_CUT_Z`), higher than the spec's −48.4, because jaw B swings where the finger hung.
- **G4, the jaws.** Jaw A copies the official moving jaw's horn seat, horn screws and back pivot (cut at y −15,
  `TWIN_HUB_CUT_Y`). Jaw B turns on an M3 bolt through a 3.2 mm bore, a washer each side. Each jaw holds two blades
  as the Fin-Ray moving jaw did, ridged edges facing, tips down.
- **The builders' small calls** (G13): the pitch radius's search bound, 25 mm; the outer pin boss `MIN_WALL` thick;
  jaw B's hub disc radius 11 mm and web inner radius 10 mm; the fingertip clearance read from the blade STL.

**The plan's decisions:**
- **D1.** The "standard print class" is the link class, 5 walls and 40 % (also Fin-Ray R31). *Otherwise:* the frame
  class, 3 walls and 20 %, lighter but weaker. *Cost:* a reprint.
- **D2.** The teeth are sized at the servo's full stall, 2.94 N·m, not jaw B's half share: an off-centre item meets
  one finger first, and until the other arrives the whole stall crosses the mesh. At a 6 mm face, module 1 takes
  60.4 MPa, 1.25 56.8 and 1.5 62.0; module 2.0 (21 teeth) takes 45.9, under PETG's 47. The half share is 22.9,
  reported. *Cost:* bigger teeth, a few grams.
- **R1** the sectors on the gripper's −y side, between the servo and the −28 mm housing outline, leaving +y to the
  camera; **R2** 21 teeth with an equal profile shift (−0.141 modules) for the 41.4 mm centre distance; **R3** each
  tooth thinned 0.15 mm for backlash; **R4** the sectors cover the jaws' travel plus two teeth at each end; **R5**
  jaw B's teeth are jaw A's mirror turned half a pitch, since mirrored gears would put tooth on tooth; **R6** jaw B's
  axis is built like jaw A's, so its mimic multiplier is −1; **R7** the hold check's lever is the farthest blade
  point (90.4 mm), μ the sim's friction: margin 22.1 against 2; **R8** in the sim the gripper servo's armature is
  split half to each jaw, and the equality's solref is (2 × timestep, 1): the default let a 1.47 N·m squeeze bend
  the coupling about 0.4 rad; **R9** the pin is an M3 × 20 bolt, its head on the palm's −y face, its nyloc in a
  side slot in the inner boss, the bosses 0.2 mm wider than the hub and washers; **R10** the jaws build without the
  3MF, from the measured blade mount; **R11** the gripper parts' bed and nut-wall rows need the STEPs and name the
  fetch without them; **R12** the pick brings both jaws down symmetric about the item's centre; **R13** the tool
  point's fingertips are taken at gripper 0; **R14** a clash is touching at a whole degree, and the parts in the gear
  band keep `SERVO_CLEAR` from the servo; **R15** the sim's mirror check encloses each blade in a ±(15, 5, 34) mm
  box.

**The build log's rulings that changed a built thing:**
- **S4:** the pin bosses' radius is 5.66 mm, enough to hold the nyloc's walls; so R is 20.7, not 20.2. *Cost:* the
  mirror plane sits 0.5 mm off the twist axis.
- **S17:** the tooth stress counts the shifted, thinned tooth, about 28 % thinner at module 1.5 than Lewis's full
  tooth. That moved the gears up to module 2.0. *Cost:* a few grams.
- **S19:** jaw A's gear web has a relief over the servo's six case pegs (radius 17.5 mm, floor y −19.8), which stand
  1.2 mm into the gear band. *Otherwise:* raising the web's inner radius (which leaves 0.75 mm) or moving the band's
  face (which narrows the face to 4.5 mm, under the 6 mm the teeth need). *Cost:* jaw A's web is 4.3 mm thick over 3.3 mm of radius.
- **S22:** each jaw's body backs its gear web along its whole inner edge, so no thin free rim weakens the teeth.
  *Cost:* a few grams.
- **S24:** the jaws' travel starts where the blades meet, −5°, not the search box's −30°.
- **S25:** the pin bolt's whole shank, tip included, clears the servo and jaw A at every degree.
- **S26:** the palm's top plate stops jaw B at 96.63°, so the range ends at 96°; the wrist seat stays whole.
  *Otherwise:* a 69.9 mm³ chamfer for about 3–5° more. *Cost to switch:* one line in `gripper_palm.build()` and the
  seat test's region.
- **S31:** the wrist roll is narrowed to −92° to 97° (189°), instead of trimming the gear sectors. A twin gripper is
  the same turned half a turn, so 180° reaches every grasp. The least clearance inside is jaw B's 1.018 mm at −92°.
  *Otherwise:* trim the sectors, redoing the gears, fits and masses. *Cost:* about 130° of roll the arm never needed,
  and the real servo's limits must be set (§1).
- **S33:** the pick's IK no longer chooses a side: the symmetric gripper has nothing to choose.
- **S34:** you asked for the camera as far back as it goes (2026-12-04), so its wrist clearance is taken over S31's
  window, not a full turn. *Cost if the limits aren't set:* the camera can hit the wrist.
- **S35:** the READMEs carry the wrist-roll limits, the palm's 0.272 mm running gap to the wrist bracket (the stock
  part's own; it can rub if the palm prints oversize) and the gripper's mass.

**G13's numbers** (the hand-over before the camera; today's in brackets where the camera changed them): pitch
radius 20.7 mm, mirror plane x −0.5 mm; gears module 2.0, 21 teeth, 6 mm face; teeth 45.9 MPa at full stall; hold
margin 22.1; range −4.8° (the blades 0.019 mm apart) to 96°; wrist roll −92° to 97°; `PICK_OPEN` 25°; tool point
(−0.5, −0.1, −102.68) mm, 10.7 mm back from the fingertips, 0.51 mm off the roll axis; pin bolt M3 × 20. Masses:
palm 42.6 g (45.7 g with the camera's bosses), jaws 20.4 and 19.7 g, four blades 31.6 g, eight blade screws 12.8 g,
the pin with its nut and washers 2.34 g: 129.4 g (132.5 g), against the 114.6 g it replaced, a reported row.
Today, with the camera and the fold, a 150 g item needs 0.592 N·m at the elbow at worst, of its 0.970 sustained, and
the heaviest item at the far corners is 487 g (Fin-Ray Task 8).

---

## 8. Wrist camera (2026-12-03 to 2026-12-05)

Design: `2026-12-03-arm-wrist-camera-design.md` (C1–C9; its decisions M1–M8). Plan:
`../plans/2026-12-03-arm-wrist-camera.md` (rulings R1–R11). Build log: `.superpowers/sdd/2026-12-03-arm-wrist-camera/progress.md`
(rulings "Ruling P…"); hand-over: `task-C10-report.md` there.

An Orbbec Gemini 336 (99 g) on a printed bracket on the gripper. Its STEP was downloaded with your yes on
2026-12-03 and stays local.

**Your choices (2026-12-05):**
- **M1:** the gripper's +y face, the side away from the gears, raised like the LeRobot SO-101's wrist-camera mount,
  the depth pair centred on the jaws' mirror plane, tilted toward the fingertips, rolling with the gripper.
- **M3 (P17):** the camera's inner face 65 mm from the roll axis. It was 55 mm (my call). At 65 mm, with the jaws
  open, the colour frame is clear, and the grasp view is better. *Cost:* about 1 N·cm more on the wrist roll.
- **M4:** the colour lens's quarter rule, each pick on its own; the depth imagers are reported.
- **M8 (P17):** clear when open: with the jaws fully open, the palm, the fingers and the wrist stay out of the
  colour lens's frame.

**My calls in the spec:**
- **C1:** the camera is a part of its own, its solid from Orbbec's STEP, 99 g.
- **M2, its height:** the package's top (camera, plug head, bracket) at the wrist-flex axis, 61.1 mm up the gripper,
  lowered only if the wrist roll needs it. It didn't. *Otherwise:* lower: 25 mm lower puts the item about 84 mm from
  the lens, under the depth minimum, and partly out of every lens's view.
- **The cable's bend** up the arm is covered by the wrist flex's slack loop (2026-12-05).
- **The port end:** the camera may turn 180° so its USB-C end points along the cable's route; software rotates the
  image. The search took the port toward −x.
- **M6, the bracket:** PETG at the link class (R10), a plate on the camera's back screwed into its two M3 holes (the
  screws never longer than the plate plus 3 mm), and a raised web to two M3 bosses on the palm, nuts in the bosses.
  Its rules: nothing above the package's top, no ray hidden, clear of the open colour frame, 3 mm from the jaws and
  the wrist, and at 5 g within half of PETG's yield at its root.
- **C3, the grasp view:** the item box posed as at each of the 25 pick poses; each pick judged on its own; at the
  grip, the palm and fingers block at most a quarter of the item rays.
- **M5, the ranking** among the poses that pass: the fewest item points out of view, then the smallest depth share
  hidden, then the smaller tilt, then the port toward −x.
- **M7 and C4, the stow:** the stowed gripper is fully open, closed only as a fallback (P13). The look-ahead ground
  is 0.5–2.0 m past the front feet and within ±0.3 m of the centre line, with the legs in `stow_leg_poses`.
- **C8, the cable:** USB-A to USB-C along the links with zip ties or small printed clips, a slack loop at each joint,
  out of the base's rear to a Jetson USB-A port, the way the pan servo's lead runs.
- **The right-angle plug (P14, 2026-12-05):** see below.
- *Otherwise considered:* a 45 mm stand-off clears the roll (6.5 mm) but the fingers hide more from the depth
  imagers; 75 mm is clear when open up to a 19° tilt; tilts 7–20° all pass the grasp view. The spec's approach 1,
  "beside the fixed jaw", was replaced by M1.

**The plan's rulings** (some revised by later rulings, as the plan marks):
- **R1:** `VENDOR["gemini_336"]` has no file: `cad.wrist_camera` owns the STEP, so the mass report doesn't fuse its
  20 solids, field-of-view cones included.
- **R2:** the camera's solid is the convex hull of its STL; its inertial comes from the STEP's kept solids.
- **R3:** the URDF's `wrist_cam` frame has no mass; the camera's mass is in the gripper link.
- **R4:** every gap point must be in view of every lens (P10 later counted the item points out of view instead, and
  M5 ranks by them).
- **R5:** the palm takes the old fixed jaw's place in the grip rule; the fingers' rules became the colour lens's
  quarter (M4).
- **R6:** "the grip" is the last whole degree at which a finger touches the item.
- **R7:** the wrist-roll clearance, first over a full turn, then over the joint's −92° to 97° (P2, S34).
- **R8:** the +y side first, the port toward −x first; M1 then fixed the side at +y.
- **R9:** the camera stood off the widest gripper part; M3 replaced that with the 65 mm stand-off.
- **R10:** the bracket's print class is the palm's, the link class.
- **R11:** the pose search doesn't hold the camera within 60 mm at wrist roll 0; the stow checks that band (§9).

**The build log's rulings:**
- **P14, the right-angle plug:** its cable turned along the camera's back, toward the wrist. A straight plug and its
  bend kept the stowed camera outside D5's 60 mm band at every wrist roll (66.5 mm at best); with the right-angle
  plug it is 44.9 mm at best. *Cost:* about $5 of cable, and the plug's size (`CAMERA_PLUG_RA`, an estimate) is
  re-measured from the one you buy.
- **P17:** your 65 mm stand-off and the clear-when-open rule (M3, M8). Measured at 65 mm: the colour frame clear,
  the depth frames 0.4–1.1 % covered at tilt 19°.
- **P21–P23** moved test bookkeeping: two stow tests to the stow plan, the collision cover test to the camera's
  boxes, the stow parts' list updated.
- **P24:** the camera collides as two boxes, one for the camera, bracket and screw heads, one for the plug and the
  cable's first run. One box had its nearest contact in an empty corner, more than 24 mm from any real part.
- **P25:** the sim's 150 g test holds each joint to its own servo's sustained torque (2.45 N·m for the STS3250 on
  the shoulder lift, 0.970 for the STS3215s). It had held the shoulder to the STS3215's.

**C10's numbers at the stored pose** (`CAMERA_POSE`: side +y, port −x, tilt 20°, stand-off 65 mm):
- the item 112.87 mm from the colour lens, past the depth imagers' 100 mm minimum;
- the colour lens: at worst 0.087 of the gap and 0.097 of the item hidden (0.25 allowed); 149 item points out of its
  view;
- the depth imagers (reported): gap 0.275 and 0.188, item 0.113 and 0.157;
- the palm blocks 0.000, and at the grip 0.120 is blocked (0.25 allowed);
- with the jaws open, the colour frame 0 covered, each depth frame 0.031;
- the camera package with its bracket and screw heads clears the jaws by 12.10 mm (jaw A at 91°) and the wrist by
  3.75 mm (3 required); in the stow band it is 44.90 mm from the centre line at roll −87.5°;
- 111.83 g with the bracket, four screws and two nuts, the plug and cable left out; the gripper link 214.87 g;
- the cable's route 1570 mm, in 13 legs, so a cable of at least 1.6 m (Fin-Ray R39).

**The user's camera and a stronger plate (2026-12-07).** The user test-printed the bracket's plate on its own:
- **The holes 46 mm apart.** On the user's camera the back holes sit farther apart than Orbbec's STEP and drawing
  give (45.0). A test plate at 46 mm fitted ("the 46mm apart worked"), so `CAMERA_HOLE_SPACING` is 46.0 and
  `CAMERA_BACK_HOLES` keeps the STEP's y and z, 46 apart about the STEP's holes' middle. `test_features_are_params`
  still reads 45 off the STEP and checks the params against it.
- **The plate 5 mm.** The user asked for a thicker plate so the web joins it on more and the bracket doesn't break
  there. Of three ways, they chose `CAMERA_PLATE_T` 5.0 with the camera screws' heads sunk `CAMERA_HEAD_SINK` (2.0)
  into counterbores (`cad.fasteners.counterbore`). Plate and heads stand 6 mm off the back face as before, so the
  search's slab and `CAMERA_POSE` don't change. Not chosen: a plain 5 mm plate (the camera 2 mm lower, its pose and
  all that follows re-measured), or one thicker only at the web (its 3 mm ends 2 mm off the bed in the print). The
  foot stays `CAMERA_BRACKET_T` (3.0), and the camera screws M3 × 6 (3 mm under each head, 3 into the thread).
- **My call:** the plate reaches 5.9 mm past each hole's axis (`_PLATE_HALF`, 4.7 before), so MIN_WALL rings each
  counterbore: it is 57.8 × 18.9 × 5 mm (54.4 × 17.7 × 3). Its section where the web joins it bends about 3 times
  less (w t² 18.9 × 25 against 17.7 × 9). *Otherwise:* keep 4.7 and name a thin-wall exception, a 1.8 mm wall
  round each counterbore at the plate's end.
- **What changed with it:** the bracket 12.46 g (9.99), the camera with its bracket, screws and nuts 114.30 g
  (111.83, `CAMERA_INERTIAL` re-measured), the gripper link 217.34 g (214.87), the arm on the pan 709 g (707). At
  5 g the root takes 4.30 MPa (4.18; 23.5 allowed). The clearances (the wrist 3.75 mm, the jaws 12.10 mm), the rays
  and `CAMERA_COLLISION` are unchanged. On the pan, at 2× the worst pick's tipping, the tower's rear ribs take
  40.9 MPa (40.8; 47 hard) and the collar 253 N (252, its reported row still about 1 % over its 250). The
  sim's stowed numbers in §10 were not re-run for the 2.5 g. The build: 167 of 167 hard checks pass.

**The bracket in ASA (2026-12-07).** The user printed the 46 mm bracket with its 5 mm plate in ASA, 8 g out of their
slicer, and asked for the CAD to say ASA. `wrist_cam_bracket` is now ASA at the palm's print class (5 walls, 40 %):
11.09 g by the mass model (12.46 in PETG). Their 8 g print used lighter settings than the class; the model keeps the
class's, so it reads about 3 g heavy, the safe side for the arm's servos. The geometry is unchanged.
- **My call: the root's limit.** The check was `PETG_YIELD_MPA / 2`, 23.5 MPa: PETG's in-layer yield, halved for
  loading across the layers. The params have no in-layer figure for ASA; `ASA_STRENGTH_MPA` (30) is already its
  across-the-layers (Z) strength at the low end. I hold the root to `ASA_STRENGTH_MPA / 2`, 15 MPa, keeping the half
  as margin on a part the camera hangs from. At 5 g the root takes 4.26 MPa (4.30 in PETG). *Otherwise:*
  `ASA_STRENGTH_MPA` itself, 30 MPa, the like-for-like rule.
- **What changed with it:** the camera with its bracket, screws and nuts 112.93 g (114.30, `CAMERA_INERTIAL`
  re-measured), the gripper link 215.97 g (217.34), the arm on the pan 708 g (709). On the pan, at 2× the worst
  pick's tipping, the tower's rear ribs take 40.8 MPa (40.9) and the collar's near end 27.1 (27.2); the collar's
  253 N is unchanged. The filament: PETG 1557 g (1569), ASA 479 g (468, with the parts sheet's deck). The pose, the
  clearances, the rays and `CAMERA_COLLISION` are untouched. The sim's stowed numbers in §10 were not re-run. The
  build: 165 of 165 hard checks pass.

---

## 9. The folded stow (2026-12-04 to 2026-12-06)

Design: `2026-12-04-arm-stow-fold-design.md`. Plan: `../plans/2026-12-04-arm-stow-fold.md` (rulings SR1–SR10).
Pre-flight: `.superpowers/sdd/2026-12-04-arm-stow-fold/preflight.md` (F1–F20). Build log: `progress.md` there
(rulings "Ruling S…"); results: `task-S8-report.md` there.

**Why.** D5's stow failed its elbow torque with the Fin-Ray hand (§6), and the camera needs to look ahead while the
robot walks. The arm now folds with its forearm on a TPU pad bonded to the upper arm, the pose of the SO-101's own
rest photo, and the elbow's weight goes into the pad.

**Your decisions (2026-12-04),** as the fold spec records them:
- **The lidar is gone.** You dropped it, so the wrist camera is the robot's only sensor. While the robot walks, the
  stowed arm must point the gripper and its camera forward, so the camera sees the ground ahead.
- **The fold.** The arm sits on itself while walking, like the original SO-101. You asked what the load would be "if
  the arm just sat on itself", then chose it.
- **About 15° down, so the camera sees farther.** You picked this over the 35°-down variant, which passed at the
  time. The reason was the camera's view, so the 15° is aimed on the camera's optical axis. On 2026-12-06 it proved
  out of reach with the camera as mounted (F2, below).
- **The gripper gets lighter later.** You chose this stow from the table that priced it at about 40 g, with the
  weight cuts left for later.
- **The stock servos stay** ("as is for now"). You were shown STS3250 swaps at the elbow and at the wrist, and didn't
  take them.
- **The folded gripper reaches past the front feet line.** You were shown 47–75 mm before choosing; it was measured
  at 75 mm with the Fin-Ray gripper.

**Your two decisions (2026-12-06):**
- **F1, the open jaws.** No stow passed D5 at wrist roll −90°, the only roll the camera allows: fully open, the jaws
  stand out to |y| 111.9 mm, past the 60 mm band; closed, they come 2.2–2.6 mm from the wrist (3 mm needed) and hide
  12–44 of the 112 look-ahead points. You chose option (a), letting the open jaws stick out past the 60 mm band when
  stowed ("Yes, go with (a)"). The limits on that, ±120 mm and only above the legs' top plus 3 mm, are my calls
  (below). *Otherwise:* (b) a 1 mm wrist exemption with the jaws at 29° or less, likely failing the look-ahead;
  (c) closed jaws with two rules relaxed; (d) reopening the camera's mount. *Cost:* the stowed arm is about 225 mm
  wide at the jaws, still inside the front feet (|y| 172.5 mm).
- **F2, the camera's look.** At roll −90° the camera looks 20° below the gripper's approach, which points down, so
  15° can't be had. You accepted about 20°; the stow lands at 20.3°. *Otherwise:* a camera tilt of 14° or less
  (reopening the camera's mount), or letting the approach rise 5° above level. *Cost:* a lighter gripper no longer
  buys a 15° camera; the grams row says "no 15 deg pose".

**My calls in the fold spec:**
- No official SO-101 part is cut, drilled or reprinted for the rest.
- The lidar mast stays an obstacle until the lidar-removal branch merges; the search runs again after that merge.
- The stowed gripper is fully open (P13).
- Your 15° (above) is measured on the camera's optical axis, because your reason was the camera's view, "so the
  camera sees farther". It is the ranking's aim, not a rule.
- The open jaws' band under your (a): past ±60 mm only above the legs' top plus 3 mm, the clearance the legs already
  need (stow ruling F1), and within ±120 mm (`ARM_STOW_JAW_HALF_Y`: the measured 111.9 plus 8).
- `ARM_STOW_FRONT_REACH` 80 mm past the front feet for the gripper and what rides on it (the measured 75 plus 5).
- `ARM_STOW_SEAT_MIN_NM` 0.05 N·m: the elbow's gravity must push into the rest by that much, so walking bounces don't
  lift it off.
- The sim walks twice at the tripod's top speed: once at the servos' full limits, once at the stow caps.
- The ranking: the camera pitch closest to 15° down, then the lowest arm CoM.
- The pad is TPU (the builder chose a bond over a clip).
- The elbow is commanded at its measured seat, never past it.
- Unfold elbow-first, fold back in reverse.

**The plan's rulings:**
- **SR1:** the pad goes on the upper arm, under the forearm's wrist-servo holder, which meets the upper arm at about
  92° bare; it is bonded, its back cut from the official part's surface, since a clip needs room the fold doesn't
  have.
- **SR2:** the pad is 4 mm thick (`MIN_WALL` is 3), so the TPU gives a little, printed at the feet's class.
- **SR3:** the search steps the wrist flex 1° and the lift 5°, at rolls of −90°, 0 and 90°; only −90° can pass.
- **SR4:** the torque rule passes if some pad force keeps every servo within its cap with the elbow pushing into
  the rest; the rows report each servo with the elbow holding nothing.
- **SR5:** the weight gap is grams off at the tool point; with no pose near 15° the row says so, with the least
  pitch.
- **SR6:** the sim starts stowed with the stow caps; the pick lifts them before it leaves and sets them again after.
- **SR7:** the unfold waypoint is the stow with the elbow 30° open (`PICK_UNFOLD_DEG`).
- **SR8:** the sim's rest is a contact-only pair, a thin face on the upper arm and a 5 mm sphere on the forearm,
  meeting exactly at the seat; the arm's boxes would meet early.
- **SR9:** a fold clearance holds the forearm 3 mm from the upper arm except at the pad and the elbow's own joint.
- **SR10:** the stowed gripper is fully open; the pick still opens 25°.

**The pre-flight (F1–F20):** F1 and F2 were yours (above). The rest were the controller's rulings on the plan
before it ran:
- **F3** "points down" needs the approach's z below −1e-9, not below 0 (a level pose passed on rounding);
- **F4** the rest counts only with the elbow within 0.05° of its seat;
- **F5** the tests each task breaks are named in that task;
- **F6** the pick lifts the stow caps (moved into S6), and the 150 g test runs without them;
- **F7** on the way back the jaws reopen at the waypoint, and the last move is the elbow alone;
- **F8** the stow rules live in one table, used everywhere;
- **F9** two weak tests made exact (one checks a stubbed 38 g gap to 0.1 g; the other ranks through one sort key);
- **F10–F17, F20** small fixes: a grep list, dead code removed, plan text, the pad's size and its adhesive recorded,
  one gripper-link list, a lazy import between `cad.arm` and `cad.arm_rest`, a produced function named, two weak
  tests noted or tightened;
- **F18, F19** information: after you dropped the lidar (2026-12-04, above), `main` took it off (14ad1f5, the
  mast's foot kept as the kill-switch cradle), but this branch still has the mast, so expect a conflict by
  `LIDAR_SCAN_Z` at the merge; and the stow waited for the camera's hand-over.

**The build log's rulings that changed a built thing:**
- **S2-1:** the bare seat is the exact 90.72°, measured with the same kernel as D5's rows, not the plan's
  tessellated "about 92°".
- **S2-2:** the pad is two cheek pads, one part and one print, each 4 mm TPU bonded to its own cheek and cut to its
  surface; their faces share one plane, so the forearm meets a line across both. Two collision boxes.
- **S2-3:** the pad is checked over the lifts the robot commands, up to 65° (`ARM_REST_LIFT_MAX_DEG`), and every pick
  waypoint stays at or under it (the picks reach 54–61°). The joint keeps its official ±100°. No 4 mm pad clears the
  shoulder above 70°. A software limit is your call (§1).
- **S5-4:** the grams search scans 0 to 500 g in 1 g steps to the first pass, then bisects to 0.1 g, since the
  passing set isn't one interval.
- **S7-1:** an arm box is apart from an obstacle if it is apart from either of the obstacle's two bounding boxes. The
  unfold waypoint stays at 30°; its path clears the robot by 8.0 mm.

**S8's numbers** (`ARM_STOW_DEG` (0, −70, 88.28, −18, −90, 96)°, at `4886389`):
- the build: 148 of 148 hard checks, 28 of 34 reported rows;
- the elbow's seat 88.28° with the pad (90.72° bare); the fold's nearest pair 3.58 mm, the arm's clearance 3.73 mm;
- the gripper 28.1 mm past the front feet (80 allowed); the open jaws to |y| 111.9 mm, their lowest point past
  60 mm at 153.6 mm, over the legs' 128.8 + 3;
- the camera 20.3° down, the approach 0.28° down, straight ahead; all 112 look-ahead points in view;
- the pad's push 8.7 N; the shoulder lift 0.260 of its 0.613 N·m cap, the wrist flex 0.221 of 0.243 (91 %), the
  elbow 0;
- in the sim at 0.16 m/s: seated after the first second, within 0.48° of the stow at full limits and 0.69° with the
  caps; the wrist flex's mean 0.221 N·m; the elbow 0.127 N·m (52 % of its cap) because the soft contact lets the
  forearm sink about 0.25°;
- the unfold path 8.0 mm from the robot, the closest arm-to-arm pair 3.01 mm at the stow;
- the robot's CoM (13.72, 0.26, 46.37) mm, the tripod's margin 109.8 mm (113.0 without the arm).


---

## 10. Merged with `main` (Task 10, 2026-12-06)

`main` (`ad1f00b`) was merged into `arm-finray` (you chose "Merge main in first" over a rebase, so the commits the
earlier sections cite keep their IDs). It brought the leg redesign with the 210 mm tibia, the closed-box ASA body,
the lidar's removal (its mast foot is the kill cradle), the hip fan's removal, the slicer-like mass model (R68),
the robot's masses and BOM (R66) and `sim-bam-armature` (armature 0.0261, the STS3250 at 40 % sustained, the CAD's
looks in MuJoCo). Build log: `.superpowers/sdd/2026-12-03-arm-finray-gripper/task-10-report.md`.

**What moved under the arm** (before, at `3e1515e` → after the merge):
- **The stow** holds every rule at the same `ARM_STOW_DEG` (0, −70, 88.28, −18, −90, 96)°: the arm's clearance
  3.73 mm, the fold's 3.58 mm, the gripper 28.1 mm past the front feet, the open jaws to |y| 111.9 mm. The legs'
  top rose from 128.8 to 136.0 mm with the longer tibia; the jaws' lowest point past 60 mm is still 153.6 mm high,
  now 17.7 mm over it (24.8 before). The camera's look-ahead still sees all 112 points over the new legs.
- **The stow caps:** the STS3250's is 0.49 N·m (25 % of its 1.96 sustained; 0.6125 before), 0.1 of its stall
  through the torque-limit register (0.125 before). The shoulder lift holds 0.260 N·m stowed, 53 % of it (43 %
  before). The wrist flex's 0.221 N·m (91 %) and the pad's 8.7 N are as before.
- **The pick:** 150 g needs 1.371 N·m at the shoulder lift, 70 % of its 1.96 sustained (56 % of the old 2.45); the
  elbow's 0.592 of 0.970 is as before. The heaviest item at the far corners is 415 g, limited by the shoulder lift
  (487 g by the elbow before). The pick's CoM margin is 192.7 mm (196.3 before). The pick poses clear by 3.11 mm,
  as before. The unfold and above paths still clear over the whole zone: at (260, 60) jaw B's box touches the LF
  knee lead's keep-out by 1.51 mm at the "above" pose (2.09 mm before), and the exact solids clear it.
- **The camera's** rows are as before: the wrist 3.75 mm, the jaws 12.1 mm, the grasp view's 8.7 % and 9.7 %.
- **The robot:** 4194 g without the arm (4520 g before: the leg redesign and R68), 4993 g with it (5317 g). The arm
  and its base weigh 799 g (798 g): the base with its pan servo 92 g (91 g) and 707 g on the pan. The CoM with the arm
  stowed is at (15.97, 0.28, 52.57) mm ((13.72, 0.26, 46.37) before), and the tripod's margin 107.8 mm (109.8; 113.7
  without the arm). The battery would have to sit at x −163 mm to centre it (−153 before).
- **The sim** (`main`'s servo model): at 0.16 m/s the stowed arm stays seated after the first second and touches
  nothing else. Its joints stay within 0.42° of the stow on full limits and 0.58° on the stow caps (0.48° and 0.69°
  before), worst at the landing. The wrist flex's mean is 0.223 N·m, 92 % of its cap (0.221, 91 %); the elbow's
  0.120 N·m, 49 % (0.127, 52 %); the shoulder lift's 0.264 N·m, 54 % of its new cap. The scripted pick still lifts
  the item 79.6 to 79.8 mm, the body drifting 0.89 mm at most (0.84) and tilting under 0.1°.
- **The wedge (spec F8)** with the twin jaws, at the 5 pick points: in "down" neither jaw moves the item (jaw A's
  box grazes its top edge, 0.01 mm, at (260, −60)). In "close" both jaws' finger boxes meet the item only within
  0.4 mm of its top face, 1.8 to 1.9 mm deep, with side normals: the boxes still pinch its top edges, now evenly
  from both sides. Closing slides it 0.9 to 3.0 mm. The gripper servo peaks at 47–49 % of stall while closing and
  holds at 4–5 % (33 % sustained). Every pick ends done. Recorded, no box change, as in §6.

**Calls I made at the merge:**
- **The gripper's palm and jaws keep the old mass rule** (walls on every face, `cad.part.printed_density`), not
  R68's slicer skin, so their mass row still compares them with the Fin-Ray parts on one rule (the Fin-Ray meshes
  have no print pose to lay a slicer's skin by). On R68's rule they would weigh 11.7 g less (the gripper about 121 g,
  not 132.5). *Otherwise:* switch `twin_jaw.part_masses_g` and `link_inertials` to `effective_density` and
  re-measure `TWIN_PART_MASSES_G` and `TWIN_INERTIALS`. *Cost:* the arm a little lighter, its margins a little
  wider, and the G7 row reading two rules.
- **The rest pad** follows R68, as its code already took `effective_density`: `ARM_REST_INERTIAL` is re-measured,
  1.725 g (2.125 before).
- **One sim-only contact, pinned.** R44's poses put the arm at 0 (its jaws stretched ahead) with each leg at its
  range ends. At the low stance, with the RF leg swung forward to coxa 42 and its knee folded to 160, the 210 mm
  tibia lifts the foot 0.28 mm into jaw B's collision box. Jaw B's meshes clear the foot by 3.7 mm, so the box is
  the coarse model, and the robot never takes that pair of poses. `tests/cad/test_urdf.py` lists it
  (`BOX_ONLY_TOUCHES`), and a test checks that the meshes clear it. *Otherwise:* refit jaw B's box, or drop the arm
  at 0 from those leg poses. *Cost:* a new box changes the sim's gripper; dropping the poses checks less.
- **The lidar's constants** (`LIDAR_SCAN_Z`, `LIDAR_XY`) went with the merge: nothing reads them now.

---

## 11. Claw gripper (2026-12-06)

Design: `2026-12-06-arm-claw-gripper-design.md` (K1–K10). Plan: `../plans/2026-12-06-arm-claw-gripper.md` (P1–P6).
Build log: `.superpowers/sdd/2026-12-06-arm-claw-gripper/progress.md` (pre-flight rulings R1–R3, then unnumbered
"Ruling:" lines); its task reports beside it. Branch `arm-claws`, from `main` at `bb23879` (the design); the plan
`8fd437b`, the build `07237db` to `b33b0f4`.

One TPU claw on each twin jaw, drawn in code from params, in place of the four Fin-Ray blades. The gear pair, the pin,
the palm, the camera mount and the gripper servo are as §7 and §8 built them. The gripper is 106.9 g, 14.0 g lighter
than the Fin-Ray twin gripper on the same rule, and it builds on a fresh clone: no build or check reads the designer's
3MF now.

**Your choices:**
- **The ask (2026-12-06):** "also after merging, lets implement a lighter gripper. Instead of having two pairs of
  finray claws, why don't we use the original so-101 grippers, but make them open and close from both sides instead
  of just one side of the mandible moving". The twin jaws already opened from both sides, so the new part is what
  holds the item: one claw per jaw.
- **The claws:** "TPU pads", then "use SO-ARM101 Pro Flexible Gripper", then **"Draw our own claws"**: our own curved
  TPU claws in the style of Seeed Studio's SO-ARM101 Pro Flexible Gripper, a shell with ribs inside, in the SO-101
  jaw's outline, so they bend round what they hold. Both jaws keep moving through the gear pair. You said "Looks
  right" to the design's playback.
- **The gears stay spur (2026-12-07).** You asked "lets use herringbone". You were shown the project's Lewis check
  (`cad.twin_jaw.tooth_stress_mpa`, on the normal module, with virtual teeth z/cos³β and no credit for load sharing)
  against the spur's 45.9 MPa at full stall (PETG 47), with the 6 mm face:

  | Helix angle β | Stress at full stall | Teeth of overlap |
  |---|---|---|
  | 15° | 46.7 MPa | 0.26 |
  | 20° | 46.9 MPa | 0.35 |
  | 25° | 47.1 MPa | 0.45 |
  | 30° | 47.6 MPa | 0.55 |
  | 35° | 47.9 MPa | 0.67 |

  You replied "if it's not stronger at this size then no". The sectors stay spur, as §7 built them.

**The design's calls (mine, marked "my call" in the spec):**
- **K1, the claw's shape** (your choices above; the rest mine). The side outline follows the stock SO-101 moving jaw's
  finger, its back curve and its taper, stretched along its length so the tip lands where the blade tips were. Its
  points are taken once from `Moving_Jaw_SO101.step` and recorded in params (`CLAW_STOCK_OUTLINE`), so the claw builds
  without the STEPs. A gripping wall and a back wall joined at the tip, with ribs across between them. Fine ridges on
  the gripping face, no separate pads. The claws meet tip to tip, as the stock jaws pinch at their tips. 20 mm wide
  along the hinge (the blade pair: 27 mm), centred where the blades' middle was. TPU 95A, printed on its side, every
  wall and rib at least two extrusion lines.
- **K2, the mount.** A root block seats in one slot of the jaw's carrier, which had two. Two M3 screws per claw, four
  in all against the blades' eight. They run along the hinge from the near ear through the root into a tapped hole in
  the far ear, no nuts, on the blades' bore lines (mesh x ±6, y −25.5). The far ear threads at least 6 mm, the blades'
  tapped engagement.
- **K3, the tips.** At gripper 0 the claws' lowest point within 2 mm of the blades' z −113.375, and their farthest
  point from the hinge within 2 mm of the blades' 90.4 mm, so the reach, the camera's view and the stow band stay near.
- **K4, closing.** The claws meet on the mirror plane between −4.9° and −4.1°, so the travel's closed end, the meeting
  rounded down to a whole degree, stays −5° and the gear sectors, the servo keep-out and the palm's swing room stay as
  built.
- **K6, the masses.** Every printed part of the gripper on R68's slicer rule. The hard row: lighter than the Fin-Ray
  twin gripper on that same rule, recorded before the blades went.
- **K8, retiring the Fin-Ray code.** `cad/finray.py`, `cad/finray_fit.py`, their tests and the params measured from the
  3MF that nothing reads went (`d71aad3`); the general mesh geometry moved unchanged to `cad/mesh_geom.py` first
  (`6d33ff7`). The READMEs ask for no 3MF (`8252d11`). `FINRAY_PART_MASSES_G` stays as a recorded figure for the
  114.6 g row.

**The plan's decisions (mine, P1–P6):**
- **P1, one part printed twice.** The claw is symmetric about its mid-width (mesh z 0), so jaw B carries the same part
  turned a half turn about its mesh y axis, quaternion (0, 0, 1, 0), which equals the mirror. One STL, ×2 in the BOM.
- **P2, the screws from the −z side.** The heads sit on the near ear, away from the gear band (mesh z 18 to 24); the
  far ear's face stays at z 21.0, so it fuses with the band arm as the blade carriers did. No screw head stands in
  the band.
- **P3, points from the tessellation** (0.05 mm), not the B-rep vertices, which miss the extremes of curved faces.
- **P4, the finger box** takes its axes from the best-fit plane through the ridge crests; the crests lie within
  `CLAW_CREST_FLAT` (1.0 mm) of it.
- **P5, the mass rule switched in Task 5, not Task 4,** so the geometry change was reviewed alone. After Task 6
  nothing called `cad.part.printed_density`, and it went.
- **P6, a known red window.** Through Tasks 4–6 the arm-level pins downstream of the gripper (the camera, the stow, the
  pick, the sim's percentages, the R52 touch, `mass_properties.json`) could read red. Task 7 re-measured them and
  ended with the full build and suite green (`8d50296`).

**The builder's calls** (within K1, K2 and the spec's "left to the builder"; `a90e8e7`, `cf7dfbb`):
- the walls 1.68 mm (4 lines, `CLAW_WALL`), the ribs 1.26 mm (3 lines), five ribs 9.3 mm apart, square to the claw's
  length; a ridge every 4 mm, 0.8 mm high;
- a 5 mm near ear, so an M3 × 35 threads 9.0 mm into the far ear (6 needed) and stops 1.5 mm short of its face (1.0
  needed). From a 3 mm ear an M3 × 30 would thread exactly 6.0;
- the print class `"claw"`, 4 walls and 25 % infill;
- the neutral module's name, `cad.mesh_geom`.

**The build log's rulings that changed a built thing:**
- **The face angle (`a16fb92`).** The first drawing (`a90e8e7`) took K1's "grows 8 to 12 mm" at its floor,
  `CLAW_GROW` 8.0 (above about 9.5 the root reaches the mirror plane before the tips). At the 40 mm hold (gripper
  23.5°) each gripping face then stood 26.2° off the mirror plane, 52° between them, opening toward the tips, and the
  item touched near the palm. When the tips met, the faces opened 3.5° toward the palm. Holding an item in that V
  needs friction above tan 26.2° = 0.49 before any squeeze counts, which K5's margin (parallel faces) doesn't model.
  Counted that way its hold margin would have been 22.1 × (cos 26.2° − sin 26.2°) = 10.1, worked out for this record,
  not measured then. The ruling: the faces as near parallel at the 40 mm hold as the jaw allows. K1's 8–12 was an
  estimate of the reach that K4 now pins, so the bound was dropped and `CLAW_GROW` is reported. Parallel can't be
  had: the face line would pass within 0.7 mm of the hinge and break through the front screw's bore. The face now runs
  from the tip corner tangent to the wall round that bore:
  - the face at the 40 mm hold 26.2° → 15.3° (`CLAW_HOLD_FACE_DEG`; 15.276 at the hold, gripper 19.1°), the face's top
    touching first;
  - the faces' V when the tips meet 3.5° → 16.8°, wider than K1's "slight V";
  - `CLAW_GROW` 8.0 → 1.40 mm, against the spec's 8–12;
  - the claw 12.16 → 11.25 g on the rule of the time (11.2 g on the slicer rule).

  The wall round the bore stays 4 lines: 3 lines would give 14.0°, 2 lines 12.7°. That wall takes the face's push
  into the screw, and 1.3–2.6° buys little against a squeeze test. *Otherwise:* the first shape. *Cost to switch:* a
  few params, then the claw's tests and the re-measures again.
- **The hold, V counted (R4 for Task 4).** K5's margin μτ/(L m g) assumes parallel faces. With the 15.3° V, each face
  holds by μ cos θ − sin θ in place of μ. The margin is 22.1 on K5's model (the lever 90.4 mm, as the blades') and 15.49
  V-counted, a reported figure; the least allowed is 2.0.
- **The carrier (R3 for Task 4, corrected in Task 4's report).** Does jaw A's carrier stand past the claw's face line
  where the item would meet it first? My ruling's slope (0.3466, tan 19.1°) was wrong. The face line fitted through the
  crests is x = −7.653 + 0.0680 y in jaw A's mesh frame. Over the carrier's span (y −30.2 to −15) the carrier stands
  0.99–2.03 mm past it, but the scripted item's top meets the face at y −48.5 to −62.3, 18.3 mm or more below the
  carrier. No cut: the answer is the same on either line. Re-measured after the meeting moved (`6a10f9a`): x = −7.678
  + 0.0671 y, the item's top at y −48.74 to −62.48, 18.5 mm below. *Cost if a taller item is ever scripted:* a chamfer
  on the carrier.
- **Where the claws meet (`6a10f9a`).** At first (`cf7dfbb`) the tip corner sat on the mirror plane at exactly −4.5°,
  a point of the range's 0.1° grid, so the range's closed end held on a gap of 3.2e-7 mm, under the frames' mirror
  error (about 1e-5 mm). The review's fix puts it at `CLAW_MEET_AT_DEG` −4.54°, inside K4's window and off the grid.
  The claws meet at −4.5396°; the range stays (−4.5, 96.0)°, with the tips 0.1229 mm apart at −4.5°. The travel stays
  (−5, 100)°, the wrist roll (−92, 97)°.
- **The grip depth (`cf7dfbb` → `6a10f9a`), a ruling revised.** The first ruling kept `CLAW_GRIP_DEPTH` 11.0 mm,
  rounded to the nearest 0.1: the lower fingertip then cleared the ground by 4.956 mm, 0.044 under `ARM_TIP_CLEAR`'s
  5.0. The revised ruling rounds down to the 0.1 that keeps the clearance at or above 5.0, a floor. Newton steps find
  10.876 mm; 10.9 leaves 4.98 mm; 10.8 gives 5.073 mm (the finger boxes lowest; the claws 6.43). `TWIN_TOOL_POS` z
  −102.68 → −101.96 mm. The blades' `FINRAY_GRIP_DEPTH` was 10.7.
- **`PICK_OPEN` 25° → 22° (`cf7dfbb`).** It needs 60.8 mm up the item's side; at 22° the claws are at least 62.5 mm
  apart there, at 21° 60.5.
- **The finger boxes (`cf7dfbb`, `6a10f9a`, P4).** Re-fitted over the claws: half-sizes (34.3, 13.5, 14.4) →
  (34.5, 10.0, 10.2) mm. The mirror test cuts jaw B's placed claw against jaw A's mirrored with a 1e-3 mm fuzzy
  tolerance (accepted: the frames mirror to about 1e-5 mm, and the exact cut of near-coincident faces returns the whole
  solid).
- **The pre-flight's R1–R3** are bookkeeping: R1, once the claws were on, the Fin-Ray slicer figure became a recorded
  literal (`test_finray_slicer_baseline_is_recorded`); R2, the arm's mass literal in `tests/cad/test_so101.py` is
  re-measured by whichever task moves it; R3, no co-author line in any commit.

**The numbers** (with the blades, §10 → with the claws, at `8d50296` and `b33b0f4`):
- **The gripper's mass:** 106.9 g on the slicer rule: the palm 38.3, jaw A 17.8, jaw B 14.9, the two claws 11.2 each,
  their four M3 × 35 11.2, the pin with its nut and washers 2.34. Against `TWIN_FINRAY_SLICER_G` 120.9 g, the Fin-Ray
  twin gripper on the same rule (hard; the spec's estimate was about 120.8, Task 1 measured 120.944), and the 114.6 g
  of the one-sided Fin-Ray gripper (reported; it now passes). The spec put the claw gripper at about 103–106 g. On
  the old walls-everywhere rule the claw gripper read 117.9 g at Task 4 (`cf7dfbb`), against 132.5.
- **The arm:** 681.1 g on the pan (707), 772.9 g with its base (799), the base 91.8 g. The robot 4993.0 → 4967.3 g
  (4194 g without the arm).
- **The grip:** the hold margin 22.1, V-counted 15.49; the range (−4.8, 96.0)° → (−4.5, 96.0)°, jaw B's claw carrier
  meeting the palm's top plate by 97° as before; at gripper 0 the claws' lowest point at z −112.761 mm (0.61 mm off
  K3's −113.375) and their lever 90.400 mm; the tool point (−0.5, −0.1, −102.68) → (−0.5, −0.1, −101.96) mm.
- **The camera:** the pose unchanged (port −x, tilt 20°); the jaws 12.10 mm and the wrist 3.75 mm from it, unchanged;
  the grip block 0.120 → 0.073 (0.25 allowed); the colour lens's gap hidden 0.087 → 0.000, the item 0.097 → 0.033; the
  depth imagers' gap 0.275 and 0.188 → 0.250 and 0.250, the item 0.113 and 0.157 → 0.067 and 0.093; the open frame's
  depth share 0.031 → 0.027 and 0.026 (the colour frame 0); the item 112.9 → 112.2 mm from the colour lens, 149 → 172
  item points out of its view; the stowed band 44.9 mm, unchanged.
- **The stow:** `ARM_STOW_DEG` (0, −70, 88.28, −18, −90, 96)° kept; every rule passes, and the search still returns it.
  Rule 5: the shoulder lift 0.260 → 0.231 of its 0.490 N·m cap (53 → 47 %), the wrist flex 0.221 → 0.200 of 0.243
  (91 → 82 %), the elbow 0; the pad 8.7 → 8.1 N, the elbow's push 0.745 N·m. The open jaws to |y| 111.9 → 111.7 mm,
  their lowest point past 60 mm 153.6 → 157.1 mm (the legs' top 136.0 + 3). The clearance 3.73 mm, the fold 3.58 mm
  and the gripper 28.1 mm past the front feet are as before.
- **The stowed walk** (0.16 m/s): within 0.42° → 0.38° of the stow on full limits and 0.58° → 0.43° on the stow caps,
  worst at the wrist flex at the landing; the wrist flex's mean 0.223 → 0.201 N·m (92 → 83 % of its cap); the
  elbow's 0.120 → 0.115 N·m (49 → 47 %); the shoulder lift's 0.264 → 0.234 N·m (54 → 48 %). Seated after the first
  second; it touches nothing.
- **The pick:** 25 of 25 points. 150 g needs 1.371 → 1.320 N·m at the shoulder lift (70 → 67 % of its 1.96
  sustained), 0.592 → 0.567 at the elbow. The heaviest item at the far corners 415 → 438 g, limited by the shoulder
  lift at (340, −60). The pick's CoM margin 192.7 → 194.1 mm; the pick poses clear by 3.11 mm, as before. At (260, 60)
  jaw B's box touches the LF knee lead's keep-out by 0.47 mm at the "above" pose (1.51), and the exact solids clear it
  by 3.11 mm.
- **The sim's picks** at (300, 0), (340, 60) and (260, −60): the item lifted 79.8–79.9 mm (79.6–79.8), the body
  drifting 0.73 mm at most (0.89) and tilting 0.080° at most.
- **The wedge (spec F8)** at the 5 pick points: in "down" nothing touches the item (jaw A's box grazed its top edge,
  0.01 mm, at (260, −60)). In "close" only the two finger boxes meet it, within 0.11 mm of its top face (0.4), 1.99–2.04
  mm deep (1.77–1.93), with side normals: they still pinch its top edges, evenly from both jaws. Closing slides it
  0.29 mm at the centre and 1.0–1.1 mm at the corners (0.88 and 2.5–3.0). The gripper servo peaks at 51–53 % of
  stall while closing (47–49), holds at 8 % (4–5) and lifts at 11.5–12 % (10–11); 33 % is sustained. Every pick ends
  done. Recorded, no box change, as in §6 and §10.
- **The robot:** the CoM with the arm stowed (15.97, 0.28, 52.57) → (14.83, 0.25, 51.94) mm; the tripod's margin
  107.8 → 108.8 mm (113.7 without the arm); the battery would have to sit at x −163 → −154.4 mm to centre it.
- **The pan grip** at twice the worst pick's tipping (1.63 → 1.573 N·m): the tower's rear ribs 40.77 → 39.29 MPa; the
  collar's slip 252.4 → 243.3 N against its bolts' 250 N, so that reported row now passes (§1 item 4).
- **The R52 touch:** the RF foot 0.28 → 0.31 mm into jaw B's box at the low stance (coxa 42, knee 160, the arm at 0);
  jaw B's meshes, its claw among them, clear it by 3.72 mm (3.7), the mirror by 3.91 mm (1.84). The pin stays.

**Build and suite:**
- `python -m cad.build` at `8d50296` (Task 7): 170 of 170 hard checks, 37 of 42 reported rows, 1390 s. The five
  reported FAILs: the battery's travel, ground clearance at the low stance, the pan plug estimate, the 15° camera's
  grams row and the body's structure mass (Status today). On this section's tree: the same, 170 of 170 and 37 of 42
  with the same five FAILs, 911 s; the BOM unchanged.
- `python -m pytest` at `8d50296`: 1450 passed, 2 skipped. After it, `b33b0f4` changed one test's cases
  (`tests/cad/test_arm.py`: 69 passed), and this section's commit changes docs, comments, docstrings and one checks
  row's wording. On its tree, after the build: `tests/test_arm_kinematics.py` with `tests/cad/test_body_stiffness.py`
  56 passed; `tests/cad/test_arm.py`, `test_twin_jaw.py`, `test_gripper_parts.py` and `test_so101.py` 225 passed; the
  params, mass-file, BOM-marker and README-command tests 34 passed.

**Left open:**
- **The claw's bend isn't modelled.** The sim's fingers are rigid boxes over the claws, and the CAD's checks treat the
  claw as rigid. Print one claw first and squeeze-test it on a 150 g item before printing the pair; the claw's bend
  isn't modelled.
- **The zone hold's sag: no like-for-like figure from before.** With the claws, holding 150 g over the zone, the arm
  sags 2.4–2.7 mm at x 260 and up to 7.1 mm at x 340 (the `arm_grasp` site under where its targets put it, in the torso
  frame; Task 7's probe, on this tree), and the finger boxes clear the ground at x 260 by 0.93–1.30 mm. These stand as
  measured. The 1.8 and 5.7 mm (and about 1.4 mm of clear air) quoted before come from another scratch probe, on the
  twin jaws with the blades (twin-jaw Task G11, 2026-12-04), before the wrist camera (§8) and before the merge of
  `main` (§10) changed the body, the legs and the servo model; the Fin-Ray gripper's own figures (1.6–4.9 mm) were a
  third probe, the finger box's drop less the torso's settle. Neither probe was committed, so the old and new figures
  aren't like for like, and a rise with the lighter gripper isn't established. No limit or test depends on them:
  `ARM_TIP_CLEAR` covers the claws' sag, and the hold test passes.
- **The gripper servo's hold share in the sim** rose from 4–5 % to 8 % of stall, under the 33 % sustained limit.
- **One test bends a cap.** With the claws, no seated pose fails rule 5 on the stow caps alone (about 1.9 million
  scanned), so `test_screen_rest_ok_is_rest_hold` lowers `ARM_STOW_TORQUE_FRAC` to 0.2 inside the test only, to keep
  its cap-failing cases (`b33b0f4`). The cap itself is unchanged.
- **No torque cap on the gripper servo** was added: you were offered one and passed it over.

---

## 12. Merged with `main` (2026-12-07)

On your "Merge locally", `main` (`fc9c7d0`) was merged into `arm-claws`, a merge, not a rebase, so the commits the
earlier sections cite keep their IDs. Then `main` was fast-forwarded to the merge. It brought 13 commits: the
Apache-2.0 licence, the commit-hash map (`docs/commit-hash-map.md`), the deck as the parts sheet buys it (R69: the
PDB, the Jetson's diode and two stacked URT-2s on a printed adapter frame; no ESP32, bucks, kill switch or kill
cradle), and the camera bracket's 46 mm holes, its 5 mm plate and its ASA (§8, "The user's camera and a stronger
plate" and "The bracket in ASA"). I first merged `0a15e99`; `main` moved on to `fc9c7d0` (the ASA bracket, from
another session) while the suite ran, so the merge was redone on `fc9c7d0` and measured again. Build and suite logs:
`.superpowers/sdd/2026-12-06-arm-claw-gripper/merge-build.txt`, `merge-suite.txt`, with the probes' `merge-walk.txt`
and `merge-picks.txt`.

**The conflicts and how they were settled:**
- `cad/build.py`, `plain_fasteners`: `main`'s loose nuts (`BuiltPart.loose_nuts`, the URT-2s' bolts) with the
  claws' screw rows (`CLAW_SCREW_PARTS`, where `main` still had the blades').
- `cad/README.md`: the claws' text where the two sides differed on the gripper; `main`'s text for the bracket (ASA,
  its sunk heads) and its note that the arm's URT-2 is in the *urt2* row. The figures below were re-measured; the
  build rewrote the BOM.
- `tests/cad/test_so101.py`: the arm's mass on the pan, 0.682158 kg (the claws' links with the 112.93 g camera), and
  the gripper link's with that camera.
- `cad/out/mass_properties.json`: rewritten by the build.

The figures in §8's two 2026-12-07 paragraphs (the gripper link 217.34 and 215.97 g, the arm 709 and 708 g on the
pan, the tower's ribs 40.9 and 40.8 MPa, the collar 253 N) are `main`'s, measured with the Fin-Ray blades. With the
claws they are these.

**The numbers** (the claws at `43e29a1` → the merge):
- **The camera** with its ASA bracket, screws and nuts 111.83 → 112.93 g (`CAMERA_INERTIAL`, `main`'s); its pose,
  its clearances (the wrist 3.75 mm, the jaws 12.10 mm) and its views (the grip block 0.073, the item 0.033)
  unchanged.
- **The arm:** 681.1 → 682.2 g on the pan, 772.9 → 774.3 g with its base. The robot 4967.3 → 4862.2 g with the arm,
  4194 → 4088 g without it (the deck).
- **The gripper:** unchanged: 106.9 g against 120.9 (`TWIN_FINRAY_SLICER_G`), the hold margin 22.1.
- **The stow, rule 5:** the shoulder lift 0.231 of its 0.490 N·m cap (47 %), the wrist flex 0.200 → 0.199 of 0.243
  (82 %), the elbow 0; the pad 8.11 → 8.12 N (5.5 to 10.8 keep every servo inside its cap), the elbow's push 0.745 →
  0.746 N·m. The clearances and the box are as before.
- **The stowed walk** (0.16 m/s): within 0.38° of the stow on full limits and 0.43° on the stow caps; the wrist
  flex's mean 0.201 N·m (83 %) and the shoulder lift's 0.234 (48 %), all as before; the elbow's 0.115 → 0.116 N·m
  (47 → 48 %). Seated after the first second; it touches nothing.
- **The pick:** 150 g needs 1.320 → 1.323 N·m at the shoulder lift (67 % of its 1.96 sustained), 0.567 → 0.569 at
  the elbow. The heaviest item at the far corners 438 → 437 g, the shoulder lift at (340, −60). The pick's CoM margin
  194.1 → 192.2 mm; the pick poses clear by 3.11 mm, and no pick goes above a lift of 61.4°, as before.
- **The sim's picks** at (300, 0), (340, 60) and (260, −60): unchanged, the item lifted 79.8–79.9 mm, the body
  drifting 0.73 mm at most and tilting 0.080° at most.
- **The robot:** the CoM with the arm stowed (14.83, 0.25, 51.94) → (16.25, −0.12, 51.40) mm; the tripod's margin
  108.8 → 107.7 mm (113.7 → 114.7 without the arm); with the battery rearmost, the CoM at x 9.9 → 11.2 mm and the
  margin 113.2 → 112.1 mm; the battery would have to sit at x −154.4 → −161.8 mm to centre it.
- **The pan grip** at twice the worst pick's tipping (1.53 N·m pitch, 0.38 roll): the tower's rear ribs 39.3 → 39.4
  MPa (47 hard); the collar's slip 243 → 244 N against its bolts' 250 N, so its reported row still passes, just.
- **Filament** for one robot: PETG 1552 → 1542 g, TPU 55 g, ASA 483 → 479 g.

**Build and suite:**
- `python -m cad.build` on the merge: 168 of 168 hard checks, 37 of 42 reported rows, with the same five reported
  FAILs as before (Status today). The hard rows went 170 → 168 because `main`'s deck drops the ESP32's, the kill
  switch's two and the kill cradle's two rows, and adds the adapter frame's two and the deck posts' screw order.
- `python -m cad.wrist_camera` after it, to rewrite the git-ignored `wrist_cam_bracket.stl`
  (`test_bracket_stl_is_current` reads it; the build doesn't write it).
- `python -m pytest` on the merge: 1456 passed, 2 skipped (1451 on `arm-claws` before it; the five more are `main`'s).

**Left open:**
- **`stow-lift-83`** (your stow with the shoulder lift at −83°) forked from `4ef731f`, before the claws and before
  the deck. Merging it re-measures the stow on the claws: rule 5's torques, the walk and the clearances. *Done:*
  merged on 2026-12-08 (§15).

---

## 13. The stow's lift at −83° (2026-12-07)

**Your decision (2026-12-07):** "lets move the shoulder angle during stow to -83 degrees". The stow is now
`ARM_STOW_DEG` (0, −83, 88.28, −5, −90, 96)°; the search's own pick was −70°.

**Before it, what was measured and set aside:**
- **Lowering the lift** only eases the shoulder: 0.260 → 0.219 N·m at −83°. The elbow stays on its pad (0), and the
  wrist flex stays at 0.221 N·m (91 % of its cap): its load is the gripper and camera held level for the camera's
  view, which no lift changes.
- **A shelf under the stowed wrist**, on the shoulder bracket, would bring the wrist and the shoulder to 10–15 % of
  their caps with 4–5 N on it, but it stands where the forearm and upper arm pass at every pick. A prop swung aside
  clears the pick (5.5 mm or more); you set it aside.
- **The upper arm resting on a taller motor holder**, as the stock SO-101 rests: it fits (a block about 15 mm over the
  holder; the pick clears it by 8.8 mm or more), but the folded arm's CoM is 38 mm ahead of the lift axis at −83°
  (45 at −70, 29 at the joint's −100), so gravity lifts the upper arm off it.
- **The Jetson's air gap** is the 10 mm you asked for (`AIRFLOW_GAP`, already so). −83° keeps `ARM_STOW_CLEAR` from it.

**My calls:**
- **The wrist flex follows the lift** (lift + flex stays −88°), so the gripper and camera point as before: the
  approach 0.28° down, the camera 20.3° down.
- **The search keeps measuring the stow.** `ARM_STOW_LIFT_DEG` (−83) is screened beside the 5° grid, ranked first after
  the opening, and left to the exact clearance rule: the screen's boxes come 2.95 mm from the air gap there (the
  solids 3.05), under its 3 mm, so the box screen alone would have dropped it. `test_stow_is_the_search_result` still
  re-runs the search.

**What moved** (−70° → −83°): the elbow 23 mm lower; the gripper 21.1 mm past the front feet (28.1); the open jaws'
lowest point past 60 mm 160.5 mm high (153.6); the nearest robot item the Jetson's air gap, 3.05 mm; the pad's force
8.9 N (8.7); the robot's CoM x 15.1 mm (16.0), the tripod margin 108.6 mm (107.8). Build: 167 of 167 hard checks.

---

## 14. The stowed camera 30° down, its frame level (2026-12-07)

**Your decisions (2026-12-07):** "yes, set to 30 degrees down", after "should we angle it down a little so it can see
what it's walking up to?"; and, asked why the camera's render looked lopsided, "Level it too". The stow is now
`ARM_STOW_DEG` (0, −83, 88.28, 5, −87.21, 96)°: the camera 30.28° down (20.26 before), straight ahead, its frame
level.

**Before it, what was measured** (the wrist flex alone, the lift at −83 and the elbow on its pad):
- **How near it sees:** the ground shows from 304 mm past the front feet at 20°, 206 mm at 30°, 174 mm at 34° and
  152 mm at 37°. Nothing of the robot hides any of it at these pitches.
- **The look-ahead (C4)** holds up to 37.3° (its frame's far edge then 2.06 m out); at 38.3° the far points leave
  the frame.
- **The open jaws** set the steepest stow: tipping the gripper down lowers them toward the legs. At 34° (wrist flex
  +9) their lowest point past 60 mm is 0.7 mm over the legs' top + 3; at 35° it fails rule 4, and from about 50° the
  jaws meet the RF femur over the gait.
- **The pick zone** (27–107 mm past the feet) needs about 45° to show at all and 65° to show whole: no stowed pitch
  sees it with the 2 m look-ahead. The pick's unfold sees it; the near ground the walk passes over was in view a few
  steps before.
- **The wrist's load rises, not falls:** 0.221 N·m (91 % of its cap) at 20°, 0.232 (96 %) at 30°, 0.234 (97 %) at
  34°. The camera rides above the gripper's axis, so tipping it down moves its weight further ahead of the wrist.

**Why the render looked lopsided:** the official SO-101 model's wrist_roll joint turns the gripper 2.79° about the roll
axis at 0 (its URDF origin's 0.0487 rad). At a bare −90° the jaws and the camera sat rolled that much: the camera's
frame tilted 3.0° and its aim 1.0° off ahead (the 1.02° yaw of the −83 stow). The picks already level it
(`hexapod.arm._level_roll`, −87.2°); the stow didn't.

**My calls:**
- **30° is the aim, not a fixed flex:** `ARM_STOW_LOOK_DEG` goes from 15 to 30, and the search takes the pose nearest
  it, +5° of wrist flex (30.28°; +4 gives 29.3). 30 over the 34° limit keeps 7 mm of the jaws' room over the legs
  (9.7 mm with the level roll).
- **The search's rolls are measured from the level gripper:** `cad.arm.stow_rolls_deg` moves `STOW_ROLLS_DEG` (±90, 0)
  by the level root nearest −90 (`_level_roll` with the pan ahead, the same at any lift and flex), rounded to 0.01°:
  −87.21, 2.79, 92.79, all inside the roll's −92 to 97 window. The frame is level to 0.001°.
- **The weight row** is named for the aim ("grams off the gripper for a 30 deg camera") and now passes, 0 g; the
  ranking tests that use made-up pitches round 15° pin the aim at 15 (`look15`).
- **The self-contact test (FOLDED)** checks it at the grid's roll near 0 (2.79) as well, so the screen's drop of it
  still means something.

**What moved** (20° → 30°, −90 → −87.21 roll): the gripper 16.2 mm past the front feet (21.1); the
open jaws' lowest point past 60 mm 148.6 mm high (160.5), their |y| 111.3 mm (111.9); the camera within 45.0 mm of the
centre line (48.3); the wrist flex 0.232 N·m, 96 % of its cap (0.221, 91 %); the shoulder lift 0.230 N·m (0.219); the
pad's force 9.1 N (8.9); the robot's CoM (15.36, 0.37, 51.86) mm ((15.13, 0.28, 52.66)), the tripod margin 108.3 mm
(108.6), the battery to centre it at x −158.6 mm (−157). Unchanged: the nearest robot item, the Jetson's air gap at
3.05 mm, and the fold's 3.58 mm. The sim at 0.16 m/s: seated after the first second, touching nothing else; the joints
within 0.44° of the stow on full limits and 0.69° on the caps (0.42 and 0.58), both the wrist flex at the landing; the
wrist flex's mean 0.233 N·m, 96 % (0.223, 92 %); the elbow's 0.123 N·m, 51 % (the same). Build: 167 of 167 hard
checks, and 36 of 42 reported rows (35: the weight row now passes).

---

## 15. Merged with `main` (2026-12-08)

**Your decision (2026-12-08):** "Yes, merge it", to merging `main` into `stow-lift-83`, after "is the arm done?". The
camera work of §14 was still uncommitted: it went in first as `c6c2d5d`. Then `main` (`78d02bc`: the claw gripper, §11
and §12, the deck's R69, and the camera bracket's 46 mm holes and ASA) was merged in. The stow is the same pose,
`ARM_STOW_DEG` (0, −83, 88.28, 5, −87.21, 96)°, and the search still picks it on the claws
(`test_stow_is_the_search_result`).

**How the conflicts were settled:**
- **This page:** both branches added a §11 and a §12. `main`'s claw gripper and its merge keep §11 and §12. This
  branch's two became §13 and §14, unchanged: they record the Fin-Ray gripper's figures. This section has the stow's
  figures on the claws.
- **The READMEs:** this branch's prose for the stow and `main`'s for the claws. Every figure that depends on the stow
  or the gripper is re-measured on the merge (below). The reported FAIL list loses the 15° camera's grams row.
- **`test_look_blockers_cull_nothing_that_hides`:** this branch's pose (the least pitched camera with every ground
  point in view), in `main`'s words (the claws, not the blades).
- **`cad/out/mass_properties.json`:** the build rewrote it for the merged `params.py`. Its masses are `main`'s, to the
  last digit's noise: the stow moves no mass.
- **The main checkout's meshes:** the claw gripper's STLs weren't made there yet, so the first build failed the five
  camera rows that read them. `python -m cad.twin_jaw`, `python -m cad.wrist_camera` and `python -m cad.arm_rest`
  made them, and the second build passed.

**The stow on the claws**, against §14's figures (the same stow with the Fin-Ray gripper) and §12's (`main`'s −70°
stow with the claws):

| | Now | Fin-Ray, −83°, 30° (§14) | Claws, −70°, 20° (§12) |
|---|---|---|---|
| Wrist flex, CAD statics | 0.211 N·m, 87 % | 0.232, 96 % | 0.199, 82 % |
| Shoulder lift | 0.203 N·m, 41 % | 0.230, 47 % | 0.231, 47 % |
| The elbow's gravity torque into the pad | 0.779 N·m | 0.832 | 0.746 |
| The pad's force (the range that keeps every cap) | 8.48 N (5.84–11.12) | 9.1 (6.4–11.7) | 8.12 (5.48–10.76) |
| Open jaws: sideways reach, lowest point past 60 mm | 111.3 mm, 153.6 mm | 111.3, 148.6 | 111.7, 157.1 |
| The camera's sideways reach | 45.05 mm | 45.0 | 48.3 |
| The gripper past the front feet | 16.2 mm | 16.2 | 28.1 |
| The robot's CoM at the walk stance | (15.66, −0.04, 50.71) mm | (15.36, 0.37, 51.86) | (16.25, −0.12, 51.40) |
| Tripod margin | 108.2 mm | 108.3 | 107.7 |
| Battery rearmost: CoM x, margin | 10.6 mm, 112.6 mm | 10.5, 112.6 | 11.2, 112.1 |
| Battery x to centre the CoM | −157.8 mm | −158.6 | −161.8 |
| Sim walk, worst off the stow (full limits; stow caps) | 0.40°; 0.50° | 0.44; 0.69 | 0.38; 0.43 |
| Sim walk, the wrist flex's mean torque | 0.212 N·m, 87 % | 0.233, 96 % | 0.201, 83 % |
| Sim walk, the elbow's mean torque | 0.120 N·m, 50 % | 0.123, 51 % | 0.116, 48 % |

- **Why the wrist eased:** the claw gripper is lighter than the Fin-Ray one (§11). The 30° camera still costs the
  wrist 0.012 N·m over the 20° one: 0.199 → 0.211 N·m on the claws.
- **The shoulder at the 20° camera** is 0.191 N·m at −83° against 0.231 at −70° (§13 had 0.219 against 0.260 with the
  Fin-Ray gripper). The 30° camera adds 0.012.
- **Unchanged by the merge:** the nearest robot item, the Jetson's air gap, 3.05 mm away (the box screen's 2.95); the
  fold's 3.58 mm; the look-ahead (all 112 ground points, the ground seen from 206 mm past the feet); the weight row
  (0 g); the robot's mass, 4862.2 g with the arm.
- **The picks** don't depend on the stow but leave from it and come back to it. In the sim at (300, 0), (340, 60) and
  (260, −60) the item lifts 79.8–79.9 mm, no joint passes its limit, and the arm comes back within 0.36° of the stow.
  The paths out of the stow and back clear over the whole zone. At (260, 60) the boxes touch at the pick pose itself
  (jaw B's box 0.47 mm into the LF knee lead's), as on `main`; the solids clear it by 3.11 mm.

**Build and suite:**
- `python -m cad.build`: 168 of 168 hard checks, 38 of 42 reported rows, with the four FAILs of Status today; 1199 s.
- `python -m pytest`: 1460 passed, 2 skipped (1456 on `main`; the four more are this branch's).

**Left open:**
- **Merging this branch into `main`**, and pushing it, are your calls.
- **The hand-over points stand** (§1 item 4), with these figures. The wrist flex, at 87 % of its stow cap, is still
  the stow's thinnest margin. The sim's elbow carries 50 % of its cap seated. The battery rail can't re-centre the CoM.

## 16. Merged with the Jetson's case (2026-12-09)

**Your decision (2026-12-09):** "Merge to main", for branch `jetson-case`: R70, the Jetson Orin Nano in its printed
case on the deck, its cover held by magnets (the hexapod CAD decisions' §11). That branch split from `main` at
`78d02bc`, before this stow (`42ebe02`), so `main` was merged into it, and `main` was fast-forwarded to the merge.
The arm, its stow and its picks don't change.

**How the conflicts were settled:**
- **The READMEs and this page:** `main`'s stow prose and sim figures, with `jetson-case`'s note that the sim's runs
  predate the case's 77.8 g. Every figure that depends on both (the CoM, the margins, the battery's place, the stowed
  arm's nearest item) is re-measured on the merge (below).
- **`cad/out/mass_properties.json`:** the build rewrote it for the merged `params.py`. Its masses are `jetson-case`'s,
  to the last digit's noise: the stow moves no mass.

**What the case moves for the stowed arm**, against §15's figures (the same stow, before the case):

| | Now | Before the case (§15) |
|---|---|---|
| The robot's CoM at the walk stance | (15.15, −0.17, 50.34) mm | (15.66, −0.04, 50.71) |
| Tripod margin | 108.6 mm | 108.2 |
| Battery rearmost: CoM x, margin | 10.2 mm, 113.0 mm | 10.6, 112.6 |
| Battery x to centre the CoM | −156.0 mm | −157.8 |
| The stowed arm's nearest pair | 5.54 mm, the shoulder's servo to the forearm's wrist holder | 3.05, the upper arm to the Jetson's air gap |
| The pick paths' closest box gap (at the stow) | 5.34 mm, the shoulder's box to the forearm's | 2.95, the upper arm's to the air gap |
| The robot with the arm | 4939.9 g | 4862.2 |

- **How the CoM moved:** R70 shifts it 0.5 mm back, 0.1 mm toward −y and 0.4 mm down, as it did at the −70° stow
  (the hexapod CAD decisions' §11.1); the tripod's margin grows 0.4 mm.
- **The −83° lift's reason (§13)** was the Jetson's air gap: −83° was the lowest whole degree that kept 3 mm from it
  (−84° came 1.83 mm near). That air was over the kit's old box. Over the case it sits lower, and the stowed arm's
  nearest pair is now its own, so that limit no longer binds. The lift stays your −83°; a lower one wasn't checked.
- **The sim** wasn't re-run: §15's stowed-walk figures predate the case. *Update (§17):* re-run with it, they stand.

**Build and suite:**
- `python -m cad.build`: 171 of 171 hard checks, 40 of 44 reported rows, with §15's four FAILs; 981 s.
- `python -m pytest tests -m "not slow"`: 1484 passed, 1 skipped (the slow four deselected): `jetson-case`'s 1483
  and `main`'s one new test since the split, `test_stow_rolls_are_level`.

**Left open:**
- **Pushing `main`** is your call. *Done:* GitHub's `main` is `78079c6` since 2026-12-10.
- **The sim's stow figures** predate the case's 77.8 g; a run of the stowed walk would refresh them. *Done (§17):*
  the case moves none of them.
- **`params.py`'s comment** on `ARM_STOW_LIFT_DEG` still gives §13's reason (3.05 mm; −84° 1.83 mm near). Editing it
  changes `params.py`'s hash and with it the committed mass file, so it waits for the next change there.

## 17. The sim re-run with the Jetson's case (2026-12-10)

**Why:** §16 left the sim's stowed-walk and pick figures as §15 measured them, before R70 put the Jetson's case
(77.8 g) on the torso. They are re-run here on `main` (`78079c6`), whose mass file (`cad/out/mass_properties.json`,
the torso 1924.1 g against 1846.3 g before the case) is the one the sim reads.

**How:** the runs the READMEs' figures come from, `tests/test_arm_specs.py`'s: `_walk_stowed`, 4 s of the tripod at
its top forward speed (0.16 m/s) from the stow, once on the full limits and once on the stow caps; and
`test_scripted_pick` at (300, 0), (340, 60) and (260, −60). The same runs on `42ebe02`'s mass file (the stow before
the case) give back §15's figures, so the method is theirs.

| | With the case | Before the case (§15) |
|---|---|---|
| Sim walk, worst off the stow (full limits; stow caps), both the wrist flex at the landing | 0.40°; 0.50° | 0.40; 0.50 |
| The wrist flex's mean torque | 0.212 N·m, 87 % | 0.212, 87 % |
| The elbow's mean torque | 0.120 N·m, 50 % | 0.120, 50 % |
| The shoulder lift's mean torque | 0.205 N·m, 42 % | 0.205, 42 % |
| The elbow past its seat: worst, at the landing; mean, seated | 0.25°; 0.20° | 0.25; 0.20 |
| Seated after the first second; touching anything else | every step; nothing | the same |
| The picks: the item lifted | 79.8–79.9 mm | 79.8–79.9 |
| The picks: the body's worst drift and tilt | 0.73 mm, 0.081° | 0.73, 0.082 |
| The picks: the arm back at the stow | within 0.36° | 0.36 |

- **Nothing moved at the docs' precision.** The largest change is the elbow's mean, 0.0003 N·m lower. The case
  rides on the torso, which the legs carry; the stowed arm's loads are its own links' weight and the walk's
  accelerations, which 77.8 g more on a 4.94 kg robot barely changes.
- **No figure is near a new limit.** The walk's limits (5° on full limits, 1° on the caps, seated in 95 % of the
  steps, each mean within its cap) and the pick's (5 mm, 2°) hold as before. The wrist flex, at 87 % of its stow cap,
  is still the stow's thinnest margin (§1 item 4).
- **The READMEs** lose their notes that the sim predates the case; their figures were already these.

**Build and suite:**
- `python -m cad.build` on `78079c6`, after `python -m cad.twin_jaw`, `cad.wrist_camera`, `cad.arm_rest` and
  `cad.jetson_case`: 171 of 171 hard checks, 40 of 44 reported rows, with §15's four FAILs; 1039 s. It leaves the
  mass file as it was.
- `python -m pytest tests -m "not slow"`: 1484 passed, 1 skipped (the slow four deselected), as on the merge; 2496 s.

## 18. The sim's rotor inertia and the STS3250's sustained torque corrected (2026-12-12)

**Why:** you asked for every value in the sim to be checked against its source (2026-12-11). Two rested on the
wrong one, and you approved both corrections ("Yes, apply both", 2026-12-12).

- **The rotor inertia** (`servo_armature`, `hexapod/config.py`): 0.0261 → 0.0280 kg·m². 0.0261 was Rhoban BAM's fit
  of the 7.4 V STS3215 (§10's `sim-bam-armature`). BAM also fits the 12 V one, which is ours:
  `bam/params/feetech_sts3215_12V/m1.json`, 0.02798. The SO-101 model's 0.028 is the same value.
- **The STS3250's sustained torque:** 40 % → 32 % of stall, 1.96 → 1.568 N·m. The ST-3250-C002's listing rates it
  for 16 kg·cm (1.569 N·m) of its 50 kg·cm stall. The 40 % (`f134ad8`) was set before the rated load was looked
  up. The STS3215's 33 % is its rated 10 of 30 kg·cm and stays. No datasheet was downloaded; the figure is from
  the seller's page.

**The legs** (each gait at its top speed, 9 s after 3 s to settle; the worst leg's 1 s RMS as a share of its
sustained limit: coxa, femur, knee):

| | Before (0.0261, femur 40 %) | Now (0.0280, femur 32 %) |
|---|---|---|
| Tripod forward | 74, 64, 83 % | 77, 82, 85 % |
| Tripod sideways | 72, 77, 91 % | 75, 98, 93 % |
| Ripple forward | 50, 55, 59 % | 52, 70, 62 % |
| Ripple sideways | 47, 57, 63 % | 49, 73, 65 % |
| Wave forward | 38, 51, 55 % | 40, 65, 56 % |
| Wave sideways | 42, 50, 58 % | 43, 63, 59 % |
| The worst peak (a tripod femur, sideways), of stall | 97.0 % | 97.8 % |

- **The femur is now the tightest servo, not the knee:** 98 % of its limit in the tripod walking sideways. The
  rotor inertia adds 1 to 3 points to each figure; the rest of the femur's rise is the limit itself (× 1.25).
- **No servo goes over its limit.** Checked in all three gaits at top speed forward, backward, to either side, on
  both diagonals, turning on the spot and turning while walking, 12 s each from a standing start. The worst is
  98.5 % (a tripod femur walking to the right).

**The arm** (its shoulder lift is the one STS3250):

| | Before | Now |
|---|---|---|
| The shoulder lift's sustained torque | 1.96 N·m | 1.568 |
| Its stow cap; as a share of its stall (`stow_torque_fractions()`) | 0.490 N·m; 0.1 | 0.392; 0.08 |
| The stow, rule 5: the shoulder lift's 0.203 N·m against its cap | 41 % | 52 % |
| 150 g at the far corner, (340, −60): the shoulder lift's 1.323 N·m against its sustained torque | 67 % | 84 % |
| The heaviest item at the far corners | 437 g | 260 g |
| Sim, 150 g held at (340, ±60): the shoulder lift's 1.28 N·m against its sustained torque | 0.65 | 0.82 |
| Sim walk, worst off the stow (full limits; stow caps), both the wrist flex | 0.40°; 0.50° | 0.40; 0.49 |
| The wrist flex's mean torque | 0.212 N·m, 87 % | 0.212, 87 % |
| The elbow's mean torque | 0.120 N·m, 50 % | 0.120, 49 % |
| The shoulder lift's mean torque | 0.205 N·m, 42 % | 0.205, 52 % |
| The elbow past its seat: worst, at the landing; mean, seated | 0.25°; 0.20° | 0.25; 0.20 |
| The picks: the item lifted | 79.8–79.9 mm | 79.8–79.9 |
| The picks: the body's worst drift and tilt | 0.73 mm, 0.081° | 0.72, 0.081 |
| The picks: the arm back at the stow | within 0.36° | 0.36 |

- **The stow stands.** Only the elbow has a lever on the pad, and its cap didn't move: the pad's force range
  (5.84 to 11.12 N, 8.48 N at the seat) and the wrist flex's 87 % are as they were. The wrist flex is still the
  thinnest margin.
- **The pick stands, with less room.** In the scripted pick at (340, 60) the shoulder lift's 1 s RMS reaches 92 % of
  its limit, the pick's worst; at (300, 0) and (260, −60) the worst is the elbow, 80 % and 77 %. Nothing goes over.
- **The heaviest item is 260 g, not 437 g.** 150 g still holds, but the margin for a heavier item is 110 g.

**What this leaves open:**
- **The carry pose** (branch `arm-carry`, `a994f8e`) sized its 50 % caps on the 1.96 N·m. Re-check them on 1.568
  before it is built.
- **The redesign study** (2026-12-12) measured at 0.0261 and 40 %. Its femur shares of the sustained limit are
  1.25 × higher on the rated load; its question 8 is answered by this section.
- **The STS3250's rotor inertia** is still taken as the STS3215's. It has a coreless motor and nobody has
  measured it.
- **`python -m cad.build` wasn't re-run.** `cad/params.py` is untouched, so the mass file, the STEPs and the
  checks' verdicts stand. The three rows that quote the sustained torque (the 150 g hold, the heaviest item, the
  stow's torques) will print the new numbers at the next build.

**Tests:** `python -m pytest tests --ignore=tests/cad -m "not slow"`: 254 passed. `tests/cad/test_arm.py`,
`test_arm_rest.py`, `test_arm_screen.py` and `test_arm_base.py`: 128 passed (1 slow deselected). The rest of
`tests/cad` reads neither value and wasn't run.

## 19. The carry pose (2026-12-12)

**What it is:** the arm holds a 150 g item (`ARM_ITEM_MASS_G`) in closed jaws while the robot walks to a bin. Design:
`2026-12-11-arm-carry-pose-design.md` and its amendment of 2026-12-12. Built on 2f08862 (§18's STS3250 at 32 %).

**Your choice.** No folded pose passed every rule: with the camera seeing every look-ahead point, a lying can or
bottle sits 14 or 19 mm past the front reach or under the top plate, and the closed claws break the reach too (the
search's screen kept 0 of 101,270 poses). You chose the raised carry, the forearm off its rest, and kept it ("i meant
raised carry anyway") after being shown that a can or bottle hides about 95 % of the camera's look-ahead ground. A
holder on the deck and a body camera were the alternatives you declined.

Two relaxations were measured first, against the design's exact rules (scratch, not the build's code):

| Option | Passes | Ground ahead hidden: box / can / bottle | Most-loaded servo, of its carry cap |
|---|---|---|---|
| On the rest, front reach 110 mm (not 80) | (0, −95, 88.28, 2, −87.21) | 46 / 90 / 89 % | wrist flex 92 % |
| On the rest, out-of-view ground counted as hidden | none | | |
| **Off the rest, the elbow searched** | (0, −85, −10, 89, −87.21) | 77 / 95.5 / 95.5 % | wrist flex 92 % |

The wrist camera looks between the jaws, so a held item sits in the middle of its view: inside the box rules the
lying bottle never hides less than 86.6 %.

**The pose** (`ARM_CARRY_DEG`, `cad/params.py`; measured by `cad.carry.carry_search`; a slow test re-runs it):

| Joint | Angle |
|---|---|
| shoulder_pan | 0° |
| shoulder_lift | −85° |
| elbow_flex | −10° (off the rest; the stow's is 88.28°) |
| wrist_flex | 89° |
| wrist_roll | −87.21° |
| gripper | −4.5° (the closed end: the target) |

The camera looks 14.0° below horizontal. The gripper ends 64.2 mm behind the front feet (80 mm past them allowed).
The lowest arm part is 45.15 mm high (the top plate's top is 37.15). The closest gap is 3.50 mm, forearm to upper arm
(3 mm required).

**The items** (each lying across the jaws, its centre on the tool point; the standing ones are reported, not
required):

| Item | Hidden share (112 points) | In the image, across / up-down (deg) | Jaws touch at | Reach past front feet |
|---|---|---|---|---|
| Box 60 × 40 × 40 | 76.8 % | −33.2 to 18.8 / −27.5 to 1.5 | 10.72° | −53.9 mm |
| Can Ø66 × 122 | 95.5 % | −34.9 to 21.3 / −27.5 to 14.7 | 19.14° | −37.8 mm |
| Bottle Ø65 × 205 | 95.5 % | −34.8 to 21.1 / −27.5 to 27.5 | 18.73° | −33.9 mm |
| Can standing | 90.2 % | −35.8 to 22.4 / −27.5 to 9.1 | 22.52° | |
| Bottle standing | 90.2 % | −35.7 to 22.3 / −27.5 to 12.0 | 22.04° | past the limit (below) |

The hidden share counts only the item and the jaws; nothing else of the robot hides a point, and every point is in
the camera's view. The image angles bound every point of the item and of every jaw link's part that the camera sees,
for the SLAM mask: their triangles are clipped to the view. The lying bottle crosses the whole height of the image.
The first figures, before the final review, kept only the triangles' corners in view and the jaw parts a look-ahead
ray reached; a lying bottle's corners all lie on its end caps, out of view, so its own reach up the image (to 27.5°,
not −7.5°) was missed.

**The holding torques** (150 g at the item's centre, no rest force, against the carry caps of 50 % of sustained):

| Servo | Holds | Carry cap | Share |
|---|---|---|---|
| shoulder_lift (STS3250) | 0.395 N·m | 0.784 | 50 % |
| elbow_flex | 0.350 | 0.485 | 72 % |
| wrist_flex | 0.445 | 0.485 | 92 % (the thinnest margin) |
| shoulder_pan, wrist_roll, gripper | about 0 | 0.485 | 0 % |

- The wrist flex's share is 91.7 to 91.8 % for all three required items.
- **The caps as register fractions** (`carry_torque_fractions()`): 0.165 for the STS3215s (0.485 of 2.94 N·m), 0.16
  for the STS3250 (0.784 of 4.9).
- **The grip:** the squeeze needs 0.437 N·m to hold 150 g at 2 g (`ARM_CARRY_GRIP_G`) with friction 0.5 and the
  claws' 74.2 mm lever. The gripper's carry cap is 0.485 N·m, so it holds with 11 % to spare. It is commanded to its
  closed end, not to the contact angle, so it squeezes at its cap.
- **The CoM** stays 226.6 mm inside the six feet's polygon with each item (50 mm required).

**The standing items** (reported, not required; the row reads FAIL by design):

| Item | Torque (wrist flex, of its cap 0.485 N·m) | Box | Look, clearance, CoM |
|---|---|---|---|
| Can standing | 0.504 N·m: fails | passes | pass |
| Bottle standing | 0.565 N·m: fails | fails: front end x 343.3 mm (centre 238.0), limit 232.9 + 80 = 312.9 | pass |

If you want to carry them standing, the later pick design runs its own search.

**The sim** (bottle welded in the jaws at the carry pose, the tripod at its top speed 0.16 m/s for 4 s, forward and
sideways, after 1 s to settle: the walks start settled, ruling R13):

| | Forward | Sideways |
|---|---|---|
| Worst sag on the carry caps, the wrist flex | 0.790° | 0.787° |
| The other joints' worst sag (lift, elbow) | 0.48°, 0.69° | 0.41°, 0.63° |
| The wrist flex's mean torque, of its cap | 92 % | 92 % |
| The wrist flex's peak torque, of its cap | 109 % | 110 % |
| The elbow's peak torque, of its cap | 99 % | 84 % |
| `peak_accel_g` of the tool point (gravity included, 50 ms window) | 1.070 g | 1.067 g |

- From the spawn's 5 mm landing the wrist flex sags 1.10 to 1.13°, over the 1° band, so the walks start settled
  (ruling R13), as a carry does after a pick.
- **The tool point's peak is 1.07 g, under 2 g.** Nothing for you to decide. The walk tests assert it under 2 g, so
  a gait change that passed it would fail them.
- The peaks past 100 % of the carry cap are momentary, in the servo torque (actuator plus back-EMF). The mean is
  below the cap. The torque monitor flagged nothing over a sustained limit. The gripper's own force never passes its
  cap.
- With the end-to-end pick (the box, the lying can and the lying bottle, each carried 4 s, then lowered and
  released), each item ends 0.664 to 0.666 m ahead of where it was picked, and nothing was touched but the rest
  (stowed), the item and the ground, both by the jaws.
- **In and out, changed after the final review (2026-12-12, rulings R15 and R16).** Going in, the elbow opens
  first, from the unfold pose's 58.28° to −10°, then the other joints move. Coming out, the other joints go back to
  the unfold pose's angles first, then the elbow. The first version used the stow's order (the elbow last in,
  first out), and that drove a lying can into the arm's shoulder in 14 control steps of "carry" and 11 of "unfold",
  and a lying bottle in 36 and 33 (the upper arm too, in 1 and 29). The new order touches nothing with any of the
  three. Coming out, the full limits come back on every servo but the gripper: it stays on its carry cap,
  commanded to its closed end, until the release. With its full limit and that target it would squeeze at its
  2.94 N·m stall, six times the cap.
- **After the walk the robot stands 1.5 s** (`CARRY_STOP`) before unfolding. The tripod needs 0.32 s to slow from
  0.16 m/s and then up to a gait cycle (1 s) to step every leg back; the last foot comes down 1.02 to 1.06 s after
  the walk. The end-to-end test holds all six feet on the ground at every step but the walk's.

**The legs, carrying** (the bottle held, the carry caps on, each gait at its top speed, 9 s after 3 s to settle; the
worst leg's 1 s RMS as a share of its sustained limit, then its peak as a share of stall, coxa / femur / knee):

| Gait, direction | 1 s RMS, of sustained | Peak, of stall |
|---|---|---|
| Tripod forward | 77, 82, 87 % | 81, 91, 83 % |
| Tripod sideways | 75, **99.5**, 94 % | 81, 98, 84 % |
| Ripple forward | 53, 70, 63 % | 67, 83, 81 % |
| Ripple sideways | 49, 75, 65 % | 68, 89, 82 % |
| Wave forward | 49, 62, 52 % | 57, 77, 69 % |
| Wave sideways | 36, 77, 62 % | 55, 81, 80 % |

- **The tightest leg servo is the tripod's femur walking sideways, at 99.5 % of its sustained limit.** With the arm
  stowed and empty (§18) it was 98 %. No leg servo passes 100 % of sustained, and no peak passes 100 % of stall (the
  highest, 97.8 %, is the same femur). It is a thin margin, though: a little more load would pass it. This is a
  finding for you, not something I fixed.
- The knee in the tripod walking sideways is at 94 % (93 % stowed and empty). The other gaits have room.

**What this leaves open:**
- **The camera.** While carrying, the robot sees about 5 % of the look-ahead ground with a can or bottle (23 % with
  the box). SLAM has to mask the item's footprint above and walk blind to the rest.
- **The femur at 99.5 %** in the tripod walking sideways. The redesign study's software refit targets it; it
  isn't part of this.
- **Real trash weighs less** (about 15 g and 25 g for an empty can and bottle), so all of this is the cautious case.
- **The turntable** (`arm-turntable`) would move the arm's base. If it lands, the carry search re-runs.
- **No `view.py` flag.** `PickScript(sim, xy, carry=seconds)` is the only way in the sim.

**Tests:** `python -m cad.build`: 177 of 177 hard checks pass, 41 of 46 reported rows (the standing-items row is
one of the reported FAILs, by design).

## 20. The pan turntable (2026-12-12)

Design: `2026-12-10-arm-turntable-drop-in-design.md` (approved at `4bd1174`); plan:
`../plans/2026-12-10-arm-turntable-drop-in.md` (`ca6bb84`). The build log, with the turntable's rulings R1–R26, is
`.superpowers/sdd/2026-12-10-arm-turntable-drop-in/progress.md`, which git ignores, so every turntable ruling that the
code or `cad/README.md` cites ("turntable R23" there) is listed below under "Calls made while building", each with
its reason. Built on branch `arm-turntable`, not merged.

**What replaced what.** §5's two-part base is gone. It held the pan servo in crush ribs, and the servo carried the
arm's weight and all its tipping. Now a drop-in unit carries the arm on two 6808-2RS bearings, and the pan servo
only turns it:
- `arm_base` and `arm_base_collar` → `arm_pan_housing` (both bearings' outer races; its flange on the pad, six
  M3 × 12 into nuts under it) and `arm_pan_carrier` (the pan servo hanging under the plate, two M3 × 16 up into the
  housing);
- the stock pan horn joint → `arm_pan_hub`, pressed up through both inner races, with `arm_pan_clamp` over the upper
  one, and a coupling from the servo's horn to the hub: `arm_pan_horn_adapter`, two `arm_pan_disc`, `arm_pan_spacer`
  and `arm_pan_nut_keeper`;
- the stock shoulder bracket (`Rotation_Pitch_SO101`) → `arm_shoulder_bracket`: the stock part cut at arm z −4, its
  U's web and lower arm gone, with a flange under the cut that bolts to the hub on three M3 × 10. It is generated
  from the official STEP, as the twin jaws are, so its STL is never committed. Every face the stock motor holder and
  the STS3250 use is untouched;
- the top plate's arm pad: a window for the unit, six nut pockets for its flange, and no cable hole (the hexapod CAD
  decisions, §6's last row).

**The coupling: two thin discs and a floating spacer**, nested in the hub's bore. `TT_DISCS` = (12.75, 10.0, 1.0,
17.0): bolt circle 12.75 mm, links 10.0 mm wide and 1.0 mm thick, spacer 17 mm.

| | The coupling | Limit |
|---|---|---|
| Twist at the pan servo's sustained 0.97 N·m | 0.249° (discs 0.219, spacer 0.030) | 0.25° (hard) |
| Side load at 0.3 mm of offset | 15.85 N | 20 N (hard) |
| Float force over ±0.5 mm | 11.74 N | 12.5 N (reported) |
| Stress at the servo's 2.94 N·m stall | 25.4 MPa | PETG's yield, 47 (hard) |
| Its cyclic part | 9.14 MPa | 47 / 3 = 15.67 |

- **The search** (`pan_coupling.discs_search`) ranks least float force first, so it chose b 10.0 at L 17, 0.0009°
  under the twist limit. The sizes shown to you when you chose 12.5 N were (12.75, 10.5, 1.0, 18): 0.2413° and
  12.33 N. Both pass; the search's pick pushes the servo less.
- **The other two forms lost on the numbers.** An Oldham coupling would need its tongues' contacts at 24.3 mm radius
  or more to hold the twist by friction within the 20 N side limit (`oldham_min_contact_r`), past the 16 mm the
  hub's bore leaves. A jaw coupling with a TPU spider stiff enough in twist pushes 86.9 N sideways at 0.3 mm
  (`jaw_side_n`), over the 20 N.
- **The float limit, its history:** 5 N in the spec; 10 N, your call on 2026-12-11, when the servo's plugs and lead
  bends set its top at z 37.8 and the coupling had to nest in the hub's bore (the only form that fits pushed about
  6.6 N); then 12.5 N, your call on 2026-12-11, over keeping 0.8 mm discs at 0.27° of twist, once the twist counted
  the spacer (R9) and the discs had to go to 1.0 mm.

**The loads** (the worst pick, its tipping doubled: 3.15 N·m):

| Row | Number | Limit |
|---|---|---|
| Each bearing, radial | 185.1 N | C0 3450 N, unverified (reported) |
| The bearings' seats; the upper ledge | 0.509 MPa; 0.057 MPa | 14 MPa |
| The hub's bolts, worst of three | 224.8 N | `M3_CLAMP_N` 500 |
| The flange's bolts, worst of six | 53.1 N | 500 |
| The new bracket's section at the cut | 2.64 MPa | 14 MPa |

**Masses.** The shoulder is built from its parts now (`SHOULDER_INERTIAL`): the new bracket 43.5 g, the stock holder
16.9, the STS3250 74.5, the hub 18.3, the clamp ring 0.8, the spacer 8.1, the upper disc 0.8, the inner rings 23.4
and their screws and nuts 10.4: 196.6 g, against the official 100.0 g plus the STS3250's 19.5. So the arm on the pan
weighs 759.3 g (682.2 before), and the unit's fixed half, with the pan servo and the bearings' outer rings, 142.1 g
(the old base and its servo 91.8 g). The robot with the arm is 5066.6 g (4939.9 before).
- The CoM at the walk stance moves to (17.09, −0.15, 50.25) mm from (15.15, −0.17, 50.34). The tripod's margin is
  106.9 mm (108.6), and 111.1 mm with the battery rearmost (113.0). The battery would need x −172.4 mm to centre
  the CoM (−156.0), still past the rail's end.
- The pick's CoM margin is 191.8 mm (193.0; 50 required).
- The stow's and the picks' servo torques don't change: the shoulder is the lift joint's parent, and the pan axis
  is vertical.
- The sim's stowed-walk and pick figures (§17) weren't re-run on the heavier base; the suite's sim tests ran on it.

**Rows.** Retired with the old base: `arm_base`'s and `arm_base_collar`'s part rows (bed fit, nut walls and wall
probes, hard; support-free, reported), "servo fits: arm_base", "pan servo crush ribs (G1)", "arm base on the pad" and
"pan servo grip: rib stress at 2x the worst pick (G1)" (hard), and "pan servo grip: rib stress at the pan's stall
twist (G1)" and "pan servo grip: collar slip (G1)" (reported): 10 hard and 4 reported rows. The unit's eight printed
parts add a bed-fit and a nut-walls row each (16 hard), and the unit adds the thirteen `TT_*` rows (`cad/checks.py`):
the bearings (reported), the seats, the hub's bolts, the flange's bolts, the bracket, the twist, the side load, the
float (reported), the stall, the pan servo's fit in its carrier (its crush ribs and `SERVO_CLEAR`, as every other
servo holder's), the nose, the running gap and the bolts' reach. The pan plug row, one of the reported
FAILs since the arm was built, now passes: the U that hit the plugs is gone.

**Calls made while building** (one line each, every one the code or `cad/README.md` cites; the build log has the
rest):
- **R5:** the carrier holds the pan servo by its far pair of top case screws only, as the coxa servos hang; the near
  pair's heads would sit 0.9 mm from the turning horn.
- **R6:** the housing's bearing seats are the race's OD plus `FIT_PRESS` (Ø52.2), the repo's bearing-seat rule: a
  printed hole comes out small.
- **R7:** the flange's screws are sized by their exact grip, head to the pad's nut (M3 × 12), as the old base's were;
  sized on the flange and pad alone, a screw would stand 9 mm proud under the pad.
- **R8:** the hub goes into the bearings from below, its own shoulder under the lower inner race, and a clamp ring
  over the upper one, squeezed by the bracket's flange; the spec's bottom clamp would need nut bosses in the bore,
  where the coupling nests.
- **R9:** the hard twist row counts the spacer's torsion in series with the discs. The earlier pick, (12.75, 11,
  0.8, 27), twisted 0.2489° in its discs alone, just under the 0.25° limit, and 0.305° with its spacer counted: a
  discs-only row would have passed a coupling that fails. The table's discs, 0.219°, are the re-pick's.
- **R10:** the horn adapter's holes are clocked at 0, 90, 180 and 270° (the nearest spline tooth; LeRobot's
  calibration takes up the rest), and the hub's three bolts sit on r 14 at 90, 180 and 270° with their nuts on the
  bracket's side, the only room the stock bracket leaves (75 to 285°).
- **R11:** the hub prints upside down on its top face, so its shoulder's race face, a 1.5 mm flat ring facing down,
  is its one named print exception: upright, the web would bridge 33.8 mm, and a support under the ring would fill
  the lower race's seat. Its bore's 0.9 mm off the coupling's room is accepted: the coupling turns with the hub.
- **R13:** the clamp ring holds the upper race through crush ribs (about 100 N), with the hub's top as the hard stop.
- **R14:** the hub's seats are the races' nominal 40.0 mm: a printed outside comes out at or over size, a light press.
- **R15, R16:** the web's A' nut slots sit under the web, open toward the axis, with no groove in its underside: a
  groove would pass 0.38 mm from the 90° and 270° hub bolts, and turning those bolts clear would put them outside the
  stock bracket's room. The coupling's stack gave up 1 mm for it.
- **R17:** the hub's shoulder and the ring's foot stop at 43 mm across, the inner ring's abutment, clear of the 2RS
  seals; unverified until a bearing is measured.
- **R18:** a printed keeper holds the two A nuts on the lower disc, and the coupling goes in a fixed order, its B nuts
  from below with a slim 5.5 mm nut driver (8.3 mm across or less).
- **R19:** the clamp ring's top face is 2.85 mm round its bore (46.0 mm across), a named exception to `MIN_WALL`: the
  ring carries only its ribs' clamp, about 100 N, in compression, and every way to 3 mm broke R13, R17, `FIT_SLIP`
  or the overhang rule.
- **R22:** the nose row holds the servo to `SERVO_CLEAR` (0.5 mm) against the window's walls, its designed fit, and
  to 1 mm against everything else.
- **R23:** the bolts' reach is checked with the arm's other joints at zero: stowed, the arm stands over every bolt, so
  a swap starts by switching the robot off and setting them to zero by hand, the arm propped there (unpowered, the
  SO-101 won't hold a pose).

**Not verified** (listed in `cad/README.md`, "Estimates and open items"): the 6808's size, rating and mass; the inner
ring's land; the hub's light press; the clamp ring's rib force over the stack's tolerance; the coupling's twist,
calculated with its joints rigid; the keeper's torque path and lift; the horn spline's slide force; the leads as one
envelope; the STS3250's shape; the pan plug's size; the lead's slack loop over ±104°.

**Build and suite:** `python -m cad.build` (1072 s): 188 of 188 hard checks pass (171 before: 10 retired, 27 added),
and 39 of 42 reported rows (40 of 44). The three FAILs are the known ones: the battery's travel, ground clearance at
the low stance, and the body's structure mass (371.7 g, your call of 2026-12-04). The mass file
(`cad/out/mass_properties.json`) is unchanged by it. `python -m pytest -q -p no:cacheprovider`: 1559 passed, 1 skipped
(the STS3250: no STEP yet), 50 min.

## 21. Merged with `main` (2026-12-19)

On your "Merge locally" (2026-12-18): `main` (`777dffa`: §18's rotor inertia and STS3250 rating, §19's carry) was
merged into `arm-turntable`, and `main` was moved forward to the merge. The main folder stays on `stow-lift-83`, whose
own commit (§18) is in `main` already.

**The conflicts** (seven files, each a list or a paragraph both sides had grown; both sides kept in each):
- `cad/checks.py`: the check groups (`turntable_checks`, then `arm_carry_checks`), `ARM_STEP_ROWS` (the carry's
  three rows in; the old base's `ARM_FIT_ROW` and `ARM_RIB_ROW` stay out) and the module's docstring.
- `cad/build.py` and `tests/cad/test_build.py`: the imports (`jetson_case` and `turntable`).
- `README.md`: the stowed walk's paragraph, then the carry's section. `cad/README.md`: the BOM's notes (the disc's
  line and the Jetson cover's new path); the build wrote the BOM back unchanged.
- This page: `main`'s §18 and §19, and the turntable's section, which was also 18. It is §20 now, and the links to it
  in `cad/README.md` and the hexapod decisions are renumbered.
- `cad/out/mass_properties.json`: regenerated; only its params hash moved (the carry's constants change no mass).

**Build:** `python -m cad.build` (1333 s): 194 of 194 hard checks pass (171 at the split, the carry's 6 and the
turntable's 17), and 40 of 44 reported rows (the carry's 2 reported rows in, the turntable's net 2 out). The four
FAILs are the three known ones and §19's standing items, by design. The pan plug row, a FAIL on `main`, passes. The
carry's six hard rows pass on the turntable: its CoM margin is 224.5 mm for each item.

**Suite:** `python -m pytest` on the merge: 1626 passed, 1 skipped (1559 on the branch, plus the tests `main` added for
the carry and the rotor inertia). The tests that read the two READMEs ran again on their final text: 71 passed.

**The walks, re-run on the merge** (each measured the same way on `main` first, which gave §18's and §19's figures
back; read-only scripts, not the suite's):

| | `main` | The merge |
|---|---|---|
| Robot with the arm | 4939.9 g | 5066.6 g |
| Stowed walk, worst off the stow (full limits; stow caps), the wrist flex | 0.40°; 0.49° | 0.40°; 0.49° |
| Stowed walk, the wrist flex's mean torque, of its stow cap | 87 % | 87 % |
| Carry walk on the carry caps, worst sag (the wrist flex), forward; sideways | 0.790°; 0.787° | 0.791°; 0.787° |
| Carry walk, the wrist flex's mean and peak torque, of its carry cap | 92 %, 109–110 % | 92 %, 109–110 % |
| Carry walk, the elbow's peak, of its cap, forward; sideways | 99 %; 84 % | 99 %; 85 % |
| Carry walk, the tool point's `peak_accel_g` | 1.073–1.081 g | 1.078–1.079 g |

The arm's own figures don't move: the turntable's mass is on the pan axis, under the lift joint.

**The legs** (each gait at its top speed, 9 s after 3 s to settle; the worst leg's 1 s RMS as a share of its
sustained limit, coxa / femur / knee; `main`'s first):

| Gait, direction | Stowed, empty: `main` | The merge | Carrying the bottle: `main` | The merge |
|---|---|---|---|---|
| Tripod forward | 77, 82.5, 85 % | 77, 83.5, 86 % | 77, 81.5, 87 % | 77, 82.5, 88 % |
| Tripod sideways | 75, 98.4, 93 % | 75, 99.3, 94 % | 75, 99.5, 94 % | 75, **100.5**, 95 % |
| Ripple forward | 52, 70, 62 % | 52, 71.5, 62 % | 53, 70, 63 % | 53, 71, 63 % |
| Ripple sideways | 48.5, 73, 65 % | 49, 73.5, 65 % | 48.5, 75, 65 % | 48.5, 75, 66 % |
| Wave forward | 39.5, 65, 56 % | 39.5, 66, 57 % | 49, 62, 52 % | 49, 63, 53 % |
| Wave sideways | 43, 63.5, 59 % | 43, 64, 60 % | 36, 77, 62 % | 36, 77, 62.5 % |

The peaks, of stall, are as before: 97.8 % at most, the same femur.

- **Carrying the bottle, the tripod's femur walking sideways passes its sustained limit: 100.5 %.** §19 called its
  99.5 % a thin margin that a little more load would pass, and the turntable's 127 g is that load: it adds up to
  about 1 point to the femurs, in every gait. The 1 s RMS peaks over the limit and comes back under; the monitor's flag is
  clear at the end of the 9 s. This is a finding for you, not something I changed: the merge keeps every limit as it
  was. Ripple and wave carry with room (the femurs 77 % at most), and so does the tripod forward (82.5 %). The
  redesign study's gait refit (its femur 98 → 85 % stowed, measured before the turntable) is the fix it points to.
- **Stowed, nothing goes over in any direction.** All three gaits at top speed, forward, backward, either side, both
  forward diagonals, turning on the spot and turning while walking, 12 s each from a standing start: the worst is
  99.4 % (a tripod femur walking left), 98.5 % on `main`.
- Not re-run: the scripted picks' own figures and the carry's spawn-landing sag; the suite's pick and carry tests
  ran on the merge.


## 22. The arm in ASA, and the housing's fit test (2026-12-28)

You asked "can we print the arm in asa?", then said "Switch to ASA" to this split, "also lets do a turntable housing
fit test", and, of the stock links, "lets change those links to 3 walls and 20% infill". It replaces your 2026-12-03
choice to keep the arm in PETG (§5's crush ribs, then in the old base).

**What prints in what** (`ARM_MATERIAL`, ASA; our own parts keep 5 walls and 40 %):

| Parts | Material |
|---|---|
| The turntable unit but its discs, `arm_shoulder_bracket`, the stock shoulder motor holder, `gripper_palm` | ASA (were PETG) |
| The stock upper arm, lower arm, wrist holder and wrist | ASA at 3 walls and 20 % infill (`PRINT_SETTINGS["arm_link"]`) |
| `wrist_cam_bracket` | ASA (as since 2026-12-07) |
| `gripper_jaw_a`, `gripper_jaw_b` | PETG: their teeth take 45.9 MPa at the servo's full stall, within PETG's 47 and over ASA's 43 along its layers |
| `arm_pan_disc` × 2 | PETG: at ASA's modulus along its layers (2379 MPa for 1800) they would push the servo 20.9 N sideways (20 allowed) and 15.5 N over the float (12.5) |
| The claws, the rest pad | TPU |

No part changed shape: the print STEPs are the same solids, so a PETG part you already have fits an ASA one.

**My calls:**
- **ASA's limits.** Across the layers the arm's ASA parts are held to `ARM_LAYER_MPA`, 15 MPa: half of
  `ASA_STRENGTH_MPA`, the camera bracket's rule. Along them, `ASA_STRENGTH_ALONG_MPA`, 43 (the data sheet's X-Y 43.8 ±
  0.8, its low end). *Otherwise:* PETG's 14 scaled by the makers' own sheets (32 / 42.8 MPa in Z) is 10.5 MPa; every
  row passes at that too.
- **The coupling's spacer stays 17 mm.** Its twist now counts ASA's shear modulus (`ASA_G`), 0.0275° for 0.030, and
  with that room the search's tie-break would take 18 mm (14.1 N of side load for 15.8, the float force the same). That
  would change the spacer's and the horn adapter's shapes. *Otherwise:* `TT_DISCS` to 18 and reprint both.
- **The stock links are weighed as printed** (`cad.stock_links`, `STOCK_LINK_INERTIALS`), no longer at the official
  model's masses. At your 3 walls and 20 % they are 134 g of plastic against the model's 121 g: the links with their
  servos weigh 108.8, 109.9 and 80.5 g for 103, 104 and 79. At 5 walls and 25 % they would be 175 g. Their few small
  screws aren't counted.
- **The shoulder's stock motor holder stays at 5 walls and 40 %** (15 g): it holds the shoulder lift's STS3250, the
  arm's most loaded joint. *Otherwise:* `turntable.stock_holder`'s print class to `arm_link`.
- **The carry pose stays yours,** (0, −85, −10, 89, −87.21, −4.5). With the new masses the search returns
  (0, −90, −5, 89, −87.21, −4.5), but the two tie exactly: the same view hidden (95.54 %) and the same worst load, the
  wrist flex at 91.1 % of its cap (91.8 before). On `main` yours won by a rounding error of 1e-16. The other sits 7 mm
  lower and works the shoulder lift harder (54 % of its cap for 51). The search's test now accepts a tie, and still
  fails if some pose hides less or loads less. *Otherwise:* `ARM_CARRY_DEG` to the search's, and re-run the carry.
- **`CRUSH_RIB_FLOW_MPA` stays a PETG estimate,** and no check applies it to the carrier's or the clamp ring's ribs.

**The numbers:**

| | PETG (`c62654f`) | ASA | Limit |
|---|---|---|---|
| Gripper | 106.9 g | 102.6 g | |
| Shoulder link | 196.6 g | 187.0 g | |
| Upper arm, lower arm, wrist links (servos in) | 286.0 g | 299.2 g | |
| All that turns on the pan | 759.3 g | 758.6 g | |
| The unit's fixed half | 142 g | 135.5 g | |
| The arm in all; the robot | 901 g; 5066.6 g | 894 g; 5059.4 g | |
| Heaviest item at the zone's far corners | 260 g | 259 g | |
| Shoulder lift holding 150 g there | 1.323 N·m | 1.326 N·m | 1.568 |
| Tipping at 2 × the worst pick; load per bearing | 3.15 N·m; 185 N | 3.15 N·m; 186 N | 3450 N |
| Bearing seats; upper ledge | 0.51; 0.057 MPa | 0.51; 0.057 MPa | 14 → 15 |
| New bracket's section | 2.64 MPa | 2.65 MPa | 14 → 15 |
| Coupling twist (the spacer's share) | 0.249° (0.030) | 0.247° (0.0275) | 0.25° |
| CoM, arm stowed (mm); tripod margin | 17.09, −0.15, 50.25; 106.9 mm | 16.81, −0.17, 50.37; 107.1 mm | |
| Stowed, of its cap: shoulder lift; wrist flex | 52; 87 % | 49; 85 % | 100 % |
| Carrying, of its cap: wrist flex | 91.8 % | 91.1 % | 100 % |
| Tripod sideways, stowed: femur, 1 s RMS | 99.3 % | 99.3 % | 100 % |
| Tripod sideways, carrying the bottle: femur | 100.5 % | 100.4 % | 100 % |

**The fit test:** `cad/out/step/test/turntable_housing_fit_test.step` (`cad.housing_coupon`), a ring 58.2 mm across and
10 mm tall, 6.8 g, cut from the housing itself: its upper seat and 3 mm of the ledge under it, so a change to the housing
changes the test. Three slots through the floor open under the outer race, to push the bearing back out by that race
(my addition). `cad/README.md`, Printing, says what a right, a tight and a loose fit look like and what to change. It
tries the bore alone: the hub's 40 mm seats, an outside fit, want their own print, as the README says.

**With the legs in ASA too** (R73, the CAD decisions' section 14, the same day; 4913 g): the femur reads 98.3 % stowed and
99.5 % carrying the bottle, the CoM is at (17.31, −0.17, 50.86) mm and the tripod's margin 106.7 mm. The table above is
from before that and before `main`'s feet (R72). The arm's own stow and carry figures don't move, but for the stowed
elbow in the sim, 0.118 N·m for 0.117.

**Not checked:** ASA's shrinkage on your printer (what the ring is for), the palm's and the stock links' strength in any
material, and how an ASA crush rib relaxes.

## 23. 20-tooth gripper gears (2026-12-29)

The gripper's gears went from 21 teeth to 20, with a 0.6 mm fillet in each root corner: R74, the CAD decisions'
[section 15](2026-11-26-hexapod-cad-decisions.md#15-screw-holes-the-plug-window-and-the-grippers-gears-r74). It replaces
the 21 teeth, the −0.141 shift and the 45.9 MPa in the sections above.

| | 21 teeth | 20 teeth |
|---|---|---|
| Profile shift, modules | −0.141 | +0.391 |
| Tooth's thickness at the reference circle | 2.79 mm | 3.56 mm |
| Bending stress at full stall, one jaw alone (PETG 47) | 45.9 MPa | 28.6 MPa |
| Root corner's peak, a 2-D finite-element tooth loaded at its tip | 109 MPa | 55 MPa |
| Gap between the teeth, each side | 0.14 mm | 0.14 mm |
| Contact ratio (1.2 or more hands over smoothly) | 1.67 | 1.32 |
| Least clearance to the wrist, at −92° and 97° of roll | 1.018; 1.344 mm | 1.044; 1.366 mm |
| Jaw A; jaw B; palm | 17.8; 14.9; 34.0 g | 17.7; 14.7; 34.1 g |

The gripper's range, the wrist roll's range, the hold and the tool point don't move. The sim's one known false contact
goes: jaw B's collision box, a little narrower, now clears the front foot by 1.1 mm at the corner pose where the two
overlapped by 0.3 (the jaw itself is 3.7 mm clear there, as before). The same box also clears the front-left knee's lead
by 1.0 mm on the way to the pick zone's (260, +60) corner, where it touched by 0.47 and needed the exact solids to pass.

## 24. Jaw A's shoulder (2026-12-29)

**Your call:** you thought jaw A might be too thin, and said to fix it.

**What was wrong.** The servo's horn turns jaw A's side plate, and the plate turns the block that holds the claw. The two
met only along an edge, 0.14 to 1.2 mm thick (about 7 mm² of plastic in all), and the servo's whole torque crossed it.
The claws brought it in (cf7dfbb, 2026-12-07): the block's face on that side moved from z −21 to −15.5, to give the claw's
screws their thread. The plate runs from z −22 to −17.7, so it no longer overlapped the block. No check looked at it:
the build only asked that the jaw be one solid, and it was.

**The fix.** A shoulder, `gripper_jaw_a.shoulder`: solid jaw from the block's face out to z −21, 21.4 mm wide and 7 mm
tall, above the claw's screw heads.

| | Before | After | Limit |
|---|---|---|---|
| Least plastic across the joint | about 7 mm² | 136 mm² | |
| Its thinnest place | 0.14 mm | the plate itself, 4.7 mm | 3 (`MIN_WALL`) |
| Shear between layers at the servo's full stall | no layer crossed | 10.6 MPa | 14 (PETG) |
| Jaw A; the gripper | 17.7; 102.4 g | 18.3; 103.0 g | |

The gripper's range, its collision boxes and the tool point don't move. The build passes 194 of 194 hard rows and 40 of
45 reported, as before. 1655 tests pass, three of them new, and 1 is skipped, as before.

**My calls:**
- **Jaw B doesn't get one.** It turns on a pin and its gear drives it, so it has no such plate. It is built from jaw A
  mirrored, and with the shoulder it would come 0.36 mm from the palm (0.5 needed).
- **The shoulder stops at z −21,** where the block's face was before the claws, and 0.75 mm above the screw heads, so
  they seat and a hex key reaches them. *Otherwise:* `SHOULDER_Z` in `cad/parts/gripper_jaw_a.py`.

**What to print again:** jaw A. If the jaws you have are from before 2026-12-29 (21 teeth), print both: 20 teeth don't
mesh with 21.

**Not checked:** the 10.6 MPa is a formula for a plain rectangle in torsion, not a load test, and it leaves out the
corners' peaks.
