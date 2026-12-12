# Arm pan turntable: a drop-in unit through the arm pad (design)

Status: **approved by the user on 2026-12-10** (at `4bd1174`), with its later amendments: the coupling's float
limit raised to 10 N (`522ebd5`) and then 12.5 N (`987fea6`), both the user's calls, and the execution rulings
marked in the text (`921c6ef`, `b1a2df1`). Date: 2026-12-10. Branch `arm-turntable`, from `main` 3f790e1.

This doc replaces the parked draft of 2026-12-06, which was never committed. It builds on
`2026-12-02-arm-turntable-design.md`, which was not pursued; sections reused from that draft say so. Calls marked
**(my call)** are the controller's, not the user's.

## 1. Intent and why

The user (2026-12-02): "Currently the servo is holding the weight of the arm on the bottom. We have bearings we
want to use so that the frame holds the arm and not the servo."

How the arm is held today:
- The stock shoulder bracket (`Rotation_Pitch_SO101`) is a U round the pan STS3215.
  - It is screwed to the servo's output horn on top and to its rear idler horn underneath.
  - It reaches 46.2 mm below the pan output.
- `arm_base` and `arm_base_collar` grip the servo's case with crush ribs.

So the arm's whole weight and tipping go through the pan servo's output and its idler:
- **Weight:** 682.2 g of arm on the pan, with the claws.
- **Tipping:** the worst pick tips it with 1.53 N·m, static.
- **Rib stress:** the tower's ribs take 39.4 MPa at twice that, against PETG's yield of 47.

**Success:**
- The arm's weight and tipping go through two 6808 bearings into the top plate.
- The pan servo only turns the arm.
- The servo can be changed by lifting one unit out from above, without opening the body.
- Every arm check still passes with the same stow and pick poses.

## 2. What the user decided

1. **The bearings:** 2 × AXK 6808-2RS, 40 × 52 × 7 mm, stacked 10–20 mm apart. They are on the parts sheet: "arm
   base turntable: two stacked 10–20 mm apart to resist tipping".
2. **The servo under the top plate** (2026-12-06 sketch): output up, driving a shaft that rises through the
   bearings.
3. **Cables outside the shaft, not through it** (2026-12-06).
4. **Drop-in from above** (2026-12-10). The servo, coupling, shaft and bearings make one unit. It drops into a
   window in the arm pad and bolts down by a flange. To change the servo, lift the unit out with the arm on it.
   - The user chose this over two others: a hatch in the floor, which needs no arm removal but whose bolt lip runs
     into the fuse panel or the side wall; and a servo fixed under the plate, where a swap means taking the top plate
     off.
5. **The playback** ("Looks right", 2026-12-10):
   - a coupling with no play that takes up the misalignment;
   - cables kept above the plate, out to the deck;
   - PETG parts;
   - the window and the moved bolts in the pad.

**One correction to that playback, found while writing this:** the stock shoulder bracket can't bolt onto the
shaft. Its U wraps under the pan servo, right where the bearings go. A new bracket replaces it (§5.6).
- **What stays stock:** the parts it holds, the motor holder and the shoulder-lift STS3250.
- **What changes:** the arm's geometry doesn't. The 2026-12-02 draft reached the same call (its T5).

## 3. Goals, non-goals, anti-goals

### Goals

- **New printed parts replace `arm_base`, `arm_base_collar` and the stock `Rotation_Pitch_SO101`:**
  - the unit's housing, with its flange and the servo's carrier;
  - the hub, the shaft;
  - the coupling's parts;
  - the inner races' clamp ring;
  - the new shoulder bracket.
- **The bearings carry the load:** all the turning parts' axial load and all the tipping go through the 6808 pair.
  The pan servo's output carries torque only, apart from what the coupling passes (bounded in §5.5).
- **The pan output stays where it is:** (`ARM_PAD_X`, 0, `BODY_TOP_Z` + `ARM_BASE_PAN_Z`) = (90, 0, 91.35).
  - The shoulder frame, so the arm's kinematics, `ARM_STOW_DEG`, the pick poses and the pick zone keep their
    values.
  - The stock motor holder, the STS3250 and everything after it keep their places relative to that frame.
- **The body changes only at the pad:**
  - the window;
  - the pad's bolts and nut pockets moved round it;
  - the 20 mm cable hole (`ARM_PASS_D`) removed.
- **New checks for the new load path (§5.10).** Every existing check and test passes. The rows that only meant
  something for the old base retire.

### Non-goals

- **No changes to these arm values:** the height (`ARM_BASE_PAN_Z` stays 54.2), the pan range (`ARM_PAN_RANGE_DEG`
  stays 104; §5.9), the stow pose, the pick zone, the gripper and the camera.
- **No other stock SO-101 part changes**, only the shoulder bracket it replaces.
- **Nothing else on the body moves:** its outline stays square, and the deck, the Jetson case and the fuse panel
  stay where they are.
- **No cable runs through the shaft or into the body** outside the unit.

### Anti-goals

- **A coupling with slop.** Backlash at the pan is multiplied at the jaws: 1° is about 7 mm at 400 mm reach.
- **The servo still in the load path by a back door**, for example:
  - the horn bolted hard to the hub;
  - the carrier locating the servo's output against the bearings' axis;
  - the bracket touching the servo.
- **A swap that needs the body opened**, or the bearings pressed out, to change the servo.
- **Bearing seats that only fit in the CAD.** The seats print to a press fit, and the parts assemble in a real
  order.
- **Numbers typed in by hand where a STEP or the official model gives them.**
- **Relaxing** the pick zone, `ARM_ITEM_MASS_G`, D5, the torque caps, the stow caps or the stow rules.

## 4. Approaches considered

How the servo comes out decides where it mounts (the user's pick in bold):

1. **A drop-in unit from above.**
   - How it goes in: servo, coupling, shaft and bearings in one housing, dropped through a window in the pad and
     held by a flange.
   - Swap: lift the unit out with the arm.
   - Cost: a window in the pad where the arm's load comes in, so the flange has to spread it.
2. **A floor hatch.**
   - How it goes in: the servo sits on a bolted hatch under the nose's floor, like the fuse panel.
   - Swap: the arm stays on.
   - Cost: a hole in the floor of the box, and a hatch bolt lip that runs into the fuse panel or the side wall in
     every orientation tried.
3. **Fixed under the plate, like the coxa servos.**
   - How it goes in: the simplest of the three.
   - Swap: the top plate has to come off, with its walls and deck posts.

Earlier, the 2026-12-02 draft put the servo above the plate under the bearings. That raised the arm by 22–32 mm,
and the user's 2026-12-06 sketch moved the servo below the plate instead.

## 5. The design

Frames are as in `cad/arm.py`:
- the torso frame is the body's;
- the arm frame has its origin at the pan output (`arm.pan_output()`), with x forward at pan 0 and z up.

### 5.1 The stack, bottom to top

At the pan axis (90, 0), in torso z:
- the bottom plate's top face at −4.85; nothing may go below `BODY_FLOOR` (−20, a hard check);
- the pan STS3215, hanging in the body's nose with its output up, its housing's top near the top plate. For
  example, with its top at 37.15 its bottom is at 2.15, 7 mm over the floor;
- the coupling on its horn;
- the lower 6808, the gap, the upper 6808, in the housing above the plate;
- the hub through both inner races, its top face meeting the new bracket's flange, a flange's thickness below the
  pan output (z 91.35);
- the new shoulder bracket: its flange on the hub, and above it the stock bracket's top from arm z −4 (§5.6), with
  the stock motor holder (10–38 mm above the pan output) and the STS3250 (19–64 mm above) as today.

There is room. Under the new bracket's flange (arm z −4, less its thickness: about z 82 in the torso for a 5 mm
flange), the housing has about 43 mm above the plate's top (37.15) once it clears the flange by `ARM_SWEEP_CLEAR`.
The two bearings and their gap need 24–34 mm of it (7 + 10–20 + 7), and the coupling sits low, partly in the window.
Today's `arm_base` and collar reach z 83.35.

### 5.2 The room in the body's nose

Measured on `main` with read-only probes of `cad.assembly.torso()`. The nose is the box ahead of x 65, between W2's
side walls:

| What | Where (torso) |
|---|---|
| Nose inside | x 65–115, \|y\| < 36.5 (W2's side walls' inner faces; the front wall's at x 115) |
| Top plate's underside | z 33.15; **29.15 under the pad** (`ARM_PAD_T` 8 over \|x − 90\|, \|y\| ≤ 26) |
| Bottom plate | z −11.85 to −4.85 under the nose |
| Front wall's middle boss | x 106–115, \|y\| ≤ 6, up to z 11.05 |
| Front corner bosses | x 106–115, \|y\| 27.5–36.4, up to z 11.05 |
| Rear corner bosses | x 64–72.5, \|y\| 32–36.4, up to z 6.45 |
| Fuse (vendor) | x 22–62, y −26.5 to −11.5, z −4.85 to 10.15 |
| Fuse panel (under the floor) | x 15–64, y −38.8 to 0.8, z −17.85 to −4.85 |

The parked draft's 38 mm of height holds only under the 4 mm plate. Under the pad it is 34.0 mm, against the servo's
35. The unit passes the servo through the window, so the pad's thickness no longer limits it.

**The servo's orientation:** the output is 10.2 mm from one end (`STS3215_GEOM.shaft_from_end`), so the 45.2 mm body
reaches 35 mm the other way.
- **Pointing forward:** it hits the front wall's middle boss.
- **Lying sideways:** it ends 1.5 mm from W2.
- **Pointing back, as today (my call):** this one fits.
  - It is turned about 5° about the pan axis, its rear end toward +y.
  - The bare housing's footprint is then x 54.1–101.2, y −13.2 to 15.4.
  - It clears the fuse by about 1.6 mm (at the fuse's front corner) and the front boss by about 5 mm.
  - The builder may pick another angle or orientation, if the clearances in §5.3 hold.

### 5.3 The unit's housing (my call on its shape)

- **The part:** one printed PETG part if it prints, two if assembly needs it (the builder's call).
- **The flange:**
  - It sits on the pad's top face and bolts down with M3s into captured nuts in the pad, heads counterbored.
  - Each bolt can be reached from above with the arm on, at some pan angle in range. Lifting the unit out never
    needs the arm off.
  - In plan the unit stays inside `ARM_KEEPOUT` (x 50–130, \|y\| ≤ 40), as today's base does (x 50–116, \|y\| ≤ 26).
- **The bearing seats:**
  - two outer-race seats at the 52 mm OD with `FIT_PRESS`;
  - each outer race against a ledge on the gap's side, so the pair can't spread under the tipping (the 2026-12-02
    draft's T2);
  - the gap between them is 10–20 mm (the user's range; the builder's pick within it).
- **The servo's carrier:**
  - It sits in the window and holds the servo by the top of its housing, by its far pair of top case screws (R13: the
    supplied self-tappers), the way the coxa servos hang from the top plate, with crush ribs on its walls as the coxa
    cradles have.
    - This said four screws. Building it found that the near pair's heads sit inside the coupling's room, 0.9 mm
      from the turning horn; the coxa servos hang by the far pair too (execution ruling, 2026-12-11).
  - Its torque reaction goes into the carrier.
  - Below the carrier the servo hangs bare. With its plugs and leads it clears every body solid by at least 1 mm
    (my call) and stays above `BODY_FLOOR`.
  - The carrier walls the servo only where the room allows; the fuse side has 1.6 mm.
- **The window:** the bare servo passes straight down through it with `SERVO_CLEAR` all round, and the carrier fills
  it. The unit goes in and comes out straight up.
- **The carrier comes off the housing (my call).** It bolts to the housing from below with M3s. The servo's case
  screws go in from above through the carrier, under the coupling, so the servo can only come off its carrier on
  the bench.
- **The swap:**
  1. Unplug the bus lead at the arm's URT-2 and the camera's cable at the Jetson, both on the deck. The
     pan-to-STS3250 lead goes up with the unit.
  2. Undo the flange's bolts and lift the unit out with the arm. Lay it on the bench with the arm supported.
  3. Unbolt the carrier from below and slide it and the servo down off the coupling.
  4. Unplug the servo and unscrew it from its carrier.
  5. Reverse to refit. The bearings stay in the housing throughout.
  This goes in `cad/README.md` as assembly steps. No check beyond the flange bolts' reach (above) is needed.
- **The leads' channel:** the pan servo's two bus leads run up the carrier from its plugs (underneath, near the
  output end: `STS3215_GEOM.cable_exit`) to above the flange, in a `BUS_CABLE_W` slot. The plugs go on before the
  unit drops in.

### 5.4 The hub (the 2026-12-02 draft's T3, adapted)

- **The seats:** a printed tube through both inner races, a seat for each at the 40 mm bore.
- **The clamp:** both inner races are clamped axially, by the hub's own shoulder under the lower race and a printed
  clamp ring over the upper race, which the new bracket's flange squeezes on the hub's bolts. The pair holds the hub
  up and keeps it from tipping, with no load on the servo.
  - The hub goes into the bearings from below, so above its shoulder it stays inside the inner races' bore.
  - The races are clamped only once the bracket is on. Until then the hub's press fits hold the pair.
  - This said a shoulder under the top face and a clamp ring at the bottom on M3s into nuts in the hub. Building it
    found that those nuts need bosses inside the hub's bore, and the coupling's upper disc can't pass them on its way
    up to its seat (execution ruling, 2026-12-11).
- **The top face:** the new bracket's flange's seat, a flange's thickness below arm z −4 (§5.6).
  - M3s on a bolt circle as large as the hub allows, nuts in the hub or the bracket. The circle is inside the inner
    races' bore, on the side where the stock bracket leaves room for the nuts.
  - The joint carries the whole tipping moment, so the horn's 14 mm screw circle won't do.
- **The coupling's hub-side half:** a web inside the hub's top. The coupling nests in the hub's bore (§5.5) and goes in
  from below once the bracket is on.
- **Solid or hollow:** the builder's call. No cable runs through it.

### 5.5 The coupling (my call on the numbers; its form is the builder's)

It joins the servo's horn to the hub:
- **No backlash.** Any squeezed element is preloaded, the way `FIT_CRUSH` ribs are.
- **Twist:** at most 0.25° at the pan servo's sustained torque, 0.97 N·m (0.33 × 2.94, `hexapod.config.STS3215`).
  That is about 2 mm at 450 mm reach.
- **Sideways:** at most 20 N on the servo's output, with 0.3 mm of offset between the output and the bearings'
  axis. One printed housing holds both the servo and the bearings, so the offset is about the print's error.
- **Axially free:** ±0.5 mm of float, pushing at most 12.5 N. The bearings locate the hub axially, so the servo
  carries no other axial load. This also lets the servo slide off downward for a swap.
  - This was 5 N. Planning found that the servo's plugs and lead bends set its top at z 37.8, so the coupling has to
    nest in the hub's bore, and the only form that fits pushes about 6.6 N. The user approved 10 N on 2026-12-11.
    Today the servo carries the arm's weight, about 7 N, plus all the tipping.
  - Then 10 N. Counting the spacer's torsion in the twist (below) needs 1.0 mm discs, which push about 12.3 N. The
    user approved 12.5 N on 2026-12-11, over keeping 0.8 mm discs at 0.27° of twist.
- **The checks:** all three come from a calculation the build reports, in the style of `cad/stiffness.py`. Twist
  and sideways rows are hard.
  - The twist counts the spacer's torsion in series with the discs. The bolted joints, the hub's web and the horn
    adapter are taken as rigid (§7). Building it found that the discs alone come to 0.249° (execution ruling,
    2026-12-11).
- **Clocking:** LeRobot's calibration sets the arm's zero, so the coupling's clocking only has to assemble.

Candidate forms, for the builder to size and pick by that calculation:
- **A jaw coupling with a squeezed printed TPU spider.** This was the playback's pick. Its sideways stiffness may be
  too high: a rough estimate puts a spider of the needed twist stiffness well over 20 N at 0.3 mm.
- **An Oldham coupling** whose middle disc's tongues are squeezed in their slots, for example with TPU faces.
  Sideways it pushes only by friction.
- **Two thin discs with a floating spacer.** The 2026-12-02 builder check found a single disc pushes 200–1,000 N at
  0.2–0.5 mm of offset. Two discs and a spacer fix that, at 8–12 mm more height, and the height is available.

### 5.6 The new shoulder bracket (the 2026-12-02 draft's T5, adapted)

- **Why it can't stay stock:** `Rotation_Pitch_SO101` spans arm-frame z −46.2 to +38 and x −12.2 to +47.6. Its U's
  web is 22.8 mm from the pan axis, and its lower arm runs under the pan servo at radius 0. The bearings and their
  housing (about 60 mm across) need that space.
- **The stock interface, kept:**
  - every face, hole and screw the stock bracket uses to hold the motor holder and the shoulder-lift STS3250, in the
    same places relative to the shoulder frame;
  - the same fasteners, so the stock holder and servo go on as before.
- **The bottom:** a flange on the hub's top face, in place of the U.
- **What the stock part holds, and where** (measured from the STEPs, arm frame, pan 0):
  - The motor holder spans z 10–38 and the STS3250 z 19–64, wholly above the pan output.
  - Above z 10, the bracket is the STS3250's cradle (x 18.1–47.6).
  - From z 0 to 10, it is its top plate, about 1,450 mm² in section (x −12.2 to 47.6, \|y\| ≤ 19.7), which the horn
    meets at z 0.
  - From z −4 to 0, the plate's underside steps down.
  - Below z −4, only the U's web (x 22.8–47.6, \|y\| ≤ 19.7, 630 mm²) and its lower arm remain.
- **How it's made (my call):** generated from the stock STEP, as `cad.twin_jaw` makes the claws.
  - The stock bracket is kept from arm z −4 up, so every interface face is untouched. The web and the lower arm go.
  - A flange is fused under it.
  - The hub's top face meets the flange's underside. Only the cut and the flange's thickness are new.
  - The fixed housing stays below the turning flange, clearing it by `ARM_SWEEP_CLEAR`. Nothing that turns reaches
    lower than the flange, so the housing's radius is limited only by the keep-out and the checks.
  - Its STL is generated and never committed. A fresh clone without the STEPs skips with the fetch message, as the
    claws do.
- **Its section:** the top arm now carries the whole tipping moment into the flange, so it is checked (§5.10).
- **The M3-only rule** applies to the flange joint. The stock holder keeps its own screws.

### 5.7 The cables (my call, within the user's "outside the shaft")

- **The bus:**
  - The lead runs from the arm's URT-2 on the deck to the pan servo's first plug, down the unit's channel.
  - The second plug's lead comes back up the channel and out above the flange. It reaches the STS3250 with a slack
    loop for the pan's range, as the stock SO-101 runs its pan-to-shoulder lead.
- **The camera's USB-C:** along the arm as now, with its pan loop outside the housing.
- **The checks:** the existing pan-lead checks (`pan_lead_route`, `lead_gap`, `plug_sweep`) are re-aimed at the new
  parts. The plug row "arm pan servo plugs vs shoulder (BUS_PLUG estimate)" is one of today's reported FAILs. It is
  re-measured: the U that hit the plugs is gone.

### 5.8 The body

- **The window,** where the carrier sits.
- **The pad:** its 8 mm zone and nut pockets moved round the window to suit the flange; the 20 mm cable hole goes.
- **Stiffness:** the body stiffness rows are rerun with the window. The arm pad's row stays hard and must pass.
- **If it fails, the builder may (my call, in this order):**
  1. deepen the pad's thickened zone under the plate, as far as the servo, its leads and their 1 mm clearance
     allow;
  2. add ribs under the plate, from the window's edges to W2's side walls and the front wall;
  3. move the flange's bolts outward.
  The plates' outline, the walls' positions and the window's size don't change for it. The grams it adds are
  reported: the body structure's mass row is already a reported miss the user accepted.
- **The cost:** the ASA top plate has to be printed again (178 g in Orca).

### 5.9 Height and pan range (my calls)

- **`ARM_BASE_PAN_Z` stays 54.2.** The stack has room for it, and keeping it holds the stow and the picks.
- **`ARM_PAN_RANGE_DEG` stays 104.**
  - The stock bracket's lower arm set it (`pan_range_that_clears`). More may clear without that arm, but nothing
    needs more.
  - The cable loop is sized for ±104°.
- **Both become design values (my call).** Their `params.py` comments change from "measured" to "kept from the
  stock base's measurement, so the arm's poses hold". `lowest_pan_z` and `pan_range_that_clears` are reported as
  information on the new parts, not asserted equal. The hard checks are the sweeps clearing at the kept values.
  Tests that pin the old measurements are rewritten to that.
- **The shoulder sweep check stays:** the new bracket, holder and STS3250, turned over the range, clear everything
  under and beside them by `ARM_SWEEP_CLEAR`, the unit included.
- **The stow and pick checks run as they are:** the unit replaces the old base among their obstacles.

### 5.10 Loads (reported; hard where a printed part or a screw could fail)

**The load case:** the worst static tipping over the pick poses, recomputed with the new parts' masses (1.53 N·m
today), times `SHOCK_FACTOR` (2).

| What | Check | Row |
|---|---|---|
| Each 6808's radial load | the moment over the bearings' centre spacing: 3.06 N·m over 17–27 mm is about 110–180 N; the axial load is the turning weight. Against the AXK listing's rating, flagged unverified | reported |
| The seats' bearing stress | against `PETG_STRENGTH_MPA` | hard |
| The hub-to-bracket bolts | tension, against M3 in PETG with nuts | hard |
| The flange-to-pad bolts | tension | hard |
| The new bracket's section | where the top arm meets the flange, against PETG's strength for its print orientation | hard |
| The pad | the body stiffness rows (§5.8) | as today |
| The servo | torque only; the coupling's twist and sideways rows (§5.5) | hard |

**Rows that retire:**
- "pan servo grip: rib stress at 2x the worst pick (G1)";
- "pan servo grip: rib stress at the pan's stall twist (G1)";
- the collar's slip;
- the stock base's fit checks (`base_fit_problems`, `rib_crush_problems`, `servo_fit_overlaps`).

### 5.11 Downstream (the 2026-12-02 draft's T10, adapted)

- **The mass report and `mass_properties.json`:**
  - The torso gains the unit: housing, carrier, the pan servo, the bearings' outer halves and the coupling's servo
    half. It loses `arm_base` (23.2 g) and the collar (12.9 g).
  - The shoulder link's inertial comes from its parts: the new bracket, the hub, the clamp ring, the bearings' inner
    halves, the coupling's hub half, the stock holder and the STS3250. The official model's `shoulder` body is no
    longer used for it.
- **Both MuJoCo models** (the sim's `model_builder` and the CAD export): the new shoulder inertial.
- **The rows that depend on mass:** the torque, stow-cap, CoM, margin and battery-balance rows (R69) are rerun.
- **The BOM:**
  - Added: 2 × 6808-2RS, the TPU coupling part if the form has one, and the new M3s with lengths from the
    fastener helper.
  - Removed: the old base's and collar's fasteners, and the stock `Rotation_Pitch` print.
- **The READMEs:**
  - `cad/README.md`: assembly steps for the unit, and the servo swap.
  - The arm decisions doc: a new section.
  - The hexapod CAD decisions doc: a row for the pad.

## 6. Constraints

- **The CAD spec and brief still hold:**
  - M3 screws and nuts only; the servo case screws and the stock holder's own screws are the exceptions;
  - PETG for the arm's parts, ASA for the body, and TPU only for a coupling element. The arm's rest pad is already
    TPU, so TPU is in the project;
  - the P1P's 250 mm bed, `MIN_WALL`, and the print rules (overhangs, teardrops, nut walls);
  - every dimension named in `params.py`, which stays stdlib-only and hashed;
  - `mass_properties.json` regenerated and committed whenever `params.py` changes.
- **Fits:** bearing seats `FIT_PRESS`, sliding fits `FIT_SLIP`, squeezed fits `FIT_CRUSH`.
- **Vendor files:** nothing is downloaded without the user's yes. The 6808 is modelled from 40 × 52 × 7. No new
  STEP is needed.
- **Tests:** a fresh clone without the vendor STEPs still builds and passes, or skips with the fetch message.
- **Never committed:** generated STLs, STEPs, renders, the SO-101 or camera STEPs, or anything made from them.

## 7. Unverified (flagged in the README and the decisions section)

- **The 6808-2RS:** its real size, rating and mass come from the AXK listing only. Its mass is about 25 g each, a typical 6808's.
- **The STS3250's housing, horn and rear shaft:** these are still placeholders equal to the STS3215's. Caliper them
  before printing the new bracket.
- **The coupling's stiffness:** calculated, not measured, with the bolted joints, the hub's web and the horn adapter
  taken as rigid. Twist the hub by hand against the held servo before fitting the arm.
- **The pan servo's plug size:** an estimate (`BUS_PLUG`), already an open real-arm check.
- **The cable loop over ±104°:** check it by hand with the leads fitted before powering the arm.

## 8. Left to the builder

- **The parts' exact shapes:** walls, ribs, windows and print poses, within §5's rules and the checks.
- **The split and the assembly order,** provided the servo comes out with the unit lifted, without pressing out the
  bearings.
- **The servo's angle about the pan axis,** within §5.2's and §5.3's clearances.
- **The flange's bolt count and layout.**
- **The bearing gap,** within 10–20 mm.
- **The coupling's form,** meeting §5.5's numbers.
- **The calculation methods** for the coupling, the seats and the bracket's section.
- **The test and check names,** following the existing patterns (`cad/checks.py`, `tests/cad/test_arm_base.py`).
