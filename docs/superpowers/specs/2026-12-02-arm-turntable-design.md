# Arm turntable: the frame carries the SO-101, not the pan servo — Design

Status: **not pursued.** On 2026-12-02 the user kept the original two-part base ("Keep original")
after a builder check found the coupling's problem below. This draft is kept as a record. Had it
gone ahead, it would have superseded D2 of `2026-12-02-so101-arm-design.md` and amended D3, D5,
D6, D8 and D9 there. Calls marked **(my call)** are the controller's, not the user's.

Builder check findings, unresolved because the design stopped here:
- **The coupling's side stiffness.** A single disc meeting T4's twist limit is roughly
  1,000–2,000 N/mm stiff in its plane. 0.2–0.5 mm of offset between the servo and the bearings
  would push the shaft sideways with 200–1,000 N. The fixes are two discs with a floating spacer
  (8–12 mm taller) or a servo left free to float sideways in the base.
- **The height rise.** Counted part by part it is about +22 mm (10 mm bearing gap) to +32 mm
  (20 mm gap), not 15–25.

## Intent

The user: "Currently the servo is holding the weight of the arm on the bottom. We have bearings we
want to use so that the frame holds the arm and not the servo."

Today the stock shoulder bracket (`Rotation_Pitch_SO101`) is screwed to the pan STS3215 at both
ends: 4 screws into the output horn on top, 4 into the rear idler horn underneath. Our `arm_base`
and `arm_base_collar` hold only the servo's case (two M2 self-tappers and the collar). So the
arm's whole load goes through the pan servo's output shaft and its rear idler: 485 g of arm,
up to 150 g of item, and the tipping moment when it reaches out. The tipping moment is the
larger load: 1.1 N·m static at the worst pick pose (measured over `cad.arm.pick_poses()`, item
at its held centre).

The bearings are in the user's parts sheet ("Trash Picking Hexapod", tab Parts & Cost):
**2 × AXK 6808-2RS thin-section bearings, 40 × 52 × 7 mm**. The sheet says what they are for: the
"arm base turntable: two stacked 10–20 mm apart to resist tipping; hollow center for arm cables".

Success: the arm's weight and tipping go from the turning parts into the two 6808s and through
them into the frame, and the pan servo only turns the arm. Every arm spec (sweep, stow, pick,
walking, both MuJoCo models) still passes, re-checked on the new layout.

## What the user decided

1. **The bearings:** the two 6808-2RS, stacked 10–20 mm apart, with the hollow centre used for
   cables (the parts sheet).
2. **The layout: a turntable on top of the pan servo** (option 1 below). The servo stands in the
   base, output up, as today. The two bearings sit in a fixed sleeve above it, and a printed hub
   turns in them. A new shoulder bracket bolts onto the hub and replaces the stock one. The servo's
   horn drives the hub through a coupling that passes torque only.
3. **The arm's shoulder-lift joint becomes an STS3250** (the parts sheet lists one STS3250 for the
   "arm shoulder"; asked which joint, the user said shoulder lift). The other five arm servos stay
   STS3215, the pan included.
4. **The arm camera's mount stays out of scope**, as in the first arm design (proposed; the user
   didn't object). See non-goals.

## Goals

- **Three new printed PETG parts replace `arm_base` and `arm_base_collar`:** the base with its
  bearing sleeve, the hub and the shoulder bracket. The coupling may be a fourth.
- **The 6808 pair carries the turning parts.** It takes all the axial load and all the tipping.
  The pan servo's output carries torque only, apart from what the coupling's own compliance
  passes (bounded below).
- **The SO-101 above the pan is unchanged.** The stock motor holder, the shoulder-lift servo
  (now an STS3250), the upper arm and everything after keep their places relative to the
  official shoulder frame. The arm's kinematics are the official model's, except that the base
  sits higher.
- **The STS3250 on the shoulder lift**, in the CAD, the sim's servo model, the masses, the torque
  checks and the BOM.
- **Every existing check and test passes** on the new layout. The constants measured from the old
  base are re-measured: `ARM_BASE_PAN_Z`, `ARM_PAN_RANGE_DEG`, `ARM_STOW_DEG`.

## Non-goals

- The arm camera (Orbbec Gemini 336, 99 g per the sheet): its mount, cable and mass. It's a
  follow-up; see the note under T9.
- Changing any stock SO-101 part other than the shoulder bracket it replaces. The motor holder and
  everything from the upper arm on stay stock.
- Moving the arm pad or changing its 4 × M3 pattern, the top plate, the deck or the lidar.
- Grasp physics, perception, drivers, as in the first arm design.

## Anti-goals

- **A coupling with slop.** Backlash at the pan shows up multiplied at the gripper: 1° is about
  7 mm at 400 mm reach. The coupling must be backlash-free.
- **A bearing pair that only fits in the CAD.** The seats must be printable to a press fit, the
  parts must assemble in a real order, and the pan servo must come out for replacement without
  pressing the bearings out.
- **The servo still in the load path by a back door.** For example, a hub bolted hard to the horn
  with the stack-up pushing the shaft up or down, or the bracket also touching the servo.
- **Numbers typed in by hand** where a STEP or the official model gives them. Interfaces measured
  from the stock STEPs are stored in `params.py` as measured constants, with a test that re-measures
  them when the STEPs are present (as `ARM_COLLAR_ENVELOPE` is today).

## Approaches considered

1. **A turntable on top of the pan servo (chosen by the user).** Servo fixed in the base, bearings
   in a fixed sleeve above it, the hub turning in them, the new bracket on the hub, and a
   torque-only coupling from the horn to the hub. The servo carries no load and stays still with
   its lead. The turning part is simple and light. Cost: the arm sits higher, by about 15–25 mm
   (an estimate; T8 measures it).
2. **The servo turns with the arm.** The bearings sit low, a fixed hollow post rises through them
   and holds the servo's horn, and the servo body is bolted inside the new bracket. It's about the
   same height. The turning part is bigger, and the post shrinks the cable hole to about 24 mm.
3. **Keep the stock bracket, with bearings under its bottom plate** (a hub bolted to the 4 holes
   where the idler horn was). The servo stays bolted to the bracket's top, so it still shares the
   load and must line up exactly with the bearings. The plate closes the cable hole, and the arm
   sits about 25–35 mm higher.
4. **Dropped: the servo beside the bearings, driving through gears.** It gives the lowest arm and a
   free centre, but the printed gears add slop at the pan. The servo would also land on the deck or
   in the front legs' sweep: the pad's keep-out is 80 × 80 mm, and the sleeve alone is about 60 mm
   across.

## The design

Frames as in `cad/arm.py`. The arm frame's origin is on the pan axis at the official `shoulder`
frame (`pan_output`): x forward at pan 0, z up. The torso frame is the body's.

### T1. The stack, bottom to top

On the pad (`BODY_TOP_Z`, pan axis at `ARM_PAD_X`, y = 0), from the bottom up:

- the base's floor;
- the pan STS3215, standing output up, its far end toward −x (as today);
- the coupling on its horn;
- the lower 6808, the gap, the upper 6808, all in the base's sleeve;
- the hub, through both inner races;
- the shoulder bracket on the hub's top face, in the plane of the official `shoulder` frame (where
  the stock bracket's top plate meets the horn today).

The stock motor holder and the shoulder-lift servo sit on the bracket above that plane as they do
on the stock bracket: holder 10–38 mm above it, servo 19–64 mm above.

### T2. The base **(my call on its shape)**

- **One printed part where the build allows, two if assembly needs it (the builder's call).** It
  bolts to the pad's 4 × M3 into the pad's captured nuts, as today, with the heads counterbored.
  It grips the pan servo's housing, now that nothing turns around it, and carries the bearing
  sleeve above.
- **The servo:** held by its case screws (R13: the supplied M2 self-tappers, clearance holes,
  not in the BOM) and by walls round its housing at `SERVO_CLEAR`. Its plugs underneath stay
  reachable, its lead runs to the deck's servo adapter (as now), and it can be removed without
  disturbing the bearings.
- **The sleeve:** two outer-race seats at the bearing OD with `FIT_PRESS`. Each outer race sits
  against a ledge on the gap's side, so the pair can't move apart under the tipping load. The gap
  between the seats is the cable chamber (T7).
- **Everything stays inside the pad's keep-out** (`ARM_KEEPOUT`, 80 × 80 mm in plan): the 52 mm OD
  plus walls is about 58–64 mm.

### T3. The hub **(my call)**

- **The seats:** a printed tube through both inner races, with a seat for each at the bearing
  bore. Both inner races are clamped axially: a shoulder at the top, under the bracket's face,
  and a printed clamp ring at the bottom on M3 screws into nuts in the hub. The pair then holds
  the hub up and keeps it from tipping, with no load on the servo.
- **The hollow middle:** open from the cable chamber up through the top face, with a window into
  the chamber between the bearings (T7).
- **The top face:** the bracket's seat, with M3 screws (nuts in the hub or in the bracket) on a
  bolt circle as large as the hub allows. The joint carries the whole tipping moment, so a
  14 mm horn-screw circle won't do.

### T4. The coupling **(my call)**

The coupling joins the horn to the hub. It is stiff in twist with no backlash, and loose axially
and in tilt: a **thin flexible disc**, bolted alternately to the horn (with the horn's own screws)
and to the hub, the classic disc coupling.

- **Twist:** at most 0.25° at the pan servo's sustained torque (0.33 × 2.94 = 0.97 N·m). That is
  about 2 mm at 450 mm reach.
- **Float:** with the servo's horn face off its nominal height by ±0.5 mm (print and stack-up
  tolerance), the disc pushes on the shaft with at most 5 N.
- **The check:** both numbers come from a calculation the build reports, in the style of
  `cad/stiffness.py`, and fail the build when over.

*Alternative:* bolt the hub hard to the horn. It's simpler, but any height mismatch then loads the
servo's shaft axially, which is the thing this change removes.

### T5. The shoulder bracket **(my call on how it's made)**

- **The stock interface, reproduced.** Our own build123d part replaces `Rotation_Pitch_SO101`. It
  keeps every face, hole and screw the stock bracket uses to hold the motor holder and the
  shoulder-lift servo, measured from its STEP, with the same fasteners, so the stock holder and
  the servo bolt on as before.
- **The faces stored as measured constants.** The interface goes into `params.py`, so a fresh
  clone builds the bracket without the vendor STEPs. A test re-measures it from the STEP when the
  STEP is present.
- **The bottom:** a flange on the hub's top face, in place of the stock U that wrapped the pan
  servo.
- **The M3-only rule** applies to our joints: the hub, the flange. The stock holder's own screws
  stay as the stock arm has them.

### T6. The STS3250 on the shoulder lift (the user's decision)

- **Position:** it takes the shoulder-lift STS3215's place: same frame, horn and output axis.
  `STS3250_GEOM` is the project's placeholder, equal to the STS3215's numbers and **unverified**.
  So the stock holder, the bracket's cradle and the stock upper arm (bolted to its horn and rear
  shaft) are assumed to fit it unchanged.
- **The sim:** the `shoulder_lift` actuator uses the `STS3250` servo spec (4.90 N·m stall,
  7.87 rad/s, 0.50 sustained, 74.5 g). The other five arm joints keep `STS3215`. Telemetry already
  takes each actuator's spec by name.
- **The CAD's torque checks** (stow cap, pick holding, heaviest item) use each joint's own spec.

### T7. The arm's cable **(my call; the parts sheet's "hollow center for arm cables")**

The pan servo is on the axis below the hub, so no cable can run straight down the axis. The bus
cable has to cross from the fixed base to the turning hub off the axis, and wind and unwind
through the pan's ±110° (T8).

- **The route:** from the pan servo's second plug (underneath it, fixed) up the outside of the
  servo inside the base, through a window in the sleeve into the chamber between the bearings.
  There it lies as a loose coil round the hub, like a clock spring, then passes through the hub's
  window and up its hollow middle to the shoulder-lift servo.
- **The gap:** the bearing gap is chosen (within the user's 10–20 mm) to give that coil room for
  the full pan range.
- **The check:** the chamber holds the coil's swept volume, and nothing that turns pinches the
  cable at the windows (a check on the coil's path; the builder's method).

*Fallback:* the cable outside the turntable with a slack loop, as the stock SO-101 runs it. A
camera USB cable is too stiff for the coil and would go this way (camera follow-up).

### T8. Height and pan range

- **`ARM_BASE_PAN_Z`** (pan output above the pad) is set by the stack: floor, servo, coupling, the
  bearing pair and its gap, the hub's top. Today it is set by the stock bracket's sweep. Estimate:
  15–25 mm higher than today's 54.2 mm. The value goes in `params.py` as derived from the parts.
- **The sweep check stays.** The shoulder link (new bracket, stock holder, STS3250) turned over
  the pan range clears everything under and beside it by `ARM_SWEEP_CLEAR`: the base and sleeve,
  the top plate, the coxa brackets at every walk-stance coxa angle, the deck, the Jetson, the
  spacers.
- **The pan range:** today's ±104° came from the stock bracket's lower arm hitting the pan
  servo's pins. That arm is gone, so **`ARM_PAN_RANGE_DEG` goes back to the official ±110° if the
  sweep clears there**. Otherwise `pan_range_that_clears` measures it, as now. The coil (T7) is
  sized for the final range.

### T9. Loads (reported, and hard where a printed part could fail)

- **The load case:** the worst static tipping moment over the pick poses, with the new masses
  (STS3250, the new bracket and hub), times 2 for shock, as the legs' stiffness checks do.
- **Bearing loads:** the radial load on each 6808 is that moment over the bearings' spacing.
  Today's 1.1 N·m gives about 130 N per bearing at a 17 mm centre spacing, and the axial load is
  the turning weight. Reported against the 6808's rating, from the AXK listing or a 6808 datasheet
  and flagged unverified.
- **Seat stress:** the printed seats' bearing stress under those loads, against
  `PETG_STRENGTH_MPA`. **Hard.**
- **The hub-to-bracket bolts:** their tension under the moment, against M3 in PETG with nuts.
  **Hard.**
- **The camera's mass:** 99 g at the wrist adds roughly 0.25–0.35 N·m to the tipping. The report
  also states the margin with 99 g at the tool point, so the camera follow-up starts from a
  number.

### T10. Everything downstream

- **The mass report and `mass_properties.json`:**
  - `arm_base` (the base, its bolts, the pan servo, the two bearings' outer halves) is computed
    from the new parts;
  - the shoulder link's inertial comes from its parts (our bracket, the hub, the coupling's
    turning half, the stock holder from its STEP volume, the STS3250), not from the official
    model's `shoulder` body, which included the stock bracket and the STS3215;
  - every other link keeps its official inertial;
  - the bearings' mass comes from the listing or a datasheet: the 6808s count, and
    `MASS_WIRING_ALLOWANCE_G` covers the small bearings only.
- **Both MuJoCo models** (the sim's `model_builder` and the CAD export): the base at its new
  height, the new shoulder inertial, the STS3250 actuator and the pan's limits.
- **The stow** (`ARM_STOW_DEG`): re-searched by `stow_search` under D5's rules. The stow's torque
  cap uses each joint's own servo spec.
- **The pick** (D6): every rule re-checked at the new height. The shoulder lift's margin is now
  against the STS3250's 2.45 N·m sustained. Recorded: the IK's 20° outward lean (decisions doc,
  Task 3) is kept only if still needed; straight down is preferred if it now passes.
- **The lidar shadow** (D4): re-reported at the stow and over the pick zone. A higher arm likely
  blocks more; it stays reported, not solved.
- **The BOM:** + 2 × 6808-2RS. The arm's servos become 5 × STS3215 + 1 × STS3250 (the sheet's
  count). The new M3 screws and nuts get lengths from the fastener helper. The old base's and
  collar's fasteners are removed.
- **READMEs:**
  - `cad/README.md`: the assembly order for the turntable and the cable coil;
  - the decisions doc: a short addendum pointing here.

## Constraints

- Everything in the CAD spec and brief still holds:
  - M3 screws and nuts only (servo case screws and the stock holder's own screws excepted);
  - PETG, a P1P bed of at most 250 mm, `MIN_WALL`, the print rules (overhang, teardrops, nut
    walls);
  - every dimension named in `params.py`, which stays stdlib-only and hashed;
  - `mass_properties.json` regenerated on every `params.py` change (R-F).
- **Fits:** bearing seats `FIT_PRESS` (0.2 mm diametral), as the 623 seats. Sliding fits
  `FIT_SLIP`.
- **Clearances:** the arm keep-out box (`ARM_KEEPOUT`) is the base's limit in plan. The deck sits
  1 mm behind it.
- **Vendor files:** nothing new is downloaded without the user's yes. The 6808's numbers come
  from the parts sheet's listing (40 × 52 × 7). A 6808 STEP is not needed: it's modelled from
  those three numbers.
- **Tests:** a fresh clone without the vendor STEPs still builds the parts and passes, or skips
  with the fetch message, as today.

## Unverified (flag in the README and the decisions addendum)

- **The STS3250's housing, horn and rear shaft:** placeholders equal to the STS3215's. Caliper
  them before printing the bracket; the stock holder and upper arm must fit.
- **The 6808-2RS's real size and load rating:** the AXK listing only.
- **The flexible disc's PETG stiffness:** calculated, not measured. Twist the printed hub by hand
  against the held servo before fitting the arm.
- **The cable coil over the pan range:** check by hand with the lead fitted before powering it,
  as with today's plug note.

## Left to the builder

- **The parts' exact shapes:** walls, ribs, windows and print poses, within T2–T5's rules and the
  checks.
- **The split:** whether the base is one part or two, and the assembly order, provided the servo
  comes out without disturbing the bearings.
- **The coupling:** its exact form (disc thickness, bolt layout), meeting T4's two numbers.
- **The bearing gap:** within 10–20 mm, set by the cable coil.
- **The calculation methods:** for the coil's swept volume, the seat stress and the coupling's
  stiffness.
- **The tests and check rows:** names and how they split, following the existing patterns
  (`cad/checks.py`, `tests/cad/test_arm_base.py`).
