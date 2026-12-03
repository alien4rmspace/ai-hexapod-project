# Arm: a firm grip on the pan servo, and an STS3250 on the shoulder lift — Design

Status: short design, 2026-12-02, approved by the user ("Approve"). It amends D2, D3, D5, D6 and D8 of
`2026-12-02-so101-arm-design.md`. Calls marked **(my call)** are the controller's.

## Intent

The user asked whether the arm's base should carry the arm on bearings. They decided to keep
the original two-part base (`arm_base`, `arm_base_collar`; the turntable draft in
`2026-12-02-arm-turntable-design.md` is not pursued) and to fix the two real weak points instead:

1. **The base's grip on the pan servo.**
   - Today the servo is held by its two far-end M2 self-tappers on a seat 5 mm long. The walls
     of the tower and the collar stand `SERVO_CLEAR` (0.5 mm) off the housing.
   - Against the worst pick's 1.1 N·m of tipping, those two screws would need about 450 N of pull
     (2.4 mm lever from the tower's seat edge at servo x 30.4 to the screws at 32.8). So the servo leans until a wall stops it: about 1°,
     or about 5 mm at the gripper, with a clunk whenever the load reverses.
   - The user chose **crush ribs**.
2. **The shoulder lift's torque margin.** It needs 0.918 of its 0.97 N·m sustained at the pick
   zone's far corners. The user's parts sheet puts an STS3250 on the arm's "shoulder"; asked, the
   user said the **shoulder lift**.

## Goals

- The pan servo is held with no play: no rocking and no clunk. The arm's tipping goes into the
  printed walls, not into the two self-tappers.
- The shoulder lift is an STS3250 in the CAD, the masses, every torque check, both MuJoCo models,
  the BOM and the READMEs. The other five arm joints stay STS3215.
- Every existing check and test passes. Measured constants that depend on the change
  (`ARM_STOW_DEG`) are re-measured.

## Non-goals

- The turntable, new hardware, and changes to the base's or collar's outline. The collar stays
  inside the stock holder's envelope (`ARM_COLLAR_ENVELOPE`).
- The arm camera (a follow-up).
- Changing the pick's 20° outward lean **(my call)**. With the STS3250, straight down would pass
  on torque. But it would re-open the pick poses, the pick script and its sim tests for no spec
  gain. The comment on `IK_LEAN_DEG` gets its reason updated.

## Approaches (the grip)

1. **Crush ribs (chosen by the user).** Thin vertical ribs inside the walls, standing into the
   0.5 mm gap past the housing by a small interference. The servo, and the collar sliding down
   over it, flatten them on assembly. Same parts, same outlines, no hardware. Nothing to adjust:
   too tight means filing, too loose means a reprint.
2. **Clamp screws:** M3 through the walls, with captured nuts. Adjustable, but the collar's walls
   pass about 2 mm from the shoulder bracket's sweep, so the nuts fit only at the rear, and the
   output end keeps its play.
3. **Shims at assembly** (today's note). Free, but hand-fitted, and the self-tappers stay
   overloaded.

## The design

### G1. Crush ribs **(my call on the layout and numbers)**

- **Where.** Ribs on both parts, in opposed pairs so they centre the servo, on flat faces of the
  housing (measured from the STS3215 STEP):
  - **the collar's pocket:** both sides and the near (output) end. These hold the output end in
    x and y.
  - **the tower's walls:** both side walls and the rear wall, beside the pan lead's slot. These
    hold the far end in x and y.

  With both ends held sideways, at two heights and two places along the servo, it can't rock
  about any horizontal axis or twist about the pan axis. Its own screws still pull it down onto
  the seat.
- **Shape.** Each rib runs the wall's full height along the insertion direction (vertical in both
  parts' print poses, so they print without overhang). It has a lead-in chamfer at the open end
  so the servo starts square.
  - Section: about 2 extrusion lines wide at its root (`PRINT_LINE_W` × 2, rounded).
  - Interference: `FIT_CRUSH` = 0.2 mm per side, a new `params.py` constant. It is a per-side
    figure because each rib crushes on its own.
  - The ribs are a named `MIN_WALL` exception, like R15/R16.
- **The collar on the tower.** The collar's two M3 through-bolts clamp it to the tower, and that
  clamp's friction must hold the ribs' load. If it can't, a locating step between the collar and
  the tower takes the slop out of the bolts' clearance holes (the builder's call; the check
  below decides).
- **Checks:**
  - **`servo_fit_overlaps` (hard):** the only overlaps between the base parts and the servo's STEP
    are the ribs' designed interference. Each rib's overlap is within 10 % of its designed volume;
    everything else stays under `CLEAR_VOL`, as now.
  - **A new reported row:** the load on the ribs at the worst pick's tipping (×2 shock), as
    bearing stress on the crushed rib faces against `PETG_STRENGTH_MPA`. Also the collar's
    sideways load against its bolts' clamp friction (reported; hard if a printed part could fail).
  - The existing print, wall and envelope rows still pass.
- **Assembly** (cad/README.md, replacing "rock the pan servo … shim it if it moves"):
  - press the servo down into the tower firmly and square: the ribs should drag, and it should go
    in by hand;
  - fit its far-end screws from below, as now;
  - press the collar down over the output end, then bolt it.
  - If a rib is too tight, scrape it with a blade rather than force the servo. If the servo still
    rocks, the ribs are too loose: reprint with `FIT_CRUSH` + 0.1.

### S1. The STS3250 on the shoulder lift (the user's decision)

- **Servo specs per arm joint.** `RobotConfig.arm_servo` (one spec for all six) becomes a spec per
  arm joint, with `shoulder_lift` on `STS3250` and the rest on `STS3215`. Everything that reads it
  takes the joint's own spec:
  - `model_builder` (damping, actuator gain and force range);
  - `telemetry.servo_for`;
  - the CAD export's effort and velocity;
  - `cad.arm`'s sustained torque (the stow cap, the pick's holding check, the heaviest item);
  - the check rows' texts.

  The form is the builder's call.
- **Mass.** The STS3250 is 74.5 g against the STS3215's 55 g. The `shoulder` link's official
  inertial gets the +19.5 g added at the shoulder-lift servo's centre (its mesh pose in the
  official model, parallel axis), computed by one shared function, so the sim and the CAD mass
  report agree. Every other link stays official.
- **Geometry.** `STS3250_GEOM` is the project's unverified placeholder, equal to the STS3215's
  numbers. So the stock motor holder, the shoulder link's solids (still the STS3215 STEP as the
  stand-in shape) and the sweep are unchanged. No new vendor file.
- **The stow, re-measured.** The stow cap is now each joint's 25 % of its own sustained torque
  (0.61 N·m on the shoulder lift, 0.24 elsewhere). More poses may pass, so `stow_search` runs
  again and `ARM_STOW_DEG` takes its result under D5's unchanged rules **(my call: accept
  whatever it picks)**. Then everything downstream of the stow is regenerated and re-checked:
  - `mass_properties.json`;
  - the sim's stand keyframe;
  - the walking tests;
  - the lidar shadow.

  The decisions addendum records the old and new pose.
- **The BOM (my call, from the user's parts sheet).** The sheet buys every servo, the arm's
  included (12 V STS3215-C018 singles and bundles, and the STS3250s), and prints the arm. So the
  BOM counts all of them:
  - **STS3215 × 17:** 12 legs, plus the arm's pan, elbow, wrist flex, wrist roll and gripper;
  - **STS3250 × 7:** 6 femurs plus the arm's shoulder lift;
  - the "the SO-101 kit supplies all six arm servos" wording goes.

  The so101 row stays the arm's printed links and official masses. The README's "12 V kit vs
  7.4 V kit" warning becomes: the arm's servos are the 12 V versions, bought as C018.

## Unverified (flagged in cad/README.md and the decisions addendum)

- **The STS3250's housing, horn and rear shaft** are taken equal to the STS3215's. Caliper them
  before printing the arm's motor holder and upper arm: the stock upper arm bolts to that servo's
  horn and rides its rear shaft.
- **`FIT_CRUSH` = 0.2** depends on the printer. Print the collar first and try it on the servo.

## Left to the builder

- The ribs' count, spacing and section within G1. Which housing faces they land on, measured from
  the STEP and stored as measured constants with a STEP re-measure test.
- Whether the collar needs a locating step (G1's report decides).
- The per-joint servo spec's form, and the shared inertial function's home (`cad/so101.py` or
  `hexapod/arm.py`).
- Test names and splits, following `tests/cad/test_arm_base.py`, `tests/test_arm_specs.py` and the
  existing check rows.
