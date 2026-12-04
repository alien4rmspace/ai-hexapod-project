# Arm: twin-jaw gripper — Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Replace the Fin-Ray gripper's fixed jaw with a second moving jaw. A 1:1 pair of gear sectors couples it to the
first, and both carry today's blades. The palm, both jaws and the gears are measured, then the CAD, the sim and the
URDF move both jaws from the one gripper joint.

**Architecture:**
- `cad/twin_jaw.py` (numpy, scipy and build123d allowed) owns the mechanism and every measurement:
  - gear sizing and the involute sectors, the pin, the hold and teeth checks (spec G6);
  - the jaws' frames, the range, the gaps and the pick opening;
  - the collision fit, the tool point, the masses, the inertials and the tip clearance.
  - `python -m cad.twin_jaw` writes `gripper_palm.stl`, `gripper_jaw_a.stl` and `gripper_jaw_b.stl` (metres) into
    `so101.ASSETS_DIR`, which is gitignored.
- Three printed parts in `cad/parts/`, each `build() -> BuiltPart`, cached, PETG, print class `"link"`
  **[decision D1]**:
  - `gripper_palm`, from the fetched `Wrist_Roll_Follower_SO101.step`;
  - `gripper_jaw_a`, its hub from `Moving_Jaw_SO101.step`;
  - `gripper_jaw_b`.
  - They are built from the official STEPs and params, with no 3MF needed. They are **not** in
    `cad.parts.PART_COUNTS`, because `build_all` must work on a fresh clone. `twin_jaw.parts()` builds them.
- Order inside this plan:
  - G1–G8 measure everything about the gripper before `so101.links()` changes. `twin_jaw.jaw_frames(deg)` poses the
    jaws from the official moving-jaw link and `TWIN_PITCH_R`. The new constants are `TWIN_*`, unused until G10.
  - G9 teaches every consumer of `links()` about mimic joints, tested against a stand-in `jaw_b` link.
  - G10 switches `links()` over.
  - G11 re-measures what needs the switched arm and runs the scripted pick (the acceptance test).
- `so101.links()` after G10:
  - `gripper` carries the palm.
  - `moving_jaw_so101_v1` carries jaw A and two blades.
  - `jaw_b` is a new link, a child of `gripper`. It carries jaw B and two blades. Its joint `jaw_b` has
    `mimic=("gripper", -1.0)`: a MuJoCo joint equality in the sim, a URDF `<mimic>` in the export.

**Tech Stack:** Python 3.13, build123d 0.13, MuJoCo 4.0.1, numpy, scipy, pytest.

**Spec:** `docs/superpowers/specs/2026-12-03-arm-twin-jaw-gripper-design.md` (G1–G10). It builds on
`docs/superpowers/specs/2026-12-02-arm-finray-gripper-design.md` (F3–F8: the range, tool point, masses, collision and
pick rules this plan re-applies). Read both.

**Order of work on `arm-finray`:**
1. This plan (G1–G13), after Fin-Ray Task 7.
2. The camera plan (`docs/superpowers/plans/2026-12-03-arm-wrist-camera.md`, C0–C10). It adds the camera's two M3
   bosses to `cad/parts/gripper_palm.py`, which this plan builds without them.
3. The stow-fold plan (`docs/superpowers/plans/2026-12-04-arm-stow-fold.md`, S0–S8, added 2026-12-04). It sets
   the stow and retires the lidar shadows. Below, Task 8's stow search and "both lidar shadows" are now that plan's.
4. Fin-Ray Tasks 8, 9 and 10 (`docs/superpowers/plans/2026-12-03-arm-finray-gripper.md`).

**What Fin-Ray Tasks 8–10 must also do for this gripper.** These are additions; don't rewrite those tasks.
- **Task 8:**
  - Run the stow search with this gripper. `ARM_STOW_DEG[-1]` is already the twin range's closed end (G10); the
    search sets the other five angles.
  - Re-measure with this gripper, its masses (`TWIN_INERTIALS`) and its boxes (`ARM_COLLISION` ← `TWIN_COLLISION`):
    pick clearance, held torque, heaviest item, CoM margin and both lidar shadows.
  - The hard stops are unchanged. The heaviest item's two rows read the same, because the held item's centre is now
    the tool point.
- **Task 9:**
  - BOM: printed rows `gripper_palm`, `gripper_jaw_a` and `gripper_jaw_b` (PETG, the link print class,
    `TWIN_PART_MASSES_G`, one each).
  - BOM: bought rows for the pin stack: one M3 bolt of `twin_jaw.pin_bolt_length()` mm, one M3 nyloc nut and two
    M3 washers.
  - BOM: the 4 blades and 8 × M3×20 stay. The Fin-Ray fixed and moving jaws leave.
  - The gripper's total, `twin_jaw.gripper_mass_g()`, against `TWIN_MASS_TARGET_G` (114.6 g).
  - README's arm section: how the gripper works (jaw A on the servo, jaw B on the pin, the gears, the mimic joint) and
    what to print.
  - The decisions doc: every "(my call)" in the twin-jaw spec, D1, D2, and rulings R1–R15 below, with G13's numbers.
- **Task 10:**
  - On the rebase, keep both sides' `TWIN_*`, `M3_NYLOC_*`, `M3_WASHER_*` and `M3_SCREW_G_PER_MM` constants.
  - Then run `python -m cad.twin_jaw` and `python -m pytest tests/cad/test_twin_jaw.py tests/cad/test_gripper_parts.py`.

**Decisions and rulings.** The controller's decisions are marked **[decision]**. This plan's own calls are rulings,
marked **[R…]**, and Fin-Ray Task 9 records them:
- **D1.** The spec's "standard print class" means the link print class, `PRINT_SETTINGS["link"]` (5 walls, 40 %). It
  is used for the palm, jaw A and jaw B.
- **D2.** The teeth check (spec G6) is hard at the gripper servo's **full** stall, not jaw B's half share. An
  off-centre item meets one finger first, and until the other arrives the whole stall crosses the mesh (about 62 MPa
  at module 1, against 47). `gear_choice()` therefore sizes the gears at `teeth_torque_nm()`; the share's stress is
  reported beside it.
- **R1.** The gear sectors sit on the gripper's −y side, in a band between the servo's −y face and the housing's −28
  outline. The mesh point lies inside the servo's x–z footprint, so the gears can only run beside it. This leaves +y
  to the camera.
- **R2.** `R` = 20.2 isn't a whole-tooth pitch radius at any allowed module. So N = round(2R/m), and both gears get an
  equal profile shift that makes the centre distance exactly 2R.
- **R3.** The teeth are thinned by 0.15 mm (the spec allows 0.1–0.2).
- **R4.** The sectors cover `TWIN_TRAVEL_DEG` (−30°..100°: the range search's bounds) plus two teeth at each end, not
  the measured range. That breaks the loop between the range and the sectors.
- **R5.** Jaw B's teeth are the mirror of jaw A's turned by half a pitch: mirrored gears would put tooth on tooth.
  Away from their hubs and their teeth, the jaws are mirror images.
- **R6.** `jaw_b`'s axis is built like jaw A's (link z), so the multiplier is −1.
- **R7.** The hold check's lever is the farthest blade point from the hinge (conservative). μ is MuJoCo's friction for
  an item–finger contact in the compiled sim model.
- **R8.** In the sim, the gripper servo's armature is split half on the `gripper` joint and half on `jaw_b`. The
  equality's solref is (2·timestep, 1): with jaw B's own inertia alone the default solref lets a 1.47 N·m squeeze bend
  the coupling by about 0.4 rad. `jaw_b` gets no damping and no actuator.
- **R9.** The pin is an M3 bolt, its head on the palm's −y face. Its nyloc nut sits in a side-loaded slot in the inner
  boss. The bosses stand `TWIN_AXIAL_PLAY` (0.2 mm) wider than the hub and two washers, so the nut never clamps the
  hub.
- **R10.** The jaws build without the 3MF: the blade mount is the measured `FINRAY_BLADE_MOUNT`. Jaw A holds its
  blades at the Fin-Ray moving jaw's poses (spec G4: "as today"), so the fingers sit at today's height.
- **R11.** The gripper parts' bed-fit and nut-wall rows are in the STEP rows: without the STEPs they fail naming the
  fetch.
- **R12.** `grasp_ik` drops `clear`, and `PickScript` drops its jaw clearance. Both jaws come down symmetric about the
  item's centre.
- **R13.** The tool point's fingertips are taken at gripper 0, the pick poses' own angle (F4's rule).
- **R14.** A clash is touching (distance 0) at whole degrees, as today. The new parts in the band are held to
  `SERVO_CLEAR` from the servo over the whole travel.
- **R15.** The sim's mirror check uses a cuboid of ±(15, 5, 34) mm in each blade's frame, which encloses the blade.

## Global Constraints

- **Git:**
  - Branch `arm-finray`, in its worktree `.superpowers/worktrees/arm-finray`. Nothing is pushed or merged.
  - Stage by explicit path, never `git add -A` or `git add .`. Never commit `reminder notes.txt`.
  - Every commit message ends with `Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>`.
- **Never committed:**
  - the Fin-Ray 3MF, or anything cut from it (the `finray_*.stl` files);
  - the fetched SO-101 STEPs and meshes (`cad/vendor/so101/step/`, `cad/vendor/so101/assets/`);
  - the camera STEP, or anything made from it;
  - the generated `gripper_*.stl` files, which live in `cad/vendor/so101/assets/` (gitignored).
- **No vendor downloads** without the user's yes. Everything needed is already in the worktree.
- **`cad/params.py`:**
  - stdlib only;
  - every number named, with a comment; measured ones are marked "measured", with the function that measures them and
    the test that re-measures them;
  - after every edit, regenerate `cad/out/mass_properties.json` and commit it in the same task:
    `PYTHONPATH=. python -c "from cad.build import write_mass_report; write_mass_report()"`.
- **Params naming.** A constant whose meaning changes gets a `TWIN_*` name. A `FINRAY_*` name stays where its meaning
  is unchanged:
  - `FINRAY_GRIPPER_RANGE_DEG` → `TWIN_GRIPPER_RANGE_DEG`;
  - `FINRAY_TOOL_POS` → `TWIN_TOOL_POS`;
  - `FINRAY_INERTIALS` → `TWIN_INERTIALS` (three links);
  - the gripper's two `ARM_COLLISION` entries → `TWIN_COLLISION` (three links), merged into `ARM_COLLISION` at G10.
  - **Kept:** `FINRAY_GRIP_DEPTH` (still the tool point's distance back from the fingertips; re-measured in G11),
    `FINRAY_PLATE_POSES` and `FINRAY_PART_MASSES_G` (the 3MF's own parts; the blade's mass and the 114.6 g target read
    them), and `FINRAY_BOLTS` (still 8 blade screws).
- **Stdlib-only modules:** `cad/so101.py` and `cad/finray.py`.
- **Units and frames:**
  - `params.py` is in mm, deg and g. `so101`, MuJoCo and the STLs are in m, rad and kg. build123d is in mm.
  - Quaternions are (w, x, y, z).
  - "The gripper frame" is the `gripper` link's frame, in mm.
  - Each jaw part is built in its mesh frame: the stock moving jaw's mesh and STEP frame. Its hinge is that frame's z
    axis through (0, 0).
  - The palm is built in the stock follower's mesh frame. `twin_jaw.palm_location()` maps it into the gripper frame.
- **Hard stops:**
  - Never relax the pick zone, `ARM_ITEM_MASS_G` (150 g), D5 or the torque caps.
  - If G6's hold check fails, stop and report the numbers. The fixes (spec approach 3, a stronger servo) are the
    user's decision.
  - If no module and face width passes the teeth check inside the housing, stop and report.
- **Failures that Fin-Ray Task 8 owns.** These stay failing. Any other failure is this plan's to fix.
  - `tests/cad/test_arm.py`: `test_stow_is_the_search_result`, `test_stow_holding_torque`,
    `test_stow_screen_keeps_the_stow`, `test_grip_stresses_within_the_in_layer_yield`, `test_arm_rows`
  - `tests/cad/test_assembly.py::test_run_all`
  - `tests/test_arm_kinematics.py::test_150g_within_sustained_over_the_zone`

## Review Focus

1. **An item off-centre, met by one jaw alone.** All of the servo's stall then crosses the teeth, twice the share
   when both jaws bear: about 62 MPa at module 1, against 47. D2 makes this the hard case.
   - `gear_choice()` sizes at full stall; the teeth row is hard at full stall and reports the share beside it.
   - Tests: G1 `test_teeth_within_the_in_layer_yield`; G12 `test_teeth_row_reports_the_share`.
2. **A fresh clone: no STEPs, no 3MF, or `python -m cad.twin_jaw` never run.**
   - The sim and the URDF build with the gripper as boxes.
   - Skip reasons and missing-file texts name `so101.TWIN_FETCH` or the fetch.
   - The gripper part rows fail naming it, and `python -m cad.twin_jaw` exits 1 naming it.
   - Tests: G5 `test_main_without_steps_names_the_fetch` and `test_gripper_part_rows_without_steps`; G10
     `test_model_builds_without_gripper_meshes` and `test_assets_present_needs_the_gripper_meshes`.
3. **Stale gripper STLs.** A part changes (the camera's bosses, a re-measure) and nobody re-runs
   `python -m cad.twin_jaw`. The sim and the URDF would then show the old shapes. Test: G5
   `test_gripper_stls_are_current`.
4. **The sim's coupling going soft under load.** Jaw B lags jaw A while they squeeze. Tests: G9
   `test_jaw_b_follows_the_gripper_in_the_sim`; G11 `test_jaws_mirror_through_the_pick`.
5. **Joint angles set for `ARM_JOINTS` alone** (the keyframe, test helpers, `urdf.self_contacts`). The mimic joint
   stays stale and the equality snaps it. Tests:
   - G9: `test_mimic_joint_in_the_sim`, which checks the keyframe.
   - G9: `test_self_contacts_set_the_mimic_joint`.
   - G10: `_hold_item_at_grasp` sets the mimic joint, and `test_holding_150g_every_zone_point` uses it.

---

### Task G1: Gear size, the pin and the hard checks (spec G1, G2, G6)

**Files:**
- Create: `cad/twin_jaw.py`; Test: `tests/cad/test_twin_jaw.py`
- Modify: `cad/params.py`, `cad/out/mass_properties.json`

**Interfaces:**
- Consumes:
  - `so101.official_links()`, `so101.official_steps_present()`, `so101.finray_present()`;
  - `cad.arm.step_solid(mesh)`, `cad.arm.frame(pos, quat)`, `cad.arm.mesh_solid("finray_blade")`;
  - `hexapod.config.arm_servo("gripper")`;
  - `hexapod.model_builder.load_model(RobotConfig(arm_item=(0.3, 0.0)))`.
- Produces, in `cad/params.py` (spec values unless marked):
  - Gear sizing:
    - `TWIN_PITCH_R = 20.2`, measured (`pitch_radius()`);
    - `TWIN_R_STEP = 0.5`;
    - `TWIN_PITCH_R_MAX = 25.0` (my call: the search's bound);
    - `TWIN_PRESSURE_DEG = 20.0`;
    - `TWIN_MODULES = (1.0, 1.25, 1.5, 2.0)`;
    - `TWIN_FACE_MIN = 6.0`, `TWIN_FACE_STEP = 1.0`;
    - `TWIN_MODULE`, `TWIN_TEETH`, `TWIN_FACE`, measured (`gear_choice()`).
  - Gear band and housing:
    - `TWIN_GEAR_Y = -18.0`, measured (`gear_inner_y()`; R1);
    - `TWIN_HOUSING_MIN_Y = -28.0`, measured (`housing_min_y()`).
  - Pin:
    - `TWIN_PIN_BORE = 3.2`;
    - `TWIN_PIN_BOSS_R = TWIN_PIN_BORE / 2 + MIN_WALL`;
    - `TWIN_BOSS_T = MIN_WALL` (the outer boss along the pin, my call);
    - `TWIN_AXIAL_PLAY = 0.2` (R9).
  - Sectors (used from G2):
    - `TWIN_GEAR_THIN = 0.15` (R3);
    - `TWIN_SECTOR_EXTRA_TEETH = 2`;
    - `TWIN_TRAVEL_DEG = (-30.0, 100.0)` (R4).
  - Hold:
    - `TWIN_HOLD_MARGIN = 2.0`;
    - `TWIN_HOLD_LEVER`, measured (`hold_lever_mm()`).
  - Fastener figures:
    - `M3_NYLOC_H = 4.0` (ISO 10511);
    - `M3_WASHER_T = 0.5`, `M3_WASHER_OD = 7.0` (ISO 7089);
    - estimates: `M3_NYLOC_MASS_G = 0.5`, `M3_WASHER_MASS_G = 0.12`, and
      `M3_SCREW_G_PER_MM = M3X20_MASS_G / 20`.
- Produces, in `cad/twin_jaw.py`:
  - `LEWIS_Y: dict[int, float]`: the Lewis form factor, 20° full depth (Shigley Table 14-2): 12 0.245, 13 0.261,
    14 0.277, 15 0.290, 16 0.296, 17 0.303, 18 0.309, 19 0.314, 20 0.322, 21 0.328, 22 0.331, 24 0.337, 26 0.346,
    28 0.353, 30 0.359, 34 0.371, 38 0.384, 43 0.397, 50 0.409, 60 0.422, 75 0.435, 100 0.447, 150 0.460, 300 0.472,
    400 0.480.
  - `BORE = (-0.3, -23.4, 5.0)`: the housing's Ø10 bore along x, as (y, z, r) in the gripper frame (the spec's
    measurement; `test_bore_is_the_steps` checks it).
  - `involute(phi: float) -> float`: tan φ − φ.
  - `profile_shift(module: float, teeth: int, radius: float) -> float`: the equal shift x that makes the centre
    distance 2·radius:
    - cos α′ = m·N·cos α / (2·radius);
    - x = N·(inv α′ − inv α) / (2·tan α).
  - `lewis_y(teeth: int) -> float`: linear between the table's rows. ValueError under 12 teeth.
  - `tooth_stress_mpa(module: float, teeth: int, face: float, torque_nm: float, radius: float | None = None) -> float`:
    F_t = torque / (radius / 1000) and σ = F_t / (face · module · Y). The radius defaults to `TWIN_PITCH_R`.
  - `jaw_b_torque_nm() -> float`: the gripper servo's stall / 2, jaw B's share when both jaws bear (reported).
  - `teeth_torque_nm() -> float`: the gripper servo's full stall, the torque the mesh carries when one jaw meets the
    item alone (D2). The teeth are sized and checked at it.
  - `max_face_mm() -> float`: `TWIN_GEAR_Y − TWIN_HOUSING_MIN_Y − TWIN_BOSS_T − M3_WASHER_T − TWIN_AXIAL_PLAY`.
  - `gear_choice() -> tuple[float, int, float]`: (module, teeth, face).
    - The smallest module in `TWIN_MODULES` comes first, then the smallest face from `TWIN_FACE_MIN` in
      `TWIN_FACE_STEP` steps up to `max_face_mm()`, with teeth = round(2R/m).
    - The first whose `tooth_stress_mpa` at `teeth_torque_nm()` is ≤ `PETG_YIELD_MPA` wins (D2).
    - ValueError if none passes, naming each module's stress at the largest face that fits.
  - `gear_inner_y() -> float`: the servo's least y over a ring about each hinge axis, minus `SERVO_CLEAR`, rounded
    down to 0.1.
    - The ring spans radii R − 1.25·max(`TWIN_MODULES`) to R + max(`TWIN_MODULES`), all the way round: any module's
      teeth.
    - The hinges are (20.2, ·, −23.4) and (20.2 − 2R, ·, −23.4).
  - `housing_min_y() -> float`: the stock follower's least y, gripper frame.
  - `pin_inner_y() -> float`: the inner boss's far end, `TWIN_GEAR_Y + M3_WASHER_T + 2·M3_NUT_WALL + M3_NYLOC_H +
    FIT_SLIP` (the play sits on the outer side, R9).
  - `pin_clearance_mm(radius: float) -> tuple[float, float]`: (to the servo, to the bore). It measures a cylinder of
    `TWIN_PIN_BOSS_R` about the pin axis (x = 20.2 − 2·radius, z = −23.4, along y), spanning y from
    `TWIN_HOUSING_MIN_Y` to `pin_inner_y()`.
  - `pitch_radius() -> float`: from 20.2 up in `TWIN_R_STEP` steps, the first radius whose `pin_clearance_mm` is
    ≥ `SERVO_CLEAR` to the servo and ≥ `MIN_WALL` to the bore. ValueError past `TWIN_PITCH_R_MAX`.
  - `item_friction() -> float`: in the compiled sim model with an item, the minimum over the gripper links' collision
    geoms of max(item's `geom_friction[0]`, the geom's). That is MuJoCo's rule at equal priority.
  - `gripper_torque_cap() -> float`: that model's `arm_gripper` actuator `forcerange[1]`.
  - `hold_lever_mm() -> float`: the farthest vertex of the blade STL, placed at
    `FINRAY_PLATE_POSES["finray_moving_jaw"]` (jaw A's poses, R10), from the jaw's hinge axis (the mesh z axis):
    max √(x² + y²).
  - `hold_margin() -> float`: μ·τ / (L·m·g). Here μ = `item_friction()`, τ = `gripper_torque_cap()`,
    L = `TWIN_HOLD_LEVER`/1000, m = `ARM_ITEM_MASS_G`/1000 and g = `hexapod.arm.GRAVITY` (R7). Each finger squeezes
    with τ/2/L, and friction acts on both sides.

- [ ] **Step 1: Baseline.**
  - `git status` is clean (both plans were committed before G1).
  - `python -m pytest -q` fails exactly the Task-8 list.
  - These are present: `cad/vendor/so101/step/*.step`, `cad/vendor/STS3215_03a.step`,
    `cad/vendor/finray/SO101_Fin-Ray_Gripper.3mf`, and `finray_blade.stl` in `cad/vendor/so101/assets/`.
  - Otherwise stop and report.
- [ ] **Step 2: Write the failing tests** in `tests/cad/test_twin_jaw.py`.
  - Markers:
    - `needs_steps = skipif(not so101.official_steps_present(), reason=arm.official_steps_missing())`;
    - `needs_blade = skipif(not so101.finray_present(), reason=f"no Fin-Ray STLs: {finray.FETCH}")`.
  - `test_profile_shift_meets_the_centre_distance`: for (m, N) in ((1.0, 40), (2.0, 20), (1.5, 27)), with
    x = `profile_shift(m, N, 20.2)` and α′ = acos(m·N·cos 20° / 40.4):
    - `involute(α′) − involute(20°) == approx(2·tan 20°·x / N, abs=1e-12)`;
    - x > 0 for (1.0, 40), and x < 0 for (1.5, 27).
  - `test_lewis_y_is_the_table`:
    - `lewis_y(40) == approx(0.384 + 2 / 5 * 0.013)`;
    - `lewis_y(20) == 0.322` and `lewis_y(12) == 0.245`;
    - `lewis_y(11)` raises ValueError.
  - `test_tooth_stress_is_lewis`: `tooth_stress_mpa(1.0, 40, 6.0, 1.47, 20.2) == approx(1.47 / 0.0202 / (6.0 * 1.0 *
    lewis_y(40)))`.
  - `test_gear_choice_is_params`:
    - `gear_choice() == (P.TWIN_MODULE, P.TWIN_TEETH, P.TWIN_FACE)`; the message names the three;
    - `P.TWIN_TEETH == round(2 * P.TWIN_PITCH_R / P.TWIN_MODULE)`.
  - `test_teeth_within_the_in_layer_yield` (hard, G6, D2):
    - `teeth_torque_nm() == arm_servo("gripper").stall_torque`;
    - `jaw_b_torque_nm() == teeth_torque_nm() / 2`;
    - `tooth_stress_mpa(P.TWIN_MODULE, P.TWIN_TEETH, P.TWIN_FACE, teeth_torque_nm()) <= P.PETG_YIELD_MPA`.
  - `test_face_fits_inside_the_housing`: `P.TWIN_FACE_MIN <= P.TWIN_FACE <= max_face_mm()`.
  - `@needs_steps test_gear_band_clears_the_servo`: `gear_inner_y() == approx(P.TWIN_GEAR_Y, abs=0.01)`; the message
    names `TWIN_GEAR_Y`.
  - `@needs_steps test_housing_width_is_measured`: `housing_min_y() == approx(P.TWIN_HOUSING_MIN_Y, abs=0.01)`.
  - `@needs_steps test_bore_is_the_steps`: at x −25, on the bore's axis, points at radius `BORE[2] − 0.1` are outside
    the placed follower solid, and points at `BORE[2] + 0.5` are inside (8 bearings each).
  - `@needs_steps test_pitch_radius_is_the_search_result`:
    - `pitch_radius() == P.TWIN_PITCH_R`;
    - `pin_clearance_mm(P.TWIN_PITCH_R)` is ≥ (`SERVO_CLEAR`, `MIN_WALL`);
    - when `P.TWIN_PITCH_R > 20.2`, `pin_clearance_mm(P.TWIN_PITCH_R - 0.5)` fails one of them.
  - `test_item_friction_is_the_sims`: `item_friction() == 1.0` (neither geom sets friction: MuJoCo's default).
  - `test_gripper_torque_cap_is_the_actuators`: `gripper_torque_cap() == approx(arm_servo("gripper").stall_torque)`.
  - `@needs_blade test_hold_lever_is_measured`: `hold_lever_mm() == approx(P.TWIN_HOLD_LEVER, abs=0.1)`.
  - `test_hold_margin_at_least_two` (hard, G6):
    - `hold_margin() >= P.TWIN_HOLD_MARGIN`;
    - `hold_margin() == approx(item_friction() * gripper_torque_cap() / (P.TWIN_HOLD_LEVER / 1000 *
      P.ARM_ITEM_MASS_G / 1000 * GRAVITY))`.
- [ ] **Step 3: Run them.** `python -m pytest tests/cad/test_twin_jaw.py -v` fails with
  `ModuleNotFoundError: cad.twin_jaw`.
- [ ] **Step 4: Implement** `cad/twin_jaw.py` with the signatures above.
  - The module docstring states the frames and units.
  - Build123d distances use `Shape.distance_to`.
  - Run each measurement and write its constant:
    - `pitch_radius()` (expect 20.2: the boss reaches x −15.6, the servo ends at −15.0);
    - `gear_inner_y()` (expect −18.0: the servo's −y face is at −17.5 there);
    - `housing_min_y()` (−28.0);
    - `gear_choice()` (expect (1.0, 40, 6.0): about 31.2 MPa; `max_face_mm()` is 6.3);
    - `hold_lever_mm()` (expect about 90, so a margin of about 22).
  - Regenerate `mass_properties.json`.
  - **Stops:**
    - `pitch_radius()` raises: report the clearances at each radius tried.
    - `gear_choice()` raises: report its message.
    - `test_hold_margin_at_least_two` fails: report μ, τ, L and the margin.
    - For each, stop and report to the controller.
- [ ] **Step 5: Run the tests.** `python -m pytest tests/cad/test_twin_jaw.py tests/test_cad_params.py
  tests/cad/test_mass_report.py -q` passes.
- [ ] **Step 6: Commit:**

```bash
git add cad/twin_jaw.py tests/cad/test_twin_jaw.py cad/params.py cad/out/mass_properties.json
git commit -m "feat(arm): twin-jaw gear sizing, the pin and the hold and teeth checks (G1, G2, G6)"
```

---

### Task G2: The jaws' frames and the gear sectors (spec G1, G2)

**Files:**
- Modify: `cad/twin_jaw.py`, `cad/so101.py`; Test: `tests/cad/test_twin_jaw.py`, `tests/cad/test_so101.py`

**Interfaces:**
- Consumes: G1's gear constants and functions.
- Produces, in `cad/so101.py` (stdlib):
  - `JAW_B = "jaw_b"`;
  - `jaw_b_pose() -> tuple[tuple[float, float, float], tuple[float, float, float, float]]`: the `jaw_b` link's frame
    in the gripper's (m). It is the official moving-jaw link's pos with x − 2·`TWIN_PITCH_R`/1000, and its quat.
- Produces, in `cad/twin_jaw.py`:
  - `JAWS = ("gripper_jaw_a", "gripper_jaw_b")`;
  - `JAW_LINK = {"gripper_jaw_a": "moving_jaw_so101_v1", "gripper_jaw_b": "jaw_b"}`;
  - `JAW_SIGN = {"gripper_jaw_a": 1, "gripper_jaw_b": -1}`.
  - `mirror_x() -> float`: mm, the moving jaw link's x − `TWIN_PITCH_R`.
  - `jaw_frames(deg: float) -> dict[str, np.ndarray]`: link name → 4×4, mm, gripper frame. The moving jaw's link frame
    is turned `deg` about its axis; `jaw_b`'s (`so101.jaw_b_pose()`) is turned −`deg`.
  - `mesh_frames(deg: float) -> dict[str, np.ndarray]`: jaw name → its mesh frame. That is `jaw_frames` composed with
    the stock moving jaw's mesh pose in its link: (0, 0, 18.9) mm, identity.
  - `band_y() -> tuple[float, float]`: (`TWIN_GEAR_Y − TWIN_FACE`, `TWIN_GEAR_Y`), gripper frame.
    `band_mesh_z() -> tuple[float, float]` gives the same band in the jaws' mesh z.
  - `gear_radii() -> dict[str, float]`: keys "r", "rb", "rf", "ra", "x", "s".
    - r = mN/2, rb = r·cos α, x = `profile_shift`;
    - rf = r − m(1.25 − x);
    - ra = min(r + m(1 + x), 2R − rf − 0.25m);
    - s = m(π/2 + 2x·tan α) − `TWIN_GEAR_THIN`.
  - `tooth_half_angle(rho: float) -> float`: rad, s/(2r) + inv α − inv(acos(rb/ρ)) for ρ ≥ rb, and the value at rb
    below it.
  - `sector_bearings_deg(jaw: str) -> tuple[float, float]`: in the jaw's mesh x–y plane, from +x.
    - The mesh point sits at bearing 180° − θ in jaw A's frame at gripper angle θ, and at θ in jaw B's.
    - Each covers θ over `TWIN_TRAVEL_DEG` widened by `TWIN_SECTOR_EXTRA_TEETH` × 360°/N at each end.
  - `sector_profile(jaw: str) -> np.ndarray`: a closed (n, 2) polygon, mm, in the jaw's mesh x–y plane: the toothed
    rim from rf − 2m out to the tips, over `sector_bearings_deg(jaw)`.
  - `sector_solid(jaw: str) -> Solid`: that profile extruded over `band_mesh_z()`.
  - `teeth_overlap_mm2(deg: float) -> float`, `teeth_gap_mm(deg: float) -> float`: the two profiles placed in the
    gripper x–z plane at gripper angle `deg`, as their overlap area and their least distance.

The profile (the algorithm the tests don't determine):

```
p = 2π/N;  half(ρ) = tooth_half_angle(ρ)
tooth centres: jaw A  β_k = π + k·p          (a tooth on the line of centres at gripper 0)
               jaw B  β_k = p/2 + k·p        (jaw A's mirrored, turned half a pitch: a space faces jaw A's tooth; R5)
keep the k whose tooth (β_k ± half(rf)) lies inside sector_bearings_deg(jaw)
outline, by increasing bearing:
  start at (rf − 2m) on the first bearing; out to rf
  per tooth: the root arc at rf to β_k − half(rf); the leading flank, ρ from max(rf, rb) to ra, at β_k − half(ρ)
             (12 points; radial from rf to rb when rf < rb); the tip arc at ra; the trailing flank back down,
             at β_k + half(ρ)
  the root arc to the last bearing; down to rf − 2m; the inner arc back to the start
arcs sampled every 1°
```

- [ ] **Step 1: Write the failing tests.**
  - `tests/cad/test_so101.py::test_jaw_b_pose_mirrors_the_moving_jaw`: with `mj` the official moving-jaw link,
    `so101.jaw_b_pose() == ((mj.pos[0] - 2 * P.TWIN_PITCH_R / 1000, mj.pos[1], mj.pos[2]), mj.quat)`.
  - `test_jaw_frames_mirror`: for deg in (−20, 0, 35.5, 100):
    - `jaw_frames(deg)["jaw_b"] == approx(M @ jaw_frames(deg)["moving_jaw_so101_v1"] @ D, abs=1e-9)`;
    - M is the reflection x → 2·`mirror_x()` − x (4×4), and D = diag(−1, 1, 1, 1).
    - `jaw_frames(0)["moving_jaw_so101_v1"]` is the official link pose, in mm.
  - `test_gear_radii`:
    - `r == m * N / 2`;
    - `ra <= 2 * R - rf - 0.25 * m + 1e-9`;
    - `2 * tooth_half_angle(r) * r == approx(s)`.
  - `test_sector_covers_the_travel`: for θ at both ends of `TWIN_TRAVEL_DEG`, widened by the extra teeth, the mesh
    point (`mirror_x()`, 0, −23.4) taken into each jaw's mesh frame (`mesh_frames(θ)`) lies at a bearing inside
    `sector_bearings_deg(jaw)`, within 1e-6°.
  - `test_teeth_mesh_without_interference`: for every whole degree in `TWIN_TRAVEL_DEG` and both ends:
    - `teeth_overlap_mm2(d) <= 1e-6`;
    - `0 < teeth_gap_mm(d) <= 2 * P.TWIN_GEAR_THIN`.
  - `test_sector_solid_spans_the_band`: for each jaw, `sector_solid(jaw)` is valid and its bounding box's z equals
    `band_mesh_z()` within 1e-6.
  - `@needs_steps test_sectors_clear_the_servo`: for every whole degree in `TWIN_TRAVEL_DEG` and both ends, each
    `sector_solid` placed by `mesh_frames` is ≥ `SERVO_CLEAR` from the placed servo solid.
- [ ] **Step 2: Run them.** `python -m pytest tests/cad/test_twin_jaw.py tests/cad/test_so101.py -v` fails on the
  missing names.
- [ ] **Step 3: Implement** the names above. Use build123d's `Polyline`/`make_face`/`extrude` for `sector_solid`, and
  face booleans for the overlap. If `test_sectors_clear_the_servo` fails, stop and report the degree and the distance.
- [ ] **Step 4: Run the tests.** Same command; passes. `test_so101_is_stdlib_only` passes.
- [ ] **Step 5: Commit:**

```bash
git add cad/twin_jaw.py cad/so101.py tests/cad/test_twin_jaw.py tests/cad/test_so101.py
git commit -m "feat(arm): the twin jaws' frames and their involute gear sectors (G1, G2)"
```

---

### Task G3: Jaw A (spec G4)

**Files:**
- Create: `cad/parts/gripper_jaw_a.py`; Test: `tests/cad/test_gripper_parts.py`
- Modify: `cad/twin_jaw.py`, `cad/params.py`, `cad/out/mass_properties.json`

**Interfaces:**
- Consumes: `sector_solid`, `band_mesh_z`, `mesh_frames`, `arm.step_solid("moving_jaw_so101_v1")`,
  `finray_fit.HORN_SEAT_MM`, `finray_fit.slots`, `finray_fit.bores`.
- Produces, in `cad/params.py`:
  - `FINRAY_BLADE_MOUNT`, measured: the Fin-Ray moving jaw's blade mount, in its mesh frame (= jaw A's).
    - `"slots"`: `((-14.0, -3.0), (3.0, 14.0))` along mesh z (`finray_fit.slots("finray_moving_jaw")`).
    - `"bores"`: ((x, y), r, (z0, z1)) for each of `finray_fit.bores("finray_moving_jaw", (0, 0, 1))` on the blade
      holes' lines:
      - ((∓6.0, −25.5), 1.264, (−3.0, 3.0)), the rib's tapped holes;
      - ((∓6.0, −25.5), 1.7, (−21.0, −14.0));
      - ((∓6.0, −25.5), 1.7, (14.0, 21.0)), the ears' clearance holes.
  - `TWIN_HUB_CUT_Y` (chosen by the builder): the mesh-y plane above which jaw A is the stock moving jaw's hub.
  - `TWIN_PLATE_POSES = {"gripper_jaw_a": FINRAY_PLATE_POSES["finray_moving_jaw"]}` (R10; G4 adds jaw B).
- Produces, in `cad/twin_jaw.py`:
  - `stock_hub() -> Shape`: the stock moving jaw's STEP solid within `HORN_SEAT_MM` of the hinge axis.
  - `mount_cuts() -> Shape`: the two slots and six bores of `FINRAY_BLADE_MOUNT`. Each slot is open through the
    carrier's −y face and wide enough in x for the blade at `TWIN_PLATE_POSES`.
- Produces `cad/parts/gripper_jaw_a.build() -> BuiltPart` (cached):
  - name `"gripper_jaw_a"`, PETG, print class `"link"`;
  - in the jaw's mesh frame;
  - datum `"hinge"` (`Axis` along mesh z through the origin);
  - `screws` `[20, 20, 20, 20]` (the blades' M3×20); `nuts` 0.
  - Shape: (the stock jaw ∩ {mesh y ≥ `TWIN_HUB_CUT_Y`}) ∪ a blade carrier ∪ `sector_solid("gripper_jaw_a")` ∪ a
    web in the band, minus `mount_cuts()`.
  - The outline between the hub and the slots is the builder's, as light as the tests allow. The web stays
    `SERVO_CLEAR` off the servo, which reaches y −19.25 near gripper (6.9, ·, −26.2) (R14).

- [ ] **Step 1: Write the failing tests** in `tests/cad/test_gripper_parts.py`.
  - Markers:
    - `needs_steps` (official STEPs);
    - `needs_all = skipif(not so101.steps_present(), reason=arm.steps_missing())`;
    - `needs_finray = skipif(not finray.verified(), reason=f"no Fin-Ray 3MF: {finray.FETCH}")`.
  - `@needs_steps test_jaw_a_is_printed_petg`: material "PETG" and print class "link".
  - `@needs_steps test_jaw_a_keeps_the_stock_hub`: `(stock_hub() - build().solid).volume <= 1.0`.
  - `@needs_steps test_jaw_a_carries_its_sector`: `(sector_solid("gripper_jaw_a") - build().solid).volume <= 1.0`.
  - `@needs_steps test_jaw_a_mount_is_cut`: `(mount_cuts() & build().solid).volume <= 1e-3`.
  - `@needs_all test_blades_sit_in_the_jaw`: each blade (`arm.mesh_solid("finray_blade")`), at
    `TWIN_PLATE_POSES["gripper_jaw_a"]`:
    - meets the jaw in ≤ 1e-3 mm³;
    - stands ≤ 0.51 mm from it (held in its 11 mm slot);
    - has both its hole axes (`finray_fit.plate_holes()`, placed) within 0.01 mm of two of `FINRAY_BLADE_MOUNT`'s
      bore lines.
  - `@needs_finray test_blade_mount_is_measured`: `FINRAY_BLADE_MOUNT` equals what `finray_fit.slots` and
    `finray_fit.bores` measure, to 0.01; the message names it.
  - `@needs_steps test_jaw_a_band_clears_the_servo`: for every whole degree in `TWIN_TRAVEL_DEG` and both ends, the jaw
    ∩ the band slab, minus a cylinder of `HORN_SEAT_MM` about the hinge (the stock pivot), placed by `mesh_frames`,
    is ≥ `SERVO_CLEAR` from the servo.
- [ ] **Step 2: Run them.** `python -m pytest tests/cad/test_gripper_parts.py -v` fails on the missing module.
- [ ] **Step 3: Implement** the part, `stock_hub`, `mount_cuts` and the params. Regenerate `mass_properties.json`.
- [ ] **Step 4: Run the tests.** `python -m pytest tests/cad/test_gripper_parts.py tests/cad/test_twin_jaw.py -q`
  passes.
- [ ] **Step 5: Commit:**

```bash
git add cad/parts/gripper_jaw_a.py cad/twin_jaw.py cad/params.py cad/out/mass_properties.json tests/cad/test_gripper_parts.py
git commit -m "feat(arm): twin-jaw jaw A: the stock hub, its gear sector and the Fin-Ray blade mount (G4)"
```

---

### Task G4: Jaw B and the mirrored blades (spec G1, G4)

**Files:**
- Create: `cad/parts/gripper_jaw_b.py`
- Modify: `cad/twin_jaw.py`, `cad/params.py`, `cad/so101.py`, `cad/out/mass_properties.json`
- Test: `tests/cad/test_gripper_parts.py`, `tests/cad/test_twin_jaw.py`, `tests/cad/test_so101.py`

**Interfaces:**
- Consumes: jaw A, `sector_solid("gripper_jaw_b")`, `TWIN_PLATE_POSES`.
- Produces, in `cad/twin_jaw.py`:
  - `MIRROR = np.diag([-1.0, 1.0, 1.0])`, the mirror in the jaws' mesh frames.
  - `mirror_plate_pose(pos, quat) -> tuple[tuple[float, float, float], tuple[float, float, float, float]]`:
    - rotation `MIRROR @ R @ F`, with F = diag(1, −1, 1), the blade's own mirror through its thickness;
    - pos `MIRROR @ pos`;
    - quaternion w ≥ 0.
  - `mirror_solid(shape) -> Shape`: mesh x negated.
- Produces, in `cad/params.py`: `TWIN_PLATE_POSES["gripper_jaw_b"]`, measured:
  `tuple(mirror_plate_pose(*p) for p in TWIN_PLATE_POSES["gripper_jaw_a"])`, that is
  `(((4.15, -55.99, -8.5), (0.0, 0.0, 0.70710678, -0.70710678)), ((4.15, -55.99, 8.5), (0.0, 0.0, 0.70710678, -0.70710678)))`.
- Produces, in `cad/so101.py`:
  - `TWIN_MESHES = ("gripper_palm", "gripper_jaw_a", "gripper_jaw_b")`;
  - `TWIN_FETCH = "run python -m cad.twin_jaw (it builds the gripper's parts from the SO-101 STEPs)"`;
  - `twin_meshes() -> dict[str, tuple[Mesh, ...]]`, keyed "gripper", "moving_jaw_so101_v1" and "jaw_b". It
    generalises `_finray_meshes`:
    - each stock jaw entry is renamed: the follower's to `gripper_palm`, the moving jaw's to `gripper_jaw_a`;
    - `gripper_jaw_b` sits at the stock moving jaw's mesh entries' poses;
    - each jaw entry is followed by its two blades at `TWIN_PLATE_POSES[jaw]`, composed;
    - the collision flags are kept.
- Produces `cad/parts/gripper_jaw_b.build() -> BuiltPart` (cached):
  - `"gripper_jaw_b"`, PETG, print class `"link"`; datum `"hinge"`; `screws` `[20] * 4`; `nuts` 0.
  - Shape: `mirror_solid` of jaw A below `TWIN_HUB_CUT_Y` and outside the band, ∪ `sector_solid("gripper_jaw_b")`
    ∪ a hub disc in the band about the mesh z axis, bored `TWIN_PIN_BORE` ∪ a band web to the carrier.

- [ ] **Step 1: Write the failing tests.**
  - `test_twin_jaw.py::test_mirror_plate_pose`:
    - `mirror_plate_pose((-4.15, -55.99, -8.5), (0.70710678, 0.70710678, 0.0, 0.0))` gives
      ((4.15, −55.99, −8.5), (0, 0, 0.70710678, −0.70710678)), to 1e-8;
    - its rotation has determinant +1.
  - `test_twin_jaw.py::test_twin_plate_poses_are_measured`:
    - `TWIN_PLATE_POSES["gripper_jaw_a"] == FINRAY_PLATE_POSES["finray_moving_jaw"]`;
    - jaw B's entries equal `mirror_plate_pose` of jaw A's, to 1e-8;
    - the message names `TWIN_PLATE_POSES`.
  - `test_twin_jaw.py::@needs_blade test_blade_is_symmetric_through_its_thickness`: every vertex of the blade STL,
    reflected through its local y = 0, lies within 1e-3 mm of a blade vertex (`scipy.spatial.cKDTree`). The worst is
    4.8e-7 today.
  - `test_gripper_parts.py`:
    - `@needs_steps test_jaw_b_is_printed_petg`.
    - `@needs_steps test_jaws_mirror_outside_the_hubs`: in {mesh y ≤ `TWIN_HUB_CUT_Y`} minus the band slab, each of
      `(mirror_solid(A) - B)` and `(B - mirror_solid(A))` has volume ≤ 1.0 mm³.
    - `@needs_steps test_jaw_b_turns_on_the_pin`, at the band's middle z:
      - points at radius `TWIN_PIN_BORE / 2 - 0.05` about the mesh z axis are outside the solid;
      - points at `TWIN_PIN_BORE / 2 + 0.5` are inside;
      - above `TWIN_HUB_CUT_Y` the jaw lies within `band_mesh_z()`.
    - `@needs_steps test_jaw_b_carries_its_sector`.
    - `@needs_steps test_jaw_b_band_clears_the_servo`. This is G3's band test for jaw B, with no hub exemption.
    - Parametrize G3's `test_blades_sit_in_the_jaw` over both jaws.
  - `test_so101.py::test_twin_meshes`:
    - the keys are as above;
    - "gripper" is the official gripper meshes with each follower entry renamed `gripper_palm` (same pose and class);
    - each jaw link has its jaw at the stock jaw's entries, plus blades at `TWIN_PLATE_POSES` composed (as
      `test_plate_mesh_poses_compose` checks), with the blades' collision flags `[False, False, True, True]`.
- [ ] **Step 2: Run them.** `python -m pytest tests/cad/test_gripper_parts.py tests/cad/test_twin_jaw.py
  tests/cad/test_so101.py -v` fails on the missing names.
- [ ] **Step 3: Implement.** Regenerate `mass_properties.json`.
- [ ] **Step 4: Run the tests.** Same command; passes.
- [ ] **Step 5: Commit:**

```bash
git add cad/parts/gripper_jaw_b.py cad/twin_jaw.py cad/params.py cad/so101.py cad/out/mass_properties.json tests/cad/test_gripper_parts.py tests/cad/test_twin_jaw.py tests/cad/test_so101.py
git commit -m "feat(arm): twin-jaw jaw B on its pin, and the blades mirrored through their thickness (G1, G4)"
```

---

### Task G5: The palm, the pin stack, the STLs and the part rows (spec G3, G4, G10)

**Files:**
- Create: `cad/parts/gripper_palm.py`
- Modify: `cad/twin_jaw.py`, `cad/params.py`, `cad/checks.py`, `cad/out/mass_properties.json`
- Test: `tests/cad/test_gripper_parts.py`, `tests/cad/test_twin_jaw.py`

**Interfaces:**
- Consumes: `cad.fasteners.screw_length`, `nut_slot`, `NutSlot`; `cad.urdf.write_stl`, `VISUAL_TOL`;
  `cad.part.fits_bed`, `first_layer_area`.
- Produces, in `cad/params.py`: `TWIN_PALM_CUT_Z` (chosen: the finger cut in the gripper frame; the spec's −48.4 or
  higher).
- Produces, in `cad/twin_jaw.py`:
  - `palm_location() -> Location`: the follower mesh's pose in the gripper frame, in mm.
  - `pin_axis() -> tuple[np.ndarray, np.ndarray]`: a point and a direction, gripper frame.
  - `pin_stack() -> dict[str, tuple[float, float]]`: y intervals in the gripper frame for "outer_boss", "outer_washer",
    "hub", "inner_washer" and "inner_boss" (R9).
    - The outer boss is `TWIN_BOSS_T` thick.
    - The hub is `band_y()`.
    - `TWIN_AXIAL_PLAY` sits on the outer side.
    - The inner boss runs to `pin_inner_y()`.
  - `pin_grip_mm() -> float`: from the outer boss's outer face to the nyloc slot's face.
  - `pin_bolt_length() -> int`: `screw_length(pin_grip_mm() + M3_NYLOC_H - M3_NUT_H)`.
  - `parts() -> dict[str, BuiltPart]`: the three, by mesh name.
  - `write_assets() -> list[Path]`: each part's solid scaled by 1/1000, as `so101.ASSETS_DIR / f"{name}.stl"`, written
    with `cad.urdf.write_stl` at `VISUAL_TOL` (deflection scaled by 1/1000).
  - `main(argv: Sequence[str] | None = None) -> int`: without the official STEPs, prints
    `arm.official_steps_missing()` and returns 1; otherwise `write_assets()`, prints the paths, returns 0.
- Produces, in `cad/checks.py`:
  - `GRIPPER_PART_ROWS = tuple(f"{k}: {n}" for n in so101.TWIN_MESHES for k in ("bed fit", "nut walls"))`, added to
    `ARM_STEP_ROWS` and `ARM_OFFICIAL_STEP_ROWS` (R11).
  - `gripper_part_rows() -> list[CheckResult]`: `part_checks`' bed-fit and nut-wall rows for `twin_jaw.parts()`. Without
    the official STEPs each row fails hard, naming `arm.official_steps_missing()`. `part_checks()` appends them.
- Produces `cad/parts/gripper_palm.build() -> BuiltPart` (cached):
  - `"gripper_palm"`, PETG, print class `"link"`, in the follower mesh frame;
  - datum `"pin"` (`Axis`);
  - `screws` `[pin_bolt_length()]`; `nuts` 1; `nut_pockets` `[the nyloc's NutSlot]`.
  - Shape: the stock follower ∩ {gripper z ≥ `TWIN_PALM_CUT_Z`}, minus the band where the gears run (discs of
    ra + `SERVO_CLEAR` about both hinges), minus room for jaw B to swing.
    - Plus the outer boss, joined to the palm outside the band.
    - Minus the pin hole (`M3_CLEAR`) and the nyloc's slot, which is `M3_NYLOC_H + FIT_SLIP` deep and has its channel
      open to the outside.
    - The camera's bosses are not here: the camera plan's C4 adds them.

- [ ] **Step 1: Write the failing tests.**
  - `test_gripper_parts.py`:
    - `@needs_steps test_palm_is_printed_petg`.
    - `@needs_steps test_palm_keeps_the_servo_pocket_but_the_band`: the stock's material within 1 mm of the servo
      solid, outside the band slab (y ≤ `TWIN_GEAR_Y + M3_WASHER_T + TWIN_AXIAL_PLAY`), minus the palm, has volume
      ≤ 1.0 mm³ (G3's "servo pocket as it is", but for R1's band).
    - `@needs_steps test_palm_keeps_the_wrist_seat`: the stock above the servo's top (gripper z ≥ −11.0), outside
      the band slab, minus the palm, has volume ≤ 1.0 mm³.
    - `@needs_steps test_palm_holds_the_pin`:
      - points on `pin_axis()` within the outer and inner bosses are outside the palm;
      - at each boss's middle, 8 points at `M3_CLEAR / 2 + MIN_WALL - 0.1` from the axis are inside;
      - `build().nuts == len(build().nut_pockets) == 1`.
  - `test_twin_jaw.py`:
    - `test_pin_stack_fits_inside_the_housing`:
      - `pin_stack()["outer_boss"][0] >= P.TWIN_HOUSING_MIN_Y`;
      - `pin_stack()["hub"] == band_y()`;
      - both washers are `M3_WASHER_T` thick;
      - `pin_bolt_length() in P.M3_LENGTHS`.
    - `test_main_without_steps_names_the_fetch(monkeypatch, tmp_path, capsys)`: with `so101.STEP_DIR` set to
      `tmp_path / "step"` and `so101.ASSETS_DIR` to `tmp_path / "assets"` (both `monkeypatch.setattr`, both empty):
      - `main([]) == 1`;
      - `arm.official_steps_missing()` is in the output;
      - no `gripper_*.stl` appears under `tmp_path`.
    - `@needs_steps test_gripper_stls_are_current`: each part's STL exists in `so101.ASSETS_DIR`, and its bounding
      box (m) equals the built solid's / 1000 to 1e-5. Otherwise the message says to run `python -m cad.twin_jaw`.
    - `@needs_steps test_gripper_part_rows`:
      - `gripper_part_rows()` names exactly `GRIPPER_PART_ROWS`, all hard and ok;
      - `set(GRIPPER_PART_ROWS) <= set(checks.ARM_OFFICIAL_STEP_ROWS) <= set(checks.ARM_STEP_ROWS)`.
    - `test_gripper_part_rows_without_steps(monkeypatch)`: with `so101.official_steps_present` → False and
      `arm.official_steps_missing` → "MISSING", every row is hard, not ok, and has "MISSING" in its value.
- [ ] **Step 2: Run them.** `python -m pytest tests/cad/test_gripper_parts.py tests/cad/test_twin_jaw.py -v` fails.
- [ ] **Step 3: Implement**, then run `python -m cad.twin_jaw`. Regenerate `mass_properties.json`.
  - If the pocket or wrist-seat test can only pass by leaving jaw B no room to swing, stop and report where they meet.
- [ ] **Step 4: Run the tests.** `python -m pytest tests/cad/test_gripper_parts.py tests/cad/test_twin_jaw.py
  tests/cad/test_assembly.py tests/cad/test_build.py -q` passes, apart from the Task-8 list.
- [ ] **Step 5: Commit** (the STLs are gitignored and aren't staged):

```bash
git add cad/parts/gripper_palm.py cad/twin_jaw.py cad/params.py cad/checks.py cad/out/mass_properties.json tests/cad/test_gripper_parts.py tests/cad/test_twin_jaw.py
git commit -m "feat(arm): twin-jaw palm and pin stack, python -m cad.twin_jaw, the gripper part rows (G3, G4, G10)"
```

---

### Task G6: Range, gaps and the pick opening (spec G5)

**Files:**
- Modify: `cad/twin_jaw.py`, `cad/params.py`, `cad/out/mass_properties.json`; Test: `tests/cad/test_twin_jaw.py`

**Interfaces:**
- Consumes:
  - `finray_fit.mesh_distance`, `_mesh_of`, `_clip_z`;
  - `finray_fit.RANGE_STEP_DEG`, `SEARCH_DEG`, `OPEN_DEG`, `HORN_SEAT_MM`, `SLAB_HALF_MM`, `PICK_DEPTH_STEP_MM`;
  - `mesh_frames`, `parts()`, `arm.mesh_solid("finray_blade")`.
- Produces, in `cad/params.py`: `TWIN_GRIPPER_RANGE_DEG`, measured (`gripper_range_deg()`).
- Produces, in `cad/twin_jaw.py`. These take over `finray_fit`'s range and gap functions for the new jaws; the old ones
  go at G10.
  - `gripper_tris(deg: float) -> dict[str, list[np.ndarray]]`: (n, 3, 3) triangles, gripper frame, mm, at gripper
    angle `deg`. The tessellations are cached; only the placement changes.
    - `"palm"`: the STS3215, then the palm.
    - `"gripper_jaw_a"` and `"gripper_jaw_b"`: the jaw, then its two blades.
  - `finger_gap_mm(deg: float) -> float`: the least `mesh_distance` from jaw A's blades to jaw B's.
  - `jaw_clash(deg: float) -> str`: '' when clear, else what touches (distance 0, R14):
    - either jaw (with its blades) against "palm"; jaw A's facets within `HORN_SEAT_MM` of its hinge are exempt
      against the servo, as today;
    - jaw A against jaw B outside the band slab. Their teeth are G2's.
  - `gripper_range_deg() -> tuple[float, float]`: `finray_fit.gripper_range_deg`'s rule.
    - The closed end bisects `finger_gap_mm` over `SEARCH_DEG` on the `RANGE_STEP_DEG` grid: the first clear angle.
    - The open end is `OPEN_DEG`, or the last clear whole degree before the first `jaw_clash`, counting up from 0.
  - `tip_z_mm() -> float`: the blades' lowest z at gripper 0.
  - `jaw_gaps_mm(deg: float, back: float) -> tuple[float, float]`: (the tip gap, the slab gap).
    - The tip gap: between the fingers' tip points, each the midpoint of its blades' furthest points along their
      local +z.
    - The slab gap: the blades clipped to `tip_z_mm() + back ± SLAB_HALF_MM`; inf where a finger has nothing there.
  - `pick_open_deg() -> float`: `finray_fit.pick_open_deg`'s rule with `jaw_gaps_mm`, `FINRAY_GRIP_DEPTH` and
    `TWIN_GRIPPER_RANGE_DEG`. It is measured at G10 and G11.

- [ ] **Step 1: Write the failing tests** (all `@needs_all`).
  - `test_gripper_range_is_measured`:
    - `gripper_range_deg() == approx(P.TWIN_GRIPPER_RANGE_DEG, abs=0.1)`; the message names it;
    - the range lies inside `TWIN_TRAVEL_DEG`.
  - `test_closed_end_is_the_blades_touching`, with `c = P.TWIN_GRIPPER_RANGE_DEG[0]`:
    - `finger_gap_mm(c - 0.1) == approx(0, abs=1e-6)`;
    - `0 < finger_gap_mm(c) <= 0.2`;
    - `finger_gap_mm(c) < finger_gap_mm(c + 1) < finger_gap_mm(c + 10)`.
  - `test_jaws_stay_clear_over_the_range`: `jaw_clash(d) == ""` for every whole degree in the range and both ends.
  - `test_open_end_is_100_or_the_first_clash`: the open end is 100, or `jaw_clash(open + 1) != ""`.
  - `test_fingers_mirror_at_every_angle`: for deg in (closed, 0, 37.5, open), every vertex of jaw B's blades is within
    0.1 mm of a vertex of jaw A's blades reflected through x = `mirror_x()` (cKDTree), and the other way round.
  - `test_jaw_gaps_open_with_the_gripper`: `jaw_gaps_mm(c, 5.6)[1] < jaw_gaps_mm(10, 5.6)[1] < jaw_gaps_mm(30,
    5.6)[1]`.
- [ ] **Step 2: Run them.** `python -m pytest tests/cad/test_twin_jaw.py -v` fails on the missing names.
- [ ] **Step 3: Implement.**
  - Write `TWIN_GRIPPER_RANGE_DEG`. Its comment says what stops each end.
  - Regenerate `mass_properties.json`.
  - If the open end comes out under 40, report the clash. `pick_open_deg` at G10 may then have no opening.
- [ ] **Step 4: Run the tests.** Same command; passes.
- [ ] **Step 5: Commit:**

```bash
git add cad/twin_jaw.py cad/params.py cad/out/mass_properties.json tests/cad/test_twin_jaw.py
git commit -m "feat(arm): twin-jaw range, finger gaps and the pick-opening rule (G5)"
```

---

### Task G7: Collision boxes and the tool point (spec G8, G9)

**Files:**
- Modify: `cad/twin_jaw.py`, `cad/params.py`, `cad/out/mass_properties.json`; Test: `tests/cad/test_twin_jaw.py`

**Interfaces:**
- Consumes: `finray_fit._box`, `finray_fit.crest_line`, `jaw_frames`, `mesh_frames`, `parts()`, `so101.twin_meshes()`,
  `tip_z_mm()`.
- Produces, in `cad/params.py`:
  - `TWIN_COLLISION`, measured (`fit_collision()`). It has `ARM_COLLISION`'s shape for "gripper",
    "moving_jaw_so101_v1" and "jaw_b". It is not used until G10.
  - `TWIN_TOOL_POS`, measured (`tool_pos_mm(FINRAY_GRIP_DEPTH)`), mm in the gripper frame, to 0.01.
- Produces, in `cad/twin_jaw.py`:
  - `fit_collision() -> dict[str, tuple[tuple, ...]]`, each link's boxes in its link frame:
    - "gripper": `ARM_COLLISION["gripper"][0]` (the servo, the stock fit), then the palm's bounding box, square to
      the link;
    - each jaw link: the jaw's bounding box, square to the link, then one finger box over both blades, turned along
      `crest_line()`, as `finray_fit._finger`/`fit_collision` do (F6).
  - `tool_pos_mm(grip_depth: float) -> tuple[float, float, float]`: (`mirror_x()`, the middle of the blades' y
    extent, `tip_z_mm() + grip_depth`) at gripper 0. The approach axis is the gripper's −z.

- [ ] **Step 1: Write the failing tests.**
  - `@needs_all test_collision_fit_is_params`: `fit_collision()` equals `P.TWIN_COLLISION`, every number to 1e-9; the
    message names it.
  - `@needs_all test_finger_box_faces_lie_on_the_crests`: `test_finray.py`'s test of that name, for both jaws: each
    finger box's inner face (toward the mirror plane) lies within 1.0 mm of both ends of each blade's crest line at
    gripper 0.
  - `@needs_all test_twin_boxes_cover_the_meshes`: for the three links, every vertex of the link's meshes in
    `so101.twin_meshes()` (the STLs, the servo's included) lies within 1 mm of the link's `TWIN_COLLISION` boxes. The
    boxes' total volume is ≤ 2.5 × the meshes' convex hulls. It uses `test_arm_kinematics`' helpers, moved into a
    shared `tests/arm_meshes.py`. G10 retires it.
  - `@needs_all test_tool_point_is_measured`: `tool_pos_mm(P.FINRAY_GRIP_DEPTH) == approx(P.TWIN_TOOL_POS,
    abs=0.01)`; the message names `TWIN_TOOL_POS`.
  - `test_tool_point_on_the_mirror_plane`: `P.TWIN_TOOL_POS[0] == approx(mirror_x(), abs=0.01)` (no files).
- [ ] **Step 2: Run them.** `python -m pytest tests/cad/test_twin_jaw.py -v` fails.
- [ ] **Step 3: Implement**, then write the params with comments in `ARM_COLLISION`'s style. Regenerate
  `mass_properties.json`.
- [ ] **Step 4: Run the tests.** `python -m pytest tests/cad/test_twin_jaw.py tests/test_arm_kinematics.py -q` passes
  (but the Task-8 test).
- [ ] **Step 5: Commit:**

```bash
git add cad/twin_jaw.py cad/params.py cad/out/mass_properties.json tests/cad/test_twin_jaw.py tests/arm_meshes.py tests/test_arm_kinematics.py
git commit -m "feat(arm): twin-jaw collision boxes and the tool point on the mirror plane (G8, G9)"
```

---

### Task G8: Masses and inertials (spec G7, G9)

**Files:**
- Modify: `cad/twin_jaw.py`, `cad/params.py`, `cad/out/mass_properties.json`; Test: `tests/cad/test_twin_jaw.py`

**Interfaces:**
- Consumes: `cad.part.printed_density`, `cad.mass_report.solid_inertial`, `combine`, `finray_fit._density_kg_m3`,
  `pin_bolt_length`, `pin_axis`, `pin_stack`, `so101.jaw_b_pose`.
- Produces, in `cad/params.py`:
  - `TWIN_PART_MASSES_G`, measured (`part_masses_g()`, to 0.1 g);
  - `TWIN_INERTIALS`, measured (`link_inertials()`): `FINRAY_INERTIALS`' form, for "gripper",
    "moving_jaw_so101_v1" and "jaw_b";
  - `TWIN_MASS_TARGET_G = FINRAY_PART_MASSES_G["finray_fixed_jaw"] + FINRAY_PART_MASSES_G["finray_moving_jaw"] +
    4 * FINRAY_PART_MASSES_G["finray_blade"] + FINRAY_BOLTS * M3X20_MASS_G` (spec G7: 114.6).
- Produces, in `cad/twin_jaw.py`:
  - `part_masses_g() -> dict[str, float]`: each part at `printed_density(solid, "PETG", "link")`.
  - `pin_stack_g() -> float`: `pin_bolt_length() * M3_SCREW_G_PER_MM + M3_NYLOC_MASS_G + 2 * M3_WASHER_MASS_G`.
  - `gripper_mass_g() -> float`: from params alone (the checks row reads it): the three parts, four blades,
    `FINRAY_BOLTS` × `M3X20_MASS_G`, and `pin_stack_g()`.
  - `link_inertials() -> dict[str, Inertial]`, in each link's frame, SI:
    - "gripper": the STS3215 (`STS3215_MASS_G` spread through its STEP), the palm, and the pin stack as a point mass
      at the pin's mid-stack;
    - each jaw link: its jaw, its two blades (TPU at the "finray" class) and four `M3X20_MASS_G` point masses at the
      blades' holes;
    - ValueError unless `FINRAY_BOLTS` bolts are placed.

- [ ] **Step 1: Write the failing tests.**
  - `@needs_steps test_part_masses_are_params`: each of `part_masses_g()` is within 0.05 g of `TWIN_PART_MASSES_G`;
    the message names it.
  - `@needs_all test_link_inertials_are_params`: `test_finray.py::test_link_inertials_are_params`' tolerances
    against `TWIN_INERTIALS`.
  - `test_mass_target_is_what_it_replaces`: `P.TWIN_MASS_TARGET_G == approx(114.6, abs=0.05)`.
  - `test_link_masses_add_up`: `sum(P.TWIN_INERTIALS[l][0] for l in P.TWIN_INERTIALS) == approx((gripper_mass_g() +
    P.STS3215_MASS_G) / 1000, abs=5e-4)`. The params round each part to 0.1 g, so the sums can differ by about
    0.35 g; a missing bolt set (6.4 g) or pin stack (about 3.5 g) still fails.
- [ ] **Step 2: Run them.** `python -m pytest tests/cad/test_twin_jaw.py -v` fails.
- [ ] **Step 3: Implement.** Write the params and regenerate `mass_properties.json`. A total over 114.6 g isn't a stop
  (G7): note the figure for G13.
- [ ] **Step 4: Run the tests.** Same command; passes.
- [ ] **Step 5: Commit:**

```bash
git add cad/twin_jaw.py cad/params.py cad/out/mass_properties.json tests/cad/test_twin_jaw.py
git commit -m "feat(arm): twin-jaw part masses and link inertials (G7, G9)"
```

---

### Task G9: Mimic joints in the kinematics, the screens, the sim and the URDF (spec G9)

Every consumer of `so101.links()` learns that a link may follow another link's joint. The tests run against a
stand-in `jaw_b` link (a fixture); `links()` itself changes at G10.

**Files:**
- Create: `tests/conftest.py` (the fixture)
- Modify: `cad/so101.py`, `hexapod/arm.py`, `cad/arm_screen.py`, `cad/arm.py`, `hexapod/model_builder.py`, `cad/urdf.py`
- Test: `tests/test_arm_kinematics.py`, `tests/cad/test_arm_screen.py`, `tests/cad/test_arm.py`,
  `tests/test_arm_model.py`, `tests/cad/test_urdf.py`, `tests/cad/test_so101.py`

**Interfaces:**
- Produces, in `cad/so101.py`:
  - `Link.mimic: tuple[str, float] | None = None`: the followed joint and the multiplier. It is the last field.
  - `joint_names()`: the links with a joint and no mimic.
  - `jaw_b_link(moving: Link, inertial: Inertial, meshes: tuple[Mesh, ...] = ()) -> Link`:
    - `JAW_B`, parent `moving.parent`, `jaw_b_pose()`, joint `JAW_B`, `moving.axis`;
    - range (−`moving.range_rad[1]`, −`moving.range_rad[0]`);
    - `mimic=(moving.joint, -1.0)` (R6).
- Produces, in `hexapod/arm.py`:
  - `_chain() -> tuple[tuple[so101.Link, np.ndarray, int | None, float], ...]`: (link, fixed, j, mult). j is the
    `ARM_JOINTS` index of the joint that turns the link (the followed one's for a mimic link); mult is 1.0 or the
    mimic's multiplier.
  - `link_transforms` turns by mult·q[j].
  - `joint_limits()` stays (6, 2): mimic links are left out.
  - `holding_torques` adds mult × each link's torque into its j (virtual work).
  - `mimic_angles(q) -> np.ndarray`: the mimic links' joint angles at q, in `links()` order.
  - `adjacent(a: str, b: str) -> bool`: the same link, parent and child, or turned by the same joint (the moving jaw
    and `jaw_b`).
- Produces, in `cad/arm_screen.py`:
  - `link_transforms_many`, `holding_torques_many` and `com_z_many` take the 4-tuples and mult.
  - `self_pairs()` leaves out `shared.adjacent` pairs.
- Produces, in `cad/arm.py`:
  - `_adjacent` is `shared.adjacent`;
  - `_link_joints` and `item_torques` take the 4-tuples. The stow screen and the lidar shadow get `jaw_b` through
    `arm_screen` and `shared.link_transforms`.
- Produces, in `hexapod/model_builder.py`:
  - `_equality(root) -> ET.Element`: one `<equality>`, shared with the item's weld.
  - For a mimic link:
    - joint `arm_<joint>` with range `link.range_rad`, damping 0 and armature `cfg.servo_armature / 2`;
    - the followed joint's armature is also `cfg.servo_armature / 2` (R8);
    - no actuator and no sensors;
    - `<joint name="arm_<joint>" joint1="arm_<joint>" joint2="arm_<followed>" polycoef="0 <mult> 0 0 0"
      solref="<2·timestep> 1"/>`.
  - Excludes cover every `harm.adjacent` pair of arm bodies.
  - The keyframe's arm qpos is `[*stow, *mimic_angles(stow)]`.
- Produces, in `cad/urdf.py`:
  - a mimic link's joint carries `<mimic joint="arm_<followed>" multiplier="<mult>" offset="0"/>`, its limit is
    `link.range_rad`, and its effort and velocity are the followed servo's;
  - `write_mjcf` excludes adjacent siblings;
  - `self_contacts` sets the mimic joints (`mimic_angles`);
  - `check()` counts `18 + len([l for l in arm_links() if l.joint])` joints.
- Produces, in `tests/conftest.py`: the fixture `jaw_b_link(monkeypatch)`.
  - It patches `so101.links` (`monkeypatch.setattr`) to the current links plus
    `so101.jaw_b_link(moving, hexapod.cad_props.Inertial(*P.TWIN_INERTIALS["jaw_b"]))`.
  - It sets `P.ARM_COLLISION["jaw_b"] = P.TWIN_COLLISION["jaw_b"]` (`monkeypatch.setitem`).
  - On setup and teardown it calls `cache_clear()` on every module-level function that has one in `hexapod.arm`,
    `cad.arm_screen` and `cad.arm` (`_chain`, `_site`, `_subtrees`, `collision_boxes`, `_links`, `_parents`,
    `_link_joints`, `_label_meshes`, `_shadow_meshes` and the rest).

- [ ] **Step 1: Write the failing tests** (each takes `jaw_b_link` unless marked).
  - `test_so101.py`:
    - `test_joint_names_leave_out_mimic_joints`: `so101.joint_names()` is still the six.
    - `test_jaw_b_link` (no fixture): range, mimic and pose as above.
  - `test_arm_kinematics.py`:
    - `_reference_model()` inserts each mimic link's body (pos, quat, inertial), its hinge (axis, range) and
      `<equality><joint joint1="<j>" joint2="<followed>" polycoef="0 <mult> 0 0 0"/></equality>`. The joint names
      are `ARM_JOINTS` + the mimic joints.
    - `test_fk_matches_the_reference_model_with_a_mimic_link`: the reference model's qpos is the six angles followed
      by `mimic_angles(q)`.
    - `test_holding_torques_match_with_a_mimic_link`: `want6 = C.T @ (qfrc_bias + jacp.T @ item)`, where C (7 × 6) is
      the identity over the six with the `jaw_b` row −1 at the gripper.
    - `test_mimic_link_turns_with_its_joint`: `link_transforms(q)["jaw_b"] == frames["gripper"] @ pose(jaw_b) @
      turn(axis, -q[5])`, to 1e-12.
    - `test_adjacent`:
      - `adjacent("moving_jaw_so101_v1", "jaw_b")` and `adjacent("gripper", "jaw_b")`;
      - not `adjacent("wrist", "jaw_b")` and not `adjacent("upper_arm", "gripper")`.
    - `test_joint_limits_leave_out_mimic_joints`: shape (6, 2).
  - `test_arm_screen.py::test_many_match_the_shared_with_a_mimic_link`:
    - over 3 random q, `link_transforms_many`, `holding_torques_many` and `com_z_many` equal the per-pose shared ones
      to 1e-12;
    - `self_pairs()` pairs no moving-jaw box with a `jaw_b` box.
  - `test_arm.py::test_link_joints_follow_a_mimic`: `arm._link_joints()["jaw_b"] ==
    arm._link_joints()["moving_jaw_so101_v1"]`.
  - `test_arm_model.py::test_mimic_joint_in_the_sim`:
    - `arm_jaw_b` has no actuator, range `link.range_rad`, damping 0 and armature `servo_armature / 2`, as does
      `arm_gripper`;
    - the equality `arm_jaw_b` is `mjEQ_JOINT` with `eq_data[:5] == [0, -1, 0, 0, 0]` and `eq_solref == [2 *
      timestep, 1]`;
    - the excludes hold (`arm_moving_jaw_so101_v1`, `arm_jaw_b`) and (`arm_gripper`, `arm_jaw_b`);
    - at the stand keyframe, `qpos(arm_jaw_b) == -stow_pose()[5]`;
    - `test_arm_joints_use_the_servo_model` takes the fixture and expects `servo_armature / 2` on `arm_gripper`.
  - `test_arm_model.py::test_jaw_b_follows_the_gripper_in_the_sim`: from `Simulation()`, with the gripper target at
    0.5 rad, after 1 s, |qpos(jaw_b) + qpos(gripper)| ≤ 1e-3 rad.
  - `test_urdf.py`:
    - `test_mimic_joint_in_the_urdf(tmp_path)`, with `so101.assets_present` → False and `urdf_text()` written to
      `tmp_path`:
      - the `arm_jaw_b` joint has `<mimic joint="arm_gripper" multiplier="-1" offset="0"/>`;
      - MuJoCo compiles it with one `mjEQ_JOINT`;
      - `write_mjcf` adds the (`arm_moving_jaw_so101_v1`, `arm_jaw_b`) exclude.
    - `test_self_contacts_set_the_mimic_joint(monkeypatch)`: `mujoco.mj_forward` is wrapped to record the data's
      `arm_jaw_b` qpos before calling the real one. After `self_contacts(model, None, arm_deg)` the recorded value is
      −`arm_deg[5]` in radians.
- [ ] **Step 2: Run them.** `python -m pytest tests/test_arm_kinematics.py tests/cad/test_arm_screen.py
  tests/cad/test_arm.py tests/test_arm_model.py tests/cad/test_urdf.py tests/cad/test_so101.py -v`. The new tests fail.
- [ ] **Step 3: Implement.** `grep -rn "_chain()" cad hexapod tests` lists every unpacking site; each takes the
  4-tuple.
- [ ] **Step 4: Run the tests.** Same command; everything passes but the Task-8 tests. Then `python -m pytest -q`:
  the failures are exactly the Task-8 list.
- [ ] **Step 5: Commit:**

```bash
git add cad/so101.py hexapod/arm.py cad/arm_screen.py cad/arm.py hexapod/model_builder.py cad/urdf.py tests/conftest.py tests/test_arm_kinematics.py tests/cad/test_arm_screen.py tests/cad/test_arm.py tests/test_arm_model.py tests/cad/test_urdf.py tests/cad/test_so101.py
git commit -m "feat(arm): mimic joints through the kinematics, screens, sim and URDF (G9)"
```

---

### Task G10: The switch to twin jaws (spec G8, G9)

**Files:**
- Modify:
  - `cad/so101.py`, `cad/params.py`, `cad/arm.py`, `cad/finray_fit.py`;
  - `hexapod/arm.py`, `hexapod/model_builder.py`;
  - `cad/urdf.py`, `cad/build.py`, `cad/mass_report.py`, `cad/checks.py`;
  - `cad/out/mass_properties.json`.
- Delete: `tests/conftest.py` (the stand-in is now real).
- Test: `tests/cad/test_so101.py`, `tests/cad/test_finray.py`, `tests/cad/test_arm.py`, `tests/cad/test_twin_jaw.py`,
  `tests/test_arm_kinematics.py`, `tests/test_arm_model.py`, `tests/test_arm_specs.py`, `tests/cad/test_urdf.py`,
  `tests/cad/test_build.py`, `tests/cad/test_mass_report.py`, `tests/arm_meshes.py`

**Interfaces:**
- `so101.links()`:
  - "gripper", "moving_jaw_so101_v1" and the new `jaw_b_link(...)` carry `twin_meshes()`;
  - their inertials are `TWIN_INERTIALS`;
  - the gripper joint's range is `TWIN_GRIPPER_RANGE_DEG`;
  - `jaw_b` is listed last.
- `so101.site("gripperframe")` is at `TWIN_TOOL_POS`.
- `so101.assets_missing()` names `TWIN_FETCH` for missing `TWIN_MESHES`, `finray.FETCH` for a missing blade, and
  `FETCH` for the rest.
- `params`:
  - `ARM_COLLISION = {..., **TWIN_COLLISION}`;
  - `ARM_STOW_DEG[-1] = TWIN_GRIPPER_RANGE_DEG[0]`; the other five wait for Task 8;
  - `FINRAY_GRIPPER_RANGE_DEG`, `FINRAY_INERTIALS` and `FINRAY_TOOL_POS` are deleted.
- `cad.arm`:
  - `mesh_solid` builds `TWIN_MESHES` from `cad.parts.<name>.build().solid`;
  - `_placements` takes them;
  - `JAW_MESHES = ("gripper_jaw_a", "gripper_jaw_b", "finray_blade")`;
  - `held_item_point(q)` is the tool point.
- `hexapod.arm`:
  - `GRASP_OFFSET = 0.0`;
  - `grasp_ik(centre, q0=None, side=None)`;
  - `PickScript` loses `_jaw_clearance` and `_clear`, and `_move_to`, `_correct` and `_solve` lose `clear` (R12);
  - `PICK_OPEN = math.radians(<deg>)`, a literal measured by `twin_jaw.pick_open_deg()` (hexapod doesn't import
    build123d), with its comment's numbers redone;
  - the module docstring is updated.
- `model_builder`: the `arm_grasp` site sits at the tool point.
- `cad.finray_fit` keeps:
  - the 3MF measurement: `bores` … `plate_poses`, `_MATERIAL`, `_density_kg_m3` and `part_masses_g`;
  - the generic geometry: `mesh_distance` and its helpers, `_mesh_of`, `_apply`, `_clip_z`, `_box`, `crest_line`;
  - the constants `twin_jaw` imports.
- `cad.finray_fit` deletes everything that reads the Fin-Ray jaws' places on `links()`: `MOVING`, `FIXED`, `_parts`,
  `_placed`, `plate_gap_mm`, `moving_jaw_clash`, `gripper_range_deg`, `_tip_point`, `so101_link`, `jaw_gaps_mm`,
  `pick_open_deg`, `_link_points`, `_finger`, `fit_collision`, `_site_axes`, `tool_pos_mm`, `tip_clearance_mm`,
  `_LINK_JAW`, `link_inertials`. Any helper (`_box_corners`, `_mesh_of_points`) that nothing uses after that goes
  too.

- [ ] **Step 1: Update and retire the tests.** Each change carries its reason.
  - **Retired:**
    - `test_finray.py`: `test_tool_point_is_measured`, `test_finger_box_faces_lie_on_the_crests`,
      `test_collision_fit_is_params` and `test_link_inertials_are_params`. `test_twin_jaw.py`'s tests of the same
      names replace them.
    - `test_finray.py::test_tool_point_on_the_fixed_finger_box`: there's no fixed finger. Replaced by
      `test_tool_point_on_the_mirror_plane`.
    - `test_finray.py::test_tips_clear_the_ground`: G11 adds the twin one.
    - `test_arm.py::test_gripper_range_is_measured`: G6 has it.
    - `test_arm.py::test_moving_jaw_stays_clear_down_to_the_closed_end`: replaced by
      `test_jaws_stay_clear_over_the_range`.
    - `test_twin_jaw.py::test_twin_boxes_cover_the_meshes`: `test_collision_primitives_cover_the_meshes` covers them
      now.
    - `tests/conftest.py`: G9's tests drop the fixture and test the real `jaw_b`.
  - **Updated, in `test_so101.py`:**
    - `test_gripper_meshes_are_twin`: the three links' meshes `== so101.twin_meshes()`, and no stock jaw or Fin-Ray
      jaw is on any link.
    - `test_plate_mesh_poses_compose`: over the three links with `TWIN_PLATE_POSES`.
    - `test_gripper_links_carry_the_twin_mass`: `TWIN_INERTIALS`.
    - `test_assets_present_needs_the_gripper_meshes`: `TWIN_FETCH` is named exactly when a `gripper_*.stl` is missing.
    - `test_arm_mass_above_the_base`: `TWIN_INERTIALS` in place of the official 87 g and 12 g.
    - `test_shoulder_carries_the_sts3250`: `jaw_b` is left out of the comparison with the XML; the range is
      `TWIN_GRIPPER_RANGE_DEG`.
    - `test_links_in_official_order_base_first`: `+ ["jaw_b"]`, with parent "gripper".
    - `test_parses_without_assets`: 8 links, and `TWIN_FETCH` in `assets_missing()`.
    - `test_every_mesh_has_a_step`: the meshes are the STEP meshes minus the stock jaws, plus the waveshare plate,
      `{"finray_blade"}` and `TWIN_MESHES`.
    - `test_tool_site`: `TWIN_TOOL_POS`.
    - `test_fk_matches_mujoco`: the official links only.
  - **Updated, in `test_arm.py`:**
    - `test_closed_end_of_the_gripper_range`: `twin_jaw.finger_gap_mm` and `TWIN_GRIPPER_RANGE_DEG`.
    - `test_link_solids_carry_the_twin_parts`:
      - "gripper": `sts3215_03a_v1`, `gripper_palm`;
      - "moving_jaw_so101_v1": `gripper_jaw_a`, `finray_blade`, `finray_blade_2`;
      - "jaw_b": `gripper_jaw_b`, `finray_blade`, `finray_blade_2`.
    - `test_pick_report_sees_the_ground`: the jaws' mesh names.
    - `test_held_item_centre_is_the_tool_point`: `held_item_point(q) == tool[:3, 3]`.
  - **Updated, in `test_arm_kinematics.py`:**
    - `_reference_model` substitutes `TWIN_INERTIALS`;
    - `_mesh_files` (in `tests/arm_meshes.py`) adds `TWIN_MESHES`;
    - `test_approach_axis_runs_out_of_the_jaws` takes `hand = ("gripper", "moving_jaw_so101_v1", "jaw_b")`.
  - **Updated, in `test_arm_model.py`:**
    - `FOLDED_DEG` uses `TWIN_GRIPPER_RANGE_DEG[0]`;
    - `test_model_builds_without_gripper_meshes`: only the official STLs are copied (no `finray_*`, no `gripper_*`),
      and the three gripper links are drawn as `ARM_COLLISION` boxes in group 0;
    - `test_grasp_site_is_the_held_items_centre`: `arm_grasp` is at `arm_tool`, to 1e-9;
    - `test_pick_open_clears_the_item`: `twin_jaw.pick_open_deg()`.
  - **Updated, in `test_arm_specs.py`:**
    - `JAWS = ("arm_moving_jaw_so101_v1", "arm_jaw_b")`: the palm isn't a finger;
    - `_hold_item_at_grasp` also sets `arm_jaw_b` from `harm.mimic_angles(q)`;
    - `test_grasp_ik_puts_the_grasp_point_on_the_centre`: the tool point on the centre.
  - **Updated, elsewhere:**
    - `test_urdf.py`: `FOLDED_DEG` uses `TWIN_GRIPPER_RANGE_DEG[0]`.
    - `test_build.py::test_so101_status_follows_the_files`:
      - "official" is the names minus `FINRAY_MESHES` and `TWIN_MESHES`;
      - `TWIN_FETCH` is in the text iff meshes != "all";
      - the text names the twin-jaw gripper.
    - `test_mass_report.py`: "TWIN_INERTIALS" in place of "FINRAY_INERTIALS".
  - **New, in `test_twin_jaw.py`:**
    - `@needs_all test_jaw_frames_are_the_fk`: for deg in (closed, 0, 50), with gripper = radians(deg) and the other
      joints 0, `inv(frames["gripper"]) @ frames[link] * 1000` equals `jaw_frames(deg)[link]` for both jaw links, to
      1e-9.
- [ ] **Step 2: Run them.** `python -m pytest tests/cad/test_so101.py tests/cad/test_arm.py tests/test_arm_model.py -q`
  fails on the old links.
- [ ] **Step 3: Implement** the switch.
  - Measure `PICK_OPEN` with `python -c` (PYTHONPATH=.).
  - Rewrite the docstrings and comments that describe the fixed finger: `hexapod/arm.py`'s module docstring and
    `GRASP_OFFSET`, `cad/urdf.py`'s, `cad/arm.py`'s `held_item_point`, the `arm_grasp` comment in `model_builder`, and
    `checks.arm_pick_checks`.
  - Regenerate `mass_properties.json` and run `python -m cad.twin_jaw`.
- [ ] **Step 4: Run the suite.** `python -m pytest -q`: the failures are the Task-8 list.
  - A pick test in `tests/test_arm_specs.py` may also fail on the fingertips' height, which depends on
    `FINRAY_GRIP_DEPTH`, re-measured in G11. Record its phase and contact for G11.
  - Every other test passes.
- [ ] **Step 5: Commit:**

```bash
git add cad/so101.py cad/params.py cad/arm.py cad/finray_fit.py hexapod/arm.py hexapod/model_builder.py cad/urdf.py cad/build.py cad/mass_report.py cad/checks.py cad/out/mass_properties.json tests/cad/test_so101.py tests/cad/test_finray.py tests/cad/test_arm.py tests/cad/test_twin_jaw.py tests/test_arm_kinematics.py tests/test_arm_model.py tests/test_arm_specs.py tests/cad/test_urdf.py tests/cad/test_build.py tests/cad/test_mass_report.py tests/arm_meshes.py
git rm tests/conftest.py
git commit -m "feat(arm): the arm carries the twin-jaw gripper: palm, jaw A, jaw B on a mimic joint (G8, G9)"
```

---

### Task G11: The tool depth, the pick, and both jaws in the sim (spec G5, G8)

**Files:**
- Modify: `cad/twin_jaw.py`, `cad/params.py`, `hexapod/arm.py`, `cad/out/mass_properties.json`
- Test: `tests/cad/test_twin_jaw.py`, `tests/test_arm_model.py`, `tests/test_arm_specs.py`

**Interfaces:**
- Produces `twin_jaw.tip_clearance_mm() -> float`: `finray_fit.tip_clearance_mm`'s rule (F4) over both fingers.
  - It takes the lowest point of the blades and of each jaw link's finger box (`ARM_COLLISION[link][-1]`) over
    `cad.arm.pick_poses()`, at the poses' gripper 0 (R13), plus `WALK_HEIGHT`.
  - It first clears the caches `cad.arm._pick_poses`, `hexapod.arm._site`, `_chain` and `_subtrees`.
- Re-measured, in this order:
  - `params.FINRAY_GRIP_DEPTH` (Newton: depth += (clearance − `ARM_TIP_CLEAR`) / cos(`IK_LEAN_DEG`), until within
    0.1);
  - `params.TWIN_TOOL_POS = tool_pos_mm(FINRAY_GRIP_DEPTH)`;
  - `hexapod.arm.PICK_OPEN`, the literal, from `pick_open_deg()`.
- Comments re-measured in `hexapod/arm.py`:
  - `IK_DOWN_WEIGHT` and `IK_ROLL_WEIGHT`: the tool point's distance from the roll axis, `hypot(TWIN_TOOL_POS[0],
    TWIN_TOOL_POS[1])` mm (it was 14.1), and `grasp_ik`'s worst error over `pick_targets()`;
  - `PICK_ABOVE`: both fingers' reach past the tool point at `PICK_OPEN`, for the blades (`gripper_tris`) and their
    boxes (`TWIN_COLLISION`, placed by `jaw_frames`), and the clearance over the item's top,
    60 − `ARM_ITEM_SIZE[2]`/2 − reach.
  - The weights don't change unless `test_grasp_ik_puts_the_grasp_point_on_the_centre` fails.

- [ ] **Step 1: Write the failing tests.**
  - `test_twin_jaw.py::@needs_all test_tips_clear_the_ground`: `tip_clearance_mm() == approx(P.ARM_TIP_CLEAR,
    abs=0.1)`. The message names `FINRAY_GRIP_DEPTH`, `TWIN_TOOL_POS` and the Newton step.
  - `test_arm_model.py::test_jaws_mirror_in_the_sim`: from `Simulation()`, for gripper targets (closed end, 0,
    `PICK_OPEN`, open end), each held 1.0 s. With p the 8 corners of the ±(15, 5, 34) mm cuboid (R15), for each blade
    k, in the `arm_gripper` body's frame:
    - `T_B · pose_B[k] · F · p` lies within 0.1 mm of `M · T_A · pose_A[k] · p`;
    - the poses come from `twin_meshes()`, M is the mirror through x = `mirror_x()`, and F = diag(1, −1, 1).
  - `test_arm_specs.py::test_jaws_mirror_through_the_pick`: the same check at every control step of the scripted
    pick at `PICKS[0]`, the squeeze included.
  - `test_arm_specs.py::test_scripted_pick` gains two asserts (spec G8's acceptance):
    - the `arm_gripper` qpos stays within `joint_limits()[-1]` ± 0.5° throughout;
    - the `grasp` weld is active at every step of "lift", "hold" and "lower".
- [ ] **Step 2: Run them.** `python -m pytest tests/cad/test_twin_jaw.py::test_tips_clear_the_ground
  tests/test_arm_model.py::test_jaws_mirror_in_the_sim -v`: the first fails until the depth is re-measured.
- [ ] **Step 3: Implement** `tip_clearance_mm`.
  - Run the Newton steps, then write `FINRAY_GRIP_DEPTH`, `TWIN_TOOL_POS` and `PICK_OPEN`, each with its comment.
  - Re-measure the comments' numbers.
  - Run `python -m cad.twin_jaw` and regenerate `mass_properties.json`.
- [ ] **Step 4: Acceptance.** `python -m pytest tests/test_arm_specs.py tests/test_arm_model.py
  tests/cad/test_twin_jaw.py tests/test_arm_kinematics.py -q` passes, apart from the Task-8 test. If a scripted pick
  fails, stop and report its phase, contacts and miss.
- [ ] **Step 5: Commit:**

```bash
git add cad/twin_jaw.py cad/params.py hexapod/arm.py cad/out/mass_properties.json tests/cad/test_twin_jaw.py tests/test_arm_model.py tests/test_arm_specs.py
git commit -m "feat(arm): twin-jaw tool depth and pick opening re-measured; both jaws mirror through the pick (G5, G8)"
```

---

### Task G12: The gripper's checks rows and its mass line (spec G6, G7, G10)

**Files:**
- Modify: `cad/checks.py`, `cad/mass_report.py`; Test: `tests/cad/test_twin_jaw.py`, `tests/cad/test_mass_report.py`

**Interfaces:**
- Produces, in `cad/checks.py`. Every row is read from params and `twin_jaw`'s functions without files, so it is there
  on a fresh clone.
  - `GRIPPER_HOLD_ROW = "gripper hold: friction margin on the 150 g item (G6)"`. Hard; ok iff `hold_margin() >=
    TWIN_HOLD_MARGIN`. The value gives the margin, μ, the torque cap, `TWIN_HOLD_LEVER` and the item.
  - `GRIPPER_TEETH_ROW = "gripper teeth: Lewis stress at the servo's full stall (G6, D2)"`. Hard; ok iff the stress
    at `teeth_torque_nm()` is ≤ `PETG_YIELD_MPA`. The value gives:
    - module, teeth, face, shift and `TWIN_PITCH_R`;
    - the mirror plane's offset from the twist axis (spec G2);
    - "both jaws bearing (half each): <σ> MPa".
  - `GRIPPER_RANGE_ROW = "gripper range (G5)"`. Reported, always ok: `TWIN_GRIPPER_RANGE_DEG` and `PICK_OPEN`.
  - `GRIPPER_MASS_ROW = "gripper mass vs the 114.6 g it replaces (G7)"`. Reported; ok iff `gripper_mass_g() <=
    TWIN_MASS_TARGET_G`. The value gives the total and its parts.
  - `gripper_checks() -> list[CheckResult]`, appended to `CHECKS` after `arm_pick_checks`.
- `cad/mass_report.py` adds the sentence: "The gripper: {gripper_mass_g():.1f} g (palm, jaws, blades, screws, pin
  stack) against the {TWIN_MASS_TARGET_G:g} g of the Fin-Ray parts it replaces (spec G7)."

- [ ] **Step 1: Write the failing tests.**
  - `test_twin_jaw.py::test_gripper_rows`:
    - the four names;
    - hold and teeth are hard; range and mass are not;
    - hold and teeth are ok.
  - `test_twin_jaw.py::test_teeth_row_reports_the_share`: the row's value contains `f"{tooth_stress_mpa(...,
    jaw_b_torque_nm()):.1f}"`, and that stress is half the full-stall one.
  - `test_mass_report.py::test_gripper_mass_line`: the markdown holds the sentence with `gripper_mass_g()` and 114.6.
- [ ] **Step 2: Run them.** `python -m pytest tests/cad/test_twin_jaw.py tests/cad/test_mass_report.py -v` fails.
- [ ] **Step 3: Implement.** Update `checks.py`'s "What run_all gathers" docstring, and regenerate
  `mass_properties.json` if the report changed.
- [ ] **Step 4: Run the tests.** Same command; passes. `python -m pytest tests/cad/test_assembly.py -q` fails only
  `test_run_all` (Task 8's), and none of the new rows is among its hard failures.
- [ ] **Step 5: Commit:**

```bash
git add cad/checks.py cad/mass_report.py cad/out/mass_properties.json tests/cad/test_twin_jaw.py tests/cad/test_mass_report.py
git commit -m "feat(arm): twin-jaw checks rows (hold, teeth, range, mass) and the mass report's gripper line (G6, G7, G10)"
```

---

### Task G13: Hand-over to the camera plan

- [ ] **Step 1: The whole suite.** Run `python -m pytest -q`. The failures are exactly the Task-8 list. Any other
  failure is this plan's to fix before going on.
- [ ] **Step 2: The camera plan's preconditions** (its Task C0, Step 1):
  - `cad/parts/gripper_palm.py`, `gripper_jaw_a.py`, `gripper_jaw_b.py` and `cad/twin_jaw.py` exist;
  - `so101.links()` has `jaw_b`;
  - `hexapod.arm.GRASP_OFFSET == 0`;
  - `git status` is clean.
- [ ] **Step 3: Report to the controller** (no commit):
  - `TWIN_PITCH_R` and the mirror plane's offset;
  - module, teeth, face and shift; the teeth stress at the share and at full stall;
  - the hold margin;
  - `TWIN_GRIPPER_RANGE_DEG` and what stops each end;
  - `PICK_OPEN`, `FINRAY_GRIP_DEPTH`, `TWIN_TOOL_POS`, and its distance from the roll axis;
  - the part masses, `gripper_mass_g()` against 114.6 g;
  - where the band took the palm's −y wall (R1);
  - each "(my call)" and R1–R15 for Fin-Ray Task 9's decisions doc.
- [ ] **Step 4: Next.** The camera plan's Task C0 starts next.
