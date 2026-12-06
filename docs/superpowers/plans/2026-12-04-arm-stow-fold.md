# Arm: the stowed fold (forearm on a rest, gripper and camera forward) — Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Re-find `ARM_STOW_DEG` as the SO-101 fold. The forearm sits on a printed TPU rest pad, and the gripper and its
wrist camera point forward and down. The pose meets the fold design's six rules. The sim walks with the arm seated on
its rest, every arm servo limited to its stow cap.

**Architecture:**
- **S1** retires D4: the arm's lidar-shadow code, rows and tests go.
- **A new module, `cad/arm_rest.py`** (numpy, scipy, build123d), owns the rest:
  - where the folding forearm meets the arm;
  - the pad's contact and the seat;
  - the rest's lever arms and the rule-5 statics (`rest_hold`);
  - `python -m cad.arm_rest`, which writes the pad's STL.
- **The pad** is a printed part, `cad/parts/arm_rest_pad.py`, built in its link's frame.
  - `cad/so101.py` puts its mesh and mass on that link.
  - `ARM_COLLISION` gets its box, so the sim, the screen and the URDF pick it up.
- **`cad/arm.py`'s stow section** takes the new rules: the box with the gripper's reach, pointing forward, and the
  torque with the rest.
  - It ranks by the camera's pitch nearest `ARM_STOW_LOOK_DEG`, then the CoM.
  - It reports the weight gap.
  - `cad/arm_screen.py` gets the vectorised lever and pitch.
- **The sim:**
  - `Simulation.set_arm_torque_limits`, with the stow caps on at reset;
  - the rest's two contact geoms, their pair, and `rest_force()`;
  - `PickScript` unfolds elbow-first;
  - D7's two walking runs.

**Tech Stack:** Python 3.13, build123d 0.13, MuJoCo 4.0.1, numpy, scipy, pytest.

**Spec:** `docs/superpowers/specs/2026-12-04-arm-stow-fold-design.md`: rules 1–6, the search and its ranking, the rest,
commanding the stow, and the gripper's weight. It amends:
- D4, D5 and D7 of `docs/superpowers/specs/2026-12-02-so101-arm-design.md`;
- C4 and C6 of `docs/superpowers/specs/2026-12-03-arm-wrist-camera-design.md`.

Read all three.

**Order of work on `arm-finray`:**
1. The twin-jaw plan (G1–G13).
2. The camera plan (C0–C10).
3. This plan (S0–S8).
4. Fin-Ray Tasks 8–10 (`docs/superpowers/plans/2026-12-03-arm-finray-gripper.md`). This plan replaces Task 8's Step 2
   (the stow).

**What Fin-Ray Tasks 8–10 must also do.** These are additions; don't rewrite those tasks.
- **Task 8:**
  - Step 2 is done here. If a stow row fails, stop and report; don't re-run `stow_search`.
  - The pick re-measures have no lidar shadows (D4 is retired, S1).
  - The pick starts and ends at the fold, elbow-first (S7).
- **Task 9:**
  - BOM: the `arm_rest_pad` printed row (TPU, one) and its bond (S2's choice).
  - The decisions doc gets:
    - this plan's rulings (SR1–SR10);
    - every "(my call)" in the fold spec;
    - S8's numbers: the seat, the reach, the camera's pitch and the weight gap.
- **Task 10:**
  - On the rebase, keep both sides' `ARM_REST_*` and `ARM_STOW_*` constants.
  - The lidar-removal branch (`refs/heads/claude/wizardly-williams-886df8`) may have merged into `main` by then. If
    so, the mast is no longer an obstacle (rule 1). Re-run `python -c "from cad import arm; print(arm.stow_search())"`.
    If it gives another pose, set `ARM_STOW_DEG` and re-run S5's and S6's tests.

**Rulings.** These are this plan's calls (spec "Left to the builder"). Fin-Ray Task 9 records them.
- **SR1.** The pad goes on the upper arm (`ARM_REST_LINK = "upper_arm"`), under the forearm's wrist-servo holder.
  - Measured on the STEP solids by the controller on 2026-12-04 (pan 0, wrist 4, roll 0, tessellated):
    - closing the elbow, the forearm's `motor_holder_so101_wrist_v1` meets the upper arm's `upper_arm_so101_v1` at
      about 92°, on both of its side walls (y ≈ ±21): 1.48 mm at 90°, 0.22 at 92°;
    - the shoulder's lift servo comes as close: 0.12 to 0.17 at 92°, depending on the lift;
    - the same at lift −70, −80 and −90.
  - The upper arm is the forearm's parent, so the seat on it does not change with the lift, and it matches the
    SO-101 rest photo. A 4 mm pad moves the seat to about 88°, where the shoulder's servo is about 5–6 mm off
    (−70 to −90).
  - The pad is bonded, not clipped: its back face is the official part's own surface, cut from a block. A clip around
    an official part would need room the fold doesn't have. It may bridge both side walls as one part.
- **SR2.** `ARM_REST_PAD_T = 4.0` mm, over `MIN_WALL` (3.0) so the TPU gives a little under walking bounces. It prints
  in the `"foot"` class, the TPU foot caps'.
- **SR3.** The search's wrist flex steps 1° (`STOW_FLEX_STEP_DEG`), so the camera's pitch can land within 0.5° of
  15°. The lift keeps `STOW_STEP_DEG` (5°) and the rolls keep `STOW_ROLLS_DEG`. The elbow is the seat.
  - `STOW_ROLLS_DEG` is (−90, 0, 90), so it holds ±90°: the rolls at which the camera, with its right-angle plug,
    keeps D5's |y| band (the camera plan's ruling P14). It must keep them.
- **SR4.** Rule 5's "some F" is a 1-D interval: for each joint, the forces that keep it within its cap.
  - The pose passes if the intersection with F ≥ 0 is not empty, and the elbow's gravity pushes into the rest by
    `ARM_STOW_SEAT_MIN_NM` or more.
  - The rows report each servo at `F_seat`: the force with the elbow servo holding nothing, as commanded.
- **SR5.** The weight gap is in grams off at the tool point: a negative `item_kg` in `holding_torques`. That is the
  spec's "mid-jaw" figure.
  - "The best 15° pose" is the screen pose that passes every exact rule but rule 5 and needs the least, among those
    within `STOW_FLEX_STEP_DEG / 2` of `ARM_STOW_LOOK_DEG`.
- **SR6.** The sim starts stowed, so `reset()` sets the stow caps. Before the pick leaves the stow it restores the
  full limits, and it sets the caps again after its last settle.
- **SR7.** The unfold waypoint is the stow with the elbow `PICK_UNFOLD_DEG = 30.0` open off the seat.
  - Leaving: stow, then the waypoint, then "above".
  - Returning: "above", then the waypoint, then stow.
- **SR8.** The sim's rest is two contact-only geoms that meet exactly at `ARM_REST_SEAT_DEG`, plus one explicit
  pair. The covering boxes would meet early: the forearm's `ARM_COLLISION` boxes stand up to several mm proud of its
  solids. A servo commanded at the CAD seat would then press into the boxes at most of its stiffness (about
  0.59 N·m/°).
  - `arm_rest_face` is a thin box on the upper arm whose face is the pad's contact plane.
  - `arm_rest_seat` is a 5 mm sphere on the forearm, touching that plane at the seat.
  - Both are contype 0 and conaffinity 0, so they touch nothing else.
  - The pad's `ARM_COLLISION` box still collides with everything that doesn't share a joint with the upper arm.
  - "Touch only the rest" is checked per geom (`contacts(..., skip_rest=True)` leaves out that pair). "Seated" is
    `rest_force() > 0`: the pair's summed normal force.
- **SR9.** The forearm and the upper arm share the elbow joint, so their solids aren't held to each other (D5, as in
  the sim). Rule 1 needs one more check, the **fold clearance**: at the stow, the forearm's solids against the upper
  arm's solids. The shoulder is already held to the forearm, since they don't share a joint.
  - Two kinds of pair are left out:
    - the pad;
    - the **joint pairs**: the solid pairs under 1 mm apart with the elbow at 0°, which meet at the elbow itself.
      Measured: one, the forearm's `under_arm_so101_v1` against the upper arm's `sts3215_03a_v1`.
  - The rest must be `ARM_STOW_CLEAR` apart, so the forearm lies on the pad and on nothing else.
  - The nearest such pair today, `under_arm_so101_v1` against `upper_arm_so101_v1` by the elbow, stays 3.58–3.71 mm
    from 70° to 88°. It passes, but with little room.
- **SR10 (2026-12-05; the camera ledger's ruling P13, the camera spec's M7).** The stowed gripper is fully open, so
  the fingers leave the camera's view: at the camera's first 55 mm stand-off they covered 17.9% of the colour frame
  closed and 1.3% fully open (96°). At 65 mm (ruling P17, the camera spec's M8), fully open, the colour frame is clear
  of the gripper and the wrist.
  - `cad.arm.open_gripper_deg()`: the gripper range's open end, rounded into the range to 0.1° (as
    `closed_gripper_deg()` rounds the closed end).
  - `cad.arm.stow_gripper_degs()` = (`open_gripper_deg()`, `closed_gripper_deg()`), in that order.
  - The screen holds both openings, the open poses ranked first. So the search takes an open pose if any passes,
    even one further from 15° than a passing closed pose, and falls back to closed only when every open pose breaks
    a rule.
  - The forward row and S8's report say which opening the stow took.
  - The pick's approach opening, `hexapod.arm.PICK_OPEN` (25°), is unchanged.

## Global Constraints

- **Git:**
  - Branch `arm-finray`, in its worktree `.superpowers/worktrees/arm-finray`. Nothing is pushed or merged.
  - Stage by explicit path, never `git add -A` or `git add .`. Commit with `git commit -- <paths>`. Never commit
    `reminder notes.txt`.
  - Every commit message ends with `Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>`.
- **Never committed:**
  - the Fin-Ray 3MF, or anything cut from it (`finray_*.stl`);
  - the fetched SO-101 STEPs and meshes (`cad/vendor/so101/step/`, `cad/vendor/so101/assets/`);
  - the camera STEP, or anything made from it;
  - the generated `gripper_*.stl` and `arm_rest_pad.stl` (in `cad/vendor/so101/assets/`, gitignored).
- **No vendor downloads** without the user's yes. Everything needed is already in the worktree.
- **`cad/params.py`:**
  - stdlib only;
  - every number named, with a comment; measured ones marked "measured", with the function that measures them and the
    test that re-measures them;
  - after every edit, regenerate `cad/out/mass_properties.json` and commit it in the same task:
    `PYTHONPATH=. python -c "from cad.build import write_mass_report; write_mass_report()"`.
- **Stdlib-only modules:** `cad/so101.py` and `cad/finray.py`.
- **Units:**
  - `params.py`: mm, deg, g;
  - `so101`, MuJoCo and the STLs: m, rad, kg;
  - build123d: mm;
  - quaternions are (w, x, y, z).
  - Pitch is degrees below horizontal (down positive).
- **The spec's values, verbatim:**
  - `ARM_STOW_LOOK_DEG = 15.0`: down, on the camera's optical axis (C8's `look_axis`).
  - `ARM_STOW_FRONT_REACH = 80.0` mm past `stow_front_x()`. It applies only to the gripper link and what rides on it
    (jaws, blades, camera, bracket). Every other part stays at x ≤ `stow_front_x()`.
  - `ARM_STOW_SEAT_MIN_NM = 0.05`.
  - The gripper's approach axis lies within 15° of +x in plan view and points down, at any pitch.
  - The seat is ≤ the elbow's official upper limit (96.8°).
  - The stowed gripper is fully open, closed only if no open pose passes (rule 1, amended 2026-12-05; SR10).
  - The pad is TPU, at least `MIN_WALL` thick, and no official part is cut, drilled or reprinted.
  - Unchanged: `ARM_STOW_CLEAR` 3.0, `ARM_STOW_HALF_Y` 60, `ARM_STOW_TORQUE_FRAC` 0.25, and C4's look-ahead.
  - The camera keeps within `ARM_STOW_HALF_Y` only with its right-angle plug (ruling P14) and the wrist rolled near
    ±90°. Measured at the fold, it reaches 48.3–48.7 mm at ±90°; at roll 0 it lies past the band. That was at the
    camera's 55 mm stand-off; at 65 mm (ruling P17) the best is 44.9 mm too.
- **The walking checks (rule 6):** the tripod gait at its top speed.
  - The demand run uses full limits: every arm joint within 5° of the stow; contacts only on the pad; seated in ≥ 95 %
    of control steps after the first 1 s; each arm servo's mean |torque| ≤ its stow cap.
  - The stowed-limits run uses the stow caps: within 1°; seated as above.
- **Hard stops:**
  - Never relax the pick zone, `ARM_ITEM_MASS_G` (150 g), the torque caps, or the fold spec's rules.
  - If `stow_search` finds nothing, stop and report the closest pose and its numbers.
  - If a walking run fails, stop and report its numbers.
- **The lidar mast stays an obstacle** (rule 1). The lidar-removal branch is unmerged. Leave `LIDAR_SCAN_Z`, `LIDAR_XY`
  and `cad/parts/lidar_mast.py` alone.
- **Failures owned by Fin-Ray Task 8.** These stay failing after this plan:
  - `tests/cad/test_arm.py::test_grip_stresses_within_the_in_layer_yield`;
  - `tests/test_arm_kinematics.py::test_150g_within_sustained_over_the_zone`;
  - `test_arm_rows` and `tests/cad/test_assembly.py::test_run_all`, only for pick rows.

  This plan owns every stow failure the camera plan left: `test_stow_is_the_search_result`,
  `test_stow_holding_torque`, `test_stow_screen_keeps_the_stow`, and the stow and look rows.

## Review Focus

1. **A seat commanded a little past the real contact,** say a pad printed 0.5 mm thick or a seat measured off. The
   elbow pushes into the rest, but with the stow caps on it never holds more than its cap, and the other joints stay
   within 1°. Test: S6 `test_seat_pressed_stays_within_the_cap`.
2. **Leaving the stow toward a pick.** The path from the stow through the unfold waypoint to "above" must clear the
   body, the Jetson and the legs. The sim leaves the torso out of contacts, so the sim alone can't show this. Test: S7
   `test_unfold_path_clears_the_robot`.
3. **A fresh clone without the STEPs or the pad's STL.**
   - The sim builds with boxes, the pad's box and the rest's two contact geoms included.
   - `rest_hold` and the torque row work, since they need only `ARM_REST_CONTACT`.
   - The clearance, box and forward rows fail, naming the fetch.

   Tests: S3 `test_rest_hold_needs_no_steps`, S6 `test_model_without_meshes_keeps_the_rest_pair`.
4. **A heavier gripper later,** for instance a bigger bracket. The search must fall back to the passing pose nearest
   15° and report a weight gap above 0, not raise. Test: S5 `test_search_falls_back_and_reports_the_gap`.
5. **The camera rides raised on the gripper's +y face, up to the wrist-flex axis's height** (the camera spec's C2,
   2026-12-05). So the wrist rolled ±90° can put it beside the forearm or the pad. The camera's box is held to both by
   `ARM_STOW_CLEAR`, since neither shares a joint with the gripper. Test: S4 `test_camera_box_counts_against_the_rest`.
6. **The open jaws in the stow** (SR10). Fully open, the fingers stand wider across the gripper's x than closed, so
   they may break the box or a clearance that the closed jaws keep. The search must then fall back to closed and say
   so, not raise. Test: S5 `test_search_falls_back_to_the_closed_gripper`.

---

### Task S0: Workspace and baseline

- [ ] **Step 1: Check the camera plan is done.**
  - Its C10 report is in the ledger, and the worktree has no uncommitted changes.
  - These exist: `cad/wrist_camera.py`, `P.CAMERA_COLLISION`, `cad.arm.look_axis`, `cad.arm.look_ahead_ok`.
  - `stow_passes` calls `look_ahead_ok`.
  - `so101.links()`' `gripper` link carries `gemini_336`.
  - If any of this is missing, stop and report.
- [ ] **Step 2: Baseline.** Run `PYTHONPATH=. python -m pytest -q` in the background; it takes about 25 minutes.
  - The failures are exactly C10's list.
  - Write them down for Task S8.
- [ ] **Step 3: Note the facts later tasks use:**
  - `np.degrees(hexapod.arm.joint_limits()[2])`, the elbow's range (upper end 96.8 expected);
  - the lidar mast's item name in `cad.checks._body_items()`.
- [ ] **Step 4:** Nothing to commit.

---

### Task S1: Retire D4, the arm's lidar shadow (spec "The search and its ranking")

**Files:**
- Modify:
  - `cad/arm.py`:
    - delete `STOW_SHADOW_TOL_DEG`, `_link_shadow`, `shadow_intervals`, `lidar_shadow_deg` and `pick_shadow`;
    - delete the module docstring's D4 item;
    - `stow_search` ranks by the CoM alone until S5;
    - keep `_link_joints` (`item_torques` uses it);
    - keep `SHADOW_TESS` and `_shadow_meshes` only if C8's `_look_blockers` calls them, renamed to `MESH_TESS` and
      `_link_meshes`; otherwise delete them.
  - `cad/checks.py`: delete `ARM_STOW_SHADOW_ROW`, `PICK_SHADOW_ROW`, their rows and their docstring lines.
  - `cad/params.py`: delete `LIDAR_SHADOW_SLAB`, which nothing else reads.
- Test:
  - `tests/cad/test_arm.py`:
    - delete `test_lidar_shadow_is_the_solids_section`, `test_lidar_shadow_covers_the_shoulder`, and
      `_boolean_span` if nothing else uses it;
    - `test_arm_rows` drops both rows;
    - C8's `test_stow_search_reports_the_stance_reading` drops its `lidar_shadow_deg` monkeypatch.
  - `tests/cad/test_assembly.py`: drop the assert that the shadow rows aren't hard.

**Interfaces:**
- Produces: no `lidar shadow` row and no shadow function in `cad.arm`.

- [ ] **Step 1: Write the failing test** `tests/cad/test_arm.py::test_lidar_shadow_is_retired`:
  - none of `shadow_intervals`, `lidar_shadow_deg`, `pick_shadow` or `STOW_SHADOW_TOL_DEG` is an attribute of
    `cad.arm`;
  - neither `ARM_STOW_SHADOW_ROW` nor `PICK_SHADOW_ROW` is an attribute of `cad.checks`;
  - `LIDAR_SHADOW_SLAB` is not an attribute of `cad.params`;
  - `LIDAR_SCAN_Z` and `LIDAR_XY` still are.
- [ ] **Step 2: Run it.** `PYTHONPATH=. python -m pytest tests/cad/test_arm.py::test_lidar_shadow_is_retired -v` fails.
- [ ] **Step 3: Implement.** Delete the code, and regenerate `mass_properties.json`. `grep -rn "shadow" cad hexapod
  tests` then finds only the renamed tessellation, if it was kept.
- [ ] **Step 4: Run the tests.** Run the Step 2 command, then `PYTHONPATH=. python -m pytest tests/cad/test_arm.py
  tests/cad/test_assembly.py tests/cad/test_components.py -q`. Both fail only on S0's baseline list.
- [ ] **Step 5: Commit** `cad/arm.py`, `cad/checks.py`, `cad/params.py`, `cad/out/mass_properties.json` and the tests:
  `refactor(arm): the lidar shadow rule (D4) retired with the lidar`.

---

### Task S2: The fold's contact and the rest pad (spec "The rest")

**Files:**
- Create:
  - `cad/arm_rest.py`;
  - `cad/parts/arm_rest_pad.py`.
- Modify:
  - `cad/params.py`: `ARM_REST_LINK`, `ARM_REST_PAD_T`, `ARM_REST_BARE`, `ARM_REST_SEAT_DEG`, `ARM_REST_CONTACT`,
    `ARM_REST_INERTIAL`, `ARM_REST_COLLISION`, and `ARM_COLLISION[ARM_REST_LINK]` with the pad's box appended last;
  - `cad/so101.py`: `REST_MESHES`, `REST_FETCH`, `links()`, `assets_present()`, `assets_missing()`;
  - `cad/arm.py`: `mesh_solid` and `_placements` take `REST_MESHES`; `open_gripper_deg()` beside
    `closed_gripper_deg()` **[ruling SR10]**.
- Test:
  - `tests/cad/test_arm_rest.py` (new);
  - `tests/cad/test_so101.py`;
  - `tests/test_arm_kinematics.py`: `test_collision_primitives_per_link`'s upper arm bound goes up by one, as C6's
    gripper's did.

**Interfaces:**
- Produces, in `cad/arm_rest.py` (each needs the STEPs):
  - `joint_pairs() -> frozenset[tuple[str, str]]`: the ("lower_arm <mesh>", "upper_arm <mesh>") pairs under 1 mm
    apart with the elbow at 0° (SR9).
  - `fold_contact(pad: bool = True) -> FoldContact`, a frozen dataclass:
    - `seat_deg: float`: the elbow angle at which the forearm's solids first touch the upper arm's solids, closing
      from 0° toward the upper limit, to 0.05° (bisection). With `pad`, the pad's solid is one of the upper arm's.
    - `mesh: str`: what the forearm meets;
    - `point_mm` and `normal`: the contact point, and the unit normal out of the met part toward the forearm, in the
      upper arm's frame. They come from the closest points at `seat_deg − 0.5`.

    The joint pairs are left out. The seat doesn't depend on the other joints, since the upper arm is the forearm's
    parent.
  - `fold_clearance(q_deg) -> Gap`: the closest pair among the forearm's solids against the upper arm's at q,
    leaving out `joint_pairs()` and the pad. It uses `cad.checks`' `Gap`.
  - `pad_lift_clearance() -> float`: mm, the pad's least gap to the shoulder's solids over the lift's whole range,
    every 1°. The shoulder is the upper arm's parent, so nothing else checks this pair.

  Use `cad.checks`' sweep machinery for the distances, as `stow_report` does. If that is too slow for the bisection,
  use the solids' 0.2 mm tessellations with a `scipy.spatial.cKDTree`, as the controller's measurement did, and
  say so.
  - `write_assets() -> Path`: writes `arm_rest_pad.stl` into `so101.ASSETS_DIR`. The entry point
    `python -m cad.arm_rest` calls it.
- Produces, in `cad/parts/arm_rest_pad.py`: `build() -> BuiltPart`.
  - Name `"arm_rest_pad"`, `"TPU"`, `"foot"`, no screws or nuts.
  - It is built in `ARM_REST_LINK`'s frame: a block `ARM_REST_PAD_T` thick over `ARM_REST_BARE`'s point, minus that
    link's official solids, so its back face is the part's own surface (SR1).
  - Its outer face is normal to `ARM_REST_BARE`'s normal. It reads only params, never `fold_contact`: the seat with the
    pad is measured from the pad.
  - It covers the forearm's footprint at the seat, plus 3 mm each side.
  - Its print pose puts the outer face down.
- Produces, in `cad/params.py` (measured ones by `cad/arm_rest.py`, re-measured by `test_arm_rest.py`):
  - `ARM_REST_LINK = "upper_arm"`. **[ruling SR1]**
  - `ARM_REST_PAD_T = 4.0`. **[ruling SR2]**
  - `ARM_REST_BARE = ((x, y, z) mm, (nx, ny, nz))`: `fold_contact(pad=False)`'s point and normal, in the upper arm's
    frame. The pad is built over it.
  - `ARM_REST_SEAT_DEG`: `fold_contact().seat_deg`, with the pad in place.
  - `ARM_REST_CONTACT = ((x, y, z) mm, (nx, ny, nz))`: the pad's contact point and outward normal, in
    `ARM_REST_LINK`'s frame, with the pad in place.
  - `ARM_REST_INERTIAL = (kg, com m (3), fullinertia kg·m² (6))`, from `mass_report.solid_inertial` at
    `printed_density`.
  - `ARM_REST_COLLISION = ("box", half, centre, quat)`, fitted like the camera's `fit_collision_box`: in the pad's
    axes, centre to 0.1, half sizes up to the 0.1 that covers.
- Produces, in `cad/so101.py`:
  - `REST_MESHES = ("arm_rest_pad",)` and `REST_FETCH = "run python -m cad.arm_rest (it builds the rest pad from the
    SO-101 STEPs)"`;
  - `links()`: `ARM_REST_LINK` gets `arm_rest_pad` at the origin with the identity quat, once visual and once
    collision-class, as the camera's meshes. Its inertial is `_combine(<its inertial>, Inertial(*ARM_REST_INERTIAL))`.
  - `assets_present()` needs the pad's STL, and `assets_missing()` names `REST_FETCH`.

- [ ] **Step 1: Measure first (no pad).** Write `joint_pairs` and `fold_contact`, and print `fold_contact(pad=False)`.
  Expect SR1's numbers: `motor_holder_so101_wrist_v1` on `upper_arm_so101_v1` at about 92°. If they differ by more
  than 1°, stop and report.
- [ ] **Step 2: Write the failing tests** in `tests/cad/test_arm_rest.py`. Mark them `@needs_steps` unless noted.
  - `test_pad_is_tpu_and_thick_enough`: `build()` is valid, one solid, `"TPU"`. Its smallest thickness along the
    normal is ≥ `MIN_WALL`: ray-cast from 50 points of its outer face along −normal, and every hit lies ≥ 3.0 in.
  - `test_pad_sits_on_the_part_without_cutting_it`:
    - the pad meets each of `ARM_REST_LINK`'s official solids in ≤ 1e-3 mm³;
    - ≥ 50 % of its back face's sample points lie within 0.2 mm of the part.
  - `test_seat_is_inside_the_official_range`: `ARM_REST_SEAT_DEG ≤ 96.8`, and `ARM_REST_SEAT_DEG ==
    fold_contact().seat_deg` to 0.05. The failure message names `ARM_REST_SEAT_DEG`.
  - `test_forearm_meets_the_pad_first`:
    - `fold_contact().mesh == "arm_rest_pad"`;
    - `fold_clearance(q)` at the seat is ≥ `ARM_STOW_CLEAR`, at q = (0, −80, seat, 0, 0, `open_gripper_deg()`). This
      is rule 1's fold clearance (SR9). The gripper's opening doesn't bear on that pair; the stow tries open first
      (SR10).
  - `tests/cad/test_arm.py::test_open_gripper_deg` (no STEPs needed): `open_gripper_deg()` is the gripper joint's
    open end (`hexapod.arm.joint_limits()`) rounded down to 0.1°, inside the range, and above `closed_gripper_deg()`.
  - `test_pad_clears_the_shoulder_over_the_lift`: `pad_lift_clearance() ≥ ARM_SWEEP_CLEAR`.
  - `test_rest_contacts_are_params`: `ARM_REST_BARE` (from `fold_contact(pad=False)`) and `ARM_REST_CONTACT` (from
    `fold_contact()`), each point to 0.1 mm and normal to 1e-3. The message names the constant.
  - `test_rest_inertial_is_params` and `test_rest_box_is_params`: each to the tolerances of the camera's equivalents,
    naming the constant.
  - `test_joint_pairs`: `joint_pairs() == {("lower_arm under_arm_so101_v1", "upper_arm sts3215_03a_v1")}`.
  - `tests/cad/test_so101.py::test_rest_pad_on_its_link` (no STEPs needed):
    - the mesh is on `ARM_REST_LINK` only, once each way;
    - the link's mass is its parts' + `ARM_REST_INERTIAL[0]` to 1e-9;
    - `P.ARM_COLLISION[ARM_REST_LINK][-1] == ARM_REST_COLLISION`.
  - `tests/cad/test_so101.py::test_assets_present_needs_the_rest_pad(monkeypatch, tmp_path)`: as C5's camera test,
    for `REST_MESHES` and `REST_FETCH`.
- [ ] **Step 3: Run them.** `PYTHONPATH=. python -m pytest tests/cad/test_arm_rest.py tests/cad/test_so101.py -k "rest or pad or seat or fold or joint_pairs" -v`
  and `PYTHONPATH=. python -m pytest tests/cad/test_arm.py::test_open_gripper_deg -v` fail.
- [ ] **Step 4: Implement, then measure in this order:**
  - the pad;
  - the seat with it;
  - `ARM_REST_CONTACT`, `ARM_REST_INERTIAL`, `ARM_REST_COLLISION`.

  Run `python -m cad.arm_rest` and regenerate `mass_properties.json`. If `test_collision_primitives_cover_the_meshes`
  fails on the pad, extend its `_mesh_files()` with `REST_MESHES`.
- [ ] **Step 5: Run the tests.**
  - The Step 3 command passes.
  - `PYTHONPATH=. python -m pytest tests/cad/test_so101.py tests/test_arm_kinematics.py tests/test_arm_model.py tests/cad/test_urdf.py -q`
    fails only on S0's list.
- [ ] **Step 6: Commit** these, as `feat(arm): the TPU rest pad the folded forearm lands on`:
  - `cad/arm_rest.py`, `cad/parts/arm_rest_pad.py`;
  - `cad/params.py`, `cad/out/mass_properties.json`;
  - `cad/so101.py`, `cad/arm.py`;
  - the tests.

---

### Task S3: Holding torque with the rest (rule 5)

**Files:**
- Modify:
  - `cad/params.py`: `ARM_STOW_SEAT_MIN_NM = 0.05`;
  - `cad/arm_rest.py`: `rest_lever`, `RestHold`, `rest_hold`;
  - `cad/arm_screen.py`: `rest_levers_many`;
  - `hexapod/arm.py`: `stow_torque_limits()` and `stow_torque_fractions()`;
  - `cad/arm.py`: `sustained_torques` and `stow_torque_limits` call `hexapod.arm`'s; `stow_torque` gives way to
    `rest_hold`;
  - `cad/checks.py`: `ARM_STOW_TORQUE_ROW`'s value.
- Test: `tests/cad/test_arm_rest.py`, `tests/cad/test_arm_screen.py`, `tests/test_arm_kinematics.py`,
  `tests/cad/test_arm.py`

**Interfaces:**
- Consumes: `ARM_REST_LINK`, `ARM_REST_CONTACT`, `ARM_REST_SEAT_DEG` (S2); `hexapod.arm.link_transforms`,
  `holding_torques(q, item_kg)`.
- Produces:
  - `hexapod.arm.stow_torque_limits() -> np.ndarray`: (6,) N·m, `P.ARM_STOW_TORQUE_FRAC × sustained_fraction ×
    stall_torque` per arm servo.
  - `hexapod.arm.stow_torque_fractions() -> np.ndarray`: (6,), each cap over its servo's stall torque, the value the
    robot's torque-limit register takes.
  - `hexapod.arm.rest_points() -> RestPoints`, a frozen dataclass, in m:
    - `pad`: `ARM_REST_CONTACT`'s point, and `normal`, both in `ARM_REST_LINK`'s frame;
    - `forearm`: the same point at the seat, fixed in `lower_arm`'s frame. It is the elbow's transform at
      `ARM_REST_SEAT_DEG` applied inverse; nothing else moves it.
    - `forearm_normal`: the normal in `lower_arm`'s frame at the seat.

    S6's contact geoms use it too.
  - `cad.arm_rest.rest_lever(q_deg) -> np.ndarray`: (6,), N·m per N.
    - `a_j = n · ∂(p_forearm − p_pad)/∂q_j`, central differences (δ = 1e-6 rad).
    - The points are `rest_points()`', placed by `hexapod.arm.link_transforms`.
    - n is the normal in the torso frame at q.
    - With the pad on the forearm's parent, only the elbow's entry is non-zero.
  - `@dataclass(frozen=True) class RestHold`:
    - `gravity` (6,): `holding_torques`;
    - `lever` (6,);
    - `push_nm`: the elbow's gravity torque into the rest, `gravity[elbow] · sign(lever[elbow])`;
    - `f_seat`: N, `gravity[elbow] / lever[elbow]`;
    - `at_seat` (6,): `gravity − f_seat · lever`;
    - `f_range`: `(lo, hi)` N, or None;
    - `ok`;
    - `worst`: the joint with the largest `|at_seat| / cap`.
  - `cad.arm_rest.rest_hold(q_deg, item_kg: float = 0.0) -> RestHold` **[ruling SR4]**:
    - for each joint with `|lever| > 1e-9`, the interval `[(g − cap)/a, (g + cap)/a]`, sorted;
    - any other joint needs `|g| ≤ cap`;
    - intersect with `[0, ∞)`;
    - `ok = f_range is not None and push_nm ≥ ARM_STOW_SEAT_MIN_NM`.

    Its only inputs are the statics and `ARM_REST_CONTACT`, so it needs no STEPs.
  - `cad.arm_screen.rest_levers_many(q_rad: np.ndarray) -> np.ndarray`: (n, 6), the same lever, vectorised over
    `link_transforms_many`.
  - `stow_passes` uses `rest_hold(q).ok` in place of `stow_torque`. `stow_torque` is deleted, and its callers move to
    `rest_hold`.
  - `ARM_STOW_TORQUE_ROW` (hard) is `rest_hold(ARM_STOW_DEG).ok`. Its value gives:
    - each joint's `at_seat` against its cap;
    - `push_nm` against 0.05;
    - `f_range`.

- [ ] **Step 1: Write the failing tests:**
  - `test_arm_rest.py::test_lever_by_hand`:
    - monkeypatch `ARM_REST_CONTACT` to a point on the upper arm 100 mm from the elbow axis, with its normal against
      the forearm's closing motion there;
    - the elbow's lever is −0.1 m to 1e-6 (closing is +q, toward 96.8);
    - every other joint's is 0 to 1e-9.
  - `test_arm_kinematics.py::test_rest_points_meet_at_the_seat`: at q with the elbow at `ARM_REST_SEAT_DEG` (and
    random other joints, seed 0), the forearm point and the pad point placed in the torso frame agree to 1e-9 m.
  - `test_arm_rest.py::test_rest_hold_intervals`:
    - with `holding_torques` monkeypatched to (0, 0.30, −0.20, 0.10, 0, 0) and `rest_lever` to (0, 0, −0.1, 0, 0, 0),
      and the caps 0.613/0.243: `f_seat` 2.0, `push_nm` 0.20, `f_range` (−0.43, 4.43) ∩ [0, ∞) = (0, 4.43), ok;
    - wrist gravity 0.30 fails, `worst == "wrist_flex"`;
    - elbow gravity −0.04 (push 0.04) fails on the push.
  - `test_arm_rest.py::test_rest_hold_needs_no_steps(monkeypatch)` (Review Focus 3): with `so101.steps_present`
    False, `rest_hold(P.ARM_STOW_DEG)` returns.
  - `test_arm_screen.py::test_rest_levers_are_rest_lever`: 20 random poses (seed 0), to 1e-6.
  - `test_arm_kinematics.py::test_stow_torque_limits`: 0.25 × sustained per servo. The fractions are cap / stall; the
    STS3215's is 0.243 / 2.94 to 1e-3.
  - `test_arm.py::test_stow_holding_torque` (S0's list) becomes `rest_hold(P.ARM_STOW_DEG).ok`. It fails until S5.
  - C8's `test_stow_passes_needs_the_look_ahead` monkeypatches `rest_hold` (ok) in place of `stow_torque`.
- [ ] **Step 2: Run them.** `PYTHONPATH=. python -m pytest tests/cad/test_arm_rest.py tests/cad/test_arm_screen.py tests/test_arm_kinematics.py -k "lever or rest_hold or torque_limits or rest_points" -v`
  fails.
- [ ] **Step 3: Implement.** Add the param, and regenerate `mass_properties.json`.
- [ ] **Step 4: Run the tests.** The Step 2 command passes. `PYTHONPATH=. python -m pytest tests/cad/test_arm.py
  tests/cad/test_arm_screen.py -q` fails only on S0's list.
- [ ] **Step 5: Commit** `cad/arm_rest.py`, `cad/arm_screen.py`, `cad/arm.py`, `cad/checks.py`, `hexapod/arm.py`,
  `cad/params.py`, `cad/out/mass_properties.json` and the tests, as `feat(arm): the stow's holding torque counts the
  rest (rule 5)`.

---

### Task S4: The box, pointing forward, and touching only the rest (rules 1, 2, 4)

**Files:**
- Modify:
  - `cad/params.py`: `ARM_STOW_FRONT_REACH = 80.0`, `ARM_STOW_APPROACH_YAW_DEG = 15.0`, `ARM_STOW_LOOK_DEG = 15.0`;
  - `cad/arm.py`;
  - `cad/checks.py`: `ARM_STOW_BOX_ROW`'s value, `ARM_STOW_CLEAR_ROW`'s value and the new `ARM_STOW_FORWARD_ROW`.
- Test: `tests/cad/test_arm.py`, `tests/cad/test_arm_screen.py`

**Interfaces:**
- Produces, in `cad/arm.py`:
  - `GRIPPER_LINKS: tuple[str, ...]`: the gripper link and the links it carries, in `so101.links()` order. That is
    `("gripper", "moving_jaw_so101_v1", "jaw_b")`.
  - `stow_extents(q)`: `"max_x"` is now the foremost of the other links' solids. The new `"gripper_max_x"` is the
    foremost of `GRIPPER_LINKS`'.
  - `stow_box_problems(q)`:
    - the other links ≤ `stow_front_x()`;
    - `GRIPPER_LINKS` ≤ `stow_front_x() + ARM_STOW_FRONT_REACH`, with a problem text naming `ARM_STOW_FRONT_REACH`;
    - the top plate and |y| as before.
  - `stow_reach_mm(q) -> float`: `gripper_max_x − stow_front_x()`.
  - `approach_axis(q_deg) -> np.ndarray`: the gripper link's −z in the torso frame. That is the tool site's x axis,
    hexapod.arm's approach axis.
  - `forward_ok(axis) -> bool`: `axis[2] < 0` and `|atan2(y, x)| ≤ ARM_STOW_APPROACH_YAW_DEG`.
  - `look_pitch_deg(q_deg) -> float`: `degrees(asin(−look_axis(q)[2]))`.
  - `stow_passes(q)` checks, in order:
    1. `rest_hold(q).ok`;
    2. no box problems;
    3. `forward_ok(approach_axis(q))`;
    4. `look_ahead_ok(q)`;
    5. `fold_clearance(q).mm ≥ ARM_STOW_CLEAR` (SR9);
    6. `sweep_clears(stow_report(q, ARM_STOW_CLEAR), ARM_STOW_CLEAR)`.
  - `ARM_STOW_FORWARD_ROW = "arm stowed points forward (D5)"`: hard, at `ARM_STOW_DEG`. Its value gives the
    approach's yaw and pitch, the camera's pitch against `ARM_STOW_LOOK_DEG`, and the gripper's opening: "gripper
    open" when `ARM_STOW_DEG`'s last entry is `open_gripper_deg()`, else "gripper closed (no open pose passes)"
    **[ruling SR10]**.
  - `ARM_STOW_CLEAR_ROW`'s value adds `fold_clearance`'s closest pair, and its pass needs it.
  - `ARM_STOW_BOX_ROW`'s value adds "gripper <r> mm past the front feet (ARM_STOW_FRONT_REACH 80)".
- Produces, in `cad/arm_screen.py`:
  - `approach_axes_many(frames) -> np.ndarray` and `look_pitch_many(frames) -> np.ndarray`, both (n,), from
    `frames["gripper"]` (the camera's axis through `CAMERA_POSE`).

- [ ] **Step 1: Write the failing tests** in `tests/cad/test_arm.py` (and `test_arm_screen.py` where named):
  - `test_gripper_links`: `GRIPPER_LINKS == ("gripper", "moving_jaw_so101_v1", "jaw_b")`.
  - `test_box_lets_the_gripper_reach(monkeypatch)`. Monkeypatch `stow_extents`:
    - `gripper_max_x` at front + 79.9: no problems;
    - at front + 80.1: one problem, containing `"ARM_STOW_FRONT_REACH"`;
    - `max_x` at front + 0.1: one problem, containing `"ahead of the front feet"`.
  - `test_forward_rule`:
    - (cos 14°, sin 14°, −0.5) passes;
    - (cos 16°, sin 16°, −0.5) fails;
    - (1, 0, 0.01) fails;
    - (cos 14°, −sin 14°, −0.9) passes.
  - `test_approach_axis_is_the_tool_sites_x`: at 5 random poses (seed 0), equal to the `gripperframe` site's x axis
    from `hexapod.arm.link_transforms` and `so101.site`, to 1e-9.
  - `test_look_pitch(monkeypatch)`: `look_axis` → (cos 15°, 0, −sin 15°) gives 15.0 to 1e-9.
  - `test_arm_screen.py::test_axes_many_are_the_singles`: 20 random poses, to 1e-9.
  - `test_stow_passes_needs_each_rule(monkeypatch)`:
    - stub every part of `stow_passes` to pass, and it's True;
    - turning any one of the six to fail makes it False.
  - `test_camera_box_counts_against_the_rest` (Review Focus 5): `arm_screen.self_pairs()` holds both pairs, the
    camera's box (`ARM_COLLISION["gripper"]`'s camera index) against the pad's box, and against each `lower_arm` box.
  - `test_arm_rows`' hard list gains `ARM_STOW_FORWARD_ROW`.
  - `test_forward_row_names_the_opening(monkeypatch)` **[SR10]**: with `ARM_STOW_DEG`'s last entry at
    `open_gripper_deg()`, the row's value contains "gripper open"; at `closed_gripper_deg()`, "gripper closed".
- [ ] **Step 2: Run them.** `PYTHONPATH=. python -m pytest tests/cad/test_arm.py tests/cad/test_arm_screen.py -k "gripper_links or reach or forward or approach or pitch or axes_many or each_rule or counts_against" -v`
  fails.
- [ ] **Step 3: Implement.** Add the params, regenerate `mass_properties.json`, and add the row.
- [ ] **Step 4: Run the tests.** The Step 2 command passes. `PYTHONPATH=. python -m pytest tests/cad/test_arm.py
  tests/cad/test_arm_screen.py -q` fails only on S0's list.
- [ ] **Step 5: Commit** `cad/arm.py`, `cad/arm_screen.py`, `cad/checks.py`, `cad/params.py`,
  `cad/out/mass_properties.json` and the tests, as `feat(arm): the stow's box lets the gripper reach; it points
  forward and touches only its rest`.

---

### Task S5: The search, the weight gap and `ARM_STOW_DEG` (spec "The search and its ranking")

**Files:**
- Modify:
  - `cad/arm.py`: `STOW_FLEX_STEP_DEG`, `ScreenPose`, `stow_grid`, `stow_gripper_degs`, `stow_screen`, `stow_search`,
    `stow_weight_gap`;
  - `cad/checks.py`: `ARM_STOW_WEIGHT_ROW`;
  - `cad/params.py`: `ARM_STOW_DEG` (measured).
- Test: `tests/cad/test_arm.py`

**Interfaces:**
- Consumes: `ARM_REST_SEAT_DEG` and `open_gripper_deg()` (S2), `rest_hold` and `rest_levers_many` (S3), and S4's
  rules and `*_many`.
- Produces:
  - `STOW_FLEX_STEP_DEG = 1.0`. **[ruling SR3]**
  - `stow_grid() -> tuple[np.ndarray, np.ndarray]`: lift every `STOW_STEP_DEG`, and wrist flex every
    `STOW_FLEX_STEP_DEG`, over `joint_limits()`. The elbow is no longer gridded.
  - `stow_gripper_degs() -> tuple[float, float]`: (`open_gripper_deg()`, `closed_gripper_deg()`), fully open first
    **[ruling SR10]**.
  - `class ScreenPose(NamedTuple)`: `com_z: float`, `q: tuple[float, ...]`, `pitch: float`, `rest_ok: bool`.
  - `stow_screen() -> tuple[ScreenPose, ...]`. The poses are pan `STOW_PAN_DEG`, elbow `ARM_REST_SEAT_DEG`, the
    gripper at each of `stow_gripper_degs()` **[SR10]**, the rolls `STOW_ROLLS_DEG`, and the grid. A pose is kept if:
    - its boxes keep the box (with the gripper's reach);
    - it passes `forward_ok` and `look_axis_ok`;
    - it clears the robot and itself as today.

    `rest_ok` is rule 5 vectorised (the levers and `holding_torques_many`). The poses are sorted by
    `(the opening's index in stow_gripper_degs(), |pitch − ARM_STOW_LOOK_DEG|, com_z, q)`: every open pose before
    every closed one **[SR10]**.
  - `stow_search() -> tuple[float, ...]`: the first screen pose with `rest_ok` whose `stow_passes` is True.
    - The ranking itself gives the spec's fallbacks: the passing pose nearest 15°, and the closed gripper only when
      no open pose passes (SR10).
    - If none passes, `ValueError`. Its message gives:
      - the first screen pose by the ranking, with each `stow_passes` part's verdict and numbers (`rest_hold`'s worst
        joint against its cap, the push, the box problems, the forward axis, the look counts, the clearances);
      - C8's stance-reading count.
  - `stow_weight_gap() -> tuple[float, tuple[float, ...] | None]`: grams off at the tool point, and the pose
    **[ruling SR5]**.
    - It is 0.0 and the stow when `ARM_STOW_DEG`'s pitch is within `STOW_FLEX_STEP_DEG / 2` of 15.
    - Otherwise, take the screen poses with `ARM_STOW_DEG`'s gripper opening, within that of 15, that pass every
      `stow_passes` part but rule 5. For each, find the least m such that `rest_hold(q, item_kg=−m/1000).ok`
      (bisection to 0.1 g, up to 500 g), and keep the least.
    - It is `(inf, None)` if no such pose exists.
  - `ARM_STOW_WEIGHT_ROW = "arm stow: grams off the gripper for a 15 deg camera"`. It is reported (not hard), with
    the grams, that pose, and the stow's own camera pitch.
  - `ARM_STOW_DEG = stow_search()`, its last entry the gripper: `open_gripper_deg()`, or `closed_gripper_deg()` when no
    open pose passes **[SR10]**.

- [ ] **Step 1: Write the failing tests** in `tests/cad/test_arm.py`:
  - `test_stow_grid`: two arrays, steps 5 and 1, inside `joint_limits()`, and `STOW_ROLLS_DEG` holds −90 and 90
    (P14). The message says the camera keeps D5's |y| band only near ±90°.
  - `test_stow_gripper_degs` **[SR10]**: `stow_gripper_degs() == (open_gripper_deg(), closed_gripper_deg())`.
  - `test_screen_poses_sit_on_the_rest`:
    - every pose's elbow is `ARM_REST_SEAT_DEG`, its gripper one of `stow_gripper_degs()` and its pan `STOW_PAN_DEG`;
    - the poses are sorted by the ranking key, every open pose before every closed one.
  - `test_screen_poses_point_forward`: every pose passes `forward_ok(approach_axis(q))` and
    `look_axis_ok(look_axis(q))`. C8's `test_screen_poses_look_ahead` moves to `ScreenPose`.
  - `test_screen_rest_ok_is_rest_hold`: 20 sampled screen poses (seed 0), `rest_ok == rest_hold(q).ok`.
  - `test_search_ranks_by_the_camera_pitch(monkeypatch)`:
    - `stow_screen` → three poses (pitch 15.4, CoM 300, fails), (20.0, 100, passes), (14.2, 200, passes), each with
      `rest_ok` True;
    - `stow_passes` per that;
    - the result is the 14.2 pose.
  - `test_search_falls_back_and_reports_the_gap(monkeypatch)` (Review Focus 4):
    - `rest_hold`'s ok is False within 3° of 15 and True elsewhere, and every other rule passes;
    - the search returns the passing pose nearest 15;
    - `stow_weight_gap()[0] > 0`.
  - `test_search_falls_back_to_the_closed_gripper(monkeypatch)` (Review Focus 6, **[SR10]**). `stow_screen` gives two
    poses in screen order, each with `rest_ok` True: an open one at pitch 20.0, then a closed one at 15.1.
    - Both pass: the result is the open pose, its last entry `open_gripper_deg()`.
    - Only the closed one passes: the result is the closed pose, its last entry `closed_gripper_deg()`.
  - `test_search_names_the_closest_when_nothing_passes(monkeypatch)`: all fail, and the `ValueError` contains the
    first pose's `_q_text` and `"rule 5"`.
  - `test_weight_gap_is_zero_at_15(monkeypatch)`.
  - `@needs_steps test_stow_is_the_search_result` and `test_stow_screen_keeps_the_stow` (S0's list) now pass.
- [ ] **Step 2: Run them.** `PYTHONPATH=. python -m pytest tests/cad/test_arm.py -k "grid or gripper_degs or screen or search or gap" -v`
  fails.
- [ ] **Step 3: Implement, then search.**
  - `PYTHONPATH=. python -c "from cad import arm; print(arm.stow_search()); print(arm.stow_weight_gap())"`.
  - **If it raises, stop and report its message.**
  - Set `ARM_STOW_DEG`, regenerate `mass_properties.json`, and add the row.
  - Note the pose, the gripper's opening (open or closed, SR10), the camera's pitch, the reach, `rest_hold`'s numbers
    and the gap.
- [ ] **Step 4: Run the tests.**
  - The Step 2 command passes.
  - `PYTHONPATH=. python -m cad.build --checks-only` shows every stow row passing: clear, box, torque, forward, look.
  - `PYTHONPATH=. python -m pytest tests/cad -q` fails only on Fin-Ray Task 8's list (Global Constraints).
- [ ] **Step 5: Commit** `cad/arm.py`, `cad/checks.py`, `cad/params.py`, `cad/out/mass_properties.json` and the
  tests, as `feat(arm): the stow folds on its rest, the camera nearest 15 deg down`.

---

### Task S6: The sim: the rest, the stow caps and walking (rule 6)

**Files:**
- Modify:
  - `hexapod/model_builder.py`: the pad's geom name, the contact pair;
  - `hexapod/sim.py`: `set_arm_torque_limits`, `reset`, `rest_force`, `contacts`.
- Test: `tests/test_arm_model.py`, `tests/test_arm_specs.py`

**Interfaces:**
- Consumes: `ARM_REST_LINK` (S2); `hexapod.arm.stow_torque_limits()` and `rest_points()` (S3).
- Produces:
  - **The model** **[ruling SR8]**:
    - on `arm_upper_arm`, a box geom `arm_rest_face`: half sizes (15, 15, 0.5) mm, its local z along the normal,
      its outer face on the plane through the pad's contact point;
    - on `arm_lower_arm`, a sphere geom `arm_rest_seat`: radius 5 mm, its centre the forearm's point plus 5 mm along
      `forearm_normal`;
    - the sizes are `REST_FACE_HALF_MM = (15.0, 15.0, 0.5)` and `REST_SEAT_R_MM = 5.0` in
      `hexapod/model_builder.py` (my call: small enough to stay inside the pad's footprint);
    - both have contype 0 and conaffinity 0;
    - one `<pair geom1="arm_rest_face" geom2="arm_rest_seat"/>`, which `<exclude>` doesn't touch.

    They are added whether or not the meshes are present.
  - `Simulation.set_arm_torque_limits(limits: np.ndarray | None) -> None`:
    - (6,) N·m becomes `model.actuator_forcerange[self._arm] = ±limits`, each at most its servo's stall;
    - None restores the built ranges.
  - `Simulation.reset()` applies `harm.stow_torque_limits()` when `cfg.arm` **[ruling SR6]**.
  - `Simulation.rest_force() -> float`: N, the summed normal force (`mj_contactForce`, the first component) of the
    active contacts between `arm_rest_face` and `arm_rest_seat`.
  - `Simulation.contacts(prefix="arm_", skip_rest: bool = False)`: with `skip_rest`, that pair's contacts are left
    out **[ruling SR8]**.

- [ ] **Step 1: Write the failing tests:**
  - `test_arm_model.py::test_rest_geoms_meet_at_the_seat`:
    - `arm_rest_face` is on `arm_upper_arm`, `arm_rest_seat` on `arm_lower_arm`, both contype and conaffinity 0;
    - `m.npair == 1`;
    - after `mj_forward` with the elbow at `ARM_REST_SEAT_DEG`, `mujoco.mj_geomDistance` between them is 0 to
      1e-5 m, and with the elbow 2° open, it is > 0.
  - `test_arm_model.py::test_model_without_meshes_keeps_the_rest_pair` (Review Focus 3): with `ASSETS_DIR` empty, the
    same holds, and `nmesh == 0`.
  - `test_arm_model.py::test_reset_applies_the_stow_caps`:
    - after construction, the arm's forcerange is ±`stow_torque_limits()`;
    - after `set_arm_torque_limits(None)`, ±stall;
    - after `reset()`, the caps again.
  - `test_arm_specs.py::test_walks_tripod_with_arm_stowed` becomes the demand run:
    - `set_arm_torque_limits(None)`, then 4 s at `clamp_command(10, 0, 0)`;
    - every arm joint within 5° of the stow;
    - `contacts("arm_", skip_rest=True)` empty at every step;
    - `rest_force() > 0` in ≥ 95 % of the steps after the first 1 s;
    - each arm servo's mean |`servo_torques(m, d)[sim._arm]`| ≤ `stow_torque_limits()`;
    - it walked more than 0.5 · vx · 4.
  - `test_arm_specs.py::test_walks_tripod_on_the_stow_caps`: the stowed-limits run. The same, at the reset's caps:
    within 1°, seated as above, walked.
  - `test_arm_specs.py::test_seat_pressed_stays_within_the_cap` (Review Focus 1):
    - stand 2 s with the elbow target 1° past the seat (the closing direction);
    - the elbow's |`actuator_force`| ≤ its cap + 1e-9 at every step;
    - every other arm joint within 1° of the stow.
  - Update the tests that assert the stowed arm touches nothing (`test_stand_keyframe_holds_the_stow`,
    `test_reset_stows_and_lets_go`, the payload test) to `skip_rest=True`.
- [ ] **Step 2: Run them.** `PYTHONPATH=. python -m pytest tests/test_arm_model.py tests/test_arm_specs.py -k "rest or stow or walks or seat" -v`
  fails.
- [ ] **Step 3: Implement.**
- [ ] **Step 4: Run the tests.**
  - The Step 2 command passes. **If a walking run fails, stop and report:** the worst joint deviation, the seated
    share, and each servo's mean against its cap.
  - Then `PYTHONPATH=. python -m pytest tests/test_arm_model.py tests/test_arm_specs.py tests/test_walk.py
    tests/test_gaits.py -q` passes.
- [ ] **Step 5: Commit** `hexapod/model_builder.py`, `hexapod/sim.py` and the tests, as `feat(sim): the stowed arm
  walks seated on its rest, its servos on their stow caps`.

---

### Task S7: The pick leaves and returns elbow-first

**Files:**
- Modify:
  - `hexapod/arm.py`: `PICK_UNFOLD_DEG`, `unfold_pose`, `PickScript._script`;
  - `cad/arm.py`: `unfold_path`, `unfold_path_clears`.
- Test: `tests/test_arm_specs.py`, `tests/cad/test_arm.py`

**Interfaces:**
- Produces:
  - `hexapod.arm.PICK_UNFOLD_DEG = 30.0` **[ruling SR7]**.
  - `hexapod.arm.unfold_pose() -> np.ndarray`: rad, `stow_pose()` with the elbow `PICK_UNFOLD_DEG` open, away from the
    rest.
  - **`PickScript._script`:**
    - It starts with `sim.set_arm_torque_limits(None)`, `_move(stow)`, then `_move(unfold_pose())`, still in phase
      "stow".
    - Then "above" as before. On the way the jaws go from the stow's opening to `PICK_OPEN` (25°, unchanged), so
      from an open stow they close to it (SR10). The script's comment "the jaws open on the way" says so.
    - It ends with "above", then `_move(<unfold_pose with the current gripper angle>)`, `_move(stow)` (which opens the
      jaws again for an open stow),
      `_wait(PICK_SETTLE)`, then `sim.set_arm_torque_limits(stow_torque_limits())`.
    - `PICK_PHASES` is unchanged.
  - `cad.arm.unfold_path(target_xy=(300.0, 0.0)) -> np.ndarray`: (n, 6) deg, the joint path stow → unfold → "above",
    with no joint stepping more than 1° between samples. The gripper starts at the stow's opening (SR10).
    - "Above" is `grasp_ik` at the target, `PICK_ABOVE` up, the jaws `PICK_OPEN`, as the script reaches.
    - Each leg is linear in joint space, as `_move`'s path is.
  - `cad.arm.unfold_path_clears() -> tuple[bool, str]`: every sample's boxes keep 0 mm (touch nothing) from these,
    and the text names the closest sample and pair:
    - `_pick_robot() + _base_items()`' oriented boxes;
    - themselves (`self_clear`).

- [ ] **Step 1: Write the failing tests:**
  - `test_arm_specs.py::test_pick_unfolds_elbow_first`:
    - record the arm targets each step of a pick at (300, 0);
    - leaving: the elbow target reaches `unfold_pose()`'s before any other joint's target leaves the stow by more
      than 0.5°;
    - returning: every other joint is back within 0.5° before the elbow's target closes past the unfold angle.
  - `test_arm_specs.py::test_pick_lifts_the_stow_caps`:
    - during "above", the arm's forcerange is the built range;
    - at the end, ±`stow_torque_limits()`.
  - The pick's contact test allows the pad's contacts: it uses `contacts("arm_", skip_rest=True)`.
  - `test_arm.py::@needs_steps test_unfold_path_clears_the_robot` (Review Focus 2): `unfold_path_clears()[0]`. The
    message is its text.
  - `test_arm.py::test_unfold_path_steps`: the path's first row is `ARM_STOW_DEG`, and its joint steps are ≤ 1°.
- [ ] **Step 2: Run them.** `PYTHONPATH=. python -m pytest tests/test_arm_specs.py tests/cad/test_arm.py -k "unfold or pick" -v`
  fails.
- [ ] **Step 3: Implement.** If `unfold_path_clears` fails at 30°, try 20° and 45°, and keep the first that clears.
  Report it.
- [ ] **Step 4: Run the tests.** The Step 2 command passes. Then `PYTHONPATH=. python -m pytest tests/test_arm_specs.py
  -q` passes, the full pick included.
- [ ] **Step 5: Commit** `hexapod/arm.py`, `cad/arm.py` and the tests, as `feat(arm): the pick unfolds elbow-first,
  with full torque, and folds back onto the rest`.

---

### Task S8: The README and the hand-over to Fin-Ray Task 8

**Files:**
- Modify: `README.md` (the arm section), `cad/README.md` if it describes the stow or D4.

- [ ] **Step 1: The README.** Write in plain words:
  - **the fold:** why it folds (the camera sees ahead; the elbow rests), the pose, and the gripper reaching up to
    80 mm past the front feet;
  - **the rest pad:** print it in TPU (the foot class); where it bonds and with what (S2's choice); no official part
    is modified;
  - **on the robot:** while stowed, set each arm servo's torque limit to `stow_torque_fractions()` of its stall,
    through the STS3215's torque-limit register, then back to full before unfolding;
    - unfold elbow-first, fold back in reverse;
    - command the elbow at the seat, never past it;
  - **the weight gap:** the grams for a 15°-down camera, and the levers the spec lists;
  - the lidar-shadow text goes.
- [ ] **Step 2: The full suite.** `PYTHONPATH=. python -m pytest -q` in the background.
  - It fails only on Fin-Ray Task 8's list (Global Constraints).
  - Any other failure is this plan's: fix it in the task that owns it, as a fix commit.
- [ ] **Step 3: The build.** `PYTHONPATH=. python -m cad.build` runs. Every stow row passes, and the weight row
  reports.
- [ ] **Step 4: Commit** `README.md` (and `cad/README.md` if changed), as `docs(arm): the folded stow, its rest pad
  and the stowed torque limits`.
- [ ] **Step 5: Report** to the controller:
  - `ARM_STOW_DEG`, the gripper's opening (open, or closed because no open pose passes; SR10), the camera's pitch and
    yaw, the approach axis, and the reach past the feet;
  - the pad: its link, thickness, seat and bond;
  - `rest_hold`: each joint against its cap, the push and the F range;
  - the weight gap and its pose;
  - both walking runs: worst deviation, seated share, mean torques;
  - the unfold angle, and the path's closest pair;
  - the failing tests, all Fin-Ray Task 8's.
