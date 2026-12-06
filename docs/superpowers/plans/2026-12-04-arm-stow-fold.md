# Arm: the stowed fold (forearm on a rest, gripper and camera forward) — Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

Amended 2026-12-06 for the pre-flight scan's rulings F1–F20 (user: F1 option (a), F2 ~20°). The rulings are in `.superpowers/sdd/2026-12-04-arm-stow-fold/progress.md`, their evidence in `preflight.md` beside it.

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

  `cad.arm_rest` imports `cad.arm` at the top. `cad.arm` imports `cad.arm_rest` inside the functions that need it, as
  it does `cad.checks` **[F15]**. So tests patch `cad.arm_rest.rest_hold` and `cad.arm_rest.fold_clearance`, where
  `stow_passes` looks them up.
- **The pad** is a printed part, `cad/parts/arm_rest_pad.py`, built in its link's frame.
  - `cad/so101.py` puts its mesh and mass on that link.
  - `ARM_COLLISION` gets its box, so the sim, the screen and the URDF pick it up.
- **`cad/arm.py`'s stow section** takes the new rules: the box with the gripper's reach and the jaws' own band (F1),
  pointing forward, and the torque with the rest. One ordered table holds the six rules (F8).
  - It ranks by the camera's pitch nearest `ARM_STOW_LOOK_DEG`, then the CoM.
  - It reports the weight gap, or that no pose reaches 15° (F2: at roll −90 the camera is ~20° down at the least).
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
  - BOM: the `arm_rest_pad` printed row (TPU, one) and its bond (`ARM_REST_PAD_BOND`, S2's choice; F13).
  - The decisions doc gets:
    - this plan's rulings (SR1–SR10) and the pre-flight's (F1–F20), with the user's two decisions of 2026-12-06;
    - every "(my call)" in the fold spec;
    - S8's numbers: the seat, the reach, the jaws' |y| and height, the camera's pitch and the weight row.
- **Task 10:**
  - On the rebase, keep both sides' `ARM_REST_*` and `ARM_STOW_*` constants.
  - `main` already dropped the lidar (14ad1f5, the mast's foot kept as the kill-switch cradle). S1's deletion of
    `LIDAR_SHADOW_SLAB` sits next to main's edited `LIDAR_SCAN_Z` comment, so expect a conflict there (F18).
  - After the rebase the mast is no longer an obstacle (rule 1). Re-run
    `python -c "from cad import arm; print(arm.stow_search())"`. If it gives another pose, set `ARM_STOW_DEG` and
    re-run S5's and S6's tests.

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
  the ranking's aim. The lift keeps `STOW_STEP_DEG` (5°) and the rolls keep `STOW_ROLLS_DEG`. The elbow is the seat.
  - `STOW_ROLLS_DEG` is (−90, 0, 90), so it holds ±90°: the rolls at which the camera, with its right-angle plug,
    keeps D5's |y| band (the camera plan's ruling P14). It must keep them.
  - Only −90 can pass (pre-flight F1): at +90 the camera hangs into the shoulder (0.0–0.3 mm), and at 0 it breaks the
    band and the look's yaw. At −90 the camera looks `CAMERA_TILT_DEG` (20°) below the approach axis, which points
    down, so its pitch is ~20° at the least and 15° is out of reach (F2, accepted by the user).
- **SR4.** Rule 5's "some F" is a 1-D interval: for each joint, the forces that keep it within its cap.
  - The pose passes if the intersection with F ≥ 0 is not empty, and the elbow's gravity pushes into the rest by
    `ARM_STOW_SEAT_MIN_NM` or more.
  - The rows report each servo at `F_seat`: the force with the elbow servo holding nothing, as commanded.
- **SR5.** The weight gap is in grams off at the tool point: a negative `item_kg` in `holding_torques`. That is the
  spec's "mid-jaw" figure.
  - "The best 15° pose" is the screen pose that passes every exact rule but rule 5 and needs the least, among those
    within `STOW_FLEX_STEP_DEG / 2` of `ARM_STOW_LOOK_DEG`.
  - When the screen holds no pose that near 15° (at roll −90 the camera is ≥ ~20° down, F2), there is no gap to give.
    The row says so, with the least pitch, instead of an infinite gap (S5's `WeightGap`).
- **SR6.** The sim starts stowed, so `reset()` sets the stow caps. Before the pick leaves the stow it restores the
  full limits, and it sets the caps again after its last settle.
- **SR7.** The unfold waypoint is the stow with the elbow `PICK_UNFOLD_DEG = 30.0` open off the seat.
  - Leaving: stow, then the waypoint, then "above".
  - Returning: "above", then the waypoint at the stow's own opening, then stow, which moves the elbow alone (F7).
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
  - At roll −90 the jaws open across the torso's y: |y| 38.2 closed, 60.7 at 30°, 111.9 fully open. Closed, or open
    under ~58°, they come 2.2–2.6 mm from the wrist (D5 needs 3.0), and closed they hide 12–44 of the look-ahead's
    112 points. So only the open jaws pass, and only because F1 lets them past ±`ARM_STOW_HALF_Y` (S4).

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
  - Unchanged: `ARM_STOW_CLEAR` 3.0 (the wrist-to-jaw clearance included), `ARM_STOW_TORQUE_FRAC` 0.25, the top
    plate as the floor, and C4's look-ahead.
  - **The |y| band (rule 4, the user's decision of 2026-12-06; F1):**
    - every arm part but the jaw links stays within ±`ARM_STOW_HALF_Y` (60);
    - the jaw links (`so101.JAW_LINKS`: both jaws and their blades; not the palm, the camera or its bracket) may go
      past ±60 only above `cad.body.leg_max_z() + ARM_STOW_CLEAR` (128.8 + 3), and stay within
      ±`ARM_STOW_JAW_HALF_Y` = 120.0 mm (measured 111.9 fully open at roll −90, plus 8).
  - The camera and its bracket keep ±`ARM_STOW_HALF_Y` only with the right-angle plug (ruling P14) and the wrist
    rolled near ±90°. Measured at the fold, they reach 48.3–48.7 mm at ±90°, 44.9 at best (at the 55 mm and the 65 mm
    stand-off alike, ruling P17); at roll 0 they lie past the band. At +90 the camera meets the shoulder, so the stow
    is at roll −90 (pre-flight F1).
  - The camera's stowed pitch: the ranking aims at `ARM_STOW_LOOK_DEG` (15). At roll −90 the least is ~20°
    (`CAMERA_TILT_DEG` below a downward approach), which the user accepted (F2). No gripper weight changes that.
- **The walking checks (rule 6):** the tripod gait at its top speed.
  - The demand run uses full limits: every arm joint within 5° of the stow; contacts only on the pad; seated in ≥ 95 %
    of control steps after the first 1 s; each arm servo's mean |torque| ≤ its stow cap.
  - The stowed-limits run uses the stow caps: within 1°; seated as above.
- **Hard stops:**
  - Never relax the pick zone, `ARM_ITEM_MASS_G` (150 g), the torque caps, or the fold spec's rules.
  - If `stow_search` finds nothing, stop and report the closest pose and its numbers.
  - If a walking run fails, stop and report its numbers.
- **The lidar mast stays an obstacle** (rule 1). The lidar removal is unmerged on this branch (`main` has it; F18).
  Leave `LIDAR_SCAN_Z`, `LIDAR_XY` and `cad/parts/lidar_mast.py` alone.
- **Failures owned by Fin-Ray Task 8.** These stay failing after this plan:
  - `tests/cad/test_arm.py::test_grip_stresses_within_the_in_layer_yield`;
  - `tests/test_arm_kinematics.py::test_150g_within_sustained_over_the_zone`;
  - `test_arm_rows` and `tests/cad/test_assembly.py::test_run_all`, only for pick rows.

  This plan owns every stow failure the camera plan left: `test_stow_is_the_search_result`,
  `test_stow_holding_torque`, `test_stow_screen_keeps_the_stow`, and the stow and look rows. It also owns the camera
  ledger's two ruling-P21 tests, `test_stow_clear_and_boxed` and `test_stow_box_problems_name_the_broken_bound` (F5).
  S4 rewrites both for F1; the second passes from S4, the first from S5's `ARM_STOW_DEG`.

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
   - The clearance and box rows fail, naming the fetch.
   - The forward row needs no STEPs (the axes are kinematics), so it stays out of `ARM_STEP_ROWS` and reports (F12).

   Tests: S3 `test_rest_hold_needs_no_steps`, S6 `test_model_without_meshes_keeps_the_rest_pair`.
4. **A heavier gripper later,** for instance a bigger bracket. The search must fall back to the passing pose nearest
   15° and report the grams for the 15° pose, not raise. Where no pose reaches 15° at all (roll −90 today, F2), the
   row says "no 15 deg pose" with the least pitch, never an infinite gap. Tests: S5
   `test_search_falls_back_and_reports_the_gap`, `test_weight_gap_without_a_15_pose`.
5. **The camera rides raised on the gripper's +y face, up to the wrist-flex axis's height** (the camera spec's C2,
   2026-12-05). So the wrist rolled ±90° can put it beside the forearm or the pad. The camera's box is held to both by
   `ARM_STOW_CLEAR`, since neither shares a joint with the gripper. Test: S4 `test_camera_box_counts_against_the_rest`.
6. **The open jaws in the stow** (SR10, F1). Fully open at roll −90, the jaws stand out to |y| ~112, past the 60 mm
   band. F1 lets them only above the legs' top plus 3 mm and within `ARM_STOW_JAW_HALF_Y`; the exact sweep (rule 1)
   still holds them to the legs at every `stow_leg_poses` pose. If they break a rule anyway, the search must fall back
   to closed and say so, not raise. Tests: S4 `test_box_lets_the_open_jaws_out_above_the_legs`, S5
   `test_search_falls_back_to_the_closed_gripper`.

---

### Task S0: Workspace and baseline

- [ ] **Step 1: Check the camera plan is done.**
  - Wait for camera C9's commit and C10's report in the camera ledger (F19). At the pre-flight scan C9 was
    uncommitted, so this step can't pass before both land.
  - Then: the worktree has no uncommitted changes.
  - These exist: `cad/wrist_camera.py`, `P.CAMERA_COLLISION`, `cad.arm.look_axis`, `cad.arm.look_ahead_ok`.
  - `stow_passes` calls `look_ahead_ok`.
  - `so101.links()`' `gripper` link carries `gemini_336`.
  - If any of this is missing, stop and report.
- [ ] **Step 2: Baseline.** Run `PYTHONPATH=. python -m pytest -q` in the background; it takes about 25 minutes.
  - The failures are exactly C10's list. It holds the two P21 tests this plan owns (Global Constraints).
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
    - delete `SHADOW_TESS` and `_shadow_meshes` **[F11]**: C8's `_look_blockers` uses `_prep_tris` and `LOOK_TESS`,
      not them (the ledger counts ~17 s of double tessellation);
    - delete the module docstring's D4 item;
    - `stow_search` ranks by the CoM alone until S5: `_stow_first` and `_no_stow` drop their `shadow` argument;
    - keep `_link_joints` (`item_torques` uses it).
  - `cad/checks.py`: delete `ARM_STOW_SHADOW_ROW`, `PICK_SHADOW_ROW`, their rows and their docstring lines.
  - `cad/params.py`: delete `LIDAR_SHADOW_SLAB`, which nothing else reads.
  - `cad/body.py`: the build's print (line 1277) drops "(the arm's shadow: python -m cad.checks)" **[F10]**.
- Test:
  - `tests/cad/test_arm.py`:
    - delete `test_lidar_shadow_is_the_solids_section`, `test_lidar_shadow_covers_the_shoulder`, and
      `_boolean_span` if nothing else uses it;
    - `test_arm_rows` drops both rows;
    - C8's `test_stow_search_reports_the_stance_reading` drops its `lidar_shadow_deg` monkeypatch.
  - `tests/cad/test_assembly.py`: drop the assert that the shadow rows aren't hard.
  - `tests/cad/test_build.py`: `test_only_the_mass_file_freshness_lets_the_build_go_on`'s `shadow` row becomes a
    reported row of another name **[F10]**.

**Interfaces:**
- Produces: no `lidar shadow` row and no shadow function in `cad.arm`.

- [ ] **Step 1: Write the failing test** `tests/cad/test_arm.py::test_lidar_shadow_is_retired`:
  - none of `shadow_intervals`, `lidar_shadow_deg`, `pick_shadow` or `STOW_SHADOW_TOL_DEG` is an attribute of
    `cad.arm`;
  - neither `ARM_STOW_SHADOW_ROW` nor `PICK_SHADOW_ROW` is an attribute of `cad.checks`;
  - `LIDAR_SHADOW_SLAB` is not an attribute of `cad.params`;
  - `LIDAR_SCAN_Z` and `LIDAR_XY` still are.

  And the test it breaks **[F5]**: `test_link_joints_follow_a_mimic`'s docstring says `item_torques`, not "the lidar
  shadow", poses each link by its joints.
- [ ] **Step 2: Run it.** `PYTHONPATH=. python -m pytest tests/cad/test_arm.py::test_lidar_shadow_is_retired -v` fails.
- [ ] **Step 3: Implement.** Delete the code, and regenerate `mass_properties.json`. Then
  `grep -rnE "lidar_shadow|shadow_intervals|pick_shadow|SHADOW_TOL|SHADOW_SLAB|SHADOW_TESS|_shadow_meshes" cad hexapod tests`
  finds only `test_lidar_shadow_is_retired` **[F10]**. (A bare "shadow" also matches MuJoCo's `shadowsize`; leave it.)
- [ ] **Step 4: Run the tests.** Run the Step 2 command, then `PYTHONPATH=. python -m pytest tests/cad/test_arm.py
  tests/cad/test_assembly.py tests/cad/test_components.py -q`. Both fail only on S0's baseline list.
- [ ] **Step 5: Commit** `cad/arm.py`, `cad/checks.py`, `cad/params.py`, `cad/body.py`, `cad/out/mass_properties.json`
  and the tests: `refactor(arm): the lidar shadow rule (D4) retired with the lidar`.

---

### Task S2: The fold's contact and the rest pad (spec "The rest")

**Files:**
- Create:
  - `cad/arm_rest.py`;
  - `cad/parts/arm_rest_pad.py`.
- Modify:
  - `cad/params.py`: `ARM_REST_LINK`, `ARM_REST_PAD_T`, `ARM_REST_PAD_SIZE`, `ARM_REST_PAD_BOND`, `ARM_REST_BARE`,
    `ARM_REST_SEAT_DEG`, `ARM_REST_CONTACT`, `ARM_REST_INERTIAL`, `ARM_REST_COLLISION`, and
    `ARM_COLLISION[ARM_REST_LINK]` with the pad's box appended last;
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
  use the solids' tessellations with a `scipy.spatial.cKDTree`, as the controller's measurement did, and say so. Take
  them from `cad.arm`'s `_prep_tris` at `LOOK_TESS`, not a second tessellator **[F11]**.
  - `write_assets() -> Path`: writes `arm_rest_pad.stl` into `so101.ASSETS_DIR`. The entry point
    `python -m cad.arm_rest` calls it.
- Produces, in `cad/parts/arm_rest_pad.py`: `build() -> BuiltPart`.
  - Name `"arm_rest_pad"`, `"TPU"`, `"foot"`, no screws or nuts.
  - It is built in `ARM_REST_LINK`'s frame: a block `ARM_REST_PAD_T` thick over `ARM_REST_BARE`'s point, minus that
    link's official solids, so its back face is the part's own surface (SR1).
  - Its outer face is normal to `ARM_REST_BARE`'s normal. It reads only params, never `fold_contact`: the seat with the
    pad is measured from the pad.
  - Its outer face is `ARM_REST_PAD_SIZE`, centred on `ARM_REST_BARE`'s point: the forearm's footprint at the seat,
    plus 3 mm each side **[F13]**.
  - Its print pose puts the outer face down.
- Produces, in `cad/params.py` (measured ones by `cad/arm_rest.py`, re-measured by `test_arm_rest.py`):
  - `ARM_REST_LINK = "upper_arm"`. **[ruling SR1]**
  - `ARM_REST_PAD_T = 4.0`. **[ruling SR2]**
  - `ARM_REST_PAD_SIZE = (across, along)` mm, chosen **[F13]**: it spans the forearm's two side walls where they land
    (SR1: y ≈ ±21) plus 3 mm each side. Its comment says what it covers and where the walls' numbers come from.
  - `ARM_REST_PAD_BOND`: the adhesive that bonds the TPU pad to the printed upper arm, chosen and commented **[F13]**.
    Task 9's BOM and S8's README read it.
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
    normal is ≥ `MIN_WALL`: ray-cast from 50 points of its outer face along −normal, and every hit lies ≥ 3.0 in. Its
    outer face spans `ARM_REST_PAD_SIZE` to 0.1 mm **[F13]**.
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
  - `hexapod/arm.py`: `sustained_torques()` **[F16]**, `stow_torque_limits()`, `stow_torque_fractions()` and
    `rest_points()`;
  - `cad/arm.py`: `sustained_torques` and `stow_torque_limits` call `hexapod.arm`'s; `stow_torque` gives way to
    `rest_hold`, which `stow_passes` and C8's `_stow_rules` reach by importing `cad.arm_rest` inside them **[F15]**;
  - `cad/checks.py`: `ARM_STOW_TORQUE_ROW`'s value.
- Test: `tests/cad/test_arm_rest.py`, `tests/cad/test_arm_screen.py`, `tests/test_arm_kinematics.py`,
  `tests/cad/test_arm.py`

**Interfaces:**
- Consumes: `ARM_REST_LINK`, `ARM_REST_CONTACT`, `ARM_REST_SEAT_DEG` (S2); `hexapod.arm.link_transforms`,
  `holding_torques(q, item_kg)`.
- Produces:
  - `hexapod.arm.sustained_torques() -> np.ndarray` **[F16]**: (6,) N·m, each arm joint's own servo's sustained
    torque (`sustained_fraction × stall_torque`, by `hexapod.config.arm_servo`). It is the one source for the caps;
    `cad.arm.sustained_torques` returns it.
  - `hexapod.arm.stow_torque_limits() -> np.ndarray`: (6,) N·m, `P.ARM_STOW_TORQUE_FRAC × sustained_torques()`.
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
    - `seated`: whether the elbow is at the seat, `|q_elbow − ARM_REST_SEAT_DEG| ≤ 0.05` (the seat's own measuring
      step) **[F4]**;
    - `push_nm`: the elbow's gravity torque into the rest, `gravity[elbow] · sign(lever[elbow])`;
    - `f_seat`: N, `gravity[elbow] / lever[elbow]`; 0 off the seat;
    - `at_seat` (6,): `gravity − f_seat · lever`;
    - `f_range`: `(lo, hi)` N, or None;
    - `ok`;
    - `worst`: the joint with the largest `|at_seat| / cap`.
  - `cad.arm_rest.rest_hold(q_deg, item_kg: float = 0.0) -> RestHold` **[ruling SR4]**:
    - seated:
      - for each joint with `|lever| > 1e-9`, the interval `[(g − cap)/a, (g + cap)/a]`, sorted;
      - any other joint needs `|g| ≤ cap`;
      - intersect with `[0, ∞)`;
      - `ok = f_range is not None and push_nm ≥ ARM_STOW_SEAT_MIN_NM`.
    - off the seat **[F4]**: the forearm isn't on the pad, so F = 0: `f_range` None, `at_seat = gravity`, and
      `ok` = every joint's `|g| ≤ cap`.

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
    random other joints, seed 0), the forearm point and the pad point placed in the torso frame agree to 1e-9 m. It
    holds by construction, so it checks the transform only; `test_rest_contacts_are_params` (S2) tests the contact
    **[F17]**.
  - `test_arm_rest.py::test_rest_hold_intervals`, at q with the elbow at `ARM_REST_SEAT_DEG`:
    - with `holding_torques` monkeypatched to (0, 0.30, −0.20, 0.10, 0, 0) and `rest_lever` to (0, 0, −0.1, 0, 0, 0),
      and the true caps (0.6125, 0.24255): `seated`, `f_seat` 2.0, `push_nm` 0.20, `f_range` (−0.4255, 4.4255) ∩
      [0, ∞) = (0, 4.4255) to 1e-4, ok;
    - wrist gravity 0.30 fails, `worst == "wrist_flex"`;
    - elbow gravity −0.04 (push 0.04) fails on the push.
  - `test_arm_rest.py::test_rest_hold_needs_the_seat` **[F4]**: the same stubs with elbow gravity −0.30 (over the
    elbow's cap). At the seat, ok (`f_seat` 3.0). With the elbow 5° off the seat: `seated` False, `f_seat` 0,
    `f_range` None, not ok, `worst == "elbow_flex"`.
  - `test_arm_rest.py::test_rest_hold_needs_no_steps(monkeypatch)` (Review Focus 3): with `so101.steps_present`
    False, `rest_hold(P.ARM_STOW_DEG)` returns.
  - `test_arm_screen.py::test_rest_levers_are_rest_lever`: 20 random poses (seed 0), to 1e-6.
  - `test_arm_kinematics.py::test_stow_torque_limits`: 0.25 × `hexapod.arm.sustained_torques()` per servo, which equals
    `cad.arm.sustained_torques()` **[F16]**. The fractions are cap / stall; the STS3215's is 0.243 / 2.94 to 1e-3.
  - `test_arm.py::test_stow_holding_torque` (S0's list) becomes `rest_hold(P.ARM_STOW_DEG).ok`. It fails until S5
    (today's stow has the elbow at 45, off the seat).

  And the tests it breaks **[F5, F15]**:
  - C8's `test_stow_passes_needs_the_look_ahead` monkeypatches `cad.arm_rest.rest_hold` (ok) in place of
    `arm.stow_torque`. S4 retires it.
  - C8's `test_stow_search_reports_the_stance_reading` does the same (it patches `stow_torque` today). S5 changes its
    message strings.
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
  - `cad/params.py`: `ARM_STOW_FRONT_REACH = 80.0`, `ARM_STOW_APPROACH_YAW_DEG = 15.0`, `ARM_STOW_LOOK_DEG = 15.0`,
    `ARM_STOW_JAW_HALF_Y = 120.0` **[F1]**;
  - `cad/so101.py`: `GRIPPER_LINKS`, `JAW_LINKS` **[F14]**;
  - `cad/wrist_camera.py`: `_GRIPPER_LINKS` goes; it uses `so101.GRIPPER_LINKS` **[F14]**;
  - `cad/arm.py`;
  - `cad/arm_screen.py`: `approach_axes_many`, `look_pitch_many` **[F12]**;
  - `cad/checks.py`: `ARM_STOW_BOX_ROW`'s value, `ARM_STOW_CLEAR_ROW`'s value and the new `ARM_STOW_FORWARD_ROW`.
- Test: `tests/cad/test_arm.py`, `tests/cad/test_arm_screen.py`

**Interfaces:**
- Produces, in `cad/so101.py` (stdlib) **[F14]**:
  - `GRIPPER_LINKS: tuple[str, ...]`: the gripper link and the links it carries, in `links()` order. That is
    `("gripper", "moving_jaw_so101_v1", JAW_B)`. It is defined once, here; `cad.wrist_camera` and `cad.arm` use it.
  - `JAW_LINKS = GRIPPER_LINKS[1:]`: the jaw links, each jaw with its two blades. Not the palm, the camera or its
    bracket, which ride on `gripper`.
- Produces, in `cad/params.py`:
  - `ARM_STOW_JAW_HALF_Y = 120.0` **[F1]**: mm, the jaw links' stowed |y| band, the user's decision of 2026-12-06.
    Its comment: measured 111.9 fully open at roll −90 (pre-flight F1), plus 8.
- Produces, in `cad/arm.py`:
  - `stow_extents(q)`:
    - `"max_x"` is now the foremost of the other links' solids. The new `"gripper_max_x"` is the foremost of
      `GRIPPER_LINKS`'.
    - `"max_abs_y"` is now over every link but `JAW_LINKS` **[F1]**. The new `"jaw_max_abs_y"` is over `JAW_LINKS`.
    - The new `"jaw_wide_min_z"` is the lowest z of the jaw-link solids that reach past ±`ARM_STOW_HALF_Y`, with its
      solid, or None if none does.
  - `stow_box_problems(q)`:
    - the top plate as before;
    - the other links ≤ `stow_front_x()`;
    - `GRIPPER_LINKS` ≤ `stow_front_x() + ARM_STOW_FRONT_REACH`, with a problem text naming `ARM_STOW_FRONT_REACH`;
    - every link but `JAW_LINKS` within ±`ARM_STOW_HALF_Y`, as before;
    - **[F1]** the jaw links within ±`ARM_STOW_JAW_HALF_Y`, with a problem text naming it;
    - **[F1]** a jaw-link solid that reaches past ±`ARM_STOW_HALF_Y` has its lowest z at or above
      `cad.body.leg_max_z() + ARM_STOW_CLEAR` (128.8 + 3), with a problem text naming "the legs' top".
  - `stow_reach_mm(q) -> float`: `gripper_max_x − stow_front_x()`.
  - `approach_axis(q_deg) -> np.ndarray`: the gripper link's −z in the torso frame. That is the tool site's x axis,
    hexapod.arm's approach axis.
  - `forward_ok(axis) -> bool`: `axis[2] < -1e-9` **[F3]** and `|atan2(y, x)| ≤ ARM_STOW_APPROACH_YAW_DEG`. Float
    noise at the level pose (z −7.5e-16) isn't "down".
  - `look_pitch_deg(q_deg) -> float`: `degrees(asin(−look_axis(q)[2]))`.
  - `stow_rules(look=None) -> tuple[tuple[str, Callable[[Sequence[float]], bool]], ...]` **[F8]**: the stow's one
    ordered table of (name, check). `look` is the look-ahead's check; None means `look_ahead_ok`. Each check looks
    its function up when called, so tests' patches hold:
    1. `"rule 5 torque"`: `cad.arm_rest.rest_hold(q).ok`;
    2. `"rule 4 box"`: no `stow_box_problems(q)`;
    3. `"rule 2 forward"`: `forward_ok(approach_axis(q))`;
    4. `"rule 3 look-ahead"`: `look(q)`;
    5. `"rule 1 fold clearance"`: `cad.arm_rest.fold_clearance(q).mm ≥ ARM_STOW_CLEAR` (SR9);
    6. `"rule 1 clearance"`: `sweep_clears(stow_report(q, ARM_STOW_CLEAR), ARM_STOW_CLEAR)`.

    Everything that runs the rules goes through it:
    - `stow_passes(q)`: every check in order, stopping at the first that fails;
    - C8's `_stow_rules(q, look)`: the same with `look`;
    - S5's `ValueError` reporter: each name with its verdict;
    - S5's `stow_weight_gap` filter: every name but `"rule 5 torque"`;
    - `test_stow_passes_needs_each_rule`.
  - `ARM_STOW_FORWARD_ROW = "arm stowed points forward (D5)"`: hard, at `ARM_STOW_DEG`. Its value gives the
    approach's yaw and pitch, the camera's pitch against `ARM_STOW_LOOK_DEG`, and the gripper's opening: "gripper
    open" when `ARM_STOW_DEG`'s last entry is `open_gripper_deg()`, else "gripper closed (no open pose passes)"
    **[ruling SR10]**. It needs no STEPs, so it stays out of `ARM_STEP_ROWS` and the missing-STEPs branch **[F12]**.
  - `ARM_STOW_CLEAR_ROW`'s value adds `fold_clearance`'s closest pair, and its pass needs it.
  - `ARM_STOW_BOX_ROW`'s value adds "gripper <r> mm past the front feet (ARM_STOW_FRONT_REACH 80)", and the jaws'
    |y| against `ARM_STOW_JAW_HALF_Y` with the lowest wide jaw solid's z against the legs' top + 3 **[F1]**.
- Produces, in `cad/arm_screen.py` **[F12]**:
  - `approach_axes_many(frames) -> np.ndarray`: (n, 3);
  - `look_pitch_many(frames) -> np.ndarray`: (n,).

  Both come from `frames["gripper"]` (the camera's axis through `CAMERA_POSE`).

- [ ] **Step 1: Write the failing tests** in `tests/cad/test_arm.py` (and `test_arm_screen.py` where named):
  - `test_gripper_links` **[F14]**: `so101.GRIPPER_LINKS == ("gripper", "moving_jaw_so101_v1", "jaw_b")`,
    `so101.JAW_LINKS == so101.GRIPPER_LINKS[1:]`, and `cad.wrist_camera` has no `_GRIPPER_LINKS`.
  - `test_box_lets_the_gripper_reach(monkeypatch)`. Monkeypatch `stow_extents` (every other key inside the box):
    - `gripper_max_x` at front + 79.9: no problems;
    - at front + 80.1: one problem, containing `"ARM_STOW_FRONT_REACH"`;
    - `max_x` at front + 0.1: one problem, containing `"ahead of the front feet"`.
  - `test_box_lets_the_open_jaws_out_above_the_legs(monkeypatch)` **[F1]**. Monkeypatch `stow_extents` (every other
    key inside the box) and `cad.body.leg_max_z` → 128.79, so it needs no solids:
    - `jaw_max_abs_y` 111.9, `jaw_wide_min_z` at 128.79 + `ARM_STOW_CLEAR` + 0.1: no problems;
    - the same at 128.79 + `ARM_STOW_CLEAR` − 0.1: one problem, containing `"the legs' top"`;
    - `jaw_max_abs_y` 120.1, above the legs: one problem, containing `"ARM_STOW_JAW_HALF_Y"`;
    - `jaw_max_abs_y` 55.0 with `jaw_wide_min_z` None: no problems (inside ±60 the legs' height doesn't apply);
    - `max_abs_y` (not a jaw: the camera, say) at 60.1: one problem, containing `"ARM_STOW_HALF_Y"`.
  - `test_forward_rule`:
    - (cos 14°, sin 14°, −0.5) passes;
    - (cos 16°, sin 16°, −0.5) fails;
    - (1, 0, 0.01) fails;
    - (1, 0, −7.5e-16) fails: float noise isn't down **[F3]**;
    - (cos 14°, −sin 14°, −0.9) passes.
  - `test_forward_rule_at_the_level_pose` **[F3]**: q = (0, −80, `ARM_REST_SEAT_DEG`, 80 − `ARM_REST_SEAT_DEG`, −90,
    `open_gripper_deg()`), so lift + seat + flex = 0. `|approach_axis(q)[2]| < 1e-9`, and `forward_ok` of it is
    False.
  - `test_approach_axis_is_the_tool_sites_x`: at 5 random poses (seed 0), equal to the `gripperframe` site's x axis
    from `hexapod.arm.link_transforms` and `so101.site`, to 1e-9.
  - `test_look_pitch(monkeypatch)`: `look_axis` → (cos 15°, 0, −sin 15°) gives 15.0 to 1e-9.
  - `test_arm_screen.py::test_axes_many_are_the_singles`: 20 random poses, to 1e-9; the axes (n, 3), the pitches
    (n,).
  - `test_stow_passes_needs_each_rule(monkeypatch)` **[F8]**:
    - `[name for name, _ in arm.stow_rules()]` is the six names, in order;
    - stub every rule's function to pass (`cad.arm_rest.rest_hold` and `cad.arm_rest.fold_clearance` **[F15]**,
      `stow_box_problems`, `forward_ok`, `look_ahead_ok`, `stow_report`, `sweep_clears`), and `stow_passes` is True;
    - turning any one of the six to fail makes `stow_passes` and `_stow_rules(q, arm.look_ahead_ok)` False;
    - `_stow_rules(q, lambda q: True)` passes with `look_ahead_ok` failing.
  - `test_camera_box_counts_against_the_rest` (Review Focus 5): `arm_screen.self_pairs()` holds both pairs, the
    camera's box (`ARM_COLLISION["gripper"]`'s camera index) against the pad's box, and against each `lower_arm` box.
  - `test_arm_rows`' hard list gains `ARM_STOW_FORWARD_ROW`, which isn't in `ARM_STEP_ROWS` **[F12]**.
  - `test_forward_row_names_the_opening(monkeypatch)` **[SR10]**: with `ARM_STOW_DEG`'s last entry at
    `open_gripper_deg()`, the row's value contains "gripper open"; at `closed_gripper_deg()`, "gripper closed".

  And the tests it breaks **[F5]**:
  - C8's `test_stow_passes_needs_the_look_ahead` is retired; `test_stow_passes_needs_each_rule` covers it.
  - `test_stow_box_problems_name_the_broken_bound` (P21): its poses now break two or three bounds (the reach, and
    the camera's |y| at roll 0). It asserts each pose's bound is among its problems (`any`, not one problem): ahead
    → the reach (`"ARM_STOW_FRONT_REACH"`) or `"ahead of the front feet"`; aside (pan 90) → `"ARM_STOW_HALF_Y"`;
    down → `"under the top plate"`.
  - `test_stow_clear_and_boxed` (P21), per solid at `ARM_STOW_DEG`: above the top plate; `GRIPPER_LINKS`' x ≤ front
    + `ARM_STOW_FRONT_REACH`, the others' ≤ front; `JAW_LINKS`' |y| ≤ `ARM_STOW_JAW_HALF_Y`, and past
    `ARM_STOW_HALF_Y` their lowest z ≥ `leg_max_z() + ARM_STOW_CLEAR`; the others' |y| ≤ `ARM_STOW_HALF_Y` **[F1]**.
    `stow_report` clears and `stow_box_problems` is empty, as before. It stays on S0's list until S5.
- [ ] **Step 2: Run them.** `PYTHONPATH=. python -m pytest tests/cad/test_arm.py tests/cad/test_arm_screen.py -k "gripper_links or reach or open_jaws or forward or approach or pitch or axes_many or each_rule or counts_against or broken_bound" -v`
  fails.
- [ ] **Step 3: Implement.** Add the params, regenerate `mass_properties.json`, and add the row.
- [ ] **Step 4: Run the tests.** The Step 2 command passes. `PYTHONPATH=. python -m pytest tests/cad/test_arm.py
  tests/cad/test_arm_screen.py -q` fails only on S0's list.
- [ ] **Step 5: Commit** `cad/arm.py`, `cad/arm_screen.py`, `cad/checks.py`, `cad/params.py`, `cad/so101.py`,
  `cad/wrist_camera.py`, `cad/out/mass_properties.json` and the tests, as `feat(arm): the stow's box lets the
  gripper reach and the open jaws out above the legs; it points forward and touches only its rest`.

---

### Task S5: The search, the weight gap and `ARM_STOW_DEG` (spec "The search and its ranking")

**Files:**
- Modify:
  - `cad/arm.py`: `STOW_FLEX_STEP_DEG`, `ScreenPose`, `_rank_key`, `stow_grid`, `stow_gripper_degs`,
    `_screen_obstacles`, `stow_screen`, `_stow_first`, `_no_stow`, `stow_search`, `WeightGap`, `stow_weight_gap`;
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
  - `_rank_key(pose: ScreenPose) -> tuple` **[F9]**: `(the opening's index in stow_gripper_degs(), |pitch −
    ARM_STOW_LOOK_DEG|, com_z, q)`. Every open pose comes before every closed one **[SR10]**.
  - `stow_screen() -> tuple[ScreenPose, ...]`. The poses are pan `STOW_PAN_DEG`, elbow `ARM_REST_SEAT_DEG`, the
    gripper at each of `stow_gripper_degs()` **[SR10]**, the rolls `STOW_ROLLS_DEG`, and the grid. A pose is kept if:
    - its boxes keep the box (with the gripper's reach), the jaw links' boxes keeping S4's jaw band **[F1]**: past
      ±`ARM_STOW_HALF_Y` only with their lowest corner ≥ `leg_max_z() + ARM_STOW_CLEAR`, and within
      ±`ARM_STOW_JAW_HALF_Y`;
    - it passes `forward_ok` and `look_axis_ok`;
    - it clears the robot and itself as today. `_screen_obstacles`' |y| window widens to ±`ARM_STOW_JAW_HALF_Y`, so
      the screen holds the open jaws to the legs.

    `rest_ok` is rule 5 vectorised (the levers and `holding_torques_many`). The poses are sorted by `_rank_key`.
  - `_stow_first` and `_no_stow` take `ScreenPose`s **[F5]**.
  - `stow_search() -> tuple[float, ...]`: it sorts the screen by `_rank_key` again (a no-op on the real screen; it
    makes a stubbed screen's order not matter) **[F9]**, then takes the first pose with `rest_ok` whose `stow_passes`
    is True.
    - The ranking itself gives the spec's fallbacks: the passing pose nearest 15°, and the closed gripper only when
      no open pose passes (SR10).
    - If none passes, `ValueError`. Its message gives:
      - the first screen pose by the ranking, with each rule's name and verdict from S4's `stow_rules()` **[F8]**, and
        its numbers (`rest_hold`'s worst joint against its cap, the push, the box problems, the forward axis, the look
        counts, the clearances);
      - C8's stance-reading count.
  - `class WeightGap(NamedTuple)` **[F2]**: `grams: float | None`, `pose: tuple[float, ...] | None`,
    `least_pitch: float`, the least camera pitch among the screen poses with `ARM_STOW_DEG`'s opening.
  - `stow_weight_gap() -> WeightGap` **[ruling SR5, F2]**: grams off at the tool point, and the pose.
    - `(0.0, ARM_STOW_DEG, least)` when `ARM_STOW_DEG`'s pitch is within `STOW_FLEX_STEP_DEG / 2` of 15.
    - Otherwise, take the screen poses with `ARM_STOW_DEG`'s gripper opening, within that of 15, that pass every
      rule of `stow_rules()` but `"rule 5 torque"` **[F8]**. For each, find the least m such that
      `rest_hold(q, item_kg=−m/1000).ok` (bisection to 0.1 g, up to 500 g), and keep the least: `(m, pose, least)`.
    - `(None, None, least)` when no such pose exists or none passes within 500 g. Never an infinite gap.
  - `ARM_STOW_WEIGHT_ROW = "arm stow: grams off the gripper for a 15 deg camera"`. It is reported (not hard). Its
    value gives one of these, then the stow's own camera pitch **[F2]**:
    - with grams: the grams and that pose;
    - without, and `least_pitch` more than `STOW_FLEX_STEP_DEG / 2` over 15: "no 15 deg pose: the camera is >=
      <least_pitch:.1f> deg down at roll <the stow's roll:g> (CAMERA_TILT_DEG <P.CAMERA_TILT_DEG:g>)";
    - without, otherwise: "no 15 deg pose passes by weight alone (up to 500 g)".

    The words are the ruling's, in `cad/checks.py`'s ASCII "deg".
  - `ARM_STOW_DEG = stow_search()`, its last entry the gripper: `open_gripper_deg()`, or `closed_gripper_deg()` when no
    open pose passes **[SR10]**.

- [ ] **Step 1: Write the failing tests** in `tests/cad/test_arm.py`:
  - `test_stow_grid`: two arrays, steps 5 and 1, inside `joint_limits()`, and `STOW_ROLLS_DEG` holds −90 and 90
    (P14). The message says the camera keeps D5's |y| band only near ±90°.
  - `test_stow_gripper_degs` **[SR10]**: `stow_gripper_degs() == (open_gripper_deg(), closed_gripper_deg())`.
  - `test_screen_poses_sit_on_the_rest`:
    - every pose's elbow is `ARM_REST_SEAT_DEG`, its gripper one of `stow_gripper_degs()` and its pan `STOW_PAN_DEG`;
    - the poses are sorted by `_rank_key`, every open pose before every closed one.
  - `test_rank_key_orders_the_poses` **[F20]**: synthetic `ScreenPose`s sorted by `_rank_key`. An open pose at pitch
    20.0 comes before a closed one at 15.1. Within one opening, 15.4 before 14.2 before 20.0 (|pitch − 15|), and of
    two at 15.4, CoM 100 before 200. (The real screen may hold no closed pose, so the test above can be vacuous.)
  - `test_screen_poses_point_forward`: every pose passes `forward_ok(approach_axis(q))` and
    `look_axis_ok(look_axis(q))`. C8's `test_screen_poses_look_ahead` moves to `ScreenPose`.
  - `test_screen_rest_ok_is_rest_hold`: 20 sampled screen poses (seed 0), `rest_ok == rest_hold(q).ok`.
  - `test_search_ranks_by_the_camera_pitch(monkeypatch)` **[F9]**:
    - `stow_screen` → three poses, listed out of rank order: (pitch 20.0, CoM 100, passes), (15.4, 300, fails),
      (14.2, 200, passes), each with `rest_ok` True;
    - `stow_passes` per that;
    - the result is the 14.2 pose, since `stow_search` re-sorts by `_rank_key`.
  - `test_search_falls_back_and_reports_the_gap(monkeypatch)` (Review Focus 4) **[F9]**:
    - `stow_screen` → synthetic poses at one opening, one at pitch 15.0 and the others at 18.5 and up; one dict
      gives each pose's pitch to the stubs and to `look_pitch_deg`;
    - `cad.arm_rest.rest_hold`'s stub passes when the pose is more than 3° from 15 or `−item_kg × 1000 ≥ 38`, and
      every other rule of `stow_rules()` passes;
    - the search returns the passing pose nearest 15 (the 18.5 one);
    - with `P.ARM_STOW_DEG` patched to that result, `stow_weight_gap()` is 38.0 ± 0.1 g, its pose the 15.0 one, its
      `least_pitch` 15.0.
  - `test_weight_gap_without_a_15_pose(monkeypatch)` **[F2]**: `stow_screen` → poses at pitch 19.98 and 21.0 only,
    roll −90, with a dict of their pitches for `look_pitch_deg`; `ARM_STOW_DEG` is the first. `stow_weight_gap()` is
    `(None, None, 19.98)`, and the row's value contains "no 15 deg pose", ">= 20.0 deg down at roll -90" and
    "CAMERA_TILT_DEG 20".
  - `test_search_falls_back_to_the_closed_gripper(monkeypatch)` (Review Focus 6, **[SR10]**). `stow_screen` gives two
    poses in screen order, each with `rest_ok` True: an open one at pitch 20.0, then a closed one at 15.1.
    - Both pass: the result is the open pose, its last entry `open_gripper_deg()`.
    - Only the closed one passes: the result is the closed pose, its last entry `closed_gripper_deg()`.
  - `test_search_names_the_closest_when_nothing_passes(monkeypatch)`: all fail, and the `ValueError` contains the
    first pose's `_q_text` and `"rule 5"`.
  - `test_weight_gap_is_zero_at_15(monkeypatch)`: `grams` 0.0, `pose` `ARM_STOW_DEG`.
  - `@needs_steps test_stow_is_the_search_result`, `test_stow_screen_keeps_the_stow` and `test_stow_clear_and_boxed`
    (S0's list; the last rewritten in S4) now pass.

  And the tests it breaks **[F5]**:
  - `test_stow_screen_keeps_the_stow`, `test_look_ahead_counts_blockers`, `test_look_blockers_cull_nothing_that_hides`
    and `test_screen_poses_look_ahead` read `ScreenPose.q`, not `for _, q in stow_screen()`.
  - `test_screen_drops_self_contact`: `stow_grid()` is (lift, flex). It asserts FOLDED's lift and flex on them, not
    its elbow (the screen's elbow is the seat), and keeps its `self_clear` asserts.
  - `test_stowed_gripper_is_closed` becomes `test_stowed_gripper_is_a_stow_opening`: `ARM_STOW_DEG[-1]` is one of
    `stow_gripper_degs()`; its length and `stow_pose()` asserts stay.
  - `test_stow_search_reports_the_stance_reading`: its strings follow the new message (the stance count stays), and
    `cands[0]` is the first by `_rank_key`.
  - `test_arm_rows` adds `ARM_STOW_WEIGHT_ROW` to its reported list.
- [ ] **Step 2: Run them.** `PYTHONPATH=. python -m pytest tests/cad/test_arm.py -k "grid or gripper_degs or screen or rank or search or gap or stow_opening" -v`
  fails.
- [ ] **Step 3: Implement, then search.**
  - `PYTHONPATH=. python -c "from cad import arm; print(arm.stow_search()); print(arm.stow_weight_gap())"`.
  - **If it raises, stop and report its message.**
  - Expect, from the pre-flight scan: roll −90, the jaws open, the approach about 0–1° down, the camera about
    20–21° down, the lift −80 to −100 by the CoM, the gripper 10–23 mm past the feet, and `stow_weight_gap()` with no
    grams (F2).
  - Set `ARM_STOW_DEG`, regenerate `mass_properties.json`, and add the row.
  - Note the pose, the gripper's opening (open or closed, SR10), the camera's pitch, the reach, the jaws' |y| and
    lowest z, `rest_hold`'s numbers and the weight row's text.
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
  - `hexapod/sim.py`: `set_arm_torque_limits`, `reset`, `rest_force`, `contacts`;
  - `hexapod/arm.py`: `PickScript._script` lifts the caps first and restores them last **[F6]**.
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
  - **`PickScript._script`** **[F6, ruling SR6]**: its first line is `sim.set_arm_torque_limits(None)`. After its last
    `_wait(PICK_SETTLE)` comes `sim.set_arm_torque_limits(stow_torque_limits())`. Otherwise the pick and hold tests
    would run on `reset()`'s caps. S7 changes the moves between, not these two.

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
  - `test_arm_specs.py::test_pick_lifts_the_stow_caps` **[F6, moved from S7]**:
    - during "above", the arm's forcerange is the built range;
    - at the end, ±`stow_torque_limits()`.
  - Update the tests that assert the stowed arm touches nothing (`test_stand_keyframe_holds_the_stow`,
    `test_reset_stows_and_lets_go`, the payload test) to `skip_rest=True`.

  And the test it breaks **[F6]**: `test_holding_150g_every_zone_point` calls `sim.set_arm_torque_limits(None)` after
  each `reset()`. It measures the sustained torque, not the stow; capped, its lift reads 0.25 against its `> 0.3`.
  Don't weaken it (a hard-stop area).
- [ ] **Step 2: Run them.** `PYTHONPATH=. python -m pytest tests/test_arm_model.py tests/test_arm_specs.py -k "rest or stow or walks or seat" -v`
  fails.
- [ ] **Step 3: Implement.**
- [ ] **Step 4: Run the tests.**
  - The Step 2 command passes. **If a walking run fails, stop and report:** the worst joint deviation, the seated
    share, and each servo's mean against its cap.
  - Then `PYTHONPATH=. python -m pytest tests/test_arm_model.py tests/test_arm_specs.py tests/test_walk.py
    tests/test_gaits.py -q` passes.
- [ ] **Step 5: Commit** `hexapod/model_builder.py`, `hexapod/sim.py`, `hexapod/arm.py` and the tests, as
  `feat(sim): the stowed arm walks seated on its rest, its servos on their stow caps, lifted for the pick`.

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
  - **`PickScript._script`** (S6's caps lift first and go back on last; F6):
    - After S6's `sim.set_arm_torque_limits(None)`: `_move(stow)`, then `_move(unfold_pose())`, still in phase
      "stow".
    - Then "above" as before. On the way the jaws go from the stow's opening to `PICK_OPEN` (25°, unchanged), so
      from an open stow they close to it (SR10). The script's comment "the jaws open on the way" says so.
    - It ends with "above", then `_move(unfold_pose())` **[F7]**: the waypoint at the stow's own opening, so for an
      open stow the jaws reopen there, with the elbow still `PICK_UNFOLD_DEG` off the rest. Then `_move(stow)`,
      which moves the elbow alone, `_wait(PICK_SETTLE)`, and S6's caps.
    - `PICK_PHASES` is unchanged.
  - `cad.arm.unfold_path(target_xy=(300.0, 0.0)) -> np.ndarray`: (n, 6) deg, the joint path stow → unfold → "above",
    with no joint stepping more than 1° between samples. The gripper starts at the stow's opening (SR10).
    - "Above" is `grasp_ik` at the target, `PICK_ABOVE` up, the jaws `PICK_OPEN`, as the script reaches.
    - Each leg is linear in joint space, as `_move`'s path is.
    - The return retraces it backwards (F7), so one path covers both ways, the waypoint at the stow's opening (96°
      for an open stow) included.
  - `cad.arm.unfold_path_clears() -> tuple[bool, str]`: every sample's boxes keep 0 mm (touch nothing) from these,
    and the text names the closest sample and pair:
    - `_pick_robot() + _base_items()`' oriented boxes;
    - themselves (`self_clear`).

- [ ] **Step 1: Write the failing tests:**
  - `test_arm_specs.py::test_pick_unfolds_elbow_first`:
    - record the arm targets each step of a pick at (300, 0);
    - leaving: the elbow target reaches `unfold_pose()`'s before any other joint's target leaves the stow by more
      than 0.5°;
    - returning: every other joint is back within 0.5° before the elbow's target closes past the unfold angle. The
      gripper counts: it reaches the stow's opening at the waypoint (F7).
  - `test_pick_lifts_the_stow_caps` is S6's now (F6).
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
- [ ] **Step 5: Commit** `hexapod/arm.py`, `cad/arm.py` and the tests, as `feat(arm): the pick unfolds elbow-first
  and folds back onto the rest`.

---

### Task S8: The README and the hand-over to Fin-Ray Task 8

**Files:**
- Modify: `README.md` (the arm section), `cad/README.md` if it describes the stow or D4.

- [ ] **Step 1: The README.** Write in plain words:
  - **the fold:** why it folds (the camera sees ahead; the elbow rests), the pose, and the gripper reaching up to
    80 mm past the front feet;
    - the open jaws stand out to about ±112 mm, past the 60 mm band, above the legs (the user's decision of
      2026-12-06, F1); mind what rides beside the robot;
  - **the rest pad:** print it in TPU (the foot class); where it bonds and with what (`ARM_REST_PAD_BOND`, F13); no
    official part is modified;
  - **on the robot:** while stowed, set each arm servo's torque limit to `stow_torque_fractions()` of its stall,
    through the STS3215's torque-limit register, then back to full before unfolding;
    - unfold elbow-first, fold back in reverse;
    - command the elbow at the seat, never past it;
  - **the camera's pitch** **[F2]:** the stow's, about 20° down. At roll −90 the camera looks `CAMERA_TILT_DEG` (20°)
    below the gripper's approach, which points down, so 15° is out of reach whatever the gripper weighs; the user
    accepted ~20° (2026-12-06). The weight row says "no 15 deg pose" with the least pitch; only a smaller tilt
    (C3–C8) would reach 15°. The spec's levers still lower the wrist's load;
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
  - the jaws' largest |y| and their lowest z past ±60, against `ARM_STOW_JAW_HALF_Y` and the legs' top + 3 (F1);
  - the pad: its link, size, thickness, seat and bond;
  - `rest_hold`: each joint against its cap, the push and the F range;
  - the weight row: the grams and pose, or "no 15 deg pose" with the least pitch (F2);
  - both walking runs: worst deviation, seated share, mean torques;
  - the unfold angle, and the path's closest pair;
  - the failing tests, all Fin-Ray Task 8's.
