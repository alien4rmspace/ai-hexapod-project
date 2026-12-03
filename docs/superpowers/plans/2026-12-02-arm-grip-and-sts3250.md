# Arm grip and STS3250 shoulder lift Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Two changes.
- Hold the SO-101's pan STS3215 in `arm_base` and `arm_base_collar` with no play, using crush ribs.
- Make the arm's shoulder lift an STS3250 everywhere it matters: the servo specs, the masses, the torque
  checks, the stow, both MuJoCo models and the BOM.

**Architecture:**
- **The servo choice:** one `params.py` constant, `ARM_LIFT_SERVO`, names the shoulder lift's servo.
  `hexapod.config` maps the arm's joints to servo specs from it. `cad.so101.links()` adds the STS3250's
  extra mass to the official `shoulder` link.
- **The ribs:** a small module, `cad/parts/crush_rib.py`, makes the ribs. Each base part lists its own
  ribs (`ribs(pan_z)`) and fuses them on. `cad.arm` checks that the ribs, and only the ribs, crush the
  servo, and reports their load.

**Tech Stack:** Python 3.13, build123d (CAD), MuJoCo (sim), numpy, pytest.

**Spec:** `docs/superpowers/specs/2026-12-02-arm-grip-and-sts3250-design.md`. It amends
`docs/superpowers/specs/2026-12-02-so101-arm-design.md`; read both.

## Global Constraints

- **Branch.** Work on a new branch `arm-grip-sts3250` off `main`, set up with
  `superpowers:using-git-worktrees`. Nothing is pushed or merged.
- **Never commit `reminder notes.txt`.** Stage files by explicit path, never `git add -A` or
  `git add .`.
- **`params.py`:**
  - it stays stdlib-only, and every dimension is named in it with a comment;
  - after every edit to it, regenerate and commit `cad/out/mass_properties.json` in the same task (R-F):
    `python -c "from cad.build import write_mass_report; write_mass_report()"`.
- **`cad/so101.py` stays stdlib-only** (`tests/cad/test_so101.py::test_so101_is_stdlib_only`).
- **Fasteners and print rules:** M3 screws and nuts only; PETG; the existing print rules (overhang ≤
  `PRINT_OVERHANG_DEG` 45°, bed fit).
- **Ribs:** they keep the base's and the collar's outlines. The collar stays inside
  `ARM_COLLAR_ENVELOPE`.
- **The pick's 20° lean stays** (`hexapod.arm.IK_LEAN_DEG`). Only its comment changes.
- **The stow's rules (D5) are unchanged.** Only the torque cap becomes per joint: 25 % of each joint's
  own sustained torque.
- **Spec values:**
  - STS3250: 4.90 N·m stall, 7.87 rad/s, 0.50 sustained, 74.5 g;
  - STS3215: 2.94 N·m, 4.72 rad/s, 0.33, 55 g;
  - `FIT_CRUSH` = 0.2 mm per side;
  - shock factor ×2 on the worst pick's tipping.
- **Deviation from the design** (flag it to the user at hand-off): the design's G1 compares the ribs'
  bearing stress with `PETG_STRENGTH_MPA` (14 MPa, the layer-bond strength). The ribs are vertical and
  pushed sideways, along their layers, so this plan compares with the printed in-layer yield,
  `PETG_YIELD_MPA` = 47.0, from the same Prusament datasheet. The rib defaults below pass against 47
  but not against 14.
- **Tests and build:**
  - every test passes: `python -m pytest tests -q`;
  - every hard check passes: `python -m cad.build`;
  - on a clone without the vendor STEPs, the rows that need them fail naming
    `python -m cad.vendor_fetch so101`, and their tests skip.

## Review Focus

Five cases no task's main tests exercise, each pinned by an added test in the task named:

1. **A fresh clone without the vendor STEPs.** The crush-rib row fails naming the fetch command
   instead of crashing (Task 6, `test_rib_row_without_steps`).
2. **`plot_log.py` on a bare-robot log** (no arm columns). It plots the three leg panels only and
   doesn't fail on the per-servo arm grouping (Task 1, `test_plot_log_bare_robot` in
   `tests/test_arm_model.py`).
3. **`arm_servo()` given an actuator name** (`"arm_shoulder_lift"`) or a leg joint. It raises
   ValueError rather than quietly returning the STS3215 (Task 1, `test_arm_servo_by_joint_name`).
4. **A rib landing on a recess or edge of the real housing** instead of a flat face. Its measured
   crush falls short of the design, and the rib row fails (Task 6,
   `test_ribs_crush_the_servo_as_designed`; the 10 % band is the guard).
5. **The re-searched stow failing in the sim** while the static checks pass: arm joints off the stow
   by more than 5°, or contacts while walking. Task 4 runs the sim's walking tests before it commits,
   and stops and reports instead of tuning.

---

### Task 1: A servo spec per arm joint

**Files:**
- Modify: `cad/params.py` (the arm block, near `ARM_ITEM_MASS_G`)
- Modify: `hexapod/config.py:33-36,79-82` (specs, the `arm_servo` field)
- Modify: `hexapod/model_builder.py:9-11,233-243,365-367`
- Modify: `hexapod/telemetry.py:16-23`
- Modify: `cad/urdf.py:365-381`
- Modify: `plot_log.py:51-56`
- Test: `tests/test_config.py`, `tests/test_arm_model.py`, `tests/cad/test_urdf.py`

**Interfaces:**
- Produces:
  - `cad.params.ARM_LIFT_SERVO: str = "sts3250"` (a `VENDOR` key).
  - `hexapod.config.SERVO_SPECS: dict[str, ServoSpec]`, `{"sts3215": STS3215, "sts3250": STS3250}`.
  - `hexapod.config.arm_servos() -> tuple[ServoSpec, ...]`: one per `so101.joint_names()` entry, in that
    order. `shoulder_lift` is `SERVO_SPECS[P.ARM_LIFT_SERVO]`; the rest are `STS3215`.
  - `hexapod.config.arm_servo(joint: str) -> ServoSpec`: by official joint name. Raises ValueError for
    any other name.
  - `RobotConfig.arm_servo` (the field) is removed.

- [ ] **Step 1: Write the failing tests**

  In `tests/test_config.py`, replace `test_arm_defaults`' servo line, and add:

  ```python
  from hexapod.config import STS3215, STS3250, arm_servo, arm_servos

  def test_arm_defaults():
      cfg = RobotConfig()
      assert cfg.arm and cfg.arm_item is None
      assert [s.name for s in arm_servos()] == ["STS3215", "STS3250", "STS3215", "STS3215", "STS3215", "STS3215"]
      ...  # the existing arm_item_mass assertions stay

  def test_arm_servo_by_joint_name():
      assert arm_servo("shoulder_lift") is STS3250 and arm_servo("gripper") is STS3215
      for bad in ("arm_shoulder_lift", "femur", ""):
          with pytest.raises(ValueError):
              arm_servo(bad)
  ```

  In `tests/test_arm_model.py`:
  - **`test_arm_joints_use_the_servo_model`:** take `s = arm_servo(joint)` per joint and assert
    `forcerange == [-s.stall_torque, s.stall_torque]`,
    `gainprm[0] == s.stall_torque / radians(cfg.servo_stall_error_deg)` and
    `dof_damping == s.stall_torque / s.no_load_speed`.
  - **`test_monitor_takes_each_servo_by_name`:** use `cfg = RobotConfig()` and
    `servos = [*cfg.servos()] * 6 + list(arm_servos())`.

  In `tests/cad/test_urdf.py:154`, assert each `arm_{j}` limit's effort and velocity equal
  `arm_servo(j)`'s.

  In `tests/test_arm_model.py`, next to `test_log_has_arm_columns` and using its `_run` helper and its
  `sys.argv` monkeypatch:
  - spy on `plot_log.plt.subplots` (a wrapper that records its first argument, the panel count, and
    calls through);
  - in `test_log_has_arm_columns`, assert 5 panels: 3 leg servos plus "arm" for the STS3215s and for
    the STS3250;
  - add `test_plot_log_bare_robot`: a 0.1 s log from `Simulation(RobotConfig(arm=False), log_path=...)`.
    `plot_log.main()` writes the PNG with 3 panels.

- [ ] **Step 2: Run the tests to see them fail**

  Run:
  `python -m pytest tests/test_config.py tests/test_arm_model.py -q -k "defaults or servo or monitor or plot_log or log_has"`

  Expected: FAIL, with ImportError on `arm_servo` / `arm_servos`.

- [ ] **Step 3: Implement**

  - **`params.py`:** add `ARM_LIFT_SERVO = "sts3250"`, commented: the arm's shoulder-lift servo (a
    VENDOR key; spec S1 of the 2026-12-02 grip and STS3250 design, from the user's parts sheet); the
    other five are the official model's STS3215.
  - **`hexapod/config.py`:**
    - add `SERVO_SPECS`, `arm_servos()` and `arm_servo(joint)` after `STS3250`;
    - delete the `arm_servo` field and its comment from `RobotConfig`.
  - **`model_builder`:** use `arm_servo(link.joint)` for each arm joint's damping, and
    `arm_servo(name.removeprefix("arm_"))` in the actuator loop. Update the docstring's
    `(cfg.arm_servo)`.
  - **`telemetry.servo_for`:** for `arm_` actuators, return `arm_servo(actuator.removeprefix("arm_"))`.
  - **`cad/urdf.py::_arm`:** per-joint `arm_servo(link.joint)` effort and velocity.
  - **`plot_log.py`:** group the arm actuators by servo, one panel per distinct spec, each
    `(spec, "arm", actuators)` in first-seen order. The ylabel then reads "arm (STS3215)" and
    "arm (STS3250)". With no arm columns, no arm panel. Give each arm panel its own legend, as the
    last panel has now.
  - **Regenerate `mass_properties.json`** (Global Constraints).

- [ ] **Step 4: Run the tests to see them pass**

  Run the Step 2 command, plus `tests/cad/test_urdf.py tests/test_telemetry.py`.

  Expected: PASS.

- [ ] **Step 5: Commit**

  ```bash
  git add cad/params.py cad/out/mass_properties.json hexapod/config.py hexapod/model_builder.py hexapod/telemetry.py cad/urdf.py plot_log.py tests/test_config.py tests/test_arm_model.py tests/cad/test_urdf.py
  git commit -m "feat(arm): a servo spec per arm joint, the shoulder lift an STS3250"
  ```

### Task 2: The shoulder link carries the STS3250's mass

**Files:**
- Modify: `cad/params.py` (after `ARM_COLLISION`)
- Modify: `cad/so101.py` (docstring, `links()`)
- Test: `tests/cad/test_so101.py`

**Interfaces:**
- Consumes: `P.ARM_LIFT_SERVO` (Task 1).
- Produces:
  - `cad.params.ARM_LIFT_SERVO_AT = ARM_COLLISION["shoulder"][0][2]`: mm, the shoulder link's
    frame, the shoulder-lift servo's box centre, `(-30.4, 0.0, -41.7)`.
  - `cad.so101.official_links() -> tuple[Link, ...]`: the XML as parsed; today's `links()`, renamed.
  - `cad.so101.links() -> tuple[Link, ...]` (cached): `official_links()` with the `shoulder` link's
    inertial plus a point mass of
    `(P.VENDOR[P.ARM_LIFT_SERVO].mass_g - P.STS3215_MASS_G) / 1000` kg (0.0195) at
    `ARM_LIFT_SERVO_AT / 1000` m (parallel axis). Every other link is unchanged.

  Every existing caller of `links()` (config, model_builder, urdf, cad.arm, cad.build,
  hexapod.arm) then gets the fitted arm with no edit. `joint_names()` and `site()` are unchanged.

- [ ] **Step 1: Write the failing tests**

  In `tests/cad/test_so101.py`:

  ```python
  def test_arm_mass_above_the_base():
      assert sum(l.inertial.mass for l in so101.official_links() if l.name != "base") == pytest.approx(0.485006, abs=1e-6)
      assert sum(l.inertial.mass for l in so101.links() if l.name != "base") == pytest.approx(0.485006 + 0.0195, abs=1e-6)

  def test_shoulder_carries_the_sts3250():
      from cad import mass_report
      off = {l.name: l for l in so101.official_links()}
      fit = {l.name: l for l in so101.links()}
      assert P.ARM_LIFT_SERVO_AT == pytest.approx((-30.4, 0.0, -41.7))
      want = mass_report.combine([off["shoulder"].inertial,
                                  Inertial(0.0195, tuple(v / 1000 for v in P.ARM_LIFT_SERVO_AT), (0.0,) * 6)])
      got = fit["shoulder"].inertial
      assert got.mass == pytest.approx(want.mass, abs=1e-12)
      assert got.com == pytest.approx(want.com, abs=1e-12) and got.inertia == pytest.approx(want.inertia, abs=1e-12)
      assert all(fit[n] == off[n] for n in off if n != "shoulder")
  ```

- [ ] **Step 2: Run them to see them fail**

  Run: `python -m pytest tests/cad/test_so101.py -q`

  Expected: FAIL (`official_links` undefined).

- [ ] **Step 3: Implement**

  - In `cad/so101.py`:
    - rename `links()` to `official_links()`;
    - add the cached `links()`, and a stdlib helper
      `_plus_point_mass(i: Inertial, kg: float, at: tuple[float, float, float]) -> Inertial`, using
      the same tensor convention as `cad.mass_report.combine`: fullinertia is Ixx Iyy Izz Ixy Ixz Iyz,
      with off-diagonals as matrix entries;
    - import `cad.params as P` (stdlib-only);
    - update the docstring: `links()` is the arm as fitted on the hexapod (spec S1),
      `official_links()` the XML as parsed.
  - Add `ARM_LIFT_SERVO_AT` to `params.py`, then regenerate `mass_properties.json`.

- [ ] **Step 4: Run the tests to see them pass**

  Run: `python -m pytest tests/cad/test_so101.py tests/test_arm_kinematics.py tests/test_config.py tests/cad/test_build.py::test_bom_from_the_cad -q`

  Expected: PASS. `test_holding_torques_match_mujoco` compares with the official XML. It still
  passes, because the shoulder's mass loads only the pan, which holds no gravity torque on a level
  base. The BOM test's so101 row takes its mass from `links()`.

- [ ] **Step 5: Commit**

  ```bash
  git add cad/params.py cad/so101.py cad/out/mass_properties.json tests/cad/test_so101.py
  git commit -m "feat(arm): the shoulder link carries the STS3250's extra 19.5 g"
  ```

### Task 3: Torque limits per arm joint in the CAD's checks

**Files:**
- Modify: `cad/arm.py:39,47,697-712,770-773,823,836,1033-1058`
- Modify: `cad/checks.py:1247-1335` (stow and pick rows' tests and texts)
- Modify: `hexapod/arm.py:50-53` (the `IK_LEAN_DEG` comment only)
- Test: `tests/cad/test_arm.py`

**Interfaces:**
- Consumes: `hexapod.config.arm_servos()` (Task 1).
- Produces:
  - **`cad.arm.sustained_torques() -> np.ndarray`:** shape (6,), N·m, in `ARM_JOINTS` order, each
    joint's `sustained_fraction * stall_torque`. It replaces `sustained_torque()`, which is
    deleted.
  - **`cad.arm.stow_torque_limits() -> np.ndarray`:** `P.ARM_STOW_TORQUE_FRAC * sustained_torques()`.
    It replaces `stow_torque_limit()`, which is deleted.
  - **`cad.arm.stow_torque(q_deg) -> tuple[float, float, str]`:** `(|tau|, limit, joint)` of the
    joint with the largest |tau| / its limit.
  - **`cad.arm.held_torque(q_rad, kg, at_centre=False) -> tuple[float, float, str]`:**
    `(|tau|, sustained, joint)` of the joint with the largest |tau| / its sustained torque.
  - **`cad.arm.heaviest_item(...)`:** same signature, now with each joint's own limit.

- [ ] **Step 1: Write the failing tests**

  In `tests/cad/test_arm.py`:
  - replace `SUSTAINED` with
    `SUSTAINED = np.array([s.sustained_fraction * s.stall_torque for s in arm_servos()])`;
  - drop the `STS3215` import;
  - make the following changes.

  ```python
  def test_sustained_torques_follow_each_joints_servo():
      assert arm.sustained_torques() == pytest.approx(SUSTAINED)
      assert arm.sustained_torques()[harm.ARM_JOINTS.index("shoulder_lift")] == pytest.approx(2.45)
      assert arm.sustained_torques()[harm.ARM_JOINTS.index("elbow_flex")] == pytest.approx(0.9702)

  def test_stow_holding_torque():
      tau = np.abs(harm.holding_torques(np.radians(P.ARM_STOW_DEG)))
      assert (tau <= P.ARM_STOW_TORQUE_FRAC * SUSTAINED).all()
      t, lim, joint = arm.stow_torque(P.ARM_STOW_DEG)
      k = harm.ARM_JOINTS.index(joint)
      assert lim == pytest.approx(P.ARM_STOW_TORQUE_FRAC * SUSTAINED[k]) and t == pytest.approx(tau[k])
      assert t / lim == pytest.approx((tau / (P.ARM_STOW_TORQUE_FRAC * SUSTAINED)).max())

  def test_150g_within_sustained_at_every_pick():
      for _, r in arm.pick_poses():
          assert (np.abs(harm.holding_torques(r.q, P.ARM_ITEM_MASS_G / 1000)) <= SUSTAINED).all()
  ```

  In `test_item_torques_add_up`:
  - assert `abs(tau[k]) == pytest.approx(SUSTAINED[k], rel=1e-9)` for the returned joint's index
    `k`, and `(np.abs(tau) <= SUSTAINED * (1 + 1e-9)).all()`;
  - keep the last assertion (tool point vs held centre within 0.01 kg) only while
    `arm.heaviest_item(False)[2] == "shoulder_lift"`. Otherwise delete it and its comment: it held
    only because the 20 mm offset runs along the shoulder lift's axis.

- [ ] **Step 2: Run them to see them fail**

  Run: `python -m pytest tests/cad/test_arm.py -q -k "sustained or stow_holding or 150g or item_torques"`

  Expected: FAIL (`sustained_torques` undefined).

- [ ] **Step 3: Implement**

  In `cad/arm.py`:
  - `stow_passes` uses `tau <= limit` from `stow_torque`;
  - `stow_screen` keeps a pose when
    `(np.abs(arm_screen.holding_torques_many(frames)) <= stow_torque_limits()).all(1)`;
  - `heaviest_item` uses `limits[k]` per joint;
  - update the module docstring's lines 39 and 47.

  In `cad/checks.py`:
  - **The stow torque row:** `ok = tau <= limit`; its text reads
    `f"{tau:.3f} N*m at {joint} (ARM_STOW_TORQUE_FRAC {frac:g} of its {name}'s sustained {sust:.3f}: {limit:.3f}) at {pose}"`,
    with `name = arm_servo(joint).name`.
  - **`PICK_TORQUE_ROW`:** the worst pose by ratio; `ok = tau <= sustained`; text
    `"(its {name}'s sustained {sustained:.3f})"`.
  - **`PICK_HEAVIEST_ROW`:** compare `c_tau` with its own joint's sustained torque.

  In `hexapod/arm.py`, reword the `IK_LEAN_DEG` comment: the lean was chosen when the shoulder lift
  was an STS3215 (1.04 N·m pointing straight down against its 0.97 sustained). With the STS3250
  (2.45 sustained) straight down would pass. The lean stays so the pick's poses and its script
  don't change (spec S1).

- [ ] **Step 4: Run them to see them pass**

  Run: `python -m pytest tests/cad/test_arm.py -q --deselect tests/cad/test_arm.py::test_stow_search`

  Expected: PASS. `test_stow_search` may fail now, since the per-joint cap can let new poses pass.
  Task 4 re-measures it.

- [ ] **Step 5: Commit**

  ```bash
  git add cad/arm.py cad/checks.py hexapod/arm.py tests/cad/test_arm.py
  git commit -m "feat(arm): torque checks against each arm joint's own servo"
  ```

### Task 4: Re-measure the stow

**Files:**
- Modify: `cad/params.py` (`ARM_STOW_DEG` and its comment), `cad/out/mass_properties.json`
- Test: `tests/cad/test_arm.py::test_stow_search` and the sim's walking tests (no new test)

**Interfaces:**
- Consumes: `cad.arm.stow_search()` with Task 3's caps.
- Produces: `P.ARM_STOW_DEG`, possibly new.

- [ ] **Step 1: Run the search.** It needs the SO-101 STEPs; run it in the background, as it can take
  minutes.

  Run: `python -c "from cad import arm; print(arm.stow_search())"`

  Expected: a 6-tuple of degrees. Record it and today's
  `ARM_STOW_DEG = (0.0, -70.0, 45.0, -95.0, 0.0, -10.0)`.

- [ ] **Step 2: Update `ARM_STOW_DEG`** to the search's result, if it differs.
  - Update its comment's figures: clearance, forward reach, CoM. They come from
    `python -m cad.build --checks-only`'s stow rows, run once the constant has changed.
  - Regenerate `mass_properties.json`.

- [ ] **Step 3: Run the stow and walking tests**

  Run: `python -m pytest tests/cad/test_arm.py tests/test_arm_specs.py tests/test_walk.py tests/test_arm_model.py -q`

  Expected: PASS. If a sim walking test fails, **stop and report** the failing test and the new pose
  to the controller. Don't tune the search or the rules.

- [ ] **Step 4: Commit**

  ```bash
  git add cad/params.py cad/out/mass_properties.json
  git commit -m "feat(arm): stow re-measured with per-joint torque caps"
  ```

  If the pose didn't change, commit only a refreshed `mass_properties.json`, or nothing.

### Task 5: Crush ribs on the arm base and the collar

**Files:**
- Modify: `cad/params.py` (fits and the arm-base block)
- Create: `cad/parts/crush_rib.py`
- Modify: `cad/parts/arm_base.py` (docstring, `ribs`, `make`), `cad/parts/arm_base_collar.py` (docstring, `ribs`, `make`)
- Test: `tests/cad/test_arm_base.py`

**Interfaces:**
- Produces, in `params.py`:
  - `FIT_CRUSH = 0.2`: the crush ribs' interference per side;
  - `CRUSH_RIB_W = 1.0`: the root width, 2 × `PRINT_LINE_W` (0.84) rounded up;
  - `CRUSH_RIB_H = SERVO_CLEAR + FIT_CRUSH` (= 0.7): the apex off its wall;
  - `CRUSH_RIB_LEAD = 2.0`: the lead-in length, over which the apex rises from 0;
  - `ARM_COLLAR_RIB_X = (0.0, 15.0)`: servo x of the collar's side ribs, each side;
  - `ARM_COLLAR_RIB_Y = (-6.0, 6.0)`: y of the collar's near-end ribs;
  - `ARM_TOWER_RIB_X = (29.5, 33.5)`: servo x of the tower's side-wall ribs, each side;
  - `ARM_TOWER_RIB_Y = (-9.0, -5.0, 5.0, 9.0)`: y of the tower's rear-wall ribs, either side of the
    lead slot.

  Comment each as G1. The four station tuples are "measured" in the sense that Task 6's crush check
  proves each lands on a flat housing face.
- Produces, in `cad/parts/crush_rib.py`:
  - **`class Rib(NamedTuple)`:** fields `label: str`, `plane: Plane` and `length: float`. The plane's
    origin is on the wall face at the rib's centre line, at the end the mating part enters. Its
    `x_dir` runs along the rib away from that end, and its `z_dir` points out of the wall, toward the
    servo.
  - **`solid(r: Rib) -> Part`:** a triangular prism, root `CRUSH_RIB_W` across local y at local
    z = 0, apex at z = `CRUSH_RIB_H`, along x from 0 to `r.length`. The apex height ramps linearly
    from 0 at x = 0 to `CRUSH_RIB_H` at x = `CRUSH_RIB_LEAD`, so the root width is constant and the
    section shrinks only in height.
  - **`designed_crush(r: Rib) -> float`:** mm³ of `solid(r)` beyond local z = `SERVO_CLEAR` (the
    nominal housing face), computed by intersecting with a box.
- Produces, in the parts:
  - **`arm_base.ribs(pan_z: float) -> list[Rib]`.** Two side-wall ribs per side at `ARM_TOWER_RIB_X`,
    on the faces at y = ±(`ARM_PAN_HOUSING[1] + SERVO_CLEAR`). Four rear-wall ribs at
    `ARM_TOWER_RIB_Y`, on the face at servo x `ARM_PAN_HOUSING[0] + SERVO_CLEAR`. Each runs from the
    tower's top (the lead-in end: `x_dir` down) to the seat level, `mouth` in `make`.
  - **`arm_base_collar.ribs(pan_z: float) -> list[Rib]`.** Side ribs at `ARM_COLLAR_RIB_X` each side.
    Near-end ribs at `ARM_COLLAR_RIB_Y`, on the face at servo x
    `-(STS3215_GEOM.shaft_from_end + SERVO_CLEAR)`. Each runs the collar's height from its underside
    (the lead-in end: `x_dir` up, the collar slides down over the servo).
  - **Labels:** `"<part> <face> <station>"`, for example `"arm_base rear y +5"`.
  - **`make(pan_z)`** in both parts fuses `solid(r)` for every rib after the pocket cuts.

- [ ] **Step 1: Write the failing tests**

  In `tests/cad/test_arm_base.py`:

  ```python
  from cad.parts import crush_rib

  def _test_rib(length=20.0):
      return crush_rib.Rib("t", Plane(origin=(0, 0, 0), x_dir=(1, 0, 0), z_dir=(0, 0, 1)), length)

  def test_rib_shape():
      r = _test_rib()
      bb = crush_rib.solid(r).bounding_box()
      assert bb.size.X == pytest.approx(20.0) and bb.size.Y == pytest.approx(P.CRUSH_RIB_W)
      assert bb.size.Z == pytest.approx(P.CRUSH_RIB_H) and P.CRUSH_RIB_H == pytest.approx(0.7)
      assert crush_rib.solid(r).volume == pytest.approx(
          0.5 * P.CRUSH_RIB_W * P.CRUSH_RIB_H * (20.0 - P.CRUSH_RIB_LEAD / 2), rel=1e-6)
      full = 0.5 * P.CRUSH_RIB_W * P.FIT_CRUSH ** 2 / P.CRUSH_RIB_H       # the tip's section past SERVO_CLEAR
      assert full * (20.0 - P.CRUSH_RIB_LEAD) < crush_rib.designed_crush(r) < full * 20.0

  def test_ribs_where_the_design_puts_them():
      base, collar = arm_base.ribs(P.ARM_BASE_PAN_Z), arm_base_collar.ribs(P.ARM_BASE_PAN_Z)
      assert len(base) == 2 * len(P.ARM_TOWER_RIB_X) + len(P.ARM_TOWER_RIB_Y) == 8
      assert len(collar) == 2 * len(P.ARM_COLLAR_RIB_X) + len(P.ARM_COLLAR_RIB_Y) == 6
      assert len({r.label for r in base + collar}) == 14
      for part, ribs in ((arm_base.build(), base), (arm_base_collar.build(), collar)):
          for r in ribs:                                        # fused on, and standing clear of the lead slot
              assert paths.hits(part.solid, crush_rib.solid(r)) == pytest.approx(crush_rib.solid(r).volume, rel=1e-3)
      assert all(abs(r.plane.origin.Y) - P.CRUSH_RIB_W / 2 > P.BUS_CABLE_W / 2
                 for r in base if " rear " in r.label)
  ```

  Keep `test_collar_within_the_stock_holder` and the pad and collar fit tests unchanged: they must
  still pass.

- [ ] **Step 2: Run them to see them fail**

  Run: `python -m pytest tests/cad/test_arm_base.py -q -k "rib"`

  Expected: FAIL (no module `cad.parts.crush_rib`).

- [ ] **Step 3: Implement**

  Add the params, the module and both parts' `ribs` and `make` changes, then:
  - in both parts' docstrings, add the ribs (G1) and why: the servo held with no play; the ribs are a
    named `MIN_WALL` exception;
  - regenerate `mass_properties.json`.

- [ ] **Step 4: Run them to see them pass**

  Run: `python -m pytest tests/cad/test_arm_base.py -q`

  Expected: PASS, except `test_pan_servo_fits`. The ribs now overlap the servo by design, and Task 6
  changes that check.

- [ ] **Step 5: Commit**

  ```bash
  git add cad/params.py cad/out/mass_properties.json cad/parts/crush_rib.py cad/parts/arm_base.py cad/parts/arm_base_collar.py tests/cad/test_arm_base.py
  git commit -m "feat(arm): crush ribs hold the pan servo in the base and collar"
  ```

### Task 6: The servo fit, the ribs' crush and the grip's load

**Files:**
- Modify: `cad/params.py`
  - `PETG_YIELD_MPA = 47.0`, next to `PETG_STRENGTH_MPA`: printed PETG's in-layer yield (Prusament
    datasheet v1.1: tensile yield 47 ± 2 horizontal). The crush ribs are pushed along their layers,
    so their bearing stress is held to this (G1).
  - `M3_CLAMP_N = 500.0`: estimate; an M3 snugged into a captured nut in PETG.
  - `PETG_FRICTION = 0.25`: estimate; printed PETG on PETG.
- Modify: `cad/arm.py` (after `servo_fit_overlaps`)
- Modify: `cad/checks.py` (`arm_fit_rows`, `ARM_STEP_ROWS`, the row names)
- Test: `tests/cad/test_arm_base.py`, `tests/cad/test_arm.py`

**Interfaces:**
- Consumes: Task 5's `ribs`, `solid` and `designed_crush`; `cad.paths.hits`; `pick_poses`,
  `held_item_point` and `so101.links()` (Task 2).
- Produces:
  - **`cad.arm.servo_fit_overlaps(pan_z=None) -> list[tuple[str, float]]`:** as now, but each part's
    overlap with the servo STEP is counted *less its ribs'*:
    `hits(part.solid, servo) - sum(hits(solid(r), servo) for r in ribs)`, listed when ≥ `CLEAR_VOL`.
  - **`cad.arm.rib_crush_problems(pan_z=None) -> list[tuple[str, float, float]]`:**
    `(label, measured mm³, designed mm³)` for each rib of both parts whose `hits(solid(r), servo)`
    is off `designed_crush(r)` by more than 10 %.
  - **`cad.arm.pan_tipping_moments() -> tuple[float, float]`:** N·m, the largest |moment| about the
    torso's x axis and about its y axis, through the pan output, of the arm's links' weight
    (`so101.links()` posed by `link_transforms`) plus `ARM_ITEM_MASS_G` at `held_item_point`, over
    `pick_poses()`. The worst total is about 1.1 N·m.
  - **`cad.arm.grip_stresses() -> dict[str, float]`:** MPa for the groups `"collar near end"`,
    `"collar +y"`, `"collar -y"`, `"tower rear"`, `"tower +y"`, `"tower -y"`.
    - Force on a group: `F = 2 * M * 1000 / dz` N, where M is the moment about y (pitch) for the
      near-end and rear groups and about x (roll) for the side groups. `dz` is the collar ribs'
      mid-height less the tower ribs' mid-height, in mm (about 13.3).
    - The group's area is the sum over its ribs of `CRUSH_RIB_W * FIT_CRUSH / CRUSH_RIB_H` (the rib's
      width at the housing face) × `(r.length - CRUSH_RIB_LEAD * SERVO_CLEAR / CRUSH_RIB_H)` (the
      length it stands past that face).
  - **`cad.arm.collar_slip() -> tuple[float, float]`:** `(F_max, 2 * M3_CLAMP_N * PETG_FRICTION)`, in
    N. `F_max` is the larger of the pitch and roll forces above.
  - **Rows in `checks.arm_fit_rows()`:**
    - `ARM_RIB_ROW = "pan servo crush ribs (G1)"`: hard, ok when `rib_crush_problems()` is empty.
      It needs the STS3215 STEP; without it, the row fails naming the fetch. Add it to
      `ARM_STEP_ROWS`.
    - `ARM_GRIP_ROW = "pan servo grip: rib stress at 2x the worst pick (G1)"`: hard, ok when every
      stress is ≤ `PETG_YIELD_MPA`. The text lists each group's MPa.
    - `ARM_SLIP_ROW = "pan servo grip: collar slip (G1)"`: reported, ok when F ≤ capacity. The text
      says that a locating step between the collar and the tower is the fix if it fails.

- [ ] **Step 1: Write the failing tests**

  In `tests/cad/test_arm_base.py`:

  ```python
  @needs_servo_step
  def test_ribs_crush_the_servo_as_designed():
      assert arm.rib_crush_problems() == []
      assert all(crush_rib.designed_crush(r) > P.CLEAR_VOL
                 for r in arm_base.ribs(P.ARM_BASE_PAN_Z) + arm_base_collar.ribs(P.ARM_BASE_PAN_Z))

  def test_rib_row_without_steps(monkeypatch):
      monkeypatch.setattr(arm, "steps_missing", lambda: f"the STEPs aren't here: {arm.FETCH}")
      row = next(r for r in checks.arm_fit_rows() if r.name == checks.ARM_RIB_ROW)
      assert row.hard and not row.ok and arm.FETCH in row.value
  ```

  `test_pan_servo_fits` stays as it is (`servo_fit_overlaps() == []`).

  In `tests/cad/test_arm.py`:

  ```python
  def test_pan_tipping_moments():
      mx, my = arm.pan_tipping_moments()
      assert 0.9 < math.hypot(mx, my) < 1.4 and my > mx > 0     # the pick zone is ahead: mostly pitch

  def test_grip_stresses_within_the_in_layer_yield():
      s = arm.grip_stresses()
      assert set(s) == {"collar near end", "collar +y", "collar -y", "tower rear", "tower +y", "tower -y"}
      assert max(s.values()) <= P.PETG_YIELD_MPA
      f, cap = arm.collar_slip()
      assert cap == pytest.approx(2 * P.M3_CLAMP_N * P.PETG_FRICTION)

  def test_grip_rows():
      rows = {r.name: r for r in checks.arm_fit_rows()}
      assert rows[checks.ARM_GRIP_ROW].hard and rows[checks.ARM_GRIP_ROW].ok
      assert not rows[checks.ARM_SLIP_ROW].hard
  ```

- [ ] **Step 2: Run them to see them fail**

  Run: `python -m pytest tests/cad/test_arm_base.py tests/cad/test_arm.py -q -k "rib or grip or tipping or servo_fits"`

  Expected: FAIL (`rib_crush_problems` undefined; `test_pan_servo_fits` fails on the ribs).

- [ ] **Step 3: Implement** the params, functions and rows above.

  - **If the grip row fails with the defaults:** first raise the failing group's rib count, within its
    face (tower rear: up to 3 each side of the slot; tower sides: 2 is the most that fits), then
    `CRUSH_RIB_W` up to 1.4.
  - **If it still fails,** stop and report the stresses to the controller.
  - **If a rib's crush is off by more than 10 %,** move its station onto flat housing: measure the
    STEP's face there. Don't widen the band.
  - **Regenerate `mass_properties.json`.**

- [ ] **Step 4: Run them to see them pass**

  Run: `python -m pytest tests/cad/test_arm_base.py tests/cad/test_arm.py -q`

  Expected: PASS.

- [ ] **Step 5: Commit**

  ```bash
  git add cad/params.py cad/out/mass_properties.json cad/arm.py cad/checks.py tests/cad/test_arm_base.py tests/cad/test_arm.py
  git commit -m "feat(arm): crush-rib fit and grip-load checks for the pan servo"
  ```

### Task 7: BOM, READMEs, decisions addendum, full verification

**Files:**
- Modify: `cad/build.py:145-210` (`bom_markdown`'s bought parts and the so101 row)
- Modify: `cad/README.md`, at these places:
  - :86–99: the base and the kit;
  - :171 and :184: the BOM block is regenerated by the build;
  - :188 and :320: the kit;
  - :337: the shim note;
  - :396 and :495: the 7.4 V kit;
  - :460: the `MIN_WALL` exceptions.
- Modify: `docs/superpowers/specs/2026-12-02-so101-arm-decisions.md` (§1 item 1 and the shim bullet;
  a new §5 addendum)
- Add: `docs/superpowers/specs/2026-12-02-arm-grip-and-sts3250-design.md`,
  `docs/superpowers/specs/2026-12-02-arm-turntable-design.md`, this plan
- Test: `tests/cad/test_build.py::test_bom_from_the_cad`

**Interfaces:**
- Produces: `cad.build.arm_servo_parts() -> Counter[str]`. It counts, by VENDOR key, the arm's servos
  the CAD doesn't place: shoulder lift `P.ARM_LIFT_SERVO`; elbow, wrist flex, wrist roll and gripper
  `"sts3215"`. The pan is placed, in `arm_base`. Result: `Counter({"sts3215": 4, "sts3250": 1})`.

- [ ] **Step 1: Write the failing test**

  In `test_bom_from_the_cad`, replace the sts3215 row assertion and the kit wording in the docstring:

  ```python
  assert build.arm_servo_parts() == Counter({"sts3215": 4, "sts3250": 1})
  assert ("| sts3215 | 17 (12 in the legs; 5 in the arm: shoulder_pan in `arm_base`, elbow_flex, wrist_flex, "
          "wrist_roll, gripper) |") in text
  assert "| sts3250 | 7 (6 in the legs; 1 in the arm: shoulder_lift) |" in text
  assert "kit supplies" not in text
  ```

  Keep the placed counts (13 and 6) and the so101 row's mass assertion.

- [ ] **Step 2: Run it to see it fail**

  Run: `python -m pytest tests/cad/test_build.py::test_bom_from_the_cad -q`

  Expected: FAIL.

- [ ] **Step 3: Implement**

  - **The BOM:**
    - `count(name)` adds `arm_servo_parts()[name]` to the placed count, with the exact text above, for
      any part the arm uses;
    - the so101 row's text reads "the SO-101 follower arm's printed links; the mass is its links'
      (official inertials, the shoulder lift's STS3250 added), its servos counted above; its stock
      base unused (`arm_base` replaces it)";
    - update `bom_markdown`'s docstring.
  - **`cad/README.md`:**
    - the assembly step for the pan servo: press it into the tower by hand, square, and the ribs
      drag; fit its far-end screws from below; press the collar down over it and bolt it. If a rib is
      too tight, scrape it with a blade. If the servo still rocks, reprint with `FIT_CRUSH` + 0.1;
    - the `MIN_WALL` exception list: the crush ribs (`CRUSH_RIB_W`, G1);
    - wherever it says the kit supplies the arm's servos or warns about a 7.4 V kit: the arm's servos
      are bought as 12 V parts (5 × STS3215-C018, 1 × STS3250 on the shoulder lift);
    - "Not verified": the STS3250's housing, horn and rear shaft are taken equal to the STS3215's, so
      caliper them before printing the motor holder and upper arm; `FIT_CRUSH` depends on the
      printer, so print the collar first and try it on the servo.
  - **The decisions doc:**
    - §1 item 1 and the shim bullet in item 3 point to §5;
    - §5 records:
      - the turntable draft, not pursued, and why;
      - the crush ribs;
      - the STS3250 and its per-joint caps;
      - the old and new `ARM_STOW_DEG` from Task 4;
      - the BOM's servo counts;
      - this plan's switch from `PETG_STRENGTH_MPA` to `PETG_YIELD_MPA` for the ribs, and why.

- [ ] **Step 4: Run the whole build and the whole suite.** Both can take many minutes; run them in the
  background.

  Run: `python -m cad.build` (it also rewrites the README's BOM block between its markers).

  Expected:
  - every hard row passes;
  - the reported rows that fail are only the three known ones: the battery's travel, ground
    clearance at the low stance, and the pan plug estimate;
  - the new grip and slip rows are printed with their numbers.

  Run: `python -m pytest tests -q`

  Expected: all pass. Today's count is 750 passed, 3 skipped, plus this plan's new tests.

- [ ] **Step 5: Commit**

  ```bash
  git add cad/build.py cad/README.md tests/cad/test_build.py docs/superpowers/specs/2026-12-02-so101-arm-decisions.md docs/superpowers/specs/2026-12-02-arm-grip-and-sts3250-design.md docs/superpowers/specs/2026-12-02-arm-turntable-design.md docs/superpowers/plans/2026-12-02-arm-grip-and-sts3250.md
  git commit -m "docs(arm): BOM servo counts, crush-rib assembly, STS3250 notes and the decisions addendum"
  ```
