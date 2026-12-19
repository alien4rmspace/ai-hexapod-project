# The Arm's Carry Pose Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or
> superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** A second folded arm pose, `ARM_CARRY_DEG`, that holds a 150 g item (the pick's box, a lying can, a lying
bottle) with the forearm raised off its rest (the spec's 2026-12-12 amendment) and carry torque caps, found by a search
that hides the least of the camera's view and then loads the servos least, checked by the build and walked in the sim.

**Architecture:** A new module `cad/carry.py` holds the items, their contact angles, the carry's exact rules, its
screen and its search, reusing `cad.arm`'s stow machinery (sweeps, look-ahead rays, box extents) and
`cad.arm_rest.rest_hold` (given a `caps` and an `item_point`). `hexapod/arm.py` gains the carry caps and the carry
pose; the sim gains cylinder items and a carrying `PickScript`. `cad/checks.py` gets the carry's rows.

**Tech Stack:** Python 3.13, build123d/OCP, numpy, scipy, MuJoCo, pytest.

**Spec:** `docs/superpowers/specs/2026-12-11-arm-carry-pose-design.md` (approved 2026-12-11). Its parents:
`2026-12-04-arm-stow-fold-design.md` (the stow's rules 1–6, SR rulings), `2026-12-02-so101-arm-design.md` (D5, D6),
`2026-12-03-arm-wrist-camera-design.md` (C4).

## Global Constraints

- **Work in a worktree:** `.superpowers/worktrees/arm-carry`, branch `arm-carry`, on 2f08862 (main aee976b plus the
  servo data: the STS3250 at 1.568 N·m sustained, armature 0.0280). Never
  `git checkout main` in the main folder (it sits on `stow-lift-83`).
- **Vendor files:** the worktree needs the main folder's untracked `cad/vendor/` contents (`STS3215_03a.step`,
  `gemini_336.step`, `finray/`, `so101/`, `orin_case/`): copy them in, then run `python -m cad.build` once (about
  17–21 min, in the background) for `cad/out/` before Task 1. Baseline: 171 of 171 hard checks, 40 of 44 reported.
- **Commits:** never add `Co-Authored-By: Claude` or "Generated with Claude Code" lines (the user's rule). Never
  commit `cad/vendor/orin_case/`, anything in `cad/out/` but `mass_properties.json`, `reminder notes.txt`,
  `cad/bambu_project.3mf`, `print_tests/`.
- **Never change the empty stow:** `ARM_STOW_DEG`, `ARM_STOW_TORQUE_FRAC` (0.25), the stow's rules and every existing
  stow test stay as they are. `rest_hold`'s defaults keep today's numbers.
- **Values from the spec, verbatim:** `ARM_CARRY_TORQUE_FRAC = 0.50`; `ARM_CARRY_GRIP_G = 2.0` (total, gravity
  included); `ARM_CARRY_GRIP_MU = 0.5`; `ARM_CARRY_HIDE_TOL = 5.0` (percentage points); the roll every 15° over ±90°
  from the level gripper; `ARM_CARRY_STAND_GRIP = 20.0` mm (standing items gripped this far below their top end); the
  can Ø66 × 122 mm, the bottle Ø65 × 205 mm, the box `ARM_ITEM_SIZE` (60, 40, 40); every item `ARM_ITEM_MASS_G`
  (150 g); the 3 mm clearance `ARM_STOW_CLEAR`; the front reach `ARM_STOW_FRONT_REACH` (80 mm); the jaws' band
  `ARM_STOW_JAW_HALF_Y` (120 mm); the CoM margin `ARM_PICK_MARGIN` (50 mm); the seat push `ARM_STOW_SEAT_MIN_NM`
  (0.05 N·m).
- **Frames:** the tool frame is `hexapod.arm.tool_transform`'s: x the approach axis, z the jaws' closing axis (the
  gripper frame's +x), y = z × x, the jaws' hinge direction. Torso frame: x forward, y left, z up; CAD in mm, the
  sim in m.
- **params.py:** editing it changes its sha256, which `cad/out/mass_properties.json` and the sim visuals carry. Between
  tasks, `tests/test_cad_props.py::test_committed_props_are_fresh` and `tests/cad/test_sim_visuals.py`'s freshness
  test fail; Task 8's build refreshes them. Every other test must pass at each task's end.
- **Style:** match the codebase: docstrings that say what is measured and from where, constants commented with their
  source (`# measured (cad.carry.contact_deg)` / `**(my call)**` rulings), lines ≤ 120 characters, functions that
  need the STEPs call `cad.arm._need_steps()` and their tests carry `needs_steps`. A re-measure taking a minute or
  more is `@pytest.mark.slow`.
- **Tests:** `python -m pytest <file> -q -p no:cacheprovider` per task; the full run is
  `python -m pytest tests -m "not slow" -q -p no:cacheprovider -rfEs` (about 45 min, in the background).
- **A hard failure stops the work** (the spec's anti-goal): if the search finds no pose, or a hard rule fails at the
  found pose, stop and report the numbers to the user; never loosen a rule to pass.

## Review Focus

1. **A lying item turned the wrong way.** A cylinder built along the approach axis, not the hinge direction, would
   pass every rule as a "standing" item would. Task 1's test pins the lying can's long axis to the tool frame's y.
2. **The nested-mesh trap in `mesh_distance`.** It reads a positive gap for a mesh wholly inside another, so a contact
   search that starts closed reports "apart" for claws already through the item. Task 2 closes from the open end
   and tests that the surfaces cross just past the contact angle.
3. **The palm or the camera bracket counted as "the jaws".** Only `so101.JAW_LINKS` and the item may hide ground
   points; the gripper link's parts hiding a ray must count as the robot. Task 4's test pins the allowed set.
4. **The gripper crushing through the item in the sim.** Commanded to its closed end, it pushes at its carry cap; the
   jaws must stay near the contact angle and the actuator force within the cap. Task 7's walk test pins both.
5. **The caps switched in the wrong order.** Carry caps only once settled in the carry pose, full limits before
   unfolding, the stow caps after stowing, and never the carry caps on an empty stow. Task 7's end-to-end test checks
   the force ranges at each phase change.

---

### Task 1: The carry's items

**Files:**
- Modify: `cad/params.py` (a carry block after `ARM_GRASP_RADIUS`)
- Create: `cad/carry.py`
- Test: `tests/cad/test_carry.py`

**Interfaces:**
- Produces: params `ARM_CARRY_TORQUE_FRAC`, `ARM_CARRY_GRIP_G`, `ARM_CARRY_GRIP_MU`, `ARM_CARRY_HIDE_TOL`,
  `ARM_CARRY_ROLL_STEP_DEG = 15.0`, `ARM_CARRY_STAND_GRIP`, `ARM_CARRY_CAN = (66.0, 122.0)`,
  `ARM_CARRY_BOTTLE = (65.0, 205.0)` (diameter, length, mm).
- Produces in `cad/carry.py`:
  - `class CarryItem(NamedTuple)`: `name: str`, `shape: str` ("box" or "cylinder"), `size: tuple[float, ...]` (box:
    along approach, y, closing; cylinder: diameter, length), `standing: bool`, `required: bool`.
  - `ITEMS: tuple[CarryItem, ...]` in this order, names exactly: "box", "can", "bottle", "can standing",
    "bottle standing"; the first three required.
  - `item(name: str) -> CarryItem`; `required_items() -> tuple[CarryItem, ...]`.
  - `centre_offset_mm(it: CarryItem) -> float`: the item's centre along the approach axis from the grasp point.
  - `item_tris_tool(it: CarryItem) -> np.ndarray` (n, 3, 3), tool frame, mm.
  - `item_centre(it: CarryItem, q_deg) -> np.ndarray`: torso frame, m.
  - `item_tris(it: CarryItem, q_deg) -> np.ndarray` and `item_solid(it: CarryItem, q_deg)` (a build123d solid),
    torso frame, mm, placed by `hexapod.arm.tool_transform`.

- [ ] **Step 1: Write the failing tests** in `tests/cad/test_carry.py`:

```python
def test_items_and_which_are_required():
    assert [i.name for i in carry.ITEMS] == ["box", "can", "bottle", "can standing", "bottle standing"]
    assert [i.name for i in carry.required_items()] == ["box", "can", "bottle"]

def test_centres_of_standing_items_hang_past_the_grasp_point():
    assert carry.centre_offset_mm(carry.item("can")) == 0.0
    assert carry.centre_offset_mm(carry.item("can standing")) == pytest.approx(41.0)
    assert carry.centre_offset_mm(carry.item("bottle standing")) == pytest.approx(82.5)

@pytest.mark.parametrize("name, lo, hi", [
    ("box", (-20, -30, -20), (20, 30, 20)),
    ("can", (-33, -61, -33), (33, 61, 33)),
    ("bottle", (-32.5, -102.5, -32.5), (32.5, 102.5, 32.5)),
    ("can standing", (-20, -33, -33), (102, 33, 33)),
    ("bottle standing", (-20, -32.5, -32.5), (185, 32.5, 32.5))])
def test_items_in_the_tool_frame(name, lo, hi):
    """Review Focus 1: a lying cylinder's length runs along the tool frame's y (the jaws' hinges)."""
    pts = carry.item_tris_tool(carry.item(name)).reshape(-1, 3)
    assert pts.min(0) == pytest.approx(lo, abs=0.6) and pts.max(0) == pytest.approx(hi, abs=0.6)

def test_item_placed_at_the_tool_point():
    q = P.ARM_STOW_DEG
    t = harm.tool_transform(np.radians(q))
    for it in carry.ITEMS:
        want = t[:3, 3] + carry.centre_offset_mm(it) / 1000 * t[:3, 0]
        assert carry.item_centre(it, q) == pytest.approx(want, abs=1e-9)
        bb = carry.item_solid(it, q).bounding_box()
        assert np.array(tuple(bb.center())) / 1000 == pytest.approx(want, abs=1e-3)

def test_can_solid_volume():
    assert carry.item_solid(carry.item("can"), P.ARM_STOW_DEG).volume == pytest.approx(
        math.pi * 33 ** 2 * 122, rel=1e-3)
```

(The 0.6 mm tolerance covers the cylinder's facets; standing items run from 20 mm above the grasp point to
length − 20 below it, the approach axis pointing away from the palm.)

- [ ] **Step 2: Run them to see them fail** — `python -m pytest tests/cad/test_carry.py -q -p no:cacheprovider`:
  ModuleNotFoundError for `cad.carry`.
- [ ] **Step 3: Add the params block and write `cad/carry.py`'s items.** The cylinders' triangles: at least 48
  segments round, so a facet sits within 0.6 mm of the true surface at Ø66. The solid: `Box` or `Cylinder`
  (build123d) in the tool frame, moved by the tool transform (mm).
- [ ] **Step 4: Run the tests to see them pass.**
- [ ] **Step 5: Commit** — `git add cad/params.py cad/carry.py tests/cad/test_carry.py` and
  `git commit -m "feat(carry): the carried items, placed in the jaws"`.

### Task 2: Where the claws touch each item, and the grip's lever

**Files:**
- Modify: `cad/carry.py`, `cad/params.py`
- Test: `tests/cad/test_carry.py`

**Interfaces:**
- Consumes: Task 1's items; `cad.twin_jaw.gripper_tris(deg)` / `_fingers(deg)` (the claws' triangles in the gripper
  frame, mm), `cad.twin_jaw.hinge_a()` (jaw A's hinge, an axis along the gripper's y through (x, z)),
  `cad.twin_jaw.pin_axis()` (jaw B's), `cad.mesh_geom.mesh_distance`, `P.TWIN_TOOL_POS` (the tool point in the gripper
  frame), `cad.arm.open_gripper_deg()` / `closed_gripper_deg()`.
- Produces: `claw_gap_mm(it: CarryItem, deg: float) -> float` (the item to the nearer claw, 0.0 where they cross),
  `contact_deg(it: CarryItem) -> float` (deg, 0.01), `grip_lever_mm(it: CarryItem) -> float`; params
  `ARM_CARRY_CONTACT_DEG: dict[str, float]` (every item, by name) and `ARM_CARRY_GRIP_LEVER_MM` (the largest over the
  required items), both measured.

- [ ] **Step 1: Write the failing tests:**

```python
CONTACT_TOL = 0.05   # mm: contact_deg's touch

@needs_steps
@pytest.mark.parametrize("name", [i.name for i in carry.ITEMS])
def test_claws_touch_at_the_contact_angle(name):
    """Review Focus 2: just open of the contact the claws clear the item; just closed of it their surfaces cross."""
    it = carry.item(name)
    deg = carry.contact_deg(it)
    assert carry.claw_gap_mm(it, deg + 0.5) > CONTACT_TOL
    assert carry.claw_gap_mm(it, deg - 0.5) == 0.0

@needs_steps
def test_contact_angles_in_the_expected_band():
    assert 10.0 <= carry.contact_deg(carry.item("box")) <= 18.0     # the pick closes to about 13-14 deg
    assert 15.0 <= carry.contact_deg(carry.item("can")) <= 25.0     # the builder check's hand figure: about 19
    assert carry.contact_deg(carry.item("can")) > carry.contact_deg(carry.item("box"))

@needs_steps
@pytest.mark.slow
def test_contact_angles_and_lever_are_measured():
    for it in carry.ITEMS:
        assert P.ARM_CARRY_CONTACT_DEG[it.name] == pytest.approx(carry.contact_deg(it), abs=0.01), it.name
    assert P.ARM_CARRY_GRIP_LEVER_MM == pytest.approx(
        max(carry.grip_lever_mm(it) for it in carry.required_items()), abs=0.1)

@needs_steps
def test_lever_inside_the_claw():
    for it in carry.required_items():
        assert 40.0 <= carry.grip_lever_mm(it) <= 90.4 + 0.5    # the claw's full reach, cad.claw.lever_mm
```

- [ ] **Step 2: Run them to see them fail** (AttributeError: `contact_deg`).
- [ ] **Step 3: Implement.** `claw_gap_mm(it, deg) -> float`: `mesh_distance` between the item's triangles in the
  gripper frame (tool frame axes in the gripper frame: approach = −z, closing = +x, y = y; centred at
  `P.TWIN_TOOL_POS` plus the centre offset along −z) and each claw at `deg`, 0.0 where they cross; the smaller.
  `contact_deg`: from `open_gripper_deg()` down in 1° steps to the first step whose gap is ≤ `CONTACT_TOL`, then
  bisect between it and the step before to 0.01°, returning the open side's end (the last angle still clear). It
  never starts from the closed end (Review Focus 2). `grip_lever_mm`: at `contact_deg`, the claw facets whose
  centroids lie within 0.5 mm of the item, their centroids' distance from their own jaw's hinge axis; the largest.
  Then write the measured values into params with their source comments.
- [ ] **Step 4: Run the tests, the slow one included** — `python -m pytest tests/cad/test_carry.py -q -p
  no:cacheprovider` (no `-m` filter).
- [ ] **Step 5: Commit** — `git commit -m "feat(carry): where the claws touch each item, and the grip's lever"`.

### Task 3: The carry caps, and `rest_hold` given caps and an item point

**Files:**
- Modify: `hexapod/arm.py` (beside `stow_torque_limits`), `cad/arm_rest.py` (`rest_hold`)
- Test: `tests/test_arm_kinematics.py` (the caps), `tests/cad/test_arm_rest.py` (`rest_hold`)

**Interfaces:**
- Consumes: Task 2's `P.ARM_CARRY_GRIP_LEVER_MM`.
- Produces:
  - `hexapod.arm.grip_need_nm(lever_mm: float | None = None) -> float`: the gripper torque that holds
    `ARM_ITEM_MASS_G` at `ARM_CARRY_GRIP_G` with friction `ARM_CARRY_GRIP_MU`: lever × m × g × G / μ (each claw pushes
    torque / (2 × lever), the friction on both carries m × g × G). Default lever `P.ARM_CARRY_GRIP_LEVER_MM`.
  - `hexapod.arm.carry_torque_limits() -> np.ndarray` (6, N·m): `ARM_CARRY_TORQUE_FRAC` × each servo's sustained
    torque; the gripper's the larger of that and `grip_need_nm()`, at most its sustained.
  - `hexapod.arm.carry_torque_fractions() -> np.ndarray`: the carry caps over stall, for the torque-limit register.
  - `cad.arm_rest.rest_hold(q_deg, item_kg=0.0, caps=None, item_point=None) -> RestHold`: `caps` defaults to
    `hexapod.arm.stow_torque_limits()`; `item_point` (torso frame, m) defaults to the tool point; gravity with a point
    is `holding_torques(q)` + `cad.arm.item_torques(q, item_kg, item_point)`.

- [ ] **Step 1: Write the failing tests:**

```python
def test_grip_need_at_the_full_reach():
    assert harm.grip_need_nm(90.4) == pytest.approx(0.0904 * 0.150 * 9.81 * 2.0 / 0.5, rel=1e-6)   # 0.532

def test_carry_caps():
    caps, sustained = harm.carry_torque_limits(), harm.sustained_torques()
    assert caps[:5] == pytest.approx(0.5 * sustained[:5])
    assert caps[5] == pytest.approx(min(sustained[5], max(0.5 * sustained[5], harm.grip_need_nm())))
    assert harm.carry_torque_fractions() == pytest.approx(caps / [s.stall_torque for s in harm.arm_servos()])

def test_rest_hold_defaults_unchanged():          # tests/cad/test_arm_rest.py
    a, b = arm_rest.rest_hold(P.ARM_STOW_DEG), arm_rest.rest_hold(P.ARM_STOW_DEG, 0.0, None, None)
    assert a.at_seat == pytest.approx(b.at_seat) and a.ok == b.ok

def test_rest_hold_with_the_carry_caps():
    q = P.ARM_STOW_DEG
    assert not arm_rest.rest_hold(q, 0.150).ok                       # the wrist at 184 % of its stow cap
    assert arm_rest.rest_hold(q, 0.150, caps=harm.carry_torque_limits()).ok

def test_rest_hold_item_point_at_the_tool_point_is_the_default():
    q = P.ARM_STOW_DEG
    tool = harm.tool_transform(np.radians(q))[:3, 3]
    assert arm_rest.rest_hold(q, 0.150, item_point=tool).at_seat == pytest.approx(
        arm_rest.rest_hold(q, 0.150).at_seat)
```

- [ ] **Step 2: Run them to see them fail.**
- [ ] **Step 3: Implement** as the Interfaces say. `RestHold` is unchanged.
- [ ] **Step 4: Run** `tests/test_arm_kinematics.py`, `tests/cad/test_arm_rest.py`, `tests/cad/test_arm.py` (the stow's
  rows read `rest_hold`'s defaults) to see them pass.
- [ ] **Step 5: Commit** — `git commit -m "feat(arm): the carry caps, and rest_hold given caps and an item's point"`.

### Task 4: The carry's exact rules

**Files:**
- Modify: `cad/carry.py`
- Test: `tests/cad/test_carry.py`

**Interfaces:**
- Consumes: Tasks 1–3; `cad.arm`: `_arm_items`, `_arm_pairs`, `_stow_robot`, `_base_items`, `sweep_clears`,
  `stow_box_problems`, `stow_front_x`, `_look_rays`, `_look_parts`, `_q_key`, `_need_steps`, `item_torques`,
  `arm_inertial`; `cad.checks._Sweep`, `_Item`, `_prep`; `cad.arm_rest.rest_hold`, `fold_clearance`;
  `cad.body.leg_max_z`; `cad.mass_report.robot_inertial`, `combine`, `support_margin`; `cad.wrist_camera`:
  `look_axis_ok`, `segments_hit`; `so101.GRIPPER_LINKS`, `so101.JAW_LINKS`.
- Produces:
  - `item_q(q_deg, it) -> tuple[float, ...]`: q with the gripper at `P.ARM_CARRY_CONTACT_DEG[it.name]`.
  - `carry_pairs(q_deg, it) -> list[tuple[_Item, _Item]]`: the arm at `item_q` against the robot, the base and itself
    (`cad.arm._arm_pairs(_arm_items(...), _stow_robot())`, as `stow_report`), plus the item (a `cad.checks._Item`
    named `f"item {it.name}"`, part "item") against `_stow_robot()`, `_base_items()` and every arm item whose link
    (`.part`) isn't in `so101.GRIPPER_LINKS`.
  - `carry_report(q_deg, it, cap=None) -> SweepReport`: `carry_pairs` run through a `cad.checks._Sweep(cap)`
    (default `CLEARANCE_CAP`). Cached by (`_q_key`, name, cap).
  - `carry_box_problems(q_deg, it) -> list[str]`: `stow_box_problems(item_q(...))` plus the item's own: under the top
    plate; more than `ARM_STOW_FRONT_REACH` past `stow_front_x()`; |y| past `ARM_STOW_JAW_HALF_Y`; past
    `ARM_STOW_HALF_Y` with its lowest z under `leg_max_z() + ARM_STOW_CLEAR`. Each problem names the item.
  - `class CarryLook(NamedTuple)`: `ok: bool`, `hidden: float` (0–1, of all the ground points), `out_of_view: int`,
    `robot_blocked: int`, `points: int`, `worst: str`; `carry_look(q_deg, it, legs="gait") -> CarryLook`. The allowed
    blockers are the item's triangles and `_look_parts`' parts whose link is in `so101.JAW_LINKS`; every other part
    is the robot. `ok`: `look_axis_ok`, every point in view, `robot_blocked == 0`.
  - `allowed_blocker_names(q_deg, it) -> list[str]`: the names of those allowed parts at q (the item's is
    `f"item {it.name}"`), for `carry_look` and its test.
  - `carry_hold(q_deg, it) -> RestHold`: `rest_hold(item_q, item_kg, caps=carry_torque_limits(),
    item_point=item_centre(it, q))`.
  - `carry_com_margin(q_deg, it) -> float` (mm): `robot_inertial()` + `arm_inertial(item_q)` + the item at its centre.
  - `grip_reading() -> tuple[bool, float, float]`: (holds, need, the gripper's carry cap), pose-independent.
  - `carry_rules(it) -> tuple[tuple[str, Callable], ...]`, in this order, the dearest last: "torque" (`carry_hold.ok`),
    "box", "look" (`carry_look.ok`), "fold clearance" (`fold_clearance(item_q).mm >= ARM_STOW_CLEAR`), "CoM"
    (`>= ARM_PICK_MARGIN`), "clearance" (`sweep_clears(carry_report(q, it, ARM_STOW_CLEAR), ARM_STOW_CLEAR)`).
  - `carry_passes(q_deg) -> bool`: every rule for every required item, in order, stopping at the first that fails.

- [ ] **Step 1: Write the failing tests:**

```python
@needs_steps
def test_only_the_jaws_and_the_item_may_hide():
    """Review Focus 3: the allowed blockers are the item and the jaw links' parts, never the palm or the camera's."""
    names = carry.allowed_blocker_names(P.ARM_STOW_DEG, carry.item("bottle"))
    assert names and all(n.startswith("item ") or n.split(" ")[0] in so101.JAW_LINKS for n in names)

@needs_steps
def test_carry_look_at_the_stow():
    """At the stow (the jaws at the bottle's contact angle), the robot hides nothing and the bottle hides some."""
    look = carry.carry_look(P.ARM_STOW_DEG, carry.item("bottle"))
    assert look.robot_blocked == 0 and look.out_of_view == 0 and look.hidden > 0.0 and look.points == 112

@needs_steps
def test_standing_bottle_breaks_the_front_reach_at_the_stow():
    assert any("item bottle standing" in p and "ARM_STOW_FRONT_REACH" in p
               for p in carry.carry_box_problems(P.ARM_STOW_DEG, carry.item("bottle standing")))

@needs_steps
def test_item_not_paired_with_what_holds_it():
    pairs = carry.carry_pairs(P.ARM_STOW_DEG, carry.item("can"))
    held = [b if a.part == "item" else a for a, b in pairs if "item" in (a.part, b.part)]
    assert held and not any(o.part in so101.GRIPPER_LINKS for o in held)

def test_carry_hold_uses_the_carry_caps_and_the_item_centre():
    it, q = carry.item("bottle standing"), P.ARM_STOW_DEG
    h = carry.carry_hold(q, it)
    want = arm_rest.rest_hold(carry.item_q(q, it), 0.150, caps=harm.carry_torque_limits(),
                              item_point=carry.item_centre(it, q))
    assert h.at_seat == pytest.approx(want.at_seat)

def test_grip_holds():
    holds, need, cap = carry.grip_reading()
    assert holds and need <= cap and need == pytest.approx(harm.grip_need_nm())
```

- [ ] **Step 2: Run them to see them fail.**
- [ ] **Step 3: Implement** as the Interfaces say. Reuse `cad.arm`'s private helpers by import; don't copy them.
- [ ] **Step 4: Run** `tests/cad/test_carry.py` to see them pass.
- [ ] **Step 5: Commit** — `git commit -m "feat(carry): the carry's rules with an item in the jaws"`.

### Task 5: The screen, the ranking and the search

**Files:**
- Modify: `cad/carry.py`, `cad/params.py` (`ARM_CARRY_DEG`), `hexapod/arm.py` (`carry_pose`)
- Test: `tests/cad/test_carry.py`, `tests/test_arm_kinematics.py`

**Interfaces:**
- Consumes: Task 4's rules; `cad.arm`: `stow_grid`, `_grid`, `STOW_ROLL_DIGITS`, `shared._level_roll`,
  `closed_gripper_deg`; `cad.arm_screen` (the stow screen's box kernel).
- Produces:
  - `carry_rolls_deg() -> tuple[float, ...]`: the level roll (as `stow_rolls_deg` finds it near −90) plus every
    multiple of `ARM_CARRY_ROLL_STEP_DEG` from −90 to +90, rounded to `STOW_ROLL_DIGITS`; 13 rolls.
  - `class CarryPose(NamedTuple)`: `hidden: float` (the worst required item's share), `load: float` (the most-loaded
    arm servo's holding torque over its carry cap, the worst required item, from `carry_hold`; off the seat no rest
    force), `com_z: float` (mm), `q: tuple[float, ...]` (the gripper at the closed end).
  - `carry_screen() -> tuple[CarryPose, ...]`: the grid (pan 0, the elbow every `STOW_STEP_DEG` over its range (the
    amendment), `stow_grid`'s lift and wrist flex, `carry_rolls_deg`), kept where the arm's boxes (the jaws at each
    required item's contact angle) and the item's oriented box keep the box rule and clear `_screen_obstacles()`
    and each other by `ARM_STOW_CLEAR`, and the camera's axis looks ahead with every ground point in view; then
    `hidden` and `load` for the kept poses.
  - `carry_search() -> tuple[float, ...]` (six angles, deg): the ranking below; `ValueError` with `_no_carry`'s text
    when nothing passes.
  - params `ARM_CARRY_DEG` (measured, six angles, the gripper at `closed_gripper_deg()`); `hexapod.arm.carry_pose()
    -> np.ndarray` (radians).
- The ranking (the spec's, exactly):

```python
def _pick(cands, passes, tol=P.ARM_CARRY_HIDE_TOL / 100):
    order = sorted(cands, key=lambda c: (c.hidden, c.load, c.com_z, c.q))
    first = next((c for c in order if passes(c.q)), None)       # the least hidden that passes
    if first is None:
        return None
    band = sorted((c for c in order if c.hidden <= first.hidden + tol), key=lambda c: (c.load, c.com_z, c.q))
    return next(c.q for c in band if passes(c.q))               # first itself passes, so one does
```

- [ ] **Step 1: Write the failing tests** (the ranking on stubbed poses, then the measured constant):

```python
def _pose(hidden, load, z=0.0, tag=0.0):
    return carry.CarryPose(hidden, load, z, (0.0, tag, 0.0, 0.0, 0.0, 0.0))

def test_ranking_takes_the_easiest_within_the_tolerance():
    a, b, c = _pose(0.10, 0.9, tag=1), _pose(0.13, 0.5, tag=2), _pose(0.20, 0.1, tag=3)
    assert carry._pick([a, b, c], lambda q: True) == b.q

def test_ranking_least_is_the_first_that_passes():
    a, b, c = _pose(0.10, 0.9, tag=1), _pose(0.13, 0.5, tag=2), _pose(0.17, 0.1, tag=3)
    assert carry._pick([a, b, c], lambda q: q != a.q) == c.q      # least 0.13, band to 0.18

def test_ranking_none_when_nothing_passes():
    assert carry._pick([_pose(0.1, 0.1)], lambda q: False) is None

def test_rolls():
    rolls = carry.carry_rolls_deg()
    assert len(rolls) == 13 and np.diff(rolls) == pytest.approx(15.0)

@needs_steps
@pytest.mark.slow
def test_carry_is_the_search_result():
    assert carry.carry_search() == pytest.approx(P.ARM_CARRY_DEG, abs=0.5)

@needs_steps
def test_carry_pose_passes_every_rule():
    assert carry.carry_passes(P.ARM_CARRY_DEG)

def test_carry_pose_radians():                  # tests/test_arm_kinematics.py
    assert harm.carry_pose() == pytest.approx(np.radians(P.ARM_CARRY_DEG))
```

- [ ] **Step 2: Run the ranking tests to see them fail.**
- [ ] **Step 3: Implement the screen, `_pick`, `_no_carry` and `carry_search`.** `_no_carry` names the closest pose
  (the first by hidden, load) with each rule's verdict and numbers per required item, as `cad.arm._no_stow` does.
- [ ] **Step 4: Run the search** — `python -c "from cad import carry; print(carry.carry_search())"` in the
  background; if it raises, **stop**: report its message to the user (the spec's anti-goal), don't loosen a rule.
  Otherwise write `ARM_CARRY_DEG` into params with its source comment, add `carry_pose`, and run
  `tests/cad/test_carry.py` (slow included) and `tests/test_arm_kinematics.py`.
- [ ] **Step 5: Commit** — `git commit -m "feat(carry): the carry search and ARM_CARRY_DEG"`.

### Task 6: The build's carry rows

**Files:**
- Modify: `cad/checks.py` (rows beside `arm_stow_checks`, and `CHECKS`), `cad/carry.py` (`carry_footprint`)
- Test: `tests/cad/test_arm.py` (where `arm_stow_checks` is tested), `tests/cad/test_carry.py`

**Interfaces:**
- Consumes: Tasks 1–5.
- Produces:
  - `carry_footprint(q_deg, it) -> tuple[float, float, float, float]`: deg, the item's and the jaws' triangle corners
    that lie in the RGB view, as angles from the optical axis in the camera frame (`cad.arm._look_frame`): (least and
    greatest across the image's width, then its height).
  - Row names (constants in `cad/checks.py`), hard unless marked:
    `ARM_CARRY_CLEAR_ROW = "arm carry clear (carry rule 1)"` (`carry_report` and the fold clearance, every required
    item); `ARM_CARRY_LOOK_ROW = "arm carry camera looks ahead (carry rule 2)"` (`carry_look.ok`; the text gives the
    camera's pitch, `cad.arm.look_pitch_deg`, and each item's hidden share); `ARM_CARRY_BOX_ROW = "arm carry inside
    its box (carry rule 3)"` (the text gives the reach past the front feet, the arm's and each item's);
    `ARM_CARRY_TORQUE_ROW = "arm carry holding torque (carry rule 4)"` (each joint's |torque| over its carry cap, the
    worst item); `ARM_CARRY_GRIP_ROW = "arm carry grip (carry rule 5)"`; `ARM_CARRY_COM_ROW = "arm carry CoM margin
    (carry rule 6)"`; reported: `ARM_CARRY_VIEW_ROW = "arm carry: what each item hides of the camera's view"` (hidden
    share and `carry_footprint` per item, the standing ones too), `ARM_CARRY_STANDING_ROW = "arm carry: standing
    items"` (each standing item's verdict per rule at `ARM_CARRY_DEG`, OK only when they pass every rule).
  - `arm_carry_checks() -> list[CheckResult]`, in `CHECKS` after `arm_stow_checks`. Without the STEPs, the rows that
    need them fail naming them, as `arm_stow_checks` does.

- [ ] **Step 1: Write the failing tests:** `arm_carry_checks()` returns the eight rows in the order above, six hard
  and two reported; every hard row passes at `ARM_CARRY_DEG` (needs_steps); with `arm.steps_missing` patched to a
  message, the STEP rows fail carrying it; `carry_footprint` of the bottle at `ARM_CARRY_DEG` lies within the RGB
  field of view (±43° across, ±27.5° up and down: `CAMERA_RGB_FOV_DEG`).
- [ ] **Step 2: Run them to see them fail.**
- [ ] **Step 3: Implement.** The texts give the numbers the spec's "What the build reports" lists.
- [ ] **Step 4: Run** the checks tests and `tests/cad/test_carry.py`; then `python -m cad.build` in the background:
  177 of 177 hard checks (171 and the six carry rows) and 46 reported rows (the standing row is expected not OK). If
  a hard carry row fails, stop and report it.
- [ ] **Step 5: Commit** — `git commit -m "feat(checks): the carry's rows"`.

### Task 7: The sim carries

**Files:**
- Modify: `hexapod/config.py` (`arm_item_shape`), `hexapod/model_builder.py` (`_add_item`, the keyframe),
  `hexapod/arm.py` (`PickScript`'s carry), `hexapod/telemetry.py` (`peak_accel_g`)
- Test: `tests/test_arm_specs.py`, `tests/test_model.py`, `tests/test_telemetry.py`

**Interfaces:**
- Consumes: Task 3's caps, Task 5's `carry_pose`, Task 2's `ARM_CARRY_CONTACT_DEG`.
- Produces:
  - `RobotConfig.arm_item_shape: str = "box"`, one of "box", "can", "bottle" (lying); a ValueError for others. The
    can and bottle are MuJoCo cylinders, spawned lying on the ground, their axis along the world's x.
  - `PickScript(sim, xy, carry: float = 0.0)`: with `carry` > 0 s, the phases are "stow", "above", "down", "close",
    "lift", "carry" (to the unfold pose, the jaws still on it, then the carry pose elbow last, off the rest;
    settled, the carry caps and the gripper's target at its closed end), "walk" (`carry` s at the tripod's top
    forward speed), "unfold" (full limits, elbow first, to the unfold pose), "lower" (the grasp height,
    `ARM_PICK_TOOL_Z` above the ground, below the pick's "above" point in the torso frame), "release", "stow" (the
    stow caps once settled). With 0, as today.
  - `hexapod.telemetry.peak_accel_g(acc: np.ndarray, dt: float, window: float = 0.05) -> float`: the largest
    |a − g| over the run, each sample averaged over `window` s, in g (1.0 at rest).

- [ ] **Step 1: Write the failing tests:**
  - `test_model.py`: a "can" item builds a cylinder of radius 0.033 m and half-length 0.061 m with mass 0.150, resting
    on the ground at spawn; "bottle" likewise; "ball" raises ValueError.
  - `test_telemetry.py`: `peak_accel_g` of a still run is 1.0; a single-step spike of 10 g at 1 kHz with a 50 ms
    window adds under 0.5 g.
  - `test_arm_specs.py`, for the bottle welded in the jaws at the carry pose (a helper like `_hold_item_at_grasp`,
    the item turned so its axis lies along the tool frame's y, the gripper at its contact angle), parametrized over
    forward and sideways at the tripod's top speed, `WALK_TIME` s:
    - `test_walks_tripod_carrying`: on full limits, every arm joint but the gripper within 5° of the carry pose; the
      every arm servo's mean |torque| within its carry cap; the only contacts the item's with the gripper and jaw
      links (no seated share: the amendment).
    - `test_walks_tripod_on_the_carry_caps`: on the carry caps, every arm joint but the gripper within 1°; the same
      contacts. Review Focus 4: the gripper within 2° of its contact angle and its actuator force
      never past its carry cap.
  - `test_pick_carries_and_puts_down` (the box, `PICKS[0]`, `carry=WALK_TIME`): the phases in the order above; the
    weld on from "lift" to "lower"; Review Focus 5: the arm's force ranges are the full limits from "stow" to "carry",
    the carry caps through "walk", full from "unfold", the stow caps after the last "stow"; the item ends on the
    ground (within 2 mm of its spawn height) ahead of where it started by more than half the walk's distance; nothing
    touched but the rest (in the stow phases only), the ground by the jaws and the item by the jaws.
  - The stow tests stay as they are: `Simulation()` still starts on the stow caps.
- [ ] **Step 2: Run them to see them fail.**
- [ ] **Step 3: Implement** as the Interfaces say.
- [ ] **Step 4: Run** `tests/test_arm_specs.py`, `tests/test_model.py`, `tests/test_telemetry.py`,
  `tests/test_arm_model.py` to see them pass.
- [ ] **Step 5: Commit** — `git commit -m "feat(sim): the arm carries an item folded, and walks with it"`.

### Task 8: The numbers, the docs, the build and the suite

**Files:**
- Modify: `README.md` (beside the stow caps: "Commanding the carry"), `cad/README.md` (the carry's rows and what the
  build reports), `docs/superpowers/specs/2026-12-02-so101-arm-decisions.md` (a new section, "19. The carry
  pose"; 18 is 2f08862's), `cad/out/mass_properties.json` (the build refreshes it)
- Test: the full suite

- [ ] **Step 1: Measure the sim's figures** with a scratch script (not committed): for the bottle at the carry pose,
  forward and sideways, the arm's worst sag on the carry caps, `peak_accel_g` of the tool point's
  acceleration, and each leg servo's worst 1 s RMS (as % of sustained) and peak (as % of stall) at each gait's top
  speed, as the 2026-12-11 payload run measured them.
- [ ] **Step 2: Write the docs.** The robot README: the carry's way in and out (the spec's "Getting in and out of the
  carry"), the gripper commanded to its closed end, and `carry_torque_fractions()` as register fractions, joint by
  joint. The CAD README: the eight rows and what they report. Decisions §18: `ARM_CARRY_DEG`, each item's hidden
  share and footprint, the holding torques against the carry caps, the grip, the CoM margin, the standing items'
  numbers, Step 1's figures; flag the tool point's peak if it passes 2 g (the user decides then).
- [ ] **Step 3: Build** — `python -m cad.build` in the background: every hard check passes and
  `cad/out/mass_properties.json` is refreshed (params changed).
- [ ] **Step 4: The full suite** — `python -m pytest tests -m "not slow" -q -p no:cacheprovider -rfEs` in the
  background: everything passes but the known skip (no STS3250 STEP); then the slow carry tests
  (`python -m pytest tests/cad/test_carry.py -m slow -q -p no:cacheprovider`).
- [ ] **Step 5: Check the lines** — no added line over 120 characters (`git diff -U0 main` scanned), no attribution
  lines in any commit message (`git log main..HEAD --format=%B | grep -ci "co-authored\|generated with"` prints 0).
- [ ] **Step 6: Commit** — `git add README.md cad/README.md docs/superpowers/specs/2026-12-02-so101-arm-decisions.md
  cad/out/mass_properties.json` and `git commit -m "docs(carry): the carry pose's numbers, and how to command it"`.
