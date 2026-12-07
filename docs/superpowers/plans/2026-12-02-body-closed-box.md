# Body as a Closed Box Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Turn the body's two plates into a stressed-skin box: walls between the plates replace the six spacer walls,
the hip lobes are trimmed, the skins are thinned and windowed by analysis, and the fuse sits on a structural floor
panel. A new shell finite-element check measures the twist and load cases against today's body.

**Architecture:**
- **FE solver.** A generic flat-shell solver (`cad/shell_fe.py`, no CAD imports) is validated against beam theory and
  Bredt.
- **Body model.** `cad/body_stiffness.py` builds a shell model of the body from the built parts: plates and walls are
  sampled into thickness grids; servos and brackets become rigid hip nodes. It runs the spec's load cases.
- **Baseline first.** Today's body is measured before any geometry changes, and its numbers become `params.py`
  constants.
- **Geometry, step by step:** the slimmer lobes, the wall layout (`cad/body_walls.py`), the walls replacing the
  spacers, the lattice, the fuse panel, then the skins.
- **Goals last.** The goal rows turn hard in the last task.

**Tech Stack:** Python 3.13, build123d 0.13.0 (OCP), numpy, scipy 1.18.1 (`scipy.sparse`, `scipy.sparse.linalg.splu`),
pytest.

**Spec:** `docs/superpowers/specs/2026-12-02-body-closed-box-design.md` (approved 2026-12-02), with its figures
`2026-12-02-body-closed-box-concept.png` and `2026-12-02-body-hip-lobe-options.png`.

## Global Constraints

- **Bed:** 250 mm usable (`BED`, `BED_MARGIN`). The plates' outline changes only at the hip lobes, and only inward;
  they stay 249 × 249 overall.
- **Printing:** no supports. Overhangs are at most `PRINT_OVERHANG_DEG` (45°); `cad.part.overhangs(part) == []` for
  every part.
- **Walls** are at least `MIN_WALL` (3 mm). Any thinner wall is named in `params.py` and in the README's
  "Thin walls on purpose".
- **Floor and top face:** nothing goes below `BODY_FLOOR` (−20). Nothing stands on the top plate's top face
  (z 37.15).
- **Fasteners:** no threads in plastic. Nuts sit in side-loaded slots (R21) with R24's 2.1 mm faces, or in pockets.
  Every pocket passes `nut_wall_violations`.
- **No keys or grooves** between the wall feet and the bottom plate. The bottom plate settles on the six axles before
  its bolts are tightened (README Body step 11).
- **Coxa leads (R28):** they are laid after the top plate, so they never cross a wall. Only leads laid before the top
  plate may pass under an arch: the `*_body_lead` and `*_deck_lead` keep-outs, and the servo pads.
- **Every part number lives in `params.py`.** Model-only constants live in their module, marked
  "(not a part dimension)", as `cad/stiffness.py` does. A constant marked "measured" gives its date and commit.
- **Goals:**
  - twist ≥ 3 × baseline;
  - no load case softer than the baseline;
  - structure ≤ 0.85 × 407.6 g = 346.5 g (aim 20 %).
  - Priority: goal 2 is the floor, then 1, then 3. If 1 and 3 can't both be met, stop and bring the user the
    trade, in grams per unit of twist stiffness.
- **Process:**
  - test-driven, one commit per task, on the branch `feat/body-closed-box`;
  - every existing hard check and test still passes at the end of each task;
  - `python -m cad.build` exits 0 after each geometry task (about 5 min), and its regenerated
    `cad/out/mass_properties.json` and README BOM block are committed with the task.
- **Never commit:** `reminder notes.txt`, `cad/bambu_project.3mf`, or
  `docs/superpowers/specs/2026-12-02-leg-redesign-design.md` (another session's draft).
- **Leg redesign:** if its R48 coxa cradle on `body_top` lands on `main` first, rebase onto it. The walls keep clear
  of the cradle, and the FE model includes it.
- **Commit trailer:** end every commit message with `Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>`.

## Review Focus

These are inputs the spec implies but no ordinary test reaches. Each line names the test, in the task that owns the
code.

1. **Lowering the top plate, walls and all, over the laid body leads and the parts already on the floor.** A wall
   that clears in its final place can still need a path; nothing may block it on the way down. Task 6:
   `test_top_plate_lowers_into_place`.
2. **Getting the wall nuts in.** Each foot and deck nut slot's channel opens into free space with the top plate
   upside down on the bench, not into another wall, a boss or the arm pad. Task 6:
   `test_wall_nut_channels_open_to_free_space`.
3. **Reaching every bolt from below with the legs on** (README step 11). No wall bolt head or panel bolt head lies
   under a bracket's idler arm over the coxa range. Task 6: `test_wall_bolts_clear_of_the_idler_arms`. Task 8:
   `test_panel_bolts_clear_of_the_idler_arms`.
4. **The FE verdicts depending on the mesh.** "No softer than the baseline" is a ratio near 1 for some cases. Task 2:
   `test_twist_converges_with_the_mesh` (twist at `MESH` and at 0.75 × `MESH` within 5 %).
5. **Taking the fuse panel off with the fuse on it.** Panel and fuse drop 30 mm straight down, past everything. Task 8:
   `test_panel_drops_out_with_the_fuse`.

## Two calls this plan makes where the spec doesn't fit the geometry

- **The fuse moves 5 mm forward** (`COMPONENT_POS["fuse"]` x 37 → 42).
  - The XT60's finger opening runs x −35..15. The fuse holder is 40 long and must pass the panel's opening, with
    `BODY_BOTTOM_RIM` (6 mm) of floor between the two openings (spec §4a).
  - At x 37 the fuse spans 17..57, so the opening can't start behind x 21.
  - The `component_pos_targets` rule changes from "2 mm ahead of the socket" to "`BODY_BOTTOM_RIM` +
    `FIT_SLIP` × 2 ahead".
- **The fuse panel laps under the floor; it doesn't sit flush in a rebate.**
  - A flush lap in a 7 mm floor can't hold both:
    - a flush-counterbored head with `MIN_WALL` under it (6 mm of panel);
    - a nut pocket with `M3_NUT_WALL` (4.8 mm of floor).
  - So the panel is a 6 mm doubler under the floor (underside z −17.85, 2.15 mm above `BODY_FLOOR`). A plug rises
    from it into the opening to the floor's top face and bears on the opening's edge all round. It still carries the
    floor's shear in bearing, and nothing goes below `BODY_FLOOR`.

## Setup (before Task 1)

- Create the worktree with superpowers:using-git-worktrees: branch `feat/body-closed-box` from `main`.
- First commit, `docs: closed-box body spec, figures and plan`. It contains:
  - the spec;
  - the two PNGs;
  - this plan.

---

### Task 1: Shell finite-element solver, validated

**Files:**
- Create: `cad/shell_fe.py`
- Modify: `cad/params.py` (add `PETG_NU` beside `PETG_E`)
- Test: `tests/cad/test_shell_fe.py`

**Interfaces:**
- Produces (all in `cad/shell_fe.py`):
  - `skin_section(t: float, skin: float | None) -> tuple[float, float]`. Returns the membrane and bending
    equivalent thicknesses of a plate `t` thick whose two skins, each `skin` thick, carry load and whose infill
    carries none. `None` means solid, `(t, t)`.
    - membrane = `min(t, 2 * skin)`;
    - bending = `(t**3 - max(0, t - 2 * skin)**3) ** (1 / 3)`.
  - `@dataclass(frozen=True) class Grid: name: str; origin: tuple[float, float, float]; u: tuple[float, float, float];
    v: tuple[float, float, float]; h: float; t: np.ndarray; skin: float | None`.
    - A flat, regular grid of square cells `h` on a side, with `t.shape` cells along u and v.
    - `t[i, j]` is the cell's thickness in mm, 0 for no material.
    - `u` and `v` are unit vectors, with `u × v` the shell's normal.
  - `class ShellModel(e_mpa: float, nu: float)` with:
    - `add_grid(grid: Grid) -> None`
    - `tie(a: str, b: str, tol: float = 1e-6) -> int`: every node of grid `a` lying in grid `b`'s plane (within
      `tol`) over one of `b`'s material cells follows `b` by `b`'s shape functions. Returns how many nodes were tied.
    - `rigid(name: str, master: tuple[float, float, float], spots: Sequence[tuple[str, tuple[float, float, float],
      float]]) -> int`: a rigid body. Every node of grid `g` within `r` of point `p`, for each `(g, p, r)` in `spots`,
      follows a new master node at `master`. Returns the master's node id.
    - `nodes(grid: str, where: Callable[[np.ndarray], bool]) -> list[int]` and `position(node: int) -> np.ndarray`
    - `solver(held: Mapping[int, tuple[int, ...]], means: Sequence[tuple[Sequence[int], int]] = ()) -> Solver`:
      - `held[node]` are the dof indices fixed at zero (0–2 translations, 3–5 rotations);
      - each `(nodes, dof)` in `means` holds that dof's mean over the nodes at zero (no reaction under a balanced load).
      - Factorizes once.
  - `class Solver.solve(loads: Mapping[int, Sequence[float]]) -> Solution`: loads are 6-vectors in N and N·mm.
  - `class Solution`:
    - `u(node) -> np.ndarray`: shape (6,), in mm and rad;
    - `peak_stress_mpa() -> tuple[float, str, np.ndarray]`: the largest von Mises stress at a skin face, its grid and
      the point.
- Element: flat-shell quads, one per material cell:
  - membrane: bilinear plane stress with a drilling stiffness;
  - bending and transverse shear: MITC4.
  - The builder may use another element if the tests below pass.
- The solver uses `scipy.sparse` and `splu`. Ties, rigid bodies and means are applied by elimination or penalty
  (the builder's choice); either way, a reaction must not appear where the tests say none does.

- [ ] **Step 1: Write the failing tests** in `tests/cad/test_shell_fe.py`

```python
def test_skin_section_counts_only_the_skins():
    assert shell_fe.skin_section(2.0, 1.26) == pytest.approx((2.0, 2.0))
    m, b = shell_fe.skin_section(7.0, 1.26)
    assert m == pytest.approx(2.52) and b == pytest.approx((7.0**3 - 4.48**3) ** (1 / 3))
    assert shell_fe.skin_section(4.0, None) == (4.0, 4.0)

def test_cantilever_strip_matches_beam_theory():
    # strip 120 x 12 x 4, h 2, clamped at x = 0, 10 N down shared by the tip nodes
    # w_tip == F L^3 / (3 E b t^3 / 12) within rel 0.10 (E = PETG_E, solid section)

def test_cantilever_root_stress_matches_beam_theory():
    # same strip: peak_stress_mpa()[0] == 6 F L / (b t^2) within rel 0.15

def test_closed_square_tube_twist_matches_bredt():
    # square tube 300 long, 60 x 60, t 2 (uniform t, so no warping): four grids (two in xy, two in xz),
    # the webs tied to the flanges along their edges, each end tied to a rigid body; one end held in all six dofs,
    # a torque T = 1e4 N mm about x at the other.
    # rotation == T L (4 * 60 / 2) / (4 (60 * 60)^2 G) within rel 0.10, G = PETG_E / (2 (1 + PETG_NU))

def test_tie_joins_two_grids_like_one():
    # the cantilever strip split at x = 60 into two grids, one tied to the other:
    # tip deflection equals the one-grid strip's within rel 0.02

def test_means_hold_without_reaction():
    # a free square plate with z held at two corners and the mean z of the other two held at zero; equal and
    # opposite z loads at those two: the sum of the reactions is 0 within 1e-6 N, and the plate twists
```

- [ ] **Step 2: Run the tests to make sure they fail**

Run: `python -m pytest tests/cad/test_shell_fe.py -v`
Expected: FAIL, `ModuleNotFoundError: cad.shell_fe`

- [ ] **Step 3: Add `PETG_NU = 0.38`** to `cad/params.py`: "PETG Poisson's ratio (typical datasheet value; the
  body's shell check)".
- [ ] **Step 4: Implement `cad/shell_fe.py`** to the interfaces above.
- [ ] **Step 5: Run the tests to make sure they pass**

Run: `python -m pytest tests/cad/test_shell_fe.py -v`
Expected: 6 passed

- [ ] **Step 6: Commit** `cad/shell_fe.py`, `cad/params.py` and `tests/cad/test_shell_fe.py`, as
  `feat(body): shell FE solver validated against beam theory and Bredt`.

---

### Task 2: The body's shell model and load cases (today's body)

**Files:**
- Create: `cad/body_stiffness.py`
- Modify: `cad/body.py` (add `WallLine`, `wall_lines()`)
- Test: `tests/cad/test_body_stiffness.py`

**Interfaces:**
- Consumes: Task 1's `shell_fe`. It also uses:
  - `body.body_solids()` and `body.hip_location`;
  - `body_top._top_holes()` and `body_servo_pad.screw_holes()`;
  - `stiffness.governing_force()` and `stiffness.feet(stance, legs)`;
  - `mass_report.tripods()`;
  - `battery_rail.bolt_points()` and `body.battery_location()`;
  - `arm.arm_inertial(q_deg)`, `arm.far_corners()`, `arm.held_item_point(q_rad)`, `arm.item_kg()` and
    `arm.steps_missing()`.
- Produces:
  - In `cad/body.py`:
    - `class WallLine(NamedTuple): name: str; a: tuple[float, float]; b: tuple[float, float]; half: float;
      label: str`. A wall's mid-line in plan, the half-width to sample across it, and the `body_solids()` label of
      the solid that holds it.
    - `wall_lines() -> list[WallLine]`. Today it returns one line per spacer wall, along its columns at the
      spacer's y, `half = BODY_SPACER_BOSS[1] / 2 + 1`, label `body_spacer_{i}`. Task 6 re-points it at the new
      walls.
  - In `cad/body_stiffness.py`:
    - Module constants, "(not a part dimension)":
      - `MESH = 4.0`: mm, the grid's node spacing;
      - `TWIST_STATIONS = (-90.0, -20.0, 20.0, 90.0)`: body x of the twist share's sections;
      - `SAMPLE_DZ = 0.5`: mm between thickness samples.
    - `@functools.cache model(mesh: float = MESH) -> BodyModel`, with `BodyModel(NamedTuple): fe: ShellModel;
      hips: dict[str, int]; pad: int; rail: int`. The last three are rigid-body master nodes.
    - `twist(mesh: float = MESH) -> Twist(nm_per_deg: float, shares: dict[str, float])`. The share keys are
      `"behind"`, `"at"` and `"ahead"`.
    - `hip_cases() -> list[HipCase(leg, stance, tilt_deg, shift_mm, foot_mm, mm_per_n)]`: every leg at `walk` and
      `low`.
    - `pad_cases() -> list[PadCase(pose, tilt_deg, gripper_mm, deg_per_nm)]`: `"stowed"` and `"pick"`. Returns `[]`
      when `arm.steps_missing()`.
    - `floor_cases() -> list[FloorCase(tripod: tuple[str, ...], mm, mm_per_n)]`: both tripods.
    - `peak_stresses() -> dict[str, tuple[float, str]]`: case name → (MPa, grid name), at the cases' real loads.
    - `baseline_params(commit: str, date: str) -> str`: the `params.py` block of Task 3's measured constants.
    - `main(argv=None) -> int`: `python -m cad.body_stiffness` prints every case; `--baseline COMMIT DATE` prints
      the params block.

**The model** (fixed here, before the baseline; changing it later means re-measuring the old body from its commit):
- **Plates:** one grid each, on the plate's nominal mid-plane: bottom z −8.35, top z 35.15. It spans the outline's
  bounding box at `MESH`.
  - Each cell's thickness is the plate solid's material measured along z through the cell's centre, sampled every
    `SAMPLE_DZ`.
    - Bottom plate band: `bottom_z()`.
    - Top plate band: `top_z()[1] - ARM_PAD_T` .. `top_z()[1]`.
  - Cells on a `wall_lines()` footprint take the plate's nominal thickness, so wall material isn't counted twice.
  - Skin: `PRINT_SETTINGS["frame"][0] * PRINT_LINE_W`.
- **Walls:** one vertical grid per `WallLine`. It runs from the bottom plate's mid-plane to the top plate's, `u`
  along the line.
  - Each cell's thickness is sampled across the line (±`half`) from the labelled solid. Cells inside a plate's
    z band copy the nearest cell outside it.
  - Each wall is tied to both plates (`tie`): bolted wall feet count as bonded.
- **Hip nodes:** one `rigid` body per leg, its master at `hip_location(leg).position` (z 0). It joins:
  - the top plate's nodes within `SERVO_SCREW_CBORE_D / 2 + MIN_WALL` of each top case screw (`body_top._top_holes`
    through the servo frame);
  - the bottom plate's nodes within the same radius of each bottom case screw (`body_servo_pad.screw_holes`);
  - the bottom plate's nodes within `PITCH_SPACER_D / 2 + MIN_WALL` of the hip axis (the axle's boss).
  - This is the servo block and the rigid coxa bracket, as the spec's load path says.
- **Arm pad:** a rigid body over the top plate's nodes within `M3_HEAD_D / 2 + MIN_WALL` of each `body_top.arm_holes()`
  point. Its master is at `body_top.build().datums["arm_pad"]`.
- **Rail:** a rigid body over the bottom plate's nodes within the same radius of each rail bolt point at `BATT_X`.
- **Supports:**
  - Hip case: z at the other tripod's three hips, x and y at its first hip (`LEG_NAMES` order), y at its second.
  - Twist case:
    - z held at LR and RR, x and y at LR, x at RR;
    - the mean z of LF and RF held at zero.
  - Arm pad case: z at all six hips, x and y at LF, x at RF.
  - Floor case: as the hip case, for each tripod.
- **Loads:** F is `stiffness.governing_force().newtons`.
  - **Twist:** +F z at LF's master and −F z at RF's.
    - Twist angle = (w_LF − w_RF) / (y_LF − y_RF).
    - `nm_per_deg` = F (y_LF − y_RF) / 1000 / degrees(angle).
    - Shares: each section's x-rotation is the least-squares dz/dy of both plates' nodes within `MESH / 2` of a
      `TWIST_STATIONS` x. The shares are the three intervals' rotations over the total.
  - **Hip:**
    - r is the foot's plan offset from the hip at the stance (`stiffness.feet`). Load: Fz = +F and the moment
      r × (0, 0, F) at the hip's master.
    - `tilt` is the master's rotation about the moment's axis, `shift` its uz.
    - `foot_mm` = |shift + tilt·|r||, and `mm_per_n` = `foot_mm` / F.
  - **Arm pad:**
    - Load: the weight W of `arm.arm_inertial(q)` plus the item (`arm.item_kg()` at `arm.held_item_point`),
      × `SHOCK_FACTOR`, applied at the pad's master as a force and the moment of W about it.
    - Poses: `ARM_STOW_DEG`, and for `"pick"` the one of `arm.far_corners()` whose moment is the largest.
    - `deg_per_nm` = tilt / |horizontal moment in N·m|.
    - `gripper_mm` = tilt × the item point's distance from the pad.
  - **Floor:**
    - Load: `BATT_MASS_G` × g × `SHOCK_FACTOR` (in N) at the rail's master.
    - `mm` = |uz| at the master, and `mm_per_n` = `mm` / load.
- **Run time:** the whole check, sampling included, under 120 s on this machine (cached for the build).

- [ ] **Step 1: Write the failing tests** in `tests/cad/test_body_stiffness.py`

```python
def test_wall_lines_today_are_the_spacer_walls():
    lines = body.wall_lines()
    assert [l.label for l in lines] == [f"body_spacer_{i}" for i in range(len(P.BODY_SPACERS))]

def test_plate_grids_read_the_cad():
    # the bottom plate grid's material area (cells with t > 0) x MESH^2 is within 5 % of the plate's top-face area;
    # the cell at the centre of the first of body_bottom._windows(), if there is one, has t == 0; the cell on each
    # hip axis has t == pytest.approx(7, abs=0.5)

def test_cases_are_finite_and_positive():
    tw = body_stiffness.twist()
    assert tw.nm_per_deg > 0 and sum(tw.shares.values()) == pytest.approx(1.0, abs=0.02)
    assert len(body_stiffness.hip_cases()) == 12 and all(c.mm_per_n > 0 for c in body_stiffness.hip_cases())
    assert len(body_stiffness.floor_cases()) == 2

def test_twist_converges_with_the_mesh():                # Review Focus 4
    a, b = body_stiffness.twist(), body_stiffness.twist(mesh=0.75 * body_stiffness.MESH)
    assert a.nm_per_deg == pytest.approx(b.nm_per_deg, rel=0.05)

def test_check_runs_in_time():
    # a fresh model (caches cleared) plus every case in under 120 s
```

- [ ] **Step 2: Run the tests to make sure they fail**

Run: `python -m pytest tests/cad/test_body_stiffness.py -v`
Expected: FAIL, `AttributeError: module 'cad.body' has no attribute 'wall_lines'`

- [ ] **Step 3: Implement `body.wall_lines()` and `cad/body_stiffness.py`** to the model above.
- [ ] **Step 4: Run the tests to make sure they pass**

Run: `python -m pytest tests/cad/test_body_stiffness.py -v`
Expected: 5 passed

- [ ] **Step 5: Print today's numbers**

Run: `python -m cad.body_stiffness`
Expected:
- twist N·m/deg, with its rear share;
- 12 hip rows;
- 2 pad rows, or "skipped: arm STEP files missing";
- 2 floor rows;
- peak stresses.
Paste the output into the commit message body.

- [ ] **Step 6: Commit** the module, `cad/body.py` and the test, as
  `feat(body): shell model of the body and its load cases`.

---

### Task 3: Baselines, the reported rows and the structure mass

**Files:**
- Modify:
  - `cad/params.py` (the baseline block);
  - `cad/mass_report.py` (`STRUCTURE_PARTS`, `structure_mass_g`);
  - `cad/checks.py` (`body_stiffness_checks` into `CHECKS` after `stiffness_checks`; docstring);
  - `cad/README.md` ("Strength and stiffness": the body model).
- Test: `tests/cad/test_body_stiffness.py`, `tests/cad/test_mass_report.py`

**Interfaces:**
- Produces:
  - `mass_report.STRUCTURE_PARTS = ("body_bottom", "body_top", "body_spacer", "body_servo_pad", "fuse_panel")`.
  - `mass_report.structure_mass_g() -> float`: Σ over the names in `parts.PART_COUNTS`; for each, the count × its
    `solid_inertial(part.solid, effective_density(part))` mass in g.
  - In params, measured on `b2d4da5` (`main` when this plan was written; Tasks 1–2 change no geometry). All are printed
    by `python -m cad.body_stiffness --baseline b2d4da5 <today's date>`:
    - `BODY_BASELINE_TWIST_NM_PER_DEG: float`
    - `BODY_BASELINE_HIP_MM_PER_N: dict[str, float]` (key `"LF walk"`, ...)
    - `BODY_BASELINE_PAD_DEG_PER_NM: dict[str, float]`
    - `BODY_BASELINE_FLOOR_MM_PER_N: dict[str, float]` (key `"LF RM LR"`, ...)
  - `BODY_STRUCTURE_BASELINE_G = 407.6` (measured, same commit), `BODY_TWIST_GAIN_MIN = 3.0` and
    `BODY_MASS_CUT_MIN = 0.15`.
  - `checks.body_stiffness_checks() -> list[CheckResult]`, all `hard=False` until Task 10:
    - "body stiffness: twist": ok ⇔ ratio ≥ `BODY_TWIST_GAIN_MIN`. The value gives N·m/deg, the ratio and the
      shares.
    - "body stiffness: hips": ok ⇔ every case's `mm_per_n` ≤ its baseline. The value gives the worst ratio, its
      case, and the body's foot mm at F next to `DEFLECTION_MAX`.
    - "body stiffness: arm pad": as hips; the value says "skipped: ..." when `pad_cases()` is empty (ok).
    - "body stiffness: battery floor": as hips.
    - "body stiffness: peak stress": ok ⇔ peak < `PETG_STRENGTH_MPA`; reported.
    - "body: structure mass": ok ⇔ `structure_mass_g()` ≤ (1 − `BODY_MASS_CUT_MIN`) × `BODY_STRUCTURE_BASELINE_G`.
      The value gives g, the cut in % and the goal.

- [ ] **Step 1: Write the failing tests**

```python
# tests/cad/test_mass_report.py (it holds whatever the body is, so it survives the later tasks)
def test_structure_mass_counts_the_structure():
    built, n = parts.build_all(), parts.PART_COUNTS
    want = sum(n[k] * mass_report.solid_inertial(built[k].solid, effective_density(built[k])).mass / mass_report.KG_PER_G
               for k in mass_report.STRUCTURE_PARTS if k in n)
    assert mass_report.structure_mass_g() == pytest.approx(want)
    assert {"body_bottom", "body_top", "body_servo_pad"} <= set(mass_report.STRUCTURE_PARTS)

# tests/cad/test_body_stiffness.py
def test_rows_compare_against_the_baseline(monkeypatch):
    monkeypatch.setattr(body_stiffness, "twist", lambda mesh=None: body_stiffness.Twist(
        3.0 * P.BODY_BASELINE_TWIST_NM_PER_DEG, {"behind": .5, "at": .3, "ahead": .2}))
    rows = {r.name: r for r in checks.body_stiffness_checks()}
    assert rows["body stiffness: twist"].ok and "3.00" in rows["body stiffness: twist"].value
    # and a hip case 1 % softer than its baseline makes "body stiffness: hips" not ok

def test_baseline_keys_cover_every_case():
    assert set(P.BODY_BASELINE_HIP_MM_PER_N) == {f"{n} {s}" for n in LEG_NAMES for s in ("walk", "low")}
    assert set(P.BODY_BASELINE_FLOOR_MM_PER_N) == {" ".join(t) for t in mass_report.tripods()}
```

- [ ] **Step 2: Run them to make sure they fail**

Run: `python -m pytest tests/cad/test_mass_report.py::test_structure_mass_today tests/cad/test_body_stiffness.py -v`
Expected: FAIL (`AttributeError` on `structure_mass_g`, `BODY_BASELINE_*`)

- [ ] **Step 3: Measure and paste the baseline.**

Run: `python -m cad.body_stiffness --baseline b2d4da5 <today's date>`. Paste its block into `params.py`, after
`DEFLECTION_MAX`.

Check that `python -c "from cad import mass_report; print(mass_report.structure_mass_g())"` prints 407.6 (± 0.2).
This is the one time the mass baseline is checked against the body it was measured on.

- [ ] **Step 4: Implement** `structure_mass_g` and `body_stiffness_checks`. Add the README's body-model bullets:
  - what is modelled;
  - what is left out: the deck, the battery and the rail as structure; fastener slip; the walls' bolted feet are
    bonded; servo housings rigid.
- [ ] **Step 5: Run the tests to make sure they pass**, then `python -m cad.checks`.

Expected:
- the new rows print PASS for the stiffness ratios (1.00);
- "body: structure mass" prints FAIL, reported (407.6 g > 346.5 g);
- no hard row fails.

- [ ] **Step 6: Commit**, as `feat(body): stiffness and mass baselines of today's body, reported rows`.

---

### Task 4: Slimmer hip lobes (the user's option A)

**Files:**
- Modify:
  - `cad/body.py`: `hip_nose()`, `outline_with(nose)`, `plate_outline()` → `outline_with(hip_nose())`,
    `hip_keep()`'s nose → `hip_nose() ∩ (x ≥ 0)`, `edge_wall_problems(part)`;
  - `cad/params.py`: `BODY_HIP_COLLAR_R = 22.0`, `BODY_LOBE_FILLET_R = 5.0`;
  - `cad/checks.py`: a hard row "walls: plate holes to the edge".
- Test: `tests/cad/test_body.py`

**Interfaces:**
- Produces:
  - `body.hip_nose() -> Face` (leg frame):
    - `_disc(BODY_HIP_COLLAR_R)` ∪ `_sector(0.001, r_nose, lo − d, hi + d)`, with `(lo, hi) = COXA_LOOP_DEG`,
      d = degrees(`MIN_WALL` / `COXA_LOOP_R[1]`) and r_nose = `COXA_SPINE_X − BODY_LEG_CLEAR`;
    - ∩ `_disc(r_nose)`;
    - its concave corners rounded to `BODY_LOBE_FILLET_R` (`offset` +r then −r, `Kind.ARC`).
  - `body.outline_with(nose: Face) -> Face`: today's `plate_outline` construction with each hip's disc replaced by
    `nose` moved to the hip. The leg sweep is cut after the rounding, as today.
  - `body.edge_wall_problems(part: BuiltPart) -> list[str]`: through-cuts of the part's flat face, of area <
    `_MIN_WINDOW`, whose plan distance to `plate_outline()`'s outer wire is < `MIN_WALL`.

- [ ] **Step 1: Write the failing tests**

```python
R_NOSE = P.COXA_SPINE_X - P.BODY_LEG_CLEAR

def test_outline_only_shrinks():
    old = body.outline_with(body._disc(R_NOSE))
    assert old.cut(body.plate_outline()).area > 4000                  # about 5 070 mm^2 trimmed
    extra = body.plate_outline().cut(old)
    assert extra is None or extra.area < 1e-3

def test_hip_lobes_cover_the_coxa_loops(leg_name):
    lo, hi = P.COXA_LOOP_DEG
    loop = body._sector(*P.COXA_LOOP_R, lo, hi).moved(body.hip_location(leg_name))
    covered_today = loop.intersect(body.outline_with(body._disc(R_NOSE)))
    left = covered_today.cut(body.plate_outline())
    assert left is None or left.area < 1.0

def test_plates_stay_249_square():
    bb = body.plate_outline().bounding_box()
    assert (bb.size.X, bb.size.Y) == pytest.approx((249.0, 249.0))

def test_lobe_corners_rounded():
    n, r = body.hip_nose(), P.BODY_LOBE_FILLET_R
    closed = offset(offset(n, r, kind=Kind.ARC), -r, kind=Kind.ARC)
    assert closed.area == pytest.approx(n.area, rel=0.005)

def test_plate_holes_keep_min_wall_to_the_edge():
    for part in (body_bottom.build(), body_top.build()):
        assert body.edge_wall_problems(part) == [], part.name
```

- [ ] **Step 2: Run them to make sure they fail.** Expected: FAIL (`AttributeError: outline_with`).
- [ ] **Step 3: Implement** as above.
- [ ] **Step 4: Run** `python -m pytest tests/cad/test_body.py tests/cad/test_components.py -v` and expect them all
  to pass, then `python -m cad.build`.
  - Expected: exit 0.
  - "body: structure mass" falls by about 35 g.
  - The stiffness rows report the trim's effect.
  - The corner servos' top case-screw holes are about 3.3 mm from the edge.
- [ ] **Step 5: Commit** `cad/body.py`, `cad/params.py`, `cad/checks.py`, the tests, `cad/out/mass_properties.json`
  and `cad/README.md`, as `feat(body): hip lobes trimmed to the coxa leads' loops`.

---

### Task 5: The wall layout (and the IMU moves forward)

**Files:**
- Create: `cad/body_walls.py`
- Modify:
  - `cad/params.py`: `BODY_WALL_T`, `BODY_WALLS`, `BODY_ARCH_CLEAR`, `BODY_WALL_BOLT_PITCH`, `BODY_WALL_BOSS`,
    `BODY_SPARE_BOLTS`;
  - `COMPONENT_POS["bno085"]`: x 3.0 → 5.0, comment updated.
- Test: `tests/cad/test_body_walls.py`

**Interfaces:**
- Params:
  - `BODY_WALL_T = MIN_WALL`.
  - `BODY_WALLS`: tuples of `(name, x0, x1, y0, y1, mirrored)`, from the spec's §1 table. The W4 rear end is −90.
    ```
    ("W1", -12, 68, 48, 51, True), ("W2", 65, 68, 36.5, 51, True), ("W2", 65, 118, 36.5, 39.5, True),
    ("W2", 115, 118, -39.5, 39.5, False), ("W3", -12, -9, -51, 51, False), ("W4", -90, -16, 56, 59, True),
    ("W5", -50.2, -18.5, 79, 82, True), ("W6", 18.5, 50.2, 79, 82, True), ("W7", 18.5, 21.5, 51, 79, True),
    ("W7", -21.5, -18.5, 59, 79, True)
    ```
  - `BODY_ARCH_CLEAR = 0.5`, `BODY_WALL_BOLT_PITCH = 50.0`, `BODY_WALL_BOSS = (12.0, 10.0)` (along × across) and
    `BODY_SPARE_BOLTS = 3` (per W4: approach B).
- Produces (all in `cad/body_walls.py`):
  - `class Wall(NamedTuple): name: str; x0: float; x1: float; y0: float; y1: float` and `walls() -> list[Wall]`:
    `BODY_WALLS`, the mirrored ones listed for both sides.
  - `door() -> tuple[float, float]`: W3's door, y = `XT60_Y` ± (xt60 half-width + `XT60_FINGER`), full height.
  - `class Arch(NamedTuple): wall: str; s0: float; s1: float; z_top: float` and `arches() -> list[Arch]`.
    - Wherever a wall's footprint, foot to top, meets a `*_body_lead` or `*_deck_lead` keep-out or a
      `body_servo_pad_*`: an opening at the foot, `BODY_ARCH_CLEAR` round it.
    - Its roof has 45° sides, or a bridge no wider than `PRINT_TEARDROP_MIN_D`.
  - `class BoltPoint(NamedTuple): wall: str; x: float; y: float; kind: str` and `bolt_points() -> list[BoltPoint]`.
    - `"foot"`: at each wall end and junction, and ≤ `BODY_WALL_BOLT_PITCH` apart along the wall, off arches and the
      door.
    - `"deck"`: at each `DECK_POSTS` point.
    - `"spare"`: `BODY_SPARE_BOLTS` along each W4.
  - `solid() -> Part`: the walls in the body frame, z `bottom_z()[1]` .. `top_z()[0]`.
    - Includes W3's door, the arches, and a `BODY_WALL_BOSS` round each bolt point.
    - Not cut yet: no holes, no slots, no lattice.
  - `layout_problems() -> list[str]`:
    - a wall off `plate_outline()`;
    - a wall within `SERVO_CLEAR` of a coxa servo;
    - any overlap of `solid()` with a `*_coxa_lead`, `*_coxa_loop` or `*_coxa_plug_*` keep-out (R28);
    - an overlap with any `body_solids()` solid other than the plates and `body_spacer_*`;
    - the XT60 reach box (`xt60_reach_hits` geometry) at either rail end meeting a wall.

- [ ] **Step 1: Write the failing tests**

```python
def test_layout_has_no_problems():
    assert body_walls.layout_problems() == []

def test_walls_mirror():
    names = [w.name for w in body_walls.walls()]
    assert names.count("W1") == 2 and names.count("W3") == 1 and len(names) == 18

def test_arches_only_where_the_concept_needs_them():     # openings that overlap on one wall merge into one arch
    a = body_walls.arches()
    assert {x.wall for x in a} == {"W1", "W4"} and len(a) == 4
    assert all(x.z_top <= 1.4 + P.BODY_ARCH_CLEAR + 1e-6 for x in a)

def test_door_passes_the_xt60_pair():
    assert body_walls.door() == pytest.approx((-33.0, -5.0))

def test_foot_bolts_every_50_mm(wall):           # parametrized over walls()
    # consecutive "foot" points along the wall <= BODY_WALL_BOLT_PITCH apart, one within BODY_WALL_BOSS[0] of each end

def test_deck_posts_bolt_into_w5_and_w6():
    for x, y in P.DECK_POSTS:
        assert any(b.kind == "deck" and b.wall in ("W5", "W6") and (b.x, b.y) == (x, y) for b in body_walls.bolt_points())

def test_imu_clears_w3():
    # the BNO085's box at COMPONENT_POS is 1.5 mm ahead of W3's front face (x -9): pytest.approx(1.5)
```

- [ ] **Step 2: Run them to make sure they fail.** Expected: `ModuleNotFoundError: cad.body_walls`.
- [ ] **Step 3: Implement** the params, the IMU move and `cad/body_walls.py`.
- [ ] **Step 4: Run them to make sure they pass**, then the IMU tests:
  `python -m pytest tests/cad/test_body_walls.py tests/cad/test_components.py -k "imu or walls" -v`.
- [ ] **Step 5: Commit**, as `feat(body): the closed box's wall layout, its arches, door and bolt points`.

---

### Task 6: The walls replace the spacer walls

**Files:**
- Modify:
  - `cad/parts/body_top.py`: the walls joined to the sheet.
    - Each foot bolt point gets a `NutSlot`, with the channel across the wall.
    - Each deck point gets a `NutSlot` at today's height. `deck.py` and its M3 × 35 don't change.
    - Each spare point gets a clearance hole through the plate and a slot. Its slot is listed in
      `reserved_nut_slots()`, not in `nut_pockets`.
    - The spacer thickenings and `DECK_NUT_BOSS` are removed.
    - The windows keep clear of the walls' footprints + `BODY_TOP_WEB`; nothing is cut within W4's footprint +
      `BODY_TOP_WEB`.
    - `lead_openings()` gains the openings the spec says the top plate must keep. Until now these openings were
      only windows:
      - the middle legs' risers, where `deck_lead_route("LM"/"RM")` rises at y ±`BODY_LEAD_MID_Y`, sized like the
        corner legs';
      - a battery-lead pass inside the main box near the fuse, for the fuse-to-kill-switch and bucks leads:
        new param `BATT_LEAD_PASS = (20.0, 10.0)`, an estimate the README lists. The builder places it clear of the
        walls, the deck posts and the arm pad.
    - The `BODY_LEAD_RISE_X` and `BODY_LEAD_RISE_Y` comments describe the side boxes instead of the spacer walls.
  - `cad/parts/body_bottom.py`: an M3 clearance hole up to each foot bolt, its head counterbored flush in the
    underside; the spacer holes go; the full-thickness zones follow the walls' feet.
  - `cad/body.py`:
    - `wall_lines()` follows `body_walls.walls()`, with label `"body_top"`;
    - `body_parts()` loses the spacers;
    - `horn_arm_problems()` loses the spacer heads;
    - `spacer_locations()` is deleted.
  - `cad/parts/__init__.py`: `body_spacer` is removed from `PART_COUNTS`.
  - `cad/params.py`:
    - remove `BODY_SPACER_BOSS`, `BODY_SPACER_T`, `BODY_SPACER_PITCH`, `BODY_TOP_SPACER_T`, `BODY_SPACERS` and
      `DECK_NUT_BOSS`;
    - keep `DECK_NUT_BOSS_T` as the deck nut's depth under the plate;
    - re-derive `ARM_PAD_RIB_Y` and `BODY_FRONT_TAB_Y` from W2, so the tab stays 39.5.
  - `cad/checks.py`: the docstring's test names.
  - `cad/README.md`: Body steps 1, 2, 5, 6 and 11 rewritten per spec §6; Printing, the top plate's height and print
    time.
- Delete: `cad/parts/body_spacer.py`
- Test:
  - `tests/cad/test_body.py`: replace `test_spacer_bolts_line_up` and `test_spacers_stand_between_the_plates`; update
    `test_part_registry`, `test_body_solids_labels` and `test_print_poses`.
  - `tests/cad/test_components.py`: `test_top_plate_nuts_counted`, `test_deck_on_posts_over_the_top_plate`.
  - `tests/test_cad_params.py`.
  - `tests/cad/test_body_stiffness.py`: `test_wall_lines_today_are_the_spacer_walls` becomes
    `test_wall_lines_are_the_walls`, with one line per `body_walls.walls()` entry, label `"body_top"`.

**Interfaces:**
- Consumes: Task 5's `body_walls.walls()`, `door()`, `arches()`, `bolt_points()` and `solid()`.
- Produces:
  - `body_top.wall_nut_slot(b: body_walls.BoltPoint) -> NutSlot`;
  - `body_top.reserved_nut_slots() -> list[NutSlot]`;
  - `body_bottom.wall_bolt_holes() -> list[tuple[float, float]]`.
- Screw lengths:
  - foot bolts: `screw_length((z1 − z0) − M3_HEAD_H + slot face)`, which is M3 × 10, as the spacers' bottom bolts
    were;
  - in the BOM, the foot bolts' screws and nuts go on `body_top`'s and `body_bottom`'s lines, and the spare points
    add none.

- [ ] **Step 1: Write the failing tests** in `tests/cad/test_body.py`

```python
def test_walls_join_the_plates(solids):
    top = body_top.build().solid
    for w in body_walls.walls():                     # mid-length, 1 mm under the top plate (the lattice's top strip)
        assert top.is_inside(Vector((w.x0 + w.x1) / 2, (w.y0 + w.y1) / 2, Z_TOP_IN - 1.0)), w
    for b in body_walls.bolt_points():               # every boss reaches down to the bottom plate
        assert top.is_inside(Vector(b.x + P.M3_CLEAR, b.y, Z_BOT_IN + 1.0)), b
    assert body.body_solid_overlaps() == []

def test_middle_leads_and_battery_leads_pass_the_top_plate():
    # body.deck_lead_problems("LM") == body.deck_lead_problems("RM") == []; the BATT_LEAD_PASS opening is a
    # through-cut of body_top inside W1-W1 and W3-W2

def test_wall_bolts_line_up():
    # every foot BoltPoint: a clearance hole through the bottom plate, head seat at Z_BOT_OUT + M3_HEAD_H
    # (body.head_seat), and a NutSlot in body_top.nut_pockets on the same axis; screws are M3 x 10

def test_top_plate_lowers_into_place(solids):        # Review Focus 1
    # body_top moved up by 0, 5, ..., 45 mm: hits() < CLEAR_VOL against everything placed before it
    # (bottom plate, servos, pads, the IMU, the fuse, the rail and the latch, every *_body_lead and *_deck_lead
    # keep-out), the plugs' own lay-in checks aside

def test_wall_nut_channels_open_to_free_space():    # Review Focus 2
    # for each wall NutSlot: a box of M3_NUT_AF x M3_NUT_DEPTH, 10 mm long, continuing its channel past the boss's
    # face, meets no material of body_top

def test_wall_bolts_clear_of_the_idler_arms():      # Review Focus 3
    for x, y in body_bottom.wall_bolt_holes():
        for n in LEG_NAMES:
            assert not body.under_horn_arm((body.hip_location(n).inverse() * Location((x, y, 0))).position,
                                           P.M3_HEAD_D / 2 + 1.0), (x, y, n)

def test_top_plate_solid_over_w4():
    # no through-cut but the spare bolts' holes within W4's footprint grown by BODY_TOP_WEB

def test_spare_bolt_points_ready():
    assert len(body_top.reserved_nut_slots()) == 2 * P.BODY_SPARE_BOLTS
    assert nut_wall_violations(body_top.build().solid, body_top.reserved_nut_slots()) == []
```

- [ ] **Step 2: Run them to make sure they fail** (`AttributeError`s, then the spacer assertions).
- [ ] **Step 3: Implement** the changes listed under Files.
- [ ] **Step 4: Run the whole CAD suite and the build**

Run: `python -m pytest tests/cad tests/test_cad_params.py -q`, then `python -m cad.build`
Expected:
- all tests pass, and the build exits 0;
- the BOM loses `body_spacer` and its 12 M3 × 8, 12 M3 × 10 and 24 nuts;
- "body stiffness: twist" reports its ratio. Expect well above 3 × with the plates not yet windowed; the hand estimate
  is 5–10 ×.

- [ ] **Step 5: Commit** everything above, with the regenerated mass file and README, as
  `feat(body): walls hang from the top plate and replace the spacer walls`.

---

### Task 7: Lattice webs

**Files:**
- Modify:
  - `cad/body_walls.py`: `lattice_openings(wall) -> list[Face]` (the wall's local plane), cut in `solid()`;
  - `cad/params.py`: `BODY_LATTICE_CELL`, `BODY_LATTICE_STRUT`, `BODY_LATTICE_RIM`, `BODY_LATTICE_KEEP`, and a
    per-wall `lattice` flag. The flag is a seventh field on every `BODY_WALLS` entry, True unless a wall is the solid
    fallback; `body_walls.Wall` gains `lattice: bool`.
- Test: `tests/cad/test_body_walls.py`

**Interfaces:**
- Openings are squares turned 45° (diamonds), `BODY_LATTICE_CELL` across, in a row at mid-height.
  - Struts between them are ≥ `BODY_LATTICE_STRUT` (≥ `MIN_WALL`) wide.
  - The strips along the top and the foot are `BODY_LATTICE_RIM` deep.
  - No opening comes within `BODY_LATTICE_KEEP` of a boss, a wall's end, a junction, an arch or the door.
- Start at `BODY_LATTICE_CELL = 24`, `BODY_LATTICE_RIM = 6` and `BODY_LATTICE_KEEP = 6`. The builder tunes them with
  the stiffness rows.
  - A wall whose lattice costs a stiffness row its pass is set `lattice=False` (the spec's solid fallback).

- [ ] **Step 1: Write the failing tests**

```python
def test_lattice_prints_without_supports():
    assert overhangs(body_top.build()) == []

def test_lattice_struts_and_keep_zones():
    # every pair of openings in a wall >= BODY_LATTICE_STRUT apart; every opening >= BODY_LATTICE_KEEP from each
    # BoltPoint boss, wall end, arch and the door; openings' edges at 45 deg to z (their normals' z = +-sin 45)

def test_lattice_lightens_the_walls():
    # body_top's volume with lattice < its volume with every wall's lattice flag off (monkeypatched) by > 15 %
```

- [ ] **Step 2: Run them to make sure they fail.**
- [ ] **Step 3: Implement**, then run `python -m cad.checks`. Turn off the lattice on any wall whose loss flips a
  stiffness row.
- [ ] **Step 4: Run** `python -m pytest tests/cad -q` and `python -m cad.build`. Expected: pass, exit 0.
- [ ] **Step 5: Commit**, as `feat(body): lattice webs in the walls`.

---

### Task 8: The fuse access panel (and the fuse moves 5 mm forward)

**Files:**
- Create: `cad/parts/fuse_panel.py`
- Modify:
  - `cad/parts/body_bottom.py`:
    - `xt60_opening()` and `fuse_opening()`, explicit cuts;
    - nut pockets in the top face over the panel's bolts;
    - full thickness round the opening.
  - `cad/params.py`:
    - `FUSE_PANEL_T = M3_HEAD_H + MIN_WALL` (= 6), `FUSE_PANEL_LIP`, `FUSE_PANEL_BOLT_PITCH = 30.0`;
    - `COMPONENT_POS["fuse"]` x 42.0.
  - `cad/body.py`:
    - `component_pos_targets`: the fuse's rule is now `BODY_BOTTOM_RIM + 2 FIT_SLIP` ahead of the socket;
    - `body_parts()` adds `fuse_panel`.
  - `cad/parts/__init__.py`: `"fuse_panel": 1`.
  - `cad/body_stiffness.py`: the panel as its own grid, joined to the floor at its bolts only. A `rigid` spot pair
    per bolt joins its panel nodes and its floor nodes within `M3_HEAD_D / 2 + MIN_WALL`.
  - `cad/README.md`:
    - the "Changing the fuse" note;
    - Body step 2's fuse bullet: on the panel, strapped through its tie slots, leads with 30 mm of slack;
    - Printing.
- Test: `tests/cad/test_fuse_panel.py`; `tests/cad/test_components.py` (the fuse's position)

**Interfaces:**
- **Panel:** a `FUSE_PANEL_T` doubler under the floor, z `bottom_z()[0] − FUSE_PANEL_T` .. `bottom_z()[0]`.
  - `FUSE_PANEL_LIP` round the opening.
  - A plug rises into `fuse_opening()` to `BODY_FLOOR_TOP_Z`. It keeps at least a `MIN_WALL` ring bearing on the
    opening's edge all round, and is solid where the fuse sits.
  - A `FEMUR_TIE_SLOT` pair through it, either side of the fuse.
  - Bolts:
    - M3 up from below, heads counterbored flush in the panel's underside;
    - at least 4, ≤ `FUSE_PANEL_BOLT_PITCH` apart round the opening;
    - each into a nut pocket opening on the floor's top face.
  - Print pose: on its underside.
- `fuse_opening()`: the fuse's footprint at `COMPONENT_POS` + `FIT_SLIP` each side.
  `xt60_opening()`: the reach box's plan over the travel.
- Produces:
  - `fuse_panel.build() -> BuiltPart` (name `"fuse_panel"`, PETG, frame, its screws in the BOM);
  - `fuse_panel.bolt_points() -> list[tuple[float, float]]`.

- [ ] **Step 1: Write the failing tests**

```python
def test_floor_between_the_openings():
    gap = body_bottom.fuse_opening().distance_to(body_bottom.xt60_opening())
    assert gap >= P.BODY_BOTTOM_RIM - 1e-6

def test_panel_closes_the_opening_and_bears_on_its_edge():
    # the plug's top at BODY_FLOOR_TOP_Z; points just inside the opening's edge, mid-floor height, are panel material;
    # nothing of the panel below BODY_FLOOR; body_solid_overlaps() == []

def test_panel_bolts():
    pts = fuse_panel.bolt_points()
    assert len(pts) >= 4
    # going round the opening, each bolt's distance to the next is <= FUSE_PANEL_BOLT_PITCH;
    # heads flush (body.head_seat on the panel's underside), nut pockets in body_bottom pass nut_wall_violations

def test_panel_bolts_clear_of_the_idler_arms():      # Review Focus 3
    # as test_wall_bolts_clear_of_the_idler_arms, for fuse_panel.bolt_points()

def test_panel_drops_out_with_the_fuse():            # Review Focus 5
    # the panel and the fuse moved down 0..30 mm in 2 mm steps: hits() < CLEAR_VOL against every other body solid
    # and keep-out (the bottom plate included)

def test_fuse_rides_on_the_panel():
    # the fuse's box bottom at BODY_FLOOR_TOP_Z over the plug; the tie slot pair either side of it, through the panel
```

- [ ] **Step 2: Run them to make sure they fail** (`ModuleNotFoundError: cad.parts.fuse_panel`).
- [ ] **Step 3: Implement**, including the FE panel grid.
- [ ] **Step 4: Run** `python -m pytest tests/cad -q`, then `python -m cad.build`.
  - Expected: pass, exit 0.
  - `xt60_reach_hits` stays empty at both rail ends.
  - The stiffness rows show what the panel costs.
- [ ] **Step 5: Commit**, as `feat(body): the fuse on a structural access panel in the floor`.

---

### Task 9: The skins: thinning that works, trimmed hip cores, isogrid windows

**Files:**
- Modify:
  - `cad/body.py`: `hip_core() -> Face` (leg frame), `isogrid_windows(region: Face, pitch: float, rib: float,
    fillet: float) -> list[Face]`, `window_zones(plate: str) -> dict[str, Face]`;
  - `cad/parts/body_bottom.py`:
    - `_solid_zones()` is the hip cores, the wall-bolt pads, the rail, the IMU and the panel's rim;
    - `_thin()` is the rim-inset outline less those zones and the webs, with no windows;
    - `_windows()` is the isogrid in `BODY_BOTTOM_WINDOW_ZONES`;
  - `cad/parts/body_top.py`: `_windows()` is the isogrid in `BODY_TOP_WINDOW_ZONES`;
  - `cad/body_stiffness.py`: `window_search() -> list[tuple[str, str, float, bool]]` and the CLI's
    `--search-windows`;
  - `cad/params.py`: `BODY_ISOGRID_PITCH`, `BODY_ISOGRID_RIB`, `BODY_WINDOW_FILLET_R = 3.0`, `BODY_HIP_CORE_MARGIN =
    MIN_WALL`, `BODY_TOP_WINDOW_ZONES`, `BODY_BOTTOM_WINDOW_ZONES`.
- Test: `tests/cad/test_body.py`

**Interfaces:**
- `hip_core()`: the union of these, each grown by `BODY_HIP_CORE_MARGIN`:
  - the axle boss and its nut slot with the channel to the edge;
  - the tie slots and the strap channel;
  - the plug window;
  - the lead groove;
  - the case-screw counterbores.
- `window_zones(plate)`, where `plate` is `"body_top"` or `"body_bottom"`: named candidates, in the spec's order:
  - `"bay floor"` (bottom only: between and outside the rail's bolt lines);
  - `"noses"` (outboard of the walls round each hip);
  - `"tab"` (the front tab outside W2);
  - then `"side boxes"`;
  - `"main box"` (top only; the bottom's main box keeps its openings and panel).
- `window_search()`:
  - Tries zones in that order, per plate. Each try sets the zone params and clears the caches (`functools`
    `cache_clear` on the parts' `build`, `body.plate_outline`, `body_stiffness.model`).
  - Keeps a zone only if every stiffness row still passes: twist ≥ `BODY_TWIST_GAIN_MIN`, and no case softer than
    its baseline.
  - Returns (plate, zone, grams saved, kept).
  - The build never runs it. Its result goes into the two zone params.
- Isogrid: equilateral triangles at `BODY_ISOGRID_PITCH` with `BODY_ISOGRID_RIB` ribs and corners rounded to
  `BODY_WINDOW_FILLET_R`. They are clipped to the zone less `BODY_BOTTOM_RIM` (bottom) or `BODY_TOP_WEB` (top) of
  every edge, fixing, keep-out and wall. Pieces under `_MIN_WINDOW` are dropped.

- [ ] **Step 1: Write the failing tests**

```python
def test_thin_is_not_the_windows():
    assert sum(f.area for f in body_bottom._thin()) > 1.5 * sum(f.area for f in body_bottom._windows())

def test_floor_is_thin_off_the_cores():
    # probes: a thin spot (z0 + 1 not material, z1 - BODY_BOTTOM_THIN + 0.5 material); each hip core,
    # wall-bolt pad, rail slot, IMU pocket and panel rim full thickness (z0 + 0.5 material)

def test_windows_have_round_corners():
    for f in body_bottom._windows() + body_top._windows():
        arcs = [e for e in f.edges() if e.geom_type == GeomType.CIRCLE]
        assert arcs and min(e.radius for e in arcs) >= P.BODY_WINDOW_FILLET_R - 1e-6

def test_windows_keep_off_walls_fixings_and_w4():
    # no window within BODY_TOP_WEB of a wall's footprint, a bolt point, the arm pad, a lead opening or W4

def test_openings_kept():
    assert body.xt60_reach_hits(P.BATT_X_MIN) == [] and body.xt60_reach_hits(P.BATT_X_MAX) == []
```

- [ ] **Step 2: Run them to make sure they fail.**
- [ ] **Step 3: Implement** the geometry with both zone params empty, so the tests pass with no windows.
- [ ] **Step 4: Run the search and keep its result**

Run: `python -m cad.body_stiffness --search-windows`
Expected: one line per try (plate, zone, g saved, kept). Paste the kept zones into `BODY_TOP_WINDOW_ZONES` and
`BODY_BOTTOM_WINDOW_ZONES`, and the table into the commit message.

- [ ] **Step 5: Run** `python -m pytest tests/cad -q` and `python -m cad.build`. Expected: pass, exit 0.
- [ ] **Step 6: Commit**, as `feat(body): skins thinned and windowed by the stiffness check`.

---

### Task 10: The goals as hard rows; final regeneration

**Files:**
- Modify:
  - `cad/checks.py`: the twist, hips, arm pad and battery floor rows, and "body: structure mass", become
    `hard=True`;
  - `cad/README.md`: Strength and stiffness (the numbers' meaning and where the build prints them); "Thin walls on
    purpose" if anything went under `MIN_WALL`.
- Test: `tests/cad/test_body_stiffness.py`

- [ ] **Step 1: Write the failing test**

```python
def test_goal_rows_are_hard():
    hard = {r.name for r in checks.body_stiffness_checks() if r.hard}
    assert hard == {"body stiffness: twist", "body stiffness: hips", "body stiffness: arm pad",
                    "body stiffness: battery floor", "body: structure mass"}
```

- [ ] **Step 2: Run it to make sure it fails**, then make the rows hard.
- [ ] **Step 3: Run the build**

Run: `python -m cad.build`
Expected: exit 0, with every goal row PASS:
- twist ≥ 3.00 ×;
- every hip, pad and floor ratio ≤ 1.00;
- structure ≤ 346.5 g.

- **If a hip, pad or floor row fails:** stiffen that spot as the spec says. Add short walls at the hip (spec §2,
  clear of the loop, the plug windows and the leads, `SERVO_CLEAR` off the servo, bolted like the others), or grow
  `BODY_HIP_COLLAR_R`, or take back windows near it. Never put the lobe back. Then rerun.
- **If twist and mass can't both pass:** stop. Report to the user, from `window_search` and the lattice tries:
  - the best mass with twist ≥ 3 ×;
  - the best twist with mass ≤ 346.5 g;
  - the grams per N·m/deg between them.
  Don't loosen a goal.
- [ ] **Step 4: Run every test**

Run: `python -m pytest -q`
Expected: all pass. The sim reads the regenerated `cad/out/mass_properties.json`.
- [ ] **Step 5: Commit**, as `feat(body): the closed box's goals are hard checks`. Then use
  superpowers:finishing-a-development-branch.
