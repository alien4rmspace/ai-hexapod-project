# Leg Redesign Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Rebuild the femur, tibia and coxa bracket so each leg carries the stall and bumpy-ground loads with the
spec's margins, moves ≤ 2 mm sideways at the foot, weighs about 50 g less, and looks finished: truss windows, a
bowed two-piece tibia with a lattice shank, rounded edges, and crush-rib servo grips (R48).

**Architecture:**
- **Analysis first (Tasks 1–3).** Three load cases (`cad/loads.py`) and a Prandtl torsion solver
  (`cad/torsion.py`) extend `cad/stiffness.py`. It then works out the foot's deflection in all three directions and
  the direction-aware stress per section. It runs on today's leg before any part changes, so every later task is
  measured by the same check.
- **Then the parts, one at a time, each behind its own tests:**
  - the femur's truss web (Task 4);
  - a new lattice shank (Task 5), then the yoke that joins it (Task 6);
  - knee-servo crush ribs (Task 7);
  - the coxa bracket (Task 8) and the body cradle (Task 9);
  - the belly plate, behind a decision gate (Task 10).
- **Last, Task 11:** the docs, the BOM, the mass file and the full build.

**Tech Stack:** Python 3.13, build123d 0.13.0 (OCCT), numpy, scipy (sparse solve; already installed with build123d),
pytest, MuJoCo (the sim reads the mass file).

**Spec:** `docs/superpowers/specs/2026-12-02-leg-redesign-design.md` (approved by the user 2026-12-02). Read it with
this plan: section numbers below (§) are the spec's.

## Where this plan refines the spec

Mapping the code turned up five things the spec leaves open or gets wrong. The user approves these with the plan.

1. **The yoke–shank joint becomes a butt joint with two bolts along the axis (Task 6).** The spec's tongue and socket,
   with bolts across y, can't print without supports on either piece:
   - above s 85 the yoke's front view sweeps out (±13 → ±30), so a tongue rising from the shank sits inside the
     yoke's swept walls, and its print-bed face (the horn side) would be thinner than `MIN_WALL` against them;
   - below s 85 the shank's side view curves back in (0.9 mm off the yoke's straight lean by s 95), so a yoke socket or
     tongue reaching past s 85 would overhang the yoke's print bed or show a step.

   The seam stays at s 85, flush on all four faces. Instead:
   - the shank's top block (s 85–95) and the yoke's end block (s 77–85) meet on the seam plane;
   - a short key locates them;
   - two M3 bolts along the axis, on a diagonal of the section, clamp them;
   - the heads, each on an M3 washer, sit in the yoke's end block. They face up into the yoke's channel, which is
     open at the back, so an L hex key's long arm lies along the bolt and its short arm sticks out the back. The
     shank's lattice core is closed at the foot, so no key could reach heads there.
   - the nuts sit in side-loaded slots in the shank's top block, open to its back;
   - every bolt bears along the layers in both print poses.

   The joint check (a hard row) replaces the spec's tongue-bearing figure: at LC3 about 430 N per bolt (taken
   conservatively as if the two bolts made the couple), about 15 MPa under the washers and 22 MPa under the nuts,
   against 31 MPa along the layers. The washers are new to the BOM: 2 per leg.
2. **How the belly plate is held is a decision gate (Task 10).** The spec's four M3 screws "into the walls' lower
   edges" don't fit. Measured on today's femur, below the servo housing (z −13 to −15.3):
   - **The knee plate wall:** 4 mm thick everywhere.
   - **The arm, at x 85–90:** 12.5 mm thick, but the far-end case-screw counterbores sit there at z −12.5 to −8.
   - **The arm elsewhere:** 7 mm thick.
   - **x 101.5–110.5:** the arm stops (the plug window).
   - **x ≥ 107.5:** the plate wall stops (the hub slot).
   - **The axle nut channel:** fills the arm at x 117–123.

   A z-axis M3 nut needs 9.8 mm of wall, and no room exists round the walls:
   - **outside them:** the folded tibia's side walls sweep 1.15 mm off the femur's faces;
   - **below them:** the tibia's flank keep-out (|z| ≤ `FEMUR_HALF_H`) leaves 1.5 mm.

   Task 10 starts by putting the options to the user with Task 7's numbers.
3. **The spigot loses today's front flat.** It existed only for the old tibia's front-face print pose. The spigot now
   prints with the shank, on its horn side, where the spec's 45° hull does that job. The cap's socket follows, as the
   spec says.
4. **The parts' names:**
   - the yoke keeps the part name `tibia` (its module, `tibia_x6.step`, the sim-cad-looks mesh name);
   - the shank is a new part, `tibia_shank`;
   - the belly plate is `belly_plate`;
   - the tibia link carries three solids (yoke, shank, cap); the femur link carries the femur, the knee STS3215 and
     the plate.
5. **The stress rows are judged without the knee servo's housing in torsion.** The housing's grip depends on how
   the crush ribs print (spec §13). So the hard strength rows use the conservative tables. The sideways-deflection row
   reports both numbers, as §8 does.

## Global Constraints

- **Material:** PETG.
  - `PETG_E` 1800 MPa; G = E / (2 × 1.35) ≈ 667 MPa.
  - Strength along the layers 47 MPa; across them `PETG_STRENGTH_MPA` 14 MPa.
  - Fatigue allowable (LC2) = strength ÷ 3: 15.7 / 4.7 MPa.
  - Ultimate allowable (LC3) = strength ÷ 1.5: 31 / 9.3 MPa.
  - Lattice buckling at LC3 × 1.5 (Euler, pinned ends).
- **Only the skin counts:** 5 walls × `PRINT_LINE_W` 0.42 = 2.1 mm; infill ignored.
- **Loads:**
  - LC1: 43.7 N vertical (`stiffness.governing_force`). Foot deflection ≤ 1 mm is the hard limit
    (`DEFLECTION_MAX`); the target is ≤ 0.5 mm.
  - LC2: LC1 plus 2 × 8.13 = 16.3 N sideways. Target ≤ 2 mm sideways at the foot.
  - LC3: the hip STS3250 at 4.90 N·m and the knee STS3215 at 2.94 N·m, at stall, all four sign pairs. Plus the coxa
    side-load cap, 2.94 N·m ÷ the foot's radius from the coxa axis: 17.8 N walk, 16.3 N low.
  - Stances: walk (29.4°, 53.9°) and low (45.3°, 50.0°), from `cad.stances`.
  - σ_eq = √((σ_in + σ_lat)² + 3τ²).
- **Printing:**
  - no supports;
  - overhangs ≤ 45° from vertical (`PRINT_OVERHANG_DEG`);
  - teardrop roofs on horizontal holes from 6 mm (`PRINT_TEARDROP_MIN_D`);
  - flat bridges ≤ 17 mm (the femur's precedent, new `PRINT_BRIDGE_MAX`).
- **Geometry kept:**
  - every joint axis and link length (`FEMUR_LEN` 120, `TIBIA_LEN` 180);
  - the pitch-stack datums;
  - the tibia's cheek planes and fold keep-out (`_femur_keepout`, `TIBIA_FOLD_DEG` 30);
  - the femur's flat top at z = +17 (print bed and cable face);
  - the cable route (R28);
  - the toe angle: the spigot stays on the knee–foot chord.
- **Every new dimension** is a named constant in `cad/params.py`, with its reason in a comment.
- **STS3250 dimensions are UNVERIFIED placeholders.** The hip box's and the bracket's new windows and ribs are drawn
  from them, and their comments say so.
- **Crush ribs** use the arm-grip G1 form and constants:
  - `FIT_CRUSH` = 0.2 per side;
  - `CRUSH_RIB_W` 1.0, `CRUSH_RIB_H` = `SERVO_CLEAR` + `FIT_CRUSH`, `CRUSH_RIB_LEAD` 2.0;
  - the module `cad/parts/crush_rib.py`.

  If `arm-grip-sts3250` has landed on main, reuse its module and constants. Otherwise create them exactly as Task 7
  says.
- **Every existing check still passes:**
  - print, `MIN_WALL` (crush ribs are a named exception);
  - fits, fold and the R26 knee range;
  - the adjacent-leg sweep, the lidar plane and the cable route;
  - the mass file's freshness (R45).
- **Repo rules:**
  - Work only in the worktree `.superpowers/worktrees/leg-redesign` on branch `leg-redesign`. Never commit in the
    main checkout.
  - Never commit `reminder notes.txt`.
  - Download no vendor file without the user's yes.
  - Merge, push and PR wait for the user.
  - Commit messages end with `Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>`.
- **Run tests with** `python -m pytest <path> -q`. The full build is `python -m cad.build` (about 5 min; run it in the
  background).

## Review Focus

1. **The belly plate's fixings (and the joint bolts) must be reachable with the tibia on.** The assembly order is
   servo, plug, tibia, then the plate. A straight driver path from below each fixing must clear the tibia at some
   knee angle in `KNEE_RANGE_DEG`. The joint bolts need an L key's path inside the yoke. Tests: Task 6,
   `test_joint_bolts_reachable`; Task 10, `test_plate_fixings_reachable_with_the_tibia_on`.
2. **Loose crush ribs.** With the housing not counted, the hard strength rows must still pass, and LC2 must stay
   below today's ~6 mm once the belly plate closes the box. Tests: Task 3,
   `test_strength_rows_use_the_conservative_tables`; Task 7, `test_lc2_with_the_housing_beats_today`; Task 10,
   `test_lc2_without_the_housing_beats_today`.
3. **The new pieces must ride in every sweep.** The belly plate goes with the femur, and the shank with the tibia, in
   the fold sweep, the R26 knee range, the adjacent-leg sweep and the URDF. They come from `leg.link_solids`, not
   from `femur.build()` or `tibia.build()` alone. Tests: Task 6, `test_shank_rides_in_every_sweep`; Task 10,
   `test_plate_rides_with_the_femur`.
4. **The bow is the knob when the adjacent-leg check is tight** (spec §13). Changing `TIBIA_LEAN` or `TIBIA_BOW_END`
   must keep the axis C1 and tangent at the shoulder, or fail loudly. Test: Task 5, `test_bow_stays_c1_or_refuses`.
5. **Windows can land exactly on a station.** A section that cuts no material, or only slivers, must raise, not
   return J = 0 (an infinite twist) or a NaN. Test: Task 2, `test_empty_sections_are_errors`; Task 3,
   `test_every_station_has_finite_stiffness`.

---

## File structure

| File | Responsibility | Task |
|---|---|---|
| `cad/loads.py` (new) | LC1–LC3: leg-plane geometry per stance, stall forces, side cap, allowables | 1 |
| `cad/torsion.py` (new) | section raster, skin mask, Prandtl J and shear, plate-couple and Bredt J, lattice face thickness | 2 |
| `cad/stiffness.py` | per-link section tables (both bending axes, J, GA, layer direction), curved axis, unit-load per case, strength | 3, 6, 7 |
| `cad/checks.py` | the new stiffness and strength rows, rib-crush rows, the plate's row | 3, 6–10 |
| `cad/parts/femur.py` | truss web, ring ribs and frames, side windows, edges, torsion couples, knee ribs | 4, 7, 10 |
| `cad/parts/tibia.py` | the yoke; the bow (`bow`, `axis_point`, `axis_tangent`) | 5, 6 |
| `cad/parts/tibia_shank.py` (new) | lattice shank, top block, foot block, spigot with its hull, lattice statics | 5, 6 |
| `cad/parts/foot_cap.py` | socket from the shank's spigot | 6 |
| `cad/parts/crush_rib.py` (new unless on main) | G1 ribs: `Rib`, `solid`, `designed_crush`, `crush_problems` | 7 |
| `cad/parts/coxa_bracket.py` | windows, outline, STS3250 ribs | 8 |
| `cad/parts/body_top.py` | the coxa STS3215 cradle (R48) | 9 |
| `cad/parts/belly_plate.py` (new) | the knee box's floor | 10 |
| `cad/parts/__init__.py`, `cad/leg.py`, `cad/mass_report.py`, `cad/part.py` | registry, link solids, `part_mass_g`, `overhangs(bridge=…)` | 4–6, 10 |
| `cad/params.py`, `requirements-cad.txt` | constants; `scipy` | 1–10 |
| `cad/README.md`, decisions doc, `cad/out/mass_properties.json` | assembly, BOM, strength, R43/R48 | 11 |

---

### Task 1: Workspace, load cases and allowables

**Files:**
- Create: `cad/loads.py`, `tests/cad/test_loads.py`
- Modify: `cad/params.py` (analysis constants), `requirements-cad.txt`
- Copy in: the spec and this plan into `docs/superpowers/specs/` and `docs/superpowers/plans/`

**Interfaces:**
- Produces in `cad/params.py`:

  | Constant | Value | Comment / reason |
  |---|---|---|
  | `PETG_G` | `PETG_E / (2 * 1.35)` | ν 0.35 |
  | `PETG_STRENGTH_ALONG_MPA` | 47.0 | spec §4.3 |
  | `FATIGUE_FACTOR` | 3.0 | |
  | `ULTIMATE_FACTOR` | 1.5 | |
  | `BUCKLING_FACTOR` | 1.5 | |
  | `FOOT_LATERAL_SIM_N` | 8.13 | the sim survey's peak |
  | `LATERAL_FACTOR` | 2.0 | bumpy ground, spec §4.1 |
  | `LATERAL_DEFLECTION_TARGET` | 2.0 | reported |
  | `DEFLECTION_TARGET` | 0.5 | reported |
- Produces in `cad/loads.py`:
  - **`class LegPlane(NamedTuple)`:** fields `hip`, `knee`, `contact`, each an `np.ndarray` of shape (2,), in leg-plane
    (u, w) mm.
    - `hip` is the femur axis (0, 0).
    - u is the horizontal distance toward the foot, as `stiffness.lever` measures it; w is up.
    - `contact` is the foot centre less `FOOT_R` in w.
  - **`leg_plane(stance: str) -> LegPlane`:** from `cad.leg.link_locations` and `leg.foot_centre` at
    `STANCES[stance].sim_angles_deg()`, coxa 0.
  - **`stall_forces(stance: str) -> list[np.ndarray]`:** the 4 in-plane foot forces (u, w), in N, that bring the
    hip to ± `STS3250.stall_torque` and the knee to ± `STS3215.stall_torque` together (`hexapod.config`). Order: sign
    pairs (+, +), (+, −), (−, +), (−, −).
  - **`lateral_cap(stance: str) -> float`:** in N, `STS3215.stall_torque` × 1000 / (`COXA_LEN` + contact u).
  - **`class LoadCase(NamedTuple)`:** fields `name: str`, `stance: str`, `force: tuple[float, float]` (u, w in N),
    `lateral: float` (N), `kind: str` ("LC1" | "LC2" | "LC3").
  - **`load_cases(vertical: float) -> list[LoadCase]`:**
    - order: LC1 walk, LC1 low, LC2 walk, LC2 low, then LC3 walk 0–3 and LC3 low 0–3;
    - LC2's lateral is `LATERAL_FACTOR` × `FOOT_LATERAL_SIM_N`;
    - LC3's force is `stall_forces`, its lateral `lateral_cap`.
  - **`allowable_mpa(kind: str, along: bool) -> float`:**
    - LC2: strength ÷ `FATIGUE_FACTOR`;
    - LC3: strength ÷ `ULTIMATE_FACTOR`;
    - any other kind raises `ValueError`.

- [ ] **Step 1: Create the worktree and bring the docs in**

  ```bash
  cd /c/Users/CIA/Documents/ai-hexapod-project
  git worktree add .superpowers/worktrees/leg-redesign -b leg-redesign main
  cp docs/superpowers/specs/2026-12-02-leg-redesign-design.md .superpowers/worktrees/leg-redesign/docs/superpowers/specs/
  cp docs/superpowers/plans/2026-12-02-leg-redesign.md .superpowers/worktrees/leg-redesign/docs/superpowers/plans/
  cd .superpowers/worktrees/leg-redesign && git add docs/superpowers && git commit -m "docs: leg redesign spec and plan"
  ```
  Copy `cad/vendor/STS3215_03a.step` into the worktree's `cad/vendor/` (git doesn't carry it; without it three
  print STEPs change, cad/README.md "Build"). Expected: `git log -1` shows the docs commit; `git status` is clean.

- [ ] **Step 2: Write the failing tests** in `tests/cad/test_loads.py`

  ```python
  import numpy as np
  import pytest

  from cad import loads, stiffness
  from cad import params as P
  from hexapod.config import STS3215, STS3250


  def _same_set(found, expected, tol=0.15):
      return len(found) == len(expected) and all(any(np.allclose(f, e, atol=tol) for f in found) for e in expected)


  def _cross2(a, b):                                  # numpy 2 deprecates np.cross on 2-vectors
      return a[0] * b[1] - a[1] * b[0]


  @pytest.mark.parametrize("stance, pair", [("walk", [(19.7, 29.9), (-8.8, 70.1)]),
                                            ("low", [(13.2, 36.6), (-22.5, 70.2)])])
  def test_stall_forces_match_the_spec(stance, pair):
      assert _same_set(loads.stall_forces(stance), pair + [(-u, -w) for u, w in pair])


  @pytest.mark.parametrize("stance", ["walk", "low"])
  def test_stall_forces_stall_both_joints(stance):
      lp = loads.leg_plane(stance)
      for f in loads.stall_forces(stance):
          assert abs(_cross2(lp.contact - lp.hip, f)) == pytest.approx(STS3250.stall_torque * 1000)
          assert abs(_cross2(lp.contact - lp.knee, f)) == pytest.approx(STS3215.stall_torque * 1000)


  @pytest.mark.parametrize("stance", ["walk", "low"])
  def test_leg_plane_matches_the_cad_leg(stance):
      lp = loads.leg_plane(stance)
      assert np.linalg.norm(lp.knee - lp.hip) == pytest.approx(P.FEMUR_LEN)
      assert lp.contact[0] == pytest.approx(stiffness.lever(stance, "femur", 0.0))


  @pytest.mark.parametrize("stance, cap", [("walk", 17.8), ("low", 16.3)])
  def test_lateral_cap(stance, cap):
      assert loads.lateral_cap(stance) == pytest.approx(cap, abs=0.05)


  def test_allowables():
      assert loads.allowable_mpa("LC2", along=True) == pytest.approx(47.0 / 3)
      assert loads.allowable_mpa("LC2", along=False) == pytest.approx(14.0 / 3)
      assert loads.allowable_mpa("LC3", along=True) == pytest.approx(47.0 / 1.5)
      assert loads.allowable_mpa("LC3", along=False) == pytest.approx(14.0 / 1.5)
      with pytest.raises(ValueError):
          loads.allowable_mpa("LC1", along=True)


  def test_load_cases():
      cases = loads.load_cases(43.7)
      assert [c.name for c in cases] == (["LC1 walk", "LC1 low", "LC2 walk", "LC2 low"]
                                         + [f"LC3 {s} {k}" for s in ("walk", "low") for k in range(4)])
      by = {c.name: c for c in cases}
      assert by["LC1 walk"].force == (0.0, 43.7) and by["LC1 walk"].lateral == 0.0
      assert by["LC2 low"].force == (0.0, 43.7) and by["LC2 low"].lateral == pytest.approx(16.26)
      assert by["LC3 walk 2"].lateral == pytest.approx(loads.lateral_cap("walk"))
      assert {c.kind for c in cases} == {"LC1", "LC2", "LC3"}
  ```

- [ ] **Step 3: Run them to see them fail**

  Run: `python -m pytest tests/cad/test_loads.py -q`. Expected: FAIL, `ModuleNotFoundError: cad.loads`.

- [ ] **Step 4: Implement `cad/loads.py` and the params constants.** Also add `scipy` to `requirements-cad.txt` (Task
  2 imports it).

  `stall_forces` solves the 2 × 2 system: the hip moment of f about `hip` and the knee moment about `knee`, each
  set to its signed stall torque. Moments are `cross(contact − joint, f)` with u, w as x, y. Write the 2-D cross
  out (numpy 2.4 is installed and deprecates `np.cross` on 2-vectors).

- [ ] **Step 5: Run them to see them pass**

  Run: `python -m pytest tests/cad/test_loads.py -q`. Expected: 10 passed.

- [ ] **Step 6: Commit**

  ```bash
  git add cad/loads.py cad/params.py requirements-cad.txt tests/cad/test_loads.py
  git commit -m "feat(stiffness): load cases LC1-LC3 and direction-aware allowables"
  ```

### Task 2: Section torsion

**Files:**
- Create: `cad/torsion.py`, `tests/cad/test_torsion.py`

**Interfaces:**
- Consumes: `cad.stiffness._section_faces(solid, plane)`, `P.PETG_E`, `P.PETG_G`.
- Produces in `cad/torsion.py`:
  - **Constants:** `RES = 0.2` (mm, raster cell; not a part dimension); `G_VOID = 1e-4` (the near-void material's
    shear modulus, a fraction of the skin's).
  - **`class Raster(NamedTuple)`:** fields `mask: np.ndarray` (bool, u by v), `u: np.ndarray`, `v: np.ndarray`
    (cell centres along `plane.x_dir` and `plane.y_dir`), `res: float`.
  - **`raster(solid: Shape, plane: Plane, res: float = RES) -> Raster`:**
    - tessellate the section faces, mark the cells whose centres fall in a triangle, pad one cell all round;
    - raises `ValueError` when the plane cuts no material.
  - **`skin(r: Raster, t: float) -> np.ndarray`:** the material cells within t + res/2 of the outline
    (`scipy.ndimage.distance_transform_edt`).
  - **`prandtl(skin_mask: np.ndarray, res: float) -> tuple[float, float]`:** returns (J in mm⁴, peak shear stress per
    N·mm of torque in 1/mm³). Raises `ValueError` for a mask with no skin cell.
  - **`couple_j(span: float, h: float, i1: float, i2: float, cantilever: bool = False) -> float`:**
    12 E h² / (G span² (1/i1 + 1/i2)), ÷ 4 when `cantilever` (spec §9).
  - **`bredt_j(enclosed_area: float, ds_over_t: float) -> float`:** 4 A² / ∮ds/t.
  - **`lattice_face_t(diag_area: float, angle_deg: float, h: float) -> float`:** E · A_d · sin²θ · cosθ / (G · h).
  - **`class Couple(NamedTuple)`:** fields `s0: float`, `s1: float`, `j: float`, the plate-couple J that replaces a
    link's cut J between s0 and s1. Task 3's femur declares them.

- [ ] **Step 1: Write the failing tests** in `tests/cad/test_torsion.py`

  ```python
  import math

  import numpy as np
  import pytest
  from build123d import Box, Location, Part, Plane

  from cad import torsion
  from cad import params as P

  PLANE = Plane(origin=(0, 0, 0), x_dir=(0, 1, 0), z_dir=(1, 0, 0))     # square to x through the bar's middle


  def _bar(*cuts):
      body = Part(Box(10, 40, 30).wrapped)
      for c in cuts:
          body -= c
      return body


  def _j(solid, t=None):
      r = torsion.raster(solid, PLANE, res=0.25)
      return torsion.prandtl(r.mask if t is None else torsion.skin(r, t), r.res)


  def test_solid_rectangle_matches_roark():
      a, b = 20.0, 15.0
      k = a * b**3 * (16 / 3 - 3.36 * b / a * (1 - b**4 / (12 * a**4)))
      assert _j(_bar())[0] == pytest.approx(k, rel=0.03)


  def test_closed_tube_matches_bredt():
      j, tau = _j(_bar(Box(12, 34, 24)))
      am = 37 * 27
      assert j == pytest.approx(torsion.bredt_j(am, 2 * (37 + 27) / 3.0), rel=0.05)
      assert tau == pytest.approx(1 / (2 * am * 3.0), rel=0.10)


  def test_open_channel_is_soft():
      j, _ = _j(_bar(Box(12, 38, 24).moved(Location((0, 2, 0)))))       # web 3 at -y, flanges 3, open at +y
      assert j == pytest.approx((2 * 40 + 24) * 3**3 / 3, rel=0.25)
      assert j < 0.02 * _j(_bar(Box(12, 34, 24)))[0]


  def test_skin_of_a_solid_square_is_a_tube():
      bar = Part(Box(10, 20, 20).wrapped)
      j, _ = _j(bar, t=2.1)
      am = (20 - 2.1) ** 2
      assert j == pytest.approx(torsion.bredt_j(am, 4 * (20 - 2.1) / 2.1), rel=0.08)


  def test_couple_j():
      i = 6 * 34**3 / 12
      full = 12 * P.PETG_E * 57**2 / (P.PETG_G * 20**2 * (2 / i))
      assert torsion.couple_j(20, 57, i, i) == pytest.approx(full)
      assert torsion.couple_j(20, 57, i, i, cantilever=True) == pytest.approx(full / 4)


  def test_lattice_face_t():
      k = math.sin(math.radians(60)) ** 2 * math.cos(math.radians(60))
      assert torsion.lattice_face_t(15.0, 60.0, 19.0) == pytest.approx(P.PETG_E * 15 * k / (P.PETG_G * 19))


  def test_empty_sections_are_errors():                                   # Review Focus 5
      with pytest.raises(ValueError):
          torsion.raster(_bar(), PLANE.offset(50))
      with pytest.raises(ValueError):
          torsion.prandtl(np.zeros((10, 10), bool), 0.2)
  ```

- [ ] **Step 2: Run them to see them fail**

  Run: `python -m pytest tests/cad/test_torsion.py -q`. Expected: FAIL, `ModuleNotFoundError: cad.torsion`.

- [ ] **Step 3: Implement `cad/torsion.py`**

  The Prandtl solve is the one algorithm here the signatures don't settle:
  - **The equation:** −∇·(β ∇ψ) = 2 on every raster cell, with β = 1 in the skin and 1 / `G_VOID` elsewhere.
    Infill and holes are near-void, so closed cells act as closed.
  - **The boundary:** ψ = 0 on a ghost border one cell out.
  - **The discretisation:** a 5-point stencil, the harmonic mean of β on each face, solved with
    `scipy.sparse.linalg.spsolve`.
  - **J** = 2 Σψ · res².
  - **Peak shear:** the 99th percentile of |∇ψ| over the faces touching skin, divided by J. The 99th percentile
    leaves out re-entrant corners.

- [ ] **Step 4: Run them to see them pass**

  Run: `python -m pytest tests/cad/test_torsion.py -q`. Expected: 7 passed.

- [ ] **Step 5: Commit**

  ```bash
  git add cad/torsion.py tests/cad/test_torsion.py
  git commit -m "feat(stiffness): Prandtl torsion on the skin raster, plate-couple and Bredt helpers"
  ```

### Task 3: Today's leg under LC1–LC3

**Files:**
- Modify: `cad/stiffness.py`, `cad/checks.py` (`stiffness_checks`), `cad/parts/femur.py` (`torsion_couples`)
- Test: `tests/cad/test_stiffness.py`

**Interfaces:**
- Consumes: `cad.loads` (Task 1), `cad.torsion` (Task 2).
- Produces in `cad/parts/femur.py`:
  - **`torsion_couples() -> list[torsion.Couple]`:** today's two plate couples (spec §5), from the femur's own
    layout values:
    - the hip clevis, s 0 to `PITCH_CLEVIS_R`: the two cheeks, h = their centres apart, each `PITCH_CHEEK_T` /
      `PITCH_IDLER_CHEEK_T` by 2 × `FEMUR_HALF_H`, span `PITCH_CLEVIS_R`, cantilever;
    - the beam, `FEMUR_HIP_BOX_END` to the knee box's far-end wall: the two flanges, each `MIN_WALL` by the beam's
      width, h = flange centre to centre at mid-span.
- Produces in `cad/stiffness.py`. Existing names keep their signatures:
  - **`class Row(NamedTuple)`:**

    | Field | Type | Meaning |
    |---|---|---|
    | `s`, `ds` | float | |
    | `i_in`, `i_lat` | float | mm⁴ |
    | `c_in`, `c_lat` | float | mm |
    | `j` | float | mm⁴ |
    | `tau` | float | MPa per N·mm |
    | `ga` | float \| None = None | N; the shank's lattice rows (Task 6) and the femur's truss web (Task 4) |
    | `along` | bool = True | |
    | `source` | str = "cut" | "cut" \| "couple" \| "lattice" |
    | `z_in`, `z_lat` | float \| None = None | mm³: the section moduli for stress; None means i / c |
    | `s_stress` | float \| None = None | mm: s of the sample the stress fields come from; None means `s` |

    A row's `i_in`, `i_lat` and `j` are stiffnesses, for deflection. Its `z_in`, `z_lat` (or i / c) and `tau` are for
    stress. On a cut row they differ: the first are the station's series mean and the second its weakest sample
    (Task 3's ruling, below).
  - **`beam_stations(...)`** gains `plane_at: Callable[[float], Plane] | None = None`. When it is given, sample s is
    cut by `plane_at(s)` instead of `plane.offset(s)` (for the curved tibia, Task 6). `Sample` gains `i_lat`, `c_lat`
    (defaults 0.0), from `section_properties` about the in-plane axis square to the joint axis.
  - **`link_tables(housing: bool = False) -> dict[str, tuple[Row, ...]]`** (cached):
    - one Row per station;
    - **for deflection** (ruling in Task 3), `i_in`, `i_lat` and `j` are the station's series means, springs in
      series: 1/i = Σ (ds_k / i_k) / ds over the station's samples. `j` is solved with
      `torsion.prandtl(torsion.skin(...))` at samples no more than `TORSION_STEP` (2.0 mm, a numerical setting in
      stiffness.py) apart; every sample would cost about a minute. The spec's §5 figures come from this per-sample
      model. Taking the weakest sample's J over a whole 5 mm station put today's knee box at 0.51 mm/N against the
      spec's 0.36;
    - **for stress**, `c_in`, `c_lat`, `z_in` (= its i / c), `z_lat` and `tau` come from the station's weakest
      sample (the smallest in-plane I), `tau` from a Prandtl solve on that sample's own plane;
    - then `femur.torsion_couples()` override `j` (with `tau` 0) inside their spans;
    - `s_stress` is that weakest sample's s;
    - `along` is False for the tibia rows whose stress sample sits at s < `TIBIA_KNEE_R` (the cheeks, spec §9), True
      elsewhere;
    - `housing` is a no-op until Task 7.
  - **`section_loads(p, e, contact, force, lateral) -> tuple[float, float, float]`:** (m_in, m_lat, torque) in N·mm
    at a section at point p with unit axis e (leg-plane 2-vectors), as the spec's working model. With u, w as x, y:
    - m_in = cross(contact − p, force);
    - MX = −dw · lateral, MZ = du · lateral;
    - torque = MX · e_u + MZ · e_w;
    - m_lat = −MX · e_w + MZ · e_u.
  - **`link_deflection(rows, points, contact, force, lateral) -> tuple[float, float]`:** the unit-load method over
    one link:
    - **along the in-plane force:** Σ m_in · m̄_in / (E i_in) ds, plus Σ V V̄ / ga ds where ga is set;
    - **sideways:** Σ (m_lat m̄_lat / (E i_lat) + T T̄ / (G j)) ds.
  - **`link_point(stance: str, link: str, s: float) -> tuple[np.ndarray, np.ndarray]`:** (point, unit tangent) in
    the leg plane, from `link_locations` and the link's section plane at s.
  - **`cases() -> list[loads.LoadCase]`:** `loads.load_cases(governing_force().newtons)`.
  - **`class Peak(NamedTuple)`:** fields `mpa`, `allowable`, `link`, `s`, `case`.
  - **`class CaseResult(NamedTuple)`:** fields `case`, `along_mm`, `lateral_mm`, `peaks: dict[str, Peak]`. A link's
    peak is the row with the largest σ_eq / allowable; LC1 is judged against the LC2 allowable for reporting only.
  - **`evaluate(case: loads.LoadCase, housing: bool = False) -> CaseResult`** and
    **`case_results(housing: bool = False) -> tuple[CaseResult, ...]`** (cached).
  - **`compliance(stance)`** now reads `link_tables()`. Under the series-mean ruling its numbers move: today's hard LC1
    row goes from 0.19 / 0.38 mm to 0.16 / 0.27 mm. **`stresses()`** keeps reading `link_beams()`'s samples (ruling:
    `test_bending_stress` needs them).
- Produces in `cad/checks.py`: row-name constants. Each value text gives both stances and, per link, its peak MPa, s
  and allowable.

  | Constant | Row name | Kind | OK when |
  |---|---|---|---|
  | `LC2_SIDEWAYS_ROW` | "stiffness: LC2 sideways foot deflection" | reported | ≤ `LATERAL_DEFLECTION_TARGET` |
  | `LC2_STRENGTH_ROW` | "strength: LC2 fatigue" | hard | every peak ≤ its allowable, `housing=False` |
  | `LC3_STRENGTH_ROW` | "strength: LC3 stall envelope" | hard | every peak ≤ its allowable, `housing=False` |

  The LC2 sideways row reports with and without the housing.

- [ ] **Step 1: Record today's numbers** (for the commit message and Task 11's decisions entry)

  Run:

  ```bash
  python -c "from cad import stiffness as s; print({st: round(s.foot_deflection_mm(st), 4) for st in s.STANCES_CHECKED})"
  ```

  Expected: a dict near {'walk': 0.17, 'low': 0.27}. Write it down.

- [ ] **Step 2: Write the failing tests** (append to `tests/cad/test_stiffness.py`)

  ```python
  import numpy as np
  from cad import loads, torsion
  from cad.parts import femur as femur_mod


  def test_unit_load_on_a_cantilever():
      """One straight link along u, the contact h below its tip: bending both ways and torsion against closed forms."""
      L, F, h = 100.0, 10.0, 50.0
      st = stiffness.stations(L, 1.0)
      rows = [stiffness.Row(s, ds, 1e4, 2e3, 5.0, 5.0, 3e3, 0.0) for s, ds in st]
      pts = [(np.array([s, 0.0]), np.array([1.0, 0.0])) for s, _ in st]
      contact = np.array([L, -h])
      along, _ = stiffness.link_deflection(rows, pts, contact, np.array([0.0, F]), 0.0)
      assert along == pytest.approx(F * L**3 / (3 * P.PETG_E * 1e4), rel=1e-3)
      _, lat = stiffness.link_deflection(rows, pts, contact, np.zeros(2), F)
      assert lat == pytest.approx(F * L**3 / (3 * P.PETG_E * 2e3) + F * h * h * L / (P.PETG_G * 3e3), rel=1e-3)


  @pytest.mark.parametrize("stance", ["walk", "low"])
  def test_lc1_equals_the_vertical_integration(stance):
      """The 3-D method under a vertical force is today's F d^2 / (E I) sum, link by link (cut rows)."""
      case = next(c for c in stiffness.cases() if c.name == f"LC1 {stance}")
      assert stiffness.evaluate(case).along_mm == pytest.approx(
          stiffness.deflection_mm(stance, case.force[1]), rel=1e-6)


  def test_femur_couples_override_their_spans():
      rows = stiffness.link_tables()["femur"]
      for c in femur_mod.torsion_couples():
          inside = [r for r in rows if c.s0 <= r.s < c.s1]
          assert inside and all(r.j == pytest.approx(c.j) and r.source == "couple" for r in inside)


  def test_rows_carry_the_layer_direction():
      t = stiffness.link_tables()
      assert all(r.along for r in t["femur"])
      assert all(r.along == (r.s >= P.TIBIA_KNEE_R) for r in t["tibia"])


  def test_every_station_has_finite_stiffness():                          # Review Focus 5
      for link, rows in stiffness.link_tables().items():
          for r in rows:
              assert all(math.isfinite(v) and v > 0 for v in (r.i_in, r.i_lat, r.j)), (link, r.s)


  def test_strength_rows_use_the_conservative_tables(monkeypatch):        # Review Focus 2
      seen = []
      real = stiffness.case_results
      monkeypatch.setattr(stiffness, "case_results", lambda housing=False: seen.append(housing) or real(housing))
      rows = {r.name: r for r in checks.stiffness_checks()}
      assert rows[checks.LC2_STRENGTH_ROW].hard and rows[checks.LC3_STRENGTH_ROW].hard
      assert not rows[checks.LC2_SIDEWAYS_ROW].hard
      assert False in seen and seen.count(True) <= 1                    # the sideways row may also ask with it


  def test_todays_leg_passes_the_strength_rows():
      rows = {r.name: r for r in checks.stiffness_checks()}
      assert rows[checks.LC2_STRENGTH_ROW].ok and rows[checks.LC3_STRENGTH_ROW].ok
  ```
  Also extend the existing `test_stiffness_rows_in_run_all`: the row-name list gains the three new names.

- [ ] **Step 3: Run them to see them fail**

  Run: `python -m pytest tests/cad/test_stiffness.py -q`. Expected: the new tests FAIL (`AttributeError: Row`,
  `link_deflection`, `torsion_couples`, …); the old ones pass.

- [ ] **Step 4: Implement**, as the Interfaces block says.
  - `link_point` for the femur is `hip + s · e_femur`; for the tibia it is `knee + s · e_tibia` until Task 6 bows it.
  - Peak σ_eq per row, with `section_loads` taken at `link_point(stance, link, s_stress or s)`, the stress sample's own
    section (deflection keeps the row's centre s):
    - σ_in = |m_in| / z_in (i_in / c_in when `z_in` is None);
    - σ_lat = |m_lat| / z_lat (likewise);
    - τ = |T| · tau.

- [ ] **Step 5: Run them to see them pass, then check today's numbers against the spec's §5**

  Run: `python -m pytest tests/cad/test_stiffness.py -q`. Expected: all pass.

  Then run:

  ```bash
  python -c "from cad import stiffness as s; [print(r.case.name, round(r.along_mm,3), round(r.lateral_mm,2), {k: round(p.mpa,1) for k,p in r.peaks.items()}) for r in s.case_results()]"
  ```

  Expected, within ±15 % of the spec's §5:
  - LC2 lateral: 6.07 mm walk, 5.38 mm low;
  - LC2 femur peak: about 14–15 MPa, near x 107–111;
  - LC3 femur peak: about 27 MPa.

  If they are off by more, stop and report: the model differs from the spec's and the spec's figures are what the
  redesign is sized on. The same goes if today's neck fails the LC2 row. It passes with 4 % to spare (15.1 against
  15.7 MPa), so a small model difference can tip it. Report it; don't tune the model to pass.

- [ ] **Step 6: Commit** (paste Step 1's and Step 5's numbers into the body)

  ```bash
  git add cad/stiffness.py cad/checks.py cad/parts/femur.py tests/cad/test_stiffness.py
  git commit -m "feat(stiffness): LC1-LC3 on both bending axes and torsion, direction-aware strength rows"
  ```

### Task 4: Femur: truss web, ring ribs, hip-box frames, rounded edges

**Files:**
- Modify: `cad/parts/femur.py`, `cad/params.py`, `cad/part.py` (`overhangs` gains `bridge`), `cad/mass_report.py`
  (`part_mass_g`), `cad/stiffness.py` (the web's `ga`; LC1 through the unit-load method)
- Test: `tests/cad/test_femur.py`, `tests/cad/test_stiffness.py`

**LC1 from here on (pre-flight ruling).** The web's `ga` rows are the first rows with a shear term, so from this task
the bending-only sum no longer equals the foot's LC1 deflection:
- `stiffness.deflection_mm(stance, force)` and `compliance(stance)` route through `link_deflection` (a vertical force
  at the contact, along-the-force deflection per link), so the hard LC1 row includes shear now, and the bow and the
  lattice from Task 6.
- Replace Task 3's `test_lc1_equals_the_vertical_integration` with `test_lc1_shear_is_the_ga_rows`. For each stance,
  LC1's `along_mm` minus the same computed with every row's `ga` set to None (`r._replace(ga=None)`, through
  `link_deflection`) equals Σ F · (e × û)² / ga · ds over the rows that have `ga`. Here û is the force's unit vector
  and e the row's tangent from `link_point`, to 1e-6. The bending part's equality with today's integration was
  proven in Task 3 and stays in git history.

**Interfaces:**
- Consumes: Task 3's `torsion_couples`, `stiffness.case_results`.
- Produces in `cad/params.py`. Reasons are from spec §7.1:

  | Constant | Value | Meaning |
  |---|---|---|
  | `PRINT_BRIDGE_MAX` | 17.0 | the femur's rib-to-rib precedent |
  | `FEMUR_WEB_NODES_TOP` | (57.0,) | Warren node on the top flange, 7.5 mm or more from every `FEMUR_TIE_SLOTS` slot (spec: the slots stay, clear of the nodes) |
  | `FEMUR_WEB_NODES_BOTTOM` | (41.0, 73.0) | Warren nodes on the bottom flange, 16 mm either side: 60° across the flanges' inner faces |
  | `FEMUR_WEB_DIAG_W` | 6.0 | diagonal width in the web plane |
  | `FEMUR_WINDOW_FILLET` | 3.0 | |
  | `FEMUR_FRAME_W` | 3.0 | ring ribs' and hip-box frames' frame round their windows |
  | `FEMUR_EDGE_R` | 3.0 | bottom flange's long edges, print-top |
  | `FEMUR_BED_CHAMFER` | 1.0 | 45°, the flat top's edges |
  | `FEMUR_KNEE_CORNER_R` | builder's, ≥ 8.0 | the knee box's lower front corner, side view |
- Produces:
  - **`cad.part.overhangs(part, slack_deg=…, bridge: float = P.PRINT_TEARDROP_MIN_D)`:** flat downward faces whose
    smaller plan size is ≤ `bridge` + 0.01 (the bounding box's tolerance) are bridges, not overhangs. The default
    keeps today's behaviour. The smaller plan size is the span only for a face carried along its long edges, so each
    part's own tests pin its real spans (the femur's rib pitch here, the shank's diagonals in Task 5).
  - **`mass_report.part_mass_g(name: str) -> float`:** the part's printed grams (its solid at
    `_density(name)`).
  - **In `cad/parts/femur.py`:**
    - `web_diagonals() -> list[tuple[tuple[float, float], tuple[float, float]]]`: (x, z) end points of each
      diagonal's centreline, on the flanges' inner faces;
    - `window_points() -> dict[str, list[Vector]]`: a point inside each window, keyed "web", "ribs", "hip_walls"
      (the bridge wall and the hip box's end wall) and "hip_sides";
    - `underside_z(x: float) -> float`: the bottom flange's underside (today's `z_bot`, made public);
    - `web_ga() -> tuple[float, float, float]`: (x0, x1, GA): the truss web's span and its shear stiffness,
      `PETG_E` · `FEMUR_WEB_DIAG_W` · `MIN_WALL` · sin²60° · cos60° (one face, spec §9). `stiffness.link_tables` sets
      `ga` on the femur rows inside the span;
    - `torsion_couples()` updated for the windows. The hip cheeks lose their middle-third windows' area; the beam's
      flanges are unchanged.

- [ ] **Step 1: Write the failing tests** (append to `tests/cad/test_femur.py`)

  ```python
  from build123d import Vector
  from cad import checks, mass_report, stiffness
  from cad.part import overhangs
  from cad.parts.femur import _beam_faces

  WEB_Y = min(_beam_faces()) + P.MIN_WALL / 2               # the -y web's mid-plane


  def test_web_is_a_warren_truss(femur):
      for (x0, z0), (x1, z1) in femur_mod.web_diagonals():
          assert abs(math.degrees(math.atan2(abs(z1 - z0), abs(x1 - x0))) - 60.0) < 1.0
          for t in (0.25, 0.5, 0.75):
              assert femur.solid.is_inside(Vector(x0 + t * (x1 - x0), WEB_Y, z0 + t * (z1 - z0)))
      nodes = {round(x) for d in femur_mod.web_diagonals() for x, _ in d}
      assert {41, 57, 73} <= nodes


  def test_windows_are_open(femur):
      pts = femur_mod.window_points()
      assert len(pts["web"]) >= 3 and len(pts["ribs"]) == len(P.FEMUR_RIBS)
      assert len(pts["hip_walls"]) == 2 and len(pts["hip_sides"]) == 2
      assert not [p for group in pts.values() for p in group if femur.solid.is_inside(p)]
      assert all(abs(p.Y - WEB_Y) < P.MIN_WALL / 2 for p in pts["web"])


  def test_tie_slots_clear_of_the_nodes():
      reach = P.FEMUR_TIE_SLOT[0] / 2 + P.FEMUR_WEB_DIAG_W / (2 * math.sin(math.radians(60)))  # slot + diagonal's foot
      for x in P.FEMUR_TIE_SLOTS:
          assert min(abs(x - n) for n in P.FEMUR_WEB_NODES_TOP) >= reach


  def test_ribs_are_rings_that_reach_the_flange(femur):
      y_mid = sum(_beam_faces()) / 2
      for x in P.FEMUR_RIBS:                               # a frame round the window, fused to the bottom flange
          assert femur.solid.is_inside(Vector(x + P.MIN_WALL / 2, y_mid, P.FEMUR_HALF_H - P.MIN_WALL - 1.0))
          assert femur.solid.is_inside(Vector(x + 0.2, y_mid, femur_mod.underside_z(x + 0.2) + P.MIN_WALL + 0.05))


  def test_web_shear_stiffness_in_the_tables():
      x0, x1, ga = femur_mod.web_ga()
      k = math.sin(math.radians(60)) ** 2 * math.cos(math.radians(60))
      assert ga == pytest.approx(P.PETG_E * P.FEMUR_WEB_DIAG_W * P.MIN_WALL * k)
      rows = stiffness.link_tables()["femur"]
      assert all((r.ga == ga) == (x0 <= r.s < x1) for r in rows)


  def test_edges_rounded_and_chamfered(femur):
      x = 60.0
      zb = femur_mod.underside_z(x)
      for y, inward in ((min(_beam_faces()), 1.0), (max(_beam_faces()), -1.0)):
          assert not femur.solid.is_inside(Vector(x, y + inward * 0.4, zb + 0.4))           # R FEMUR_EDGE_R
          assert femur.solid.is_inside(Vector(x, y + inward * (P.FEMUR_EDGE_R + 0.5), zb + 0.4))
          assert not femur.solid.is_inside(Vector(x, y + inward * 0.3, P.FEMUR_HALF_H - 0.3))  # bed-side chamfer


  def test_prints_without_supports_or_long_bridges(femur):
      assert overhangs(femur, bridge=P.PRINT_BRIDGE_MAX) == []


  def test_femur_is_lighter():
      assert mass_report.part_mass_g("femur") <= 100.0                   # spec 7.1: 110.6 g -> about 97 g


  def test_lc_rows_still_pass_with_the_windows():
      rows = {r.name: r for r in checks.stiffness_checks()}
      assert rows[checks.LC2_STRENGTH_ROW].ok and rows[checks.LC3_STRENGTH_ROW].ok
  ```

- [ ] **Step 2: Run them to see them fail**

  Run: `python -m pytest tests/cad/test_femur.py -q`. Expected: the new tests FAIL (no `web_diagonals`, …); the
  existing 30-odd pass. `test_prints_without_supports_or_long_bridges` fails on today's femur too, on one face: the
  bottom flange's inner face from x 40 to 59.7 (a 19.7 mm "bridge"). Today's ribs start at `z_bot(x_r + T)`, which
  leaves a 0.1 mm wedge of air under each rib, so the flange's face runs on under the first rib. Step 3 fuses the ribs
  to the flange.

- [ ] **Step 3: Implement**, within spec §7.1 and §12.
  - **The web:** Warren windows in the −y web between the flanges, from `FEMUR_HIP_BOX_END` to the far-end wall.
    - Triangles bounded by 60° diagonals `FEMUR_WEB_DIAG_W` wide through the nodes, with `FEMUR_WINDOW_FILLET`
      inside fillets.
    - The windows run flange to flange, so no new bridge appears (spec §7.1).
  - **The ribs:** each `FEMUR_RIBS` rib becomes a ring, a `FEMUR_FRAME_W` frame round a teardrop window whose point
    is toward print-up (−z). Each rib starts at `z_bot(x_r)`, the low end of its footprint, so it fuses to the
    bottom flange over its whole thickness.
  - **The hip box:**
    - the bridge wall and the end wall become ring frames;
    - each hip side wall gets one window in its middle third of height, clear of every bolt and axle boss by
      `MIN_WALL`.
  - **Every window in a wall that stands in the print pose** (the ribs, the hip box's cross walls and side walls)
    points toward print-up (femur −z) at `PRINT_OVERHANG_DEG` or steeper. Round tops over 6 mm would overhang.
  - **The web's shear:** `web_ga()` spans the windowed web; `stiffness.link_tables` puts its `ga` on those femur
    rows (spec §7.1: about 0.1 mm more at the foot under LC1).
  - **The edges:**
    - R `FEMUR_EDGE_R` on the bottom flange's long edges;
    - a `FEMUR_BED_CHAMFER` 45° chamfer on the flat top's outer edges;
    - `FEMUR_KNEE_CORNER_R` on the knee box's lower front corner.
  - **Don't touch the knee box's insides.** They are Task 7's and Task 10's.
  - **The look:** the diagonals line up with the tibia's windows in side view (spec §7.5) where the nodes allow.

  Move `build()`'s `z_bot` lambda out to the module as `underside_z(x)`, and update `torsion_couples()`.

- [ ] **Step 4: Run them to see them pass, then the femur's neighbours**

  Run: `python -m pytest tests/cad/test_femur.py tests/cad/test_stiffness.py tests/cad/test_leg.py -q`. Expected:
  all pass.

- [ ] **Step 5: Commit**

  ```bash
  git add cad/parts/femur.py cad/params.py cad/part.py cad/mass_report.py cad/stiffness.py tests/cad/test_femur.py
  git commit -m "feat(femur): Warren-truss web, ring ribs and frames, rounded and chamfered edges"
  ```

### Task 5: The bow and the lattice shank (standalone)

**Files:**
- Modify: `cad/parts/tibia.py` (add the bow functions only), `cad/params.py`
- Create: `cad/parts/tibia_shank.py`, `tests/cad/test_tibia_shank.py`

**Interfaces:**
- Produces in `cad/params.py`. Reasons are from spec §7.2; s is measured along the knee–foot chord from the knee.

  | Constant | Value | Meaning |
  |---|---|---|
  | `TIBIA_JOINT_S` | 85.0 | the yoke–shank seam, the yoke's straight lean ends here |
  | `TIBIA_LEAN` | 10.0 | out (+x) at the seam |
  | `TIBIA_BOW_END` | `TIBIA_LEN` − `FOOT_R` − `TIBIA_SPIGOT_L` (152) | the sweep meets the chord at the shoulder, so the spigot stays on it (the user's pick, 2026-12-03: one sweep, no bump) |
  | `SHANK_CHORD` | 5.0 | chord section, square |
  | `SHANK_W` | (26.0, 18.0) | across y, at the seam and at the foot block's top |
  | `SHANK_D` | (24.0, 18.0) | in the leg plane, same two places |
  | `SHANK_DIAG` | (5.0, 3.0) | diagonal width × thickness, 15 mm² |
  | `SHANK_SIDE_DEG` | 60.0 | side-face diagonals to the axis |
  | `SHANK_FB_DEG` | 62.0 | front and back faces; 62 not the spec's 50, so the idler chords' bridges between these faces' nodes stay ≤ `PRINT_BRIDGE_MAX` in the print pose (Task 5 ruling; −3 % face shear stiffness) |
  | `SHANK_NODE_R` | 2.0 | node fillets |
  | `SHANK_TOP_BLOCK` | 10.0 | the solid top block, s 85–95 |
  | `TIBIA_JOINT_BOLT` | (5.0, 5.0) | the two axial bolts at (+x, −y) and (−x, +y) off the axis: 14.1 apart; the washers stay inside the yoke's walls and front web |
  | `TIBIA_JOINT_KEY` | builder's | the locating key: rectangle, height along s, `FIT_SLIP` in its pocket |
  | `M3_WASHER_OD`, `M3_WASHER_T` | 7.0, 0.5 | ISO 7089 M3 washer, under each joint bolt's head |
- Produces in `cad/parts/tibia.py`:
  - **`bow(s: float) -> float`:** mm out (+x) from the chord, C1 everywhere.
    - Straight `TIBIA_LEAN · s / TIBIA_JOINT_S` up to the seam.
    - One cubic Hermite from the seam (value `TIBIA_LEAN`, the lean's slope) back to 0 at `TIBIA_BOW_END`, slope 0:
      a single sweep, peaking at about 10.4 mm at s 91.
    - 0 beyond.
    - Raises `ValueError` unless 0 < `TIBIA_JOINT_S` < `TIBIA_BOW_END` ≤ the shoulder's s,
      `TIBIA_LEN − FOOT_R − TIBIA_SPIGOT_L` = 152, so the spigot stays on the chord. The foot block (s 142–152)
      follows the axis.
    - Reads the constants from `P` on every call (no cache), so a test can change them.
  - **`axis_point(s: float) -> Vector`:** (bow(s), 0, −s) in the tibia frame.
  - **`axis_tangent(s: float) -> Vector`:** unit.
- Produces in `cad/parts/tibia_shank.py`, all in the tibia frame:
  - **`build() -> BuiltPart`** (cached):
    - `name="tibia_shank"`, PETG, `print_class="link"`;
    - the print pose is the horn-side face down (outward normal ≈ −y);
    - `screws = [cap bolt length]`;
    - `nuts = 3`, `nut_pockets = [the cap bolt's NutSlot, the two joint bolts' NutSlots]`, the joint slots' channels
      open print-up, to the top block's idler face (+y), like today's tibia's cap nut: no roof to bridge (Task 5
      ruling);
    - datum `foot_centre`.
  - **`half_width(s) -> float`** and **`half_depth(s) -> float`:** the symmetric linear taper from `SHANK_W` / 2 and
    `SHANK_D` / 2 at the seam to their second values at the foot block's top (`foot_block_top_s()`).
  - **`foot_block_top_s() -> float`:** `TIBIA_LEN − FOOT_R − TIBIA_SPIGOT_L − TIBIA_FOOT_BLOCK`.
  - **`class LatticeSection(NamedTuple)`:** fields `i_in`, `i_lat`, `c_in`, `c_lat`, `j`, `tau`, `ga`.
  - **`lattice_section(s: float) -> LatticeSection`:**
    - chords only for bending: 4 × (a · (half − CH/2)² + CH⁴/12);
    - `ga` = 2 · E · A_d · sin²θ_side · cosθ_side;
    - `j` = `torsion.bredt_j` on the chords' centre box, each face's t from `torsion.lattice_face_t`;
    - `tau` = 1 / (2 · A_m · `SHANK_DIAG[1]`).
  - **`member_forces(m_in, m_lat, torque, shear, axial, s) -> tuple[float, float]`:** (chord N, diagonal N).
    - Chord: |m_in| / (d − CH) / 2 + |m_lat| / (w − CH) / 2 + |axial| / 4.
    - Diagonal: (|shear| / 2 + q (d − CH)) / sin θ_side, with q = |torque| / (2 (d − CH)(w − CH)).
  - **`euler_capacity() -> tuple[float, float]`:** pinned Euler loads for the longest chord bay, 2 (d₀ − CH) / tan
    θ_side, and the longest diagonal, (d₀ − CH) / sin θ_side.
  - **`spigot_solid(grow: float = 0.0, above: float = 0.0) -> Part`:**
    - the r `TIBIA_SPIGOT_R` + grow round from the shoulder (+ above) to the foot centre, then the 45° end cone;
    - plus the 45° hull on its bed side;
    - cut by `bed_plane()` moved out by grow;
    - no front flat.
  - **`bed_plane() -> Plane`:** the horn-side face's plane, outward normal into −y.
  - **`cap_wall_min() -> float`:** `FOOT_R` less the grown socket's farthest reach from the foot axis, at the
    shoulder and the tip.

- [ ] **Step 1: Write the failing tests** in `tests/cad/test_tibia_shank.py`

  ```python
  import math

  import pytest
  from build123d import Cylinder, Pos, Vector

  from cad import params as P
  from cad.part import first_layer_area, overhangs
  from cad.parts import tibia, tibia_shank as sh


  def _slope(f, s, h=1e-4):
      return (f(s + h) - f(s - h)) / (2 * h)


  def test_bow_matches_the_spec():
      assert [round(tibia.bow(s), 6) for s in (0, 85, 152, 168)] == [0, 10, 0, 0]
      for knot in (85.0, 152.0):
          left = (tibia.bow(knot) - tibia.bow(knot - 1e-3)) / 1e-3
          right = (tibia.bow(knot + 1e-3) - tibia.bow(knot)) / 1e-3
          assert left == pytest.approx(right, abs=1e-2)
      peak = max(range(85, 153), key=tibia.bow)                          # one sweep: a single maximum, no bump
      assert peak == 91 and tibia.bow(peak) == pytest.approx(10.36, abs=0.05)
      steep = max(abs(_slope(tibia.bow, s)) for s in range(86, 152))
      assert math.degrees(math.atan(steep)) == pytest.approx(14.4, abs=1.0)


  @pytest.mark.parametrize("lean", [8.0, 12.0])
  def test_bow_stays_c1_or_refuses(monkeypatch, lean):                    # Review Focus 4
      monkeypatch.setattr(P, "TIBIA_LEAN", lean)
      assert tibia.bow(P.TIBIA_JOINT_S) == pytest.approx(lean)
      assert _slope(tibia.bow, P.TIBIA_JOINT_S + 1e-3) == pytest.approx(lean / P.TIBIA_JOINT_S, abs=1e-3)
      assert _slope(tibia.bow, P.TIBIA_BOW_END - 1e-3) == pytest.approx(0.0, abs=1e-3)
      monkeypatch.setattr(P, "TIBIA_BOW_END", 160.0)                       # past the shoulder: the spigot would tilt
      with pytest.raises(ValueError):
          tibia.bow(90.0)


  def test_taper_is_symmetric():
      top = sh.foot_block_top_s()
      assert (sh.half_width(85), sh.half_width(top)) == pytest.approx((13.0, 9.0))
      assert (sh.half_depth(85), sh.half_depth(top)) == pytest.approx((12.0, 9.0))
      assert sh.half_width((85 + top) / 2) == pytest.approx(11.0)


  def test_lattice_section_formulas():
      x = sh.lattice_section(85.0)
      a, ch = 25.0, 5.0
      assert x.i_in == pytest.approx(4 * (a * (12 - 2.5) ** 2 + ch**4 / 12))
      assert x.i_lat == pytest.approx(4 * (a * (13 - 2.5) ** 2 + ch**4 / 12))
      k = math.sin(math.radians(60)) ** 2 * math.cos(math.radians(60))
      assert x.ga == pytest.approx(2 * P.PETG_E * 15 * k)


  def test_chords_and_open_faces():
      part = sh.build()
      for s in (105.0, 120.0, 135.0):
          p, t, w, d = tibia.axis_point(s), tibia.axis_tangent(s), sh.half_width(s), sh.half_depth(s)
          n = Vector(-t.Z, 0.0, t.X)                                    # the section's +x, square to the axis
          for sx in (-1, 1):
              for sy in (-1, 1):                                        # each chord's centre
                  assert part.solid.is_inside(p + n * (sx * (d - 2.5)) + Vector(0, sy * (w - 2.5), 0))
          assert not part.solid.is_inside(p)                            # hollow middle


  def test_idler_face_bridges_within_the_precedent():
      d0 = P.SHANK_D[0]
      assert (d0 - 2 * P.SHANK_CHORD) / math.sin(math.radians(P.SHANK_SIDE_DEG)) <= P.PRINT_BRIDGE_MAX


  def test_prints_on_its_horn_face():
      part = sh.build()
      assert first_layer_area(part) >= P.PRINT_FIRST_LAYER_MIN
      assert overhangs(part, bridge=P.PRINT_BRIDGE_MAX) == []


  def test_spigot_hull_and_the_cap_wall():
      assert sh.cap_wall_min() >= P.FOOT_CAP_WALL_MIN
      assert sh.cap_wall_min() == pytest.approx(2.49, abs=0.15)          # spec 7.2 said 2.26 for a bed plane at
                                                                          # y -9; the taper puts it at -8.30 (ruling)
      sp, zc, r = sh.spigot_solid(), -(P.TIBIA_LEN - P.FOOT_R), P.TIBIA_SPIGOT_R
      for ang in range(0, 181, 30):                                     # the +y half of the round is whole
          a = math.radians(ang)
          assert sp.is_inside(Vector((r - 0.2) * math.cos(a), (r - 0.2) * math.sin(a), zc + 4.0))
      beyond = sp - Pos(0, 0, zc) * Cylinder(r + 0.8, 4 * P.TIBIA_SPIGOT_L)
      assert beyond.volume < P.CLEAR_VOL                                # the hull's sliver: <= 0.8 mm (spec 7.2)


  def test_lattice_buckling_margins():
      chord, diag = sh.euler_capacity()
      assert chord / 118.0 == pytest.approx(16.2, rel=0.05)              # spec 8: x16.2
      assert diag / 36.0 == pytest.approx(11.5, rel=0.05)                # spec 8: x11.5


  def test_member_forces_statics():
      d, w = P.SHANK_D[0] - P.SHANK_CHORD, P.SHANK_W[0] - P.SHANK_CHORD
      chord, diag = sh.member_forces(1000.0, 0.0, 0.0, 0.0, 0.0, 85.0)
      assert chord == pytest.approx(1000.0 / d / 2) and diag == 0.0
  ```

- [ ] **Step 2: Run them to see them fail**

  Run: `python -m pytest tests/cad/test_tibia_shank.py -q`. Expected: FAIL (no `tibia.bow`, no
  `cad.parts.tibia_shank`).

- [ ] **Step 3: Implement `bow`, `axis_point`, `axis_tangent` and `cad/parts/tibia_shank.py`**, within spec §7.2.
  The shank is not yet in `PART_COUNTS` or the leg (Task 6), so nothing else changes.
  - **Chords:** `SHANK_CHORD` square, following the bowed axis at ± (half_depth − CH/2) in x and ± (half_width −
    CH/2) in y. Build each chord as a loft or sweep of its square along the axis, sampled every ≤ 2 mm.
  - **Diagonals:** `SHANK_DIAG` in each face.
    - The side faces (constant y) at `SHANK_SIDE_DEG`, the front and back faces at `SHANK_FB_DEG`.
    - Warren pattern; the bays are the builder's.
    - `SHANK_NODE_R` fillets in the face planes.
    - **The idler face (+y) in the print pose (Task 5 ruling):** the symmetric y taper tilts it 8° off the bed. So
      each idler-face member (its chords and diagonals) gets a wedge on its inner side that makes its underside
      level, at most about 3 mm thick (about +1 g). Every idler-face underside is then a flat bridge between the
      front and back faces' nodes, ≤ `PRINT_BRIDGE_MAX`. `lattice_section` ignores the wedges (conservative).
  - **The top block:** s 85 to 95, the full section.
    - Two axial clearance holes at `TIBIA_JOINT_BOLT`, from the seam face to a nut slot each (`nut_slot`, channel
      out print-up through the idler face, +y: ruling), `M3_NUT_WALL` round each.
    - The key standing up from the seam face.
  - **The foot block:** from the lattice's end to the shoulder, at the shank's 18 mm, flaring at the shoulder to a
    D: round at `FOOT_R` on +y and both x sides, flat on the bed plane (spec §7.2).
  - **The spigot and the cap cross-bolt:** as today's tibia, moved here:
    - `TIBIA_CAP_BOLT_SEAT` 8.5;
    - the nut's NutSlot, channel out the back;
    - the bolt prints as a vertical hole now.
  - **Print pose:** turn `bed_plane()`'s normal onto −z, lowest point on z 0 (as `tibia.build` does).
  - **Edges (spec §7.5):** the top and foot blocks get R 2 on print-top edges and a 1 mm 45° chamfer on bed-side
    edges. The edges round the seam stay sharp, so the seam is flush. The chords stay square: `lattice_section`
    assumes square chords, and the lattice already reads light.

- [ ] **Step 4: Run them to see them pass**

  Run: `python -m pytest tests/cad/test_tibia_shank.py -q`. Expected: all pass.

- [ ] **Step 5: Commit**

  ```bash
  git add cad/parts/tibia.py cad/parts/tibia_shank.py cad/params.py tests/cad/test_tibia_shank.py
  git commit -m "feat(tibia): the bow and a lattice shank with the foot, built on its own"
  ```

### Task 6: The yoke, the joint, and the two-piece tibia in the leg

**Files:**
- Modify:
  - `cad/parts/tibia.py`: the yoke;
  - `cad/parts/foot_cap.py`, `cad/parts/__init__.py`, `cad/leg.py`;
  - `cad/part.py`, `cad/build.py`: washers in the BOM;
  - `cad/stiffness.py`: the tibia table;
  - `cad/checks.py`: the buckling and joint rows;
  - `cad/params.py`.
- Test: `tests/cad/test_tibia.py`, `tests/cad/test_tibia_shank.py`, `tests/cad/test_leg.py`, `tests/cad/test_urdf.py`,
  `tests/cad/test_build.py`

**Interfaces:**
- Consumes: Task 5's `bow`, `axis_point`, `axis_tangent`, `tibia_shank.*`.
- Produces in `cad/parts/tibia.py` (the yoke, part name "tibia"):
  - **`bed_angle()`:** the front plane, tangent to the hub (`TIBIA_HALF_D` off the knee axis) and through
    (bow(`TIBIA_JOINT_S`) + half_depth(`TIBIA_JOINT_S`), −`TIBIA_JOINT_S`) = (22, −85). It is parallel to the yoke's
    lean.
  - **`wall_half_width(s: float) -> float`:**
    - the cheek planes down to −`wall_taper_z()`;
    - then a cubic Hermite S-curve to `tibia_shank.half_width(TIBIA_JOINT_S)` at the seam: slope 0 at the cheek
      plane, and the shank's taper slope at the seam, so the outline is tangent at both ends (spec §7.2).
  - **`end_block() -> tuple[float, float]`:** the s span of the solid end block, (`TIBIA_JOINT_S` − 8, the seam).
    - Two clearance holes on the joint bolts' axes.
    - The heads, on `M3_WASHER_OD` washers, sit on its upper face (s 77), which faces into the yoke's channel.
    - The key's pocket is in its seam face.
  - **The channel stays open at the back** all the way down to the end block, as today's. A 2.5 mm L key's long arm
    lies along each bolt inside the channel, and its short arm leaves by the open back.
  - **`build()`:**
    - `screws = [joint bolt length, joint bolt length]`, `nuts = 0`, `nut_pockets = []`;
    - the cap bolt and its nut moved to the shank, and the foot is gone from the yoke;
    - datum `joint_bolts`: two head Locations on the washers' tops, +z along the bolt toward the shank.
  - **`joint_key_paths() -> list[Part]`:** per bolt, the L key's swept room:
    - a `HEX_KEY_D` round from the head `HEX_KEY_ARMS[0]` up along the bolt;
    - from that arm's end, a `HEX_KEY_D` round `HEX_KEY_ARMS[1]` straight out the back (−x).

    New params: `HEX_KEY_D = 3.2` (a 2.5 mm key's 2.9 mm corners plus slack), `HEX_KEY_ARMS = (40.0, 20.0)` (a
    short-series 2.5 mm L key).
  - **`link_solid() -> Part`** (cached): yoke ∪ shank, fused. Used for sections and anything that treats the tibia
    as one solid.
  - **`joint_load(case: loads.LoadCase) -> JointLoad`:**
    - `class JointLoad(NamedTuple)`: fields `bolt_n`, `nut_bearing_mpa`, `head_bearing_mpa`;
    - bolt N = |m_in| / (2 · `TIBIA_JOINT_BOLT[0]`) + |m_lat| / (2 · `TIBIA_JOINT_BOLT[1]`) + |axial| / 2, at the
      seam. This is conservative: it treats the two bolts as the couple, where the seam's far edge really is;
    - bearing = bolt N over the nut's area (hex less the hole) and the washer's (round less the hole).
- Produces in the registry and the leg:
  - `PART_COUNTS["tibia_shank"] = 6`.
  - `BuiltPart` gains `washers: int = 0` (M3, ISO 7089; the yoke sets 2). `build.washer_count(parts) -> int`
    counts them × `PART_COUNTS`, and `bom_markdown` lists "M3 washer" when there are any. Test in
    `test_build.py`: `build.washer_count(build_all()) == 12`.
  - `leg._link_solids()["tibia"]` = (("tibia", yoke), ("tibia_shank", shank), ("foot_cap", cap)).
  - `foot_cap` uses `tibia_shank.spigot_solid`, and its overlap checks use the shank. The layout functions
    `foot_centre_z`, `shoulder_z` and `bolt_z` stay in `tibia.py`; `flat_edge_x` goes.
  - **Whatever sweeps the tibia reads the tibia link's solids,** not `tibia.build()` alone:
    - `tibia.femur_end_overlaps` loops over `leg.link_solids()["tibia"]` against `leg.link_solids()["femur"]`, read
      at call time (import `leg` inside the function, as it does `foot_cap`);
    - `insertion_overlaps` slides `link_solid()` with the cap. The shank is bolted on before the knee step.

    The adjacent-leg sweep (`checks.py`), `assembly.py` and the URDF already read `leg.link_solids`.
- Produces in `cad/stiffness.py`, the tibia table:
  - cut rows of `tibia.link_solid()` square to `axis_tangent(s)` (`plane_at`) for s < `TIBIA_JOINT_S` +
    `SHANK_TOP_BLOCK` and for s ≥ `foot_block_top_s()`;
  - `tibia_shank.lattice_section(s)` rows in between, with `source="lattice"`;
  - `link_point` for the tibia follows `axis_point`.
- Produces in `cad/checks.py`:
  - **`BUCKLING_ROW = "strength: lattice buckling (LC3 x 1.5)"`** (hard): every LC3 case's worst chord and diagonal
    force × `BUCKLING_FACTOR` ≤ `euler_capacity()`.
  - **`JOINT_ROW = "strength: shank joint (LC3)"`** (hard): bearing ≤ `allowable_mpa("LC3", along=True)`. Both
    bearings are along the layers in both print poses.

- [ ] **Step 1: Record today's tibia printed mass and swing inertia about the knee** (yoke only: the shank isn't in
  the leg yet)

  Run:

  ```bash
  python -c "from cad import mass_report as m; from cad.parts import tibia; i = m.solid_inertial(tibia.build().solid, m._density('tibia')); print(round(i.mass * 1000, 1), 'g', i.inertia[1] + i.mass * (i.com[0] ** 2 + i.com[2] ** 2), 'kg m^2 about the knee')"
  ```

  Expected: about 77.9 g. The second number is `TODAY_KNEE_INERTIA` in Step 2's test.

- [ ] **Step 2: Write the failing tests.** Move `test_cap_*`, `test_spigot_*` and `test_bed_plane_touches_hub_and_spigot_flat` from
  `test_tibia.py` to `test_tibia_shank.py`, retargeted at the shank (the spigot's front flat goes). Delete
  `test_ribbed_channel` (the channel is gone). Add:

  ```python
  # tests/cad/test_tibia.py
  from build123d import Box, Location, Vector
  from cad import checks, leg, mass_report, paths, stiffness
  from cad.parts import tibia_shank

  TODAY_KNEE_INERTIA = 0.0   # kg m^2: Step 1's second number, main b2d4da5's one-piece tibia (replace the 0.0)


  def test_yoke_front_face_is_its_bed_and_leans(tibia):
      a = tibia_mod.bed_angle()
      assert tibia_mod.front_x(0.0) == pytest.approx(P.TIBIA_HALF_D / math.cos(a))
      assert tibia_mod.front_x(-P.TIBIA_JOINT_S) == pytest.approx(22.0, abs=1e-6)


  def _section(s):
      """The axis point, its tangent and the section's +x (square to the axis) at s."""
      p, t = tibia_mod.axis_point(s), tibia_mod.axis_tangent(s)
      return p, t, Vector(-t.Z, 0.0, t.X)


  @pytest.mark.parametrize("s", [57.0, 64.0, 71.0, 84.0])                # below the side windows (s 20-55)
  def test_side_walls_sweep_symmetrically(tibia, s):
      w = tibia_mod.wall_half_width(s)
      p, _, n = _section(s)
      for side in (-1, 1):
          assert tibia.solid.is_inside(p + n * 6.0 + Vector(0, side * (w - 0.3), 0))
          assert not tibia.solid.is_inside(p + n * 6.0 + Vector(0, side * (w + 0.3), 0))
      assert tibia_mod.wall_half_width(P.TIBIA_JOINT_S) == pytest.approx(tibia_shank.half_width(P.TIBIA_JOINT_S))


  def test_seam_is_flush_and_parts_dont_overlap(tibia):
      shank = tibia_shank.build()
      assert paths.hits(tibia.solid, shank.solid) <= P.COLLISION_VOL
      s = P.TIBIA_JOINT_S
      p, t, n = _section(s)
      w, d = tibia_shank.half_width(s), tibia_shank.half_depth(s)
      for x, y in ((d - 0.3, 0.0), (-(d - 0.3), 0.0), (0.0, w - 0.3), (0.0, -(w - 0.3))):
          q = p + n * x + Vector(0, y, 0)                               # on the seam plane, 0.3 in from each face
          assert tibia.solid.is_inside(q - t * 0.3) and shank.solid.is_inside(q + t * 0.3)


  def test_joint_bolts(tibia):
      heads = tibia.datums["joint_bolts"]
      assert len(heads) == 2 and (heads[0].position - heads[1].position).length >= 12.0
      assert tibia.nuts == 0 and len(tibia.screws) == 2
      assert tibia_shank.build().nuts == 3 and len(tibia_shank.build().nut_pockets) == 3
      for h in heads:                                                   # along the axis, toward the shank
          assert h.z_axis.direction.dot(tibia_mod.axis_tangent(P.TIBIA_JOINT_S)) > 0.999


  def test_joint_bolts_reachable(tibia):                                # Review Focus 1
      key_paths = tibia_mod.joint_key_paths()
      assert len(key_paths) == 2
      assert all(paths.hits(k, tibia.solid) < P.CLEAR_VOL for k in key_paths)


  def test_shank_rides_in_every_sweep(monkeypatch):                     # Review Focus 3
      links = leg.link_solids()
      assert [label for label, _ in links["tibia"]] == ["tibia", "tibia_shank", "foot_cap"]
      block = Box(30, 30, 30).moved(Location((0, 0, -15)))              # round the knee, where the femur folds in
      monkeypatch.setattr(leg, "link_solids", lambda: dict(links, tibia=links["tibia"] + [("probe_block", block)]))
      assert any(part == "probe_block" for part, _, _ in tibia_mod.femur_end_overlaps(P.TIBIA_FOLD_DEG))


  def _knee_inertia(*names):
      solids = dict(leg.link_solids()["tibia"])
      out = 0.0
      for n in names:
          i = mass_report.solid_inertial(solids[n], mass_report._density(n))
          out += i.inertia[1] + i.mass * (i.com[0] ** 2 + i.com[2] ** 2)
      return out


  def test_tibia_is_lighter_and_swings_easier():
      grams = mass_report.part_mass_g("tibia") + mass_report.part_mass_g("tibia_shank")
      assert grams <= 62.0                                              # spec 7.2: 77.9 g -> about 57 g
      assert _knee_inertia("tibia", "tibia_shank") <= 0.8 * TODAY_KNEE_INERTIA   # spec 8: about -30 %


  def test_lc_rows_with_the_two_piece_tibia():
      rows = {r.name: r for r in checks.stiffness_checks()}
      for name in (checks.LC2_STRENGTH_ROW, checks.LC3_STRENGTH_ROW, checks.BUCKLING_ROW, checks.JOINT_ROW):
          assert rows[name].hard and rows[name].ok, rows[name].value
      t = {r.s: r for r in stiffness.link_tables()["tibia"]}
      assert any(r.source == "lattice" for r in t.values())
  ```

- [ ] **Step 3: Run them to see them fail**

  Run: `python -m pytest tests/cad/test_tibia.py tests/cad/test_tibia_shank.py -q`. Expected: the new tests FAIL.

- [ ] **Step 4: Implement the yoke**, within spec §7.2.
  - **Kept:**
    - the cheeks, hub, bearing seat and lip, horn screws, centre hole;
    - `_femur_keepout`, the cable clip at `TIBIA_CLIP_Z`, the back open above s 57.
  - **The walls:** on the cheek planes to `wall_taper_z`, then the S-curve.
  - **The front web:** on the leaning bed plane.
  - **Windows:**
    - one rounded triangle in each side wall, s 20–55;
    - two inverted rounded triangles in the front web, s 20–40 and s 47–70.
  - **The end block:** s 77–85, with the bolts' clearance holes, the washers' seats on its upper face and the key's
    pocket. The spec's §11 lists the joint at s 85; this plan's §"refines" item 1 gives the form.
  - **Edges (spec §7.5):** R 2–3 on print-top edges, a 1 mm 45° chamfer on bed-side edges. The edges round the
    seam stay sharp.
  - **The foot and spigot leave.** Update the docstring, both print poses and the assembly note.

  Then:
  - register the shank (`PART_COUNTS`, `leg._link_solids`);
  - point `foot_cap` at the shank's spigot;
  - add `link_solid`, `joint_key_paths`, `joint_load`, the tibia table and the two rows;
  - move `femur_end_overlaps` and `insertion_overlaps` onto the link's solids, as the Interfaces block says.

- [ ] **Step 5: Run the tibia, leg and build tests**

  Run: `python -m pytest tests/cad/test_tibia.py tests/cad/test_tibia_shank.py tests/cad/test_leg.py tests/cad/test_urdf.py tests/cad/test_build.py tests/cad/test_stiffness.py -q`.

  Expected: all pass. Fix the URDF's expected mesh names (the tibia link now has `tibia` and `tibia_shank` meshes)
  and the BOM's expected counts where the tests pin them.

- [ ] **Step 6: Commit**

  ```bash
  git add cad tests
  git commit -m "feat(tibia): two-piece tibia, a swept yoke bolted to the lattice shank at s 85"
  ```

### Task 7: Crush ribs on the knee servo, and its housing in torsion

**Files:**
- Create (unless on main): `cad/parts/crush_rib.py`
- Modify: `cad/parts/femur.py`, `cad/stiffness.py`, `cad/checks.py` (`fit_checks`), `cad/params.py`
- Test: `tests/cad/test_femur.py`, `tests/cad/test_stiffness.py`, and `tests/cad/test_crush_rib.py` (new)

**Interfaces:**
- **Produces in `cad/params.py`**, if absent. Copy the arm-grip branch's values and comments: `FIT_CRUSH = 0.2`,
  `CRUSH_RIB_W = 1.0`, `CRUSH_RIB_H = SERVO_CLEAR + FIT_CRUSH`, `CRUSH_RIB_LEAD = 2.0`. New for this task:

  | Constant | Value | Meaning |
  |---|---|---|
  | `KNEE_RIB_X` | (84.0, 104.0) | femur x of the opposed z ribs' centres: the top flange's underside, and the belly plate's top in Task 10 |
  | `KNEE_ARM_RIB_X` | (84.0,) | femur x of the y ribs' centres on the arm side, on standoffs `PITCH_BACK_GAP − SERVO_CLEAR` tall, clear of the lead groove |
  | `KNEE_RIB_L` | 5.0 | each rib's length along x; the servo enters from +x, so each rib's lead-in faces +x |
  | `STS3215_HOUSING_G` | 1000.0 | MPa; estimate, spec §7.1 |
  | `STS3215_HOUSING_WALL` | 2.0 | mm; estimate |
- **Produces in `cad/parts/crush_rib.py`.** The arm-grip plan's interface, verbatim:
  - **`class Rib(NamedTuple)`:** fields `label: str`, `plane: Plane`, `length: float`.
    - The origin is on the wall face, at the end the servo enters.
    - `x_dir` runs along the rib; `z_dir` points out of the wall.
  - **`solid(r) -> Part`:** a triangular prism, root `CRUSH_RIB_W`, apex `CRUSH_RIB_H`, ramping from 0 over
    `CRUSH_RIB_LEAD`.
  - **`designed_crush(r) -> float`:** mm³ beyond local z = `SERVO_CLEAR`.
  - **New:** `crush_problems(ribs: list[Rib], servo: Shape, holder: Part) -> list[str]`.
    - Each rib's overlap with the servo is within 10 % of `designed_crush`.
    - The holder less its ribs overlaps the servo by < `CLEAR_VOL`.
- **Produces in `cad/parts/femur.py`:**
  - `knee_ribs() -> list[crush_rib.Rib]`;
  - `rib_problems() -> list[str]`;
  - `servo_fit_overlaps()` measures the femur without its ribs;
  - `housing_zone() -> tuple[float, float]`: x from the far-end wall's inner face to `FEMUR_LEN`.
- **Produces in `cad/stiffness.py`:** `link_tables(housing=True)` adds to each femur row in `housing_zone()` the
  housing's equivalent J:
  - Bredt on (body[2] − wall) × (body[1] − wall), ∮ds/t = perimeter / wall;
  - scaled by `STS3215_HOUSING_G` / `PETG_G`.
- **Produces in `cad/checks.py`:** `KNEE_RIB_ROW = "crush ribs: knee STS3215 (R48)"` (hard), in `fit_checks`.

- [ ] **Step 1: Write the failing tests**

  ```python
  # tests/cad/test_crush_rib.py: the arm-grip plan's rib tests, plus:
  def test_crush_problems_flags_a_rib_that_misses():
      ...  # a rib standing 1 mm short of a box "servo": its overlap is 0, so the rib is listed

  # tests/cad/test_femur.py
  def test_knee_ribs_grip_the_servo():
      assert femur_mod.rib_problems() == []
      ribs = femur_mod.knee_ribs()
      assert len(ribs) == len(P.KNEE_RIB_X) + len(P.KNEE_ARM_RIB_X)     # the top flange's now; the plate's in Task 10
      assert all(r.plane.origin.X < 107.5 for r in ribs)                # none at the output end: the hub slot on (7.1)

  # tests/cad/test_stiffness.py
  def test_housing_adds_torsion_only_in_its_zone():
      lo, hi = femur_mod.housing_zone()
      with_h, without = stiffness.link_tables(True)["femur"], stiffness.link_tables(False)["femur"]
      for a, b in zip(with_h, without):
          assert (a.j > b.j) if lo <= a.s < hi else (a.j == b.j)


  def test_lc2_with_the_housing_beats_today():                           # Review Focus 2
      # No belly plate yet: without the housing the knee box is as open as today's (spec 11: about 4 mm with it)
      lat = {r.case.stance: r.lateral_mm for r in stiffness.case_results(True) if r.case.kind == "LC2"}
      assert lat["walk"] < 6.07 and lat["low"] < 5.38
  ```
  For the elided `crush_rib` test, use a `Box(20, 10, 10)` as the servo and a `Rib` whose plane stands 1 mm off the
  box's face. Expect its label in `crush_problems`.

- [ ] **Step 2: Run them to see them fail**

  Run: `python -m pytest tests/cad/test_crush_rib.py tests/cad/test_femur.py tests/cad/test_stiffness.py -q`.
  Expected: the new tests FAIL.

- [ ] **Step 3: Implement**
  - **The ribs:** opposed z ribs on the top flange's underside at `KNEE_RIB_X`.
  - **The arm side:** y ribs on standoffs, against the housing's back, at `KNEE_ARM_RIB_X`.
  - **None at the output end:** the back gap there holds the idler horn, the axle boss, the nut channel and the plug.
  - Fuse the ribs after the cuts, then make `servo_fit_overlaps` subtract them.
  - Add the row and the housing J.
  - The ribs are a named `MIN_WALL` exception in the femur docstring (as R15/R16).

- [ ] **Step 4: Run them to see them pass**

  Run: `python -m pytest tests/cad/test_crush_rib.py tests/cad/test_femur.py tests/cad/test_stiffness.py tests/cad/test_leg.py -q`.

  Expected: all pass. The knee servo still slides in from +x: `test_servo_fits` and the plug and lead assembly rows
  in `checks.assembly_checks` stay green, because the ribs' lead-ins face +x.

- [ ] **Step 5: Commit**

  ```bash
  git add cad tests
  git commit -m "feat(femur): crush ribs grip the knee servo (R48); its housing counted in torsion"
  ```

### Task 8: Coxa bracket: windows, outline and STS3250 ribs

**Files:**
- Modify: `cad/parts/coxa_bracket.py`, `cad/params.py`, `cad/checks.py`
- Test: `tests/cad/test_coxa_bracket.py`

**Interfaces:**
- Consumes: `crush_rib` (Task 7), `overhangs(bridge=…)`, `part_mass_g` (Task 4).
- Produces:
  - `coxa_bracket.windows() -> list[Part]`: each window's cutter in the part frame, in the spine, the buttress and
    the roof;
  - `coxa_bracket.sts3250_ribs() -> list[crush_rib.Rib]`, round the STS3250's output end;
  - `coxa_bracket.rib_problems() -> list[str]`;
  - the row `BRACKET_RIB_ROW = "crush ribs: STS3250 in the bracket (R48)"`, hard, with "UNVERIFIED STS3250
    placeholders" in its text.
  - Params: `COXA_WINDOW_FRAME = MIN_WALL`; window layout constants as the builder needs, each commented as drawn
    from the STS3250 placeholders.

- [ ] **Step 1: Write the failing tests**

  ```python
  def test_spine_buttress_and_roof_are_windowed(bracket):
      cuts = coxa_bracket.windows()
      assert len(cuts) >= 3 and not any(bracket.solid.is_inside(c.center()) for c in cuts)


  def test_bosses_stay_solid(bracket):
      assert probe_misses(bracket, coxa_bracket.wall_probes()) == []    # every bolt and axle boss keeps MIN_WALL


  def test_sts3250_ribs_grip():
      assert coxa_bracket.rib_problems() == []


  def test_bracket_is_lighter():
      assert mass_report.part_mass_g("coxa_bracket") <= 78.0             # spec 7.3: 85.5 g -> about 73 g


  def test_windows_print_without_supports(bracket):
      """Today's bracket already has two faces the scan flags (Step 1); the windows may add none."""
      back = bracket.print_location.inverse()
      flagged = [(back * Location(p)).position for _, p in overhangs(bracket, bridge=P.PRINT_BRIDGE_MAX)]
      assert len(flagged) <= 2
      assert not [p for p in flagged if min(c.distance_to(p) for c in coxa_bracket.windows()) < 0.5]
  ```

- [ ] **Step 2: Run them to see them fail.** Run: `python -m pytest tests/cad/test_coxa_bracket.py -q`. Expected:
  the new tests FAIL. Today `overhangs(bracket, bridge=17)` flags two faces, both from before this work:
  - the plane at the part's y −17.5 (46.5 × 25.9 mm in print);
  - a cylinder near print (20.6, 1.0, 18.7).

  The windows may add none.

- [ ] **Step 3: Implement**, within spec §7.3.
  - Triangular windows in the spine and buttress (x 38.5–53.5) and in the roof between its bosses.
  - A ≥ 3 mm frame round each window; solid round every bolt and axle boss.
  - A rounded outline matching the femur's edge radii.
  - STS3250 crush ribs round the output end. `servo_fit_overlaps` and `servo_path_overlap` subtract the ribs, as in
    Task 7.

- [ ] **Step 4: Run them to see them pass.** Run:
  `python -m pytest tests/cad/test_coxa_bracket.py tests/cad/test_leg.py tests/cad/test_stiffness.py -q`.
  Expected: all pass.

- [ ] **Step 5: Commit**

  ```bash
  git add cad tests
  git commit -m "feat(coxa_bracket): windowed spine, buttress and roof; STS3250 crush ribs (placeholders)"
  ```

### Task 9: The coxa STS3215's cradle on the body (R48)

**Files:**
- Modify: `cad/parts/body_top.py`, `cad/params.py`, `cad/checks.py`
- Test: `tests/cad/test_body.py`

**Interfaces:**
- Produces:
  - `body_top.cradle_ribs(leg_name: str) -> list[crush_rib.Rib]`: on the cradle's inner faces, round the coxa
    STS3215's output end, on its flat housing faces;
  - `body_top.cradle_problems() -> list[str]`: `crush_rib.crush_problems` at every hip;
  - the row `CRADLE_ROW = "crush ribs: coxa STS3215 cradle (R48)"`, hard.
- **Coordination:** the body redesign session (`docs/superpowers/specs/2026-12-02-body-closed-box-design.md`) also
  changes `body_top`. Keep the cradle inside the hip collar, clear of its walls. Whichever lands second rebases.

- [ ] **Step 1: Write the failing tests**

  ```python
  from cad import checks
  from hexapod.config import LEG_NAMES


  def test_cradle_grips_every_coxa_servo():
      assert body_top.cradle_problems() == []
      assert all(len(body_top.cradle_ribs(n)) >= 2 for n in LEG_NAMES)   # opposed, on the housing's flat faces


  def test_cradle_keeps_the_body_checks():
      rows = {r.name: r for r in checks.body_checks() + checks.fit_checks()}
      assert all(r.ok for r in rows.values() if r.hard), [r.name for r in rows.values() if r.hard and not r.ok]
  ```

- [ ] **Step 2: Run them to see them fail.** Run: `python -m pytest tests/cad/test_body.py -q`. Expected: the new
  tests FAIL.

- [ ] **Step 3: Implement the cradle**, within spec §7.4: a ring on `body_top`'s underside round each coxa servo's
  output end, with ribs on the housing's flat faces. It prints with the plate: the ribs run along the servo's
  insertion direction, with their lead-ins toward the servo.

- [ ] **Step 4: Run them to see them pass.** Run: `python -m pytest tests/cad/test_body.py tests/cad/test_assembly.py -q`.
  Expected: all pass.

- [ ] **Step 5: Commit**

  ```bash
  git add cad tests
  git commit -m "feat(body): crush-rib cradle round each coxa servo's output end (R48)"
  ```

### Task 10: The belly plate (decision gate first)

**Files:**
- Create: `cad/parts/belly_plate.py`, `tests/cad/test_belly_plate.py`
- Modify: `cad/parts/femur.py` (its fixing features), `cad/parts/__init__.py`, `cad/leg.py`, `cad/stiffness.py` (the
  femur's sections include the plate), `cad/checks.py`, `cad/params.py`

**Interfaces:**
- Consumes: everything above.
- Produces:
  - `belly_plate.build() -> BuiltPart`: femur frame, `name="belly_plate"`, PETG, print class "link", flat on its outer
    face, ribs up.
  - `PART_COUNTS["belly_plate"] = 6`.
  - `leg._link_solids()["femur"]` gains ("belly_plate", solid).
  - `femur.link_solid() -> Part`: the femur ∪ the plate, fused, which the femur's sections cut.
  - `belly_plate.fixing_paths() -> list[Part]`: a driver's straight path from below each fixing, for Review Focus 1.
  - `belly_plate.ribs() -> list[crush_rib.Rib]`: on its top face at `KNEE_RIB_X`, opposing Task 7's.
  - `tibia.femur_end_overlaps` already reads the femur link's solids (Task 6), so the plate rides in the fold
    and knee-range sweeps once it is in `leg._link_solids()["femur"]`.
  - The row `PLATE_ROW = "belly plate: retention at LC3"`, reported: the box's shear flow and the neck's flange force
    against what the chosen fixing carries.
  - Params from spec §7.1:
    - `BELLY_PLATE_T = 3.0`;
    - `BELLY_PLATE_Z = -15.9`, its outer face;
    - `BELLY_PLATE_X = (81.0, 116.0)`;
    - the fixing's own constants.

- [ ] **Step 1: The gate. Put the fixing to the user.**
  1. Rerun Task 3's numbers command and note LC2 and the femur's neck peak, with and without the housing.
  2. Send the user this plan's "refines" item 2 (the measured room), plus these numbers and options:
     - **(a) Heat-set inserts.** Two M3 heat-set inserts in the arm at x ≈ 92–100 (7 mm of arm: about 1.5 mm round
       each insert, a new named thin-wall exception), and a hinge lip in a 1 mm groove along the plate wall's inner
       face (x 84–106). The neck can't be anchored past the plug window: the axle nut channel fills the arm from
       x 117. BOM: 2 inserts and 2 screws per leg.
     - **(b) No belly plate.** Rely on the gripped housing (Task 7). LC2 is as Step 1 measures, and the neck stays as
       today (it passes LC2 at ×1.04 and LC3 at ×1.12 on today's figures).
     - **(c) A snap-in plate, no fasteners.** Tongues in stopped grooves on both walls, x-locked by the groove ends.
       It closes the box, but the groove ends can't carry the neck's flange force (about 70 MPa at LC3 on a
       1 × 1.5 mm tongue end).

     Recommend the one the numbers favour.
  3. Write the user's choice into this task as its Step 2 onward. Write the decision into the decisions doc draft
     (Task 11).
  4. Don't start Step 2 without the user's answer.

  **The user's decision (2026-12-04): (a), heat-set inserts plus a hinge lip.** Step 1's numbers, on e02e05a:
  - LC2 sideways: 7.41 / 6.81 mm without the housing, 1.61 / 1.71 with it.
  - The femur's peak is at the neck (s 110.2) in every case, with or without the housing: LC2 12.59 / 13.96 MPa of
    15.67 (×1.24 / ×1.12), LC3 31.22 / 30.55 MPa of 31.33 (×1.00 / ×1.03).
  - No fixing can anchor the plate past x 110.5, so the neck's margin is unchanged under every option. It is raised
    with the user separately.
  - Without a plate nothing opposes Task 7's top ribs from below. So (b)'s 1.61 / 1.71 counts a grip that only a
    plate gives.

  Steps 2 to 6 build (a): two M3 heat-set inserts in the arm at x ≈ 92–100 and a hinge lip in a 1 mm groove along the
  plate wall's inner face (x 84–106). The thin wall round each insert is a new named exception. The BOM gains 2
  inserts and 2 screws per leg.

- [ ] **Step 2: Write the failing tests.** These hold for (a) and (c). For (b) there is no plate to test. Task 7's
  `test_lc2_with_the_housing_beats_today` already pins the gain, and the LC2 sideways row stays a reported miss
  (spec §11: about 4 mm without the plate). Go straight to Task 11.

  ```python
  # tests/cad/test_belly_plate.py
  import pytest
  from build123d import Vector

  from cad import checks, leg, mass_report, paths, stiffness, vendor_parts
  from cad import params as P
  from cad.part import first_layer_area, overhangs
  from cad.parts import belly_plate, crush_rib, femur as femur_mod, tibia as tibia_mod


  def test_plate_sits_under_the_servo_inside_the_flank_strip():
      bb = belly_plate.build().solid.bounding_box()
      assert bb.min.Z == pytest.approx(P.BELLY_PLATE_Z, abs=0.05) and bb.min.Z >= -P.FEMUR_HALF_H
      assert P.BELLY_PLATE_X[0] - 0.01 <= bb.min.X and bb.max.X <= P.BELLY_PLATE_X[1] + 0.01


  def test_plate_keeps_the_knee_end_clear():
      solid = femur_mod.link_solid()
      assert all(solid.is_inside(p.point) == p.inside for p in femur_mod.knee_cavity_probes())


  def test_plate_fits_with_the_servo_and_the_tibia():
      servo = vendor_parts.load("sts3215").solid.moved(femur_mod.build().datums["tibia_servo"])
      assert paths.hits(belly_plate.build().solid, servo) == pytest.approx(
          sum(crush_rib.designed_crush(r) for r in belly_plate.ribs()), rel=0.1)
      assert tibia_mod.femur_end_overlaps(P.TIBIA_FOLD_DEG) == []


  def test_plate_rides_with_the_femur():                                # Review Focus 3
      assert [label for label, _ in leg.link_solids()["femur"]][-1] == "belly_plate"


  def test_plate_fixings_reachable_with_the_tibia_on():                  # Review Focus 1
      ok = [any(paths.hits(path, tibia_mod.knee_posed(tibia_mod.link_solid(), k)) < P.CLEAR_VOL
                for k in range(int(P.KNEE_RANGE_DEG[0]), int(P.KNEE_RANGE_DEG[1]) + 1, 10))
            for path in belly_plate.fixing_paths()]
      assert ok and all(ok)


  def test_plate_prints_flat_and_is_light():
      part = belly_plate.build()
      assert first_layer_area(part) >= P.PRINT_FIRST_LAYER_MIN and overhangs(part) == []
      assert mass_report.part_mass_g("belly_plate") <= 6.0               # spec 7.1: about 4 g


  def test_lc2_target_with_the_housing():
      lat = {r.case.stance: r.lateral_mm for r in stiffness.case_results(True) if r.case.kind == "LC2"}
      assert max(lat.values()) <= P.LATERAL_DEFLECTION_TARGET           # spec 8: 1.41 / 1.48


  def test_lc2_without_the_housing_beats_today():                        # Review Focus 2
      lat = {r.case.stance: r.lateral_mm for r in stiffness.case_results(False) if r.case.kind == "LC2"}
      assert lat["walk"] < 6.07 and lat["low"] < 5.38                    # spec 8: 3.85 / 3.63
  ```

- [ ] **Step 3: Run them to see them fail.** Run: `python -m pytest tests/cad/test_belly_plate.py -q`. Expected:
  FAIL (no `cad.parts.belly_plate`).

- [ ] **Step 4: Implement the chosen fixing**, the plate, the femur's mating features, the registry, the link solid,
  the section fusion and the row.
  - The plate covers only the cavity's width where the hub slot is (x ≥ 107.5), so the tibia's hub path stays clear.
  - Its outside edges get the femur's edge treatment.

- [ ] **Step 5: Run them to see them pass, then everything that sees the femur**

  Run: `python -m pytest tests/cad/test_belly_plate.py tests/cad/test_femur.py tests/cad/test_tibia.py tests/cad/test_leg.py tests/cad/test_stiffness.py tests/cad/test_build.py -q`.
  Expected: all pass.

- [ ] **Step 6: Commit**

  ```bash
  git add cad tests
  git commit -m "feat(femur): belly plate closes the knee box (R48's locating floor)"
  ```

### Task 11: Docs, BOM, mass file and the full build

**Files:**
- Modify:
  - `cad/README.md`;
  - `docs/superpowers/specs/2026-11-26-hexapod-cad-decisions.md`;
  - `cad/out/mass_properties.json`, via the build;
  - `cad/params.py`, comments only if the build says so.

- [ ] **Step 1: Run the full build in the background**

  Run: `python -m cad.build` (about 5 min). Expected:
  - every hard row PASS;
  - the mass file "rewritten … (params.py changed …)";
  - STEPs for `tibia_shank_x6` and `belly_plate_x6` (unless the gate chose (b)).

  The reported rows to read are:
  - LC2 sideways: ≤ 2 mm with the housing, about 3.6–3.9 without;
  - the adjacent-leg margin (spec §13: if it fails, `TIBIA_LEAN` is the knob, and that change comes back to the
    user);
  - support-free.

- [ ] **Step 2: Run the whole suite.** Run: `python -m pytest -q`. Expected: all pass. The sim tests read the new
  mass file.

- [ ] **Step 3: Update `cad/README.md`**
  - **Remove** R48's "before you print the legs" note.
  - **One leg:**
    - before the knee step, bolt the shank into the yoke: the key in its pocket, two M3 along the axis, nyloc nuts or
      threadlocker on the screw;
    - after the tibia, fit the belly plate as the gate chose;
    - add the first-hour re-check of both, and print one shank first to check the lattice's bridges (spec §13).
  - **Strength and stiffness:** the three load cases and their numbers from the build, and the housing in torsion
    with its fallback figure. R43's neck paragraph is replaced by what the gate chose.
  - **Thin walls on purpose:** the crush ribs, and any insert walls.
  - **The BOM** regenerates from the parts (`build.write_bom`). Check that the M3 and nut counts rose by the joint's
    and the fixing's, × 6, and that the washer line reads 12.

- [ ] **Step 4: Update the decisions doc.** New R-numbers from R51, each in the doc's own format:
  - the load cases and allowables;
  - the two-piece tibia and its butt joint;
  - the belly plate's fixing, as decided at the gate;
  - the spigot hull and the cap socket;
  - the housing counted in torsion.

  Then mark R43 superseded and R48 closed, each with a link to its new entry. Record Task 3's baseline numbers and
  the build's new ones side by side.

- [ ] **Step 5: Commit**

  ```bash
  git add cad/README.md cad/out/mass_properties.json docs/superpowers/specs/2026-11-26-hexapod-cad-decisions.md cad/params.py
  git commit -m "docs: leg redesign in the README, BOM and decisions; mass file refreshed"
  ```

- [ ] **Step 6: Stop.** Merging, pushing or a PR waits for the user (superpowers:finishing-a-development-branch).

## Follow-ups (not in this plan)

- **Body option B (from the body redesign session):**
  - slim the plates' hip lobes to collars only (about r 22), for a 249 × 224 outline and about 70 g less;
  - the coxa lead's slack loop then rides on the coxa bracket, not between the plates;
  - it needs a lead carrier on the bracket designed with the slack loop (`COXA_LOOP_R`, `COXA_LOOP_DEG`).
- **The STS3250's measurements** gate the final hip box, the bracket's windows and its ribs (R48 as before).
- **The `sim-cad-looks` worktree** picks up the yoke and shank as two meshes on the tibia body when it rebases.
- **A sideways push test on the first printed leg** (a luggage scale at the foot, a dial gauge) to confirm the 2 mm
  (spec §13).
