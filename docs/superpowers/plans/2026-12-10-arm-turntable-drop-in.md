# Arm pan turntable: the drop-in unit — Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** The arm's weight and tipping go through two 6808 bearings into the arm pad. The pan STS3215, hanging under the
plate, only turns the arm, through a coupling with no play. The servo lifts out from above as one unit. Every arm check
still passes at today's stow and pick poses.

**Architecture:**
- **`cad/turntable.py`** (new) owns the unit. It holds:
  - the layout: where the servo hangs, the bearings, the hub, the flange bolts and the pad's window;
  - where every part of the unit sits;
  - the loads and the unit's checks;
  - the shoulder link's inertial;
  - `python -m cad.turntable`, which writes the STLs of the parts that turn.
- **`cad/pan_coupling.py`** (new) is the coupling's calculation: twist, sideways push, axial push and stress, in the
  style of `cad/stiffness.py`. It decides the coupling's sizes.
- **The printed parts are `cad/parts/arm_pan_*.py` modules.** Each is built in the **arm frame**: the origin at the pan
  output `arm.pan_output()` = torso (90, 0, 91.35), with the torso's axes.
  - `cad/parts/arm_shoulder_bracket.py` cuts the stock `Rotation_Pitch_SO101` STEP at arm z −4 and fuses a flange
    under it. It is built in that STEP's mesh frame, as the twin-jaw parts are.
- **`cad.assembly.arm_base_parts()` keeps its name and returns the unit's fixed parts.** The mass report, URDF, sim
  visuals and sim's `arm_base` body follow without renaming.
- **The shoulder link** (`cad/so101.py`):
  - its stock bracket mesh is swapped for the new one, and the hub's parts are added as visual meshes;
  - its inertial becomes a measured `SHOULDER_INERTIAL`.

**Tech Stack:** Python 3.13, build123d 0.13, OCP, numpy, MuJoCo 4.0.1, pytest. `cad/params.py` stays stdlib-only.

**Spec:** `docs/superpowers/specs/2026-12-10-arm-turntable-drop-in-design.md` (4bd1174). The section numbers (§)
below are the spec's. It builds on the 2026-12-02 draft `docs/superpowers/specs/2026-12-02-arm-turntable-design.md`
(T1–T10).

**One change to the spec, approved by the user on 2026-12-11 (the spec now says 10 N).** Writing this plan found that the coupling's room is smaller than the
spec assumed:
- **Why the servo can't sit lower:** its plugs and lead bends hang under it. With them 1 mm off the floor, its top is
  at z 37.8 and the horn face at 39.5.
- **What that leaves:** from the horn face to the hub's bottom is 12.85 mm, and inside the hub's bore 39.85 mm tall at
  radius 16.
- **What the sizing script found:**
  - A **jaw coupling** fails the sideways limit (about 90 N).
  - An **Oldham** needs a 24 mm contact radius to stay under 20 N, which doesn't fit.
  - **Two discs below the hub** don't fit.
  - **Two discs nested in the hub's bore** meet the twist, sideways and stall limits but push about 6.6 N axially at
    ±0.5 mm, against the spec's 5 N.
- **This plan sets `TT_COUPLING_FLOAT_N` to 10.0, not 5.0.** That is still no tipping on the servo; today it carries the
  arm's weight, about 7 N, plus all the tipping.
- **The servo slides off its horn's spline for a swap** (§5.3, step 3). The horn's centre screw is left out, and the
  horn stays bolted to the coupling.

If the user declines, Task 2 stops and the plan is revised.

## Global Constraints

- **Where to work:**
  - Only in `C:\Users\CIA\Documents\ai-hexapod-project\.superpowers\worktrees\arm-turntable`, on branch `arm-turntable`,
    with absolute paths.
  - Never check out `main` in the main checkout.
- **Values that stay put:**
  - `ARM_BASE_PAN_Z` stays 54.2 and `ARM_PAN_RANGE_DEG` stays 104.
  - The pan output stays at torso (90, 0, 91.35).
  - `ARM_STOW_DEG`, the pick targets and the pick zone are unchanged.
- **Never relax:**
  - the pick zone, `ARM_ITEM_MASS_G`, D5, the torque caps, the stow caps or the stow rules;
  - `BODY_FLOOR`;
  - the body stiffness baselines (`BODY_BASELINE_*`);
  - a hard row turned reported.
- **Materials:** M3 screws and nuts only; the exceptions are the servo case screws and the stock holder's own screws.
  PETG for the arm's parts at print class `"link"`, ASA for the body. No TPU in this coupling.
- **Fits:**
  - bearing seats `FIT_PRESS`, sliding fits `FIT_SLIP`, squeezed fits `FIT_CRUSH`;
  - `SERVO_CLEAR` round the servo;
  - `MIN_WALL`, the P1P's 250 mm bed, and the print rules (overhangs, teardrops, nut walls).
- **params.py:**
  - Every dimension is named in `cad/params.py`, which stays stdlib-only and hashed.
  - A measured value says "measured (cad.x.fn)" in its comment, and a test asserts it equals `fn()`, as
    `TWIN_INERTIALS` and `test_rest_inertial_is_params` do.
- **`cad/out/mass_properties.json`** is refreshed and committed in every commit that changes `params.py`. Refresh it
  with:
  `python -c "from pathlib import Path; from cad import mass_report; from hexapod.cad_props import MASS_PROPS_PATH; mass_report.write(MASS_PROPS_PATH, Path('cad/out/mass_report.md'))"`.
- **A fresh clone without the vendor STEPs** still builds `build_all()`, and its tests pass or skip with the fetch
  message.
- **The new rows' names** follow `cad/checks.py`'s `*_ROW` constants.
- **Never commit:**
  - generated STLs, STEPs, renders or videos;
  - anything under `cad/vendor/` but what is tracked today;
  - `cad/bambu_project.3mf`, `print_tests/`, `reminder notes.txt`, or the untracked 2026-12-06 turntable spec.
- **Staging and stashing:** stage by explicit path, never `git add -A` or `.`. Never a bare `git stash`.
- **Commit messages:** conventional (`feat(arm): …`), with no `Co-Authored-By` and no "Generated with" line.
- **The BOM block** in `cad/README.md` (`<!-- BOM:START -->` … `<!-- BOM:END -->`) is written by `python -m cad.build`.
  Never hand-edit it.
- **No downloads.** The 6808 is modelled from 40 × 52 × 7.

**The coupling's limits** (§5.5, with the one change above):

| Param | Value |
|---|---|
| `TT_COUPLING_TWIST_DEG` | 0.25 |
| `TT_COUPLING_SIDE_N` | 20.0 |
| `TT_COUPLING_OFFSET` | 0.3 |
| `TT_COUPLING_FLOAT` | 0.5 |
| `TT_COUPLING_FLOAT_N` | 10.0 (was 5.0; the user approved 10 on 2026-12-11) |

The sustained torque is 0.33 × 2.94 = 0.9702 N·m (`hexapod.config.STS3215`).

## Review Focus

1. **The arm blocked mid-pan.** The servo's full stall, 2.94 N·m, goes through the coupling's flexure links. They must
   stay under `PETG_YIELD_MPA`, and the cyclic bending from the offset under `PETG_YIELD_MPA / FATIGUE_FACTOR`.
   Pinned by Task 2's `test_coupling_survives_the_stall`.
2. **The plugs and lead bends under the hanging servo** (`BUS_PLUG`, an estimate), near the bottom plate, the fuse and
   the front bosses. They must clear every body solid by `TT_NOSE_CLEAR` and stay above `BODY_FLOOR`. Pinned by
   Task 7's `test_nose_clears_the_body`.
3. **A fresh clone without the STEPs.** The new bracket and the shoulder's inertial need `Rotation_Pitch_SO101.step`,
   but `build_all()` and so101.links() must not. Pinned by Task 5's `test_build_all_needs_no_steps`.
4. **Swapping the servo with the arm on.** Every flange bolt must be reachable from above at some pan angle in range.
   Pinned by Task 7's `test_flange_bolts_reachable`.
5. **The parts that turn inside the unit.** The hub, clamp ring, coupling and inner rings, revolved a full turn, must
   clear the housing, carrier, servo and outer rings by `TT_RUN_CLEAR`, but at their designed contacts. Pinned by
   Task 4's `test_turning_parts_clear_the_fixed`.

---

### Task 1: Vendor files, the stack's params and the layout

**Files:**
- Modify: `cad/params.py` (`VENDOR` at line ~304; the new `TT_*` and `BEARING_*` params after `BODY_FLOOR_TOP_Z`,
  line ~1657, which `TT_SERVO_TOP_Z` needs; the comments of `ARM_BASE_PAN_Z` and `ARM_PAN_RANGE_DEG` at line ~992)
- Create: `cad/turntable.py`
- Create: `tests/cad/test_turntable.py`

**Interfaces:**
- Produces (params):
  - `BEARING_6808 = (40.0, 52.0, 7.0)`: bore, OD and width.
  - `BEARING_6808_MASS_G = 25.0`: an estimate, a typical 6808's; unverified.
  - `BEARING_6808_C0_N = 3450.0`: the static rating. SKF 61808's catalogue value, standing in for the AXK listing;
    unverified.
  - `BEARING_6808_RING_D = 46.0`: where the model splits the inner ring from the outer.
  - `VENDOR["6808"] = VendorSpec("", (52.0, 52.0, 7.0), BEARING_6808_MASS_G, _NO_ALIGN, "AXK 6808-2RS listing 40 x 52 x 7; mass a typical 6808's; unverified")`
  - `TT_BEARING_GAP = 10.0`: the user's 10–20; the least, to leave the coupling the most height.
  - `TT_FLANGE_T = 5.0`
  - `TT_BRACKET_CUT_Z = -4.0`: in the arm frame.
  - `TT_HUB_LIP_T = MIN_WALL`
  - `TT_CLAMP_T = MIN_WALL`
  - `TT_SERVO_YAW_DEG = 5.0`
  - `TT_NOSE_CLEAR = 1.0`
  - `TT_RUN_CLEAR = 1.0`
  - Derived, in torso z:

    | Param | Formula | Value |
    |---|---|---|
    | `TT_HUB_TOP_Z` | `BODY_TOP_Z + ARM_BASE_PAN_Z + TT_BRACKET_CUT_Z - TT_FLANGE_T` | 82.35 |
    | `TT_BEARING_Z` | lower and upper bottoms: `(TT_HUB_TOP_Z - TT_HUB_LIP_T - 2*w - TT_BEARING_GAP, TT_HUB_TOP_Z - TT_HUB_LIP_T - w)`, w the width | (55.35, 72.35) |
    | `TT_HUB_BOTTOM_Z` | `TT_BEARING_Z[0] - TT_CLAMP_T` | 52.35 |
    | `TT_SERVO_TOP_Z` | `ceil((BODY_FLOOR_TOP_Z + TT_NOSE_CLEAR - STS3215_GEOM.cable_exit[2] + BUS_PLUG[2] + BUS_LEAD_BEND_R + BUS_LEAD[1] / 2) * 10) / 10` | 37.8 |
    | `TT_HORN_Z` | `TT_SERVO_TOP_Z + STS3215_GEOM.horn_h` | 39.5 |

  - The comments of `ARM_BASE_PAN_Z` and `ARM_PAN_RANGE_DEG` change from "measured (...)" to "a design value: kept from
    the stock base's measurement so the arm's poses hold (turntable spec §5.9)".
- Produces (`cad/turntable.py`):
  - `servo_location() -> Location`: the pan STS3215's VENDOR `"sts3215"` frame in the torso.
    - That frame has its origin on the output axis at the housing top, +z out of the shaft and +x to the far end.
    - The output axis is at (`ARM_PAD_X`, 0) with +z up and the housing top at `TT_SERVO_TOP_Z`.
    - The far end points back (−x), turned `TT_SERVO_YAW_DEG` about the pan axis toward +y.
  - `servo_footprint() -> list[tuple[float, float]]`: the bare housing's outline in torso xy. It is the bounding box of
    `vendor_parts.load("sts3215").solid` in the servo frame (the STEP's, or the datasheet box without it), turned by
    `servo_location()`.
  - `bearing_rings() -> tuple[Shape, Shape]`: the inner ring (Ø40 to Ø`BEARING_6808_RING_D`) and the outer ring
    (Ø`BEARING_6808_RING_D` to Ø52). Each is `BEARING_6808[2]` tall, on the z axis, with its bottom at z 0.
  - `bearing_locations() -> tuple[Location, Location]`: (lower, upper) in the torso, at (`ARM_PAD_X`, 0,
    `TT_BEARING_Z[i]`).
  - `class Room(NamedTuple)`: `z0: float, z1: float, r: float` (torso z, radius from the pan axis).
  - `coupling_room() -> Room`: `Room(TT_HORN_Z, TT_HUB_TOP_Z - TT_HUB_LIP_T, BEARING_6808[0] / 2 - MIN_WALL - TT_RUN_CLEAR)`
    = (39.5, 79.35, 16.0).
  - `ARM_FRAME`: the docstring names the arm frame. Parts built in it are placed in the torso by `arm.pan_output()`.

- [ ] **Step 1: Copy the gitignored vendor files from the main checkout into the worktree**

These are local copies, not downloads:
- `cad/vendor/STS3215_03a.step`
- `cad/vendor/gemini_336.step`
- `cad/vendor/so101/step/`
- `cad/vendor/so101/assets/`
- `cad/vendor/finray/`

Copy each from `C:\Users\CIA\Documents\ai-hexapod-project\` to the same path in the worktree.

Run: `git -C C:/Users/CIA/Documents/ai-hexapod-project/.superpowers/worktrees/arm-turntable status --porcelain`
Expected: empty. They are all ignored.

- [ ] **Step 2: Record the baseline rows**

Run, in the background, about 20 min: `python -m cad.build > cad/out/baseline_build.txt 2>&1`. `cad/out` is ignored.
Expected: the build finishes. Its row table is what Task 10 compares against.

- [ ] **Step 3: Write the failing tests** in `tests/cad/test_turntable.py`

```python
def test_stack():
    """§5.1: the hub's top face is a flange under arm z TT_BRACKET_CUT_Z; the bearings TT_BEARING_GAP apart under the
    hub's lip; the housing's top (the upper seat's) clears the flange by ARM_SWEEP_CLEAR."""
    assert P.TT_HUB_TOP_Z == pytest.approx(82.35)
    assert P.TT_BEARING_Z == pytest.approx((55.35, 72.35))
    assert P.TT_BEARING_Z[1] - (P.TT_BEARING_Z[0] + P.BEARING_6808[2]) == pytest.approx(P.TT_BEARING_GAP)
    assert P.TT_BEARING_Z[1] + P.BEARING_6808[2] <= P.TT_HUB_TOP_Z - P.ARM_SWEEP_CLEAR
    assert 10.0 <= P.TT_BEARING_GAP <= 20.0

def test_servo_hangs_on_the_pan_axis():
    loc = turntable.servo_location()
    o, z = loc.position, loc.to_axis().direction  # the output and +z
    assert (o.X, o.Y, o.Z) == pytest.approx((P.ARM_PAD_X, 0.0, P.TT_SERVO_TOP_Z))
    assert (z.X, z.Y, z.Z) == pytest.approx((0, 0, 1))
    far = (loc * Location((40, 0, 0))).position
    assert far.X < P.ARM_PAD_X and far.Y > 0          # points back, turned toward +y
    assert math.degrees(math.atan2(far.Y, P.ARM_PAD_X - far.X)) == pytest.approx(P.TT_SERVO_YAW_DEG)

def test_servo_top_leaves_its_plugs_off_the_floor():
    lowest = P.TT_SERVO_TOP_Z + P.STS3215_GEOM.cable_exit[2] - P.BUS_PLUG[2] - P.BUS_LEAD_BEND_R - P.BUS_LEAD[1] / 2
    assert lowest >= P.BODY_FLOOR_TOP_Z + P.TT_NOSE_CLEAR - 1e-9
    assert lowest < P.BODY_FLOOR_TOP_Z + P.TT_NOSE_CLEAR + 0.1

def test_bearing_rings():
    inner, outer = turntable.bearing_rings()
    d, D, w = P.BEARING_6808
    assert inner.volume + outer.volume == pytest.approx(math.pi / 4 * (D**2 - d**2) * w, rel=1e-6)
    assert outer.bounding_box().max.Z == pytest.approx(w)

def test_coupling_room():
    assert turntable.coupling_room() == pytest.approx((39.5, 79.35, 16.0))
```

- [ ] **Step 4: Run them to check they fail**

Run: `python -m pytest -q -p no:cacheprovider tests/cad/test_turntable.py`
Expected: FAIL. The params and `cad.turntable` don't exist yet.

- [ ] **Step 5: Add the params and write `cad/turntable.py`'s layout functions** as the Interfaces say

The module docstring states the arm frame, the stack and what each later section will hold, as `cad/arm.py`'s does.

- [ ] **Step 6: Run the tests, then refresh the mass file**

Run: `python -m pytest -q -p no:cacheprovider tests/cad/test_turntable.py`
Expected: PASS. Then run the refresh one-liner from Global Constraints.

- [ ] **Step 7: Commit**

```bash
git add cad/params.py cad/turntable.py tests/cad/test_turntable.py cad/out/mass_properties.json
git commit -m "feat(arm): the turntable's stack and layout (bearings, hub, servo under the pad)"
```

---

### Task 2: The coupling's calculation and its sizes

**Files:**
- Create: `cad/pan_coupling.py`
- Create: `tests/cad/test_pan_coupling.py`
- Modify: `cad/params.py` (the coupling's limits and `TT_DISCS`)

**Interfaces:**
- Consumes: `turntable.coupling_room() -> Room`.
- Produces:
  - **Params:**
    - the limits in Global Constraints;
    - `TT_DISC_BOSS_D = M3_HEAD_D + 1.0`;
    - `TT_DISCS = (R, b, t, L)`, measured by `pan_coupling.discs_search()`.
  - `sustained_nm() -> float` (0.9702) and `stall_nm() -> float` (2.94), from `hexapod.config.STS3215`.
  - `class Discs(NamedTuple)`: `R, b, t, L: float`, all mm:
    - `R`: the bolt circle radius;
    - `b`: a link's width, in the disc's plane;
    - `t`: its thickness;
    - `L`: the spacer's length, between the discs' mid-planes.
  - `class Result(NamedTuple)`: `twist_deg, side_n, float_n, stall_mpa, fatigue_mpa: float`.
  - `link_length(d: Discs) -> float`: `d.R * sqrt(2) - P.TT_DISC_BOSS_D`.
  - `discs(d: Discs) -> Result`.
  - `problems(r: Result) -> list[str]`: one line per broken limit, naming it and both numbers.
  - `room_problems(d: Discs) -> list[str]`:
    - `R + TT_DISC_BOSS_D / 2 <= room.r`;
    - `L + 2 * (M3_HEAD_H + t + M3_NUT_H) <= room.z1 - room.z0`;
    - `b <= link_length(d)`, so the links stay beams.
  - `discs_search() -> Discs`: on a grid of
    - R from 8.0 in 0.25 mm steps;
    - b from 2.0 in 0.5 mm steps;
    - t from 0.6 to 1.2 in `PRINT_LAYER_H` steps;
    - L from 5 in whole mm;
    each up to what `room_problems` allows.
    It returns the one with no `problems` and no `room_problems` and the least `float_n`. Ties go to the least `side_n`,
    so the longest spacer, for margin. ValueError if none. The sizing script found R 12.75, b 11, t 0.8 at 6.6 N, with
    the twist just under its limit.
  - `design() -> Result`: `discs(Discs(*P.TT_DISCS))`.
  - `oldham_min_contact_r() -> float` and `jaw_side_n(r_m: float) -> float`: why the other two forms lost, reported in
    the decisions doc.

**The form (decided here, from the spec's candidates):** two flat PETG flexure discs and a floating spacer, nested in
the hub's bore.
- Each disc has 4 bosses on radius R, joined by 4 straight links. Opposite bosses bolt to the same side.
- The lower disc runs from a horn adapter to the spacer, the upper from the spacer to the hub's web.

**The method (the spec leaves it to the builder; this is it).** Take E = `PETG_E`, `T = sustained_nm() * 1000` and
`Tst = stall_nm() * 1000` (both N·mm), δ = `TT_COUPLING_OFFSET`, and l = `link_length(d)`.

```
k_a = E*b*t/l                       # a link along its length
k_b = E*b*t**3/l**3                 # a link out of plane, fixed-guided
twist_deg = degrees(2*T / (2*k_a*R**2))        # two discs in series, each 2*k_a*R^2
side_n    = 2*(4*k_b*R**2) * δ / L**2          # each disc tilts δ/L; the spacer's couple
float_n   = 2*k_b * TT_COUPLING_FLOAT          # two discs in series, each 4*k_b
w         = R*δ/L                              # a link's out-of-plane bend at the offset
fatigue_mpa = 3*E*t*w/l**2
stall_mpa   = Tst/(sqrt(2)*R)/(b*t) + fatigue_mpa   # the tension links alone at the stall
oldham_min_contact_r = 2*PETG_FRICTION*T / TT_COUPLING_SIDE_N   # preload >= T/(2r), friction 4*mu*preload
jaw_side_n(r_m)      = (T / radians(TT_COUPLING_TWIST_DEG)) * δ / (3*r_m**2)   # TPU legs: shear G = E/3
```

Limits: `stall_mpa <= PETG_YIELD_MPA` and `fatigue_mpa <= PETG_YIELD_MPA / FATIGUE_FACTOR`, besides the four in Global
Constraints.

- [ ] **Step 1: Write the failing tests** in `tests/cad/test_pan_coupling.py`

```python
def test_limits_are_the_specs():
    assert (P.TT_COUPLING_TWIST_DEG, P.TT_COUPLING_SIDE_N, P.TT_COUPLING_OFFSET, P.TT_COUPLING_FLOAT) == (0.25, 20.0, 0.3, 0.5)
    assert P.TT_COUPLING_FLOAT_N == 10.0          # was 5.0; the user approved 10 N (2026-12-11)
    assert pan_coupling.sustained_nm() == pytest.approx(0.9702)

def test_discs_model_by_hand():
    r = pan_coupling.discs(pan_coupling.Discs(R=18, b=10, t=1, L=15))   # l = 18.96 with TT_DISC_BOSS_D 6.5
    assert r.twist_deg == pytest.approx(0.181, abs=0.002)
    assert r.side_n == pytest.approx(9.1, abs=0.1)
    assert r.float_n == pytest.approx(2.6, abs=0.1)
    assert r.fatigue_mpa == pytest.approx(5.4, abs=0.1)
    assert r.stall_mpa == pytest.approx(17.0, abs=0.2)

def test_design_meets_every_limit():
    assert pan_coupling.problems(pan_coupling.design()) == []

def test_coupling_survives_the_stall():                       # Review Focus 1
    r = pan_coupling.design()
    assert r.stall_mpa <= P.PETG_YIELD_MPA
    assert r.fatigue_mpa <= P.PETG_YIELD_MPA / P.FATIGUE_FACTOR

def test_discs_fit_the_room():
    assert pan_coupling.room_problems(pan_coupling.Discs(*P.TT_DISCS)) == []

def test_discs_are_the_searchs():
    assert tuple(pan_coupling.discs_search()) == pytest.approx(P.TT_DISCS)

def test_the_other_forms_lose():
    room = turntable.coupling_room()
    # its tongues' contacts plus a wall pass the seat's bore, less the running clearance (24.3 + 3 > 25)
    assert pan_coupling.oldham_min_contact_r() + P.MIN_WALL > P.BEARING_6808[1] / 2 - P.TT_RUN_CLEAR
    assert pan_coupling.jaw_side_n(room.r) > P.TT_COUPLING_SIDE_N
```

- [ ] **Step 2: Run them to check they fail**

Run: `python -m pytest -q -p no:cacheprovider tests/cad/test_pan_coupling.py`
Expected: FAIL. `cad.pan_coupling` doesn't exist.

- [ ] **Step 3: Write `cad/pan_coupling.py`** as the Interfaces and the method say

- [ ] **Step 4: Run `python -c "from cad import pan_coupling as c; print(c.discs_search())"` and set `TT_DISCS`**

**Gate.** If it raises ValueError (no size meets every limit in the room), **stop the plan.** Report the closest
`Result` and which limit it breaks to the controller, which asks the user. Do not loosen a limit.

- [ ] **Step 5: Run the tests, then refresh the mass file**

Run: `python -m pytest -q -p no:cacheprovider tests/cad/test_pan_coupling.py`
Expected: PASS.

- [ ] **Step 6: Commit**

```bash
git add cad/params.py cad/pan_coupling.py tests/cad/test_pan_coupling.py cad/out/mass_properties.json
git commit -m "feat(arm): the pan coupling's calculation and its two-disc sizes"
```

---

### Task 3: The fixed parts: the housing and the servo's carrier

**Files:**
- Create: `cad/parts/arm_pan_housing.py`, `cad/parts/arm_pan_carrier.py`
- Modify: `cad/turntable.py` (the flange's bolts, the window, the lead's route), `cad/parts/__init__.py`
  (`PART_COUNTS`), `cad/params.py`
- Create: `tests/cad/test_turntable_parts.py`

**Interfaces:**
- Consumes: Task 1's layout. `cad.fasteners` (`screw_length`, `nut_slot`, `NutSlot`, `nut_wall_violations`).
  `cad.leg._plug_boxes`, `cad.leg._ribbon`. `cad.part` (`BuiltPart`, `fits_bed`, `overhangs`).
- Produces:
  - **`arm_pan_housing.build() -> BuiltPart`**: `"arm_pan_housing"`, PETG, `"link"`, in the arm frame.
    - The flange, `TT_HOUSING_FLANGE_T` thick (a new param: `M3_HEAD_H + MIN_WALL`, as the old base's was), sits on the
      pad's top face (torso z `BODY_TOP_Z`), with counterbored M3 heads at
      `turntable.flange_bolts()`. `screws` gives their lengths by `screw_length(flange + ARM_PAD_T)`; the nuts are the
      pad's.
    - Two outer-race seats at Ø52 with `FIT_PRESS`, applied as the leg's 623 seats apply it.
    - A ledge on the gap's side of each seat. The upper seat's top is at `TT_BEARING_Z[1] + w`.
    - Datums `"seat_lower"` and `"seat_upper"`: each outer race's bottom centre.
    - Within `ARM_KEEPOUT` in plan (x 50–130, |y| ≤ 40).
  - **`arm_pan_carrier.build() -> BuiltPart`**: `"arm_pan_carrier"`, PETG, `"link"`, in the arm frame.
    - It holds the servo by its four top case screws (`STS3215_GEOM.case_holes`, the supplied self-tappers, R13).
    - `SERVO_CLEAR` round the housing, walled where the room allows.
    - A `BUS_CABLE_W` channel from the plugs up past the housing's flange.
    - M3s up into nuts in the housing, from below.
    - Datum `"servo"` = `servo_location()` in the arm frame.
  - `turntable.flange_bolts() -> list[tuple[float, float]]`, torso xy:
    - at least 4;
    - each at least `MIN_WALL` plus a nut pocket's half-width outside `window()`;
    - inside `ARM_KEEPOUT`.
    The count and layout are the builder's (§8). Task 7 checks their load and their reach.
  - `turntable.flange_outline() -> list[tuple[float, float]]`: the flange's plan outline, in the torso.
  - `turntable.window() -> list[tuple[float, float]]`: the carrier's plan outline at the pad, offset by `FIT_SLIP`.
    It holds `servo_footprint()` offset by `SERVO_CLEAR`.
  - `turntable.lead_route(port: int) -> list[tuple[Vector, tuple[float, float, float]]]`, in torso coordinates, as
    `cad.leg._ribbon` takes them. It runs from the end of plug `port`'s bend (as `cad.arm._plug_exit` puts it, in the
    new servo frame), up the carrier's channel, to above the housing's flange.
  - `PART_COUNTS`: `"arm_pan_housing": 1, "arm_pan_carrier": 1`.

- [ ] **Step 1: Write the failing tests** in `tests/cad/test_turntable_parts.py`

```python
@pytest.mark.parametrize("name", ["arm_pan_housing", "arm_pan_carrier"])
def test_parts_print(name):
    p = build_all()[name]
    assert fits_bed(p) and not overhangs(p) and nut_wall_violations(p.solid, p.nut_pockets) == []
    assert p.material == "PETG" and p.print_class == "link"

def test_seats_press_the_outer_races():      # each seat's bore = 52 - FIT_PRESS, the race's ledge on the gap side
    ...  # assert the two bores' diameters and z spans from the housing's cylindrical faces; ledges between them

def test_unit_in_the_arm_keepout():
    for name in ("arm_pan_housing", "arm_pan_carrier"):
        bb = build_all()[name].solid.moved(arm.pan_output()).bounding_box()
        assert P.ARM_PAD_X - P.ARM_KEEPOUT[0] / 2 <= bb.min.X and bb.max.X <= P.ARM_PAD_X + P.ARM_KEEPOUT[0] / 2
        assert max(-bb.min.Y, bb.max.Y) <= P.ARM_KEEPOUT[1] / 2

def test_servo_in_its_carrier():             # SERVO_CLEAR all round, but at the case screws' bosses
    ...  # the servo's vendor solid at servo_location() vs the carrier: no overlap; gap >= SERVO_CLEAR - 1e-6 off the screw faces

def test_window_passes_the_servo():          # §5.3: straight down through it, SERVO_CLEAR all round
    win = Polygon(turntable.window()); foot = Polygon(turntable.servo_footprint())
    assert win.contains(foot.buffer(P.SERVO_CLEAR))   # use shapely if installed, else a point-in-polygon test on the offset outline

def test_flange_bolts_round_the_window():
    assert len(turntable.flange_bolts()) >= 4
    ...  # each bolt's distance to the window's outline >= MIN_WALL + M3_NUT_AF / 2

def test_lead_route_climbs_the_channel():
    for port in (0, 1):
        pts = [p for p, _ in turntable.lead_route(port)]
        assert pts[-1].Z > P.BODY_TOP_Z + P.TT_HOUSING_FLANGE_T  # out above the flange
        assert Polygon(turntable.window()).contains(Point(pts[0].X, pts[0].Y))
```

Each `...` is one assertion the comment states. Its body reads the solids with `build123d` faces and distances, as
`tests/cad/test_arm_base.py` does today.

- [ ] **Step 2: Run them to check they fail**

Run: `python -m pytest -q -p no:cacheprovider tests/cad/test_turntable_parts.py`
Expected: FAIL. The parts don't exist.

- [ ] **Step 3: Write the two parts and the four `turntable` functions, and add them to `PART_COUNTS`**

Name every new dimension in `params.py` under a `TT_` prefix, each with a one-line comment saying why.

- [ ] **Step 4: Run the tests, then refresh the mass file**

Run: `python -m pytest -q -p no:cacheprovider tests/cad/test_turntable_parts.py tests/cad/test_turntable.py`
Expected: PASS.

- [ ] **Step 5: Commit**

```bash
git add cad/parts/arm_pan_housing.py cad/parts/arm_pan_carrier.py cad/parts/__init__.py cad/turntable.py cad/params.py tests/cad/test_turntable_parts.py cad/out/mass_properties.json
git commit -m "feat(arm): the turntable's housing and servo carrier"
```

---

### Task 4: The turning parts: the hub, the clamp ring and the coupling

**Files:**
- Create: `cad/parts/arm_pan_hub.py`, `arm_pan_clamp.py`, `arm_pan_disc.py`, `arm_pan_spacer.py`,
  `arm_pan_horn_adapter.py`
- Modify: `cad/turntable.py`, `cad/parts/__init__.py`, `cad/params.py`
- Test: `tests/cad/test_turntable_parts.py`

**Interfaces:**
- Consumes: `P.TT_DISCS`, `pan_coupling.link_length`, `turntable.coupling_room()`, `turntable.bearing_locations()`.
- Produces. All parts are PETG at `"link"`, in the arm frame:
  - **`arm_pan_hub`**:
    - a tube through both inner races, seated with `FIT_PRESS`;
    - the lip (`TT_HUB_LIP_T`) over the upper inner race;
    - the top face at `TT_HUB_TOP_Z`, with the M3 holes on `turntable.hub_bolts()`;
    - a web inside its top for the upper disc's two bosses.
    - The bore leaves the coupling `coupling_room().r`.
  - **`arm_pan_clamp`**: a ring under the lower inner race, on M3s into the hub. The nut's place is the builder's,
    within `MIN_WALL` and the nut walls.
  - **`arm_pan_disc`** (printed ×2):
    - 4 bosses of Ø`TT_DISC_BOSS_D` on radius `TT_DISCS[0]`;
    - links `b` wide and `t` thick, of length `link_length`;
    - printed flat.
  - **`arm_pan_spacer`**: the two discs' mid-planes `TT_DISCS[3]` apart.
  - **`arm_pan_horn_adapter`**: bolted to the STS3215 horn's holes, with the lower disc's two driving bosses. The horn's
    centre screw is left out, so the servo slides off its spline.
  - `turntable.hub_bolts() -> list[tuple[float, float]]`: arm-frame xy, on a circle as large as the hub's top allows
    (§5.4).
  - `turntable.disc_locations() -> tuple[Location, Location]`: the lower and upper disc, in the arm frame.
  - `TURNING_PARTS = ("arm_pan_hub", "arm_pan_clamp", "arm_pan_spacer", "arm_pan_disc_upper")`: the shoulder
    link's.
  - `FIXED_COUPLING = ("arm_pan_horn_adapter", "arm_pan_disc_lower")`: the torso's (§5.11's servo half).
  - `turntable.part_solid(name: str) -> Shape`: each name above as placed in the arm frame. `"arm_pan_disc_upper"`
    and `"arm_pan_disc_lower"` are the disc at `disc_locations()`.
  - `turntable.running_gap_problems() -> list[str]`:
    - The turning side: the hub, the clamp ring, the spacer, both discs, the horn adapter and both inner rings, each
      revolved a full turn about the pan axis as `cad.twin_jaw.band_envelope` does.
    - The fixed side: the housing, the carrier, the servo's housing without its horn, and both outer rings.
    - Each pair must be `TT_RUN_CLEAR` or more apart, but the designed contacts: the inner rings with the hub and
      clamp, the outer rings with the housing, and the horn adapter with the horn.
  - `PART_COUNTS`: `"arm_pan_hub": 1, "arm_pan_clamp": 1, "arm_pan_disc": 2, "arm_pan_spacer": 1,
    "arm_pan_horn_adapter": 1`.

- [ ] **Step 1: Write the failing tests**, added to `tests/cad/test_turntable_parts.py`

```python
@pytest.mark.parametrize("name", ["arm_pan_hub", "arm_pan_clamp", "arm_pan_disc", "arm_pan_spacer", "arm_pan_horn_adapter"])
def test_turning_parts_print(name): ...   # as test_parts_print

def test_hub_seats_and_top():
    ...  # the two inner-race seats at 40 with FIT_PRESS, at TT_BEARING_Z; the top face at TT_HUB_TOP_Z (arm frame:
         # TT_HUB_TOP_Z - BODY_TOP_Z - ARM_BASE_PAN_Z); a hole at each hub_bolts() point

def test_disc_is_the_calculations():
    R, b, t, L = P.TT_DISCS
    ...  # measured on the disc's solid: thickness t across a link, link width b, bosses on radius R;
         # the disc_locations()' mid-planes L apart

def test_coupling_fits_the_room():
    room = turntable.coupling_room()
    for name in ("arm_pan_disc_lower", "arm_pan_spacer", "arm_pan_disc_upper", "arm_pan_horn_adapter"):
        bb = turntable.part_solid(name).moved(arm.pan_output()).bounding_box()
        assert room.z0 - 1e-6 <= bb.min.Z and bb.max.Z <= room.z1 + 1e-6

def test_turning_parts_clear_the_fixed():               # Review Focus 5
    assert turntable.running_gap_problems() == []
```

- [ ] **Step 2: Run them to check they fail**

Run: `python -m pytest -q -p no:cacheprovider tests/cad/test_turntable_parts.py`
Expected: the new tests FAIL.

- [ ] **Step 3: Write the five parts and the `turntable` functions, and add the parts to `PART_COUNTS`**

New dimensions go in `params.py` as `TT_*`.

- [ ] **Step 4: Run the tests, then refresh the mass file**

Run: `python -m pytest -q -p no:cacheprovider tests/cad/test_turntable_parts.py tests/cad/test_pan_coupling.py`
Expected: PASS.

- [ ] **Step 5: Commit**

```bash
git add cad/parts/arm_pan_hub.py cad/parts/arm_pan_clamp.py cad/parts/arm_pan_disc.py cad/parts/arm_pan_spacer.py cad/parts/arm_pan_horn_adapter.py cad/parts/__init__.py cad/turntable.py cad/params.py tests/cad/test_turntable_parts.py cad/out/mass_properties.json
git commit -m "feat(arm): the turntable's hub, clamp ring and two-disc coupling"
```

---

### Task 5: The new shoulder bracket, on the shoulder link

**Files:**
- Create: `cad/parts/arm_shoulder_bracket.py`, `tests/cad/test_arm_shoulder_bracket.py`
- Modify: `cad/so101.py`, `cad/arm.py` (`mesh_solid`, `_placements`), `cad/turntable.py` (`write_assets`, `main`),
  `cad/build.py` (`ARM_STEP_PARTS`), `tests/test_arm_model.py` if it lists the shoulder's meshes

**Interfaces:**
- Consumes:
  - `arm.step_solid("rotation_pitch_so101_v1")`, `arm.official_steps_missing()`;
  - `turntable.hub_bolts()`, `turntable.part_solid()`, `TURNING_PARTS`;
  - `twin_jaw.metres`, `urdf.VISUAL_TOL`.
- Produces:
  - **`arm_shoulder_bracket.build() -> BuiltPart`**: `"arm_shoulder_bracket"`, PETG, `"link"`, in
    `rotation_pitch_so101_v1`'s mesh frame.
    - The stock solid is kept above arm z `TT_BRACKET_CUT_Z`.
    - A flange is fused under it, from arm z `TT_BRACKET_CUT_Z - TT_FLANGE_T` up to the cut. Its outline covers the
      cut's section and `hub_bolts()`.
    - Holes at `hub_bolts()`, with nut pockets or counterbores (the builder's).
    - It raises `FileNotFoundError(arm.official_steps_missing())` without the STEPs.
    - To go between the frames, use `turntable.arm_to_mesh(mesh: str) -> Location` (new): the mesh's pose in the
      shoulder link, inverted, times the arm frame in that link. The arm frame in the link is
      `arm.link_locations(zeros)["shoulder"].inverse() * arm.pan_output()`.
  - **`so101.TURNTABLE_MESHES`** = `("arm_shoulder_bracket", *turntable.TURNING_PARTS)`, written as literals because
    so101 stays stdlib-only.
  - **`so101.turntable_meshes() -> tuple[Mesh, ...]`**: the official shoulder's meshes, with `rotation_pitch_so101_v1`
    swapped for `"arm_shoulder_bracket"` (`_swap_meshes`, no claws).
    - Then one visual-only entry (collision `False`) for each `TURNING_PARTS` name.
    - Each such entry is at the arm frame's pose in the shoulder link: pos (0, 0, 0), and the quaternion the
      conjugate of the shoulder body's own quat in the XML. The base is level, so the arm frame is the base's.
  - **`so101.links()`**: the shoulder's meshes are `turntable_meshes()`. Its inertial is unchanged until Task 8.
  - `so101.TURNTABLE_FETCH = "run python -m cad.turntable (it builds the shoulder bracket from the SO-101 STEPs)"`.
    `assets_present()` asks for these STLs too.
  - **`arm.mesh_solid(name)`**:
    - for `"arm_shoulder_bracket"`: `cad.parts.arm_shoulder_bracket.build().solid`;
    - for each `TURNING_PARTS` name: `turntable.part_solid(name)`.
    `_placements` counts them as solids.
  - **`turntable.write_assets() -> list[Path]` and `main()`** (`python -m cad.turntable`): write the STL of each
    `TURNTABLE_MESHES` name in metres into `so101.ASSETS_DIR`, as `twin_jaw.write_assets` does. Without the STEPs, print
    what's missing and return 1.
  - `build.ARM_STEP_PARTS` gains `"arm_shoulder_bracket": 1`.

- [ ] **Step 1: Write the failing tests** in `tests/cad/test_arm_shoulder_bracket.py`

```python
@needs_steps
def test_stock_interface_kept():                 # §5.6: every face above the cut is the stock bracket's
    stock = arm.step_solid("rotation_pitch_so101_v1"); new = arm_shoulder_bracket.build().solid
    above = _half_space_above(arm z TT_BRACKET_CUT_Z + 0.5, in the mesh frame via turntable.arm_to_mesh)
    assert (stock & above).volume == pytest.approx((new & above).volume, abs=1.0)
    assert ((stock & above) - new).volume < 1.0

@needs_steps
def test_flange_meets_the_hub():
    bb = arm_shoulder_bracket.build().solid.moved(turntable.arm_to_mesh("rotation_pitch_so101_v1").inverse()).bounding_box()
    assert bb.min.Z == pytest.approx(P.TT_BRACKET_CUT_Z - P.TT_FLANGE_T, abs=1e-6)   # nothing lower
    ...  # a hole through the flange at each hub_bolts() point

@needs_steps
def test_shoulder_link_carries_the_new_bracket():
    names = [m.name for m in next(l for l in so101.links() if l.name == "shoulder").meshes]
    assert "rotation_pitch_so101_v1" not in names and "arm_shoulder_bracket" in names
    assert all(n in names for n in turntable.TURNING_PARTS)

def test_build_all_needs_no_steps(tmp_path, monkeypatch):     # Review Focus 3
    monkeypatch.setattr(so101, "STEP_DIR", tmp_path)            # a clone without the STEPs
    assert arm.official_steps_missing() != ""
    assert "arm_shoulder_bracket" not in PART_COUNTS            # build_all() never asks for it
    assert set(build_all()) == set(PART_COUNTS)
    with pytest.raises(FileNotFoundError):
        arm_shoulder_bracket.build.__wrapped__()                # uncached: build() is functools.cache'd
    assert next(l for l in so101.links() if l.name == "shoulder").inertial   # parsing needs no STEP
```

`needs_steps` is the skip marker the existing arm tests use, from `tests/cad/conftest.py` or `test_arm.py`. Reuse it.

- [ ] **Step 2: Run them to check they fail**

Run: `python -m pytest -q -p no:cacheprovider tests/cad/test_arm_shoulder_bracket.py`
Expected: FAIL.

- [ ] **Step 3: Write the bracket, the so101 swap, the `mesh_solid` cases, `write_assets` and `main`, and
  `ARM_STEP_PARTS`**

- [ ] **Step 4: Run `python -m cad.turntable`, then the tests**

Expected: it prints the STLs it wrote into `cad/vendor/so101/assets/`.

Run: `python -m pytest -q -p no:cacheprovider tests/cad/test_arm_shoulder_bracket.py tests/test_arm_model.py tests/test_arm_kinematics.py`
Expected:
- PASS, but `test_collision_primitives_cover_the_meshes`, which Task 8 refits.
- If it fails here, note it in the report. Don't refit it yet.

- [ ] **Step 5: Commit**

Generated STLs are not committed.

```bash
git add cad/parts/arm_shoulder_bracket.py cad/so101.py cad/arm.py cad/turntable.py cad/build.py tests/cad/test_arm_shoulder_bracket.py tests/test_arm_model.py
git commit -m "feat(arm): the shoulder bracket cut from the stock one with the hub's flange"
```

---

### Task 6: The switch-over: the pad's window, the unit in the robot, and the old base gone

This task swaps the old base for the unit. They can't coexist, because the unit's carrier passes through the plate
where only the window lets it.

**Files:**
- Modify:
  - `cad/parts/body_top.py`, `cad/assembly.py:80-88`, `cad/parts/__init__.py`;
  - `cad/arm.py` (the base, lead, sweep and tipping sections);
  - `cad/checks.py` (`arm_fit_rows`, `arm_checks`, `_arm_base_items`, the gatherer list);
  - `cad/params.py`, `cad/build.py` (the assembly text at lines ~381–403);
  - `cad/parts/crush_rib.py` (its docstring);
  - `cad/vendor_parts.py` (`STEP_SHAPED_PRINTS`, if it lists `arm_base`).
- Delete: `cad/parts/arm_base.py`, `cad/parts/arm_base_collar.py`, `tests/cad/test_arm_base.py`.
- Modify tests: `tests/cad/test_arm.py`, `test_body.py`, `test_assembly.py`, `test_build.py`, `test_urdf.py`,
  `tests/test_cad_props.py`, `tests/test_arm_model.py`, wherever they name the old parts.

**Interfaces:**
- Consumes: Tasks 1–5.
- Produces:
  - **`body_top`:**
    - The `ARM_PASS_D` hole and its param are gone.
    - `turntable.window()` is cut through the plate.
    - `ARM_PAD_T`'s thickening covers `turntable.flange_outline()`, less the window, in place of the `ARM_PAD_HALF`
      square.
    - A nut pocket from the underside under each `turntable.flange_bolts()`.
    - `arm_holes()` returns `turntable.flange_bolts()`.
    - The windows' `keep` list keeps the flange's outline.
  - **`assembly.arm_base_parts()`** returns, in this order, each placed by `arm.pan_output()` where it is built in the
    arm frame:
    - `"arm_pan_housing"` and `"arm_pan_carrier"` (kind `"printed:<name>"`);
    - `"arm_pan_servo"` (`"vendor:sts3215"`, at `servo_location()`);
    - `"arm_pan_bearing_lower_outer"` and `"arm_pan_bearing_upper_outer"` (`"vendor:6808"`);
    - `"arm_pan_horn_adapter"` and `"arm_pan_disc_lower"` (kind `"printed:arm_pan_horn_adapter"` and
      `"printed:arm_pan_disc"`).
  - `arm.BASE_LABELS` is those labels.
  - `arm.pan_servo_location(pan_z=None)` returns `turntable.servo_location()`. `pan_z` is kept for the callers and
    ignored: the unit doesn't move with it.
  - **`arm.pan_lead_route(port, pan_z=None, from_corner=False)`** returns `turntable.lead_route(port)`. With
    `from_corner`, it starts at the bend's corner, as today.
  - **`arm._obstacles(pan_z)`:**
    - `arm_base_parts()`' solids;
    - the lead items from the new route;
    - the body's solids and the coxa sweeps, as today.
    - It returns no pan-servo housing item. The contact pair in `_sweep` and `_pan_housing` go: the stock bracket no
      longer wraps the servo.
  - **`arm._shoulder_solids()`**: the shoulder link's solids but `turntable.TURNING_PARTS`, which
    `running_gap_problems` checks.
  - **Deleted from `cad/arm.py`:**
    - `servo_fit_overlaps`, `rib_crush_problems`, `base_fit_problems`;
    - `_rib_groups`, `_mid_z`, `_bearing_area`, `_grip_forces`;
    - `grip_stresses`, `pan_twist_couple`, `twist_stresses`, `collar_slip`;
    - `lowest_pan_z`, `RIB_CRUSH_TOL`, and their docstring paragraphs.
    - Plan's call: `lowest_pan_z` measured how low the stock base could go. The hub's length now fixes the height, so
      it is removed, not reported.
  - **`checks`:**
    - `arm_fit_rows` and its six rows go: `ARM_FIT_ROW`, `ARM_RIB_ROW`, "arm base on the pad", `ARM_GRIP_ROW`,
      `ARM_SLIP_ROW` and `ARM_TWIST_ROW`.
    - `ARM_RANGE_ROW` is reported and passes when the sweep clears at ±`ARM_PAN_RANGE_DEG`. Its text: "+-104 deg, a
      design value kept from the stock base; the sweep would clear +-N of the official +-M", with N from
      `pan_range_that_clears()`.
    - `ARM_SWEEP_ROW`'s text drops the housing clause and names the lead "up the unit's channel".
    - `ARM_PLUG_ROW` keeps its name and measures the shoulder against the plugs where they now are.
  - **params:** delete each param that no code uses once the old base is gone. Check each with `git grep -n "<NAME>"`:
    - `ARM_BASE_FLANGE_T`, `ARM_TOWER_FRONT`, `ARM_COLLAR_*`;
    - `ARM_PAN_SEAT_X`, `ARM_PAN_COVER_DEPTH`, `ARM_PAN_BOTTOM_CHAMFER`;
    - `ARM_*_RIB_*`, `ARM_PAN_TURN_R`, `ARM_PAN_HORN_UNDER`, `ARM_PAN_IDLER_TOP`;
    - `ARM_PAN_HOUSING`, `ARM_MOUNT_*`, `ARM_PASS_D`.
    Keep `ARM_PAD_X`, `ARM_PAD_T`, `ARM_KEEPOUT`, `ARM_BASE_REAR_X`, `ARM_BASE_EST_G` and `ARM_PAD_HALF` (written as a
    number, with its old value, if `ARM_MOUNT_PITCH` goes).
  - **`build.py`'s assembly text:** the housing's flange bolts into the pad's nuts. Task 10 writes the full steps.

- [ ] **Step 1: Move the surviving tests out of `tests/cad/test_arm_base.py` into `tests/cad/test_arm.py`, re-aimed,
  and add the new ones**

Moved:
- `test_step_alignment_matches_meshes`, unchanged;
- `test_stock_parts_need_only_the_official_steps`, while `stock_base` stays;
- `test_shoulder_sweep_clears`;
- `test_pan_lead_route` and `test_pan_lead_clears`, on the new route;
- `test_pan_lead_from_its_bend_corner_fails`, which keeps its meaning;
- `test_plug_row_is_reported`.

New:

```python
def test_pan_range_is_a_design_value():
    assert arm.sweep_clears(arm.shoulder_sweep().report)
    assert arm.pan_range_that_clears() >= P.ARM_PAN_RANGE_DEG

def test_arm_base_is_the_unit():
    assert [p.label for p in assembly.arm_base_parts()] == list(arm.BASE_LABELS)
    assert {p.kind for p in assembly.arm_base_parts()} >= {"vendor:6808", "vendor:sts3215", "printed:arm_pan_housing"}
```

In `tests/cad/test_body.py`:

```python
def test_pad_holds_the_unit():
    top = body_top.build()
    assert body_top.arm_holes() == turntable.flange_bolts()
    assert len(top.nut_pockets) >= ...  # the old count less the old 4, plus len(flange_bolts())
    ...  # a point at the pad's centre (ARM_PAD_X, 0, BODY_TOP_Z - 1) is outside the solid (the window);
         # the unit's fixed parts overlap body_top by < 1e-3 mm^3 (the flange only touches the pad's face)
```

- [ ] **Step 2: Run them to check they fail**

Run: `python -m pytest -q -p no:cacheprovider tests/cad/test_arm.py tests/cad/test_body.py -k "design_value or the_unit or holds_the_unit"`
Expected: FAIL.

- [ ] **Step 3: Make the switch-over edits** as the Interfaces say, then delete the old modules and their tests

- [ ] **Step 4: Run the affected test files**

Run in the background; the sweeps take minutes:
`python -m pytest -q -p no:cacheprovider tests/cad/test_arm.py tests/cad/test_body.py tests/cad/test_assembly.py tests/cad/test_build.py tests/cad/test_urdf.py tests/test_cad_props.py tests/test_arm_model.py tests/cad/test_turntable.py tests/cad/test_turntable_parts.py`
Expected: PASS. If a stow or pick test fails because the unit's parts meet the arm, stop and report. Don't move a pose
or relax a rule.

- [ ] **Step 5: Refresh the mass file, `git grep` for any remaining old names, and commit**

Run: `git grep -n -E "arm_base_collar|cad.parts.arm_base\b|grip_stresses|collar_slip|lowest_pan_z"`
Expected: no hits outside `docs/`.

```bash
git add -u cad tests
git add cad/out/mass_properties.json
git commit -m "feat(arm): the turntable unit in the robot; the pad's window; the stock base and its rows retire"
```

`git add -u` stages only tracked changes and the deletions. Check `git status` first: nothing untracked may be
staged.

---

### Task 7: The unit's checks: loads, seats, bolts, the bracket, the coupling, the nose, the reach

**Files:**
- Modify: `cad/turntable.py`, `cad/arm.py`, `cad/checks.py`
- Create: `tests/cad/test_turntable_checks.py`

**Interfaces:**
- Consumes:
  - `arm.pick_poses()`, `arm.held_item_point()`, `arm.item_kg()`;
  - `so101.links()`, `cad.stiffness.section_properties`, `pan_coupling.design()/problems()`;
  - `checks._body_items()`, `checks._distance`, `checks.CheckResult`.
- Produces:
  - **`arm.pan_tipping_moment() -> float`**, N·m: the largest, over the pick poses, of |(Mx, My)| at one pose. It is
    `pan_tipping_moments`' terms, taken together at each pose.
  - **`arm.turning_weight_n() -> float`**: the weight of every link that turns plus `ARM_ITEM_MASS_G`.
  - **`turntable.bolt_tension(points: Sequence[tuple[float, float]], moment_nmm: float, step_deg: float = 1.0) -> float`**:
    the worst bolt's tension, `M * d_i / sum(d_j**2)`, over the tipping directions in `step_deg` steps. Each d is
    measured from the pattern's centroid along the direction.
  - **`class Loads(NamedTuple)`**: `moment_nm, axial_n, radial_n, seat_mpa, ledge_mpa, hub_bolt_n, flange_bolt_n,
    bracket_mpa, bracket_limit_mpa`.
  - **`turntable.loads() -> Loads`**:
    - M = `SHOCK_FACTOR * arm.pan_tipping_moment()`;
    - the axial load = `SHOCK_FACTOR * arm.turning_weight_n()`;
    - the radial load = M / (`BEARING_6808[2] + TT_BEARING_GAP`) on each bearing;
    - the seat stress = radial / (52 × 7);
    - the ledge stress = axial / the ledge's annulus;
    - the bolts by `bolt_tension` on `hub_bolts()` and `flange_bolts()`;
    - the bracket: σ = M·c/I + axial/area, at the plane arm z `TT_BRACKET_CUT_Z + 0.5`. It is the worse of the bending
      about x and about y, by `section_properties` on the bracket's solid. The limit is `PETG_STRENGTH_MPA` when the
      plane's normal is within 45° of the bracket's print z, else `PETG_YIELD_MPA`.
  - **`turntable.nose_problems() -> list[str]`**:
    - the servo's housing (its vendor solid), both plugs (`cad.leg._plug_boxes` at `servo_location()`) and both leads
      (`lead_route`);
    - each against every `checks._body_items()` solid that isn't a keep-out, `TT_NOSE_CLEAR` or more;
    - and every point above `BODY_FLOOR`.
  - **`turntable.bolt_reach_problems() -> list[str]`**:
    - For each flange bolt, a vertical cylinder of Ø(`M3_HEAD_D` + 2) runs from its head up to `ARM_KEEPOUT`'s top.
    - Some pan angle in ±`ARM_PAN_RANGE_DEG`, in 1° steps, must leave it clear of every arm link's solid, with the
      other joints at `ARM_STOW_DEG`.
  - **`checks.turntable_checks() -> list[CheckResult]`**, gathered right after `arm_checks` in `CHECKS`:

    | Row constant | Row | Hard |
    |---|---|---|
    | `TT_BEARING_ROW` | "pan bearings: radial load vs the 6808's static rating (unverified)" | no |
    | `TT_SEAT_ROW` | "pan bearing seats and ledges at 2x the worst pick" (≤ `PETG_STRENGTH_MPA`) | yes |
    | `TT_HUB_BOLT_ROW` | "pan hub-to-bracket bolts stay clamped at 2x the worst pick" (≤ `M3_CLAMP_N`) | yes |
    | `TT_FLANGE_BOLT_ROW` | "pan unit flange bolts stay clamped at 2x the worst pick" (≤ `M3_CLAMP_N`) | yes |
    | `TT_BRACKET_ROW` | "shoulder bracket section at 2x the worst pick" | yes |
    | `TT_TWIST_ROW` | "pan coupling twist at the sustained torque" | yes |
    | `TT_SIDE_ROW` | "pan coupling sideways push at its offset" | yes |
    | `TT_FLOAT_ROW` | "pan coupling axial push over its float" | no |
    | `TT_STALL_ROW` | "pan coupling discs at the pan servo's stall" | yes |
    | `TT_NOSE_ROW` | "pan servo, plugs and leads clear the body (TT_NOSE_CLEAR)" | yes |
    | `TT_RUN_ROW` | "pan unit: turning parts clear the fixed ones" | yes |
    | `TT_REACH_ROW` | "pan unit flange bolts reachable with the arm on" | yes |

    - `TT_STALL_ROW` is this plan's addition: a printed part that could fail, as the gripper teeth's row is.
    - Rows that need the STEPs (`TT_BRACKET_ROW`, `TT_REACH_ROW`) fail naming `arm.official_steps_missing()` without
      them, as `arm_checks` does.

- [ ] **Step 1: Write the failing tests** in `tests/cad/test_turntable_checks.py`

```python
def test_bolt_tension_by_hand():           # 4 bolts on a square of half-side 10, 1000 N*mm: worst at 45 deg
    pts = [(10, 10), (10, -10), (-10, 10), (-10, -10)]
    assert turntable.bolt_tension(pts, 1000.0) == pytest.approx(1000 / (2 * math.sqrt(2) * 10), rel=1e-3)

def test_loads_pass():
    l = turntable.loads()
    assert l.moment_nm == pytest.approx(P.SHOCK_FACTOR * arm.pan_tipping_moment())
    assert l.seat_mpa <= P.PETG_STRENGTH_MPA and l.ledge_mpa <= P.PETG_STRENGTH_MPA
    assert l.hub_bolt_n <= P.M3_CLAMP_N and l.flange_bolt_n <= P.M3_CLAMP_N
    assert l.bracket_mpa <= l.bracket_limit_mpa

def test_tipping_resultant_bounds_its_parts():
    mx, my = arm.pan_tipping_moments()
    assert max(mx, my) <= arm.pan_tipping_moment() <= math.hypot(mx, my) + 1e-9

def test_nose_clears_the_body():           # Review Focus 2
    assert turntable.nose_problems() == []

@needs_steps
def test_flange_bolts_reachable():         # Review Focus 4
    assert turntable.bolt_reach_problems() == []

def test_rows_hard_as_designed():
    rows = {r.name: r for r in checks.turntable_checks()}
    hard = {checks.TT_SEAT_ROW, checks.TT_HUB_BOLT_ROW, checks.TT_FLANGE_BOLT_ROW, checks.TT_BRACKET_ROW,
            checks.TT_TWIST_ROW, checks.TT_SIDE_ROW, checks.TT_STALL_ROW, checks.TT_NOSE_ROW, checks.TT_RUN_ROW,
            checks.TT_REACH_ROW}
    assert {n for n, r in rows.items() if r.hard} == hard
    assert all(r.ok for r in rows.values())
```

- [ ] **Step 2: Run them to check they fail**

Run: `python -m pytest -q -p no:cacheprovider tests/cad/test_turntable_checks.py`
Expected: FAIL.

- [ ] **Step 3: Write the functions and the gatherer, and add it to `CHECKS`**

Each row's text gives the numbers and the limit, as `arm_fit_rows`' texts did.

- [ ] **Step 4: Run the tests**

Run: `python -m pytest -q -p no:cacheprovider tests/cad/test_turntable_checks.py tests/cad/test_build.py`
Expected: PASS. If a hard row fails, change the unit (bolts, flange, section), not the limit.

- [ ] **Step 5: Commit**

```bash
git add cad/turntable.py cad/arm.py cad/checks.py tests/cad/test_turntable_checks.py
git commit -m "feat(arm): the turntable's load, coupling, nose, running and reach checks"
```

---

### Task 8: Mass and the sims: the shoulder's inertial, its collision box, the mass file

**Files:**
- Modify: `cad/turntable.py`, `cad/so101.py`, `cad/params.py` (`SHOULDER_INERTIAL`, `ARM_COLLISION["shoulder"]`,
  `ARM_LIFT_SERVO_AT`), `cad/mass_report.py` (`_density`, the text at line ~423)
- Test: `tests/cad/test_turntable_checks.py`, `tests/test_arm_kinematics.py`, `tests/test_arm_model.py`

**Interfaces:**
- Produces:
  - **`turntable.shoulder_inertial() -> Inertial`**: SI, in the shoulder link's frame, as
    `cad.twin_jaw.link_inertials` builds one. It combines:
    - `arm_shoulder_bracket`, at its mesh pose;
    - the stock holder (`motor_holder_so101_base_v1`'s STEP solid, wrapped as a PETG `"link"` BuiltPart for
      `effective_density`, at its mesh pose);
    - the STS3250: `VENDOR[ARM_LIFT_SERVO].mass_g` spread through `sts3215_03a_v1`'s STEP solid at its mesh pose;
    - each `TURNING_PARTS` part at its density;
    - both inner rings, at the bearing's mass over the whole ring volume;
    - the hub-to-bracket and upper-disc screws and nuts, as point masses at their middles.
  - **`P.SHOULDER_INERTIAL = (mass, com(3), fullinertia(6))`**: measured. Printed by `python -m cad.turntable --inertial`.
  - **`so101.links()`**:
    - the shoulder's inertial is `Inertial(*P.SHOULDER_INERTIAL)`;
    - the STS3250's point mass (`_plus_point_mass`) is no longer added there;
    - `ARM_LIFT_SERVO_AT` is deleted if nothing else uses it.
  - **`mass_report._density("6808")`**: `BEARING_6808_MASS_G` over the two rings' volume (`bearing_rings()`).
  - **`ARM_COLLISION["shoulder"][2]`**, the bracket's box: refit from the new bracket's collision mesh, as the
    params comment says. The centre goes to the nearest 0.1, the half-sizes up to the 0.1 that covers.

- [ ] **Step 1: Write the failing tests**

```python
@needs_steps
def test_shoulder_inertial_is_params():
    i = turntable.shoulder_inertial()
    want = P.SHOULDER_INERTIAL
    assert i.mass == pytest.approx(want[0], rel=1e-6)
    assert i.com == pytest.approx(want[1], abs=1e-9)
    assert i.inertia == pytest.approx(want[2], abs=1e-12)

def test_sim_shoulder_mass_is_the_parts():         # tests/test_arm_model.py: both models
    ...  # the MuJoCo model's arm_shoulder body mass == SHOULDER_INERTIAL[0]; the URDF's shoulder link's likewise
```

- [ ] **Step 2: Run them to check they fail**

- [ ] **Step 3: Write `shoulder_inertial` and the `--inertial` print, set the params, refit the box, and update
  so101 and mass_report**

- [ ] **Step 4: Refresh the mass file and run the mass-dependent tests**

Run, in the background:
`python -m pytest -q -p no:cacheprovider tests/cad/test_turntable_checks.py tests/test_arm_kinematics.py tests/test_arm_model.py tests/test_cad_props.py tests/cad/test_arm.py -k "inertial or mass or collision or torque or com or stow or pick"`
Expected: PASS. These are the torque, stow-cap, CoM, margin and battery-balance rows of R69, now on the new masses.
If a pose's torque or margin fails, stop and report. Never move a cap.

- [ ] **Step 5: Commit**

```bash
git add cad/turntable.py cad/so101.py cad/params.py cad/mass_report.py tests/cad/test_turntable_checks.py tests/test_arm_model.py cad/out/mass_properties.json
git commit -m "feat(arm): the shoulder's inertial from its parts; the bracket's collision box refitted"
```

---

### Task 9: The body's stiffness with the window

**Files:**
- Modify: `cad/parts/body_top.py` and `cad/params.py`, only if the arm pad's row fails
- Test: `tests/cad/test_body_stiffness.py`, existing

- [ ] **Step 1: Run the body stiffness module**

Run, in the background: `python -m cad.body_stiffness`
Expected: the arm pad's pick case is within its baseline (`BODY_BASELINE_PAD_DEG_PER_NM`). The twist, hips and
battery floor are unchanged.

- [ ] **Step 2: If the arm pad's row fails, apply §5.8's fixes in order**, rerunning after each

1. Deepen the pad's thickened zone under the plate, as far as the servo, its leads and `TT_NOSE_CLEAR` allow
   (`nose_problems()` stays empty).
2. Add ribs under the plate, from the window's edges to W2's side walls and the front wall.
3. Move the flange's bolts outward.

The plates' outline, the walls' positions and the window's size never change, and no baseline moves. Record the grams
each fix adds. If all three fail, stop and report.

- [ ] **Step 3: Run the stiffness and body tests**

Run: `python -m pytest -q -p no:cacheprovider tests/cad/test_body_stiffness.py tests/cad/test_body.py tests/cad/test_turntable_checks.py -k "nose or stiff or pad"`
Expected: PASS.

- [ ] **Step 4: Commit**, if anything changed

```bash
git add cad/parts/body_top.py cad/params.py cad/out/mass_properties.json
git commit -m "feat(body): stiffen the arm pad round the turntable's window"
```

---

### Task 10: The BOM, the docs, the full build and the full suite

**Files:**
- Modify:
  - `cad/build.py` (the BOM's arm rows and the assembly text);
  - `cad/README.md`, outside the BOM block;
  - `docs/superpowers/specs/2026-12-02-so101-arm-decisions.md`;
  - `docs/superpowers/specs/2026-11-26-hexapod-cad-decisions.md`.

**Interfaces:**
- Produces:
  - **The BOM:**
    - Added: 2 × 6808-2RS, counted from the unit's `"vendor:6808"` placements, outer rings, one per bearing.
    - Added: the unit's printed parts, from `PART_COUNTS`, and the bracket, from `ARM_STEP_PARTS`.
    - Added: the new M3s, from each part's `screws` and `nuts`.
    - Removed: the old base's and collar's fasteners, and the stock `Rotation_Pitch` print, which the arm's stock-print
      line no longer lists.
  - **`cad/README.md`:**
    - the unit's assembly order;
    - §5.3's five-step servo swap, with the horn's centre screw left out;
    - §7's unverified list, plus the horn spline's slide force.
  - **The arm decisions doc:** a new section, the turntable.
    - It covers what replaced what, the coupling's form and why the other two lost (`oldham_min_contact_r`,
      `jaw_side_n`).
    - It records the 10 N axial limit and who approved it, and the rows retired and added.
  - **The hexapod CAD decisions doc:** a row for the pad's window, nut pockets and the cable hole's removal.

- [ ] **Step 1: Update `build.py`'s BOM and assembly text, the README and the two decisions docs**

- [ ] **Step 2: Run the full build**

Run, in the background, about 20 min: `python -m cad.build > cad/out/turntable_build.txt 2>&1`
Expected:
- exit 0, no hard row failing;
- the BOM block and `mass_properties.json` rewritten.

Compare its row table with `cad/out/baseline_build.txt`:
- every row that passed still passes;
- the six retired rows are gone;
- `ARM_PLUG_ROW` now passes;
- the `TT_*` rows pass;
- the reported misses the user accepted are unchanged.

- [ ] **Step 3: Run the full suite**

Run, in the background, about 46 min: `python -m pytest -q -p no:cacheprovider`
Expected: all pass, or skip with the fetch message.

- [ ] **Step 4: Commit**

```bash
git add cad/build.py cad/README.md cad/out/mass_properties.json docs/superpowers/specs/2026-12-02-so101-arm-decisions.md docs/superpowers/specs/2026-11-26-hexapod-cad-decisions.md
git commit -m "docs(arm): the turntable's BOM, assembly and swap steps, and decisions"
```

- [ ] **Step 5: Report**

The report gives:
- the build's row changes against the baseline;
- the coupling's numbers;
- the loads;
- the grams the body gained, if any;
- the top plate and the new arm parts to print.
