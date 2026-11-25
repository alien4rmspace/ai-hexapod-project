# Hexapod CAD (build123d) Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** A parametric build123d model of the hexapod's printable body and six legs, whose
`cad/params.py` also drives the MuJoCo sim's geometry and, through a generated
mass-properties JSON, its masses and inertias.

**Architecture:** `cad/params.py` (plain Python, mm / deg / g) is the single source of numbers;
`hexapod/config.py` converts it to SI for the sim. One build123d module per printed part builds
it in its link frame; `leg.py`, `body.py` and `assembly.py` pose parts with the sim's own
kinematics; `checks.py`, `mass_report.py`, `stiffness.py` and `urdf.py` measure the result;
`build.py` runs everything and writes STEP files, the JSON the sim reads, a URDF/MJCF and the
README's fastener list.

**Tech Stack:** Python 3.13, build123d 0.13.0 (OCP), mujoco 4.0.x, numpy, imageio, pytest.

**Spec:** `docs/superpowers/specs/2026-11-24-hexapod-cad-design.md` (approved), built on the
user's brief `docs/superpowers/specs/2026-11-24-hexapod-cad-brief.md`. Read both before any task.

## Global Constraints

- Work on branch `cad` off `main`; never commit to `main`. Task 0 finishes before any commit.
- `cad/params.py` imports only the standard library and `cad/__init__.py` is empty:
  `import cad.params` must never import build123d (the sim imports it).
- Units: `cad/` is mm, degrees, grams; the sim is SI. Conversion happens only in
  `hexapod/config.py` and `cad/mass_report.py`.
- Frames: body x forward, y left, z up, origin at the body centre with z = 0 at the femur axes.
  Link frames are those of `hexapod/kinematics.py`: coxa on the hip yaw axis, x outward; femur on
  the femur axis, joint axis −y, zero = level; tibia on the knee axis, joint axis −y, zero =
  perpendicular to the femur (pointing −z). Each part is built in its link's zero-pose frame;
  body parts in the body frame.
- Knee angle (brief) = 90° + sim tibia angle. Joint angles passed between `cad/` modules are in
  the sim convention, degrees, ordered (coxa, femur, tibia).
- Foot: sphere centre on the tibia axis at `TIBIA_LEN − FOOT_R` from the knee; contact point
  `FOOT_R` straight below it. Sim `tibia_length = (TIBIA_LEN − FOOT_R) / 1000`.
- All six legs use identical printed parts, so link-frame mass properties are the same for
  every leg.
- Joint names `{LEG}_{coxa|femur|tibia}`, legs ordered `("LF","LM","LR","RF","RM","RR")` as in
  `hexapod/config.py`.
- `BODY_FLOOR = −(WALK_HEIGHT − GROUND_CLEARANCE_MIN) = −20 mm`: no body part, coxa servo, coxa
  bracket, screw head, nut or rail goes below it. Hard check.
- Fasteners: M3 screws and M3 hex nuts only. `M3_CLEAR` 3.4, nut pocket 5.8 across flats × 2.8
  deep, ≥ 2 mm of material around every pocket, no heat-set inserts, no threads in plastic. Nuts
  sit in PETG, never TPU. Servo horn and case screws are the supplied ones and stay out of the
  BOM. Fit clearances are diametral, added to the nominal size: press 0.2, slip 0.3.
- Bed 256 mm cube, 250 mm usable (3 mm margin). PETG for frame and links, TPU for foot caps.
  Minimum wall 3 mm on load-bearing parts.
- No STL for printing. STLs exist only as render and URDF meshes in gitignored folders.
- Vendor STEP files live in `cad/vendor/` (gitignored) and are listed in
  `cad/vendor/MANIFEST.md`. Download a file only after the user says yes to that file in chat
  (name, URL, size). The Jetson STEP needs an NVIDIA login: the user downloads it.
- CAD tests live in `tests/cad/` and skip when build123d isn't installed; sim tests must pass
  without build123d.
- Hashing `params.py` normalises CRLF to LF first.
- Collision means intersection volume > 1 mm³; clearance is `Shape.distance_to`.
- Checkpoints: after Tasks 10, 13 and 17 the controller shows the user the renders and the
  measured numbers and waits for a go-ahead.

## Review Focus

1. Fresh clone without build123d or vendor STEPs: the sim imports and walks using the committed
   `mass_properties.json` (test in Task 3).
2. `params.py` edited but the CAD not rebuilt: the freshness test fails and the sim warns; a
   CRLF checkout of an unchanged file does not trigger it (tests in Task 3).
3. A vendor STEP missing: a datasheet box stands in, the build completes, and the report and
   README flag it (test in Task 6).
4. A parameter change pushes a part past the bed or a body point below `BODY_FLOOR`: the build
   exits non-zero and names the part (test in Task 17).
5. Joint ranges narrowed in `params.py` so the gait can't fit: the sim raises its readable
   `ValueError` instead of walking into the limits (test in Task 2).

## File map

| File | Responsibility | Task |
|---|---|---|
| `cad/__init__.py` | empty package marker | 1 |
| `cad/params.py` | every number: brief values, design calls, servo and vendor data, placements | 1, 6, 12 |
| `cad/stances.py` | walking / low / tall stances and their joint angles | 1 |
| `hexapod/config.py` | sim config built from `cad.params`; mass props hook | 2, 3 |
| `hexapod/cad_props.py` | load / dump / hash-check `mass_properties.json` | 3 |
| `hexapod/model_builder.py` | uses CAD inertials when present | 3 |
| `requirements-cad.txt`, `.gitignore` | CAD toolchain pin, ignore rules | 4 |
| `cad/part.py` | `BuiltPart` record shared by all part modules | 4 |
| `cad/render.py` | PNG renders through MuJoCo; `python -m cad.render <module>` | 4 |
| `cad/fasteners.py` | M3 / bearing cut helpers, screw length, nut-wall check | 5 |
| `cad/vendor_parts.py`, `cad/vendor/MANIFEST.md` | bought parts from STEP or datasheet box | 6 |
| `cad/parts/__init__.py` | part registry and counts | 7 |
| `cad/parts/femur.py`, `coxa_bracket.py`, `tibia.py`, `foot_cap.py` | leg parts | 7–9 |
| `cad/leg.py` | one leg: link solids, FK posing, range of motion | 10 |
| `cad/parts/body_bottom.py`, `body_top.py`, `body_spacer.py`, `cad/body.py` | body frame and hips | 11 |
| `cad/parts/battery_rail.py`, `battery_latch.py`, `deck.py`, `lidar_mast.py` | body components | 12 |
| `cad/assembly.py`, `cad/checks.py` | whole robot and its checks | 13 |
| `cad/mass_report.py`, `cad/out/mass_properties.json` | mass, CoM, inertia | 14 |
| `cad/stiffness.py` | beam-theory foot deflection | 15 |
| `cad/urdf.py` | URDF, meshes, MJCF | 16 |
| `cad/build.py`, `cad/README.md` | orchestration, STEP export, BOM, README | 17 |

---

### Task 0: Preconditions and branch

**Files:** none changed.

- [ ] **Step 1: Check the working tree**

Run: `git status --short`
Expected: the user's own uncommitted sim edits (`hexapod/cli.py`, `hexapod/config.py`,
`hexapod/model_builder.py`, `README.md`, `view.py`, `tests/test_*.py`), untracked
`reminder notes.txt`, and the two spec files plus this plan.

- [ ] **Step 2: Ask the user to commit their sim edits**

Tell the user Task 2 rewrites `hexapod/config.py` and several tests, and ask them to commit
their own edits on `main` (or tell you to). Do not commit them yourself without that. Wait.
Leave `reminder notes.txt` alone.

- [ ] **Step 3: Create the branch and commit the design documents**

```bash
git switch -c cad
git add docs/superpowers/specs/2026-11-24-hexapod-cad-brief.md docs/superpowers/specs/2026-11-24-hexapod-cad-design.md docs/superpowers/plans/2026-11-25-hexapod-cad.md
git commit -m "docs: hexapod CAD brief, design and plan"
```

---

### Task 1: Parameters and stances

**Files:**
- Create: `cad/__init__.py` (empty), `cad/params.py`, `cad/stances.py`
- Test: `tests/test_cad_params.py`

**Interfaces:**
- Produces: every constant below in `cad.params`; in `cad.stances`:
  `solve(reach: float, height: float) -> tuple[float, float]` returning (femur_deg, knee_deg),
  knee-up solution, raising `ValueError` when unreachable;
  `@dataclass(frozen=True) class Stance(name: str, reach: float, height: float, femur_deg: float, knee_deg: float)`
  with property `sim_tibia_deg -> float` (= knee_deg − 90) and method
  `sim_angles_deg(coxa_deg: float = 0.0) -> tuple[float, float, float]`;
  `STANCES: dict[str, Stance]` with keys `"walk"`, `"low"`, `"tall"`.

- [ ] **Step 1: Write the failing tests**

```python
import math
import pytest
from cad import params as P
from cad.stances import STANCES, solve

@pytest.mark.parametrize("name,femur,knee", [
    ("walk", 29.37, 53.94), ("low", 45.29, 50.03), ("tall", 23.85, 56.30)])
def test_stance_angles(name, femur, knee):
    s = STANCES[name]
    assert (s.femur_deg, s.knee_deg) == pytest.approx((femur, knee), abs=0.05)
    assert s.sim_tibia_deg == pytest.approx(knee - 90, abs=0.05)

@pytest.mark.parametrize("name,femur,knee", [("walk", 29, 54), ("low", 45, 50), ("tall", 24, 57)])
def test_stances_agree_with_brief_angles(name, femur, knee):
    s = STANCES[name]
    assert abs(s.femur_deg - femur) < 0.7 and abs(s.knee_deg - knee) < 0.7

def test_unreachable_stance_raises():
    with pytest.raises(ValueError):
        solve(400.0, 120.0)

def test_body_floor_and_layout():
    assert P.BODY_FLOOR == -20.0
    assert (P.BODY_WIDTH, P.BODY_LENGTH, P.CORNER_SPLAY) == (180.0, 180.0, 60.0)
    assert (P.COXA_LEN, P.FEMUR_LEN, P.TIBIA_LEN) == (80.0, 120.0, 180.0)

def test_params_import_is_light():
    import subprocess, sys
    from pathlib import Path
    code = "import sys; import cad.params; assert 'build123d' not in sys.modules and 'numpy' not in sys.modules"
    repo = Path(__file__).resolve().parents[1]
    assert subprocess.run([sys.executable, "-c", code], cwd=repo).returncode == 0
```

- [ ] **Step 2: Run them to verify they fail**

Run: `python -m pytest tests/test_cad_params.py -v`
Expected: FAIL with `ModuleNotFoundError: No module named 'cad'`

- [ ] **Step 3: Write `cad/params.py`**

Group by brief section, one comment per constant saying what it measures. Values:

```python
# Leg (brief §2), mm
COXA_LEN = 80.0
FEMUR_LEN = 120.0
TIBIA_LEN = 180.0          # knee axis -> foot contact point
FOOT_R = 12.0              # foot cap tip radius = sim foot sphere
# Stances (brief §2): reach = femur axis -> foot, horizontal; height = femur axis -> ground
WALK_REACH, WALK_HEIGHT = 85.0, 120.0
LOW_REACH, LOW_HEIGHT = 100.0, 94.0
TALL_REACH, TALL_HEIGHT = 81.0, 129.0
GROUND_CLEARANCE_MIN = 100.0
BODY_FLOOR = -(WALK_HEIGHT - GROUND_CLEARANCE_MIN)
# Body (brief §3)
BODY_WIDTH = 180.0
BODY_LENGTH = 180.0
CORNER_SPLAY = 60.0        # deg from sideways
# Joint ranges (brief §5), brief convention
COXA_RANGE_DEG = (-45.0, 45.0)
FEMUR_RANGE_DEG = (-60.0, 90.0)
KNEE_RANGE_DEG = (20.0, 160.0)
# Loads and stiffness (brief §4): worst of walking and low stance
FEMUR_LOAD_NM = 1.65
TIBIA_LOAD_NM = 0.3
SHOCK_FACTOR = 2.0
DEFLECTION_MAX = 1.0
PETG_E = 1800.0            # MPa
# 623 bearing
BRG_ID, BRG_OD, BRG_W = 3.0, 10.0, 4.0
# Fasteners and fits (brief §7)
M3_CLEAR = 3.4
M3_NUT_AF = 5.8
M3_NUT_DEPTH = 2.8
M3_NUT_WALL = 2.0
M3_NUT_H = 2.4
M3_HEAD_D = 5.5
M3_HEAD_H = 3.0
M3_PROTRUDE = 0.5          # thread past the nut
M3_LENGTHS = (6, 8, 10, 12, 16, 20, 25, 30, 35, 40)
FIT_PRESS = 0.2
FIT_SLIP = 0.3
MIN_WALL = 3.0
# Printer, materials, print settings
BED = (256.0, 256.0, 256.0)
BED_MARGIN = 3.0
PETG_DENSITY = 1.27        # g/cm^3
TPU_DENSITY = 1.21
PRINT_LINE_W = 0.42
PRINT_SETTINGS = {"link": (5, 0.40), "frame": (3, 0.20), "foot": (3, 0.15)}  # (walls, infill)
# Servo masses, g
STS3215_MASS_G = 55.0      # datasheet
STS3250_MASS_G = 74.5      # retailer listing
# Arm mount (brief §6)
ARM_MOUNT_PITCH = 40.0     # square bolt pattern side
ARM_MOUNT_HOLES = 4
ARM_MASS = 1000.0          # g
ARM_COM_OFFSET = (100.0, 0.0, 80.0)  # from the mount pad centre
# Battery (brief §6)
BATT_W, BATT_L, BATT_H = 110.0, 70.0, 56.0
BATT_MASS_G = 690.0
BATT_RAIL_TRAVEL = 60.0
# Other design calls
MASS_WIRING_ALLOWANCE_G = 150.0   # wiring, fasteners, bearings (estimate)
LIDAR_CLEARANCE = 10.0
AIRFLOW_GAP = 10.0
CABLE_LOOP_D = 12.0               # bus-cable slack loop keep-out at each pitch joint
```

- [ ] **Step 4: Implement `cad/stances.py`**

Planar two-link IK in the leg's vertical plane using `math` only: femur `FEMUR_LEN`, tibia
`TIBIA_LEN − FOOT_R` to the sphere centre at (reach, −height + FOOT_R) from the femur axis,
knee-up branch (same branch as `hexapod.kinematics.leg_ik`).

- [ ] **Step 5: Run the tests to verify they pass**

Run: `python -m pytest tests/test_cad_params.py -v`
Expected: 9 passed

- [ ] **Step 6: Commit**

```bash
git add cad/__init__.py cad/params.py cad/stances.py tests/test_cad_params.py
git commit -m "feat(cad): parameters and stances from the brief"
```

---

### Task 2: Sim geometry from `cad.params`

**Files:**
- Modify: `hexapod/config.py` (header comment, `STS3215` / `STS3250` masses, `RobotConfig`
  and `GaitParams` defaults)
- Test: `tests/test_config.py`, `tests/test_kinematics.py`, `tests/test_walk.py`,
  `tests/test_keys.py`

**Interfaces:**
- Consumes: `cad.params` (Task 1).
- Produces: `RobotConfig()` defaults `body_width = BODY_WIDTH/1000`,
  `body_length = BODY_LENGTH/1000`, `corner_angle_deg = CORNER_SPLAY`, `coxa_length`,
  `femur_length`, `tibia_length = (TIBIA_LEN − FOOT_R)/1000`, `foot_radius = FOOT_R/1000`,
  `coxa_range_deg = COXA_RANGE_DEG`, `femur_range_deg = FEMUR_RANGE_DEG`,
  `tibia_range_deg = (KNEE_RANGE_DEG[0] − 90, KNEE_RANGE_DEG[1] − 90)`; servo masses
  `STS3215_MASS_G/1000`, `STS3250_MASS_G/1000`. `GaitParams()` defaults
  `body_height = WALK_HEIGHT/1000` (0.120), `stance_reach = (COXA_LEN + WALK_REACH)/1000` (0.165),
  `min_body_height = LOW_HEIGHT/1000` (0.094), `max_body_height = TALL_HEIGHT/1000` (0.129);
  step height 0.03 and stride 0.08 unchanged.

- [ ] **Step 1: Write the new tests in `tests/test_config.py`**

```python
import dataclasses
from cad import params as P
from hexapod.config import GaitParams
from hexapod.controller import check_gait_params

def test_geometry_comes_from_cad_params():
    cfg = RobotConfig()
    assert cfg.body_width == pytest.approx(P.BODY_WIDTH / 1000)
    assert cfg.tibia_length == pytest.approx((P.TIBIA_LEN - P.FOOT_R) / 1000)
    assert cfg.tibia_range_deg == (P.KNEE_RANGE_DEG[0] - 90, P.KNEE_RANGE_DEG[1] - 90)
    assert cfg.femur_servo.mass == pytest.approx(P.STS3250_MASS_G / 1000)

def test_gait_defaults_are_walking_stance():
    gp = GaitParams()
    assert (gp.body_height, gp.stance_reach) == pytest.approx((0.120, 0.165))
    assert (gp.min_body_height, gp.max_body_height) == pytest.approx((0.094, 0.129))

def test_default_gait_fits_joint_limits():
    check_gait_params(RobotConfig(), GaitParams())

def test_narrow_knee_range_rejected():
    cfg = dataclasses.replace(RobotConfig(), tibia_range_deg=(-30.0, 70.0))  # knee >= 60 deg
    with pytest.raises(ValueError, match="outside the leg's workspace"):
        check_gait_params(cfg, GaitParams())
```

- [ ] **Step 2: Update the old expectations that encode the old geometry**

- `test_config.py::test_leg_mounts`: hips `(0.09, 0.09)` and `(-0.09, -0.09)`.
- `test_kinematics.py::test_zero_pose_fk`: `[0.200, 0.0, -0.168]`.
- `test_kinematics.py::test_neutral_stance_angles`: target `[0.165, 0.0, -(0.120 - 0.012)]`,
  expected degrees `[0.0, 29.37, -36.06]`, `abs=0.05`.
- `test_kinematics.py::test_unreachable_is_clamped`: norm `0.288`.
- `test_walk.py::test_stands_still`: base height `0.12`.
- `test_walk.py::test_body_height_clamped`: `0.129` and `0.094`.
- `test_walk.py::test_bad_gait_params_rejected`: `stance_reach=0.27` is now reachable; use `0.32`.
- `test_keys.py` height expectations: derive from `GaitParams()` defaults and the key step
  instead of new literals.

- [ ] **Step 3: Run the suite to see the new failures**

Run: `python -m pytest tests -q`
Expected: the tests from Steps 1–2 fail; nothing else changed yet.

- [ ] **Step 4: Change the defaults in `hexapod/config.py`**

Import `cad.params as P` and set the defaults above. The header comment says robot geometry
lives in `cad/params.py` and sim-only numbers (servo torque and speed, timestep, damping) stay
here.

- [ ] **Step 5: Run the full suite**

Run: `python -m pytest tests -q`
Expected: all pass. If a walking test fails (speed tracking, strafing, turning), treat it as a
real behaviour change: use superpowers:systematic-debugging, never widen a tolerance, and
report the cause to the controller.

- [ ] **Step 6: Commit**

```bash
git add hexapod/config.py tests/test_config.py tests/test_kinematics.py tests/test_walk.py tests/test_keys.py
git commit -m "feat(sim): take robot geometry and gait stance from cad.params"
```

---

### Task 3: CAD mass properties in the sim

**Files:**
- Create: `hexapod/cad_props.py`
- Modify: `hexapod/config.py`, `hexapod/model_builder.py`
- Test: `tests/test_cad_props.py` (new), `tests/test_model.py`, `tests/test_config.py`

**Interfaces:**
- Produces, in `hexapod.cad_props`:
  - `MASS_PROPS_PATH: Path` = `<repo>/cad/out/mass_properties.json`; `PARAMS_PATH: Path` = `<repo>/cad/params.py`
  - `@dataclass(frozen=True) class Inertial(mass: float, com: tuple[float, float, float], inertia: tuple[float, float, float, float, float, float])`:
    SI, CoM in the link (or body) frame, inertia about the CoM in frame axes, ordered
    Ixx, Iyy, Izz, Ixy, Ixz, Iyz (MuJoCo `fullinertia` order)
  - `@dataclass(frozen=True) class CadMassProperties(torso: Inertial, coxa: Inertial, femur: Inertial, tibia: Inertial, torso_box_center: tuple[float, float, float], torso_box_half: tuple[float, float, float], total_mass: float, params_sha256: str)`
    with `is_stale(self) -> bool`
  - `params_sha256(path: Path = PARAMS_PATH) -> str`: sha256 hex of the file bytes with
    `b"\r\n"` replaced by `b"\n"`
  - `load_mass_properties(path: Path = MASS_PROPS_PATH) -> CadMassProperties | None`: `None`
    when the file doesn't exist
  - `dump_mass_properties(props: CadMassProperties, path: Path) -> None`
- JSON layout (keys exactly): `{"params_sha256": str, "total_mass": float, "torso": {...}, "coxa": {...}, "femur": {...}, "tibia": {...}, "torso_box": {"center": [3], "half_size": [3]}}`,
  each link `{"mass": float, "com": [3], "inertia": [6]}`.
- `RobotConfig.mass_props: CadMassProperties | None = field(default_factory=load_mass_properties, compare=False, repr=False)`;
  `mass_with_payload()` uses `mass_props.total_mass` when present.
- `model_builder`: with `mass_props`, the torso, each `{LEG}_coxa/femur/tibia` body gets
  `<inertial pos=com mass fullinertia>`; the `torso_mass` geom is dropped; the torso collision
  box uses `torso_box_center` / `torso_box_half`; the payload becomes a jointless child body
  `payload` of `torso` holding the `payload` geom, so its mass counts in both modes.
  `load_model` emits `UserWarning("cad/out/mass_properties.json is out of date: rebuild the CAD (python -m cad.build)")`
  when `is_stale()`.

- [ ] **Step 1: Write the failing tests in `tests/test_cad_props.py`**

```python
def _fake_props(tmp_path, sha=None) -> Path:  # writes torso 2.0 kg com (0.01, 0, 0.03), links 0.10 / 0.15 / 0.06 kg
    ...

def test_missing_file_gives_none(tmp_path):
    assert load_mass_properties(tmp_path / "nope.json") is None

def test_round_trip(tmp_path):
    p = load_mass_properties(_fake_props(tmp_path))
    dump_mass_properties(p, tmp_path / "b.json")
    assert load_mass_properties(tmp_path / "b.json") == p

def test_hash_ignores_line_endings(tmp_path):
    (tmp_path / "a.py").write_bytes(b"X = 1\nY = 2\n")
    (tmp_path / "b.py").write_bytes(b"X = 1\r\nY = 2\r\n")
    assert params_sha256(tmp_path / "a.py") == params_sha256(tmp_path / "b.py")

def test_stale_when_hash_differs(tmp_path):
    assert load_mass_properties(_fake_props(tmp_path, sha="0" * 64)).is_stale()

def test_model_uses_cad_inertials(tmp_path):
    props = load_mass_properties(_fake_props(tmp_path))
    m = load_model(RobotConfig(mass_props=props))
    assert m.body("torso").mass[0] == pytest.approx(props.torso.mass)
    assert m.body("LF_femur").ipos == pytest.approx(props.femur.com)
    assert m.body_mass.sum() == pytest.approx(props.total_mass)

def test_payload_counts_with_cad_inertials(tmp_path):
    props = load_mass_properties(_fake_props(tmp_path))
    m = load_model(RobotConfig(mass_props=props, payload_mass=0.5))
    assert m.body_mass.sum() == pytest.approx(props.total_mass + 0.5)

def test_stale_props_warn(tmp_path):
    props = load_mass_properties(_fake_props(tmp_path, sha="0" * 64))
    with pytest.warns(UserWarning, match="out of date"):
        load_model(RobotConfig(mass_props=props))

def test_committed_props_are_fresh():
    props = load_mass_properties()
    if props is None:
        pytest.skip("CAD not built yet")
    assert not props.is_stale()

def test_sim_runs_without_build123d():
    code = ("import sys; sys.modules['build123d'] = None\n"
            "from hexapod.model_builder import load_model; load_model()")
    assert subprocess.run([sys.executable, "-c", code], cwd=REPO).returncode == 0
```

`_fake_props` writes `total_mass` = torso + 6 × (coxa + femur + tibia) and uses
`params_sha256()` for the hash unless `sha` is given.

- [ ] **Step 2: Pin the fallback path in existing tests**

`test_model.py::test_total_mass_matches_config` and `test_config.py::test_mass_budget_adds_up`
use `RobotConfig(mass_props=None)`. Add
`test_default_model_mass_matches_config`: `load_model().body_mass.sum() == approx(RobotConfig().mass_with_payload())`.

- [ ] **Step 3: Run them to verify they fail**

Run: `python -m pytest tests/test_cad_props.py tests/test_model.py tests/test_config.py -v`
Expected: FAIL with `ModuleNotFoundError: No module named 'hexapod.cad_props'`

- [ ] **Step 4: Implement `hexapod/cad_props.py`, the config field and the builder changes**

- [ ] **Step 5: Run the full suite**

Run: `python -m pytest tests -q`
Expected: all pass (`test_committed_props_are_fresh` skipped).

- [ ] **Step 6: Commit**

```bash
git add hexapod/cad_props.py hexapod/config.py hexapod/model_builder.py tests/test_cad_props.py tests/test_model.py tests/test_config.py
git commit -m "feat(sim): use CAD mass properties when cad/out/mass_properties.json exists"
```

---

### Task 4: CAD toolchain, part record and renderer

**Files:**
- Create: `requirements-cad.txt` (`build123d==0.13.0`), `tests/cad/__init__.py` (empty),
  `tests/cad/conftest.py`, `cad/part.py`, `cad/render.py`
- Modify: `.gitignore` (add `cad/vendor/*.step`, `cad/vendor/*.stp`, `cad/out/*`,
  `!cad/out/mass_properties.json`, `cad/urdf/`)
- Test: `tests/cad/test_render.py`

**Interfaces:**
- Produces, in `cad.part`:
  ```python
  @dataclass
  class BuiltPart:
      name: str
      solid: Part                     # build123d, mm, in its link or body frame
      material: str                   # "PETG" | "TPU"
      print_class: str                # key of params.PRINT_SETTINGS
      print_location: Location        # build frame -> print pose (flat face on z = 0)
      datums: dict[str, Axis | Vector | Location]
      screws: list[int]               # M3 lengths, one entry per screw this part's joints use
      nuts: int
      nut_pockets: list[Location]     # pocket frames: origin at the opening, +z into the pocket
  ```
- In `cad.render`: `render_png(items: Sequence[tuple[Shape, tuple[float, float, float, float]]], path: Path, view: str = "iso", size: tuple[int, int] = (900, 700)) -> Path`
  with views `"iso"`, `"front"`, `"top"`, `"side"`; and a CLI
  `python -m cad.render <module> [--out DIR]` that imports the module, calls `build()`, renders
  the four views to `cad/out/renders/<name>_<view>.png`, and prints the bounding box size (mm),
  volume (cm³) and printed mass estimate (g, from the part's print class).
- `tests/cad/conftest.py` sets `collect_ignore_glob = ["test_*.py"]` when
  `importlib.util.find_spec("build123d") is None`, so the CAD tests drop out cleanly without it.

- [ ] **Step 1: Install and verify the toolchain**

Run: `python -m pip install -r requirements-cad.txt` then
`python -c "import build123d; print(build123d.__version__)"`
Expected: `0.13.0`

- [ ] **Step 2: Write the failing test**

```python
def test_render_box(tmp_path):
    from build123d import Box
    out = render_png([(Box(20, 30, 40), (0.8, 0.5, 0.2, 1))], tmp_path / "box.png", view="iso", size=(320, 240))
    img = imageio.v3.imread(out)
    assert img.shape[:2] == (240, 320) and img.std() > 5
```

- [ ] **Step 3: Run it to verify it fails**

Run: `python -m pytest tests/cad/test_render.py -v`
Expected: FAIL with `ModuleNotFoundError: No module named 'cad.render'`

- [ ] **Step 4: Implement `cad/part.py` and `cad/render.py`**

Render by exporting each shape with `export_stl(shape, path, tolerance=0.1)` into a temp folder,
writing a small MJCF (mesh assets at scale 0.001, one static geom each, headlight, a fixed
camera aimed at the combined bounding box from the view direction), then
`mujoco.Renderer(model, height, width)` and `imageio.v3.imwrite`.

- [ ] **Step 5: Run the test and the sim suite**

Run: `python -m pytest tests -q`
Expected: all pass.

- [ ] **Step 6: Commit**

```bash
git add requirements-cad.txt .gitignore tests/cad cad/part.py cad/render.py
git commit -m "feat(cad): toolchain pin, BuiltPart record and MuJoCo renderer"
```

---

### Task 5: Fastener and bearing helpers

**Files:**
- Create: `cad/fasteners.py`
- Test: `tests/cad/test_fasteners.py`

**Interfaces:**
- Produces (every cutter is built at the origin along +z, for the caller to locate and subtract):
  - `screw_length(grip: float) -> int`: smallest `M3_LENGTHS` entry ≥ grip + `M3_NUT_H` + `M3_PROTRUDE`; `ValueError` if none
  - `clearance_hole(depth: float) -> Part` (Ø `M3_CLEAR`)
  - `counterbore(depth: float) -> Part` (Ø `M3_HEAD_D + FIT_SLIP`)
  - `nut_pocket() -> Part` (hex `M3_NUT_AF` across flats, `M3_NUT_DEPTH` deep, open at z = 0)
  - `nut_slot(length: float) -> Part` (hex-width slot open toward +x, for side-loaded nuts)
  - `bearing_seat(depth: float = BRG_W) -> Part` (Ø `BRG_OD + FIT_PRESS`)
  - `nut_wall_violations(solid: Part, pockets: list[Location]) -> list[int]`: indices of pockets
    with less than `M3_NUT_WALL` of material around them; the open face doesn't count

- [ ] **Step 1: Write the failing tests**

```python
def test_screw_length():
    assert screw_length(5.0) == 8 and screw_length(10.0) == 16
    with pytest.raises(ValueError):
        screw_length(40.0)

def test_nut_pocket_size():
    bb = nut_pocket().bounding_box()
    assert sorted([bb.size.X, bb.size.Y]) == pytest.approx([5.8, 5.8 / math.cos(math.radians(30))], abs=0.01)
    assert bb.size.Z == pytest.approx(2.8)

def test_bearing_seat_diameter():
    assert bearing_seat().bounding_box().size.X == pytest.approx(10.2)

def test_nut_wall_check():
    block = Box(20, 20, 10, align=(Align.CENTER, Align.CENTER, Align.MIN))
    centred = Location((0, 0, 0))
    near_edge = Location((10 - 1 - 2.9, 0, 0))   # 1 mm of wall left
    assert nut_wall_violations(block - nut_pocket().moved(centred), [centred]) == []
    assert nut_wall_violations(block - nut_pocket().moved(near_edge), [near_edge]) == [0]
```

- [ ] **Step 2: Run them to verify they fail**

Run: `python -m pytest tests/cad/test_fasteners.py -v`
Expected: FAIL with `ModuleNotFoundError: No module named 'cad.fasteners'`

- [ ] **Step 3: Implement `cad/fasteners.py`**

Nut-wall check: for each pocket, a hex prism grown by `M3_NUT_WALL` across flats and in depth
(not past the open face), minus the pocket, minus the solid, must have volume < 0.01 mm³.

- [ ] **Step 4: Run them to verify they pass**

Run: `python -m pytest tests/cad/test_fasteners.py -v`
Expected: 4 passed

- [ ] **Step 5: Commit**

```bash
git add cad/fasteners.py tests/cad/test_fasteners.py
git commit -m "feat(cad): M3 and bearing helpers with nut-wall check"
```

---

### Task 6: Servo models and bought parts

**Files:**
- Create: `cad/vendor_parts.py`, `cad/vendor/MANIFEST.md`
- Modify: `cad/params.py` (add `ServoGeom`, `STS3215_GEOM`, `STS3250_GEOM`, `VendorSpec`, `VENDOR`)
- Test: `tests/cad/test_vendor_parts.py`

**Interfaces:**
- Produces, in `cad.params`:
  ```python
  class ServoGeom(NamedTuple):
      body: tuple[float, float, float]   # housing L, W, H
      shaft_from_end: float              # output axis to the near short end
      horn_d: float
      horn_h: float                      # horn top above the housing top
      horn_bolt_circle: float
      horn_bolts: int
      idler_boss_d: float                # back-side boss, 0 if none
      idler_boss_h: float
      case_holes: tuple[tuple[float, float, float], ...]   # in the servo frame
      case_hole_d: float
      cable_exit: tuple[float, float, float]               # connector, servo frame
  class VendorSpec(NamedTuple):
      file: str                          # in cad/vendor/, "" if none
      size: tuple[float, float, float]   # datasheet box
      mass_g: float
      align: tuple[tuple[float, float, float], tuple[float, float, float]]  # STEP -> part frame: translate mm, rotate deg XYZ
      source: str                        # where the numbers come from; "estimate" when guessed
  VENDOR: dict[str, VendorSpec]
  ```
  Servo frame: origin on the output axis at the housing top face, +z out of the shaft, +x along
  the long side from the shaft toward the far end. Other bought parts: origin at the bottom-face
  centre, +z up, `size` given as (x, y, z) in that frame.
- In `cad.vendor_parts`: `@dataclass(frozen=True) class VendorPart(name: str, solid: Shape, mass_g: float, from_step: bool, source: str)`;
  `load(name: str) -> VendorPart` (cached; aligned STEP if the file exists, else the datasheet
  box placed in the same frame; `KeyError` for unknown names); `VENDOR_DIR: Path`.
- `VENDOR` keys and starting values (size mm, mass g); "estimate" ones go in the README:
  `sts3215` 45.2 × 24.7 × 35, 55 (datasheet); `sts3250` 45.22 × 24.72 × 35, 74.5 (retailer);
  `d500` 54 × 46.29 × 35, 45 (vendor); `battery` 70 (fore–aft) × 110 × 56, 690 (brief);
  `jetson` 100 × 79 × 60, 175 (estimate until the STEP and NVIDIA's figure);
  `esp32` 55 × 28 × 13, 10; `servo_adapter` 65 × 35 × 15, 20; `buck_servo` 65 × 45 × 30, 60;
  `buck_jetson` 50 × 30 × 20, 25; `bno085` 25 × 20 × 5, 3; `kill_switch` 30 × 22 × 25, 20;
  `fuse` 40 × 15 × 15, 10; `xt60` 16 × 8 × 16, 4 (all estimates).

- [ ] **Step 1: Find the STEP sources and ask the user**

Look up: STS3215 in TheRobotStudio's SO-ARM100 GitHub repository; STS3250 from Feetech or its
distributors; D500 from the Waveshare D500 wiki's "3D model" resource. In one message, list each
file with URL and size and ask which to download. Ask the user to download the Jetson Orin Nano
developer kit STEP from NVIDIA's Jetson Download Center into
`cad/vendor/jetson_orin_nano_devkit.step`. If no STS3250 STEP exists, ask the user either to
measure one of their STS3250s (horn diameter and bolt circle, shaft-to-end distance, case hole
positions, back boss) or to approve using the STS3215 housing after comparing the two servos.
Continue with datasheet boxes for anything not yet available.

- [ ] **Step 2: Write the failing tests**

```python
def test_missing_step_falls_back_to_box(tmp_path, monkeypatch):
    monkeypatch.setattr(vendor_parts, "VENDOR_DIR", tmp_path)
    vendor_parts.load.cache_clear()
    vp = vendor_parts.load("sts3215")
    assert not vp.from_step and vp.mass_g == 55.0
    s = vp.solid.bounding_box().size
    assert (s.X, s.Y, s.Z) == pytest.approx(P.STS3215_GEOM.body, abs=0.01)

@pytest.mark.parametrize("name", ["sts3215", "sts3250", "d500", "jetson"])
def test_step_matches_datasheet(name):
    vp = vendor_parts.load(name)
    if not vp.from_step:
        pytest.skip(f"{name}: no STEP yet")
    s = vp.solid.bounding_box().size
    assert (s.X, s.Y, s.Z) == pytest.approx(P.VENDOR[name].size, abs=0.5)

def test_servo_frame_convention():
    vp = vendor_parts.load("sts3215")
    far_end = P.STS3215_GEOM.body[0] - P.STS3215_GEOM.shaft_from_end
    assert not vp.solid.is_inside((far_end - 5, 0, 1)) and vp.solid.is_inside((5, 0, -5))
    assert vp.solid.bounding_box().min.X == pytest.approx(-P.STS3215_GEOM.shaft_from_end, abs=0.5)

def test_unknown_part():
    with pytest.raises(KeyError):
        vendor_parts.load("nope")
```

(`test_step_matches_datasheet` compares the housing only: set `VENDOR[...].size` to the housing
box, horn and cables excluded, when aligning.)

- [ ] **Step 3: Run them to verify they fail**

Run: `python -m pytest tests/cad/test_vendor_parts.py -v`
Expected: FAIL with `ModuleNotFoundError: No module named 'cad.vendor_parts'`

- [ ] **Step 4: Implement, align and measure**

Implement `vendor_parts.py`. For each downloaded STEP, find the `align` transform, render it
(`render_png`), and record its `ServoGeom` values from the model. Before then, `ServoGeom`
holds datasheet estimates marked `# estimate`. Write `MANIFEST.md`: file, source URL, date,
sha256, license if stated.

- [ ] **Step 5: Run them to verify they pass**

Run: `python -m pytest tests/cad/test_vendor_parts.py -v`
Expected: all pass or skip; no failures.

- [ ] **Step 6: Commit (STEP files stay untracked)**

```bash
git add cad/params.py cad/vendor_parts.py cad/vendor/MANIFEST.md tests/cad/test_vendor_parts.py
git commit -m "feat(cad): servo geometry and bought parts from STEP or datasheet"
```

---

### Task 7: Femur link

**Files:**
- Create: `cad/parts/__init__.py`, `cad/parts/femur.py`
- Test: `tests/cad/test_femur.py`

**Interfaces:**
- Consumes: `BuiltPart` (Task 4), `cad.fasteners` (Task 5), `vendor_parts.load`, `STS3250_GEOM`, `STS3215_GEOM` (Task 6).
- Produces: in `cad.parts`, `PART_COUNTS: dict[str, int]` (here `{"femur": 6}`, extended by
  later tasks) and `build_all() -> dict[str, BuiltPart]`; `cad.parts.femur.build() -> BuiltPart`
  (cached) with datums `"femur_axis"` (Axis through the origin along y), `"knee_axis"` (Axis
  through (`FEMUR_LEN`, 0, 0) along y), `"femur_bearing"` (Location of the proximal bearing
  centre), `"tibia_servo"` (Location of the knee STS3215's servo frame) and `"knee_axle"`
  (Location of the knee idler axle screw).

Design requirements:
- Proximal clevis around the STS3250 (held by the coxa bracket, Task 8): one cheek bolts to the
  STS3250 horn with the supplied screws on the `horn_bolt_circle`; the other cheek holds a 623
  `bearing_seat` coaxial with the femur axis, running on an M3 axle anchored in the coxa bracket.
- Distal end holds the tibia STS3215 with its output axis on the knee axis (supplied case
  screws), plus an M3 idler axle boss coaxial with the knee on the side opposite that servo's
  horn. The femur owns this axle's screw and nut.
- Ribbed or I-section along the link; walls ≥ `MIN_WALL`; a bus-cable channel with clip points
  along the link.
- `print_class = "link"`, PETG, printed flat on a side face.

- [ ] **Step 1: Write the failing tests**

```python
@pytest.fixture(scope="module")
def femur():
    return femur_mod.build()

def test_axes(femur):
    assert femur.datums["femur_axis"].position.to_tuple() == pytest.approx((0, 0, 0))
    assert femur.datums["knee_axis"].position.to_tuple() == pytest.approx((P.FEMUR_LEN, 0, 0))

def test_bearing_seat_is_open(femur):
    c = femur.datums["femur_bearing"].position
    assert not femur.solid.is_inside(c)
    assert femur.solid.is_inside(c + Vector(0, 0, P.BRG_OD / 2 + 1.5))

def test_tibia_servo_fits(femur):
    servo = vendor_parts.load("sts3215").solid.moved(femur.datums["tibia_servo"])
    assert (femur.solid & servo).volume < 1.0

def test_prints_flat_in_bed(femur):
    bb = femur.solid.moved(femur.print_location).bounding_box()
    assert bb.min.Z == pytest.approx(0, abs=1e-6)
    assert max(bb.size.X, bb.size.Y, bb.size.Z) <= P.BED[0] - P.BED_MARGIN * 2

def test_nut_walls_and_bom(femur):
    assert nut_wall_violations(femur.solid, femur.nut_pockets) == []
    assert femur.nuts == len(femur.nut_pockets) and femur.screws
```

- [ ] **Step 2: Run them to verify they fail**

Run: `python -m pytest tests/cad/test_femur.py -v`
Expected: FAIL with `ModuleNotFoundError: No module named 'cad.parts'`

- [ ] **Step 3: Implement `cad/parts/__init__.py` and `cad/parts/femur.py`**

- [ ] **Step 4: Run them to verify they pass**

Run: `python -m pytest tests/cad/test_femur.py -v`
Expected: 5 passed

- [ ] **Step 5: Render and measure**

Run: `python -m cad.render cad.parts.femur`
Expected: four PNGs in `cad/out/renders/`; look at them. Put the printed bounding box, volume and
mass estimate in the task report.

- [ ] **Step 6: Commit**

```bash
git add cad/parts/__init__.py cad/parts/femur.py tests/cad/test_femur.py
git commit -m "feat(cad): femur link"
```

---

### Task 8: Coxa bracket

**Files:**
- Create: `cad/parts/coxa_bracket.py`
- Modify: `cad/parts/__init__.py` (`"coxa_bracket": 6`)
- Test: `tests/cad/test_coxa_bracket.py`

**Interfaces:**
- Consumes: Tasks 4–7.
- Produces: `cad.parts.coxa_bracket.build() -> BuiltPart` with datums `"yaw_axis"` (Axis through
  the origin along z), `"femur_axis"` (Axis through (`COXA_LEN`, 0, 0) along y),
  `"femur_servo"` (Location of the STS3250's servo frame), `"coxa_horn"` (Location where the
  coxa STS3215's horn face mates), `"coxa_idler"` (Location of the coxa bearing seat centre).

Design requirements:
- A C around the body plate edge: the horn arm bolts to the coxa STS3215 horn; the idler arm
  carries a 623 `bearing_seat` coaxial with the yaw axis, running on an M3 axle anchored in the
  bottom plate (Task 11 owns that axle's screw and nut).
- Holds the STS3250 with its output axis on the femur axis (supplied case screws), its long side
  horizontal, plus the femur idler axle boss opposite the STS3250 horn. The bracket owns the
  femur axle's screw and nut.
- Nothing below `BODY_FLOOR`, counterbored heads included.
- Bus-cable clip points from the coxa servo to the femur servo.
- `print_class = "link"`, PETG.

- [ ] **Step 1: Write the failing tests**

Same shape as Task 7 (axes, bed fit, nut walls and BOM, STS3250 at `"femur_servo"` with no
interference), plus:

```python
def test_above_body_floor(bracket):
    assert bracket.solid.bounding_box().min.Z >= P.BODY_FLOOR - 1e-6

@pytest.mark.parametrize("femur_deg", range(-60, 91, 15))
def test_femur_clears_bracket(bracket, femur_deg):
    femur = femur_mod.build().solid.moved(
        Location((P.COXA_LEN, 0, 0)) * Location((0, 0, 0), (0, -femur_deg, 0)))
    servo = vendor_parts.load("sts3250").solid.moved(bracket.datums["femur_servo"])
    assert (femur & bracket.solid).volume < 1.0
    assert (femur & servo).volume < 1.0
```

(The femur's rotation about −y by `femur_deg` is a rotation about +y by `−femur_deg`; check the
sign against `hexapod.kinematics.leg_fk` in Task 10.)

- [ ] **Step 2: Run them to verify they fail**

Run: `python -m pytest tests/cad/test_coxa_bracket.py -v`
Expected: FAIL with `ModuleNotFoundError`

- [ ] **Step 3: Implement `cad/parts/coxa_bracket.py`**

- [ ] **Step 4: Run them to verify they pass**

Run: `python -m pytest tests/cad/test_coxa_bracket.py tests/cad/test_femur.py -v`
Expected: all pass.

- [ ] **Step 5: Render and measure**

Run: `python -m cad.render cad.parts.coxa_bracket`; report bounding box, volume, mass estimate
and the bracket's lowest z.

- [ ] **Step 6: Commit**

```bash
git add cad/parts/coxa_bracket.py cad/parts/__init__.py tests/cad/test_coxa_bracket.py
git commit -m "feat(cad): coxa bracket carrying the femur servo"
```

---

### Task 9: Tibia and foot cap

**Files:**
- Create: `cad/parts/tibia.py`, `cad/parts/foot_cap.py`
- Modify: `cad/parts/__init__.py` (`"tibia": 6`, `"foot_cap": 6`)
- Test: `tests/cad/test_tibia.py`

**Interfaces:**
- Produces: `cad.parts.tibia.build()` with datums `"knee_axis"` (Axis through the origin along y),
  `"foot_centre"` (Vector (0, 0, −(`TIBIA_LEN − FOOT_R`))) and `"cap_bolt"` (Location);
  `cad.parts.foot_cap.build()` (in the tibia frame, `material = "TPU"`, `print_class = "foot"`)
  with datum `"foot_centre"`.

Design requirements:
- Knee clevis: one cheek bolts to the tibia STS3215 horn (servo held by the femur); the other
  cheek holds a 623 `bearing_seat` on the femur's knee axle.
- I-beam or ribbed section, stiffness first; printed flat on its side; `print_class = "link"`.
- A cable clip near the knee so the tibia servo's lead can't snag.
- Tip spigot for the TPU cap: press fit (`FIT_PRESS`) plus one M3 cross-bolt whose nut sits in a
  PETG `nut_slot` in the spigot (the tibia owns this screw and nut).
- Cap: hemispherical tip of radius `FOOT_R` centred on `"foot_centre"`, walls ≥ 2 mm.

- [ ] **Step 1: Write the failing tests**

Axes, bed fit, nut walls and BOM for both parts (as in Task 7), plus:

```python
def test_contact_point_on_cap_surface(cap):
    c = cap.datums["foot_centre"]
    assert cap.solid.is_inside(c - Vector(0, 0, P.FOOT_R - 0.5))
    assert not cap.solid.is_inside(c - Vector(0, 0, P.FOOT_R + 0.5))

def test_cap_and_tibia_do_not_overlap(tibia, cap):
    assert (tibia.solid & cap.solid).volume < 1.0

@pytest.mark.parametrize("knee_deg", range(30, 161, 10))
def test_tibia_clears_femur_end(knee_deg):
    ...  # tibia posed about the knee axis at sim tibia = knee_deg - 90 vs femur part and knee STS3215: volume < 1.0
```

- [ ] **Step 2: Run them to verify they fail**

Run: `python -m pytest tests/cad/test_tibia.py -v`
Expected: FAIL with `ModuleNotFoundError`

- [ ] **Step 3: Implement `cad/parts/tibia.py` and `cad/parts/foot_cap.py`**

- [ ] **Step 4: Run them to verify they pass**

Run: `python -m pytest tests/cad -v`
Expected: all pass.

- [ ] **Step 5: Render and measure both parts**

Run: `python -m cad.render cad.parts.tibia` and `python -m cad.render cad.parts.foot_cap`.

- [ ] **Step 6: Commit**

```bash
git add cad/parts/tibia.py cad/parts/foot_cap.py cad/parts/__init__.py tests/cad/test_tibia.py
git commit -m "feat(cad): tibia and TPU foot cap"
```

---

### Task 10: One leg, posed and swept

**Files:**
- Create: `cad/leg.py`
- Test: `tests/cad/test_leg.py`

**Interfaces:**
- Consumes: Tasks 6–9; `cad.stances.STANCES`; `hexapod.kinematics.leg_fk` (test only).
- Produces:
  - `link_solids() -> dict[str, list[tuple[str, Shape]]]`: in link frames; `"coxa"` = bracket +
    STS3250, `"femur"` = femur + knee STS3215, `"tibia"` = tibia + foot cap
  - `link_locations(angles_deg: Sequence[float]) -> dict[str, Location]`: link frames in the
    leg frame, matching `hexapod.kinematics.leg_fk`: coxa = Rz(coxa); femur = coxa ·
    T(`COXA_LEN`, 0, 0) · R about −y by femur; tibia = femur · T(`FEMUR_LEN`, 0, 0) · R about −y
    by tibia
  - `posed(angles_deg) -> list[tuple[str, Shape]]`
  - `foot_centre(angles_deg) -> Vector`
  - `keep_outs(angles_deg) -> list[Shape]`: a `CABLE_LOOP_D` cylinder beside each pitch joint
    on its idler side, for the bus-cable slack loop
  - `rom_report(step_deg: float = 10) -> dict[str, float]` with keys `"femur_min"`,
    `"femur_max"`, `"knee_min"`, `"knee_max"` (brief convention): the reachable limits
    without collision, capped at the parameter ranges

- [ ] **Step 1: Write the failing tests**

```python
@pytest.mark.parametrize("name", ["walk", "low", "tall"])
def test_foot_matches_sim_fk(name):
    a = STANCES[name].sim_angles_deg()
    sim = leg_fk(np.radians(a), RobotConfig(mass_props=None)) * 1000
    assert tuple(leg.foot_centre(a)) == pytest.approx(tuple(sim), abs=0.5)

@pytest.mark.parametrize("femur,knee", [(f, k) for f in (-60, -20, 30, 68, 90) for k in (33, 60, 100, 160)])
def test_no_self_collision_over_gait_range(femur, knee):
    solids = leg.posed((0, femur, knee - 90))
    # pairs from different links: intersection volume < 1.0; keep-outs hit by nothing

def test_rom_covers_the_gait():
    r = leg.rom_report()
    assert r["knee_min"] <= 33 and r["femur_max"] >= 68
```

- [ ] **Step 2: Run them to verify they fail**

Run: `python -m pytest tests/cad/test_leg.py -v`
Expected: FAIL with `ModuleNotFoundError: No module named 'cad.leg'`

- [ ] **Step 3: Implement `cad/leg.py`**

Prefilter pairs by bounding box before boolean intersection; it dominates run time.

- [ ] **Step 4: Run them to verify they pass**

Run: `python -m pytest tests/cad/test_leg.py -v`
Expected: all pass. Write `rom_report()` to `cad/out/rom.json`.

- [ ] **Step 5: Render the leg at the three stances**

Render `posed(...)` for walk, low and tall (iso and side views) to `cad/out/renders/leg_<stance>_<view>.png`.

- [ ] **Step 6: Commit**

```bash
git add cad/leg.py tests/cad/test_leg.py
git commit -m "feat(cad): leg assembly with FK match and range-of-motion sweep"
```

- [ ] **Step 7: Checkpoint**

The controller shows the user the leg renders, part sizes and masses, and `rom.json`, and waits
for a go-ahead.

---

### Task 11: Body plates and hip mounts

**Files:**
- Create: `cad/parts/body_bottom.py`, `cad/parts/body_top.py`, `cad/parts/body_spacer.py`, `cad/body.py`
- Modify: `cad/parts/__init__.py` (counts; split plates count as separate part names)
- Test: `tests/cad/test_body.py`

**Interfaces:**
- Consumes: Tasks 5–10; `hexapod.config.leg_mounts` for hip positions and yaws (via `RobotConfig(mass_props=None)`, ×1000).
- Produces, in `cad.body`:
  - `hip_location(leg: str) -> Location`: the leg frame in the body frame (hip xy, z = 0, yaw)
  - `body_solids(battery_x: float | None = None) -> list[tuple[str, Shape, str]]`: (label,
    solid, kind) in the body frame, kind `"printed:<part>"` or `"vendor:<name>"`; this task
    adds the plates, spacers and six coxa STS3215s; Task 12 adds the components

Design requirements:
- Bottom and top plates sandwich the coxa STS3215s, whose output axes are the hip yaw axes.
  Spacer walls are tied with through-bolts.
- Lowest-point budget at the hips: the coxa bracket's idler arm underside sits at `BODY_FLOOR`
  with its axle head counterbored; the bottom plate's underside is above the arm's top + 1 mm.
  No screw head or nut protrudes below any underside.
- The bottom plate holds the six coxa idler axles (it owns those screws and nuts).
- Each plate is one part if it fits the bed, otherwise split at x = 0 with a bolted lap joint.
- The top plate's front centre carries the arm pad: `ARM_MOUNT_HOLES` × `M3_CLEAR` on an
  `ARM_MOUNT_PITCH` square, local ribs into both plates, and a cable pass-through.
- Rear opening for the battery to slide out (Task 12 fits the rail).

- [ ] **Step 1: Write the failing tests**

```python
def test_nothing_below_body_floor():
    for label, solid, _ in body.body_solids():
        assert solid.bounding_box().min.Z >= P.BODY_FLOOR - 1e-6, label

@pytest.mark.parametrize("leg", LEG_NAMES)
def test_coxa_servo_on_hip_axis(leg):
    ...  # the coxa STS3215's output axis passes through the hip xy within 0.1 mm

@pytest.mark.parametrize("coxa", (-45, -20, 0, 20, 45))
def test_coxa_bracket_clears_body(coxa):
    ...  # the bracket and STS3250 posed at each hip with this coxa angle vs plates and spacers: volume < 1.0

def test_arm_pad_hole_pattern():
    ...  # four M3_CLEAR holes on a 40 mm square centred on y = 0 at the front of the top plate

def test_plates_fit_bed_and_nut_walls():
    ...  # every body part: print pose within the bed, nut_wall_violations == []
```

- [ ] **Step 2: Run them to verify they fail**

Run: `python -m pytest tests/cad/test_body.py -v`
Expected: FAIL with `ModuleNotFoundError`

- [ ] **Step 3: Implement the plates, spacers and `cad/body.py`**

- [ ] **Step 4: Run them to verify they pass**

Run: `python -m pytest tests/cad -v`
Expected: all pass.

- [ ] **Step 5: Render and measure**

Render the bare body (iso, top, front) and report plate sizes and how they split.

- [ ] **Step 6: Commit**

```bash
git add cad/parts/body_*.py cad/body.py cad/parts/__init__.py tests/cad/test_body.py
git commit -m "feat(cad): body plates, spacers, hip mounts and arm pad"
```

---

### Task 12: Battery, electronics and lidar

**Files:**
- Create: `cad/parts/battery_rail.py`, `cad/parts/battery_latch.py`, `cad/parts/deck.py`, `cad/parts/lidar_mast.py`
- Modify: `cad/params.py` (add `COMPONENT_POS`, `BATT_X`, `BATT_X_MIN`, `BATT_X_MAX`,
  `D500_SCAN_H`, `ARM_KEEPOUT`), `cad/body.py`, `cad/parts/__init__.py`
- Test: `tests/cad/test_components.py`

**Interfaces:**
- Produces: `COMPONENT_POS: dict[str, tuple[float, float, float, float]]` (x, y, z of the part
  origin, yaw deg) for every `VENDOR` key except the servos; `BATT_X_MAX − BATT_X_MIN ≥ BATT_RAIL_TRAVEL`;
  `D500_SCAN_H` (scan plane above the D500 base, from its STEP or datasheet);
  `ARM_KEEPOUT: tuple[float, float, float]` (box above the arm pad, default 80 × 80 × 150);
  `body_solids(battery_x)` now includes every component, the rail, latch, deck and mast;
  `lidar_scan_z() -> float` and `leg_max_z() -> float` in `cad.body`.

Design requirements: brief §6 and the spec's Mechanical architecture section. The battery sits
on the rail at the rear, leads toward +x, and slides out toward −x. The deck carries the Jetson
(fan face clear by `AIRFLOW_GAP`), the ESP32 beside it, the servo adapter plus an empty
reserved box of the same size, and the bucks in the airflow. The BNO085 goes on the bottom
plate. The kill switch sits on the rear outer face. The fuse and XT60s go near the battery's
front. The lidar is topmost; the mast height is computed, and is zero when the deck already
clears the legs.

- [ ] **Step 1: Write the failing tests**

```python
def test_components_do_not_overlap(): ...           # pairwise volume < 1.0, keep-out boxes included
def test_battery_slides_out():
    ...  # battery box swept from BATT_X to beyond the rear of the body hits nothing but the rail
def test_battery_rail_travel():
    assert P.BATT_X_MAX - P.BATT_X_MIN >= P.BATT_RAIL_TRAVEL
def test_esp32_near_jetson(): ...                   # centre distance <= 60 mm
def test_imu_near_centre():
    x, y, *_ = P.COMPONENT_POS["bno085"]; assert math.hypot(x, y) <= 15.0
def test_jetson_airflow(): ...                     # box of AIRFLOW_GAP over the fan face is empty
def test_kill_switch_reachable(): ...              # its outer face lies on the body's outer bounding box within 1 mm
def test_arm_keepout_empty(): ...                  # nothing but the pad inside ARM_KEEPOUT above the pad
def test_lidar_unobstructed():
    assert body.lidar_scan_z() >= body.leg_max_z() + P.LIDAR_CLEARANCE
    assert all(s.bounding_box().max.Z <= body.lidar_scan_z() for l, s, k in body.body_solids() if k != "vendor:d500")
def test_still_nothing_below_body_floor(): ...      # Task 11's check over the full body
```

`leg_max_z()` takes the highest posed leg point over the low, walk and tall heights at the sim's
stance reach (165 mm) and at the brief's reaches, each at stride ends ±40 mm and at the top of a
30 mm step. Angles come from `hexapod.kinematics.leg_ik`.

- [ ] **Step 2: Run them to verify they fail**

Run: `python -m pytest tests/cad/test_components.py -v`
Expected: FAIL

- [ ] **Step 3: Implement the parts, the placements and the body additions**

- [ ] **Step 4: Run them to verify they pass**

Run: `python -m pytest tests/cad -v`
Expected: all pass.

- [ ] **Step 5: Render** the full body with components (iso, top, rear).

- [ ] **Step 6: Commit**

```bash
git add cad/parts cad/body.py cad/params.py tests/cad/test_components.py
git commit -m "feat(cad): battery rail, electronics deck and lidar placement"
```

---

### Task 13: Whole robot and its checks

**Files:**
- Create: `cad/assembly.py`, `cad/checks.py`
- Test: `tests/cad/test_assembly.py`

**Interfaces:**
- Produces:
  - `cad.assembly`: `@dataclass(frozen=True) class Placed(label: str, solid: Shape, link: str, kind: str)`
    with `link` either `"torso"` or `"{LEG}_{coxa|femur|tibia}"`;
    `robot(stance: str = "walk", coxa_deg: Mapping[str, float] | None = None, battery_x: float | None = None) -> list[Placed]`
    with the body frame placed so the femur axes are at z = 0 and the ground at z = −stance height;
    `assembly_compound(stance: str = "walk") -> Compound` (labelled children for STEP)
  - `cad.checks`: `@dataclass class CheckResult(name: str, ok: bool, value: str, hard: bool)`;
    `ground_clearance(stance: str) -> float` (mm, ground to the lowest torso point);
    `adjacent_leg_clearance(stance: str) -> float` (mm, minimum over coxa sweeps);
    `arm_lidar_shadow_deg() -> float` (reported, not hard: the azimuth span `ARM_KEEPOUT` would
    block if the arm reaches the scan plane);
    `run_all() -> list[CheckResult]`, gathering every check from Tasks 4–15 (parts call into
    their modules; Tasks 14–15 add theirs)

- [ ] **Step 1: Write the failing tests**

```python
def test_ground_clearance_walking():
    assert checks.ground_clearance("walk") >= P.GROUND_CLEARANCE_MIN

def test_ground_clearance_low_reported():
    assert checks.ground_clearance("low") == pytest.approx(P.LOW_HEIGHT + P.BODY_FLOOR, abs=1.0)

@pytest.mark.parametrize("stance", ["walk", "low", "tall"])
def test_adjacent_legs_never_touch(stance):
    assert checks.adjacent_leg_clearance(stance) > 0

def test_feet_on_ground_at_each_stance(): ...   # every foot contact point at z = -height within 0.5 mm
```

`adjacent_leg_clearance`: each leg sweeps its coxa −45…45° in 15° steps with its neighbours at
the stance; then again with neighbours at opposite tripod stride extremes (±40 mm at the stance
reach, angles from `leg_ik`). Legs are also checked against the body over the same sweeps.

- [ ] **Step 2: Run them to verify they fail**

Run: `python -m pytest tests/cad/test_assembly.py -v`
Expected: FAIL

- [ ] **Step 3: Implement `cad/assembly.py` and `cad/checks.py`**

- [ ] **Step 4: Run them to verify they pass**

Run: `python -m pytest tests/cad -v`
Expected: all pass.

- [ ] **Step 5: Render** the robot at walk (iso, front, top, side), low and tall (iso).

- [ ] **Step 6: Commit**

```bash
git add cad/assembly.py cad/checks.py tests/cad/test_assembly.py
git commit -m "feat(cad): whole-robot assembly with clearance and collision checks"
```

- [ ] **Step 7: Checkpoint**

The controller shows the user the robot renders and the check table, and waits for a go-ahead.

---

### Task 14: Mass report and the sim on CAD masses

**Files:**
- Create: `cad/mass_report.py`, `cad/out/mass_properties.json` (generated, committed)
- Test: `tests/cad/test_mass_report.py`

**Interfaces:**
- Consumes: `cad.assembly`, `cad.body`, `cad.leg`, `hexapod.cad_props.dump_mass_properties` and
  its `Inertial` / `CadMassProperties` (Task 3).
- Produces, in `cad.mass_report`:
  - `solid_inertial(solid: Shape, density_kg_m3: float) -> Inertial`: OCP
    `BRepGProp.VolumeProperties_s` into `GProp_GProps`; mass from volume, CoM from
    `CentreOfMass()`, inertia from `MatrixOfInertia()` (about the CoM, unit density) × density,
    converted from mm to m
  - `effective_density(part: BuiltPart) -> float` (kg/m³): material density ×
    (f + (1 − f) × infill), with f = min(1, area × walls × `PRINT_LINE_W` / volume)
  - `vendor_inertial(vp: VendorPart, loc: Location) -> Inertial`: its solid's (or box's) shape
    scaled to `mass_g`
  - `combine(items: Sequence[Inertial]) -> Inertial` (parallel-axis theorem)
  - `link_inertials(battery_x: float | None = None) -> dict[str, Inertial]` with keys `"torso"`
    (body frame; includes `MASS_WIRING_ALLOWANCE_G` spread over the body box), `"coxa"`,
    `"femur"`, `"tibia"` (link frames)
  - `com_report() -> dict[str, dict]` with keys `"no_arm"`, `"arm"`, `"arm_battery_rearmost"`,
    each `{"com_mm": [3], "tripod_margin_mm": float}` at the walk stance; the arm adds `ARM_MASS`
    at the pad centre + `ARM_COM_OFFSET`; the tripod margin is the CoM's smallest distance inside
    either tripod's support triangle
  - `write(json_path: Path, md_path: Path) -> CadMassProperties`: also sets `torso_box_center`
    / `torso_box_half` from the bounding box of `body_solids()` (m), `total_mass` = torso + 6 ×
    (coxa + femur + tibia), and the hash from `params_sha256()`; the Markdown holds per-link and
    total numbers and the `com_report()` table

- [ ] **Step 1: Write the failing tests**

```python
def test_box_inertia():
    i = solid_inertial(Box(10, 20, 30), 1000.0)
    m = 6e-6
    assert i.mass == pytest.approx(m)
    assert i.inertia[0] == pytest.approx(m * (0.02**2 + 0.03**2) / 12, rel=1e-6)

def test_combine_parallel_axis(): ...   # two equal boxes 100 mm apart on x: Iyy = 2 * own + 2 * m * 0.05**2

def test_effective_density_cube():
    f = min(1, 6 * 400 * 5 * 0.42 / 8000)   # 20 mm cube, link settings
    assert effective_density(cube_part) == pytest.approx(1270 * (f + (1 - f) * 0.40), rel=1e-6)

def test_json_round_trip_and_fresh(tmp_path):
    props = mass_report.write(tmp_path / "m.json", tmp_path / "m.md")
    assert load_mass_properties(tmp_path / "m.json") == props and not props.is_stale()
    assert 2.5 < props.total_mass < 5.5

def test_com_centred_without_arm():
    c = com_report()["no_arm"]["com_mm"]
    assert abs(c[0]) <= 10 and abs(c[1]) <= 10
```

(`cube_part` is a `BuiltPart` wrapping `Box(20, 20, 20)`, PETG, print class `"link"`.)

- [ ] **Step 2: Run them to verify they fail**

Run: `python -m pytest tests/cad/test_mass_report.py -v`
Expected: FAIL

- [ ] **Step 3: Implement `cad/mass_report.py`**

If `test_com_centred_without_arm` fails, move the default `BATT_X` (within the rail) and the
component placements, which is what the rail is for. Don't loosen the test.

- [ ] **Step 4: Run them to verify they pass**

Run: `python -m pytest tests/cad/test_mass_report.py -v`
Expected: all pass.

- [ ] **Step 5: Generate the committed JSON and run the sim on it**

Run: `python -c "from cad import mass_report as m; from pathlib import Path; m.write(Path('cad/out/mass_properties.json'), Path('cad/out/mass_report.md'))"`
then `python -m pytest tests -q`
Expected: all pass, `test_committed_props_are_fresh` now runs and passes. Walking-test failures
are real: debug them with superpowers:systematic-debugging and report.

- [ ] **Step 6: Commit**

```bash
git add cad/mass_report.py tests/cad/test_mass_report.py cad/out/mass_properties.json
git commit -m "feat(cad): mass, CoM and inertia report; sim uses CAD masses"
```

---

### Task 15: Stiffness check

**Files:**
- Create: `cad/stiffness.py`
- Test: `tests/cad/test_stiffness.py`

**Interfaces:**
- Produces:
  - `section_second_moment(solid: Shape, plane: Plane, axis: Vector, skin_only: bool = True) -> float`:
    mm⁴ about the section's centroid, bending about `axis`. The skin is the section face minus its
    inward 2D offset by walls × `PRINT_LINE_W`; when the offset fails or vanishes, the whole
    section counts as solid.
  - `foot_deflection_mm(stance: str = "low") -> float`: vertical foot force
    F = `FEMUR_LOAD_NM / (LOW_REACH / 1000) × SHOCK_FACTOR` (33 N); stations every 5 mm along the
    femur and tibia axes; δ = Σ F·d(s)²·Δs / (`PETG_E`·I(s)), with d the horizontal lever from
    the station to the foot in the leg plane and I about the joint-parallel axis. Bracket and
    servo compliance are ignored; the README says so.
  - `cad.checks.run_all()` includes it as a hard check against `DEFLECTION_MAX`.

- [ ] **Step 1: Write the failing tests**

```python
def test_square_section():
    bar = Box(100, 10, 10, align=(Align.MIN, Align.CENTER, Align.CENTER))
    i = section_second_moment(bar, Plane.YZ.offset(50), Vector(0, 1, 0), skin_only=False)
    assert i == pytest.approx(10 * 10**3 / 12, rel=0.01)

def test_cantilever_matches_formula(): ...   # the integration helper on that bar vs F*L^3/(3*E*I) within 2 %

def test_leg_is_stiff_enough():
    assert foot_deflection_mm("low") < P.DEFLECTION_MAX
```

- [ ] **Step 2: Run them to verify they fail**

Run: `python -m pytest tests/cad/test_stiffness.py -v`
Expected: FAIL

- [ ] **Step 3: Implement `cad/stiffness.py`**

If `test_leg_is_stiff_enough` fails, stiffen the weakest link section (the tibia first), re-run
the Task 7–13 tests, then regenerate the JSON (Task 14 Step 5).

- [ ] **Step 4: Run them to verify they pass**

Run: `python -m pytest tests/cad -v`
Expected: all pass.

- [ ] **Step 5: Commit**

```bash
git add cad/stiffness.py cad/checks.py tests/cad/test_stiffness.py
git commit -m "feat(cad): beam-theory foot deflection check"
```

---

### Task 16: URDF and MJCF

**Files:**
- Create: `cad/urdf.py`
- Test: `tests/cad/test_urdf.py`

**Interfaces:**
- Consumes: `cad.mass_report.link_inertials`, `cad.leg.link_solids`, `cad.body.body_solids`,
  `hexapod.config` servo specs and `leg_mounts`.
- Produces: `write_urdf(out_dir: Path = Path("cad/urdf")) -> Path` (writes `hexapod.urdf` and
  `meshes/<link>_visual.stl` at tolerance 0.1 mm and `meshes/<link>_collision.stl` at tolerance
  2 mm, angular 0.5 rad; mesh scale 0.001) and `write_mjcf(urdf_path: Path) -> Path` (compile with
  `mujoco.MjModel.from_xml_path`, save with `mujoco.mj_saveLastXML` as `hexapod_cad.xml`).
- URDF content: `base_link` (torso inertial), per leg `{LEG}_coxa`, `{LEG}_femur`, `{LEG}_tibia`
  and a fixed `{LEG}_foot` with a sphere collision of radius `FOOT_R` at the foot centre; revolute
  joints named as in the sim, coxa axis `0 0 1` at the hip with yaw, femur and tibia axis
  `0 -1 0` at (`COXA_LEN`, 0, 0) and (`FEMUR_LEN`, 0, 0) in m; limits in radians (sim
  convention); `effort` = stall torque, `velocity` = no-load speed from `hexapod.config`; and a
  `<mujoco><compiler meshdir="meshes" discardvisual="false" balanceinertia="true" fusestatic="false"/></mujoco>`
  element (`fusestatic="false"` keeps the `{LEG}_foot` bodies for the tests).

- [ ] **Step 1: Write the failing tests**

```python
@pytest.fixture(scope="module")
def model(tmp_path_factory):
    return mujoco.MjModel.from_xml_path(str(write_urdf(tmp_path_factory.mktemp("urdf"))))

def test_joints_and_limits(model):
    assert model.njnt == 18
    j = model.joint("LF_tibia")
    assert j.range == pytest.approx(np.radians([-70, 70]))

def test_mass_matches_report(model):
    assert model.body_mass.sum() == pytest.approx(load_mass_properties().total_mass, abs=1e-6)

def test_feet_at_walk_stance(model):
    ...  # set qpos to STANCES["walk"].sim_angles_deg() in radians for all legs, mj_kinematics,
         # each {LEG}_foot position vs leg_to_body(leg_fk(...)) within 0.5 mm

def test_mjcf_written(tmp_path): ...   # write_mjcf produces a file MuJoCo loads with nu == 0 and njnt == 18
```

- [ ] **Step 2: Run them to verify they fail**

Run: `python -m pytest tests/cad/test_urdf.py -v`
Expected: FAIL

- [ ] **Step 3: Implement `cad/urdf.py`**

- [ ] **Step 4: Run them to verify they pass**

Run: `python -m pytest tests/cad/test_urdf.py -v`
Expected: all pass.

- [ ] **Step 5: Commit**

```bash
git add cad/urdf.py tests/cad/test_urdf.py
git commit -m "feat(cad): URDF and MJCF from the CAD"
```

---

### Task 17: Build, STEP export and README

**Files:**
- Create: `cad/build.py`, `cad/README.md`
- Test: `tests/cad/test_build.py`

**Interfaces:**
- Produces: `python -m cad.build [--checks-only]`, `main(argv: Sequence[str] | None = None) -> int`
  and `fastener_bom(parts: Mapping[str, BuiltPart]) -> tuple[Counter[int], int]` (screw lengths
  × `PART_COUNTS`, total nuts).
- The build, in order: build all parts; vendor-part status; `checks.run_all()`; STEP per printed
  part in its print pose as `cad/out/step/<part>_x<count>.step`; assembly STEP
  `cad/out/step/hexapod_walk.step`; mass report (JSON + Markdown); stiffness; URDF and MJCF;
  renders; BOM. It prints a PASS/FAIL table and returns 1 if any hard check fails, naming the
  failing part or check. `--checks-only` stops after the checks.
- `cad/README.md`: how to build; vendor files needed (link to `vendor/MANIFEST.md`); print list
  (part × count, material, print settings); assumptions (print-settings mass model, beam-theory
  stiffness, fasteners and bearings in the wiring allowance, foot sphere convention, diametral
  fit clearances, identical legs, knee-angle conversion, the sim's single stance reach, estimated
  masses); unresolved items (buck converter part, arm bolt pattern, STS3250 geometry if not
  confirmed); the BOM between `<!-- BOM:START -->` and `<!-- BOM:END -->`, rewritten by each
  build.

- [ ] **Step 1: Write the failing tests**

```python
def test_bom_multiplies_by_counts():
    parts = {"femur": fake_part(screws=[16, 16], nuts=2)}
    with patch.dict(PART_COUNTS, {"femur": 6}, clear=True):
        screws, nuts = fastener_bom(parts)
    assert screws == Counter({16: 12}) and nuts == 12

def test_hard_failure_exits_nonzero(monkeypatch, capsys):
    monkeypatch.setattr(checks, "run_all", lambda: [CheckResult("bed fit: femur", False, "262 mm", True)])
    assert build.main(["--checks-only"]) == 1
    assert "femur" in capsys.readouterr().out
```

- [ ] **Step 2: Run them to verify they fail**

Run: `python -m pytest tests/cad/test_build.py -v`
Expected: FAIL

- [ ] **Step 3: Implement `cad/build.py` and write `cad/README.md`**

- [ ] **Step 4: Run the whole build**

Run: `python -m cad.build`
Expected: every check PASS, exit code 0; STEP files in `cad/out/step/`; the README's BOM
section filled in.

- [ ] **Step 5: Run everything**

Run: `python -m pytest tests -q`
Expected: all pass. Then `python record.py --seconds 4 --out videos/cad_walk.mp4` and look at
the video to confirm the robot stands and walks on CAD masses.

- [ ] **Step 6: Commit**

```bash
git add cad/build.py cad/README.md tests/cad/test_build.py cad/out/mass_properties.json
git commit -m "feat(cad): build script, STEP export, BOM and README"
```

- [ ] **Step 7: Checkpoint**

The controller shows the user the final renders, check table, mass and CoM report, BOM and STEP
list, and asks how to integrate the branch (superpowers:finishing-a-development-branch).
