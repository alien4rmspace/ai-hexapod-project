# Arm: Fin-Ray gripper — Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Replace the SO-101's stock jaws with GauravMM's Fin-Ray gripper in the CAD, both MuJoCo models
and the BOM, and re-measure every arm check that depends on the gripper.

**Architecture:**
- A stdlib-only reader, `cad/finray.py`, takes the meshes out of the user's 3MF.
  - The 3MF is gitignored, in `cad/vendor/finray/`.
  - `python -m cad.finray` writes the meshes as STLs into the SO-101 asset folder. The sim and the
    URDF then pick them up by mesh name, with no change of their own.
- `cad/so101.py`'s `links()` and `site()` swap in the Fin-Ray parts for the two gripper links: the
  meshes, the inertials, the gripper's range and the tool point. The values come from measured
  constants in `params.py`.
- `cad/finray_fit.py` (numpy and build123d) re-measures those constants. Tests hold the constants to
  the file whenever the file is present.

**Tech Stack:** Python 3.13, build123d 0.13 (CAD), MuJoCo (sim), numpy, scipy, pytest.

**Spec:** `docs/superpowers/specs/2026-12-02-arm-finray-gripper-design.md` (F1–F11). It amends
`docs/superpowers/specs/2026-12-02-so101-arm-design.md` and builds on
`docs/superpowers/specs/2026-12-02-arm-grip-and-sts3250-design.md`. Read all three.

## Global Constraints

- **Branch.**
  - Work on a new branch `arm-finray`, in its own worktree, off `arm-grip-sts3250`'s tip (or off
    `main` if `arm-grip-sts3250` has been merged).
  - Set it up with `superpowers:using-git-worktrees`.
  - Nothing is pushed or merged.
- **Never commit `reminder notes.txt`.** Stage files by explicit path, never `git add -A` or
  `git add .`.
- **Never commit the 3MF or anything cut from it** (STLs, STEPs, renders of it). That means
  `cad/vendor/finray/` and the `finray_*.stl` files in `cad/vendor/so101/assets/`, which is already
  gitignored. This is spec anti-goal 1: the file is under the MakerWorld Exclusive License.
- **`params.py`:**
  - it stays stdlib-only;
  - every number in it is named, with a comment; measured ones are marked "measured";
  - after every edit to it, regenerate `cad/out/mass_properties.json` and commit it in the same
    task: `python -c "from cad.build import write_mass_report; write_mass_report()"`.
- **Stdlib-only modules:** `cad/so101.py` stays stdlib-only
  (`tests/cad/test_so101.py::test_so101_is_stdlib_only`), and so does the new `cad/finray.py`.
- **Units:**
  - `params.py`: mm, deg and g.
  - `cad/so101.py` and the STLs written for MuJoCo: m, rad and kg, like the official meshes, which are
    binary STLs in metres.
  - build123d solids: mm.
- **Hard stop (spec anti-goal 2).** Never relax the pick zone, `ARM_ITEM_MASS_G` (150 g), the D5 stow
  rules or the torque caps to make a check pass. If a hard check fails after the re-measures, stop
  and report the numbers to the controller.
- **Mass inputs (spec F5):**
  - the printed Fin-Ray parts are priced at the designer's profile: 6 walls, 25 % infill,
    `PRINT_LINE_W`;
  - the jaws are PETG (`PETG_DENSITY`) and the plates are TPU (`TPU_DENSITY`);
  - each M3×20 screw is `M3X20_MASS_G` = 1.6 g (an estimate).

## Review Focus

1. **A fresh clone without the 3MF:**
   - the robot, the sim and the URDF build on the committed constants, with the gripper drawn as its
     `ARM_COLLISION` boxes;
   - every test that needs the file skips with a reason naming `cad/vendor/finray/` and
     `python -m cad.finray`.

   Test: Task 1's `test_skip_reason_names_the_command`, and Task 7's
   `test_model_builds_without_finray_meshes`.
2. **The 3MF copied in, but `python -m cad.finray` never run.** `so101.assets_present()` is False, so
   no sim or URDF refers to a missing `finray_*.stl`.

   Test: Task 7's `test_model_builds_without_finray_meshes`, with the official STLs present and the
   Fin-Ray STLs absent.
3. **A different 3MF (the designer updates it).** `python -m cad.finray` refuses to write meshes from a
   file whose sha256 isn't `finray.SHA256`, and says so.

   Test: Task 1's `test_write_assets_refuses_another_file`.
4. **A plate fitted the wrong way round** (ridged face away from the other finger). The fit test pins
   each finger's ridged face toward the other finger.

   Test: Task 2's `test_ridged_faces_face_each_other`.
5. **Stale measured constants.** Each measured Fin-Ray constant has a re-measure test that names the
   constant when it fails (Tasks 2–6).

---

### Task 0: Workspace

**Files:**
- Create (gitignored, not committed): `cad/vendor/finray/SO101_Fin-Ray_Gripper.3mf`, copied from
  `C:\Users\CIA\Downloads\SO101+Fin-Ray+Gripper.3mf`.
- Create (gitignored, not committed): the main checkout's vendor files, copied into the worktree:
  `cad/vendor/STS3215_03a.step`, `cad/vendor/so101/assets/*`, `cad/vendor/so101/step/*`.
- Commit: the spec and this plan. They are untracked in the main checkout; copy them into the
  worktree's `docs/superpowers/specs/` and `docs/superpowers/plans/`.

- [ ] **Step 1: Check the base.**
  - `git -C <main checkout> log --oneline -1 arm-grip-sts3250`. Its worktree has no uncommitted
    changes.
  - `python -m pytest -q` in it passes.
  - If its work is still in progress, stop and report.
- [ ] **Step 2: Make the worktree.** Create `arm-finray` with `superpowers:using-git-worktrees` from
  that tip (or from `main` if it contains `arm-grip-sts3250`).
- [ ] **Step 3: Copy the files.**
  - Copy the vendor files and the 3MF as listed above.
  - Check the 3MF: `sha256sum` gives
    `8d124f8226e50da1bc47462f7dee930f6dbfc1aa9a8b8952ede28a113e959a3f`, and its size is 1548415 bytes.
- [ ] **Step 4: Baseline.** `python -m pytest -q` passes in the new worktree.
- [ ] **Step 5: Commit** the spec and the plan:

```bash
git add docs/superpowers/specs/2026-12-02-arm-finray-gripper-design.md docs/superpowers/plans/2026-12-03-arm-finray-gripper.md
git commit -m "docs(arm): Fin-Ray gripper design and plan"
```

---

### Task 1: The 3MF reader and the Fin-Ray STLs (spec F1)

**Files:**
- Create: `cad/finray.py`
- Create: `tests/cad/test_finray.py`
- Modify: `.gitignore` (add `cad/vendor/finray/`)
- Modify: `cad/vendor/MANIFEST.md`. Add a "Fin-Ray gripper" section with one row:
  - the file `finray/SO101_Fin-Ray_Gripper.3mf` (1548415 B);
  - "SO101 Robot Arm Fin-Ray Gripper" by GauravMM, MakerWorld design id `USb79c437c1394c3`;
  - downloaded by the user, 2026-12-02;
  - the sha256;
  - licence "MakerWorld Exclusive License (personal use; not re-shared: stays out of git)";
  - status "user download; `python -m cad.finray` writes its STLs".

**Interfaces:**
- Produces (all stdlib; mm unless noted):
  - Constants:
    - `FINRAY_DIR = VENDOR_DIR / "finray"`;
    - `THREE_MF = FINRAY_DIR / "SO101_Fin-Ray_Gripper.3mf"`;
    - `SIZE = 1548415`;
    - `SHA256 = "8d124f82…"` (in full);
    - `FETCH = "copy the user's SO101+Fin-Ray+Gripper.3mf to cad/vendor/finray/SO101_Fin-Ray_Gripper.3mf, then run python -m cad.finray"`.
  - `MESHES: dict[str, tuple[str, str, str]]`, our mesh name → (the part's name in
    `Metadata/model_settings.config`, its object file, its object id):

    ```python
    {"finray_fixed_jaw": ("Fixed Jaw.stl", "3D/Objects/object_1.model", "1"),
     "finray_moving_jaw": ("Moving Jaw.stl", "3D/Objects/object_2.model", "3"),
     "finray_blade": ("Gripper Blade.stl", "3D/Objects/object_3.model", "5")}
    ```

    All four plates are the same mesh (objects 5, 6, 8 and 9 have identical vertices and triangles).
  - `present() -> bool`: the 3MF exists and has `SIZE` bytes.
  - `verified() -> bool`: `present()` and its sha256 is `SHA256`.
  - `source_offset(mesh: str) -> tuple[float, float, float]`: the part's `source_offset_x/y/z` from
    `model_settings.config`, read from its first `<part>` with that name.
  - `triangles(mesh: str) -> tuple[tuple[tuple[float, float, float], ...], ...]`: each triangle's three
    vertices, mm, in the part's own frame.
    - The jaws are in their stock mesh frames: the object's vertices plus `source_offset`.
    - The plate is in its object frame.
    - The 3MF's build and component transforms are ignored.
  - `write_stl(mesh: str, path: Path) -> Path`: a binary STL of `triangles(mesh)` in metres, the
    normals from the vertex order.
  - `write_assets() -> list[Path]`: writes `so101.ASSETS_DIR / f"{mesh}.stl"` for each of `MESHES`.
    It raises `ValueError` naming `SHA256` unless `verified()`.
  - `main(argv=None) -> int`: `python -m cad.finray` runs `write_assets()`. It prints each path, and
    returns 1 with `FETCH` when the file is missing or 2 when it fails verification.

- [ ] **Step 1: Write the failing tests** in `tests/cad/test_finray.py`.
  - Add a marker: `needs_finray = pytest.mark.skipif(not finray.verified(), reason=f"no Fin-Ray 3MF: {finray.FETCH}")`.
  - `test_finray_is_stdlib_only`: as `test_so101_is_stdlib_only`, on `cad/finray.py`.
  - `test_skip_reason_names_the_command`: `"python -m cad.finray" in finray.FETCH` and
    `"cad/vendor/finray" in finray.FETCH`.
  - `@needs_finray test_source_offsets`:
    - `source_offset("finray_fixed_jaw") == approx((-2.6, 1.78179, 24.64985), abs=1e-4)`;
    - `source_offset("finray_moving_jaw") == approx((0.0, -10.0, 0.0), abs=1e-4)`.
  - `@needs_finray test_jaws_sit_on_the_stock_meshes`, needing `so101.assets_present()` for the
    stock STLs (×1000 to mm):
    - the Fixed Jaw's x and y extents equal stock `wrist_roll_follower_so101_v1`'s within 0.1 mm;
      its z minimum equals the stock z minimum within 0.1, and its z maximum is 49.35 ± 0.1;
    - the Moving Jaw's x and z extents and its y maximum equal stock `moving_jaw_so101_v1`'s within
      0.1, and its y minimum is −30.0 ± 0.1.
  - `@needs_finray test_plate`:
    - the plate's extents are 28.3 × 10.0 × 68.0 ± 0.1;
    - its volume (signed tetrahedra) is 6540 ± 10 mm³;
    - objects 6 (in `object_3.model`) and 8 and 9 (in `object_4.model`) have the same vertices and
      triangles as object 5.
  - `@needs_finray test_write_stl_round_trip(tmp_path)`: the STL holds `len(triangles(m))` facets,
    and its vertices × 1000 equal `triangles(m)` within 1e-4 mm (float32).
  - `test_write_assets_refuses_another_file(tmp_path, monkeypatch)`: point `THREE_MF` at a copy with
    one byte changed (or at any small zip), and `write_assets()` raises `ValueError` matching
    `"sha256"`.
- [ ] **Step 2: Run them.** `python -m pytest tests/cad/test_finray.py -v` fails with "No module
  named 'cad.finray'".
- [ ] **Step 3: Implement `cad/finray.py`.** Use zipfile and `xml.etree.ElementTree`, with the 3MF
  core namespace `http://schemas.microsoft.com/3dmanufacturing/core/2015/02`. Read meshes by object
  id. Cache the parsed triangles with `functools.lru_cache`.
- [ ] **Step 4: Edit `.gitignore` and `MANIFEST.md`,** then run `python -m cad.finray`. It writes
  `finray_fixed_jaw.stl`, `finray_moving_jaw.stl` and `finray_blade.stl` into
  `cad/vendor/so101/assets/`. `git status` shows none of them.
- [ ] **Step 5: Run the tests.** `python -m pytest tests/cad/test_finray.py -v` passes.
- [ ] **Step 6: Commit:**

```bash
git add cad/finray.py tests/cad/test_finray.py .gitignore cad/vendor/MANIFEST.md
git commit -m "feat(arm): read the Fin-Ray gripper's 3MF and write its STLs"
```

---

### Task 2: The plates on the jaws, and the Fin-Ray meshes in the links (spec F2, F7)

**Files:**
- Create: `cad/finray_fit.py` (numpy and scipy; it imports `cad.finray`)
- Modify: `cad/params.py` (add `FINRAY_PLATE_POSES`)
- Modify: `cad/so101.py` (the mesh swap in `links()`; `FINRAY_MESHES`; `assets_present()`;
  `steps_present()`)
- Modify: `cad/arm.py` (`mesh_solid`, `_placed`, `JAW_MESHES`)
- Test: `tests/cad/test_finray.py`, `tests/cad/test_so101.py`, `tests/cad/test_arm.py`

**Interfaces:**
- Consumes: `finray.triangles`, `finray.MESHES`.
- Produces:
  - **`params.FINRAY_PLATE_POSES`** (measured), the four plates in their jaw's stock mesh frame
    (mm, quaternion w x y z):

    ```python
    FINRAY_PLATE_POSES = {
        "finray_fixed_jaw": (((-21.05, -9.02, 75.34), (0.0, 0.0, 0.0, 1.0)),
                             ((-21.05, 7.98, 75.34), (0.0, 0.0, 0.0, 1.0))),
        "finray_moving_jaw": (((-4.15, -55.99, -8.5), (0.70710678, 0.70710678, 0.0, 0.0)),
                              ((-4.15, -55.99, 8.5), (0.70710678, 0.70710678, 0.0, 0.0))),
    }
    ```

    These are the controller's pre-measurement, from the hole and slot fit below. Step 3 re-measures
    them, and the measured values go in.
  - **`cad.finray_fit.plate_poses() -> dict[str, tuple[tuple[tuple[float, float, float], tuple[float, float, float, float]], ...]]`**.
    It measures the poses in the same shape, by this method:
    - **The plate's two bolt holes:** radius 1.70, axis along the plate's local y (its thickness), at
      local (−1.85, z −30.49) and (10.15, z −30.49).
    - **The fixed jaw's holes:** axis y, at x −31.2 and −19.2, z 44.85. The plates sit in the slots
      between the outer ears' inner faces (y ±13.48 / −14.52) and the centre rib's faces (y 2.48 /
      −3.52), centred in each 11 mm slot.
    - **The moving jaw's holes:** axis z, at x ±6.0, y −25.5. The slots are between z ±3.0 and ±14.0.
    - **Fitting:** find each hole as a cluster of wall triangles whose normals are perpendicular to
      one axis, then fit a circle to it (least squares).
    - **Orientation:**
      - each plate's tip (local +z) points out of its jaw: the fixed jaw's +z, the moving jaw's −y;
      - its ridged edge (local −x, the near-vertical edge from about (−13, −30) to (−4, 33)) faces
        the other finger: the fixed jaw's +x, the moving jaw's −x.
  - **`so101.FINRAY_MESHES = ("finray_fixed_jaw", "finray_moving_jaw", "finray_blade")`.**
  - **`so101.links()`:** on top of its STS3250 change, it rebuilds two links' meshes.
    - `gripper`: the `wrist_roll_follower_so101_v1` entries become `finray_fixed_jaw` at the same
      pose (visual and collision). Two `finray_blade` entries (visual and collision) are added at
      jaw pose ∘ plate pose: `pos = jaw_pos + R(jaw_quat) · plate_pos / 1000`,
      `quat = jaw_quat ⊗ plate_quat`.
    - `moving_jaw_so101_v1`: the same, with `finray_moving_jaw`.
    - Add private pure-python helpers in `so101.py` for the quaternion product and rotation.
  - **`so101.assets_present()`:** every mesh named in `links()` has its STL in `ASSETS_DIR` (not the
    XML's list).
  - **`so101.finray_present() -> bool`:** the three Fin-Ray STLs are in `ASSETS_DIR`.
  - **`so101.steps_present()`:** today's STEP check and `finray_present()`.
  - **`cad.arm.mesh_solid(mesh: str) -> Shape`** (cached): a mesh's solid in its own frame, mm.
    - A stock mesh gives `step_solid(mesh)`.
    - A Fin-Ray mesh gives a polyhedral solid built from its STL (× 1000): one planar Face per
      triangle, sewn into a Shell and made a Solid.
    - Assert that it is valid and that its volume is within 0.5 % of the mesh's signed volume.
  - **`cad.arm._placed`:** it dedups by (name, pos, quat), not by name, so both plates of a finger are
    kept. It uses `mesh_solid`.
  - **`cad.arm.JAW_MESHES = ("finray_fixed_jaw", "finray_blade", "finray_moving_jaw")`.**

- [ ] **Step 1: Write the failing tests.**
  - `tests/cad/test_finray.py`:
    - `@needs_finray test_plate_poses_match_the_holes`: `finray_fit.plate_poses()` equals
      `P.FINRAY_PLATE_POSES` within 0.02 mm and 1e-6 in the quaternions. The failure message names
      `FINRAY_PLATE_POSES`.
    - `@needs_finray test_plate_holes_line_up`: at `FINRAY_PLATE_POSES`, each plate hole's axis lies
      within 0.05 mm of its jaw hole's axis.
    - `@needs_finray test_plates_sit_in_the_slots`: each plate's volume overlaps its jaw's by under
      1 mm³ (build123d `&`), and the gap to the nearest slot face is 0.5 ± 0.05 mm on both sides. If
      the measured overlap is larger (a press fit the designer meant), report it to the controller
      before loosening the bound.
    - `@needs_finray test_ridged_faces_face_each_other`: in the gripper body frame at gripper 0, each
      plate's ridged edge (its local −x edge, placed) is nearer the other finger's plates than its
      back edge is.
  - `tests/cad/test_so101.py`:
    - `test_gripper_meshes_are_finray`: the `gripper` link's distinct mesh names are
      `{"sts3215_03a_v1", "finray_fixed_jaw", "finray_blade"}`, with two `finray_blade` visual
      entries and two collision entries. The moving jaw's are `{"finray_moving_jaw", "finray_blade"}`.
      No `wrist_roll_follower_so101_v1` or `moving_jaw_so101_v1` mesh is left in any link.
    - `test_plate_mesh_poses_compose`: the `gripper` link's first `finray_blade` pose equals the
      jaw's XML pose ∘ `FINRAY_PLATE_POSES["finray_fixed_jaw"][0]`. Check it with a numpy 4×4
      product in the test.
  - `tests/cad/test_arm.py`:
    - `@needs_steps test_link_solids_carry_the_finray_parts`: `link_solids()["gripper"]` has 4
      items: the servo, the Fixed Jaw and both plates. `link_solids()["moving_jaw_so101_v1"]` has 3:
      the jaw and both plates.
    - The ground test (today at about line 223) names the Fin-Ray meshes in place of
      `wrist_roll_follower` and `moving_jaw`.
- [ ] **Step 2: Run them.** `python -m pytest tests/cad/test_finray.py tests/cad/test_so101.py tests/cad/test_arm.py -v`
  fails on the new tests.
- [ ] **Step 3: Implement the fit.** Implement `cad/finray_fit.plate_poses()`, run it, and write its
  values (rounded to 0.01 mm) into `P.FINRAY_PLATE_POSES` with a "measured" comment. Then make the
  `so101` and `cad.arm` changes, and regenerate `mass_properties.json`.
- [ ] **Step 4: Run the tests.** The command from Step 2 passes. Then `python -m pytest -q` passes,
  or fails only in the tests Tasks 3–6 rework:
  - `test_closed_end_of_the_gripper_range`;
  - `test_collision_primitives_cover_the_meshes`;
  - `test_approach_axis_runs_out_of_the_jaws`;
  - the stow and pick re-measures.

  List any other failure in the commit message.
- [ ] **Step 5: Commit** `cad/finray_fit.py`, `cad/params.py`, `cad/out/mass_properties.json`,
  `cad/so101.py`, `cad/arm.py` and the three test files: `feat(arm): the Fin-Ray jaws and finger
  plates in the arm's links`.

---

### Task 3: The gripper's range (spec F3)

**Files:**
- Modify: `cad/params.py` (add `FINRAY_GRIPPER_RANGE_DEG`; set `ARM_STOW_DEG[-1]` to its closed end)
- Modify: `cad/so101.py` (the `gripper` joint's `range_rad` from it)
- Modify: `cad/finray_fit.py` (`gripper_range_deg`, `jaw_gaps_mm`)
- Test: `tests/cad/test_arm.py`

**Interfaces:**
- Produces:
  - **`params.FINRAY_GRIPPER_RANGE_DEG: tuple[float, float]`** (measured): (closed, open).
    - Closed: the angle at which the moving jaw's plates first touch the fixed jaw's plates, bisected
      to 0.1° and rounded up into the clear side.
    - Open: 100.0, unless the moving jaw or its plates touch the `gripper` link's solids before that.
      Then it is the last clear whole degree.
  - **`cad.finray_fit.gripper_range_deg() -> tuple[float, float]`:** measures that range on
    `cad.arm.link_solids()` (`distance_to`).
  - **`cad.finray_fit.jaw_gaps_mm(deg: float) -> tuple[float, float]`:** the fingertip gap and the
    gap at the tool point's depth at `deg`, for the report.
  - **`so101.links()`:** the `moving_jaw_so101_v1` link's `range_rad` becomes
    `radians(FINRAY_GRIPPER_RANGE_DEG)`. `hexapod.arm.joint_limits()` and
    `cad.arm.closed_gripper_deg()` follow from it.

- [ ] **Step 1: Write the failing tests** in `tests/cad/test_arm.py`.
  - Rewrite `test_closed_end_of_the_gripper_range` for the plates:
    - `gap(closed) <= 0.1`, and `0.1 < gap(closed + 1) < gap(0.0)`;
    - `gap` is the distance between the placed moving plates and the placed fixed plates.
  - Add `@needs_steps test_gripper_range_is_measured`: `finray_fit.gripper_range_deg()` equals
    `P.FINRAY_GRIPPER_RANGE_DEG` to 0.1°.
  - `test_stow_pose_is_the_params_stow` (existing) then pins `ARM_STOW_DEG[-1]` to the new closed
    end.
- [ ] **Step 2: Run them.** `python -m pytest tests/cad/test_arm.py -k "gripper_range or stow_pose_is" -v`
  fails.
- [ ] **Step 3: Measure.** Implement `gripper_range_deg()` and `jaw_gaps_mm()`, then run them.
  - Write the range into `params`, and set `ARM_STOW_DEG[-1]` to the closed end.
  - Print `jaw_gaps_mm(open)` and keep it for the Task 9 report: the user asked about a 75 mm
    opening.
  - Then make the `so101` change and regenerate `mass_properties.json`.
- [ ] **Step 4: Run the tests.** The command from Step 2 passes, and so do
  `python -m pytest tests/test_arm_kinematics.py tests/cad/test_so101.py -q`.
- [ ] **Step 5: Commit** `cad/params.py`, `cad/out/mass_properties.json`, `cad/so101.py`,
  `cad/finray_fit.py` and `tests/cad/test_arm.py`: `feat(arm): the Fin-Ray gripper's measured range`.

---

### Task 4: Collision shapes, turned boxes in the stow screen (spec F6)

**Files:**
- Modify: `cad/params.py` (`ARM_COLLISION["gripper"]`, `ARM_COLLISION["moving_jaw_so101_v1"]`)
- Modify: `cad/finray_fit.py` (`fit_collision`)
- Modify: `cad/arm_screen.py` (`collision_boxes`, `placed_boxes`, `self_clear`)
- Test: `tests/test_arm_kinematics.py`, `tests/cad/test_arm_screen.py`, `tests/cad/test_finray.py`

**Interfaces:**
- Produces:
  - **`cad.finray_fit.fit_collision() -> dict[str, tuple[tuple, ...]]`:** the two links' entries, in
    `ARM_COLLISION`'s form (mm, quaternion w x y z):
    - `"gripper"`: three entries. Today's first entry (the gripper STS3215) is unchanged. Then the
      Fixed Jaw's root: its mesh's bounding box, square to the link. Then the fixed finger: one box
      over both plates.
    - `"moving_jaw_so101_v1"`: two entries, the Moving Jaw's root (square) and its finger.
    - **The finger boxes are turned.** Each lies along its plates' ridged face: its axes are the
      ridged edge's direction, the plate's thickness axis, and their cross product. Its extent is
      the plates' bounding box in that frame. Its inner face therefore sits on the ridge crests.
    - The centres are rounded to 0.1. The half sizes are rounded up to the 0.1 that still covers, as
      in today's fit.
  - **`cad.arm_screen.collision_boxes() -> tuple[tuple[str, np.ndarray, np.ndarray, np.ndarray], ...]`:**
    (link, centre (3,), half sizes (3,), rotation as columns (3, 3)). Boxes of any quaternion are
    accepted; capsules are still refused.
  - **`placed_boxes`:** the axes become `frames[link][:, :3, :3] @ rot`, and the corners
    `r @ (rot @ (CORNER_SIGNS * half) + centre) + p`. `self_clear`'s unpacking and `cad.arm`'s two
    callers follow the new 4-tuple.

- [ ] **Step 1: Write the failing tests.**
  - `tests/cad/test_arm_screen.py::test_turned_box_placed_like_the_sim`: monkeypatch one
    `ARM_COLLISION` box with quaternion (cos 10°, 0, sin 10°, 0). Clear `collision_boxes`' cache
    (`collision_boxes.cache_clear()`). Its 8 placed corners at a random pose then equal the test's
    explicit quaternion math (as `tests/test_arm_kinematics.py::_corners`) to 1e-9.
  - `tests/cad/test_finray.py`: add `@needs_finray test_collision_fit_is_params`.
    `finray_fit.fit_collision()` equals `P.ARM_COLLISION`'s two entries to 0.1. The failure message
    names `ARM_COLLISION`.
  - `tests/test_arm_kinematics.py::test_collision_primitives_cover_the_meshes` (existing, unchanged
    rules) now runs on the Fin-Ray meshes. Its `_stl_vertices` and `_hull_volumes` already read
    `so101.ASSETS_DIR / name.stl`. Check that `_mesh_files()` maps the Fin-Ray names too, and extend
    it if it reads only the XML.
- [ ] **Step 2: Run them.** `python -m pytest tests/cad/test_arm_screen.py tests/cad/test_finray.py tests/test_arm_kinematics.py -k "turned or collision" -v`
  fails.
- [ ] **Step 3: Implement.** Implement the `arm_screen` change and `fit_collision()`, run it, write
  the two entries into `ARM_COLLISION` with comments (as today's), and regenerate
  `mass_properties.json`.
- [ ] **Step 4: Run the tests.** The command from Step 2 passes. Then
  `python -m pytest tests/cad/test_arm_screen.py tests/cad/test_urdf.py tests/test_arm_model.py -q`
  passes. The URDF takes turned boxes through `quat_rpy`.
- [ ] **Step 5: Commit** `cad/params.py`, `cad/out/mass_properties.json`, `cad/finray_fit.py`,
  `cad/arm_screen.py`, `cad/arm.py` and the tests: `feat(arm): collision boxes fitted to the Fin-Ray
  gripper`.

---

### Task 5: The tool point (spec F4)

**Files:**
- Modify: `cad/params.py`:
  - add `ARM_TIP_CLEAR = 3.0` (mm: the fixed finger's tip above the ground at a pick; spec F4);
  - add `FINRAY_GRIP_DEPTH` (measured: mm back from the fixed finger's tip along the approach axis);
  - add `FINRAY_TOOL_POS` (measured: mm, the `gripper` body frame).
- Modify: `cad/so101.py`:
  - `site("gripperframe")` returns `("gripper", FINRAY_TOOL_POS / 1000, <the official quat>)`;
  - `official_site(name)` keeps the XML's.
- Modify: `cad/finray_fit.py` (`tool_pos_mm`, `fixed_tip_clearance_mm`)
- Modify: `hexapod/arm.py` and `cad/arm.py`: the docstrings and comments that say the tool point is
  at "the fixed jaw's tip".
- Test: `tests/cad/test_so101.py`, `tests/test_arm_kinematics.py`, `tests/cad/test_finray.py`

**Interfaces:**
- Produces:
  - **`cad.finray_fit.tool_pos_mm(grip_depth: float) -> tuple[float, float, float]`:** a point in the
    `gripper` body frame, defined by three things:
    - on the fixed finger's ridge-crest plane (the finger box's inner face from Task 4);
    - midway across the two plates (their thickness axis);
    - `grip_depth` back from the plates' furthest point along the approach axis. The approach axis is
      the official site's x, which is the body's −z.
  - **`cad.finray_fit.fixed_tip_clearance_mm() -> float`:** the lowest point of the fixed jaw's
    plates above the ground, the minimum over `cad.arm.pick_poses()`, with the current params. Clear
    the pick caches first (`cad.arm._pick_poses.cache_clear()` and `hexapod.arm`'s caches).
  - **Procedure for `FINRAY_GRIP_DEPTH`:**
    - start at 18.0 mm;
    - set `FINRAY_TOOL_POS = tool_pos_mm(depth)`;
    - measure `c = fixed_tip_clearance_mm()`;
    - set `depth += (c - ARM_TIP_CLEAR) / cos(radians(IK_LEAN_DEG))`;
    - repeat until `|c - ARM_TIP_CLEAR| < 0.1`;
    - store both values rounded to 0.1 and 0.01 mm.

- [ ] **Step 1: Write the failing tests.**
  - `tests/cad/test_so101.py::test_tool_site`:
    - `site("gripperframe")` is on `gripper`, at `approx(tuple(v / 1000 for v in P.FINRAY_TOOL_POS))`,
      with the official quat;
    - `official_site("gripperframe")[1] == approx((-0.0079, -0.000218121, -0.0981274))`.
  - `tests/cad/test_finray.py`:
    - `@needs_finray test_tool_point_is_measured`: `tool_pos_mm(P.FINRAY_GRIP_DEPTH)` equals
      `P.FINRAY_TOOL_POS` to 0.01;
    - `@needs_steps test_fixed_tip_clears_the_ground`: `fixed_tip_clearance_mm()` is
      `ARM_TIP_CLEAR ± 0.1`.
  - `tests/test_arm_kinematics.py`: replace `_official_model()` with `_reference_model()`.
    - It is the stripped official MJCF with the `gripperframe` site moved to `so101.site()`'s pose
      (regex on the site element).
    - Task 6 adds the inertials.
    - `test_fk_matches_the_official_model` and `test_holding_torques_match_mujoco` use it, renamed
      `..._matches_the_reference_model`.
  - `test_approach_axis_runs_out_of_the_jaws`:
    - the hand's primitives reach `FINRAY_GRIP_DEPTH − 1` to `FINRAY_GRIP_DEPTH + 10` mm past the
      tool point along the approach axis;
    - the gap check stays: on the roll axis, level with the tool point, ≥ 6 mm clear of every
      gripper and jaw primitive at gripper 0. If the Fin-Ray geometry can't meet 6, report the
      measured clearance to the controller before changing the number.
- [ ] **Step 2: Run them.** `python -m pytest tests/cad/test_so101.py tests/cad/test_finray.py tests/test_arm_kinematics.py -v`
  fails on these.
- [ ] **Step 3: Implement and measure.** Implement the `so101.site` override and the two fit
  functions, then run the procedure. Write the values into `params`, and regenerate
  `mass_properties.json`. Update the tool-point wording in `hexapod/arm.py`'s module docstring, in
  `GRASP_OFFSET`'s comment and in `cad.arm.held_item_point`'s docstring: "the fixed finger's ridged
  face, `FINRAY_GRIP_DEPTH` back from its tip".
- [ ] **Step 4: Run the tests.** The command from Step 2 passes, and so does
  `python -m pytest tests/test_arm_model.py tests/cad/test_urdf.py -q`.
- [ ] **Step 5: Commit** `cad/params.py`, `cad/out/mass_properties.json`, `cad/so101.py`,
  `cad/finray_fit.py`, `hexapod/arm.py`, `cad/arm.py` and the tests: `feat(arm): the tool point on
  the Fin-Ray finger's face, 3 mm tip clearance`.

---

### Task 6: Masses (spec F5)

**Files:**
- Modify: `cad/params.py`:
  - add `PRINT_SETTINGS["finray"] = (6, 0.25)` (the designer's profile);
  - add `M3X20_MASS_G = 1.6` (estimate: a DIN912 M3×20, steel);
  - add `FINRAY_BOLTS = 8` (two per plate);
  - add `FINRAY_INERTIALS` (measured): `{link: (mass kg, com m (3), fullinertia kg·m² (6))}` for
    `gripper` and `moving_jaw_so101_v1`.
- Modify: `cad/so101.py` (those two links' `inertial` from `FINRAY_INERTIALS`)
- Modify: `cad/finray_fit.py` (`link_inertials`, `part_masses_g`)
- Test: `tests/cad/test_finray.py`, `tests/test_arm_kinematics.py`, `tests/cad/test_so101.py`

**Interfaces:**
- Produces:
  - **`cad.finray_fit.part_masses_g() -> dict[str, float]`:** each Fin-Ray mesh at its material and
    the designer's profile, by `cad.part.effective_density`'s rule: wall fraction
    `min(1, area · 6 · PRINT_LINE_W / volume)`, and the rest at 25 % infill.
  - **`cad.finray_fit.link_inertials() -> dict[str, Inertial]`:** each link's parts combined with
    `cad.mass_report.combine`, in the body frame, SI:
    - `gripper`: the STS3215 (the `sts3215_03a_v1` mesh's solid at its pose, `STS3215_MASS_G`
      spread through it), the Fixed Jaw, 2 plates, and 4 screws as point masses at the four bolt
      holes' midpoints;
    - `moving_jaw_so101_v1`: the Moving Jaw, 2 plates and 4 screws.

    Use `mass_report.solid_inertial` on `cad.arm.mesh_solid(...)` moved to each mesh's pose.

- [ ] **Step 1: Write the failing tests.**
  - `tests/cad/test_finray.py`:
    - `@needs_steps test_part_masses`: Fixed Jaw 55.5 ± 0.5 g, Moving Jaw 14.7 ± 0.3, plate
      7.9 ± 0.2 (the spec's figures);
    - `@needs_steps test_link_inertials_are_params`: `link_inertials()` equals
      `P.FINRAY_INERTIALS` to 1e-6 kg, 1e-6 m and 1e-9 kg·m². The failure message names
      `FINRAY_INERTIALS`.
  - `tests/cad/test_so101.py::test_gripper_links_carry_the_finray_mass`: the `gripper` link's mass
    is 0.055 + 0.0555 + 2 × 0.0079 + 4 × 0.0016 ± 0.002 kg, and the moving jaw's is
    0.0147 + 2 × 0.0079 + 4 × 0.0016 ± 0.002.
  - `tests/test_arm_kinematics.py::_reference_model()`: also set the two bodies' `<inertial>` to
    `so101.links()`' values. `test_holding_torques_match_the_reference_model` then passes again.
- [ ] **Step 2: Run them.** `python -m pytest tests/cad/test_finray.py tests/cad/test_so101.py tests/test_arm_kinematics.py -v`
  fails on these.
- [ ] **Step 3: Implement and measure.** Implement the functions and run them. Write
  `FINRAY_INERTIALS`, make the `so101` change, and regenerate `mass_properties.json`. Note the
  arm's new total mass: `cad.build`'s `so101` BOM row prints it.
- [ ] **Step 4: Run the tests.** The command from Step 2 passes. Run `python -m pytest -q` and list
  the failures that remain. They should be only the stow, pick and torque re-measures that Task 8
  owns.
- [ ] **Step 5: Commit** `cad/params.py`, `cad/out/mass_properties.json`, `cad/so101.py`,
  `cad/finray_fit.py` and the tests: `feat(arm): Fin-Ray gripper masses at the designer's print
  profile`.

---

### Task 7: The sim and the URDF (spec F8)

**Files:**
- Modify: `hexapod/arm.py` (`PICK_OPEN`, and the comments quoting jaw sizes:
  `PICK_ABOVE`'s "6.4 mm", `PICK_OPEN`'s "64 mm")
- Modify: `cad/finray_fit.py` (`pick_open_deg`)
- Modify, only if a check below needs it: `tests/test_arm_model.py` (`UPRIGHT_OPEN`'s gripper angle)
- Test: `tests/test_arm_model.py`, `tests/test_arm_specs.py`, `tests/cad/test_urdf.py`

**Interfaces:**
- Consumes:
  - the Fin-Ray STLs by mesh name: `hexapod/model_builder.py` and `cad/urdf.py` already read
    `so101.ASSETS_DIR / f"{mesh.name}.stl"` for every visual mesh of `so101.links()`, and need no
    change;
  - `so101.assets_present()` (Task 2).
- Produces: **`cad.finray_fit.pick_open_deg() -> float`:** the smallest whole degree at which the
  jaws' ridged faces, level with the tool point, are at least `E + 2 × PICK_JAW_MARGIN` apart.
  - `E` is the largest item extent along the closing axis over `hexapod.arm.pick_targets()`: the
    extent `PickScript._jaw_clearance` computes. Factor it into a module function
    `item_extent_along_closing(q) -> float` in `hexapod/arm.py`, and have `_jaw_clearance` use it.
  - The result must be within the range from Task 3. If it isn't, stop and report.

- [ ] **Step 1: Write the failing tests.**
  - `tests/test_arm_model.py::test_model_builds_without_finray_meshes(tmp_path, monkeypatch)`:
    - copy the official STLs (not the `finray_*` ones) into `tmp_path`, and monkeypatch
      `so101.ASSETS_DIR` to it;
    - `so101.assets_present()` is False;
    - `mujoco.MjModel.from_xml_string(build_mjcf(RobotConfig(arm=True), GaitParams()))` compiles;
    - no mesh asset named `arm_finray_*` is in it;
    - the gripper's collision boxes are drawn (group "0").
  - `tests/test_arm_model.py::test_pick_open_clears_the_item`: `math.degrees(arm.PICK_OPEN)` equals
    `finray_fit.pick_open_deg()` (`@needs_steps`).
  - The existing scripted-pick tests in `tests/test_arm_specs.py` are the acceptance test:
    - every step of the pick touches only the item, and the floor only with the jaws;
    - the gripper servo stays within its limit;
    - the weld holds.
- [ ] **Step 2: Run them.** `python -m pytest tests/test_arm_model.py -v` fails on the two new tests.
- [ ] **Step 3: Implement.**
  - Implement `item_extent_along_closing` and `pick_open_deg()`, and set `PICK_OPEN` from them.
  - Re-measure the two jaw-size comments (the tips' distance past the tool point; the jaws' gap at
    `PICK_OPEN`) and rewrite them.
  - Check that the model compiles with the Fin-Ray meshes drawn:
    `python -c "import mujoco; from hexapod.model_builder import build_mjcf; from hexapod.config import RobotConfig, GaitParams; m = mujoco.MjModel.from_xml_string(build_mjcf(RobotConfig(arm=True), GaitParams())); print([m.mesh(i).name for i in range(m.nmesh) if 'finray' in m.mesh(i).name])"`.
    It prints the three `arm_finray_*` meshes.
  - If `UPRIGHT_OPEN`'s 1.0 rad no longer leaves only the fixed finger touching an item at the grasp
    point, change it to the smallest open angle that does, and note why in its comment.
- [ ] **Step 4: Run the tests.** `python -m pytest tests/test_arm_model.py tests/test_arm_specs.py tests/cad/test_urdf.py -v`
  passes.
  - Record the scripted pick with the command in the top-level README's arm section, watch it, and
    write down whether the moving finger's box still wedges on the item's top edge (spec F8).
  - If the pick fails on the jaws, stop and report.
- [ ] **Step 5: Commit** `hexapod/arm.py`, `cad/finray_fit.py` and the tests: `feat(sim): the
  scripted pick with the Fin-Ray gripper`.

---

### Task 8: Re-run the stow and the pick (spec F9)

> **Amended 2026-12-04.** The stow-fold plan (`docs/superpowers/plans/2026-12-04-arm-stow-fold.md`) runs before this
> task.
> - It replaces Step 2: the stow is already set. If a stow row fails here, stop and report; don't re-run
>   `stow_search`.
> - The lidar-shadow rows are retired (D4).
> - The pick starts and ends at the fold, elbow-first.

**Files:**
- Modify: `cad/params.py` (`ARM_STOW_DEG`, if `stow_search` gives a new pose)
- Modify: `cad/checks.py` and `cad/arm.py`: the rows' and docstrings' jaw wording (the Fin-Ray parts
  for "the jaws"); numbers only where a test pins them.
- Modify: the tests that pin measured stow, pick, shadow or mass numbers, to the re-measured values.

- [ ] **Step 1: Run the arm checks.** `python -m cad.build --checks-only`, and keep its arm rows:
  - stow clearance, stow box and stow torque per joint;
  - pick clearance, lidar shadow, held torque, heaviest item and CoM margin.
- [ ] **Step 2: The stow.** If the stow rows fail, run
  `python -c "from cad import arm; print(arm.stow_search())"`.
  - Set `ARM_STOW_DEG` to its result: the gripper entry stays the closed end. Regenerate
    `mass_properties.json`.
  - If `stow_search` finds no pose, **stop** and report: the elbow's need against its 0.243 N·m cap
    at the old stow, and the closest pose.
- [ ] **Step 3: The pick.**
  - If any pick row fails, **stop** and report the numbers. Don't move the zone, the item or the
    caps.
  - Write down the heaviest item at the far corners. It was 174 g before the STS3250; the base
    branch's value is in its decisions doc. If it is under 150 g, stop.
- [ ] **Step 4: The full suite.** Update the tests that pin re-measured numbers (stow pose, shadow,
  CoM, masses), each to the value the check prints.
  - `python -m pytest -q` passes.
  - Then the slow tests the README names (the full pick replay, if marked) pass.
- [ ] **Step 5: Commit** `cad/params.py`, `cad/out/mass_properties.json`, `cad/checks.py`,
  `cad/arm.py` and the updated tests: `fix(arm): stow and pick re-measured with the Fin-Ray gripper`.

---

### Task 9: BOM, printing, assembly and docs (spec F10)

**Files:**
- Modify: `cad/build.py` (`bom_markdown`, `so101_status`)
- Modify: `cad/README.md`, written by the build between its BOM markers; plus hand edits in Build,
  Vendor files, Printing, Assembly → The SO-101, The arm, Assumptions, and Estimates and open items
- Modify: `README.md` (the arm's paragraph)
- Modify: `docs/superpowers/specs/2026-12-02-so101-arm-decisions.md`. Add a short "Fin-Ray gripper
  (2026-12-02)" section: what changed, the measured range, the tool point, the masses, the stow (if
  it moved), the heaviest item, and the F8 wedge note.
- Test: `tests/cad/test_build.py`

**Interfaces:**
- Produces, in `cad.build.bom_markdown`:
  - **A Fasteners row** `| M3 x 20 | 8 | Fin-Ray gripper: its finger plates into the jaws' centre ribs (no nuts) |`.
    It comes from `P.FINRAY_BOLTS`, separate from `fastener_bom`'s printed-part counts.
  - **A "Fin-Ray gripper (printed from the designer's 3MF)" table after Printed parts:** Fixed Jaw ×1
    and Moving Jaw ×1 in PETG, and blade plate ×4 in TPU 95A, each at "6 walls, 25 % infill" with
    its mass from `finray_fit.part_masses_g()`. The masses come from the committed
    `FINRAY_INERTIALS` and `part_masses_g()`; when the 3MF is absent, the table says the masses are
    from the committed constants. The source line reads: "print from
    `cad/vendor/finray/SO101_Fin-Ray_Gripper.3mf` in Bambu Studio with its own profile, plate 1
    switched to PETG; these parts are not in `cad/out/step/` (not ours to export)".
  - **The `so101` row's text:** "the gripper links rebuilt with the Fin-Ray gripper (F5)".
- `so101_status()` names the Fin-Ray meshes' state: present, or "run `python -m cad.finray`".

- [ ] **Step 1: Write the failing tests** in `tests/cad/test_build.py`:
  - the BOM text contains the M3 x 20 row exactly as above;
  - it contains the Fin-Ray table's header and its three part rows;
  - the `so101` row contains "Fin-Ray".
- [ ] **Step 2: Run them.** `python -m pytest tests/cad/test_build.py -v` fails.
- [ ] **Step 3: Implement the `cad/build.py` change.** Run `python -m cad.build` to rewrite the BOM
  block. Make the hand edits:
  - **Build:** copy the 3MF, then run `python -m cad.finray`.
  - **Printing:** the designer's profile; plate 1 in PETG; the plates in 95A TPU (softer grips
    better but is harder to feed).
  - **Assembly → The SO-101:**
    1. Bolt each finger's two plates into its jaw's slots with 4 M3×20 into the centre rib.
    2. Calibrate the gripper's closed end with the jaws pressed together until the ridges mesh.
    3. Calibrate the open end as before.
  - **Assumptions:**
    - the CAD and the sim treat the plates as rigid;
    - the masses are at the designer's profile;
    - `M3X20_MASS_G` is an estimate.
  - **The arm:** the gripper's range, its opening (`jaw_gaps_mm` at the open end), the tool point and
    the heaviest item.
- [ ] **Step 4: Run the tests.** `python -m pytest -q` passes.
- [ ] **Step 5: Commit** `cad/build.py`, `cad/README.md`, `README.md`, the decisions doc and
  `tests/cad/test_build.py`: `docs(arm): Fin-Ray gripper in the BOM, printing and assembly`.

---

### Task 10: Rebase onto `main` and re-measure (spec F11)

- [ ] **Step 1: Check `main`.** `git log --oneline arm-finray..main`. If `main` has nothing new,
  skip to Step 4.
- [ ] **Step 2: Rebase.** `git rebase main`.
  - `params.py`: keep both sides' constants.
  - `mass_properties.json`: regenerate; never hand-merge it.
  - `hexapod/model_builder.py`: if `sim-cad-looks` has landed, check that its visuals pipeline picks
    up the Fin-Ray meshes by name, and adapt to it.
- [ ] **Step 3: Re-measure.** Re-run Task 8's Steps 1–4 on the rebased branch: `ARM_STOW_DEG`, the
  pick clearance, the lidar shadow and the mass file. The same hard stops apply.
- [ ] **Step 4: The full suite and the build.** `python -m pytest -q` and `python -m cad.build` pass.
- [ ] **Step 5: Commit** the re-measures (if any): `fix(arm): re-measured on main after the rebase`.
  Report the branch, the numbers that moved, and the F8 wedge note to the controller.
