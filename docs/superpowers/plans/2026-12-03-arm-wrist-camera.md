# Arm: wrist camera (Orbbec Gemini 336) — Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Put the Orbbec Gemini 336 on the twin-jaw gripper's +y face, raised toward the wrist like the SO-101's
wrist-camera mount, at a measured pose that passes the grasp view (C3) and the jaw and wrist clearances (C5). Give it
a printed bracket, its mass, collision box, sim camera and URDF frame, and make the look-ahead view (C4) a stow rule,
so that Fin-Ray Task 8's stow search runs with the camera on.

**Architecture:**
- A new module, `cad/wrist_camera.py` (numpy, scipy and build123d allowed), owns everything about the camera:
  - the STEP (`cad/vendor/gemini_336.step`, gitignored): checking it, keeping its solids without the FOV markers,
    reading the lenses, holes and port;
  - `python -m cad.wrist_camera`, which writes `gemini_336.stl` and `wrist_cam_bracket.stl` into `so101.ASSETS_DIR`;
  - ray casting against triangle meshes, the C3 grasp view, the C5 clearances, the pose search, the inertial
    measurement, the collision fit and the cable route.
- `cad/so101.py` (stdlib only) puts both meshes on the `gripper` link at `CAMERA_POSE` and adds `CAMERA_INERTIAL` to
  that link's inertial. The sim, the URDF, `cad.arm`'s solids, the stow screen and the lidar shadow then pick the
  camera up by mesh name.
- The bracket is a printed part, `cad/parts/wrist_cam_bracket.py`. It bolts to two M3 bosses that this plan adds to the
  G plan's `cad/parts/gripper_palm.py`. ("The G plan" is `docs/superpowers/plans/2026-12-03-arm-twin-jaw-gripper.md`.)
- The look-ahead rule lives in `cad/arm.py` beside `stow_passes`, which now requires it.

**Tech Stack:** Python 3.13, build123d 0.13, MuJoCo, numpy, scipy, pytest.

**Spec:** `docs/superpowers/specs/2026-12-03-arm-wrist-camera-design.md` (C1–C9), as changed by
`docs/superpowers/specs/2026-12-03-arm-twin-jaw-gripper-design.md`, section "The wrist camera". Where they differ, the
twin-jaw section wins. Read both, plus `docs/superpowers/specs/2026-12-02-arm-finray-gripper-design.md` F5, F6 and F8.
Both specs were amended on 2026-12-05 for the raised mount (the camera spec's "Decisions, 2026-12-05", M1–M8; ruling
P17 revised M3 to 65 mm and added M8), and they agree on it.

**Order of work on `arm-finray`:**
1. The twin-jaw plan's tasks (G1…).
2. These tasks (C0–C10).
3. The stow-fold plan (`docs/superpowers/plans/2026-12-04-arm-stow-fold.md`, S0–S8, added 2026-12-04).
4. Fin-Ray Tasks 8, 9 and 10 (`docs/superpowers/plans/2026-12-03-arm-finray-gripper.md`).

The stow-fold plan takes over Task 8's stow work below: the stow search, D5's |y| band and the stow failures this plan
leaves. The lidar shadows are retired.

**What Fin-Ray Tasks 8–10 must also do.** These are additions; don't rewrite those tasks.

- **Task 8:**
  - `stow_search()` now includes the look-ahead rule (C4, Task C8) and the camera's mass and shape.
  - D5's |y| ≤ `ARM_STOW_HALF_Y` binds the camera here, through its collision box in `ARM_COLLISION["gripper"]`
    (R11). If no stow keeps it in the band, stop and report.
  - If it raises, stop and report its message. The message gives the count under the looser reading (the walk stance
    alone), which is the user's decision.
  - The pick and torque re-measures cover the camera: pick clearance (the camera may touch nothing, D6), held torque,
    heaviest item, CoM margin, and both lidar shadows.
  - `ARM_STOW_LOOK_ROW` and Task C9's camera rows pass.
- **Task 9:**
  - BOM:
    - the `gemini_336` bought-parts row, counted 1 (the arm's, unplaced), its model "Orbbec STEP (`cad.wrist_camera`)";
    - the `so101` row's note that its mass includes the camera and its bracket;
    - the bracket's printed row and its screws, which `fastener_bom` counts from `BuiltPart.screws`;
    - the USB cable: `wrist_camera.cable_length_mm()` against the boxed cable. If that is shorter, name a longer USB 3
      A-to-C cable (an estimate; nothing is bought).
    - The right-angle plug is required (ruling P14): a right-angle USB-C (USB 3) cable or adapter, its cable turned
      toward the camera's back.
      - Its head must fit the +x end's notch. C1 measured that a 12 × 7 mm overmould meets the housing by 2.2 mm³,
        and a 5 mm thick one clears.
      - An adapter adds the boxed cable's straight plug to the head's length. `CAMERA_PLUG_RA` is re-measured from
        the bought part.
  - README's arm section: the camera, its view rules (C3, C4), the right-angle plug (P14), the cable's route and its
    loops.
  - `cad/vendor/MANIFEST.md`: the row for `gemini_336.step` (19733052 B, sha256 `wrist_camera.SHA256`, from
    `Gemini336_CAD_Files_V2.0.zip`, Orbbec's "Download CAD Files (Gemini 330 Series)" page, downloaded 2026-12-03). Its
    License cell says what Orbbec's page states, or "not stated; not redistributed".
  - The decisions doc: every "(my call)" in the camera spec, every **[ruling]** below, and the C3 report's numbers
    (item depth, the palm's share of the rays, each lens's hidden shares).
- **Task 10:**
  - On the rebase, keep both sides' `CAMERA_*` constants.
  - Re-run `python -m cad.wrist_camera`, then the camera's re-measure tests (`CAMERA_POSE`, `CAMERA_INERTIAL`,
    `CAMERA_COLLISION`).

**Decisions and rulings.** The controller's decisions are marked **[decision]** where they apply. This plan's own calls
are **[ruling]**, and Fin-Ray Task 9 records them. The 2026-12-05 amendment's decisions are the camera spec's M1–M8
("Decisions, 2026-12-05"), marked **[M1]**…**[M8]** where they apply. The controller's ledger
(`.superpowers/sdd/2026-12-03-arm-wrist-camera/progress.md`) holds rulings P1–P17, which bind these tasks too.
- R1. `VENDOR["gemini_336"]` has `file=""`. `vendor_parts` would otherwise fuse all 20 of the STEP's solids, FOV
  cones included, and spend about a minute on every mass report. `cad.wrist_camera` owns the STEP.
- R2. The camera's CAD solid is the convex hull of its STL (one clean shell, conservative). Its inertial comes from the
  STEP's kept solids.
- R3. The URDF's `wrist_cam` is massless **[decision]**. This overrides the spec's "fixed link with its mass": the mass
  is in the `gripper` link.
- R4. C3 also needs every gap and item point inside each lens's field of view. Without it a 0° tilt always passes, and
  the tilt is chosen by this rule. *Revised by P10: in view is required of the gap points only; the item points
  outside each lens's view are counted (`item_out_of_view`) and, since 2026-12-05, rank the passing poses (**[M5]**).*
- R5. **[decision]** In C3 the palm takes the old fixed jaw's place. At the grip, the palm (`gripper_tris()`) and both
  fingers (each jaw with its two blades) together block at most `CAMERA_GRIP_BLOCK_MAX` of the item rays. The gap rule
  (no ray blocked) and the open-side item rule bind the two fingers, the parts that open and close; the palm's share
  of the gap rays is reported. *Superseded in part by **[M4]** (2026-12-05): the gap rule and the open-side item rule
  are now the RGB lens's share, at most `CAMERA_RGB_HIDE_MAX`, still the two fingers'. The grip rule and the palm's
  reported share stand.*
- R6. "The grip" is the last whole degree at which a finger touches the item box.
- R7. The wrist-roll clearance is `ARM_STOW_CLEAR`, taken in (r, z) about the roll axis over a full revolution. That
  is conservative against the real −157.2°..162.8° range. *Superseded by P2: it is taken over the wrist_roll joint's
  range (`hexapod.arm.joint_limits()`, −92..97° since S31), as a strict lower bound (P11).*
- R8. The search tries the +y side first, the palm's narrower side (y up to 24 against −28), and the port toward −x
  first. *Superseded in part by **[M1]** and **[M5]** (2026-12-05): the side is +y only (from a high camera on −y the
  gear band blocks the rays to the item). The port still runs over (−1, +1), but every pose is tried, and port −1 is
  the ranking's last tiebreak.*
- R9. The camera's inner face stands `CAMERA_SIDE_GAP` off the widest gripper part on its side. The search models the
  bracket as a slab over the camera's back. The built bracket is held to C5 afterwards (Task C4). *Superseded in part
  by **[M3]** (2026-12-05): the inner face stands `CAMERA_STANDOFF_Y` (65 mm since P17; 55 mm before) from the roll
  axis, and Task C3 deletes `CAMERA_SIDE_GAP`. The slab and Task C4's C5 checks stand.*
- R10. The bracket's print class is the palm's: `PRINT_SETTINGS["link"]` **[decision]** (the G plan's D1).
- R11. **[decision]** The pose search doesn't hold the camera within `ARM_STOW_HALF_Y` at wrist roll 0. Spec C2 puts
  the |y| ≤ 60 rule in the stow, and D5 checks it there: Fin-Ray Task 8's stow search, through the camera's collision
  box (Task C6). `stow_half_width_mm` is reported only. *Since P14, Task C3 also reports `stow_band_mm`: the
  package's least torso |y| over the roll range at the stow's fold, and the roll where it occurs. The right-angle plug
  keeps that within the band near ±90°.*

## Global Constraints

- **Git:**
  - Branch `arm-finray`, in its worktree `.superpowers/worktrees/arm-finray`. Nothing is pushed or merged.
  - Stage by explicit path, never `git add -A` or `git add .`. Never commit `reminder notes.txt`.
  - Commit trailer: `Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>`.
- **What is never committed:**
  - the Fin-Ray 3MF or anything cut from it;
  - `cad/vendor/gemini_336.step`, or any STL made from it;
  - `cad/vendor/so101/assets/` (already gitignored).
- **No vendor downloads** without the user's yes. The STEP is already in the worktree (fetched with the user's yes on
  2026-12-03).
- **`cad/params.py`:**
  - stdlib only;
  - every number named, with a comment; measured ones marked "measured";
  - after every edit, regenerate `cad/out/mass_properties.json` and commit it in the same task:
    `python -c "from cad.build import write_mass_report; write_mass_report()"`.
- **Stdlib-only modules:** `cad/so101.py` and `cad/finray.py`.
- **Units:**
  - `params.py`: mm, deg, g;
  - `so101`, MuJoCo and the STLs: m, rad, kg;
  - build123d and `cad/wrist_camera.py`: mm;
  - quaternions are (w, x, y, z).
- **The camera frame** is the STEP's: +z the optical axis (out of the front window), x the 89.5 mm length (USB-C at the
  +x end), y the 25 mm height. `CAMERA_POSE` maps it into the `gripper` link's frame.
- **Hard stop:** never relax the pick zone, `ARM_ITEM_MASS_G` (150 g), D5 or the torque caps. If a hard check fails,
  stop and report the numbers.
- **Failures that Fin-Ray Task 8 owns.** These stay failing until then. Any other failure is this plan's to fix.
  - `tests/cad/test_arm.py`: `test_stow_is_the_search_result`, `test_stow_holding_torque`,
    `test_stow_screen_keeps_the_stow`, `test_grip_stresses_within_the_in_layer_yield`, `test_arm_rows`
  - `tests/cad/test_assembly.py::test_run_all`
  - `tests/test_arm_kinematics.py::test_150g_within_sustained_over_the_zone`

## Review Focus

1. **A fresh clone with no camera STEP, or with the STEP but `python -m cad.wrist_camera` never run.**
   - The sim and the URDF build with collision boxes only, and nothing refers to a missing STL.
   - Every test that needs the files skips with a reason naming `wrist_camera.FETCH`.
   - The camera rows fail, naming it.

   Tests: C1 `test_skip_reason_names_the_command`, C5 `test_assets_present_needs_the_camera_meshes`, C7
   `test_model_builds_without_camera_meshes`.
2. **A different STEP** (Orbbec revises the file). `write_assets` refuses any file whose sha256 isn't `SHA256`, and
   says so. Test: C1 `test_write_assets_refuses_another_file`.
3. **The gripper's range ends aren't whole degrees.** The clearance and view loops must include both ends as well as
   every whole degree. Tests: C2 `test_gripper_degrees_include_the_ends`, C4 `test_camera_clears_both_jaws`.
4. **The camera turned 180° so its port points the other way.** The sim camera's image must still match the real one:
   its axes are the lens's (x right, y down, looking along +z), so software rotates both images alike. Test: C7
   `test_wrist_cam_axes_are_the_lens`.
5. **Stale measured constants after a twin-jaw re-measure** (palm, jaws or tool point moved). Each `CAMERA_*`
   re-measure test names its constant. Tests: C3 `test_camera_pose_is_params`, C5 `test_camera_inertial_is_params`,
   C6 `test_camera_box_is_params`.
6. **The view rule's reading** **[M4]**. Only the RGB lens's shares pass or fail, each pick on its own. A depth imager
   that loses every ray must still pass; the RGB lens losing more than a quarter at one degree must fail. Tests: C3
   `test_grasp_view_rgb_hide_rule`, `test_grasp_view_depth_shares_never_fail`.
7. **Clear when open** **[M8]** (P17). With the jaws fully open, a finger, the palm, the wrist or the bracket in the
   RGB lens's frame must fail; the depth imagers' frames are reported only. Tests: C3
   `test_open_view_counts_a_finger`, `test_search_needs_a_clear_open_view`, `test_stored_pose_clear_when_open`; C4
   `test_bracket_keeps_the_colour_frame_clear`.

---

### Task C0: Workspace and baseline

- [ ] **Step 1: Check the G plan is done.**
  - Its last task is committed on `arm-finray`, and the worktree has no uncommitted changes.
  - `cad/parts/gripper_palm.py`, `cad/parts/gripper_jaw_a.py`, `cad/parts/gripper_jaw_b.py` and `cad/twin_jaw.py`
    exist.
  - `so101.links()` has a `jaw_b` link.
  - `hexapod.arm.GRASP_OFFSET == 0`.
  - If any of this is missing, stop and report.
- [ ] **Step 2: Check the STEP.**
  - `cad/vendor/gemini_336.step` is 19733052 bytes, with sha256
    `79ee563a2917d94a829e26d27ea72f8ca9a97e1be274763777b8ba3ab02b2051`.
  - If it's absent, copy it from the main checkout's `cad/vendor/`. Don't download it.
- [ ] **Step 3: Baseline.**
  - Run `python -m pytest -q`.
  - The failures are exactly the Task-8-owned list in Global Constraints, plus whatever the G plan's last report
    lists. Write the list down for Task C10.
- [ ] **Step 4:** Nothing to commit: this plan was committed with the G plan, before G1.

---

### Task C1: The camera as a part (spec C1)

**Files:**
- Create: `cad/wrist_camera.py`; Test: `tests/cad/test_wrist_camera.py`
- Modify:
  - `cad/params.py`: `VENDOR["gemini_336"]`, and the camera's constants below;
  - `cad/so101.py`: `CAMERA_MESHES`, `camera_present()`;
  - `tests/cad/test_components.py:113`: subtract `{"gemini_336"}` as well, since the camera is on the arm, not the
    body.

**Interfaces:**
- Produces, in `cad/params.py`:
  - `VENDOR["gemini_336"] = VendorSpec("", (90.0, 25.0, 30.7), 99.0, _NO_ALIGN, <source naming Orbbec's store, Seeed's
    wiki and cad.wrist_camera's STEP>)` **[ruling R1]**;
  - measured from the STEP, camera frame, mm:
    - `CAMERA_HOUSING` (the kept solids' bounding-box size);
    - `CAMERA_RGB_LENS`, and `CAMERA_DEPTH_LENSES` (two points, −x first): lens centres on the front window;
    - `CAMERA_BACK_HOLES` (two axis points on the back face);
    - `CAMERA_USB_PORT` (the USB-C opening's centre on the +x end face);
  - from the datasheet and drawing: `CAMERA_HOLE_THREAD = 3.0`, `CAMERA_RGB_FOV_DEG = (86.0, 55.0)` and
    `CAMERA_DEPTH_FOV_DEG = (90.0, 65.0)` (each along camera x, then y), `CAMERA_DEPTH_MIN = 100.0`;
  - estimates: `CAMERA_PLUG = (25.0, 12.0, 7.0)` (the USB-C plug's overmould: length out of the end face, width,
    thickness), `CAMERA_CABLE_D = 4.5`, `CAMERA_CABLE_BEND_R = 25.0`. Task C3 replaces `CAMERA_PLUG` and
    `CAMERA_CABLE_BEND_R` with the right-angle plug's `CAMERA_PLUG_RA` and `CAMERA_CABLE_RUN` (ruling P14).
- Produces, in `cad/so101.py` (stdlib):
  - `CAMERA_MESHES = ("gemini_336", "wrist_cam_bracket")`;
  - `camera_present() -> bool` (both STLs are in `ASSETS_DIR`);
  - `CAMERA_FETCH`: "save Orbbec's `[3D][STP]Gemini 336 Asm with FOV_V2.0_20241107.stp` (in
    Gemini336_CAD_Files_V2.0.zip, from Orbbec's 'Download CAD Files (Gemini 330 Series)' page; ask the user first) as
    cad/vendor/gemini_336.step, then run python -m cad.wrist_camera". It lives here so `assets_missing()` can name it
    without importing numpy.
- Produces, in `cad/wrist_camera.py`:
  - `Vec3 = tuple[float, float, float]`, `Quat = tuple[float, float, float, float]`;
  - `STEP_PATH`, `SIZE = 19733052`, `SHA256` (the full hash above), `FETCH = so101.CAMERA_FETCH`;
  - `step_present() -> bool`, `verified() -> bool`;
  - `missing() -> str`: '' when `verified()`, `so101.camera_present()`, and every STL of the `gripper`,
    `moving_jaw_so101_v1` and `jaw_b` links but the camera's are present. Otherwise it says which are missing,
    naming `FETCH` and `so101.assets_missing()`.
  - `camera_solids() -> list[Shape]` (cached): the STEP's solids, minus every solid whose bounding box reaches more
    than 5 mm past the largest solid's max z. Those are the FOV markers, which reach metres ahead.
  - `lens_centres() -> tuple[Vec3, Vec3, Vec3]`: the RGB lens, then the depth imagers at −x and +x. Each is the
    centre of the largest circular edge on the front within 3 mm of its nominal x (+11, −25, +25), on y 0, at the
    window's z.
  - `back_holes() -> tuple[Vec3, Vec3]` (the two smallest-radius cylinders opening on the back face) and
    `usb_port() -> Vec3`.
  - `write_assets(dest: Path | None = None) -> list[Path]`: `gemini_336.stl` in m, binary, camera frame. Task C4 adds
    the bracket's STL. It raises `ValueError` mentioning "sha256" unless `verified()`.
  - `main(argv=None) -> int` and `if __name__ == "__main__"`: the `python -m cad.wrist_camera` command
    **[decision]**.
  - `cad.arm` imports this module from Task C5 on, so each module imports the other inside functions.
- Test markers, in `tests/cad/test_wrist_camera.py`:
  - `needs_camera_step = skipif(not wrist_camera.verified(), reason=wrist_camera.FETCH)`;
  - `needs_camera = skipif(bool(wrist_camera.missing()), reason=wrist_camera.missing())`.

- [ ] **Step 1: Write the failing tests:**
  - `test_vendor_entry`: `VENDOR["gemini_336"]` has `mass_g == 99.0`, `file == ""` and `size == (90.0, 25.0, 30.7)`.
  - `test_write_assets_refuses_another_file(tmp_path, monkeypatch)`: point `STEP_PATH` at a 10-byte file.
    `write_assets(tmp_path)` raises `ValueError` matching "sha256".
  - `test_skip_reason_names_the_command(monkeypatch, tmp_path)`: point `STEP_PATH` at a missing file. `missing()`
    contains `FETCH` and "cad/vendor/gemini_336.step".
  - `@needs_camera_step test_kept_solids_are_the_housing`: the kept solids' joint bounding-box size equals
    `CAMERA_HOUSING` to 0.05, and `(89.5, 25.0, 30.7)` to 0.2. The failure message names `CAMERA_HOUSING`.
  - `@needs_camera_step test_features_are_params`:
    - `lens_centres()` equals `(CAMERA_RGB_LENS, *CAMERA_DEPTH_LENSES)` to 0.05;
    - the RGB x is 11 ± 1.5, the depth x's −25 ± 1.5 and +25 ± 1.5, and every y is 0 ± 0.5;
    - `back_holes()` equals `CAMERA_BACK_HOLES` to 0.05, with the holes 45 ± 0.2 apart;
    - `usb_port()` equals `CAMERA_USB_PORT` to 0.05, with its x within 1 of the housing's +x end.

    Each failure message names its constant.
  - `@needs_camera_step test_write_assets_writes_the_camera(tmp_path)`: the written `gemini_336.stl`'s bounding-box
    size is `CAMERA_HOUSING / 1000` to 1e-4 m.
- [ ] **Step 2: Run them.** `python -m pytest tests/cad/test_wrist_camera.py -v` fails, because the module doesn't
  exist.
- [ ] **Step 3: Implement and measure.**
  - Write the module and the `so101` additions.
  - Run the measuring functions and write the constants, with comments. Run `python -m cad.wrist_camera`.
  - Fix `test_components.py:113`.
  - Regenerate `mass_properties.json`: `vendor_sources()` now lists `gemini_336`.
- [ ] **Step 4: Run the tests.** `python -m pytest tests/cad/test_wrist_camera.py tests/cad/test_components.py tests/cad/test_build.py tests/cad/test_so101.py -q`
  passes.
- [ ] **Step 5: Commit** `cad/wrist_camera.py`, `cad/params.py`, `cad/so101.py`, `cad/out/mass_properties.json`,
  `tests/cad/test_wrist_camera.py` and `tests/cad/test_components.py`, as
  `feat(arm): the Gemini 336 from Orbbec's STEP (wrist camera C1)`.

---

### Task C2: Rays, views and clearances (spec C3, C5)

**Files:**
- Modify: `cad/wrist_camera.py`, `cad/params.py`; Test: `tests/cad/test_wrist_camera.py`

**Interfaces:**
- Consumes:
  - `hexapod.arm.link_transforms(q)` (m; after the G plan it also poses `jaw_b` from the gripper angle);
  - `so101.site("gripperframe")` (the tool point, on the mirror plane), and `hexapod.arm.GRASP_OFFSET` (0);
  - `cad.arm.pick_poses()` (25 × (target, IKResult));
  - `cad.finray_fit.mesh_distance(a, b)` (the G plan's G10 keeps it there);
  - `cad.twin_jaw.mesh_frames(deg)`, `so101.twin_meshes()` and `twin_jaw.mirror_x()` (the mirror plane, mm).
- Produces, in `cad/params.py` (spec values unless marked):
  - `CAMERA_GAP_PAST = 30.0` (the gap runs this far past the fingertips);
  - `CAMERA_GAP_HALF = 30.0` (my call: the gap grid reaches this far either side of the mirror plane, half the
    item's 60 mm);
  - `CAMERA_GRIP_BLOCK_MAX = 0.25`;
  - `CAMERA_TILT_MAX_DEG = 30.0`;
  - `CAMERA_BRACKET_T = MIN_WALL`;
  - `CAMERA_SIDE_GAP = ARM_STOW_CLEAR + 1.0` (my call: C5's 3 mm plus 1 mm of printing slack) **[ruling R9]**. Task C3
    replaces it with `CAMERA_STANDOFF_Y` **[M3]**.
- Produces, in `cad/wrist_camera.py`. Module constants: `RAY_GRID = 4.0` (mm between ray targets), `RAY_START = 0.5`
  (mm in front of a lens where rays start), `SAMPLE = 0.5` (mm, the surface sampling for (r, z)).
  - `@dataclass(frozen=True) class CameraPose`:
    - `side: int` (+1 on the gripper's +y side);
    - `port: int` (+1 when the USB-C end points to +x);
    - `tilt_deg: float`;
    - `pos: Vec3` (mm, gripper frame: the camera frame's origin);
    - `quat: Quat`.
  - `camera_rotation(side: int, port: int, tilt_deg: float) -> np.ndarray`. As columns: x_cam = (port, 0, 0),
    z_cam = (0, −side·sin t, −cos t), y_cam = z_cam × x_cam.
  - `pose_matrix(pose) -> np.ndarray` (4×4, mm).
  - `lens_points(pose) -> np.ndarray`: (3, 3), RGB first, in the gripper frame.
  - `in_view(d: np.ndarray, fov_deg: tuple[float, float]) -> np.ndarray[bool]`: d is (n, 3) in camera axes; true when
    d_z > 0 and |atan2(d_x, d_z)| ≤ fov_x/2 and |atan2(d_y, d_z)| ≤ fov_y/2.
  - `segments_hit(starts, ends, tris) -> np.ndarray[bool]`: (n,) whether a triangle crosses each segment strictly
    inside it (t in (1e-9, 1 − 1e-9)). It uses Möller–Trumbore, vectorised, with triangles in chunks of 256: each
    chunk's AABB is slab-tested against every segment, and only the survivors are tested exactly.
  - `hull_tris() -> np.ndarray` (cached): the convex hull of `gemini_336.stl`'s vertices (scipy), outward, camera
    frame mm **[ruling R2]**.
  - `camera_package(pose, bracket: str = "slab") -> np.ndarray` (n, 3, 3), gripper frame, mm. It holds:
    - the hull;
    - the plug: a `CAMERA_PLUG` box out of the port, along port·x;
    - the bend: a box `CAMERA_CABLE_BEND_R + CAMERA_CABLE_D` on along x past the plug and the same up +z_g,
      `CAMERA_CABLE_D` wide (Task C3 replaces the plug and the bend with the right-angle head and the cable's run,
      ruling P14);
    - with `"slab"`, the bracket as one slab over the camera's back face, `CAMERA_BRACKET_T + M3_HEAD_H` thick
      (plate and screw heads) **[ruling R9]**. Task C4 adds `"part"`.
  - `gripper_tris() -> np.ndarray`: the `gripper` link's meshes but `CAMERA_MESHES`, each distinct (name, pos, quat)
    once, gripper frame mm.
  - `finger_tris(deg: float) -> dict[str, np.ndarray]`: `"jaw_a"` and `"jaw_b"`, each finger's jaw plus its two
    blades, gripper frame mm, at gripper angle `deg`.
  - `gripper_degrees() -> np.ndarray`: every whole degree inside the gripper joint's range (`so101.links()`), plus
    both ends.
  - `jaw_clearance_mm(tris) -> tuple[float, float, str]`: the smallest distance from `tris` to either finger over
    `gripper_degrees()`, as (mm, deg, finger).
  - `wrist_tris() -> np.ndarray`: the `wrist` link's meshes in the gripper frame at roll 0, mm.
  - `wrist_roll_clearance_mm(tris) -> float`: (r, z) about z_g, over a full revolution **[ruling R7]**. It samples
    `tris` and `wrist_tris()` every `SAMPLE`, takes the cKDTree minimum in (r, z), and subtracts `SAMPLE`.
  - `@dataclass(frozen=True) class GraspView`:
    - `ok: bool`;
    - `out_of_view: int`, `gap_blocked: int`, `item_blocked: int`;
    - `grip_block: float` (the worst pose; the palm and both fingers) **[R5]**;
    - `palm_block: float` (the palm's largest share of the gap rays over `gripper_degrees()`; reported) **[R5]**;
    - `item_depth_mm: tuple[float, float]` (the item's nearest point along the RGB axis at the grip; min and max over
      the poses; reported);
    - `worst: str`.
  - `grasp_view(pose) -> GraspView`. `ok` needs `out_of_view == gap_blocked == item_blocked == 0` and
    `grip_block <= CAMERA_GRIP_BLOCK_MAX`.

> **As built, and as amended (2026-12-05).** C2 was built with the ledger's rulings P8–P12. The gap counts only at the
> degrees where the fingers are apart, their faces at least `RAY_GRID` apart (`_apart`). The gap's rows are bounded
> by the fingertips. In view is required of the gap points only, and the item points' counts are reported. Task C3
> then changes `ok` **[M4]**: the rules below that no finger blocks a gap or item ray become the RGB lens's share, at
> most `CAMERA_RGB_HIDE_MAX`. The blocked counts stay, reported.

**The grasp view, `grasp_view(pose)`.** Rays go from each of the three lenses, starting `RAY_START` out along the
optical axis, to grid points.
- **Gap points:**
  - They lie in the gripper's x–z plane through the tool point, in rows `RAY_GRID` apart in z. The rows run from the
    tool point's z down to `CAMERA_GAP_PAST` below the lower of the tool point and the fingers' lowest vertex at that
    degree.
  - In each row, x runs between the two fingers' innermost vertices within ±`RAY_GRID`/2 of that z, inset by
    `RAY_GRID`/2. It is capped at ±`CAMERA_GAP_HALF` from the tool point's x (rows with no finger vertex use the cap).
  - At every degree of `gripper_degrees()`, no finger blocks a ray to a gap point.
- **Item points:** at each pick pose k:
  - The item is the `ARM_ITEM_SIZE` box, torso-aligned, centred at tool + `GRASP_OFFSET` · closing axis. It is
    expressed in the gripper frame through `inv(T_gripper(q_k))`.
  - The targets are grid points `RAY_GRID` apart, inset by half a step, on the faces facing the RGB lens.
  - `fit_k` is the first degree in `gripper_degrees()` at which neither finger meets the box (`mesh_distance > 0`,
    and no finger vertex inside it). If it never fits, that is an item failure.
  - From `fit_k` to the open end, no finger blocks an item ray.
  - At the grip (the degree before `fit_k`, or the closed end when `fit_k` is the first) **[ruling R6]**, the palm and
    the two fingers together block at most `CAMERA_GRIP_BLOCK_MAX` of the pose's item rays, all three lenses pooled
    **[R5]**.
- **In view:** every gap and item point is inside each lens's field of view: RGB `CAMERA_RGB_FOV_DEG`, depth
  `CAMERA_DEPTH_FOV_DEG` **[ruling R4]**.
- **Palm share:** at each degree, the fraction of the gap rays that `gripper_tris()` blocks; the largest is reported
  **[R5]**.

- [ ] **Step 1: Write the failing tests:**
  - `test_segments_hit_a_triangle`. Take the triangle (0,0,0), (10,0,0), (0,10,0). Then:
    - (1,1,−1)→(1,1,1) hits;
    - (1,1,1)→(1,1,2) doesn't;
    - (6,6,−1)→(6,6,1) doesn't;
    - (1,1,−1)→(1,1,0) doesn't, because it ends on the triangle.
  - `test_segments_hit_matches_brute_force`: with seed 0, 500 random segments against 300 random triangles in a
    100 mm cube give the same result as a one-segment-at-a-time loop.
  - `test_camera_rotation`:
    - `camera_rotation(1, 1, 0)` has columns (1,0,0), (0,−1,0), (0,0,−1);
    - `camera_rotation(−1, −1, 20)` has z column (0, sin 20°, −cos 20°);
    - both have determinant 1.
  - `test_in_view`: with fov (86, 55), (tan 42°, 0, 1) and (0, tan 27°, 1) are in; (tan 44°, 0, 1), (0, tan 28°, 1)
    and (0, 0, −1) are out.
  - `test_roll_clearance_is_radial`: monkeypatch `wrist_tris` to a 1 mm triangle at r 40, z 0. A 1 mm triangle at
    r 20, z 0, on the opposite azimuth, gives `wrist_roll_clearance_mm` 20 ± 2·`SAMPLE`.
  - `test_gripper_degrees_include_the_ends`: monkeypatch the range to (−16.5°, 100.4°). The result starts −16.5,
    −16, … , 100, 100.4.
  - `test_grasp_view_with_no_fingers(monkeypatch)`:
    - `finger_tris` and `gripper_tris` give empty arrays;
    - the pose looks straight down (side 1, port 1, tilt 0) with the RGB lens 200 mm above the tool point;
    - the result is `ok`, with `grip_block == 0` and `palm_block == 0`.
  - `test_grasp_view_counts_a_wall(monkeypatch)`: the same, but `finger_tris` gives `"jaw_a"` a 400 mm square (two
    triangles) 50 mm under the lenses. Then `gap_blocked` and `item_blocked` are > 0, `grip_block == 1.0`, and the
    result is not `ok`.
  - `test_grasp_view_counts_the_palm(monkeypatch)` **[R5]**: the same, but the square is `gripper_tris`' and
    `finger_tris` gives empty arrays. Then `gap_blocked == item_blocked == 0`, `palm_block == 1.0`,
    `grip_block == 1.0`, and the result is not `ok`.
- [ ] **Step 2: Run them.** `python -m pytest tests/cad/test_wrist_camera.py -v` fails on these.
- [ ] **Step 3: Implement.** Add the params, and regenerate `mass_properties.json`.
- [ ] **Step 4: Run the tests.** The command from Step 2 passes.
- [ ] **Step 5: Commit** `cad/wrist_camera.py`, `cad/params.py`, `cad/out/mass_properties.json` and the tests, as
  `feat(arm): wrist camera ray casting, grasp view and clearances (C3, C5)`.

---

### Task C3: The camera's pose (spec C2, C3: the raised mount, [M1]–[M5], [M8]; the right-angle plug, P14; P17)

> **Amended by ruling P17 (2026-12-05), after C3's first commit (8942e43).** The user chose a 65 mm stand-off and the
> rule that the colour frame is clear with the jaws open **[M8]**. The changes: `CAMERA_STANDOFF_Y` 65.0, the
> `OPEN_VIEW_*` constants, `open_view_hidden`, the search's step 6, its tests, and the report's open-frame shares.
> `grasp_view`'s `ok` and the **[M5]** ranking are unchanged.

**Files:**
- Modify: `cad/wrist_camera.py`, `cad/params.py`; Test: `tests/cad/test_wrist_camera.py`
  (`test_plug_runs_along_port_x` becomes `test_plug_turns_along_the_back`)

**Interfaces:**
- Consumes: Task C2's functions as built (rulings P8–P12): `make_pose`, `lens_points`, `camera_package`, `hull_tris`,
  `finger_tris`, `jaw_clearance_mm`, `wrist_roll_clearance_mm` (over the joint's range, P2; a strict lower bound,
  P11), `_apart`, `_gap_points` and `grasp_view`. For **[M8]**: `gripper_tris`, `wrist_tris`, `gripper_degrees`,
  `roll_window_deg`, `in_view` and `segments_hit`.
- Produces, in `cad/params.py`:
  - `CAMERA_STANDOFF_Y = 65.0` **[M3]** (P17): chosen by the user, not measured. It is mm from the wrist-roll axis to
    the hull's inner face, along the gripper's y. There, with the jaws open, the colour frame is clear of the gripper
    and the wrist **[M8]**, and the grasp view is better than at 55 mm; it costs about 1 N·cm more on the wrist roll.
    Its comment keeps the record: 55.0 first, the spot the user was first shown and approved (2026-12-05). It replaces
    `CAMERA_SIDE_GAP`: delete that constant and its mention in the section's header comment.
  - `CAMERA_RGB_HIDE_MAX = 0.25` **[M4]**: the user's quarter (2026-12-05). It is the most of the RGB lens's rays the
    fingers may hide: to the gap, at a degree where they are apart, or to a pick's item, at a degree where it fits.
  - The right-angle plug (ruling P14), in place of `CAMERA_PLUG`. Delete `CAMERA_PLUG` and `CAMERA_CABLE_BEND_R`
    (grep first: nothing else reads them; C9's loops use `CAMERA_CABLE_LOOP_R`). The new constants:
    - `CAMERA_PLUG_RA = (12.0, 12.0, 25.0, 7.0)`, in mm: (reach, width, length, thickness). "Estimate: a typical 90°
      USB-C head; re-measure from the bought part." It is the head's envelope in the camera frame:
      - reach: out of the receptacle's mouth (`CAMERA_USB_PORT`) along camera +x (the gripper's port x);
      - width: along camera y, centred on the port;
      - length: from the port's axis along −z_cam (the camera's back, up toward the wrist);
      - thickness: the plug's own, centred on the port's axis, so the head also reaches half of it along +z_cam.
    - `CAMERA_CABLE_RUN = 30.0` (P14): the cable's straight run past the head along −z_cam, `CAMERA_CABLE_D` square,
      centred on the head's middle in x and y. Its bend up the arm comes after this, along C9's route.
  - measured by `camera_pose_search()`:
    - `CAMERA_SIDE` (+1 **[M1]**) and `CAMERA_PORT` (±1);
    - `CAMERA_TILT_DEG` (whole degrees);
    - `CAMERA_POSE = ((x, y, z), (w, qx, qy, qz))` (mm, gripper frame; position to 0.01, quaternion to 1e-6).
- Produces, in `cad/wrist_camera.py`: module constants `Z_STEP = 0.5` and `Z_SCAN = 60.0` (mm); for **[M8]** (P17),
  `OPEN_VIEW_STEP_DEG = 0.5` (deg, the frame grid's largest step; P18, in place of a 1° `OPEN_VIEW_STEP`),
  `OPEN_VIEW_RAY = 2000.0` (mm, how far from the lens the rays
  run) and `OPEN_VIEW_ROLL_STEP = 10.0` (deg, the wrist's roll sampling); and:
  - `flex_axis_z_mm() -> float` **[M2]**: the wrist_flex joint's axis's height in the gripper frame, mm.
    - It is the `wrist` link's origin through `inv(T_gripper) @ T_wrist` at q = 0 (`hexapod.arm.link_transforms`).
    - The axis lies level in that frame (its direction's z is 0), so the height is the same at every roll and all
      along the axis.
    - The controller measured 61.1.
  - `GraspView` gains four fields **[M4]**. Each is a per-lens triple in `item_out_of_view`'s order (the RGB lens, then
    the depth imagers at camera −x and +x), defaulting to (0.0, 0.0, 0.0):
    - `gap_hidden`: the worst apart degree's share of that lens's gap rays that the fingers hide;
    - `item_hidden`: the worst (pick, degree)'s share of that lens's rays to the pick's item that the fingers hide,
      over each pick's degrees from its fit to the open end. A pick whose item never fits counts 1.0;
    - `gap_hidden_all` and `item_hidden_all`: the same rays, pooled over every such degree (and pick).

    Every existing field stays. `gap_blocked` and `item_blocked` keep their counts, now reported only.
  - **`grasp_view(pose).ok`** **[M4]** needs all of:
    - `out_of_view == 0` (P10: every gap point is in every lens's view, at the apart degrees);
    - `gap_hidden[0] <= CAMERA_RGB_HIDE_MAX`;
    - `item_hidden[0] <= CAMERA_RGB_HIDE_MAX`, each pick on its own. At 65 mm and tilt 19° spike 8 measured the worst
      at 0.093 (P17); at 55 mm and tilt 20°, spike 6 measured 12.0% (pick 2 at its fit, 16°). A pick that never fits
      fails here;
    - `grip_block <= CAMERA_GRIP_BLOCK_MAX` (unchanged, R5).

    The depth imagers' shares never bear on `ok`. `worst` names the RGB lens's worst gap degree and worst (pick,
    degree), and gives the depth imagers' shares.
  - `stored_pose() -> CameraPose`, from those params (`make_pose`);
  - `camera_package(pose, bracket="slab", cable: bool = True)` (P14): the hull, the head (`CAMERA_PLUG_RA`), the
    cable's run (`CAMERA_CABLE_RUN`, left out with `cable=False`) and the slab. The straight plug and its bend go. The
    head stays within the hull's x extent: the mouth is at camera x 32.5, and the hull ends at about 44.7.
  - `stow_half_width_mm(pose) -> float`: the package's largest |y|, torso frame, at
    q = (`STOW_PAN_DEG`, 0, 0, 0, 0, closed gripper). Reported, not a search rule **[R11]**;
  - `stow_band_mm(pose) -> tuple[float, float]` (P14; reported, **[R11]**): (mm, roll deg), the least over the wrist
    roll's range (`roll_window_deg()`, every 0.5°, ends included) of the package's largest torso |y|.
    - It is taken at the stow spec's fold, q = (`STOW_PAN_DEG`, −80, 90.8, 4, roll, closed gripper).
    - At pan 0 the lift, elbow and flex turn about axes along the torso's y, so they don't change it.
    - Measured for P14 (2026-12-05), with the head and the cable's run at the approved pose: 44.9 mm at −87.5°, and
      48.7 and 48.3 mm at −90° and +90°. That was at 55 mm; at 65 mm spike 8 measured 44.9 mm (P17).
  - `open_view_hidden(pose) -> tuple[float, float, float]` **[M8]** (P17): per lens, in `item_out_of_view`'s order (the
    RGB lens, then the depth imagers at camera −x and +x), the share of that lens's frame grid that the open gripper or
    the wrist covers.
    - The open end is `gripper_degrees()[-1]`, the gripper joint's top end (96.0°). The stow plan's S2 later adds
      `cad.arm.open_gripper_deg()`, the same end rounded into the range to 0.1°.
    - The grid, in camera axes: the directions (tan a_x, tan a_y, 1), with a_x and a_y each from
      `np.linspace(-fov/2, +fov/2, n)`, the field's edges included. Here n is the fewest that keep the step at most
      `OPEN_VIEW_STEP_DEG`, and a_x, a_y are the angles `in_view` reads (P18: a grid of whole degrees stopped short of
      the frame's edge band). The RGB lens takes `CAMERA_RGB_FOV_DEG`, the depth imagers `CAMERA_DEPTH_FOV_DEG`.
    - Each ray starts `RAY_START` out along the optical axis, as `grasp_view`'s do, and ends `OPEN_VIEW_RAY` from the
      lens along its direction.
    - The meshes: `gripper_tris()`, both fingers' `finger_tris` at the open end, and `wrist_tris()` posed at each roll
      (inv(T_gripper) @ T_wrist at that roll, through `hexapod.arm.link_transforms`). The rolls are every whole
      multiple of `OPEN_VIEW_ROLL_STEP` inside `roll_window_deg()`, plus both its ends.
    - A ray counts once, whatever it meets. The share is the rays hit over the lens's grid.
  - `camera_pose_search() -> CameraPose` (cached).

**The search** **[M1]–[M5]**. It is deterministic.

Side is +1 only **[M1]**. For port in (−1, +1) and tilt in 0, 1, …, `CAMERA_TILT_MAX_DEG`:
1. **Rotation:** `camera_rotation(1, port, tilt)`.
2. **x:** put the depth imagers' midpoint (the mean x of `lens_points(pose)[1:]`) on the tool point's x, the mirror
   plane **[M1]**. The RGB lens is then 11 mm off it.
3. **y:** put the hull's least y (its inner face, at this tilt) at `CAMERA_STANDOFF_Y` **[M3]**.
4. **z** **[M2]**:
   - start with the package's top (the max z of `camera_package(pose, cable=False)`: the hull, the plug's head and
     the slab) at `flex_axis_z_mm()`. The cable's run goes on up past it toward the wrist, as the cable must; the
     clearances below hold it (P14; the spec's C2);
   - lower it by `Z_STEP` until `wrist_roll_clearance_mm(package) >= ARM_STOW_CLEAR`;
   - if it still fails `Z_SCAN` down, this combination fails.
5. **Cheap check:** `jaw_clearance_mm(package)[0] >= ARM_STOW_CLEAR`. This is the plug check, since the package
   includes the plug's head and the cable's run. The roll clearance (step 4) is taken with them too.
6. **Clear when open** **[M8]** (P17, hard): `open_view_hidden(pose)[0] == 0`. The depth imagers' entries are
   reported only.
7. **The full check:** `grasp_view(pose).ok` (unchanged).

Every combination is tried: at most 62 grasp views, at C2's measured 2.5–4 s each. Among those that pass, the search
takes the first by **[M5]**:
1. the fewest item points out of view, `sum(item_out_of_view)`;
2. then the smallest `max(item_hidden[1], item_hidden[2])`, the worst per-degree item share either depth imager loses;
3. then the smaller tilt;
4. then port −1.

If nothing passes, it raises `ValueError` with one line per port: the tilt that got furthest, which step failed there,
and that step's numbers. For step 6 those are the three open-frame shares; for step 7, the RGB lens's shares, the
grip block and the out-of-view count.

- [ ] **Step 1: Write the failing tests:**
  - `test_depth_pair_over_the_mirror_plane` (params only; it replaces `test_lens_over_the_mirror_plane`): the mean x of
    `lens_points(stored_pose())[1:]` equals `site("gripperframe")`'s x in mm, to 0.01.
  - `test_camera_on_the_plus_y_side` (params only): `P.CAMERA_SIDE == 1` and `stored_pose().side == 1`.
  - `test_flex_axis_height`:
    - at 5 random arm poses (seed 0), the `wrist` link's origin in the gripper frame has z `flex_axis_z_mm()`, to
      1e-9 mm, and the wrist_flex axis's direction there has z 0, to 1e-9;
    - the value is 61.1 ± 0.1 (the controller's measure). The failure message says the arm model moved.
  - `@needs_camera test_package_top_under_the_flex_axis`: the max z of `camera_package(stored_pose(), cable=False)` is
    at most `flex_axis_z_mm()` + 1e-6.
  - `test_plug_turns_along_the_back(monkeypatch)` (P14; it replaces `test_plug_runs_along_port_x`). Use the same
    12-triangle stand-in hull, tilt 20 and pose, for either port:
    - the head (the next 12 triangles) runs, relative to the mouth, `CAMERA_PLUG_RA[0]` along the gripper's port x
      (0 to 12), ±6 along camera y, and from +3.5 to −25 along camera z;
    - the cable's run (the 12 after it) is `CAMERA_CABLE_D` square, centred 6 along port x and 0 along camera y, from
      −25 to −55 along camera z;
    - nothing lies off those three axes;
    - with `cable=False`, those 12 cable triangles are gone and nothing else changes.
  - `@needs_camera test_stow_band(monkeypatch)` (P14): `stow_band_mm(stored_pose())`'s roll is inside
    `roll_window_deg()`. Its mm equals the package's largest torso |y| at that roll (posed with
    `hexapod.arm.link_transforms`), to 1e-6, and no whole-degree roll in the range gives less.
  - `@needs_camera test_camera_pose_is_params`. `camera_pose_search()` equals `stored_pose()`:
    - side, port and tilt exactly;
    - position to 0.01 mm;
    - quaternion to 1e-6.

    The failure message names `CAMERA_POSE` (or `CAMERA_SIDE`, `CAMERA_PORT`, `CAMERA_TILT_DEG`).
  - `@needs_camera test_stored_pose_passes`. With `pose = stored_pose()`:
    - `grasp_view(pose).ok`;
    - the hull's least y at the pose is `CAMERA_STANDOFF_Y`, to 0.01;
    - `jaw_clearance_mm(camera_package(pose))[0] >= ARM_STOW_CLEAR`;
    - `wrist_roll_clearance_mm(camera_package(pose)) >= ARM_STOW_CLEAR`;
    - `0 <= CAMERA_TILT_DEG <= 30`.
  - `test_open_view_counts_a_finger(monkeypatch)` **[M8]** (P17). Start from C2's no-fingers set-up (`gripper_tris`
    empty, the pose straight down with the RGB lens 200 mm above the tool point), with `wrist_tris` empty too.
    - `finger_tris` gives `"jaw_a"` the square of `test_grasp_view_rgb_hide_rule` below, under the RGB lens, at the
      open end. Then `open_view_hidden(pose)` is (1.0, 0.0, 0.0).
    - With both fingers empty, it is (0.0, 0.0, 0.0).
  - `@needs_camera test_search_needs_a_clear_open_view(monkeypatch)` **[M8]** (P17):
    - clear the search's cache before and after;
    - monkeypatch `wrist_roll_clearance_mm` and `jaw_clearance_mm` to pass, and `grasp_view` to a passing stub that
      counts its calls;
    - `gripper_tris` and `wrist_tris` give empty arrays. `finger_tris` gives `"jaw_a"` a 4 m square (two triangles)
      level at gripper z −200 mm, centred under the gripper, so it fills part of every pose's frame;
    - `pytest.raises(ValueError)`, the message names the open view (step 6), and the stub was never called.
  - `@needs_camera test_stored_pose_clear_when_open` **[M8]** (P17): `open_view_hidden(stored_pose())[0] == 0`. The
    failure message gives all three shares.
  - `test_grasp_view_rgb_hide_rule(monkeypatch)` **[M4]**. Start from C2's no-fingers set-up: `gripper_tris` empty,
    and the pose straight down (side 1, port 1, tilt 0) with the RGB lens 200 mm above the tool point.
    - `finger_tris` gives `"jaw_b"` (the −x finger, so the gap's rows stay open) a square under the RGB lens. The
      square hides every ray from that lens and none from the depth imagers: for example 16 mm wide, 5 mm under the
      lens, square to its axis.
    - It gives the square at every degree but the closed end, where both fingers are empty, so the grip stays clean.
    - Then `gap_hidden[0] == item_hidden[0] == 1.0`, the depth imagers' entries are 0, `grip_block == 0`, and the
      result is not `ok`.
  - `test_grasp_view_depth_shares_never_fail(monkeypatch)` **[M4]**: the same, with the square under the depth imager
    at camera −x. Then `gap_hidden[1] == item_hidden[1] == 1.0`, the RGB lens's entries are 0, and the result is `ok`.
  - C2's `test_grasp_view_counts_a_wall` also checks `gap_hidden == item_hidden == (1.0, 1.0, 1.0)`. C2's other
    grasp-view tests stand unchanged.
  - `@needs_camera test_search_ranks(monkeypatch)` **[M5]**:
    - clear the search's cache before and after;
    - monkeypatch `wrist_roll_clearance_mm` and `jaw_clearance_mm` to pass, and `open_view_hidden` to (0.0, 0.0, 0.0)
      (P17);
    - monkeypatch `grasp_view` to a stub keyed on (port, tilt). It passes at tilts 18 to 22 with either port, and fails
      elsewhere. It gives 3 item points out of view at tilt 18 and none at 19 to 22. Its depth item shares are 0.15
      at tilts 20 and 21, and 0.16 at 19 and 22;
    - the result is tilt 20, port −1.
  - `@needs_camera test_search_raises_with_the_numbers(monkeypatch)`:
    - clear the search's cache before and after;
    - monkeypatch `open_view_hidden` to (0.0, 0.0, 0.0) (P17), and `grasp_view` to return a failing `GraspView`;
    - `pytest.raises(ValueError)`, and the message contains "port" and "tilt".
- [ ] **Step 2: Run them.** `python -m pytest tests/cad/test_wrist_camera.py -v` fails on these.
- [ ] **Step 3: Implement and measure.**
  - Delete `CAMERA_SIDE_GAP`, `CAMERA_PLUG` and `CAMERA_CABLE_BEND_R`. Add `CAMERA_STANDOFF_Y`,
    `CAMERA_RGB_HIDE_MAX`, `CAMERA_PLUG_RA` and `CAMERA_CABLE_RUN`, and change `camera_package` (P14).
  - P17: set `CAMERA_STANDOFF_Y` to 65.0, and add the `OPEN_VIEW_*` constants, `open_view_hidden` and the search's
    step 6.
  - Run `camera_pose_search()` and write the four constants. Their comments give the C3 report:
    - the item's distance from the lens (min, max), and whether the min reaches `CAMERA_DEPTH_MIN`;
    - the RGB lens's `gap_hidden` and `item_hidden`; the depth imagers' shares, gap and item, worst and pooled;
      `item_out_of_view`;
    - `palm_block` and `grip_block`;
    - the clearances, and `stow_half_width_mm` **[R11]**;
    - `stow_band_mm` and its roll (P14), against `ARM_STOW_HALF_Y`. Over it, say so: the stow can't pass then;
    - `open_view_hidden(stored_pose())`, the three lenses' open-frame shares **[M8]** (P17); the depth imagers' are
      reported only.
  - In the report, put the controller's spike figures beside the search's. At 65 mm and tilt 19° (spikes 7 and 8, P17)
    they were:
    - the open frame (jaws at 96°, a 1° grid, 2 m rays), fingers / gripper body: RGB 0 / 0; depth 0.6% / 0.8% and
      0.4% / 1.1%. The wrist is in no lens's view at any roll;
    - the grasp view: RGB gap hidden 0.087, item 0.093; depth item 0.113 and 0.157; grip block 0.120; 272 of 3750 RGB
      item points out of view, none for the depth imagers;
    - the item 112 mm from the lens; roll clearance 26.5 mm; stow band 44.9 mm.
    - Record, at 55 mm (the first spikes, port −1, tilt 20°): RGB gap 11.6%, item 12.0%; depth gap 36% and 26%, item
      15% and 15%; roll clearance 16.5 mm; jaw clearance 41–44 mm (42.5 mm with the right-angle head, P14); the item
      104–108 mm from the lens; the stow band 44.9 mm at −87.5°.

    They don't change the rules.
  - Regenerate `mass_properties.json`.
  - **If it raises, stop** and report the message to the controller. Don't change any of the spec's numbers.
- [ ] **Step 4: Run the tests.** The command from Step 2 passes.
- [ ] **Step 5: Commit** `cad/wrist_camera.py`, `cad/params.py`, `cad/out/mass_properties.json` and the tests, as
  `feat(arm): the wrist camera's measured pose on the raised SO-101-style mount (C2, C3)`.

---

### Task C4: The bracket and the palm's bosses (spec C2, C5; [M6])

**Files:**
- Create: `cad/parts/wrist_cam_bracket.py`; Test: `tests/cad/test_wrist_cam_bracket.py`
- Modify:
  - `cad/parts/__init__.py`: `PART_COUNTS["wrist_cam_bracket"] = 1`, so `cad.build` builds it and lists it in the BOM
    **[decision]**;
  - `cad/parts/gripper_palm.py`: two M3 bosses on its +y face **[decision]** **[M6]**;
  - `cad/params.py`:
    - `CAMERA_BOSSES`, `CAMERA_BOSS_H`, and `CAMERA_BRACKET_G_LOAD = 5.0` (the spec's 5 g **[M6]**);
    - the palm's measured constants, re-measured: `TWIN_PART_MASSES_G["gripper_palm"]`, `TWIN_INERTIALS["gripper"]`,
      and `TWIN_COLLISION["gripper"]` if the bosses reach past the palm's box;
    - ruling P3's ripples: the "129.44" comment, and G12's `GRIPPER_MASS_ROW` figures and any test string pinned to
      them;
  - `cad/wrist_camera.py`: `grasp_rays`, `open_view_rays` (P17), `camera_package(..., "part")`, and `write_assets`
    writing `wrist_cam_bracket.stl`.

**Interfaces:**
- Consumes:
  - `stored_pose()`, `flex_axis_z_mm()`, `open_view_hidden` (C3);
  - `segments_hit`, `gap_points`, `jaw_clearance_mm`, `wrist_roll_clearance_mm` (C2);
  - `CAMERA_BACK_HOLES`, `CAMERA_HOLE_THREAD`, `cad.fasteners.screw_length`, `nut_pocket`/`nut_slot`;
  - `printed_density`, `cad.stiffness.GRAVITY`, `PETG_YIELD_MPA`.
- Produces:
  - `cad.parts.wrist_cam_bracket.build() -> BuiltPart` (cached):
    - built in the `gripper` link's frame, so its mesh pose is the identity;
    - PETG, with the palm's `print_class` **[ruling R10]**;
    - datums `"camera_hole_0"`, `"camera_hole_1"`, `"boss_0"`, `"boss_1"` (`Axis`);
    - `screws`: two camera screws, each the longest of `M3_LENGTHS` that is ≤ `CAMERA_BRACKET_T + CAMERA_HOLE_THREAD`
      (6 mm), plus the two boss screws from `screw_length`;
    - `nuts`: 0. The two nuts sit in the palm's bosses, so the palm's `nuts` and `nut_pockets` gain two.
  - `wall_probes()`, round the bracket's four holes as `arm_base.wall_probes()` does. `checks.part_checks`' walls
    tuple includes the module.
  - Its shape is the builder's, within these rules **[M6]**:
    - a plate `CAMERA_BRACKET_T` thick on the camera's back face (the face toward the wrist), screwed into the
      camera's two back holes;
    - a raised web or arm from the plate down to the palm's two bosses. Since P17 the camera's inner face stands
      `CAMERA_STANDOFF_Y` = 65 mm off the roll axis, not 55, so the web reaches 10 mm further out from the palm
      **[M3]**;
    - nothing above the package's top: no higher than the search's slab model (the max z of
      `camera_package(stored_pose(), cable=False)`, itself at most `flex_axis_z_mm()`);
    - it leaves the right-angle plug its room (P14). It doesn't meet the head's or the cable run's envelope, which
      lies over the back face's +x end;
    - it hides no ray from any lens to the gap or the item: none of `grasp_rays(stored_pose())` crosses it;
    - it stays out of the RGB lens's frame with the jaws open **[M8]** (P17): none of `open_view_rays(stored_pose())[0]`
      crosses it;
    - it clears both jaws by `ARM_STOW_CLEAR` at every degree, and the wrist at every roll in the joint's range (P2);
    - strength: `root_stress_mpa() <= PETG_YIELD_MPA / 2`. The half covers loading across the layers, since the print
      orientation is the builder's.
  - `ROOT_PLANE` (a module constant; a point and a unit normal, gripper frame, mm): a plane through the web where it
    leaves its seat on the bosses, where the builder judges the web weakest. The bosses lie on its −normal side and
    the camera holes on its +normal side, so all the camera hangs from is on one side.
  - `root_section() -> Face`: the bracket's section by `ROOT_PLANE`.
  - `worst_stress_mpa(section, load_at, weight_n) -> float`: the largest normal stress over the section's outline (its
    vertices, its curved edges sampled), for a load of `weight_n` N at `load_at` (mm) in its worst direction.
    - The stress is axial plus bending about the section's principal axes, from its centroid, area and second
      moments.
    - At a point it is linear in the load vector, so the worst direction is exact (no grid of directions).
  - `root_stress_mpa() -> float`: `worst_stress_mpa(root_section(), c, w)`.
    - w = (`VENDOR["gemini_336"].mass_g` + the bracket's mass at `printed_density`) / 1000 × `CAMERA_BRACKET_G_LOAD`
      × `GRAVITY`.
    - c is the mass-weighted centroid of the camera (its solids, `camera_solids()`, at `stored_pose()`) and the whole
      bracket. Counting the whole bracket errs on the safe side.
  - `wrist_camera.grasp_rays(pose) -> tuple[np.ndarray, np.ndarray]`: (starts, ends), every ray `grasp_view` casts:
    each lens's rays to `gap_points(deg)` at every degree where the fingers are apart, and to every pick's item
    targets. `grasp_view` may use it.
  - `wrist_camera.open_view_rays(pose) -> tuple[tuple[np.ndarray, np.ndarray], ...]` **[M8]** (P17): per lens, RGB
    first, the (starts, ends) of the frame grid `open_view_hidden` casts. `open_view_hidden` may use it.
  - `CAMERA_BOSSES` (params): two axis points on the palm's +y face, axes along +y. The builder picks them where the
    palm's wall is solid, as a "chosen" constant, not a measured one.
  - `CAMERA_BOSS_H` (params): the bosses' height out of the face, holding an M3 nut with `M3_NUT_WALL` round it.
  - `camera_package(pose, "part", cable=True)`: the hull, the plug's head and the cable's run (P14), plus the built
    bracket and the two camera screws' heads (`M3_HEAD_D` square × `M3_HEAD_H`). The bracket is built for the stored
    pose, so `"part"` raises `ValueError` for any other pose.

- [ ] **Step 1: Write the failing tests:**
  - `test_bracket_is_a_printed_part`: `PART_COUNTS["wrist_cam_bracket"] == 1`, and the material is "PETG".
  - `@needs_steps test_bracket_prints_like_the_palm`: its print class equals `gripper_palm.build().print_class`.
  - `test_bracket_holes_on_the_camera`: the datums `camera_hole_*` lie on `pose_matrix(stored_pose())` applied to
    `CAMERA_BACK_HOLES` (to 0.01 mm), along z_cam. The datums `boss_*` lie on `CAMERA_BOSSES`.
  - `test_camera_screws_never_bottom_out`: `sorted(build().screws)[:2] == [6, 6]`, and
    `6 - CAMERA_BRACKET_T <= CAMERA_HOLE_THREAD`.
  - `@needs_steps test_palm_carries_the_bosses`:
    - the point `CAMERA_BOSS_H / 2` out of the palm's +y face along each boss axis is inside
      `gripper_palm.build().solid`;
    - `checks.part_checks()`'s rows "nut walls: gripper_palm" and "walls: wrist_cam_bracket" pass.
  - `@needs_camera test_bosses_clear_the_wrist_and_jaws` (ruling P3): on the bosses' tessellated solids in the
    gripper frame, `wrist_roll_clearance_mm` and `jaw_clearance_mm(...)[0]` are each ≥ `ARM_STOW_CLEAR`.
  - `@needs_camera test_camera_clears_both_jaws`: `jaw_clearance_mm(camera_package(stored_pose(), "part"))[0] >=
    ARM_STOW_CLEAR`, over `gripper_degrees()`, ends included.
  - `@needs_camera test_camera_clears_the_wrist_at_every_roll`:
    `wrist_roll_clearance_mm(camera_package(stored_pose(), "part")) >= ARM_STOW_CLEAR`, over the joint's range (P2).
  - `@needs_camera test_bracket_under_the_package_top` **[M6]**: the max z of `camera_package(stored_pose(), "part",
    cable=False)` is at most that of `camera_package(stored_pose(), cable=False)`, + 1e-6.
  - `@needs_camera test_bracket_leaves_the_plug_room` (P14): `finray_fit.mesh_distance` from the bracket's
    triangles to the head's and the cable run's boxes, at the stored pose, is > 0.
  - `@needs_camera test_bracket_hides_no_ray` **[M6]**: `segments_hit(*grasp_rays(stored_pose()), tris)` is all
    False, where `tris` is the bracket's solid tessellated in the gripper frame. The failure message gives the count
    per lens.
  - `@needs_camera test_bracket_keeps_the_colour_frame_clear` **[M8]** (P17): `segments_hit(*open_view_rays(
    stored_pose())[0], tris)` is all False, with the same `tris`. The failure message gives the count.
  - `test_section_stress_by_hand` **[M6]**. Take a 10 × 4 mm rectangle and a 1 N load 20 mm out along its normal from
    its centroid. `worst_stress_mpa` equals √(0.025² + 0.75² + 0.3²) ≈ 0.8082 MPa to 1e-9: the axial 1/40, and the
    bending 6·20/(10·4²) and 6·20/(4·10²).
  - `@needs_camera test_bracket_holds_5g` **[M6]**:
    - `root_stress_mpa() <= PETG_YIELD_MPA / 2`, with the stress in the message;
    - both `boss_*` datums' points lie on `ROOT_PLANE`'s −normal side, and both `camera_hole_*` datums' on its
      +normal side.
  - `@needs_camera test_bracket_stl_is_current`: `wrist_cam_bracket.stl`'s bounding box equals the built solid's to
    1e-5 m. The failure message says to run `python -m cad.wrist_camera`.
- [ ] **Step 2: Run them.** `python -m pytest tests/cad/test_wrist_cam_bracket.py -v` fails.
- [ ] **Step 3: Implement.**
  - Build the bracket, add the bosses to the palm, add `grasp_rays` and `open_view_rays`, and extend `write_assets`.
    Run `python -m cad.wrist_camera`.
  - Report the bracket's share of each depth imager's open frame (`open_view_rays(stored_pose())[1:]`), reported only
    **[M8]**.
  - The bosses add mass to the palm. Run `python -m cad.twin_jaw` (the palm's STL), then `twin_jaw.part_masses_g()`,
    `link_inertials()` and `fit_collision()`, and update `TWIN_PART_MASSES_G`, `TWIN_INERTIALS` and `TWIN_COLLISION`,
    with ruling P3's ripples.
  - twin_jaw's `TWIN_WRIST_ROLL_DEG` re-measure test must still pass unchanged. If the bosses shrink the window, stop
    and report (P3).
  - Regenerate `mass_properties.json`.
  - If a clearance, ray or strength test fails, reshape the bracket within the rules above. If no shape passes, stop
    and report.
- [ ] **Step 4: Run the tests.** The command from Step 2 passes. Then
  `python -m pytest tests/cad/test_build.py tests/cad/test_fasteners.py tests/cad/test_wrist_camera.py -q` passes,
  along with `tests/cad/test_twin_jaw.py` and `tests/cad/test_gripper_parts.py`.
- [ ] **Step 5: Commit** `cad/parts/wrist_cam_bracket.py`, `cad/parts/__init__.py`, `cad/parts/gripper_palm.py`,
  `cad/wrist_camera.py`, `cad/params.py`, `cad/out/mass_properties.json`, the files P3's ripples touched, and the
  tests, as `feat(arm): wrist camera bracket on two palm bosses (C2, C5)`.

---

### Task C5: The camera on the gripper link: meshes and mass (spec C6)

**Files:**
- Modify:
  - `cad/so101.py`: `links()`, `_combine`, `assets_present`, `assets_missing`, `steps_present`;
  - `cad/arm.py`: `mesh_solid`, `_placements`, `steps_missing`;
  - `cad/params.py`: `CAMERA_INERTIAL`, and `M3_NUT_MASS_G = 0.3` (estimate: a DIN 934 M3 steel nut; reuse the G
    plan's constant if it added one);
  - `cad/wrist_camera.py`: `camera_inertial()`;
  - `cad/twin_jaw.py`: if `link_inertials()` or `fit_collision()` reads the `gripper` link's meshes from `links()`,
    it skips `so101.CAMERA_MESHES`.
- Test: `tests/cad/test_so101.py`, `tests/cad/test_wrist_camera.py`, `tests/cad/test_arm.py`

**Interfaces:**
- Produces:
  - **`so101.links()`:**
    - the `gripper` link gets `gemini_336` at (`CAMERA_POSE` pos / 1000, `CAMERA_POSE` quat) and `wrist_cam_bracket`
      at the origin with the identity quat **[decision]**. Each mesh is listed twice, as a visual
      (`collision=False`) and a collision-class (`collision=True`) entry, the way the XML pairs its meshes. That puts
      them in the cover test and leaves them out of the sim's drawn geoms;
    - its inertial is `_combine(Inertial(*TWIN_INERTIALS["gripper"]), Inertial(*CAMERA_INERTIAL))`.
      `TWIN_INERTIALS` stays parts-only **[decision]**.
  - `so101._combine(a: Inertial, b: Inertial) -> Inertial`: the stdlib parallel-axis sum, the rule of
    `cad.mass_report.combine`. `_plus_point_mass(i, kg, at)` becomes `_combine(i, Inertial(kg, at, (0,)*6))`.
  - `so101.steps_present()` and `assets_present()` also need `camera_present()`. `assets_missing()` names
    `CAMERA_FETCH` for the camera's STLs, and `cad.arm.steps_missing()` follows.
  - `cad.arm.mesh_solid`:
    - `"gemini_336"` is the polyhedron of `wrist_camera.hull_tris()` **[ruling R2]**;
    - `"wrist_cam_bracket"` is `wrist_cam_bracket.build().solid`.
  - `_placements` accepts `so101.CAMERA_MESHES`.
  - `CAMERA_INERTIAL = (kg, com m (3), fullinertia kg·m² (6))`, measured, gripper frame:
    - the camera's `VENDOR["gemini_336"].mass_g` spread uniformly through `camera_solids()` at `CAMERA_POSE`;
    - the bracket at `printed_density`;
    - its four screws as point masses at their mid-lengths (`M3X20_MASS_G / 20` g per mm of length);
    - two `M3_NUT_MASS_G` nuts at the bosses.
  - `wrist_camera.camera_inertial() -> Inertial`, which uses `mass_report.solid_inertial` and `combine`.

- [ ] **Step 1: Write the failing tests:**
  - `test_so101.py::test_gripper_carries_the_camera_meshes`: the two meshes above are on `gripper`, each once as a
    visual and once as a collision entry, at the poses given. `CAMERA_MESHES` are on no other link.
  - `test_so101.py::test_gripper_mass_adds_the_camera`: the gripper link's mass equals `TWIN_INERTIALS["gripper"][0]` +
    `CAMERA_INERTIAL[0]` to 1e-9. Its CoM is the mass-weighted mean to 1e-12.
  - `test_so101.py::test_combine_is_mass_report_combine`: three random inertials (seed 0) give the same result
    through `_combine` and through `mass_report.combine` to 1e-12.
  - `test_so101.py::test_assets_present_needs_the_camera_meshes(monkeypatch, tmp_path)`:
    - copy every STL in `ASSETS_DIR` but `CAMERA_MESHES` into `tmp_path`, and point `ASSETS_DIR` there;
    - `assets_present()` is False, and `assets_missing()` contains `CAMERA_FETCH`.

    Skip it if the real assets are missing.
  - `test_wrist_camera.py::@needs_camera test_camera_inertial_is_params`:
    - `camera_inertial()` equals `CAMERA_INERTIAL` to 1e-6 kg, 1e-6 m and 1e-9 kg·m²;
    - its mass is 0.099 + the bracket's mass + 4 screws + 2 nuts, to 1e-6.

    The failure message names `CAMERA_INERTIAL`.
  - `test_arm.py::@needs_steps test_link_solids_carry_the_camera`: the gripper's labels end with `"gemini_336"` and
    `"wrist_cam_bracket"`. Update `test_arm.py::test_link_solids_carry_the_twin_parts` (G10's exact-label test) to
    include them.
- [ ] **Step 2: Run them.** `python -m pytest tests/cad/test_so101.py tests/cad/test_wrist_camera.py tests/cad/test_arm.py -k "camera or combine" -v`
  fails.
- [ ] **Step 3: Implement and measure.** Write `CAMERA_INERTIAL`, and regenerate `mass_properties.json`. Note the
  gripper link's new mass, and the arm total from `cad.build`'s `so101` row. Since P17 the camera sits 65 mm off the
  roll axis, not 55 (about 1 N·cm more on the wrist roll): note the gripper link's CoM distance from the roll axis
  too.
- [ ] **Step 4: Run the tests.**
  - The command from Step 2 passes.
  - `python -m pytest tests/cad/test_so101.py tests/test_arm_kinematics.py tests/test_arm_model.py tests/cad/test_urdf.py -q`
    passes (`_reference_model` reads `links()`' inertials).
  - `tests/cad/test_twin_jaw.py::test_link_inertials_are_params` passes.
- [ ] **Step 5: Commit** `cad/so101.py`, `cad/arm.py`, `cad/wrist_camera.py`, `cad/twin_jaw.py` (if changed), `cad/params.py`,
  `cad/out/mass_properties.json` and the tests, as `feat(arm): the wrist camera's meshes and mass on the gripper
  link (C6)`.

---

### Task C6: The camera's collision box (spec C7, C8)

**Files:**
- Modify: `cad/params.py` (`CAMERA_COLLISION`, `ARM_COLLISION["gripper"]`), `cad/wrist_camera.py`
- Test:
  - `tests/cad/test_wrist_camera.py`;
  - `tests/test_arm_kinematics.py` (`test_collision_primitives_per_link`: the gripper's bound goes up by one);
  - not `tests/cad/test_twin_jaw.py::test_collision_fit_is_params`: it compares against `TWIN_COLLISION`, which stays
    camera-free.

**Interfaces:**
- Produces:
  - `wrist_camera.fit_collision_box() -> tuple`: one `ARM_COLLISION` entry, `("box", half, centre, quat)`. It is
    fitted like `finray_fit._box`: over `camera_package(stored_pose(), "part")`'s vertices, in the camera's axes;
    centre to 0.1, half sizes up to the 0.1 that covers.
  - `CAMERA_COLLISION` (params, measured) **[decision]**.
  - `ARM_COLLISION["gripper"] = (*TWIN_COLLISION["gripper"], CAMERA_COLLISION)`, after the `**TWIN_COLLISION` merge:
    appended last. Code that indexes the
    gripper's entries by position (grep `ARM_COLLISION\["gripper"\]\[` and `[-1]`) is changed so it never picks the
    camera's box.

- [ ] **Step 1: Write the failing tests:**
  - `@needs_camera test_camera_box_is_params`: `fit_collision_box()` equals `P.CAMERA_COLLISION` to 0.1. The failure
    message names `CAMERA_COLLISION`.
  - `test_gripper_collision_ends_with_the_camera_box`: `P.ARM_COLLISION["gripper"][-1] == P.CAMERA_COLLISION`.
  - `@needs_camera test_camera_box_covers_the_package`: every vertex of `camera_package(stored_pose(), "part")` is
    within 1 mm of the box (all inside).
  - The existing `test_collision_primitives_cover_the_meshes` now covers the camera's STLs on the gripper link.
    Extend its `_mesh_files()` with `so101.CAMERA_MESHES`.
- [ ] **Step 2: Run them.** `python -m pytest tests/cad/test_wrist_camera.py tests/test_arm_kinematics.py -k "collision or camera_box" -v`
  fails.
- [ ] **Step 3: Implement and measure.**
  - Write `CAMERA_COLLISION`, append it, and regenerate `mass_properties.json`.
  - If `test_collision_primitives_cover_the_meshes`' 2.5× volume rule fails (it is over the whole arm), split the
    plug's head and the cable's run into a second box (`CAMERA_COLLISION` becomes a tuple of two) and report the
    ratio. Don't change the 2.5.
- [ ] **Step 4: Run the tests.** The command from Step 2 passes. Then
  `python -m pytest tests/cad/test_arm_screen.py tests/cad/test_urdf.py tests/test_arm_model.py -q` passes.
- [ ] **Step 5: Commit** `cad/params.py`, `cad/out/mass_properties.json`, `cad/wrist_camera.py` and the tests, as
  `feat(arm): the wrist camera's collision box with its plug (C7)`.

---

### Task C7: The sim camera and the URDF frame (spec C7)

**Files:**
- Modify: `cad/so101.py` (`wrist_cam()`), `hexapod/model_builder.py` (`_add_arm`), `cad/urdf.py` (`_arm`)
- Test: `tests/test_arm_model.py`, `tests/cad/test_urdf.py`, `tests/cad/test_so101.py`

**Interfaces:**
- Produces:
  - `so101.wrist_cam() -> tuple[str, Vec3, Quat]`, as `("gripper", lens pos m, camera quat)`:
    - the RGB lens is `CAMERA_POSE` applied to `CAMERA_RGB_LENS`, in m;
    - the quat is `CAMERA_POSE`'s, so the frame's axes are the camera's: z along the view, x right, y down (ROS
      optical).
  - **MuJoCo** **[decision]**: `<camera name="arm_wrist_cam" fovy="55" pos=… quat=q_cam ⊗ (0, 1, 0, 0)>` on `arm_gripper`. The
    trailing turn is 180° about x, so MuJoCo's camera looks along its −z with +y up. fovy is `CAMERA_RGB_FOV_DEG[1]`.
  - **URDF:**
    - `WRIST_CAM = "wrist_cam"`;
    - `_joint(robot, WRIST_CAM, "fixed", arm_body("gripper"), WRIST_CAM, pos, quat_rpy(quat))` and a link with no
      `<inertial>` **[ruling R3]**.

- [ ] **Step 1: Write the failing tests:**
  - `test_so101.py::test_wrist_cam_is_the_rgb_lens`: the result is on `"gripper"`. Its position equals
    `R(CAMERA_POSE quat) · CAMERA_RGB_LENS + CAMERA_POSE pos`, in m, to 1e-9.
  - `test_arm_model.py::test_wrist_cam_axes_are_the_lens`. After `mj_forward` at the stand, take
    `C = d.cam_xmat[cam].reshape(3, 3)` and `G = d.xmat[arm_gripper].reshape(3, 3) @ R_cam`. Then, to 1e-9:
    - −C's third column (the view direction) equals G's third column, the optical axis;
    - C's first column equals G's first;
    - C's second column equals −G's second.
  - `test_arm_model.py::test_wrist_camera_renders`:
    - `m.cam_fovy[cam] == 55`;
    - `mujoco.Renderer(m, 180, 320)` (16:9, which makes 86° across) renders a (180, 320, 3) image with `std() > 0`.
  - `test_arm_model.py::test_model_builds_without_camera_meshes`:
    - with `ASSETS_DIR` lacking the camera STLs, the model builds with `nmesh == 0`;
    - the gripper's box count is `len(P.ARM_COLLISION["gripper"])`;
    - `arm_wrist_cam` still exists.
  - `test_urdf.py::test_wrist_cam_frame`:
    - a fixed joint `wrist_cam` from `arm_body("gripper")` to the link `wrist_cam`, which has no `<inertial>`;
    - its origin xyz and rpy are `wrist_cam()`'s.
- [ ] **Step 2: Run them.** `python -m pytest tests/test_arm_model.py tests/cad/test_urdf.py tests/cad/test_so101.py -k "wrist_cam or camera" -v`
  fails.
- [ ] **Step 3: Implement.**
- [ ] **Step 4: Run the tests.** The command from Step 2 passes. Then
  `python -m pytest tests/test_arm_model.py tests/cad/test_urdf.py -q` passes.
- [ ] **Step 5: Commit** `cad/so101.py`, `hexapod/model_builder.py`, `cad/urdf.py` and the tests, as
  `feat(sim): the arm_wrist_cam camera and the URDF wrist_cam frame (C7)`.

---

### Task C8: The look-ahead view in the stow (spec C4)

**Files:**
- Modify:
  - `cad/params.py`: `CAMERA_LOOK_YAW_MAX_DEG = 15.0`, `CAMERA_LOOK_X = (500.0, 2000.0)` and
    `CAMERA_LOOK_HALF_Y = 300.0` (spec C4), and `CAMERA_LOOK_GRID = 100.0` (my call: mm between ground points);
  - `cad/arm.py`: the look-ahead functions, `stow_passes`, `stow_screen`, `stow_search`'s message;
  - `cad/checks.py`: `ARM_STOW_LOOK_ROW` in `arm_stow_checks`, and in `ARM_STEP_ROWS`;
  - `cad/wrist_camera.py`: `look_axis_ok`.
- Test: `tests/cad/test_arm.py` (and `test_arm_rows`' hard list gains the row; it stays Task-8-owned)

**Interfaces:**
- Produces:
  - `wrist_camera.look_axis_ok(axis: np.ndarray) -> bool`: the axis (torso frame) points down (z < 0), and its plan
    view is within `CAMERA_LOOK_YAW_MAX_DEG` of +x.
  - `cad.arm.look_axis(q_deg) -> np.ndarray`: the RGB optical axis in the torso frame.
  - `cad.arm.look_ground_points() -> np.ndarray`: (n, 3), mm, at z = −`WALK_HEIGHT`:
    - x from `stow_front_x() + 500` to `+ 2000`, every `CAMERA_LOOK_GRID`;
    - y from −300 to 300, every `CAMERA_LOOK_GRID`.

    That makes 16 × 7 = 112 points.
  - `@dataclass(frozen=True) class LookAhead`: `ok`, `yaw_deg`, `down`, `points`, `out_of_view`, `blocked`, and
    `worst: str` (the item that hides the most).
  - `cad.arm._look_blockers(q_deg, legs: str) -> np.ndarray`: (n, 3, 3) torso-frame mm triangles of:
    - the arm's solids at q but `gemini_336`;
    - the robot's non-keep-out items: `_stow_robot()` for `"gait"` (the legs at every `stow_leg_poses()` pose), and
      `_pick_robot()` for `"stance"` (the walk stance alone).

    Each solid is tessellated once (0.1 mm) and placed by its item matrix.
  - `cad.arm.look_ahead(q_deg, legs: str = "gait") -> LookAhead`: rays from the RGB lens to the points, through
    `wrist_camera.in_view` and `segments_hit` against `_look_blockers`.
  - `cad.arm.look_ahead_ok(q_deg, legs="gait") -> bool`, cached by `_q_key`.
  - **`stow_passes(q_deg)`:** torque, then box, then `look_ahead_ok`, then the clearance **[decision]**.
  - **`stow_screen()`** also drops poses whose `look_axis` fails `look_axis_ok`, vectorised from
    `frames["gripper"]`. The grid is unchanged: rolls ±90 put the camera, raised on the gripper's +y face, above or
    below the jaws, so it already holds forward-looking poses.
  - **`stow_search()`'s `ValueError`** also gives:
    - how many screen poses pass D5 but the look-ahead;
    - how many pass with `look_ahead_ok(q, legs="stance")`, the looser reading the spec offers the user, and the best
      of them.
  - `ARM_STOW_LOOK_ROW = "arm stowed camera looks ahead (C4)"`: hard, at `ARM_STOW_DEG`. Its value gives the yaw,
    whether it points down, the out-of-view and blocked counts of the points, and the worst item.

- [ ] **Step 1: Write the failing tests** in `tests/cad/test_arm.py`:
  - `test_look_axis_rule`:
    - (cos 14°, sin 14°, −0.3) passes;
    - (cos 16°, sin 16°, −0.3) fails;
    - (1, 0, 0.1) fails.
  - `test_look_ground_points`: 112 points, x spanning `stow_front_x() + 500` to `+ 2000`, |y| ≤ 300, and every z
    −`WALK_HEIGHT`.
  - `@needs_steps test_look_ahead_counts_blockers(monkeypatch)`. Monkeypatch `_look_blockers`:
    - to empty: a pose whose axis passes and whose points are all in view gives `blocked == 0`. Pick it from
      `stow_screen()`'s first pose with every point in view;
    - to a 5 m wall 100 mm ahead of the lens: `blocked == 112`, and not `ok`.
  - `test_stow_passes_needs_the_look_ahead(monkeypatch)`:
    - monkeypatch `stow_torque` to (0, 1, ""), `stow_box_problems` to [], `stow_report` to a stub, and
      `sweep_clears` to True;
    - with `look_ahead_ok` False, `stow_passes((0,) * 6)` is False; with it True, it is True.
  - `test_screen_poses_look_ahead`: every pose of `stow_screen()` passes `look_axis_ok(look_axis(q))`.
  - `@needs_steps test_stow_search_reports_the_stance_reading(monkeypatch)`:
    - `stow_passes` is always False, `lidar_shadow_deg` is 0, and `look_ahead_ok` is True only for `legs="stance"`;
    - clear the caches;
    - the `ValueError` message contains "stance".
- [ ] **Step 2: Run them.** `python -m pytest tests/cad/test_arm.py -k "look or stance" -v` fails.
- [ ] **Step 3: Implement.** Add the params, regenerate `mass_properties.json`, and add the row.
- [ ] **Step 4: Run the tests.**
  - The command from Step 2 passes.
  - `python -m pytest tests/cad/test_arm.py tests/cad/test_arm_screen.py -q` fails only on the Task-8-owned tests.
  - The look row fails at today's `ARM_STOW_DEG`, which looks up and back. Task 8 fixes that.
- [ ] **Step 5: Commit** `cad/arm.py`, `cad/checks.py`, `cad/wrist_camera.py`, `cad/params.py`,
  `cad/out/mass_properties.json` and the tests, as `feat(arm): the look-ahead view as a stow rule (C4)`.

---

### Task C9: The camera's checks rows and the cable (spec C8, C9)

**Files:**
- Modify:
  - `cad/checks.py`: `camera_checks()`, in `CHECKS` after `arm_pick_checks`;
  - `cad/wrist_camera.py`: `cable_route`, `cable_length_mm`;
  - `cad/params.py`: `CAMERA_CABLE_LOOP_R = 30.0` (my call: a slack loop's radius round a joint, about the STS3215's
    half-length plus the cable).
- Test: `tests/cad/test_wrist_camera.py`

**Interfaces:**
- Produces:
  - `checks.camera_checks() -> list[CheckResult]` gives three hard rows **[decision]**. Without the files
    (`wrist_camera.missing()`), each fails with that text as its value.
    - `CAMERA_VIEW_ROW = "wrist camera grasp view (C3)"`: `grasp_view(stored_pose())`. Its value gives:
      - the RGB lens's worst gap and item shares against `CAMERA_RGB_HIDE_MAX` **[M4]**;
      - the depth imagers' shares (reported);
      - the counts, the grip block against 0.25, and the palm's share;
      - "item depth <min>–<max> mm (depth works from 100)".
    - `CAMERA_JAW_ROW = "wrist camera clears both jaws (C5)"`: `jaw_clearance_mm(camera_package(stored_pose(),
      "part"))` ≥ `ARM_STOW_CLEAR`, with its degree and finger.
    - `CAMERA_WRIST_ROW = "wrist camera clears the wrist at every roll (C5)"`: the same, for
      `wrist_roll_clearance_mm`.

    The camera's D5 and D6 clearances are already inside the stow and pick rows, because its solids are arm solids.
  - `wrist_camera.cable_route() -> list[tuple[str, float]]` **[decision]** gives mm legs, in this order:
    - `"port to the gripper"`: the cable's run, from the port to its end past the right-angle head (P14), then
      Manhattan to the gripper origin, gripper frame;
    - one leg per link from `gripper` back to `shoulder`, each `|link.pos|`, in mm;
    - `"base to its rear exit"`: Manhattan from the pan joint at the mount to (`ARM_BASE_REAR_X`, 0, `BODY_TOP_Z`);
    - `"loop: <joint>"` for `wrist_roll`, `wrist_flex`, `elbow_flex`, `shoulder_lift` and `shoulder_pan`: the range in
      rad (`hexapod.arm.joint_limits()`, the pan clipped) × `CAMERA_CABLE_LOOP_R`;
    - `"deck to the Jetson"`: Manhattan from the exit to the far top corner of the Jetson's placed bounding box
      (`cad.assembly`), which errs long.
  - `cable_length_mm() -> float`: their sum.

- [ ] **Step 1: Write the failing tests:**
  - `test_camera_rows`:
    - the three rows are present and hard;
    - with `missing()` non-empty, each fails and contains it;
    - otherwise each passes, and the view row contains "item depth".
  - `test_cable_route`:
    - the labels are in the order above;
    - each loop is `(hi − lo) × CAMERA_CABLE_LOOP_R` from `joint_limits()` to 1e-6;
    - each link leg is `1000 × |pos|` to 1e-6;
    - `cable_length_mm()` is their sum, between 900 and 2500.
  - `tests/cad/test_assembly.py::test_run_all` (Task-8-owned): row names stay unique, now with the camera rows.
- [ ] **Step 2: Run them.** `python -m pytest tests/cad/test_wrist_camera.py -k "rows or cable" -v` fails.
- [ ] **Step 3: Implement.** Add the param, and regenerate `mass_properties.json`. Print `cable_route()` and keep
  the numbers for the report.
- [ ] **Step 4: Run the tests.** The command from Step 2 passes. `python -m cad.build --checks-only` shows the three
  rows passing.
- [ ] **Step 5: Commit** `cad/checks.py`, `cad/wrist_camera.py`, `cad/params.py`, `cad/out/mass_properties.json` and
  the tests, as `feat(arm): wrist camera checks rows and cable length (C8, C9)`.

---

### Task C10: Hand-over to Fin-Ray Task 8

- [ ] **Step 1: The full suite.** `python -m pytest -q` fails only on Task C0's baseline list. Any other failure is
  this plan's: fix it in the task that owns it, as a fix commit.
- [ ] **Step 2: The build.** `python -m cad.build` runs. Its camera rows pass. The stow rows, the look row included,
  fail only as Task 8 expects.
- [ ] **Step 3: Report** to the controller. Fin-Ray Task 8 then runs `stow_search()` with the camera on. The report
  gives:
  - the pose (side, port, tilt, position) and the C3 numbers: item depth, each lens's hidden shares, palm share, grip
    block, and each lens's open-frame share **[M8]**;
  - the clearances to the jaws and the wrist;
  - `CAMERA_INERTIAL`'s mass and the gripper link's new mass;
  - the collision box (one or two);
  - `cable_length_mm()` and its legs;
  - the failing tests, all owned by Task 8.
