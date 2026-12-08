# Jetson in its case on the deck, held by magnets: Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** The Jetson rides in the user's printed case on the deck: the cover's screws become 6 x 2 mm magnets (a
script edits the user's mesh), the deck carries a 1 mm recess for the kit and four proud magnets, its posts become
printed tubes so it prints right side up, and `deck-electronics`' boards are re-fitted round the case.

**Architecture:** A new module `cad/jetson_case.py` reads the gitignored 3MF with the standard library, sews it into
an OCC solid, edits it and writes a printable 3MF; its measurements are committed as `CASE_*` constants in
`cad/params.py`, so a clone without the file builds a stand-in box. The cover joins the body as a body solid
(`"printed:jetson_cover"`, not in `PART_COUNTS`, its mass a committed constant). The deck gains the recess and
pockets and loses its posts to a new part, `deck_post`.

**Tech Stack:** Python 3.13, build123d 0.13.0 (OCP), numpy, MuJoCo (renders), pytest.

**Spec:** `docs/superpowers/specs/2026-12-06-jetson-case-magnet-mount-design.md`

## Global Constraints

- Start only after `deck-electronics` is merged into main. Work on a branch `jetson-case` from that main, in
  `.superpowers/worktrees/jetson-case`. First re-read the merged `cad/params.py`, `cad/body.py`,
  `cad/parts/deck.py` and `cad/parts/adapter_frame.py`. This plan uses that branch's names: VENDOR `"urt2"`, `"pdb"`
  and `"jetson_diode"`; `COMPONENT_PART`; `body.board_holes(board)`, `body.adapter_ports(board)` and
  `body.component_part(name)`; `BuiltPart.loose_nuts`; `PDB_PLUG_ROOM`; `TIED`; and the deck's screws
  `[40] * 4 + [8] * 2` with `loose_nuts=2`. Where the merged code differs, follow the code and keep this plan's intent.
- The case file is the user's `Orin_nano_case_main (1).3MF`: 59194 B, sha256
  `f9e736aa18e4a946c1a7b48b75f7ba6a72ff7e091f908fa5a0d4d40499866ce5`. It goes in
  `cad/vendor/orin_case/Orin_nano_case_main.3MF` (copied from the user's Downloads; nothing is downloaded).
- No case mesh is ever committed, original or modified. Its license is unknown and the repo is public (Apache-2.0).
  `cad/vendor/orin_case/` is gitignored. Every check and test runs without the file: the stand-in box takes the
  cover's place, and tests that need the mesh skip with `jetson_case.FETCH`. Committed files hold numbers only.
- The 3MF is parsed with `zipfile` and `xml.etree` only. Nothing in it runs. Run Python with `-I` when it reads the
  file from Downloads.
- Magnets: 6 x 2 mm N52 discs, 8 (4 deck, 4 cover). Deck pocket Ø6.2 x 1.0, glued, so each magnet stands 1.0 proud.
  Cover pocket Ø6.4 x 3.2. Each pocket has at least `CASE_POCKET_WALL` (1.2) of wall all round. Ears: radius
  3.2 + 1.2, from the rim to 1 mm past the pocket's floor, with a 45° cone above.
- Recess: 1.0 deep, outlined by the case's inside at the rim (103.6 x 91.1), its corners no rounder than the case's.
  Nothing stands proud on the recess floor or passes through it: no strap, head or nut.
- Ports face +y. The cover's outermost point (ears) is at `DECK_FRONT_X` (49).
- `DECK_T` and `DECK_Z` don't change. The deck is ASA and prints on its underside.
- Printed parts: ASA (`BODY_MATERIAL`), print class `"frame"`. Each one is a single solid, standing on at least
  `PRINT_FIRST_LAYER_MIN` (100 mm²), with `overhangs() == []`.
- No co-author or "Generated with" lines in commits (the user's rule).
- `cad/out/mass_properties.json` is rewritten only by Task 6's build. Until then the test comparing it with the
  CAD (`test_committed_numbers_match_the_cad`) is expected to fail, along with any params-hash staleness test.
  Every other test passes at the end of each task.
- Tests run from the worktree root: `python -m pytest <file> -m "not slow" -q -p no:cacheprovider`. The full build
  is `python -m cad.build` (about 18 minutes, in the background).

## Calls made while planning (the user checks these)

The spec left these details to the builder. Pinning them turned up the following problems, so they are settled here:

1. **Post screws stay M3 x 40 socket heads, in 1.0 mm counterbores (`DECK_HEAD_SINK`), with no washer.** The spec
   put the head and a washer on the deck's top face. That needs an M3 x 45 (grip 38.6 mm), and its end would run
   about 1.5 mm into the top plate's wall under the nut: the hole stops near z 25.5, and the x 45's end would reach
   24.65. The counterbore leaves 2.0 mm of deck under the head, the same as the recess floor. The heads stand
   2 mm proud.
2. **No spigot.** The screws locate the deck and the tubes (Ø3.4 holes on an M3). A spigot bore under a
   counterbored head would leave only 1.4 mm of deck.
3. **The post tubes are Ø12 (`DECK_POST_D` goes from 10 to 12).** A Ø10 tube standing on its end has a 69.5 mm²
   first layer, under the 100 mm² minimum. Ø12 gives 104 mm². The horn arms clear posts up to Ø18 (probed
   2026-12-07).
4. **The PDB hangs turned 90° (long side across the robot), with its XT60PW toward the middle.** It sits on M3 nuts
   as spacers, held by four flush M3 x 10 countersunk screws (ISO 10642) from the deck's top. Two reasons:
   - The case's +y port openings run about 102 of its 114 mm, so the plug room covers the whole left strip. Socket
     heads there would sit under the plugs.
   - Under the deck behind x −17 is the battery pack (110 mm wide). The left strip is free only ahead of the bay,
     and that is too short for the board lengthwise plus its plug's 16 mm.
5. **The diode and capacitor box lies down (28 x 25 x 13) under the deck ahead of the bay.** It is held by
   double-sided foam tape, so nothing passes through the recess floor.
6. **The legs' URT-2 sits 1.9 mm off the case (2 mm wanted), at the deck's edge.** The stack moves about 1.4 mm
   back to clear the (42, −80) post. The −y face's 51 mm side opening (from the rim to 20 mm up) sits behind it;
   nothing of ours plugs in there.

Modelling calls:

- The kit and the cover are mates in the overlap checks. The kit is an envelope box, and the case was drawn round
  the real kit.
- The cover's mass, with all eight magnets in it, is a committed constant (as the Fin-Ray blades' is), so the
  masses don't depend on the file being present.

## Review Focus

1. **The case file absent (a fresh clone):** every check, test and the build runs on the stand-in box. The tests
   that need the mesh skip, and the rest pass. Test: `test_body_without_the_case_mesh` (Task 4).
2. **A different or edited case file:** `verified()` is False. `main()` returns 2, nothing is written, and the model
   uses the box. Test: `test_wrong_file_is_refused` (Task 1).
3. **The 3MF's build transform** (Bambu places the object on its plate): the case frame comes out centred and
   upright whatever the transform. Test: `test_case_frame_is_centred_and_upright` (Task 1).
4. **The pack sliding out past the hanging PDB and diode:** both stay ahead of the bay, and the
   `battery slides out` rows stay PASS. Test: `test_hanging_boards_clear_of_the_bay` (Task 3) and the existing
   `test_battery_slides_out`.
5. **The CoM, the arm's stow and the sim with the new masses:** about 80 g of cover at the deck's front half and
   the kit 8 mm further back. Task 6 runs the whole build (`COM_CENTRE_MAX`, tripods, D5 stow and sweep rows) and
   refreshes `mass_properties.json` (`test_committed_numbers_match_the_cad`).

---

### Task 1: The magnet cover from the user's mesh

**Files:**
- Create: `cad/jetson_case.py`, `tests/cad/test_jetson_case.py`
- Modify: `cad/params.py` (a `CASE_*` block after the deck's constants), `.gitignore`, `cad/vendor/MANIFEST.md`

**Interfaces:**
- Produces, in params (measured values from the 2026-12-06 probe; the test re-measures them):
  `MAGNET_D, MAGNET_T = 6.0, 2.0`; `MAGNET_MASS_G = 0.42` (estimate: NdFeB 7.5 g/cm³ x the disc);
  `CASE_MAGNETS = 4` (pairs); `CASE_COVER_POCKET = (6.4, 3.2)`; `CASE_DECK_POCKET = (6.2, 1.0)`;
  `CASE_POCKET_WALL = 1.2`; `CASE_EAR_PAST = 1.0`; `CASE_OUTER = (114.0, 103.0, 34.77)`;
  `CASE_INNER = (103.6, 91.1)`; `CASE_INNER_R` (measured); `CASE_CEILING = 31.77`;
  `CASE_INSERT_XY = (53.28, 47.78)`; `CASE_INSERT_HOLE = (4.5, 5.0)`; `CASE_POCKET_XY = (53.76, 48.21)`;
  `CASE_PLAN = (116.33, 105.23)` (with the ears); `CASE_PORT_SPAN = (-51.3, 51.3)`; `CASE_COVER_MASS_G` (measured,
  0.1 g).
- Produces, in `cad/jetson_case.py`:
  - `CASE_DIR = VENDOR_DIR / "orin_case"`, `THREE_MF`, `OUT_3MF = CASE_DIR / "Orin_nano_case_main_magnets.3mf"`,
    `SIZE`, `SHA256`, `FETCH: str`;
  - `present() -> bool`, `verified() -> bool`;
  - `mesh() -> tuple[np.ndarray, np.ndarray]`;
  - `mesh_solid() -> Solid`;
  - `pocket_centres() -> list[tuple[float, float]]`;
  - `measure() -> CaseMeasure`;
  - `cover() -> Solid`;
  - `edit_zones() -> Part`;
  - `cover_part() -> BuiltPart`;
  - `cover_mass_g() -> float`;
  - `write_3mf(path: Path = OUT_3MF) -> Path`;
  - `main(argv=None) -> int`.
- **The case frame** (all of the above): the origin is at the outer box's plan centre, on the rim's plane. +z runs
  from the rim to the cover's top, and +y points at the port face. The port face is the long face whose openings,
  2 mm above the rim, span more. Points are mapped from the 3MF item's coordinates as follows:
  - the 3MF row-vector transform first: `p' = [x y z 1] · M`, where M is the item's 12 numbers filled row by row
    into 4 x 3;
  - then a 180° turn about y (the file prints rim up);
  - then a 180° turn about z if the port face came out at −y.

- [ ] **Step 1: Copy the file and ignore it.** Copy `C:\Users\CIA\Downloads\Orin_nano_case_main (1).3MF` to
  `cad/vendor/orin_case/Orin_nano_case_main.3MF`. Add `cad/vendor/orin_case/` to `.gitignore` under a comment: the
  user's download, license unknown, never committed.
- [ ] **Step 2: Write the failing tests** in `tests/cad/test_jetson_case.py`.
  - Mark: `needs_case = pytest.mark.skipif(not jetson_case.verified(), reason=f"no case 3MF: {jetson_case.FETCH}")`.
  - Tests marked with it:
    - `test_case_frame_is_centred_and_upright`: the mesh's bbox centre is (0, 0) in plan to 0.01. Its z runs 0 to
      `CASE_OUTER[2]`. The rim at z 0 is open (not inside, 1 mm in from a corner at z 0.5).
    - `test_measures_match_params`: each `measure()` field equals its `CASE_*` constant: outer to 0.02, inner 0.1,
      `inner_r` 0.1, ceiling 0.05, inserts 0.05, port span 0.2, plan 0.05. `pocket_centres()` match
      `CASE_POCKET_XY` (mirrored) to 0.05.
    - `test_cover_is_one_valid_solid`: `cover().is_valid` and `len(cover().solids()) == 1`.
    - `test_cover_unchanged_outside_the_edits`: `(cover() - edit_zones())` and `(mesh_solid() - edit_zones())`
      differ both ways by under `CLEAR_VOL`.
    - `test_pockets_ears_and_filled_holes`: at each pocket centre:
      - the pocket is open at z 0.1 and at z `CASE_COVER_POCKET[1] - 0.1`;
      - the floor is solid at z `CASE_COVER_POCKET[1] + 0.3`;
      - 16 probes at radius `CASE_COVER_POCKET[0] / 2 + CASE_POCKET_WALL - 0.1`, z 1.5, are all inside;
      - at each `CASE_INSERT_XY` corner, z `CASE_COVER_POCKET[1] + 1.0` is inside (the old hole is filled).
    - `test_write_3mf_round_trip` (`tmp_path`):
      - the written file parses with the module's reader;
      - its mesh is closed (every edge in two triangles);
      - its bbox is `CASE_PLAN` x `CASE_OUTER[2]` to 0.05, with z min 0;
      - the pockets open upward (the rim at the top).
    - `test_cover_mass_matches_params`: `cover_mass_g() == pytest.approx(P.CASE_COVER_MASS_G, abs=0.1)`.
  - Tests with no mark:
    - `test_wrong_file_is_refused`: monkeypatch `THREE_MF` to a `tmp_path` file of other bytes. `verified()` is
      False and `main([]) == 2`.
    - `test_main_without_the_file`: `THREE_MF` points at a missing path. `main([]) == 1`, and the output holds
      `FETCH`.
    - `test_case_mesh_never_in_git`: `git check-ignore -q cad/vendor/orin_case/x.3mf` exits 0.
- [ ] **Step 3: Run** `tests/cad/test_jetson_case.py`. Expected: FAIL (no module `cad.jetson_case`).
- [ ] **Step 4: Implement `cad/jetson_case.py`.** Follow `cad/finray.py`'s pattern: the docstring names the file,
  its source and its license status, and covers `present`, `verified`, `FETCH` and `main`'s 1 and 2.
  - `mesh()`: reads the one mesh object in `3D/3dmodel.model` and its build item's transform. It raises
    ValueError unless `verified()`.
  - `mesh_solid()`: sews the triangles with `BRepBuilderAPI_Sewing(1e-3)` into `Solid(Shell(...))` and checks
    `is_valid`. It is `functools.cache`d.
  - `pocket_centres()`: the algorithm the tests don't fix.
    - Section the mesh at 0.05, 1.0, 2.0, 3.0, 3.25 and 4.0 mm above the rim. Drop the segments within 2.6 of each
      insert hole's centre (the hole's own wall).
    - For each hole, step a candidate centre outward along the line from (0, 0) through the hole, 0.05 mm at a
      time, from 0 to 2.0 mm.
    - Stop at the first step where every section's nearest segment toward the inside (its direction from the
      candidate has a cosine over 0.2 with the inward line) is at least `CASE_COVER_POCKET[0] / 2 +
      CASE_POCKET_WALL` away.
    - The 2026-12-06 probe stopped at 0.65 mm.
  - `measure()`:
    - outer: the bbox;
    - inner: the inside loop's bbox in the section 0.5 above the rim;
    - `inner_r`: the smallest least-squares circle through that loop's points within 10 mm of each corner,
      rounded down to 0.1;
    - ceiling: the lowest downward face over the inside;
    - inserts: the four Ø4.5 bores from the rim;
    - port span: the gap along x in the +y face's outer skin, 2 mm above the rim;
    - plan: `cover()`'s bbox.
  - `cover()`: work on `mesh_solid()`. At each insert, union a fill cylinder (radius
    `CASE_INSERT_HOLE[0] / 2 + 0.05`, from the rim to 0.3 past the hole's floor). At each pocket centre:
    - union the ear (radius `CASE_COVER_POCKET[0] / 2 + CASE_POCKET_WALL`, from the rim to
      `CASE_COVER_POCKET[1] + CASE_EAR_PAST`);
    - union a 45° cone above it to a point;
    - cut the pocket.
    Cache it.
  - `edit_zones()`: the four cylinders of the ear's radius + 0.5, full height, at the pocket centres.
  - `cover_part()`: a `BuiltPart` named `"jetson_cover"`: ASA, `"frame"`, its print pose rim up on z 0, no
    fasteners. It is used for the mass and the 3MF only, and is not in `PART_COUNTS`.
  - `cover_mass_g()`: `cover()` at `effective_density(cover_part())`, without magnets.
  - `write_3mf()`:
    - tessellate the print-posed cover (0.01 mm), merging vertices to 1e-4 so the mesh is closed;
    - write `[Content_Types].xml`, `_rels/.rels` and `3D/3dmodel.model` (core namespace 2015/02, millimetre, one
      object, one build item) with `zipfile`.
  - `main()`: 1 with `FETCH` when the file is absent. 2 when it isn't the verified file. Otherwise it writes
    `OUT_3MF` and prints its path and `measure()`.
  - Write the measured constants into params, each with a comment saying it is measured and what re-measures it.
- [ ] **Step 5: Add the MANIFEST row.** In `cad/vendor/MANIFEST.md`, add a section for the Jetson case:
  - the file, the part, the source (the user's download, 2026-12-06), the size and sha256, the license (unknown,
    not redistributed), and its status (gitignored; read by `cad.jetson_case`, which writes the magnet cover beside
    it);
  - one line saying the base (`Orin_nano_case_bottom`) is not used: the deck replaces it.
- [ ] **Step 6: Run** `tests/cad/test_jetson_case.py`, then `python -I -m cad.jetson_case`. Expected: PASS, and the
  3MF is written.
- [ ] **Step 7: Commit:** `feat(jetson): the case's cover takes magnets: a script edits the user's mesh`
  (`git status` shows nothing under `cad/vendor/orin_case/`).

### Task 2: The deck prints right side up on separate post tubes

**Files:**
- Create: `cad/parts/deck_post.py`
- Modify: `cad/params.py` (`DECK_POST_D`, `DECK_HEAD_SINK`), `cad/parts/__init__.py`, `cad/parts/deck.py`,
  `cad/body.py` (`body_parts`, `_COLOURS`)
- Test: `tests/cad/test_components.py`

**Interfaces:**
- Produces:
  - `DECK_POST_D = 12.0`: a tube on its end prints on at least `PRINT_FIRST_LAYER_MIN`.
  - `DECK_HEAD_SINK = 1.0`: the posts' M3 heads sit in counterbores this deep.
  - `deck_post.build() -> BuiltPart`: name `"deck_post"`. A tube `DECK_POST_D` across with an `M3_CLEAR` bore,
    from `BODY_TOP_Z` to `DECK_Z` at (0, 0). It prints standing on its lower end, with `screws=[]` and `nuts=0`.
  - `PART_COUNTS["deck_post"] = len(P.DECK_POSTS)`.
  - Body solids `deck_post_{i}`, placed by `Location((x, y, 0))` at each `DECK_POSTS[i]`, kind
    `"printed:deck_post"`.
  - `deck.post_screw()` returns the seat `DECK_Z + DECK_T - DECK_HEAD_SINK` and the length 40.

- [ ] **Step 1: Write the failing tests.**
  - Add `deck_post` to `NEW_PARTS` and to `test_part_registry`.
  - Add:

```python
def test_deck_posts_are_tubes(solids):
    t = deck_post.build()
    bb = t.solid.bounding_box()
    assert parts.PART_COUNTS["deck_post"] == 4 and len(t.solid.solids()) == 1    # from cad import parts
    assert (bb.min.Z, bb.max.Z) == (pytest.approx(P.BODY_TOP_Z), pytest.approx(P.DECK_Z))
    assert first_layer_area(t) >= P.PRINT_FIRST_LAYER_MIN and fits_bed(t)
    assert not t.solid.is_inside(Vector(0, 0, (P.BODY_TOP_Z + P.DECK_Z) / 2))
    s = _by_label(solids)
    for i, (x, y) in enumerate(P.DECK_POSTS):
        assert s[f"deck_post_{i}"].bounding_box().center().X == pytest.approx(x)


def test_deck_prints_on_its_underside():
    d = deck.build()
    assert print_bbox(d).size.Z == pytest.approx(P.DECK_T)
    assert first_layer_area(d) >= P.PRINT_FIRST_LAYER_MIN and overhangs(d) == []
```

  - Rewrite `test_deck_on_posts_over_the_top_plate`. Keep its horn arm, nut slot, leg sweep and front edge asserts.
    The deck's `bb.min.Z` is now `DECK_Z`. Then, at each post:
    - the counterbore: open at `(x + M3_HEAD_D / 2 - 0.3, y, top - 0.5)`, with deck under the head at
      `(x + M3_HEAD_D / 2 - 0.3, y, top - DECK_HEAD_SINK - 0.5)`;
    - the screw: `seat - 40 <= nut_face - M3_NUT_H - M3_PROTRUDE + 1e-6`, where `seat, n = deck.post_screw()` and
      `n == 40`;
    - the top plate is open at its end: `not top.solid.is_inside(Vector(x, y, seat - 40 + 0.2))`.
- [ ] **Step 2: Run** `tests/cad/test_components.py -k "tubes or underside or deck_on_posts or registry"`.
  Expected: FAIL (no `deck_post`).
- [ ] **Step 3: Implement.**
  - `deck.build()`: drop the posts. Counterbores are `M3_HEAD_D + FIT_SLIP` across and `DECK_HEAD_SINK` deep, over
    clearance holes through the deck. The print pose is the solid as built, moved onto z 0 (no turn).
  - Update the deck's docstring: the print pose, the tubes, and the heads 2 mm proud.
  - `body_parts` adds the four tubes after the deck. `_COLOURS` gives `"printed:deck_post"` the deck's colour.
- [ ] **Step 4: Run** `tests/cad/test_components.py tests/cad/test_body.py tests/cad/test_build.py -m "not slow"`.
  Expected: PASS. `test_components_do_not_overlap` holds: the tubes only touch the deck and the plate.
- [ ] **Step 5: Commit:** `feat(deck): the deck prints right side up on four printed post tubes`

### Task 3: The deck's boards re-fitted round the case's footprint

**Files:**
- Modify:
  - `cad/params.py`: `CASE_X`, `CASE_KIT_CLEAR`, VENDOR `jetson` and `jetson_diode`, COMPONENT_POS, the `PDB_*`
    constants, `M3_CSK_*`; delete `DECK_TIE_SLOT` and `DECK_TIE_GAP`;
  - `cad/part.py` (`BuiltPart.countersunk`), `cad/fasteners.py` (`countersink`);
  - `cad/parts/deck.py` (delete `TIED` and `tie_slots`; PDB holes, `_rear_web_x`, `_windows`);
  - `cad/body.py` (`pdb_holes`, `urt2_case_gap`, the keep-outs, `component_pos_targets`);
  - `cad/checks.py` (a URT-2 gap row).
- Test: `tests/cad/test_components.py`, `tests/cad/test_fasteners.py`

**Interfaces:**
- Consumes from Task 1: `CASE_OUTER`, `CASE_INNER`, `CASE_PLAN`, `CASE_PORT_SPAN`.
- Produces in params:
  - `CASE_X = DECK_FRONT_X - CASE_PLAN[0] / 2` (= −9.165) and `CASE_KIT_CLEAR = 0.3`;
  - VENDOR `jetson` size `(CASE_INNER[0] - 2 * CASE_KIT_CLEAR, CASE_INNER[1] - 2 * CASE_KIT_CLEAR, CASE_CEILING +
    1.0)` = (103.0, 90.5, 32.77). The mass stays 175. The source reads "estimate: the case's inside at the rim; the
    height to its ceiling, unmeasured";
  - COMPONENT_POS `"jetson": (CASE_X, 0.0, _DECK_TOP, 0.0)` (Task 4 lowers it into the recess);
  - `PDB_HOLE_PITCH = 30.5` (listing). `PDB_BOARD = 36.0` (ESTIMATE: the square board the holes centre on, at the
    box's end away from the XT60PW, the VENDOR frame's −x end). `PDB_PCB_T = 1.6` (ESTIMATE).
    `PDB_SPACER = M3_NUT_H` (a nut on each screw between the deck and the board);
  - `M3_CSK_D, M3_CSK_H = 6.72, 1.86` (ISO 10642 M3 head, maximum);
  - VENDOR `jetson_diode` size `(28.0, 25.0, 13.0)`, the capacitor lying down;
  - COMPONENT_POS:
    - `"pdb": (16.0, 57.24, DECK_Z - PDB_SPACER - 10.5, -90.0)`;
    - `"jetson_diode": (14.0, -15.0, DECK_Z - 13.0, 0.0)`;
    - `"urt2_legs": (10.6, -71.7, _DECK_TOP, 0.0)`;
    - `"urt2_arm"` at the legs' x − `URT2_HOLE_PITCH[0]`. These values are what the rules below give: set the
      literals from `component_pos_hint()`.
- Produces in code:
  - `BuiltPart.countersunk: list[int] = field(default_factory=list)`: M3 countersunk (ISO 10642) lengths.
  - `fasteners.countersink(depth: float) -> Part`: the M3_CLEAR hole from z 0 to `depth`, and a 90° cone from
    Ø(`M3_CSK_D + FIT_SLIP`) at z `depth` down to `M3_CLEAR`.
  - `body.pdb_holes() -> list[tuple[float, float]]`: the PDB's four holes in the body frame. In its VENDOR frame
    they are at `(-size_x / 2 + PDB_BOARD / 2 ± PDB_HOLE_PITCH / 2, ±PDB_HOLE_PITCH / 2)`.
  - `body.urt2_case_gap() -> float`: the legs' URT-2's +y edge to the case's −y face (`CASE_OUTER[1] / 2`).
  - Keep-outs in `component_keep_outs`:
    - `"jetson_ports"`: x `CASE_X + CASE_PORT_SPAN`, y from `CASE_OUTER[1] / 2` to `DECK_HALF_W`, z from
      `_DECK_TOP` up `CASE_OUTER[2]`. Mates: `("jetson",)`; Task 4 adds `"jetson_cover"`.
    - `"pdb_plug"`: the pack's XT60 (VENDOR `xt60`, 16 across x, 8 tall) on the PDB's XT60PW end,
      `PDB_PLUG_ROOM` long along −y, centred on the PDB box's height. Mates: `("pdb",)`.
- `component_pos_targets()` rules:
  - `("jetson", 0)`: `CASE_X`.
  - `("urt2_legs", 1)`: `-min(CASE_OUTER[1] / 2 + _PLACEMENT_GAP + w / 2, DECK_HALF_W - w / 2)`.
  - `("urt2_legs", 0)`: the merged rule's value, or less, rounded down to 0.1, so that:
    - the board's front edge is 0.5 behind the (42, −80) post's counterbore (`M3_HEAD_D + FIT_SLIP` across);
    - each front hole's head under the deck (`M3_HEAD_D`) is 0.5 off that tube (`DECK_POST_D`).
  - `("urt2_arm", *)`: as merged.
  - With `sx, sy = VENDOR["pdb"].size[:2]` (58 and 36; turned −90°, `sy` lies along x and the XT60PW end
    faces −y):
    - `("pdb", 0)`: `DECK_POSTS[0][0] - DECK_POST_D / 2 - _PLACEMENT_GAP - sy / 2`, so the board stays 2 mm behind
      the (42, 80) tube.
    - `("pdb", 1)`: `DECK_HALF_W - MIN_WALL - (M3_CSK_D + FIT_SLIP) / 2 - (PDB_HOLE_PITCH / 2 + sx / 2 -
      PDB_BOARD / 2)`, which puts the outer hole row MIN_WALL and its countersink in from the deck's edge.
  - The diode has no rule: its comment says where it goes and why.
- The deck:
  - `_rear_web_x()` is `(case_rear - DECK_WEB, case_rear)`, with `case_rear = CASE_X - CASE_PLAN[0] / 2`.
  - Countersinks at `pdb_holes()` from the top face, with pads `(M3_CSK_D + FIT_SLIP) / 2 + MIN_WALL` round them in
    `_windows`.
  - A solid pad over `footprint("jetson_diode")`, where the tape goes.
  - `countersunk=[screw_length(DECK_T + PDB_SPACER + PDB_PCB_T)] * 4` (= 10) and `loose_nuts` 2 + 8.

- [ ] **Step 1: Write the failing tests.**
  - `test_power_parts_from_the_parts_sheet`: keep its size and mass asserts, with the diode now (28, 25, 13).
    Drop its two footprint asserts; the tests below place the boards.
  - `test_deck_on_posts_over_the_top_plate`: `d.loose_nuts == 2 + 8`.
  - In `tests/cad/test_fasteners.py`, `test_countersink_is_a_90_degree_cone`: open at radius `M3_CSK_D / 2` 0.1
    under its top, and closed at that radius 1.0 lower.
  - Add:

```python
def test_urt2s_beside_the_case(solids):
    bb = _by_label(solids)["urt2_legs"].bounding_box()
    assert body.urt2_case_gap() == pytest.approx(P.DECK_HALF_W - P.CASE_OUTER[1] / 2 - P.VENDOR["urt2"].size[1])
    assert bb.max.Y == pytest.approx(-P.CASE_OUTER[1] / 2 - body.urt2_case_gap()) and bb.min.Y >= -P.DECK_HALF_W - 1e-6
    px, py = P.DECK_POSTS[1]                                    # (42, -80)
    assert bb.max.X <= px - (P.M3_HEAD_D + P.FIT_SLIP) / 2 - 0.5 + 1e-6
    for hx, hy in body.board_holes("urt2_legs"):
        assert math.hypot(hx - px, hy - py) >= P.DECK_POST_D / 2 + P.M3_HEAD_D / 2 + 0.5 - 1e-6


def test_pdb_hangs_under_the_deck_on_flush_screws(solids):
    s, d = _by_label(solids), deck.build()
    bb, top = s["pdb"].bounding_box(), P.DECK_Z + P.DECK_T
    assert bb.max.Z == pytest.approx(P.DECK_Z - P.PDB_SPACER)
    assert bb.min.Z > P.DECK_Z - P.BODY_LEAD_DROP - 1.0          # over the body leads' run
    for hx, hy in body.pdb_holes():
        assert abs(hy) - (P.M3_CSK_D + P.FIT_SLIP) / 2 >= P.CASE_INNER[1] / 2 + 1.0   # off the recess
        assert not d.solid.is_inside(Vector(hx + P.M3_CSK_D / 2 - 0.3, hy, top - 0.2))
        assert d.solid.is_inside(Vector(hx + P.M3_CSK_D / 2 - 0.3, hy, top - P.M3_CSK_H - 0.3))
    assert d.countersunk == [10] * 4 and d.loose_nuts == 2 + 8


def test_hanging_boards_clear_of_the_bay(solids):
    s = _by_label(solids)
    for name in ("pdb", "jetson_diode"):
        bb = s[name].bounding_box()
        assert bb.min.X >= P.BATT_BAY_FRONT_X + P.BATT_CLEAR and bb.max.Z <= P.DECK_Z + 1e-6
    bb = s["jetson_diode"].bounding_box()
    (px, py), (wx, wy) = P.BATT_LEAD_PASS_XY, P.BATT_LEAD_PASS
    assert bb.max.X <= px - wx / 2 or bb.max.Y <= py - wy / 2 or bb.min.Y >= py + wy / 2
    x0, x1, y0, y1 = deck.footprint("jetson_diode")
    d = deck.build().solid
    assert all(d.is_inside(Vector(x, y, P.DECK_Z + 0.5)) for x in (x0 + 2, x1 - 2) for y in (y0 + 2, y1 - 2))
```

  - `test_component_positions_follow_their_comments`: no change. It must pass with the new rules.
- [ ] **Step 2: Run** `tests/cad/test_components.py tests/cad/test_fasteners.py -k "urt2 or pdb or hanging or
  countersink or power_parts"`. Expected: FAIL.
- [ ] **Step 3: Implement** as in Interfaces.
  - Remove `TIED`, `tie_slots` and the tie-slot params, together with every use.
  - The deck's tab under the arm board's rear holes stays as merged. It now falls inside the front part.
  - Add a soft row in `body_checks`: "URT-2s beside the case". It is ok when the gap is positive, and its text
    reads `"{gap:.1f} mm off the case ({_PLACEMENT_GAP:g} wanted; the deck's edge)"`.
- [ ] **Step 4: Run** `tests/cad/test_components.py tests/cad/test_body.py tests/cad/test_assembly.py
  tests/cad/test_build.py tests/cad/test_fasteners.py -m "not slow"`. Expected: PASS, including
  `test_components_do_not_overlap`, `test_battery_slides_out`, `test_bus_lead_reaches_the_adapter` and
  `test_adapter_ports_have_room`.
- [ ] **Step 5: Commit:** `feat(deck): the boards re-fitted round the Jetson case: the PDB and diode under the deck`

### Task 4: The case on the deck

**Files:**
- Modify:
  - `cad/jetson_case.py` (`cover_or_box`, `cover_location`);
  - `cad/params.py` (`CASE_RECESS_D`, COMPONENT_POS jetson z, `BOX_CORNER_R`; delete `JETSON_HOLE_PITCH`);
  - `cad/vendor_parts.py` (`_datasheet_box` rounds `BOX_CORNER_R`'s corners);
  - `cad/parts/deck.py` (`recess`, `magnet_pockets`, `_windows`; delete `jetson_holes`);
  - `cad/body.py` (`body_parts`, `_SOLID_MATES`, `component_overlaps`, `body_solid_overlaps`, `airflow_hits`,
    the keep-outs, `_COLOURS`);
  - `cad/mass_report.py` (`_density`, `vendor_sources`, `_sources_text`);
  - `cad/checks.py` (a row naming the cover's source).
- Test: `tests/cad/test_components.py`, `tests/cad/test_mass_report.py`

**Interfaces:**
- Consumes: `jetson_case.verified()` and `cover()` (Task 1), `CASE_X` (Task 3).
- Produces:
  - `CASE_RECESS_D = 1.0`; COMPONENT_POS `"jetson": (CASE_X, 0.0, _DECK_TOP - CASE_RECESS_D, 0.0)`;
    `BOX_CORNER_R = {"jetson": CASE_INNER_R - CASE_KIT_CLEAR}`.
  - `jetson_case.cover_or_box() -> tuple[Shape, bool]`: the case frame. It returns `(cover(), True)` when
    `verified()`, else `(box, False)`, where the box is `CASE_PLAN` x `CASE_OUTER[2]` standing on z 0.
  - `jetson_case.cover_location() -> Location`: `Location((CASE_X, 0, _DECK_TOP))`.
  - `deck.recess() -> Face`: `CASE_INNER` at `(CASE_X, 0)`, corners `CASE_INNER_R`.
  - `deck.magnet_pockets() -> list[tuple[float, float]]`: `(CASE_X ± CASE_POCKET_XY[0], ±CASE_POCKET_XY[1])`.
  - The body solid `"jetson_cover"`, kind `"printed:jetson_cover"`.
  - `body._SOLID_MATES = {frozenset({"jetson", "jetson_cover"})}`: body solids that may overlap. Both overlap
    checks skip these pairs.
  - `airflow_hits()` and the `jetson_airflow` keep-out sit over the cover's top: `CASE_PLAN` from
    `_DECK_TOP + CASE_OUTER[2]`, `AIRFLOW_GAP` tall. The cover is exempt; the keep-out's mates include it.
  - `mass_report._density("jetson_cover")`: `(CASE_COVER_MASS_G + 2 * CASE_MAGNETS * MAGNET_MASS_G)` spread
    through the cover's solid (mesh or box).
  - `vendor_sources()["jetson_cover"]` is `"mesh"` or `"box"`.
- The deck:
  - the recess, `CASE_RECESS_D` deep;
  - pockets `CASE_DECK_POCKET` at `magnet_pockets()`;
  - `_windows` keeps solid:
    - the ring between the cover's plan box and the recess shrunk by `DECK_WEB`;
    - discs of `CASE_DECK_POCKET[0] / 2 + DECK_WEB` at the pockets;
  - windows may stay in the recess floor;
  - `jetson_holes` is gone.

- [ ] **Step 1: Write the failing tests.**

```python
def test_deck_recess_and_magnet_pockets():
    d, top = deck.build().solid, P.DECK_Z + P.DECK_T
    edge = P.CASE_INNER[1] / 2
    assert not d.is_inside(Vector(P.CASE_X, edge - 2.0, top - 0.5))                 # the recess
    assert d.is_inside(Vector(P.CASE_X, edge - 2.0, top - P.CASE_RECESS_D - 0.5))    # its floor, in the web band
    assert d.is_inside(Vector(P.CASE_X, edge + 1.5, top - 0.5))                      # under the rim
    for x, y in deck.magnet_pockets():
        assert not d.is_inside(Vector(x, y, top - 0.5))
        assert d.is_inside(Vector(x, y, top - P.CASE_DECK_POCKET[1] - 0.5))
        assert d.is_inside(Vector(x + P.CASE_DECK_POCKET[0] / 2 + 0.5, y, top - 0.5))


def test_case_on_the_deck(solids):
    s, top = _by_label(solids), P.DECK_Z + P.DECK_T
    c, k = s["jetson_cover"].bounding_box(), s["jetson"].bounding_box()
    assert c.min.Z == pytest.approx(top) and c.max.X == pytest.approx(P.DECK_FRONT_X, abs=0.05)
    assert c.center().Y == pytest.approx(0, abs=0.05) and k.min.Z == pytest.approx(top - P.CASE_RECESS_D)
    assert (k.center().X, k.center().Y) == (pytest.approx(P.CASE_X), pytest.approx(0, abs=1e-6))
    assert body._SOLID_MATES == {frozenset({"jetson", "jetson_cover"})}


def test_body_without_the_case_mesh(monkeypatch, tmp_path):
    monkeypatch.setattr(jetson_case, "THREE_MF", tmp_path / "absent.3MF")
    jetson_case.cover.cache_clear()
    shape, from_mesh = jetson_case.cover_or_box()
    bb = shape.bounding_box()
    assert not from_mesh and (bb.size.X, bb.size.Y, bb.size.Z) == pytest.approx((*P.CASE_PLAN, P.CASE_OUTER[2]))
```

  - In `test_mass_report.py`:

```python
def test_cover_mass_is_the_constant():
    shape, _ = jetson_case.cover_or_box()
    g = mass_report.solid_inertial(shape, mass_report._density("jetson_cover")).mass / mass_report.KG_PER_G
    assert g == pytest.approx(P.CASE_COVER_MASS_G + 2 * P.CASE_MAGNETS * P.MAGNET_MASS_G, abs=0.01)
    assert mass_report.vendor_sources()["jetson_cover"] in ("mesh", "box")
```
- [ ] **Step 2: Run** `tests/cad/test_components.py tests/cad/test_mass_report.py -k "recess or case or cover"`.
  Expected: FAIL.
- [ ] **Step 3: Implement** as in Interfaces.
  - The `"jetson_ports"` keep-out's mates gain `"jetson_cover"`, because the ears reach into its ends.
  - The checks row: `"Jetson case cover: the user's mesh"` or `"... stand-in box (no case 3MF: <FETCH>)"`.
    It is soft, ok either way.
- [ ] **Step 4: Run** `tests/cad/test_components.py tests/cad/test_body.py tests/cad/test_mass_report.py
  tests/cad/test_assembly.py tests/cad/test_jetson_case.py tests/cad/test_wrist_camera.py -m "not slow"`. Expected:
  PASS, including the airflow row and `test_components_do_not_overlap`. The one exception is
  `test_committed_numbers_match_the_cad` (see Global Constraints). Run the same command again with
  `cad/vendor/orin_case/` renamed away, to check the stand-in box, then rename it back.
- [ ] **Step 5: Commit:** `feat(deck): the Jetson case on the deck: a 1 mm recess and four proud magnets`

### Task 5: The BOM and the magnet coupons

**Files:**
- Create: `cad/magnet_coupon.py`
- Modify: `cad/build.py` (`countersunk_bom`, `bom_markdown`, `_write_all`)
- Test: `tests/cad/test_build.py`, `tests/cad/test_jetson_case.py`

**Interfaces:**
- Produces:
  - `build.countersunk_bom(parts) -> Counter[int]`: `BuiltPart.countersunk` times each part's count.
  - `magnet_coupon.deck_coupon() -> BuiltPart` (`"magnet_deck_coupon"`): 16 x 16 x `DECK_T`, with a
    `CASE_DECK_POCKET` pocket in its top's centre.
  - `magnet_coupon.cover_coupon() -> BuiltPart` (`"magnet_cover_coupon"`): 16 x 16 x
    (`CASE_COVER_POCKET[1] + 1.0`), with a `CASE_COVER_POCKET` pocket in its top's centre.
  - Both are ASA, `"frame"`, and print on their underside. Neither is in `PART_COUNTS`.
  - `magnet_coupon.write_steps(out_dir: Path) -> list[Path]`: the build calls it with `cad/out/step/test/`.

- [ ] **Step 1: Write the failing tests.**
  - `test_bom_lists_the_magnet_mount` (`test_build.py`). `bom_markdown(...)` holds:
    - `"| 6 x 2 mm N52 disc magnet | 8 |"`;
    - `"| M3 x 10 countersunk (ISO 10642) | 4 |"`;
    - `deck_post` with count 4 in the printed table;
    - the cover's line naming `Orin_nano_case_main_magnets.3mf` and `python -m cad.jetson_case`;
    - "epoxy" and "foam tape" in the not-listed line.
    The hex nut count includes the deck's 10 loose nuts.
  - `test_coupons_match_the_joint` (`test_jetson_case.py`), for each coupon:
    - one solid, `first_layer_area >= PRINT_FIRST_LAYER_MIN`, `overhangs == []`;
    - the pocket probes from Task 1 / Task 4, at its own sizes.
- [ ] **Step 2: Run** `tests/cad/test_build.py tests/cad/test_jetson_case.py -k "magnet or coupons"`. Expected:
  FAIL.
- [ ] **Step 3: Implement.**
  - The fasteners' lead sentence adds "countersunk screws (ISO 10642) where listed".
  - The magnets' row reads "deck 4 (glued, 1 mm proud), Jetson case cover 4 (glued at assembly)".
  - The cover's line goes under the printed table:
    - print `cad/vendor/orin_case/Orin_nano_case_main_magnets.3mf`, made by `python -m cad.jetson_case` from the
      user's case download;
    - ASA, `CASE_COVER_MASS_G` g;
    - the case's base isn't printed.
  - The not-listed line adds: two-part epoxy for the magnets, double-sided foam tape for the diode box, and the
    kit's optional 1 mm foam pad.
- [ ] **Step 4: Run** `tests/cad/test_build.py tests/cad/test_jetson_case.py -m "not slow"`. Expected: PASS.
- [ ] **Step 5: Commit:** `feat(build): the magnet mount in the BOM, and magnet coupons to test the fit`

### Task 6: The whole build, the README, the decisions and the renders

**Files:**
- Modify: `cad/README.md`, `docs/superpowers/specs/2026-11-26-hexapod-cad-decisions.md` (the next R after
  deck-electronics' R69), `cad/out/mass_properties.json` (written by the build)

- [ ] **Step 1: Run** `python -I -m cad.jetson_case`, then `python -m cad.build` in the background. Expected: every
  hard row PASS, `mass_properties.json` refreshed with `vendor_sources` including `"jetson_cover": "mesh"`, the BOM
  rewritten, and `cad/out/step/test/` holding the two coupons.
- [ ] **Step 2: Run** `python -m pytest tests -m "not slow" -q -p no:cacheprovider`. Expected: PASS.
- [ ] **Step 3: Write the README** from the build's numbers.
  - Overview and bought parts: the case, the magnets.
  - Print notes:
    - the deck prints right side up;
    - the tubes stand on their ends;
    - print the coupons first: glue a magnet in the deck coupon, and the cover coupon should sit flat over it;
    - the cover prints rim up from the written 3MF.
  - Assembly, in order:
    1. Tubes and deck: M3 x 40 into the counterbores.
    2. The PDB on nut spacers, with countersunk screws.
    3. The diode box taped under the deck.
    4. The deck magnets glued all the same way up; let them cure.
    5. The cover's glue-up: a loose magnet on each deck magnet, epoxy in the cover's pockets, the cover lowered
       on; let it cure.
    6. The 1 mm foam pad if the kit rattles.
  - Known estimates: the kit's height, the PDB's board and holes, the diode box.
  - "Changing params.py": the `CASE_*` values are measured; re-run `python -m cad.jetson_case` and its tests after
    changing the case.
  - Name the six calls above.
- [ ] **Step 4: Write the decisions entry** with the six planning calls and the modelling calls, the masses and the
  CoM from the build.
- [ ] **Step 5: Render** the deck with the case, from above-front-left and from behind (`cad.render`), and show
  the user. Check `git status`: nothing under `cad/vendor/orin_case/`.
- [ ] **Step 6: Commit:** `docs(deck): the Jetson case's magnet mount in the README and decisions (R70)`
