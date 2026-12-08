# The deck carries what the parts sheet buys: Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** The deck carries two Feetech URT-2s (stacked), the Matek PDB-XPW and the Jetson's ideal diode with its
capacitor; the ESP32, both bucks, the Waveshare adapter (and its reserved twin), the kill switch and its cradle, and
the deck's rear part are gone.

**Architecture:** Bought parts stay `VENDOR` boxes placed by `COMPONENT_POS`; a new map `COMPONENT_PART` lets two
placements share one `VENDOR` key (the two URT-2s). The arm's URT-2 stands on a new printed part, `adapter_frame`,
whose two front tubes share the legs' board's two back bolts. The deck loses its rear part and gains a small tab
under the frame's back tubes.

**Tech Stack:** Python 3.13, build123d 0.13.0, MuJoCo, pytest.

**Spec:** `docs/superpowers/specs/2026-12-06-deck-electronics-design.md`

## Global Constraints

- Sizes and masses: URT-2 55.8 x 36.6 x 11.5 mm, 12.5 g, M3 holes 48.8 x 28.8; PDB-XPW with XT60PW 58 x 36 x
  10.5 mm, 11 g; diode and capacitor box 28 x 13 x 25 mm (capacitor standing), 8 g, an estimate.
- The arm's URT-2 sits one hole pitch (48.8 mm) behind the legs', same y, `ADAPTER_STACK_GAP` (5) between their
  envelopes; their shared holes take one bolt each.
- `DECK_Z` doesn't change. M3 heads go under the deck, nuts on top of the boards.
- Printed parts: ASA (`BODY_MATERIAL`), print class "frame"; every printed part stands on at least
  `PRINT_FIRST_LAYER_MIN` (100 mm^2) in its print pose and is one solid.
- No co-author or "Generated with" lines in commits (the user's rule).
- Run tests from the worktree root: `python -m pytest <file> -m "not slow" -q -p no:cacheprovider`.

## Review Focus

1. The battery sliding out under the deck with the new bolt heads over it: `battery slides out` rows stay PASS
   (the heads sit in the M3_HEAD_H room DECK_Z keeps; nothing models them, as the cradle's weren't).
2. The arm stowed and unfolding past the raised arm board (x -64.7 to -8.9, top z 97.15): the arm's clearance rows
   in `run_all` stay PASS (Task 4 runs the whole build).
3. The CoM without the arm stays within `COM_CENTRE_MAX` and inside both tripods (`test_com_centred_without_arm`,
   `test_tripods_stand_round_the_com`); about 105 g leaves, most of it at the rear.
4. The committed `cad/out/mass_properties.json` matches the CAD (`test_committed_numbers_match_the_cad`), so the sim
   walks on the new masses.
5. The legs' bundle still reaches the legs' board's ports through the notch (`test_bus_lead_reaches_the_adapter`,
   `test_adapter_ports_have_room`).

---

### Task 1: The power board and the diode replace the ESP32 and both bucks

**Files:**
- Modify: `cad/params.py` (VENDOR, COMPONENT_POS, BODY_LEAD_RUN_Z, ESP32_JETSON_MAX, comments)
- Modify: `cad/body.py` (`component_keep_outs`, `airflow_hits`, `component_pos_targets`, delete
  `esp32_jetson_distance`, `buck_gaps`, `_BUCK_BEHIND`; docstrings)
- Modify: `cad/parts/deck.py` (`TIED`, docstring)
- Modify: `cad/checks.py` (`body_checks`)
- Test: `tests/cad/test_components.py`, `tests/cad/test_assembly.py`

**Interfaces:**
- Produces: VENDOR keys `"pdb"`, `"jetson_diode"`; COMPONENT_POS `"pdb": (4.0, 59.5, _DECK_TOP, 0.0)`,
  `"jetson_diode": (-40.5, 55.5, _DECK_TOP, 90.0)`; `PDB_PLUG_ROOM = 16.0` (the pack's XT60 plug ahead of the
  board's socket, short of the deck's front edge); `body.airflow_hits() -> list[tuple[str, str]]` (the Jetson only).

- [ ] **Step 1: Write the failing tests.** In `test_components.py`: delete `test_esp32_near_jetson`; in
  `test_jetson_airflow` drop the `buck_gaps` line; add

```python
def test_power_parts_from_the_parts_sheet():
    for gone in ("esp32", "buck_servo", "buck_jetson"):
        assert gone not in P.VENDOR and gone not in P.COMPONENT_POS
    assert P.VENDOR["pdb"].size == (58.0, 36.0, 10.5) and P.VENDOR["pdb"].mass_g == 11.0
    assert P.VENDOR["jetson_diode"].size == (28.0, 13.0, 25.0) and P.VENDOR["jetson_diode"].mass_g == 8.0
    x0, x1, y0, y1 = deck.footprint("pdb")
    assert x1 == pytest.approx(P.DECK_FRONT_X - P.PDB_PLUG_ROOM) and y0 == pytest.approx(39.5 + 2.0)
    assert deck.footprint("jetson_diode")[2] == pytest.approx(39.5 + 2.0)
```

  In `test_component_positions_follow_their_comments` replace the last assert with
  `assert "pdb" not in hint and "jetson_diode" not in hint`. In `test_assembly.py:366` use `"vendor:bno085"`.
- [ ] **Step 2: Run** `tests/cad/test_components.py -k "power_parts or airflow or follow"`: FAIL (no "pdb").
- [ ] **Step 3: Implement.** VENDOR: drop `esp32`, `buck_servo`, `buck_jetson`; add `pdb` and `jetson_diode`
  (sources: "GetFPV and Flymod listings: ...", "estimate: the XL0401 (15 x 12.8 x 3.4, OnBuy listing) beside its
  1000 uF 35 V capacitor standing; the Weight tab's 5 to 10 g"). COMPONENT_POS as in Interfaces. Rules in
  `component_pos_targets`: `("pdb", 0): DECK_FRONT_X - PDB_PLUG_ROOM - 58/2`, `("pdb", 1): jy + jw/2 + gap +
  36/2`, `("jetson_diode", 0)`: the PDB's rear edge less two tie-slot offsets `2 * (DECK_TIE_GAP +
  DECK_TIE_SLOT[1])`, less MIN_WALL, less the turned box's half x (13/2); `("jetson_diode", 1): jy + jw/2 + gap +
  28/2`. `BODY_LEAD_RUN_Z` keeps 51.4: `DECK_Z - BODY_LEAD_DROP - BUS_LEAD[1] / 2 - 1.0` with
  `BODY_LEAD_DROP = 13.0` (the run as checked under the ESP32, kept when it went). Drop `ESP32_JETSON_MAX` and the
  ESP32 row; the airflow row is "airflow over the Jetson". `TIED = {"pdb": "x", "jetson_diode": "x"}`.
- [ ] **Step 4: Run** `tests/cad/test_components.py tests/cad/test_assembly.py -m "not slow"`: PASS.
- [ ] **Step 5: Commit** `feat(deck): the PDB-XPW and the Jetson's diode replace the ESP32 and both bucks`.

### Task 2: No kill switch, no cradle, no rear part

**Files:**
- Delete: `cad/parts/kill_cradle.py`
- Modify: `cad/params.py` (VENDOR `kill_switch`, COMPONENT_POS, `KILL_*`, `DECK_REAR_Y`, `BODY_PART_NAMES`,
  `DECK_Z` and `BATT_LEAD_PASS` comments), `cad/parts/__init__.py`, `cad/parts/deck.py` (`_sheet`, `_windows`,
  `build`), `cad/body.py` (`body_parts`, `component_keep_outs`, delete `kill_switch_strap`,
  `kill_switch_problems`, `kill_switch_strap_problems`; `_COLOURS`, `main`), `cad/checks.py`, `cad/urdf.py:276`
  docstring
- Test: `tests/cad/test_components.py`, `tests/cad/test_assembly.py`

- [ ] **Step 1: Write the failing tests.** Delete `test_kill_switch_reachable`, `test_kill_cradle_on_the_deck`,
  `test_kill_switch_strapped_down`; drop `kill_cradle` from the imports, `NEW_PARTS` and `test_part_registry`;
  drop "kill switch strapped down" from `test_assembly.py`'s list. Add

```python
def test_no_kill_switch_and_no_rear_deck(solids):
    from cad import parts
    assert "kill_switch" not in P.VENDOR and "kill_cradle" not in parts.PART_COUNTS
    assert "d500" not in P.VENDOR and "lidar_mast" not in parts.PART_COUNTS
    d = _by_label(solids)["deck"]
    assert not d.is_inside(Vector(-100.0, 0.0, P.DECK_Z + P.DECK_T / 2))      # the rear part is gone
```

- [ ] **Step 2: Run** `-k "no_kill"`: FAIL.
- [ ] **Step 3: Implement.** `_sheet()` is the front part only (`DECK_REAR_Y` gone); `_windows()` drops the kill
  foot and bolts, and its web along y = 0 runs from `_rear_web_x()[0]`. No kill rows in `body_checks`.
- [ ] **Step 4: Run** `tests/cad/test_components.py tests/cad/test_assembly.py tests/cad/test_body.py -m "not slow"`:
  PASS.
- [ ] **Step 5: Commit** `feat(deck): no kill switch: the cradle and the deck's rear part come off`.

### Task 3: Two URT-2s, stacked on the printed frame

**Files:**
- Create: `cad/parts/adapter_frame.py`
- Modify: `cad/params.py`, `cad/part.py` (`BuiltPart.loose_nuts`), `cad/build.py` (`plain_fasteners`),
  `cad/vendor_parts.py` (`_datasheet_box`), `cad/parts/__init__.py`, `cad/body.py`, `cad/parts/deck.py`
- Test: `tests/cad/test_components.py`, `tests/cad/test_build.py`

**Interfaces:**
- Produces in params: VENDOR `"urt2"`; `COMPONENT_PART = {"urt2_legs": "urt2", "urt2_arm": "urt2"}`;
  COMPONENT_POS `"urt2_legs": (12.0, -59.8, _DECK_TOP, 0.0)`, `"urt2_arm": (12.0 - URT2_HOLE_PITCH[0], -59.8,
  _DECK_TOP + 11.5 + ADAPTER_STACK_GAP, 0.0)`; `URT2_HOLE_PITCH = (48.8, 28.8)`, `URT2_HOLE_KEEP = 6.5`,
  `URT2_PCB_T = 1.6`, `ADAPTER_PORTS = ((21.4, -6.0), (21.4, 6.0))` (ESTIMATE, 6.5 from the +x end),
  `ADAPTER_FRAME_D = 6.0`; `BOX_HOLES = {"urt2": (URT2_HOLE_PITCH, URT2_HOLE_KEEP)}`. Gone: `servo_adapter`,
  `ADAPTER_RESERVED_POS`.
- Produces in body: `component_part(name: str) -> str`; `board_holes(board: str) -> list[tuple[float, float]]`
  (a URT-2's four hole centres, body frame); `adapter_ports(board: str = "urt2_legs") -> list[Vector]`; keep-outs
  `urt2_legs_ports` (mates `urt2_legs`, `deck_lead_bundle`) and `urt2_arm_ports` (mates `urt2_arm`).
- Produces: `adapter_frame.build() -> BuiltPart` (body frame, placement None): a tube `ADAPTER_FRAME_D` across at
  each of the arm board's four holes from its foot (the deck's top, or the legs' board's PCB top `_DECK_TOP +
  URT2_PCB_T` where the hole lies over that board) up to the rails; two rails `ADAPTER_FRAME_D` wide, MIN_WALL thick,
  under the arm board along its hole lines, their top at its underside; one cross bar joining them under its rear
  edge. Prints on the rails' top face. `screws=[screw_length(grip)] * 4` with grip from the deck's underside to the
  arm board's PCB top (= 25), `loose_nuts=4`.
- `BuiltPart.loose_nuts: int = 0`: hex nuts on its screws outside any pocket; `plain_fasteners` adds them.

- [ ] **Step 1: Write the failing tests.**

```python
def test_urt2_stack(solids):
    s = _by_label(solids)
    legs, arm = s["urt2_legs"].bounding_box(), s["urt2_arm"].bounding_box()
    assert arm.min.Z == pytest.approx(legs.max.Z + P.ADAPTER_STACK_GAP)
    back = sorted(body.board_holes("urt2_legs"))[:2]
    front = sorted(body.board_holes("urt2_arm"))[2:]
    assert back == pytest.approx(front)                     # the shared bolts
    assert "servo_adapter" not in P.VENDOR and body.component_part("urt2_arm") == "urt2"
    from cad import vendor_parts
    box = vendor_parts.load("urt2").solid
    assert not box.is_inside(Vector(P.URT2_HOLE_PITCH[0] / 2, P.URT2_HOLE_PITCH[1] / 2, 5.0))

def test_adapter_frame_holds_the_arm_board(solids):
    f = adapter_frame.build()
    s = _by_label(solids)
    assert len(f.solid.solids()) == 1 and f.loose_nuts == 4 and f.screws == [25] * 4
    assert f.solid.bounding_box().max.Z == pytest.approx(s["urt2_arm"].bounding_box().min.Z)
    assert f.solid.bounding_box().min.Z == pytest.approx(P.DECK_Z + P.DECK_T)
    assert first_layer_area(f) >= P.PRINT_FIRST_LAYER_MIN and fits_bed(f)
```

  `test_deck_on_posts_over_the_top_plate`: `d.screws == [40] * 4 + [8] * 2`, `d.loose_nuts == 2`, and the deck
  is open at every `board_holes` centre. `test_component_positions` maps names through `body.component_part`. Add
  `adapter_frame` to `NEW_PARTS` and `test_part_registry`. In `test_build.py` add a `fake_part(..., loose_nuts=3)`
  case: `fastener_bom` counts its nuts.
- [ ] **Step 2: Run** `-k "urt2 or adapter_frame or deck_on_posts or registry"`: FAIL.
- [ ] **Step 3: Implement.** `_datasheet_box` cuts `BOX_HOLES` through the box. `body_parts` loads
  `component_part(name)` and labels the kind with it; adds `adapter_frame`. `component_keep_outs` drops the
  reserved box. `adapter_port_problems` loops over `("urt2_legs", "urt2_arm")`. The deck: holes at
  `board_holes("urt2_legs")` and the arm board's two rear holes, window pads round them, `screws` the posts' and two
  `screw_length(DECK_T + URT2_PCB_T)`, `loose_nuts=2`; `_sheet()` adds the tab: x from the lower of the arm board's
  rear edge and its rear holes less `M3_CLEAR / 2 + MIN_WALL`, to the front part; y over the board and those pads.
  `component_pos_targets`: `("urt2_legs", 1)` beside the Jetson, `("urt2_arm", 0)` one hole pitch behind,
  `("urt2_arm", 1)` the legs' y.
- [ ] **Step 4: Run** `tests/cad/test_components.py tests/cad/test_build.py tests/cad/test_body.py
  tests/cad/test_assembly.py -m "not slow"`: PASS.
- [ ] **Step 5: Commit** `feat(deck): two URT-2s, the arm's stacked on a printed frame`.

### Task 4: The whole build, the masses, the README and the decisions

**Files:**
- Modify: `cad/README.md` (overview, print table, BOM via the build, bought parts, assembly steps 5, 8 and 9 and
  the arm's step 3, Electronics, power on and off, Known estimates, "Changing params.py"),
  `docs/superpowers/specs/2026-11-26-hexapod-cad-decisions.md` (section 10, R69), `cad/out/mass_properties.json`
  (the build writes it), `cad/checks.py:109` docstring

- [ ] **Step 1: Run the build** `python -m cad.build` in the background (about 18 minutes). Expected: every hard
  row PASS, `mass_properties.json` refreshed, the BOM rewritten.
- [ ] **Step 2: Run the suites** `python -m pytest tests -m "not slow" -q -p no:cacheprovider`: PASS.
- [ ] **Step 3: Write the README and decisions entry** from the build's numbers (masses, CoM, print table).
- [ ] **Step 4: Render** the deck from behind and above, for the user.
- [ ] **Step 5: Commit** `docs(deck): the README and decisions for the parts sheet's deck (R69)`.
