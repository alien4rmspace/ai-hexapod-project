# Hip Lobes Without the Fan Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Each hip lobe becomes the r 22 collar plus a tab round the coxa lead's body-side tie; the fan over the
cable loop goes.

**Architecture:** `cad.body.hip_nose()` is the one place the lobe is drawn; `outline_with` fuses it at each hip and
cuts the legs' sweeps, and everything else (both plates, `hip_keep`, the URDF tiling, the shell model) reads
`plate_outline()`. So the change is `hip_nose` and one new parameter, then the rebuild's figures.

**Tech Stack:** Python, build123d, pytest; `python -m cad.build` (about 9 min), the full suite (about 25 min).

**Spec:** docs/superpowers/specs/2026-12-04-hip-fan-removal-design.md

## Global Constraints

- The lobe: `_disc(BODY_HIP_COLLAR_R)` (22.0) fused with the tie tab, its concave corners rounded to
  `BODY_LOBE_FILLET_R` (5.0); the tab's convex corners stay square.
- The tie tab: the plan rectangle round both tie slots (`COXA_LEAD_TIE_X` 13.0, `COXA_LEAD_Y` −15.5,
  `FEMUR_TIE_SLOT` (2.0, 4.0, 6.5)) grown by `BODY_TIE_TAB_WALL = MIN_WALL + 1.0` (4.0) on every side.
- Every hard row passes; `body stiffness: twist` stays ≥ `BODY_TWIST_GAIN_MIN` (3.0) × its baseline.
- `COXA_LOOP_R`, `COXA_LOOP_DEG` and the `{leg}_coxa_loop` keep-outs stay as they are.
- README and doc figures come from the build's output, not from estimates.

## Review Focus

- The tab at a corner hip meets a neighbour leg's sweep or the bed trim: `tie_slot_edge_wall` ≥ `MIN_WALL` at every
  leg (test_body's existing parametrised test) must still pass.
- The axle nut's channel still opens to the shorter edge: the bottom plate's nut-slot probes (existing) must pass.
- A hole or slot now within `MIN_WALL` of the new edge: `edge_wall_problems` (existing test) must pass.
- The top plate's hub slot and prongs at the collar: the top-plate tests and the "legs vs body" rows must pass.
- Twist falls below 3 × with the smaller lobes: the build's hard twist row.

---

### Task 1: The lobe is the collar and the tie tab

**Files:**
- Modify: `cad/params.py` (BODY_HIP_COLLAR_R and BODY_LOBE_FILLET_R comments; new BODY_TIE_TAB_WALL; COXA_LOOP_R and
  COXA_LEAD_TIE_X comments)
- Modify: `cad/body.py` (module docstring's plates and coxa-lead paragraphs; `hip_nose`; new `hip_tie_tab`)
- Test: `tests/cad/test_body.py` (the "slimmer hip lobes" block)

**Interfaces:**
- Produces: `cad.body.hip_tie_tab() -> Face` (leg frame, plan); `cad.body.hip_nose() -> Face` unchanged signature.

- [ ] **Step 1: Write the failing tests** (replace `test_hip_lobes_cover_the_coxa_loops` and
  `test_plates_stay_249_square`; keep `test_outline_only_shrinks` and `test_lobe_corners_rounded`)

```python
def test_hip_lobe_is_the_collar_and_the_tie_tab():
    core = body._one(body._disc(P.BODY_HIP_COLLAR_R).fuse(body.hip_tie_tab()))
    nose = body.hip_nose()
    assert core.cut(nose) is None or core.cut(nose).area < 1e-3          # all of the collar and the tab
    assert nose.area - core.area < 20.0                                  # plus only the inside corners' fillets


def test_tie_tab_holds_both_tie_slots_with_its_wall():
    bb = body.hip_tie_tab().bounding_box()
    w, h, off = P.FEMUR_TIE_SLOT
    x, y, m = P.COXA_LEAD_TIE_X, P.COXA_LEAD_Y, P.BODY_TIE_TAB_WALL
    assert (bb.min.X, bb.max.X) == pytest.approx((x - w / 2 - m, x + w / 2 + m))
    assert (bb.min.Y, bb.max.Y) == pytest.approx((y - off - h / 2 - m, y + off + h / 2 + m))


@pytest.mark.parametrize("leg_name", LEG_NAMES)
def test_coxa_loops_hang_free(leg_name):
    """The fan is gone: where it covered the loop ahead of the hip and on its +y side (leg frame, outside the
    collar and the tab), the plates aren't."""
    for x, y in ((30.0, 0.0), (35.0, 0.0), (26.0, 15.0)):
        assert not body.plate_outline_contains((body.hip_location(leg_name) * Location((x, y, 0))).position)


def test_plates_249_by_224():
    bb = body.plate_outline().bounding_box()
    assert (bb.size.X, bb.size.Y) == pytest.approx((249.0, 224.0))
```

- [ ] **Step 2: Run them to see them fail**

Run: `python -m pytest tests/cad/test_body.py -k "collar_and_the_tie_tab or tie_tab_holds or hang_free or 249_by_224" -q`
Expected: FAIL (`hip_tie_tab` not defined; the plates 249 × 249).

- [ ] **Step 3: Implement**

`BODY_TIE_TAB_WALL = MIN_WALL + 1.0` in params.py next to BODY_LOBE_FILLET_R. `hip_tie_tab()` (cached): `_rect`
round both slots, grown by it. `hip_nose()`: `_one(_disc(BODY_HIP_COLLAR_R).fuse(hip_tie_tab()))`, its concave
corners rounded as today (offset +r then −r, `Kind.ARC`). Rewrite the docstrings and comments that say the plates
cover the loop: the slack now hangs free between the bottom plate's tie and the spine's, its space still a keep-out.

- [ ] **Step 4: Run the body tests**

Run: `python -m pytest tests/cad/test_body.py -q`
Expected: all pass (including `tie_slot_edge_wall`, `edge_wall_problems`, the nut-slot probes).

- [ ] **Step 5: Commit** `feat(body): hip lobes without the cable-loop fan`

### Task 2: Rebuild, figures and the record

**Files:**
- Modify: `cad/out/mass_properties.json`, `cad/README.md` (BOM by the build; figures), `README.md`, `hexapod/config.py`
  (mass note), `docs/superpowers/specs/2026-12-02-body-closed-box-decisions.md` (a dated entry, BR46)

- [ ] **Step 1:** `python -m cad.build` → `build PASS`; note total mass, mass with the arm, CoM rows, tripod margins,
  battery-centring x, pick margin, twist, arm pad, structure mass, URDF mass.
- [ ] **Step 2:** Fresh-clone figures (README "a fresh clone without it reads …", BR45): structure mass and twist
  with `cad/vendor/STS3215_03a.step` absent, in a scratch checkout.
- [ ] **Step 3:** Write every changed figure into the READMEs, the config note and the decisions doc; describe the
  free slack and the two zip ties in cad/README's coxa lead text; BR46 records the user's choice and the
  approaches.
- [ ] **Step 4:** `python -m pytest -q` → all pass.
- [ ] **Step 5: Commit** `docs(body): the figures and the record without the fan`
