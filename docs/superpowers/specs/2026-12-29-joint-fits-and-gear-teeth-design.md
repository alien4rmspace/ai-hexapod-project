# Snug screw holes, rounded plug window, 20-tooth gripper gears

2026-12-29, from main 8613011. Approved in chat ("Make the changes") after a whole-CAD engineering review. A small
change, so the plan is at the end of this file.

## Why

The review found the big shapes sound and the joints weak. You set aside its first four items (a stiffer coxa bracket,
6 walls, a bigger yaw bearing, steel rings under the 623s). These four are the rest of its first table.

1. **Loose screw holes.** The horn joints and three of the four servo mounts hold by friction. If a screw's clamp
   relaxes, the parts shift by the slack in the hole. R65 already made the coxa bracket's servo holes snug for this.
2. **Sharp window corners.** The femur's plug window is a plain box cut through its most stressed section.
3. **Thin gear teeth.** 21 teeth on a 20.7 mm pitch radius need a negative profile shift, which narrows each tooth:
   45.9 MPa at the servo's stall against PETG's 47. The gear search rounds to the nearest tooth count, so it never
   tried 20.
4. **Blue threadlocker on ASA.** The maker's data sheet for the usual blue grade (Loctite 243) warns of stress cracking
   in thermoplastics.

## Goals

- `SERVO_SCREW_CLEAR` 2.4 -> 2.2 mm, `HORN_SCREW_CLEAR` 3.4 -> 3.2 mm. Both assume the supplied screws are M2 and M3:
  measure one of each before printing.
- `FEMUR_PLUG_WINDOW_R` = 2 mm on the plug window's four corners. The window stays 9 x 24 mm, bar A stays 3.5 mm.
- `TWIN_TEETH` 21 -> 20, module 2 and face 6 mm unchanged, and `TWIN_ROOT_FILLET` = 0.6 mm in every tooth's root corner.
- The README asks for a threadlocker rated for plastics (Loctite 425), and the check after the first hour of walking
  covers the horn, centre and axle screws too.

## Non-goals

- Items 1 to 4 of the review.
- No change to link lengths, the walk, masses beyond a fraction of a gram, or any material. The jaws stay PETG.
- Parts already printed still work. The jaws change as a pair; the palm doesn't have to be printed again.

## Approaches

- **Gears.** (a) 20 teeth, module 2: 28.6 MPa, and the root and tip radii move by under 0.1 mm, so nothing round the
  gears moves. Picked. (b) A wider face: 6.0 of the 6.2 mm that fits is used. (c) Module 1.5 with 27 teeth: 38.3 MPa.
- **Holes.** (a) The shared constants, so every servo mount follows, the arm's two included. Picked. (b) Only the
  femur's: leaves the body's mounts loose.
- **Threadlocker.** Loctite 425 is a low-strength grade (about 0.12 N·m to break an M3-sized screw loose), weaker than the
  blue one, so the first-hour check matters more. Its data sheet lists metals and plastics but doesn't name ASA: try it
  on scrap first.

## Constraints

- Every hard row of the build passes, and no reported row gets worse than it is on main.
- The gear search picks the values in `params.py`, as before: its rule becomes "round the teeth down, so the shift is
  never negative; then the narrowest face; then the lowest stress".
- Checked in a scratch copy before approval: the leg, tibia, body, turntable and claw tests pass; the gears keep the same
  0.14 mm gap over the whole travel with the rounded roots; the femur's peak at LC2 goes from 11.1 to 10.6 MPa.

## Left to the builder

How the fillet is drawn, and which recorded measurements move with the jaws (masses, inertials, collision boxes).

## Plan

Each step changes its tests first and sees them fail.

- [x] **Holes:** `cad/params.py` (`SERVO_SCREW_CLEAR`, `HORN_SCREW_CLEAR`; `COXA_CASE_SCREW_HOLE` follows the shared one).
  Tests: `test_coxa_bracket.py`, a probe of the femur's case-screw holes.
- [x] **Window:** `FEMUR_PLUG_WINDOW_R`, `cad/parts/femur.py`. Tests: `test_femur.py`, `test_belly_plate.py`,
  `test_stiffness.py`.
- [x] **Gears:** `cad/twin_jaw.py` (`gear_choice`, the sector profile), `TWIN_TEETH`, `TWIN_ROOT_FILLET`; then the meshes
  (`python -m cad.twin_jaw`) and the recorded measurements. Tests: `test_twin_jaw.py`, `test_gripper_parts.py`.
  New: the contact ratio stays at least 1.2 and the tooth's tip at least 0.8 mm wide.
- [x] **Text:** the README's fits, assembly steps, first-hour check, gripper figures; the BOM's threadlocker line
  (`cad/build.py`); the decisions file.
- [x] **Build:** `python -m cad.build` ends `build PASS`, then the whole test suite.

Results, and what a second reading of the change corrected, are in the decisions file's section 15 (R74).

Most likely to bite: a supplied screw thicker than assumed (the README says measure, and which drill to use); one jaw
printed and the other not (the README says change both); a stale jaw mesh in the sim (a test compares it with the part).
