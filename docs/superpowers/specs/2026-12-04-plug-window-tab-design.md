# A tab round each hip's coxa plug window: short design

Approved by the user in chat, 2026-12-04 ("Yes, build it"), after a sketch of the outline before and after.

## Why

The user saw, in the slicer, that the bottom plate's corner hip lobes looked barely attached. Measured on main
(d928911): with the cable-loop fan gone, each lobe is the r 22 collar (`BODY_HIP_COLLAR_R`) and the tie tab, and the
coxa plug window (9 × 24 mm through, under the coxa servo's connector) has its outer corner at r 22.1. At the four
corner hips the window reaches the plates' edge:

| Hips | One end of the window | The other end | The lobe hangs on |
|---|---|---|---|
| LF, RR | 0.09 mm past the edge | 1.2 mm from the edge | a 1.2 mm sliver |
| LR, RF | 4.2 mm past the edge | 7.2 mm from the edge | a 7 mm strip, one side only |
| LM, RM | 10.2 mm from the edge | 10.2 mm from the edge | its whole 44 mm root |

That lobe holds the coxa idler axle, the bottom half of the yaw joint, which takes the leg's bending couple off the
coxa servo's output shaft (the README's estimate: about 65 N, 130 N at × 2).

Two checks missed it. "walls: plate holes to the edge" looks at closed holes only, and a window that broke through
the edge is part of the outline. The body's shell model makes each hip one rigid body over the axle's boss and the
case screws, so the lobe's neck carries nothing there.

## The design

- Each hip lobe (`hip_nose`) also keeps the plug window grown by `BODY_PLUG_WINDOW_WALL` (= `BODY_BOTTOM_RIM`, 6 mm,
  the plate's rim rule round its windows), a square rectangle like the tie tab. The concave corners get the lobe's
  existing `BODY_LOBE_FILLET_R`; the convex corners stay square (the user keeps corners square).
- Both plates share the outline, so the top plate gets the tab too.
- `plug_window_xy` is the window's one definition: the cut, `hip_core` and the tab use it.
- `body_bottom.plug_window_edge_wall` measures each window's wall to the edge (negative off the plate);
  `test_plug_window_keeps_its_wall_to_the_plate_edge` and the build's "walls: body_bottom plug windows" row hold it to
  `BODY_PLUG_WINDOW_WALL`.
- Measured: every window 6.00 mm from the edge at the corner hips (10.19 at the middle ones, unchanged), 516 mm² more
  outline, the plates still 249 × 246.5 mm, nothing in the legs' sweeps.

## Not analysed

- The lobe's stiffness: the shell model still bridges it with the hip's rigid body. The fix restores a ligament on
  both sides of the window at the plate's rim width; no number says how much load it then carries.
