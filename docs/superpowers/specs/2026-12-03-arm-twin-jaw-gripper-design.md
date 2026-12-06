# Twin-jaw gripper: both jaws open and close together

Status: the user asked for it (2026-12-03) and said "just dive in": every design call below is mine, marked, for the
user to check in the decisions doc.
Builds on: `2026-12-02-arm-finray-gripper-design.md` (the Fin-Ray gripper, Tasks 0–7 done on branch `arm-finray`) and
changes `2026-12-03-arm-wrist-camera-design.md` (see "The wrist camera" below).

## Intent

The user showed a gear-coupled claw: the servo turns one jaw, and two meshing gears turn the other jaw by the same angle
the opposite way. They want the arm's gripper to move like that. Today one Fin-Ray finger is fixed to the gripper body
and only the other moves, so the arm must first put the fixed finger against the item's side and the grip point sits
on that finger's face, 14.1 mm off the wrist's twist axis.

With both jaws moving the same amount:

- the jaws close on their middle, so the item ends up centred between them whatever its width;
- the middle can sit on the wrist's twist axis, so rolling the wrist turns the item about its own centre;
- the pick aims at the item's centre instead of at one of its sides.

## Goals

- A printed gripper whose two jaws mirror each other at every gripper angle, driven by today's gripper servo, carrying
  today's Fin-Ray blades.
- The gripper's range, grip, gear teeth, masses, collision shapes and tool point measured, and the sim and URDF moving
  both jaws from the one gripper joint.
- The scripted pick working with the new gripper, then the stow and torques re-measured (Fin-Ray Task 8).

## Non-goals

- A new servo, a second gripper servo or a gear reduction between the servo and the jaws.
- Changing the Fin-Ray blades: they print from the designer's file as they are.
- Parallel-pad linkages (the photo's extra links; see Approaches).

## Anti-goals

- **Never relax the pick zone, `ARM_ITEM_MASS_G` (150 g), the D5 stow rules or the torque caps** to make a check pass.
  A hard failure stops the work, and the user gets the numbers.
- **Nothing cut from the Fin-Ray 3MF is committed** (MakerWorld Exclusive License): the blade STL stays local, as now.
- **No heavier at the wrist than it has to be.** The folded arm already needs more elbow torque than D5 allows, before
  the camera; every gram at the gripper makes that harder (G7).
- **No vendor downloads without the user's yes.** Everything this needs is already here: the official SO-101 STEPs
  (fetched 2026-12-02) and the Fin-Ray 3MF.

## Constraints (measured 2026-12-03, gripper body frame, mm)

- The gripper servo (STS3215) lies along x: its body spans x −15.0..30.4, y −19.3..20.3, z −35.8..−11.0. Its output
  shaft is along y at (20.2, ·, −23.4), the horn face at y 18.8: today's moving-jaw hinge, the `gripper` joint.
- The Fin-Ray fixed jaw is the official gripper body (`Wrist_Roll_Follower_SO101.step`) with its finger cut off at z
  −48.4: same outline above that (x −35.2..30, y −28..24, top at z 1). The housing runs past the servo's −x end to x
  −35.2, with a Ø10 bore along x through that end wall at (·, −0.3, −23.4), x −35.2..−15.0.
- Today's moving jaw sweeps x −14.5..110.5, y −24.1..23.9, z −113.7..−9 over its range (−16.5°..100°).
- Each finger is two Fin-Ray blades (TPU, 7.9 g each) side by side across y, each held by two M3×20 in a slot.
- Masses replaced: Fin-Ray fixed jaw 55.5 g, moving jaw 14.7 g, 4 blades 31.6 g, 8 × M3×20 12.8 g: 114.6 g.
- The official SO-101 files are Apache-2.0 (cad/vendor/MANIFEST.md); a part derived from them may be built and its
  code committed, the STEP itself stays fetched, not committed.

## Approaches

1. **The photo's gear pair, pivoting jaws (chosen, my call).** Jaw A stays on the servo horn; jaw B turns on a pin in
   the gripper body; a 1:1 pair of gear sectors ties them. One new pin, two gear sectors, no other new joints. The
   fingers swing on arcs, as the moving finger does today; the Fin-Ray blades bend round the item, so they don't need
   to stay parallel.
2. **The photo's full linkage: gears plus parallelogram links, pads stay parallel.** Four more pins and two to four
   more links at the wrist, where weight costs the most (anti-goal 3), for a pad angle the Fin-Ray blades make up for
   anyway. Rejected.
3. **A reduction: a pinion on the servo driving jaw A's gear, jaw A driving jaw B.** Keeps today's squeeze (G6) but
   moves jaw A off the servo shaft onto its own pin, adds a part and doubles the backlash. Kept as the fallback if G6's
   grip check fails, which would be the user's decision (it's a non-goal now).

Buying the pictured claw was not taken: it is built for a different servo, and the arm would lose the Fin-Ray fingers.

## Design

### G1. The mechanism **(my call)**

- Jaw A turns on the servo shaft, exactly where today's moving jaw does: the `gripper` joint, its zero and its axis
  unchanged.
- Jaw B turns on a pin parallel to it, at the same height (z −23.4), 2R along −x from the shaft.
- A 1:1 pair of spur-gear sectors (pitch radius R each), printed in one piece with the jaws, makes jaw B turn by the
  same angle the other way. The two jaws are mirror images about the plane x = 20.2 − R at every gripper angle.

### G2. Where the jaws meet **(my call)**

- **R = 20.2 mm**, so the mirror plane is the wrist's twist axis (x = 0) and jaw B's pin is at (−20.2, ·, −23.4), in
  the housing's end past the servo (which ends at x −15.0).
- If the pin, its bosses and jaw B's hub can't clear the servo and the housing's Ø10 bore there, R grows by 0.5 mm
  steps until they do. The mirror plane's offset from the twist axis is reported.
- The gears' module and face width: the smallest of module 1.0, 1.25, 1.5, 2.0 (and face width, 6 mm up in 1 mm steps,
  inside the housing's width) that passes G6's tooth check. Involute teeth, 20° pressure angle, generated in our own
  code (no new dependency). Each sector covers the jaws' whole travel plus two teeth at each end.

### G3. The palm **(my call)**

The gripper body becomes our part, `palm`, built from the official `Wrist_Roll_Follower_SO101.step`:

- keep its wrist-horn seat and servo pocket as they are, so the wrist interface and the servo's pose don't change;
- cut its finger away (at the plane where the Fin-Ray fixed jaw ends, z −48.4; the builder measures the cut that
  keeps the servo pocket whole);
- add jaw B's pin bosses (an M3 bolt is the pin; G4) and, for the camera, two M3 bosses on the camera's side (see
  "The wrist camera" below).

PETG, the standard print class. It is built at build time from the fetched STEP; without the STEP it is its collision
box only, as the stock parts are today.

### G4. The jaws **(my call)**

- Two PETG parts, mirror images except at their hubs, standard print class.
- **Jaw A's hub** copies the official moving jaw's (`Moving_Jaw_SO101.step`) horn seat, horn screws and back pivot, so
  it fits today's servo and horn.
- **Jaw B's hub** turns on an M3 bolt through the palm's two bosses, held by a nyloc nut: a 3.2 mm bore, washers each
  side. The bolt's length comes from the stack (`cad.fasteners.screw_length`).
- **The blades:** each jaw holds two blades exactly as today's moving jaw does: two M3×20 per blade, the blade in a
  slot between an outer ear and the centre rib. The slot and hole sizes come from the measured blade
  (`finray_fit.plate_holes`, and the widths `finray_fit.slots` measures today), so the blades fit unchanged. The blades
  face each other with their ridged edges, tips down (the designer's photo, as today).
- The fingers sit at today's height: each blade's tip as far below the hinge line as today's moving blades' tips.

### G5. Range and opening

- The gripper joint's range is measured as `finray_fit.gripper_range_deg` measures it now: the closed end where the
  two fingers' blades first touch (rounded into the clear side, 0.1°), the open end 100° or the first contact of either
  jaw with the palm, whichever is first. It replaces `FINRAY_GRIPPER_RANGE_DEG`.
- `PICK_OPEN` is re-measured by `pick_open_deg`'s rule (spec F8, rulings R24, R26, R27) with both fingers moving.

### G6. Grip and teeth (hard)

With 1:1 gears the servo's torque is shared, so each finger squeezes with half the force today's moving finger has at
the same lever. Two checks, each a checks row:

- **Hold:** at the gripper's torque cap in the sim (its actuator's force limit), the squeeze on the item, from the
  blades' contact points to the hinges, holds the 150 g item by friction with a margin of at least 2. The friction is
  the sim's item contact friction.
- **Teeth:** the gear teeth's Lewis bending stress, with jaw B's share of the servo's stall torque
  (`hexapod.config.arm_servos`'s gripper servo) on the mesh, is within `PETG_YIELD_MPA` (the teeth print flat: in-layer,
  the same rule as the arm's other printed stresses).

If the hold fails, stop and report: the fixes (approach 3, or a stronger gripper servo) are the user's decision.

### G7. Masses (target, reported)

- Each part's mass at its print class (`cad.part.printed_density`), the M3 bolt, nut and washers, the blades and their
  screws: in the BOM and the mass report.
- **Target: no heavier than the 114.6 g it replaces.** If it is heavier, the decisions doc gives the number; it is not
  a stop. Fin-Ray Task 8's stow search under D5 is the hard gate for the weight.

### G8. Tool point and the pick

- **The tool point** moves onto the mirror plane, midway across the blades, `FINRAY_GRIP_DEPTH` back from the fingertips:
  re-measured by spec F4's rule (`tip_clearance_mm`: the lower fingertip clears the ground by `ARM_TIP_CLEAR` at every
  pick pose).
- **A held item's centre is at the tool point.** `GRASP_OFFSET` becomes 0, and `grasp_ik` aims the tool point at the
  item's centre; the jaws close on it from both sides.
- The scripted pick in the sim is the acceptance test, as in spec F8: every step touches only the item, and the floor
  only with the fingers; the gripper stays within its range; the weld holds.

### G9. The sim and the URDF

- `cad.so101.links()`:
  - the `gripper` link carries the palm, in place of the Fin-Ray fixed jaw;
  - the moving-jaw link carries jaw A and its two blades;
  - a new link `jaw_b`, a child of `gripper`, carries jaw B and its two blades, on a hinge at the pin.
- The `jaw_b` joint follows the gripper joint: in MuJoCo, a joint equality (its angle = −gripper with the axes as
  built); in the URDF, `<mimic joint="gripper" multiplier="-1"/>` (or +1 if its axis is built reversed).
- The links' inertials are measured from their parts (as `FINRAY_INERTIALS` is), in SI.
- `ARM_COLLISION`: boxes refit for the palm and both fingers by `fit_collision`'s method, each with a cover test.
- Every consumer of `so101.links()` that poses links from joint angles (`link_solids`, the stow screens, the lidar
  shadow, collision fitting) poses `jaw_b` from the gripper angle.
- Fresh clone (no fetched STEPs, or no blade STL): collision boxes only, and the skip reasons say what to run, as today.

### G10. Checks and docs

- Checks rows: G6's hold and teeth (hard), G5's range, G7's mass against the 114.6 g (reported).
- BOM: the palm, jaw A and jaw B (printed), the M3 pin bolt, nut and washers, the 4 blades and 8 × M3×20 (as today).
  The Fin-Ray fixed and moving jaws leave the BOM.
- README's arm section: how the gripper works and what to print.
- The decisions doc lists every "my call" above.

## The wrist camera (changes to its design)

Both jaws swing in the same x–z band the moving jaw covers today (|y| ≤ 24.1). So a camera on the gripper's +y face,
raised toward the wrist with its inner face 65 mm off the roll axis (the camera spec's C2, amended 2026-12-05; 55 mm
until ruling P17), stays out of both jaws' way. Changes to `2026-12-03-arm-wrist-camera-design.md`:

- **C2 (amended 2026-12-05, the SO-101-style raised mount):**
  - the camera sits on the gripper's +y face, away from the gear band, raised toward the wrist (the package's top at
    the wrist-flex axis's height);
  - its two depth imagers are centred on the mirror plane, so the RGB lens is 11 mm off it;
  - it is tilted down toward the fingertips by a measured angle, 0–30°;
  - the bracket is raised on a web to the palm's two M3 bosses on its +y face. The attachment list (the +y wall's
    holes, the plate bolts, a clamp) goes, because the palm is our part now.
- **C3 (amended 2026-12-05):** both jaws are moving jaws.
  - Wherever the fingers are apart, they hide at most ¼ of the colour lens's rays to the gap.
  - For each pick, at the angles where its item fits, they hide at most ¼ of the colour lens's rays to the item.
  - At the grip, the two fingers together block at most ¼ of the item rays.
  - The depth imagers' hidden shares are reported, not pass/fail.
  - With both jaws fully open, neither finger, the palm nor the wrist shows in the colour lens's frame (M8, ruling
    P17, the user's). The depth imagers' frame shares are reported.
- **C5:** the ≥ 3 mm clearance at every degree holds for both jaws.
- The non-goal "changing the Fin-Ray parts" no longer holds: this spec replaces the jaws; the blades stay unchanged.

## Order of work on `arm-finray`

1. This gripper (its plan: tasks G1…), after Fin-Ray Task 7.
2. The camera (its plan, revised for the palm).
3. Fin-Ray Task 8 (stow, pick and torques re-measured with this gripper and the camera), Task 9 (BOM and docs), Task 10
   (rebase), then the whole-branch review.

## Left to the builder

- The palm's cut plane and the bosses' shapes, within G3's rules.
- The jaws' outlines between the hub and the blade slots: as light as the hold and teeth checks allow.
- Gear backlash (a 0.1–0.2 mm tooth thinning for printing) and the sectors' exact arcs.
- Whether jaw B's hinge axis is built along +y or −y, and so the coupling's sign.
