# Closed-box body: decisions made while building

Date: 2026-12-04. Branch: `feat/body-closed-box`. Companion to the design
(`2026-12-02-body-closed-box-design.md`) and the plan (`../plans/2026-12-02-body-closed-box.md`).

This page lists every call made while the closed-box body was built: first the user's own decisions, then each
ruling made along the way. Each ruling gives what was decided, why, and what it costs if it was wrong.

The ruling labels are **BR1** to **BR47** ("body ruling"), numbered as in the build log
(`.superpowers/sdd/2026-12-02-body-closed-box/progress.md`, not in git; BR46 is from the fan removal's,
`../plans/2026-12-04-hip-fan-removal.md`, and BR47 from the leg redesign's merge, R66). The code, the tests and `cad/README.md`
cite them by these labels. They are not the R-numbers of `2026-11-26-hexapod-cad-decisions.md` (R21, R28, R42 and
so on, which the code still cites for the yaw stack, the nut slots and the rest), nor the R-A labels of
`2026-12-02-so101-arm-decisions.md`.

The build's figures (the twist, the hips, the arm pad, the battery floor, the peak stress and the structure's mass)
are in `cad/README.md`, under Strength and stiffness. They are not copied here, so they can't go stale here.

---

## 1. The user's decisions

- **2026-12-02, the approved design.** The user approved the spec with four choices of their own:
  - a closed box: continuous walls between the plates, not a new pattern of holes;
  - approach A: a closed box ahead of the battery bay and two closed side boxes beside it, the deck unchanged, with
    bolt points on the bay walls so a later deck can close the rear (approach B);
  - the fuse reached through a screwed access panel in the floor;
  - slimmer hip lobes, trimmed to the coxa leads' loops (option A).
  The user also saw the plan's two calls on the fuse (BR4) at hand-off and chose to go ahead.
- **2026-12-04, twist over mass.** The twist goal (3 × today's body) and the mass goal (15 % lighter) could not both be
  met. The user chose "trim walls for weight": keep the side boxes and keep the twist at 3 × or more. The wall search
  followed (BR39). The structure-mass row stays a reported row and reads FAIL; its text names this decision.
- **2026-12-04, Polymaker ASA.** The body (every printed torso part) prints in Polymaker ASA. The legs and the arm
  base stay PETG, and the feet TPU (BR40).
- **2026-12-04, the outline kept as built, twice.**
  - Asked about the sharp inside corner between the front tab and the LF lobe, the user was shown two options: round
    every corner, or a full organic restyle. They chose neither: "just continue with what we have."
  - Asked about the notches in the lobes, the user was shown three ways to round them (A, B, C). They chose "Keep as
    is".
- **2026-12-04, the tie rule (BR28) kept.** The user was shown the twist under both tie rules: 3.63 × with strict
  ties (about 3.33 × from the geometry alone, the rest ASA's stiffer modulus) and 2.78 × with slack ties on every
  wall. They chose "Keep current rule": the 3 × goal is judged on strict ties.
- **2026-12-04, no fan over the coxa leads' loops.** Asked about rectangular hips, then about removing the fan, the
  user was shown both (a rectangle holding all of the lobe ~+20 g; one no leg touches ~−9 g with 43 % of each loop
  uncovered; no fan ~−35 g with 85 % uncovered and a pinch risk under the bracket's arms) and a reroute of the lead
  through the hip pivot (recommended). They chose: "lets remove the loop fan and we'll zip tie the cable to the
  hexapod instead". Design: `2026-12-04-hip-fan-removal-design.md`; BR46.

---

## 2. Rulings

### The shell model (Tasks 1-3)

- **BR1:** the FE solution gains `reactions()`, a 6-vector per held node. Task 1's test needs the reactions, and the
  plan's interfaces gave none. If wrong: one small public method.
- **BR2:** `cad.body_stiffness` gains `grids(mesh)`, the sampled plate and wall grids, cached. The tests and later
  tasks need them. If wrong: one accessor.
- **BR3:** the battery leads' pass through the top plate (`BATT_LEAD_PASS`) is a fixed position inside the main box,
  clear of the walls, posts, pad and the fuse at both x 37 and x 42. Task 8's fuse move must not move it. If wrong:
  the pass is placed again.
- **BR4:** the fuse moves to x 42 and its panel laps under the floor, as the plan says, not the spec's flush rebate.
  The spec's flush rebate and the fuse's old place can't both hold, and the user saw both calls before going ahead. If
  wrong: a panel redesign.
- **BR5:** every window keeps its corners rounded after clipping, and the test finds no corner where two straight
  edges meet. The spec asks for filleted corners, r 3 or more. If wrong: a little less window area.
- **BR6:** every task that changes `params.py` rebuilds and commits `cad/out/mass_properties.json`. Every hard check
  must pass after each task, and the file's hash check is one. If wrong: one extra file in each commit.
- **BR7:** Task 1's unrun full suite was settled by Task 2's full run, and no tracked file embeds the params hash, so
  the BOM had no gap. Running the suite while Task 2 edited the same checkout would have raced. If wrong: a bisect
  between Tasks 1 and 2.
- **BR8:** the plate grids sit on a lattice anchored in body coordinates, so the old and new bodies sample on the same
  cells, and the mesh stays 4 mm. The convergence test checks a change's ratio at the mesh and at 0.75 of it (within
  5 %), and the absolute twist within 15 %. The goals are ratios against a baseline from the same model, so a fixed
  lattice cancels the cells' alignment error; the verdicts don't need absolute convergence. If wrong: a re-measured
  baseline and a redone test.
- **BR9:** the arm pad's tilt is the size of its turn about any horizontal axis, unsigned, and its figure is that
  tilt per N·m of horizontal moment. The spec's tilt is unsigned, and a signed one goes negative when the force
  outweighs a small moment (the stowed pose). If wrong: a re-measured baseline.
- **BR10:** the test of the plate's thickness at each hip axis takes the median of the 3 × 3 cells round it, as the
  axis cell lies in the axle's hole. If wrong: nothing (test only).
- **BR11:** a cell under a wall's footprint takes the smaller of its sampled and its nominal thickness. Nominal alone
  would invent plate where a footprint crosses a cut or a bolt hole. If wrong: a re-measured baseline.
- **BR12** (amends BR8): the sampling rays are nudged toward the centre line, not toward +y, so mirror-image edges
  read alike (the arm pad's two edges read 4 and 8 mm before). If wrong: a re-measured baseline.
- **BR13:** the wall-footprint cap covers the wall's own width only, not the band sampled round it. The cap stops a
  wall's material counting twice; capped wider, it erased the arm pad's thickening. If wrong: a re-measured baseline.
- **BR14:** the arm pad's pick pose is a hard row; the stowed pose would have stayed hard only if it held within 15 %
  between the two meshes. It moved 63 %, so it is a reported row. The pick pose carries the pad's load (2.19 N·m
  against 0.061), and the stowed tilt is mostly mesh noise. If wrong: one goal row demoted.

### The walls and their bolts (Tasks 5-6)

- **BR15:** an arch's top is in the body frame: the highest lead or pad it passes over plus `BODY_ARCH_CLEAR`, and the
  test computes it so. The spec's "z 1.4" was the deck lead's 1.45 cut short. If wrong: a test edit.
- **BR16:** foot bosses, not full-height columns: each `BODY_WALL_BOSS` in plan and `BODY_WALL_BOSS_H` tall (the
  side-loaded nut slot's height), with a 45° shoulder above for printing; the deck and spare bosses hang under the top
  plate. The spec puts the bosses at the wall's foot, and columns would cost about 57 g and block a lead's plug. If
  wrong: a change of boss shape.
- **BR17:** at W3's two ends (then the W1/W3 corners) a smaller boss, `BODY_WALL_BOSS_MIN`, the nut slot's least, bolts
  the corner; W3's +y stretch from the floor's XT60 opening to its first boss is the one exception to the 50 mm
  bolt pitch (the IMU stands ahead of it, the rail behind). No unbolted edge may close a cell, and the other options
  left the corners unbolted or changed the approved spec. If wrong: a second boss size, and a stretch of about 28 mm
  the model bonds while only its far end is bolted (the README's model limits say so).
- **BR18:** a boss sits flush with one wall face where a centred one would meet the outline, a part or a keep-out; a
  junction boss counts for each wall it straddles; the deck bolts stay at the deck posts. The spec lets the builder
  move things within its rules. If wrong: bosses placed again.
- **BR19:** the tight plan gaps stand: W3's end bosses 0.1 mm from the middle deck leads' keep-outs, W4 0.25 mm from
  the rear legs' servo pads, W5 and W6 0.42 mm from the corner legs' pads. The keep-outs already hold the leads'
  envelope, and the top plate lowers straight down, so these are lowering gaps, not sliding fits. The lowering test
  is the gate, and the README's Body steps say to lower the plate square and file any rub. If wrong: a wall face
  filed, or a boss or arch moved.
- **BR20:** the test's "reaches the bottom plate" probe is for foot bolts; the deck and spare bosses stand under the
  top plate and are probed there. They passed the old probe only because they share a place with a foot boss. If
  wrong: a test edit.
- **BR21:** each wall nut's channel runs across its wall and opens on its boss's free side, so the nut goes in from
  open space. If wrong: a slot cut again.
- **BR22:** `BODY_WALL_BOSS` is 12 × 12 (the nut slot's 11.32 plus print tolerance), every channel runs across its
  wall on the free side, and a flush bolt sits 4.5 mm off its wall's line (amends BR18's 3.5). W3's ends keep the
  smaller boss with the channel along W3, and W4's bolts move clear of the rear servos, leads and idler arms. A
  channel along the wall would cut the wall at every mid-wall boss. If wrong: about 6 g.
- **BR23:** the side boxes' end walls (W7) move out to x ±(25..28), and one centred boss at each W5/W6 corner bolts
  both walls. The corner bolts sat under the middle legs' idler arms; the other way out bent the end-bolt rule and
  added four bolts. If wrong: a slightly smaller side-box cell.
- **BR24:** the deck's nut sits wholly in the boss under the top plate, its channel opening outboard under the plate's
  edge, and the deck screws become M3 × 40. One slot design serves both kinds of top boss, the plate stays full
  thickness under the deck post, and the nut goes in from outside the closed box; the old slot couldn't take its nut.
  If wrong: four longer screws and a `deck.py` edit.
- **BR25:** the lowering test clips the deck leads' keep-outs at the top plate's top face, so their runs through the
  plate stay checked; only the runs above it are laid after the plate. If wrong: a test edit.

### The lattice, the fuse panel and the windows (Tasks 7-9)

- **BR26:** Task 7 lattices every wall and judges each wall family's lattice on the hips, pad and floor rows only,
  recording each family's twist and grams. The twist row already read FAIL on windows Task 9 replaced, and Task 9's
  search needed the numbers. If wrong: about 7 extra model runs.
- **BR27:** a window search that starts under 3 × twist turns lattice families off first, the worst grams per N·m/deg
  first. The plan's search order had no other way back over 3 ×. If wrong: a longer search. (BR38 replaced the step
  with an error.)
- **BR28:** the shell model keeps strict ties: a wall node ties to a plate only where it lies over plate material, and
  slack only as a fallback for a wall with no such node. The baselines stand, and the twist under slack ties on every
  wall is reported beside it (the README's model limits give both ratios). Re-tying would re-baseline the approved
  goal on another joint assumption, and neither rule is clearly nearer the truth: the old spacers were bolted
  columns, and the new walls are printed with the top plate and bolted at their feet. If wrong: the twist verdict
  may flatter the box by up to about 30 %. The user kept the rule on 2026-12-04 (section 1).
- **BR29:** the lattice keeps cell 20, strut 3, rim 6 and keep 3, and its test asks for more than 2.5 % of body_top's
  volume: the plan's 15 % was out of reach, as one row of diamonds removes at most about 12 %. The lattice is the
  body's cheapest twist per gram, so it stays though small. If wrong: 4.9 g, and a feature that could have gone.
  (BR41 lowered the floor.)
- **BR30:** the fuse's place rounds up to the whole mm, x 42, so the brief's figure and the position test both hold,
  and BR3's pass was checked there. If wrong: 0.4 mm of fuse travel.
- **BR31:** the fuse's opening has a notch mid-length in each long side; the panel's plug fills them with tabs, each
  with a tie slot, and the strap runs in a channel across the panel's underside. A slot pair beside the fuse can't
  fit in a 0.3 mm gap, and a strap outside the opening would pin the panel to the floor. If wrong: two notches in the
  floor's edge.
- **BR32:** the panel has four bolts, on its long sides only, with a 12 mm lip there; the rear lip stops at the XT60's
  opening and the front clears W2's bolt head and the arm pad. A uniform lip would cover the XT60's opening and the
  arm pad. If wrong: a lip that isn't uniform.
- **BR33:** Task 8 could land as two commits, the geometry and then the panel's FE grid, reviewed as one range, with a
  tested state committed before any forced hand-back. It was a matter of time. If wrong: nothing in the design.
- **BR34:** Task 9 landed in two parts: (a) the geometry with no window zones, then (b) the window search and its kept
  zones. The search alone is 8 to 15 model runs, too many to fit in an hour with the geometry. If wrong: one more
  review.
- **BR35:** the mesh convergence test's stiffening change is the thinned floor filled back to full thickness, which
  both of Task 9's parts have. Part (a) had no windows to fill. If wrong: a test rewrite.
- **BR36:** `hip_core()` returns a tuple of faces and `window_zones()` a dict of face lists (pieces that don't touch
  can't be one face), and the floor stays full thickness under the arm pad's footprint, which the hard arm-pad check
  needs. If wrong: a change to the plan's interfaces.
- **BR37:** the windows keep `MIN_WALL` off every fixing, wall and keep-out (a hip's keep zone carries its own); the
  rim rule is the plate's edge and the web rule the rib between windows (`BODY_BOTTOM_RIM` on the bottom plate,
  `BODY_TOP_WEB` on the top); the grid's pitch is picked by geometry first (75 mm opened the most); and each search
  line prints the twist. The spec says so, and the plan's 6-8 mm margins round everything left at most about 18 g to
  win. If wrong: windows 3 mm from walls and bosses (the stress row and the hard checks gate them), and the search run
  again with the plan's margins.
- **BR38:** the window search raises an error, naming BR27, when it starts under 3 ×, rather than turning the lattice
  off. Turning the lattice off only adds mass (4.9 g for 0.63 N·m/deg), and under 3 × the spec's stop rule hands the
  trade to the user anyway. If wrong: a lattice step done by hand.

### The trade, the material and the finish (Tasks 9c-10)

- **BR39:** the user's choice of twist over mass sets the rest: the wall search (Task 9c) trims walls outside the side
  boxes, keeping a cut only if every stiffness row still passes; then the four stiffness rows become hard and the
  structure's mass stays a reported row that names the decision. The mass goal is out of reach in this design, and a
  hard mass row would fail every build. If wrong: one row's hard flag.
- **BR40:** every printed torso part prints in `BODY_MATERIAL`, "ASA", with Polymaker's figures (`ASA_DENSITY`,
  `ASA_E` from the Z direction, `ASA_STRENGTH_MPA`, and a typical `ASA_NU`). The shell model, the peak-stress row and
  the masses follow it, while the baselines stay today's PETG body. It is the user's decision, and the goals are
  measured against the body the robot has today. If wrong: `PETG_E` (1800 MPa) has no source, so the twist ratio
  across the two materials is only as good as that figure.
- **BR41** (amends BR29): the lattice test's floor is 2 % of body_top. The trimmed walls hold 9 openings, not 11 (2.47 %
  measured), and the exact-volume check beside it is the stronger one. If wrong: a looser floor.
- **BR42:** commit 2194054 keeps its trailer, which names the model that wrote it; history isn't rewritten for it. If
  wrong: one trailer worded unlike the plan's.
- **BR43:** main's arm work (13 commits: the STS3250 shoulder lift, crush ribs, rotor inertia) comes in by one merge,
  not a rebase. Main's commits touch the READMEs, the checks and the params, like nearly every branch commit, so a
  rebase would meet the conflicts 17 times; and the READMEs' hand-copied build figures can only be fixed after it. If
  wrong: a merge commit in the branch's history.
- **BR44:** the final fix wave also takes the final review's four small fixes (a NaN case reads as softer; a skipped
  arm-pad row is reported, not hard; the fuse panel in `python -m cad.body`; the README's note that its figures need
  the vendor STEP) and its note that ASA's shrink makes a rub at the rear pads likely. Each is a few lines, and the
  first two close the two ways a hard row could pass without a real measurement. If wrong: a slightly larger diff.
- **BR45:** the README's fresh-clone figures (410.3 g, 29.06 N·m/deg) stand as the final review measured them on an
  export of 2194054, without measuring them again after the merge. Nothing since changes the body's geometry or its
  model's numbers: the merge brought arm changes only, and the fixes touch NaN handling, the skipped pad row, docs
  and colours. If wrong: a fresh-clone figure off in its last digit.

### The fan removal (2026-12-04)

- **BR46:** each lobe keeps a tab round the coxa lead's body-side tie (both slots' rectangle grown by
  `BODY_TIE_TAB_WALL`, `MIN_WALL` + 1), so the plates come out 249 × 246.5 mm, not the design's estimated 224:
  every hip has the same bracket, so the tie is on the same side of each leg, and at LR and RF that side faces
  straight out. Kept, because the tie is the lead's strain relief: without it the servo's plug takes every tug.
  If wrong: the user wanted the 224 mm width, and the body-side tie goes.
  The README's fresh-clone figures were measured again for it (BR45's stand no longer): 380.6 g and
  29.04 N·m/deg, in a checkout of the branch without `cad/vendor/STS3215_03a.step`.

### The leg redesign's merge (2026-12-05)

- **BR47:** the top plate carries the leg redesign's coxa servo cradles (two cheeks hanging free at each hip, 3.0 g
  of ASA; no wall stands within 24.2 mm of a hip axis to take their place), and the README's body and fresh-clone
  figures (383.5 g, 29.05 N·m/deg) were measured again with them, the fresh-clone pair in one process with
  `vendor_parts.VENDOR_DIR` pointed at an empty folder (not in a separate checkout, as BR46's were): R66 in
  `2026-11-26-hexapod-cad-decisions.md` (section 7.16) gives why and the cost if wrong.

### The plug windows' tabs (2026-12-04, built 2026-12-05)

- **BR48:** each hip lobe keeps a tab round the coxa plug window, the window grown by `BODY_PLUG_WINDOW_WALL`
  (= `BODY_BOTTOM_RIM`, 6 mm), square like the tie tab. With the collar alone the corner hips' windows met the plates'
  edge, and the lobe holding the coxa idler axle hung on one side of the window (LF and RR on 1.2 mm); the user saw it
  in the slicer and chose the fix from a sketch (`2026-12-04-plug-window-tab-design.md`). 516 mm² more outline, the
  plates still 249 × 246.5 mm; the build reads 389.8 g of structure and 29.16 N·m/deg (3.64 x), and the fresh-clone
  pair 387.5 g and 29.13 N·m/deg, measured as BR47's were. A new hard row ("walls: body_bottom plug windows")
  holds the wall, since "walls: plate holes to the edge" sees closed holes only. If wrong: a few grams the corner lobes
  didn't need; the shell model still can't say how much load the lobe carries (its hip is one rigid body).
