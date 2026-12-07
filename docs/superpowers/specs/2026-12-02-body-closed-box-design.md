# Body as a closed box — Design

Status: written 2026-12-02 from the user's request and four choices they made in the conversation.
Choices marked **(the user's)** are theirs. Choices marked **(my call)** are mine; they can be
reversed, and each says what it costs to switch.

## Intent

The user asked for a redesign of the body so that it is "sturdy and firm" while carrying no
unnecessary weight. They want proper structural engineering, not just bigger holes.

Today the body is two flat PETG plates joined at only the six coxa servos and six short spacer walls.
Because so little joins them, the plates act as two separate thin sheets rather than as one 43 mm
deep box. That makes the body soft in twist, and with three feet down at a time the body twists on
every step. The rear is the weakest part: the top plate is cut away over the battery bay. Nothing
measures the body's stiffness today. The existing check (`cad/stiffness.py`) covers only the femur
and tibia.

The redesign turns the plates into a **stressed-skin box**. Walls between the plates become shear webs
and the plates become its skins. The box's stiffness is then traded for weight where the
analysis shows margin.

**The user's choices:**
1. **A closed box** **(the user's)**: continuous walls between the plates, not just a new pattern of
   holes in the two plates.
2. **Approach A** **(the user's)**: a closed box ahead of the battery bay and two closed side boxes beside
   it. The deck is not changed. The tops of the bay's side walls get bolt points so the deck can
   close the rear later (approach B) if the new stiffness check shows the rear is still the weak spot.
3. **The fuse is reached through a screwed access panel** in the floor **(the user's)**, rather than an open
   floor under it or taking the body apart (§4a).
4. **Slimmer hip lobes, trimmed to the coxa leads' loops (option A)** **(the user's)**. Each plate's
   round nose at a hip is cut back to a small collar round the yaw joint plus the fan where the coxa
   lead's slack loop lies (§4). Option B is a follow-up for the leg redesign: collars only, with the lead's
   slack carried on the bracket (Non-goals). The options are compared in
   [`2026-12-02-body-hip-lobe-options.png`](2026-12-02-body-hip-lobe-options.png).

## What the current body is (measured 2026-12-02)

- **Structure mass: 407.6 g.** Bottom plate 210.7 g, top plate 129.7 g, six spacer walls 55.8 g and
  six servo pads 11.4 g, at the mass model's effective densities.
- **Bottom plate:** 7 mm thick (the yaw stack's holder arm, `pitch_stack`) over 76 % of its 55 300 mm²
  outline. Its four lightening windows are 13 300 mm². `BODY_BOTTOM_THIN` (4 mm) never takes effect:
  `body_bottom._thin()` returns exactly the same region as `_windows()`, so the step-up cuts nothing
  that the windows haven't already cut. The hip keep zones alone are 23 600 mm² at 7 mm.
- **Top plate:** 4 mm (`PITCH_PLATE_T`, the yaw stack's holder plate). 42 600 mm² of sheet,
  6 300 mm² of windows, in a rectangular grid.
- **The mass model's effective density:** walls × line width count as solid on every face; the rest is 20 %
  infill (`cad.part.effective_density`). A 7 mm plate is therefore already a sandwich. Per 1000 mm² of plan:
  7 mm weighs 4.36 g, 4 mm 3.56 g, 3 mm 3.31 g. **Thinning saves little; area removed saves a lot.** The
  design leans on that.

## Goals

1. **Stiffer:** the body's twist stiffness (front hips against rear hips, below) is at least **3× today's**.
2. **Never softer anywhere:** each load case of the new body stiffness check (below) is at least as
   stiff as today's body: every hip, the arm pad, the battery floor.
3. **Lighter:** the body structure is at least **15 % lighter than today's 407.6 g**, so ≤ 346 g. The
   structure is the plates, the walls (and whatever replaces the spacers), the servo pads and the fuse panel,
   by the mass model. Aim for 20 %.
4. **A body stiffness check** in the build, which measures goals 1 and 2 and reports the numbers for
   today's body (the baseline) and the new one.
5. **Every existing hard check and test still passes.** The README, BOM, mass file and URDF are
   regenerated.

**Priority when goals collide** **(my call)**: goal 2 is the floor. Goal 1 comes next, then goal 3. If
goals 1 and 3 can't both be met, stop and bring the trade to the user with the numbers: how much
mass each extra unit of stiffness costs. Don't pick one silently.

**Expectation, stated honestly:** the walls cost weight, about 70–100 g by the mass model. The saving
comes from opening up the plates and from the slimmer hip lobes (about 35 g, §4). I expect a structure of
roughly 275–315 g (23–33 % lighter) and 5–10× today's twist stiffness before the skins are windowed. Windowing the skins trades some of that
stiffness back for weight. These are hand estimates (Bredt–Batho for closed cells); the check gives
the real figures.

## Non-goals

- Approach B (the deck closing the rear). The deck, its Jetson, buck, adapter and mast layouts stay as
  they are. The deck's four posts stay where they are (`DECK_POSTS`).
- The coxa servo's output-end cradle and the other servo-retention work (R48). The leg redesign owns them;
  its spec (`2026-12-02-leg-redesign-design.md`, a draft) puts a cradle round each coxa servo's output end
  on the top plate (§7.4 there). Both pieces of work change `body_top`. Whichever lands second rebases onto the
  other: the walls keep clear of the cradle, and the stiffness check includes it.
- Moving the hips, `BODY_FLOOR`, the battery bay, the rail, the latch, the battery's travel, the arm pad's
  position or its 4 × M3 pattern (the arm turntable spec relies on them). The plates stay 249 × 249 overall;
  only the hip lobes are trimmed (§4).
- **Slimming the lobes further (option B: collars of r ≈ 22 only, about 70 g lighter, 249 × 224 overall).**
  B removes the plates over the coxa leads' slack loops, so the slack would have to ride on the bracket
  instead. The bracket belongs to the leg redesign, so B goes to it as a follow-up. Every wall, post and
  bolt point here stands inside the hip rectangle and the front tab, so B can come later without moving any of them.
- A material other than PETG, or bought sheet (carbon, G10).
- FEA of the legs: `cad/stiffness.py` stays beam theory.

## Anti-goals

- **Lighter but softer.** A body that saves grams but is softer in any load case of the check fails,
  even if the build passes.
- **A box only on paper.** The walls must join the skins all round each cell, with no unbolted or
  floating edges standing in for a joint. A wall that stops short of a skin isn't a shear web.
- **Anything that needs supports** to print.
- **Breaking the body's assembly or service:**
  - the yaw joints must still settle the bottom plate on their axles before its bolts are
    tightened (README Body step 11);
  - the battery must still slide out the back;
  - the XT60 must still unplug from below at every rail position;
  - the fuse must be changeable from below without lifting the top plate (§4a);
  - every lead must still lay in.
- **A stiffness check that models a different body** from the CAD. The check reads the built
  parts, not a hand-made copy of them.

## Approaches considered

How to make the closed box:

1. **Walls printed as part of the top plate, bolted up from below into the bottom plate (chosen,**
   **my call).** The top plate prints on its flat top face, so walls hanging from its underside stand up on
   the bed and need no supports. Each wall–top-plate joint is one piece, the stiffest joint possible, with
   one bolted joint per wall at its foot. The six separate spacer walls disappear.
   - *Cost:* the top plate becomes a print about 42 mm tall and several hours longer. It has to be lowered
     over everything inside the body, so cables crossing a wall pass under arches at the wall's foot.
2. **Separate walls slotted into both plates (rejected).** The plates stay flat sheets, but every wall has
   two bolted joints, each with a little give, and about 30 more screws and nuts. Slots also weaken
   both plates.
3. **Walls on the bottom plate (rejected).** Its underside carries the yaw stacks' bosses, so it couldn't
   print flat without supports.

Where the box runs: **A (the user's)**. A box ahead of the bay and side boxes beside it; the deck is
unchanged. B, the deck as the bay's lid, is the later option.

## The design

The concept plan is in [`2026-12-02-body-closed-box-concept.png`](2026-12-02-body-closed-box-concept.png),
drawn against the real interior on the trimmed outline (today's outline dotted). All coordinates are body frame (x forward, y left, mm). They are the concept;
the builder may move a wall to make it fit and pass the checks, within the rules in each section.

### 1. The cells (concept layout)

The left half is described here; the right half mirrors it in y, except where a part or lead is not
mirrored (see §3). The walls are 3 mm (`MIN_WALL`) and stand from the bottom plate's top face
(z −4.85) to the top plate's underside (z 33.15).

| Wall | Where (concept) | What it is |
|---|---|---|
| W1 | y ±48..51, x −12 .. 68 | the main box's sides, inboard of the middle and front servo pads |
| W2 | jog at x 65..68 out to y ±36.5..39.5, nose sides along the front tab's edges to x 118, front wall x 115..118 | the box's nose round the arm pad: it replaces the pad's two spacer ribs, and its walls flange the tab's free edges |
| W3 | x −12 .. −9, y −51 .. 51, with a full-height **door** at y −33 .. −5 | the main box's rear diaphragm, where the top plate's bay cut begins. The door passes the XT60 pair and the fingers that unplug it (`XT60_FINGER`) as the pair travels with the pack |
| W4 | y ±56..59, x −90 .. −16 | the bay walls: inner faces on the bay's edge (`BATT_W / 2 + BATT_CLEAR`), flanging the top plate's cut edge. They run from the rear hips' line, where the trimmed outline still carries them (today's lobes carried them back to x −111), to the middle servo pads |
| W5 | y ±79..82, x −50.2 .. −18.5 | the rear side boxes' outer walls, from the rear servo (`SERVO_CLEAR` off its pad) to W7 |
| W6 | y ±79..82, x 18.5 .. 50.2 | the front side boxes' outer walls, from W7 to the front servo |
| W7 | x ±18.5..21.5: from W1 to W6 ahead of the middle hips (y ±51..79), from W4 to W5 behind them (y ±59..79) | the side boxes' end walls at the middle hips, clear of the middle servos and of their coxa leads |

This gives:
- **Ahead of the middle hips:** a three-cell section, the main box (W1–W1) and a side box each side
  (W1–W6, closed at its rear end by W7), spanning y ±82.
- **At the middle hips:** the main box alone. The middle servo and its coxa lead sit outboard of it,
  between the two W7s, outside every cell. The coxa lead is laid in from outside after the top plate is on,
  as today (README Body step 10, R28: a lead never passes a closed hole).
- **Beside the bay:** two side boxes (W4–W5, closed at the front by W7), joined by the open bay floor.
- **The main box's floor is open where the XT60 unplugs** (`xt60_reach_hits`: fingers from below either
  side of the socket over its travel, about x −35 .. 15, y −33 .. −5). Between W3 and x ≈ 15 the main box
  is therefore an open section, not a closed cell. The requirement stands, and the check models the opening.

The coxa servos are the **hip nodes**. Each is screwed to both plates at its far end, and the side boxes'
outer ends stop at the corner servos. The check's hip load cases (§5) show whether a hip needs more; the
builder may add short walls at a hip if one does (rules in §2), such as end walls at the corner servos with
arches over the body leads, which are laid before the top plate.

The deck's posts stand at (±42, ±80), over W5 and W6. Each post's M3 goes into a nut slot in a boss in the
wall, instead of today's separate boss under the top plate (`DECK_NUT_BOSS`). The deck's load goes straight
into a web.

### 2. The walls

- **Part of the top plate** (`body_top`), printed with it. The top plate still prints on its top face, which
  stays flat (the brackets' horn arms sweep 1 mm over it).
- **Fixed to the bottom plate by M3 bolts from below,** through clearance holes, heads counterbored
  flush in the bottom plate's underside (nothing below `BODY_FLOOR`), into side-loaded nut slots in bosses at
  the wall's foot (R21, with R24's 2.1 mm faces). Like today's spacer columns, there are no threads in
  plastic. Bolt points go at each wall's ends and junctions and no more than about 50 mm apart along a wall.
  The nuts go into their slots with the top plate upside down on the bench, taped like the arm pad's.
- **No keys or grooves** between wall feet and the bottom plate **(my call)**. The bottom plate must stay
  free to settle on the six coxa axles before its bolts are tightened (README Body step 11). The bolts'
  clearance holes give it that float, as the spacer bolts do today. Tightened, the joint carries the
  box's shear by friction; the shear flow is a few N per mm.
- **Lattice webs (my call):** away from bosses, ends, junctions and arches, each wall is a ±45° lattice:
  diamond-shaped openings between solid strips along its top and foot. Shear in a web is tension and
  compression at ±45°, so 45° struts carry it with the least material (Michell). Diamond openings also have
  45° roofs, so they print without supports (`PRINT_OVERHANG_DEG`). Their size and the strips' widths are left
  to the builder and the check: solid walls are the fallback where the check shows the lattice costs too much.
- **Arches at the foot** where a lead lies on the floor across a wall's line. Only leads laid before the
  top plate goes on may pass under an arch: the body leads (README Body step 4). The top plate is lowered over
  them, so an arch only has to clear the lead, not its plug. A lead laid after the top plate (the coxa leads,
  step 10) must not cross a wall at all (R28).
  - The concept layout needs two kinds: W1 over each middle leg's body lead (x −2.1..2.1, up to z 1.4), and
    W4 over the rear servo pads' corners (x −67.3..−64.0, up to z 0.2).
  - Arch roofs follow the print rules: 45° sides or a short bridge.
- **Short walls at a hip** (for the builder, if the hip cases call for them): allowed between the plates
  where they clear the servo by `SERVO_CLEAR`. They must stay outside every keep-out: the coxa lead's slack loop
  (`COXA_LOOP_R` × `COXA_LOOP_DEG`), the plug windows and the leads. Each is part of the top plate and
  bolted like the others.
- **Bolt points for approach B:** three or more bosses along each W4 (the bay walls), with a clearance hole
  up through the top plate and a nut slot in the wall, so a later deck can bolt down onto the top plate over them.
  - The top plate stays solid over W4, with no windows or lead openings there.
  - In approach A these bolt points carry no bolts. The BOM lists no nuts for them.

### 3. The interior: what moves, what stays

- **Removed:** the six `body_spacer` walls and their 24 nuts and 24 bolts. Gone with them:
  - the top plate's thickenings over them (`BODY_TOP_SPACER_T`);
  - the bottom plate's spacer counterbores;
  - the deck nut bosses under the top plate (the posts' nuts move into W5 and W6).
- **BNO085 moves 2 mm forward** **(my call)**, to x = 5 (`COMPONENT_POS["bno085"]`). At x −12..−9, W3 then
  clears the IMU by 1.5 mm and the rail's front end (x −12.5) by 0.5 mm. The IMU stays about 14 mm from the
  body centre, well within "near the geometric centre".
  - *To switch:* move W3 instead. The rail's front end is at x −12.5, so W3 then needs an arch over the IMU.
- **Unchanged:** the hips and their keep-outs, the six servo pads, every lead route (`lead_routes`,
  `deck_lead_route`) and riser, the battery, rail, latch and travel, the XT60 and fuse places, the arm pad
  and its nut pockets, the deck and posts.
- **Not mirrored:** each middle leg's coxa lead runs along its servo's flank on the leg's −y side: +x for LM,
  −x for RM. The W7s sit at x ±18.5 on both sides so that either lead stays outside the walls.

### 4. The plates

The skins' job is to carry the box's shear. Holes in a skin cost twist stiffness in proportion, and the
mass model makes area the lever, not thickness (see "What the current body is"). So:

- **The outline: slimmer hip lobes** **(the user's choice A; the details are my calls).** Today each hip has a
  round nose of r = `COXA_SPINE_X − BODY_LEG_CLEAR` (≈ 37.5 mm). Most of it is plate the hip doesn't use.
  In `plate_outline` each nose becomes:
  - a **collar** of r ≈ 22 round the hip axis **(my call)**, which carries the coxa axle's boss and its nut
    slot, the servo's near end with its case-screw pads, and the coxa lead's tie slots;
  - plus the coxa lead's **slack-loop fan**: `COXA_LOOP_DEG` widened each side by `MIN_WALL`'s angle at the
    loop's outer radius (≈ 4.6°), out to today's nose radius and no further, so the outline only shrinks.
    The plates still cover the loop above and below, and nothing of the body enters it, as today. The hub
    slot (top plate) and the axle nut's channel (bottom plate) run along the leg's +x inside the fan, out to
    the edge as today;
  - the new concave corners (fan to collar, collar to the hip rectangle) rounded to r ≥ 5 **(my call)**. The
    rounding is done before the legs' sweep is cut, as today, so none of it enters a leg's sweep;
  - `hip_keep`'s nose follows: the new nose ahead of the hip axis.
- **What the trim does** (measured on the concept outline, plan figure): each plate loses 5 070 mm² (9 %),
  about 35 g over both plates by the mass model. Overall the plates stay 249 × 249, because the fans set the
  corners. Only parts of today's lightening windows lie in the area removed, and the windows are laid out
  again anyway (below). Every hole keeps at least `MIN_WALL` to the new edge:
  - the closest are the corner servos' top case-screw holes, 3.3 mm (today 6.9). The rounding r ≥ 5 there
    is the builder's to grow if the hip cases ask for it;
  - the coxa lead's tie slots stay at 3.9 mm or more (`tie_slot_edge_wall`; the middle legs' drop from 9.7
    to 7.5 mm).
  The bay walls (W4) lose their footing behind x −90, so they now start there (§1).
- **Stiffness of the trim:** the area removed lies outboard of the walls and beside the loops, where
  little shear flows. If a hip case still comes out softer than today because of it, the builder stiffens
  that hip (short walls, §2, or a bigger collar) instead of putting the lobe back. If neither gets there,
  stop and ask.
- **Bottom plate:** 7 mm only where the yaw stack needs it. That means round the coxa axle's boss and its
  nut slot with the slot's channel to the plate's edge, the coxa lead's tie and strap channel, the plug
  window, the lead groove and the case-screw counterbores. Put it in a hip core trimmed from today's
  `hip_keep`, which the builder may shrink.
  - Elsewhere: `BODY_BOTTOM_THIN` (4 mm), stepped up from the underside, with the top face flat. Fix the
    dead `_thin()` so it actually thins.
  - Full thickness pads under the wall bolts' counterbores, the rail's slots and the IMU's nut pockets.
- **Top plate:** 4 mm (`PITCH_PLATE_T`) as today, plus the arm pad's thickening.
- **Windows (lightening by analysis):** triangular (isogrid) windows with filleted corners (r ≥ 3 mm
  **(my call)** against stress concentration), placed by the check:
  - first where little shear flows: the bay floor between and outside the rail's bolt lines (the pack
    rides on the rail), the plates outboard of the walls round the hip noses, and the front tab outside the
    nose cell;
  - then, if the check shows margin, in the box skins themselves;
  - each window inside `MIN_WALL` of every fixing, keep-out, wall and edge. Today's rim and web rules
    (`BODY_BOTTOM_RIM`, `BODY_TOP_WEB`) still apply.
- **Openings the top plate must keep:** the middle legs' lead risers at (0, ±42), now inside the main
  box; the corner legs' openings (`lead_openings`); a pass for the battery leads from the fuse to the kill
  switch and the bucks on the deck, inside the main box near the fuse; and the arm pad's pass-through
  (`ARM_PASS_D`).
- **Openings the bottom plate must keep:** the XT60 finger reach from below (`xt60_reach_hits`) over the
  pair's whole travel, and the plug windows.

### 4a. The fuse access panel **(the user's choice: a panel; the details are my calls)**

The fuse (x 17..57, y about −19, on the floor) ends up inside the closed main box. It is reached through a
panel in the floor under it, a structural one, so the floor's skin stays closed for the box when the
panel is on.

- **A new printed part** (`fuse_panel`, PETG, frame print class) closing an opening in the bottom plate under
  the fuse. The opening is sized to pass the fuse holder (`VENDOR["fuse"]`) and a hand's fingers; the builder sizes
  it, about 50 × 30 mm. Between it and the XT60's finger opening there is at least `BODY_BOTTOM_RIM` of floor.
- **The fuse rides on the panel:** strapped down through a tie-slot pair in it, like the boards on the deck. Taking
  the panel off lowers the fuse out of the body. Its leads need the slack to drop it about 30 mm; the README says so.
  This also gives the fuse the seat it lacks today ("no seat is modelled").
- **A lap joint, flush:** the panel sits in a rebate in the floor's underside, so nothing stands below
  `BODY_FLOOR`. Its edge bears on the rebate's lip all round, so it carries the floor's shear in bearing and not
  only through its bolts.
- **Bolts:** M3 from below through the panel, heads counterbored flush, into nuts in the floor's rim round the
  opening. The floor is full thickness there for the nut pockets. Bolts no more than about 30 mm apart round the
  panel and at least four: the box's shear flow crosses this joint. No threads in plastic.
- **In the stiffness check:** the panel is modelled as its own shell, joined to the floor at its bolts only (my
  call, the cautious case), so its cost shows.
- **README:** a short "Changing the fuse" note with the body on a stand: undo the panel's bolts from below,
  lower the panel with the fuse on it, swap the fuse, refit.

### 5. The body stiffness check (new: `cad/body_stiffness.py`, my call on the name)

A finite-element model of the body built from the CAD parts. It runs for today's body (the baseline,
recorded once) and for the new one.

- **Model** (the method is the builder's choice within these rules):
  - Shells for the plates at their mid-planes and for the walls, sampled from the built solids. Each
    shell's thickness, windows and holes come from the CAD, not from parameters.
  - The coxa servos are rigid blocks tied to the plates at their case screws. Bolted wall feet are bonded.
    Today's spacer walls are modelled the same way as the new walls, so the comparison is fair.
  - The material: `PETG_E`, counting the printed skin only, as `cad/stiffness.py` does (walls ×
    `PRINT_LINE_W` on each face; infill counts for nothing).
- **Validated** in its tests against two closed-form cases, each within 10 %:
  - a plate strip as a cantilever (beam theory);
  - a closed thin-walled rectangular tube in torsion (Bredt).
- **Supports and load paths (my calls):**
  - Supports add no stiffness of their own: the fewest restraints that stop the body moving as a rigid
    body, at hip axes.
  - Each leg's load goes in the way the CAD carries it. The coxa bracket, as rigid as the legs' check takes
    it, ties the coxa servo's output (on the servo's rigid block) to the coxa axle's boss in the bottom plate.
    So the leg's moment reaches the body as a couple between the servo and the bottom plate's hip core,
    and the hip cases see what trimming that core costs.
  - Each case below names its supports.
- **Load cases**, with the legs' check's governing foot force (`stiffness.governing_force`, R41: the
  larger of the brief's 33 N and the worst static foot load with the arm stowed, × `SHOCK_FACTOR`). The
  model is linear, so the hard rows' ratios against the baseline don't depend on the loads' size; the loads
  only set the reported millimetres and stresses.
  1. **Twist:**
     - *Load:* the rear hips held up and down (plus the least in-plane restraint); one front hip pushed up
       and the other down by that force.
     - *Result:* the front hip pair's turn against the rear pair: twist stiffness in N·m per degree. The
       check also reports how much of the twist happens in each part of the body's length (behind the
       middle hips, at them, ahead of them), so the rear's share is the measure of whether approach B is
       needed.
  2. **Each hip:**
     - *Load:* the leg's force and moment at its hip axis (the foot force at the walk and low stances'
       reach). The body is held up and down at the three hips of the other tripod.
     - *Result:* the hip axis's tilt and shift, and the foot movement they cause (tilt × reach + shift).
       That is the body's share of foot deflection, next to `DEFLECTION_MAX`.
  3. **Arm pad:**
     - *Load:* the arm's weight and moment on its base (arm and `arm_base`, from `cad.arm`) with the held
       item (`ARM_ITEM_MASS_G`; the brief's arm holds trash while walking), × `SHOCK_FACTOR`. Two poses:
       stowed, and the pick pose farthest out (`ARM_PICK_X`, `ARM_PICK_Y`). The body is held up and down at
       all six hips.
     - *Result:* the pad's tilt, and the gripper movement it causes.
  4. **Battery floor:**
     - *Load:* the pack's weight × `SHOCK_FACTOR` on the rail's bolt points. The body is held up and down
       at one tripod's hips.
     - *Result:* the floor's deflection.
  5. **Stress:** the peak stress in each case against `PETG_STRENGTH_MPA` (reported), worst at window
     corners and bolt points.
- **Rows in `cad.checks.run_all`:**
  - *Hard:*
    - twist ≥ 3 × baseline (goal 1);
    - every hip, the arm pad and the floor no softer than the baseline (goal 2).
  - *Reported:* each number, its baseline and its ratio; the body's share of foot deflection; peak stress.
  - *Baseline:* measured once from today's body, per unit load. It goes into `params.py` as measured
    constants (named, with the date and the commit, like `LIDAR_SCAN_Z`), so the hard rows have fixed
    limits once the old body is gone. The model's supports and load paths above are fixed before the
    baseline is taken: changing them later means re-measuring the old body from its commit.
- **Run time:** under about two minutes in the build.
- **README:** "Strength and stiffness" says what the body model leaves out, as the legs' section does.

### 6. Print and assembly

- **Top plate:** prints on its top face, walls up, no supports. About 249 × 249 × 42 mm on the P1P's bed.
  - The warping advice stays: brim ≤ 3 mm, enclosure or draft shield. The walls stiffen the sheet
    against curl.
  - Its print time goes up, which the README states.
- **Bottom plate:** prints on its top face as today.
- **README Body assembly, rewritten:**
  - the wall nuts go into their slots with the top plate upside down on the bench (step 5);
  - the top plate, walls and all, is lowered over the laid leads, the plugs threaded up through their
    openings as today (step 6);
  - the walls' bolts go in from below and are tightened last, after the brackets turn freely, as the spacer
    bolts are today (step 11);
  - step 2 loses the spacer walls.
- **The bolt count** (from below into the walls) replaces today's 12 bolts up and 12 down plus 24 nuts. It
  is expected to be about the same or fewer. The BOM is regenerated.

## Constraints

- **Bed:** 250 mm usable (`BED`, `BED_MARGIN`). The plates' outline (`plate_outline`) changes only at the hip
  lobes (§4), and only inward.
- **No supports;** overhangs ≤ `PRINT_OVERHANG_DEG`. Fits: `FIT_SLIP`, `SERVO_CLEAR`, `M3_CLEAR`.
- **Walls ≥ `MIN_WALL`;** any thinner wall is named in `params.py` and the README's "Thin walls on purpose".
- **Clearances:** nothing below `BODY_FLOOR`; nothing on the top plate's top face; every leg's sweep, the
  coxa leads' loops and every keep-out stay clear (`component_overlaps`, `body_solid_overlaps`, the legs-vs-body
  sweeps).
- **Function:**
  - the battery slides out (`battery_slide_hits`, `battery_leg_slide_hits`);
  - the XT60 unplugs from below (`xt60_reach_hits`);
  - the IMU stays rigidly on the floor near the centre.
- **Every number lives in `params.py`;** the sim imports the mass file. `cad/out/mass_properties.json` is
  regenerated and committed. The centre-of-mass rows are rerun (the body gets lighter and its CoM moves).
- **Process:** test-driven, one commit per task, on a branch of its own.

## Left to the builder

- The exact wall positions within the concept, the bolt points' spacing, and the lattice's opening size and
  strips. Any short walls at a hip that the hip cases call for.
- The trimmed hip core on the bottom plate, and the window layout, as long as the goals and the rules in §4
  hold.
- The lobes' exact collar radius and corner roundings, as long as the outline only shrinks, the loops stay
  covered and every hole keeps `MIN_WALL` to the edge.
- The FE method: element type, mesh size, solver. It must pass the two validation tests and run in time.
- How the baseline numbers are captured (a one-off script whose output becomes the params, or a test that
  pins them).
- Names of new params and functions, in the codebase's style.
