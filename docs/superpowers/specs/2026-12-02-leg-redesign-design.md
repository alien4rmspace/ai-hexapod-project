# Leg redesign: lighter, stiffer sideways, and finished-looking (design)

Date: 2026-12-02. Status: draft for the user's approval. Parts: the femur, the tibia and the coxa
bracket, plus a small cradle on the body plates (R48). Everything else on the leg stays as it is: the
servos, the joint stacks, the foot cap and the cable route.

Working files for every number below are in the session scratchpad: `section_scan.py`, `load_cases.py`,
`design_model.py` and `final_model.py`. The builder re-derives the numbers in `cad/stiffness.py` (§9);
the scratchpad is not part of the repo.

## 1. Intent and why

The user asked for the leg to be designed the way a senior engineer would: material where the loads
need it, none where they don't, and a modern, finished look rather than a draft.

They want the look of the Elkapod: "organic", with "weightless looking legs". They also asked for:
- a curved tibia;
- the truss-like back I proposed (open, triangulated, no flat slabs).

They said the toe angle is fine for now. Their last instruction was to "optimize that leg for the
forces it will see".

Today's leg is a set of correct but boxy prints:
- a U-channel femur;
- a ribbed-channel tibia;
- a solid bracket.

It passes every check, but the analysis below shows its material is in the wrong places:
- in the plane of the leg it is about 3–6× stiffer than it needs to be;
- sideways it is soft: about 6 mm at the foot under a bumpy-ground side load;
- the femur's neck near the knee is close to its fatigue limit under that load.

## 2. Goals, non-goals, anti-goals

**Goals**
- Every part carries the loads in §4 with the margins in §4.3. The worst case is both pitch servos at
  stall in any combination.
- Sideways stiffness: the foot moves ≤ 2 mm under the walking side load (LC2), down from about 6 mm.
- Up-and-down stiffness stays well inside the hard limit: ≤ 0.5 mm under LC1, against `DEFLECTION_MAX`
  1 mm.
- Lighter: about 50 g less per leg, about 0.3 kg off the robot. The tibia's swing inertia about the
  knee drops about 30 %.
- The look: slim tapered links, a tibia that curves, triangulated openings, rounded and chamfered
  edges, and no flat slab faces.
- Fold R48 into this rework (how the servos are held, from the decisions doc §2.0):
  - snug walls round each servo's output end;
  - a locating floor under the knee servo;
  - a cradle round the coxa servo's output end.
- Every part still prints without supports.

**Non-goals**
- The toe angle: the spigot stays on the knee-to-foot chord, 6.7° inward at walk.
- The foot cap's outside, the joint stacks (bearings, axles, horn screws), the servo choice and the
  gait. The cap's socket follows the spigot's new bed side (§7.2) through its shared function.
- Foot sensors, a teardrop cap and two-tone printing. These were raised and set aside; two-tone is a
  suggestion only (§7.5).
- FEA. Beam theory on the skins stays the project's method, extended where §9 says.

**Anti-goals: these would make it a failure even if it passes**
- A leg that looks lighter but flexes more where it matters: sideways at the foot, or twisting at the
  knee.
- Any part that needs support material, or a print pose that puts bending across the layers in a
  high-stress region.
- Breaking the cable route (R28), the fold range (`TIBIA_FOLD_DEG`), the adjacent-leg checks or the
  lidar plane.
- Fragile detail: windows that leave members thinner than the 5-wall skin (2.1 mm), or sharp inside
  corners at load paths.

## 3. Constraints

- **Material:** PETG.
  - Modulus: `PETG_E` 1800 MPa (G ≈ 667 MPa).
  - Strength across the layers: `PETG_STRENGTH_MPA` 14 MPa (conservative); along the layers about
    47 MPa.
  - Only the skin counts: 5 walls × 0.42 = 2.1 mm, infill ignored (`cad/stiffness.py`'s convention).
- **Printing** (`PRINT_OVERHANG_DEG`, `PRINT_TEARDROP_MIN_D`):
  - no supports;
  - overhangs ≤ 45° from vertical;
  - teardrop roofs on horizontal holes from 6 mm;
  - flat bridges ≤ 17 mm, the femur's existing precedent.
- **Geometry kept:**
  - every joint axis and link length (`FEMUR_LEN` 120, `TIBIA_LEN` 180);
  - the pitch-stack datums;
  - the tibia's cheek planes and the fold keep-out;
  - the femur's flat top at z = +17, which is its print bed and the cable face;
  - the cable route (R28: lay-in slots and the top-face tie points).
- **Everything in `cad/params.py`:** every new dimension is a named constant there with its reason.
- **STS3250 dimensions are still UNVERIFIED placeholders.** The femur's hip box and the bracket are
  sized from them, so their final fit waits for the measurements, as R48 already said.
- **Crush ribs:** the arm-grip work (`2026-12-02-arm-grip-and-sts3250-design.md`, G1) introduces them
  and `FIT_CRUSH` = 0.2 mm per side. This design uses the same rib form and the same constant.

## 4. What the leg carries

### 4.1 Where the numbers come from

**The sim survey** (MuJoCo gait sim, every gait and terrain):
- **Vertical:** the governing foot force is R41's 43.7 N. That is the heaviest foot with the arm on,
  ×2 shock.
- **Sideways:** the sim's peak lateral foot force is 8.13 N. I doubled it to 16.3 N for bumpy ground
  (my call).
- **Joint torques:** the sim never exceeds the hip's sustained rating.

**Stall:** the servos set the ceiling. If the gait jams, or the robot falls on a leg, each joint pushes
up to its stall torque. That is a ceiling no foot load can exceed without back-driving the servo.
- Hip pitch: STS3250, 4.90 N·m (50 kg·cm).
- Knee: STS3215, 2.94 N·m (30 kg·cm).
- Coxa: STS3215, 2.94 N·m. It caps the side load at the foot: 2.94 N·m ÷ the foot's radius from the
  coxa axis = 17.8 N at walk and 16.3 N at low.

**Stances:** walk (femur 29.4°, knee 53.9°) and low (45.3°, 50.0°), as `cad.stances`.

### 4.2 Load cases (my call)

| Case | What | Foot forces | Criterion |
|---|---|---|---|
| LC1 | standing / walking, ×2 shock | 43.7 N vertical, walk and low | foot deflection ≤ 1 mm (hard, as today); target ≤ 0.5 mm |
| LC2 | walking on bumpy ground | LC1 + 16.3 N sideways | sideways foot deflection ≤ 2 mm from the links (target); stress ≤ the fatigue allowable |
| LC3 | stall envelope | both pitch servos at stall, all four sign pairs, plus the coxa's side-load cap | stress ≤ the ultimate allowable |

LC3's in-plane foot forces (N, leg-plane X out, Z up):

| Stance | Forces | Side cap |
|---|---|---|
| walk | (19.7, 29.9), (−8.8, 70.1) and their negatives | 17.8 N |
| low | (13.2, 36.6), (−22.5, 70.2) and their negatives | 16.3 N |

### 4.3 Allowables (my call)

| | Along the layers | Across the layers |
|---|---|---|
| Strength | 47 MPa | 14 MPa |
| Fatigue (LC2): strength ÷ 3 | 15.7 MPa | 4.7 MPa |
| Ultimate (LC3): strength ÷ 1.5 | 31 MPa | 9.3 MPa |

How the stresses are combined:
- Stress is the combined bending (in-plane plus sideways) and shear: σ_eq = √((σ_in + σ_lat)² + 3τ²).
- Every main load path in this design bends along the layers. §7 gives each part's print pose, and §9
  says where across-layer checks remain.
- Lattice members are also checked for buckling (Euler, pinned ends) at LC3 × 1.5.

## 5. What today's leg does

Measured on today's CAD:
- **Sections:** sections every 2 mm, rasterised. Bending in both directions on the skin. Torsion by a
  Prandtl stress-function solve.
- **Torsion paths:** the hip clevis and the femur's beam carry torsion as plate couples (the two cheeks,
  or the two flanges, bending in their own planes between stiff boxes).
- **A correction:** open-section torsion would have overstated the femur's twist by about 100×. It
  isn't how a short channel between two boxes behaves.

| | Walk | Low |
|---|---|---|
| LC1 foot deflection | 0.165 mm | 0.272 mm |
| LC2 sideways foot deflection | **6.07 mm** | **5.38 mm** |
| LC2 peak stress (femur neck, x ≈ 109) | 14.0 MPa | 15.1 MPa (fatigue allowable 15.7) |
| LC3 peak stress (femur neck) | 27.7 MPa | 26.7 MPa (ultimate allowable 31) |
| LC3 peak stress (tibia) | 3.9 MPa | 3.9 MPa |

**What that means:**
- **In the plane of the leg, the leg is over-built.** 0.17–0.27 mm against a 1 mm limit.
- **Sideways it is soft, and almost all of that is one place: the femur's knee box (x 81–120).** It is
  open below, and the knee servo is screwed only at its far end. So the box twists like an open channel
  (0.36 mm/N of the foot's sideways compliance).
- **The femur's neck** carries the worst stress in the leg (R43). It is where the knee hub hole meets
  the bus-plug window. Under LC2 it sits at the fatigue limit; under LC3 it has only 1.12× margin on the
  ultimate allowable.
  - R43 kept the neck because it checked only LC1. Under the side and stall loads it is the first thing
    to fix.
- **The tibia is lightly stressed everywhere (≤ 4 MPa).** Its lower half carries 27 cm³ of channel and
  ribs it doesn't need.

## 6. Approaches

### 6.1 The tibia: how a curved, tapered, open tibia prints without supports (my pick, the user's to confirm)

A one-piece tibia that both bows and tapers can't print support-free in any pose:
- **On its side:** the idler cheek floats over the gap where the femur's knee box sits.
- **On its front face** (today's pose): the bowed front isn't flat.
- **Knee-down:** a 49 mm bridge between the cheeks, and the layers run across the bending.

| | Two-piece: yoke + shank **(my pick)** | One-piece "blade" | One piece with supports |
|---|---|---|---|
| Shape | the knee yoke prints on its front face as today; a bowed lattice shank prints on its side; 2 M3 bolts join them below the fold zone | straight front edge, curve only on the back edge; prints on its front face as today | the full curved lattice tibia |
| Look | full curve in side view and a slender, open lattice: closest to the Elkapod look | reads as a curved leg in side view only from the back; the front is straight | as two-piece |
| Strength | all bending along the layers in both pieces; the joint carries LC3 at 2.3 N·m with large margin (§7.2) | along the layers | lattice bars printed over supports have rough, weak undersides |
| Cost | one more part per leg, two M3 bolts and nuts; one more assembly step | one part; but the lattice's back face would bridge or sag, so the shank stays a solid channel and saves less weight (about −10 g instead of −22) | support removal inside a lattice is slow and scars the look |
| Risk | the joint's fit and bolt preload | — | print quality |

**Why the two-piece:** it is the only option that gives both the curve and the open lattice, which is
the look the user picked. It also keeps every high-stress layer along the bending. The joint sits where
the moments are moderate, below the fold zone (s = 85 mm from the knee). Its loads are small next to
what two M3 bolts and a tongue-in-socket carry.

**Cost to overturn:** switching to the blade later means re-modelling the shank as a channel. The
femur, bracket and yoke are unaffected.

A fourth option, printing standing up (knee up), was dropped: the 49 mm cheek gap and the layers
across the bending rule it out.

### 6.2 The femur's section: keep the U, or close it into a tube

- **Closed tube:** stiffest in torsion. But it buries the bus lead's lay-in route (R28), and its roof
  would need bridges longer than 17 mm.
- **Keep the U, open on +y, and close only the knee box (my pick):**
  - the knee box is where the twist comes from (§5);
  - the beam between the hip box and the knee box already carries torsion through its flanges;
  - the cable route stays as it is.

### 6.3 The femur's curve: the sketch's curved underside doesn't print (my call)

The femur prints upside down on its flat top. Its bottom flange is then the roof of a channel that is
open on +y, so it can only bridge in x, from rib to rib. A curved underside is a roof that slopes
along x, up to 28°. That is a 62° overhang across 49 mm of open width.

| | Straight underside, rounded edges **(my pick)** | Close the +y side into a see-through box, keep the curve | Print with supports under the curve |
|---|---|---|---|
| Look | the curve is gone from the femur's side view; it keeps the rounded pods, the truss windows and the tibia's bow | as sketched | as sketched |
| Print | as today | the curved roof would bridge 43 mm between the two webs, or about 20 mm with a middle rib; a sloped bridge in PETG droops | supports inside a channel: slow, and they scar it |
| Structure | the deepest section, so the stiffest | slightly stiffer in twist | as sketched |
| Mass | about −11 cm³ | about +2 g against the pick | as sketched |

**Cost to overturn:** the femur is re-modelled with a second windowed web; the cable's lay-in at the
last bay is kept open.

## 7. The design

### 7.1 Femur (prints on its flat top, as today)

**The beam (x 40–81):**
- Keep the U: web on −y, full-width top and bottom flanges (49 × 3), open on +y for the cable.
- **Web: Warren-truss windows.** Diagonals at 60°, 6 × 3 mm, triangle openings with 3 mm inside
  fillets.
  - The web's job here is shear. The diagonals carry it with shear stiffness GA ≈ 20 kN, which adds
    only about 0.1 mm to the foot under LC1.
  - **Printing:** the femur prints upside down, so the web is a standing wall and the windows are
    holes through it.
    - The windows' sides are the diagonals: 60° from the bed, a 30° overhang.
    - An edge along the top flange sits on the bed's first layers.
    - An edge along the bottom flange is that flange's underside, which already bridges rib to
      rib (≤ 17 mm).
    - So the windows add no new bridge. They run flange to flange.
- **Underside: straight, as today** (−17 at the hip box to −15.5 at the knee box). My call: the curved
  underside in the sketch can't print. In the print pose the bottom flange is the roof of a channel
  open on +y. It can only bridge from rib to rib (x), and a roof that curves along x would be a
  60°-plus overhang. §6.3 has the options I weighed.
  - The ribs stay at ≤ 17 mm pitch under that roof (today's `FEMUR_RIBS`). Each becomes a ring: a
    teardrop window, 3 mm frame.
- **Rounded edges instead.** The femur's shape comes from rounded edges, not the underside:
  - R 3 on the bottom flange's long edges, and a large radius on the knee box's lower front corner
    (side view). These are print-top surfaces, so any curve prints.
  - The bed-side (top) edges get a 1 mm 45° chamfer, so the first layer doesn't flare.
- **Cable:** the top flange's tie slots (`FEMUR_TIE_SLOTS`) stay, clear of the diagonals' nodes.

**Hip box (x < 40):**
- The cross walls (bridge wall and hip-box end wall) become ring frames: a 3 mm frame round a large
  rounded window. They keep the box's shape; they don't need to be solid.
- **One window in each side wall,** in the middle third of the wall's height. The cheeks carry the
  hip couple by bending in their own planes, and the middle third is near their neutral axis, so they
  lose < 5 % of that stiffness.
- No servo sits in the femur's hip box: the femur is the rider on the STS3250, which sits in the coxa
  bracket. The STS3250's crush ribs (R48) are the bracket's (§7.3).

**Knee box (x 81–120): closed by a bolt-on belly plate (my call).** This is where the stiffness gain
comes from.

**Why a separate part:** today the box is open below. The servo slides in from +x with its plug
already on, so the plug passes the arm's window, which is open below. The tibia's hub enters the
plate's hub slot from below. A floor printed with the femur fails on two counts:
- in the femur's upside-down print pose it would be a 38 mm flat roof between the plate and the arm,
  far past the 17 mm bridge limit;
- it would block the plug's way in.

**The belly plate:**
- **Size and place:** a small plate, 3 mm thick, under the knee servo from x 81 to about 116.
  - Its outer face sits at z −15.9, 0.4 mm below the box. That is still inside the flank strip the
    tibia already keeps out of (`FEMUR_HALF_H` + `PITCH_CLEVIS_CLEAR`).
  - It stops short of the axle's nut channel (x 117–123) and of the knee-end probe at x 120
    (`knee_cavity_probes`).
  - It covers only the cavity's width where the plate's hub slot is (x ≥ 107.5), so the tibia's hub
    path stays clear.
- **Fixing:** 4 M3 screws into the walls' lower edges (local bosses outside the walls if the walls
  are too thin for a nut or insert).
  - Plate side: about x 85 and 104, before the hub slot.
  - Arm side: about x 85 and 114, either side of the plug window.
  - The clamp, not the holes, carries the plate's load by friction: up to about 105 N at LC3, about
    50 N per screw pair. The holes are a snug fit as a backup.
- **Printing:** flat on its outer face; its ribs face up.
- **Assembly order:** servo, plug and lead, tibia, then the belly plate.
- **What it fixes:**
  - **The box twisting open:** the plate ties the box's two sides together under the housing.
  - **R48's "locating lip at the open knee cavity":** this plate is it.
  - **The neck at x 107.5–110.5 (R42/R43):** on the arm side the plate bridges under the plug
    window, screwed either side of it. That gives the neck a bottom flange again. The window keeps
    its size (`BUS_PLUG_WINDOW`) and stays open below until the plate goes on, so the plug still
    passes on insertion. *(Superseded 2026-12-04 by bar A, R64 in the decisions doc: a 3.5 mm bar
    closes the window below, and the plug goes on along its pins through the window's sides.)*
  - The plate-side hub slot stays as it is. The plug overlaps the hub slot by about 1.5 mm, so no
    window that lets the plug through can stop short of it.
- **Crush ribs** (R48, the arm-grip form, `FIT_CRUSH`), my call on where:
  - **in z, opposed pairs:** ribs on the top flange's underside (today a 0.5 mm gap to the housing)
    and on the belly plate's top face (the same 0.5 mm gap), at about x 84 and x 104. That grips the
    housing top and bottom over most of its length.
  - **in y:** ribs on the arm's servo-side face at the far end, clear of the lead groove, push the
    housing onto the plate. The plate is the housing's datum face (the pitch stack), so it gets no
    ribs.
  - **At the output end:** the back gap holds the rear idler horn, the axle boss, the nut channel,
    the plug and the groove, so it gets no ribs. The housing's own stiffness carries the last 15 mm
    past the ribs.
  - Gripped like this, the servo housing helps close the box. I count it in torsion, at a housing
    shear modulus of 1000 MPa (2 mm walls). That is an estimate: §8 also gives the number without
    it.
- Its outside edges are rounded as the beam's (R 3 on print-top edges, a 1 mm chamfer on bed-side
  edges). The knee box's lower front corner gets the large side-view radius.

**Expected:** about −11 cm³, so 110.6 g → **about 97 g**, plus a belly plate of about 4 g.

### 7.2 Tibia: a yoke and a bowed lattice shank

**Axis (the user's pick, 2026-12-03: one sweep from knee to toe, not a bump mid-shin):**
- The tibia's centreline leaves the knee leaning outward (+x, the front) and sweeps back in one curve
  to the straight knee-to-foot chord at the shoulder, s 152, meeting it tangentially. The foot, the
  spigot and the toe angle are exactly as today.
- The bow puts the tibia's shape on the side of the leg that is in tension under the governing load.
- The curve's slope is continuous everywhere, with no kink at the joint and no straight run on the
  shank:
  - the yoke is straight, leaning 10 mm out by s = 85 (its front face is planar, so the curve can't
    start higher);
  - one cubic carries on from the yoke's slope back to the chord at the shoulder, tangent to it. It
    peaks at 10.4 mm at s 91 and is steepest at about 14°.
- **Why not the first version's bump:** a 14 mm peak at s 100, back on the chord by s 150, read as a
  bump in the middle of the shin. The user asked for the leg to arch to the point. The femur stays
  straight (it prints on its flat top, §6.3), so the arch is the tibia's, from the knee to the toe.

**The yoke (knee to s = 85), prints on its front face as today:**
- The cheeks, hub, bearing seat, axle hole and the fold keep-out (`_femur_keepout`,
  `TIBIA_FOLD_DEG`) are unchanged.
- The front web and side walls lean outward by the bed tilt, so the yoke follows the bow's first
  10 mm.
- **Front view: a smooth, symmetric sweep (the user's ask, my call on the shape).**
  - **Why:** the first version stepped in from the cheeks to the shank in 8 mm, and only on the left.
    It looked abrupt and lopsided.
  - **The joint moves from s 65 to s 85.** The side walls stay on the cheek planes (±30) down to
    s 57, where the femur's fold clears the back face (`wall_taper_z`). Then they sweep in on an
    S-curve to the shank's ±13 at s 85.
  - The S-curve is tangent to the cheek planes at the top and to the shank's taper at the bottom,
    steepest about 42° mid-way.
  - The yoke prints on its front face, so this outline lies in the bed plane: any curve prints.
- **Windows:**
  - one rounded triangular window in each side wall, s 20–55;
  - two rounded, inverted triangles in the front web, s 20–40 and s 47–70. These echo the femur's
    windows.
  These take about 35 % of the walls' sideways bending area above s 57. That is allowed for in §8.
- The back stays open, as today: the femur folds into it above s 57.
- The cable clip (`TIBIA_CLIP_Z`) stays on the idler wall.
- The bottom of the yoke ends in a **socket** for the shank's tongue.

**The shank (s 85 to the foot), prints on its horn-side face:**
- **Four corner chords, 5 × 5 mm, joined by diagonals in all four faces.** The section tapers:

  | | At the yoke (s 85) | At the foot |
  |---|---|---|
  | Width across the axle (y) | 26 mm | 18 mm |
  | Depth in the leg's plane (x) | 24 mm | 18 mm |

- **Symmetric taper:** both side faces taper alike, from ±13 to ±9 about the tibia's centre plane.
  - Each side face is a plane, about 3.7° off the shank's axis.
  - The shank prints on its horn-side face, so it lies about 3.7° off the bed. Today's tibia already
    lies 2° off its bed (`bed_angle`).
  - The idler face slopes about 7° in the print. That is fine as a top surface.
- **Diagonals** are 5 × 3 mm (15 mm²):
  - **side faces (constant y):** at 60° to the axis. These carry the in-plane shear. On the idler
    face they are flat bridges between the chords, ≤ 16 mm clear, inside the 17 mm precedent. 60°
    costs nothing in shear stiffness against 50°.
  - **front and back faces (constant x):** at 50° to the axis. They print standing at 50° from the bed
    (40° overhang).
- **The foot (my call):**
  - **The problem:** the shank prints on its horn side. That would leave the spigot (round, r 9)
    touching the bed along a line, with a 2.6 mm band of overhang steeper than 45° along its
    press-fit surface.
  - **The spigot's bed side** gets a 45° hull: the convex hull of the r 9 round and a 7.4 mm flat
    in the bed plane, a sliver of at most 0.8 mm outside the round. The bed plane meets the spigot at
    y −9 at the shoulder and cuts about 1.4 mm into the round toward the tip, where the shank's taper
    carries it. The rest of the spigot, its end cone,
    the cap cross-bolt and the bolt's nut slot are unchanged.
  - The bolt now prints as a vertical hole. Its head's counterbore floor stays at y −8.5 and cuts
    through the sliver.
  - **The TPU cap's socket** is the spigot grown (`spigot_solid`), so it takes the same hull. Its
    thinnest wall goes from 2.9 to 2.26 mm, still over `FOOT_CAP_WALL_MIN` 2. The cap's outside and
    its material are unchanged.
  - **The foot block** slims to the shank's 18 mm. At the shoulder it flares to a D:
    - round at `FOOT_R` (12) on +y and both x sides, so the cap's rim bears on about three
      quarters of its circle;
    - flat on the bed plane.
    - The cap's main axial load goes through the spigot's end into the socket's floor, as today.
- **Inside corners:** every chord–diagonal node gets a 2 mm fillet in the plane of the face. These are
  the stress raisers in a lattice.

**The joint (s ≈ 77–97):**
- A rectangular tongue on the shank, about 20 mm long, slides into the yoke's socket.
- 2 M3 bolts across y, 12 mm apart along s, with captive nuts in side-loaded slots (the `NutSlot`
  helper).
- Under LC3 it carries at most:
  - 2.31 N·m in-plane, 1.66 N·m sideways and 0.39 N·m torsion;
  - 21 N shear and 73 N along the axis.
- The tongue's bearing on the socket walls carries the moments. Even if the bolts took the in-plane
  moment alone, that is 192 N per bolt, about 3.2 MPa of bearing on a 3 mm × 20 mm tongue, well inside
  9.3 MPa across the layers.
- The bolts sit below the fold zone, so the femur can't reach them.

**Expected:** lower body 27.4 → 14.2 cm³. The longer yoke adds about 1 cm³ after its windows, so
about −16 cm³ overall: 77.9 g → **about 57 g**.

### 7.3 Coxa bracket (concept level: sized from STS3250 placeholders)

- **Spine and buttress:** at x 38.5–53.5 they hold 27.7 of the bracket's 68.1 cm³.
  - They carry the femur-arm couple as a frame: about 131 N at LC1, about 2.0 MPa at LC1 and 2.9 MPa
    at stall, along the layers.
  - They get triangular windows, keeping a ≥ 3 mm frame round each and solid material round every
    bolt and axle boss.
- **Roof:** windowed between its bosses.
- **Outline:** a rounded outline matching the femur's edges.
- **R48:** crush ribs round the STS3250's output end.
- **Expected:** about −10 cm³, so 85.5 g → **about 73 g**.
- Final sizing waits for the STS3250 measurements. Until then the windows are drawn from the
  placeholders and flagged.

### 7.4 Body: the coxa servo's cradle (R48)

A printed cradle round the coxa STS3215's output end, on the body's top plate:
- crush ribs on the housing's flat faces, so the servo's own four screws no longer carry its sideways
  load alone;
- a small body change. The body's existing checks (fit, clearance, the bracket's sweep) cover it.

### 7.5 The look

- **Edges:** rounded outside edges throughout (R 2–3); bed-side edges chamfered 45°.
- **Windows:** triangles with filleted corners, the Elkapod's language. Their diagonals line up from
  femur to tibia in side view.
- **The tibia's bow:** it reads in side view; the lattice makes the shank look light from every side.
- **Suggestion only, not in scope:** printing the yokes and boxes (the joints) dark and the beams and
  shank light would emphasise the "weightless" links.

## 8. Predicted results

The same model is used for both designs. The proposed design assumes:
- the knee servo is gripped by its crush ribs;
- the belly plate is clamped;
- the neck at x 107.5–110.5 is closed on the arm side by the belly plate.

§9's check computes the neck with the belly plate fused at its screws and confirms the femur's
figure.

| | Today | Proposed | Criterion |
|---|---|---|---|
| LC1 foot deflection, walk / low | 0.165 / 0.272 mm | 0.364 / 0.322 mm | ≤ 1 hard, ≤ 0.5 target |
| LC2 sideways foot deflection, walk / low | 6.07 / 5.38 mm | **1.41 / 1.48 mm** | ≤ 2 target |
| ... without counting the servo housing in torsion | — | 3.85 / 3.63 mm | (fallback) |
| LC2 peak stress | 15.1 MPa (femur neck) | 3.3 MPa (shank, s 91) | ≤ 15.7 fatigue |
| LC3 peak stress, femur | 27.7 MPa (neck) | 3.2 MPa (x 119) | ≤ 31 ultimate |
| LC3 peak stress, tibia | 3.9 MPa | 5.9 MPa | ≤ 31 ultimate |
| LC3 lattice chord: force / buckling margin | — | 118 N / ×16.2 | ≥ ×1.5 |
| LC3 lattice diagonal: force / buckling margin | — | 36 N / ×11.5 | ≥ ×1.5 |
| Printed mass, femur + tibia + bracket | 274 g | about 225 g | |
| Per robot (6 legs) | — | about −0.29 kg | |
| Tibia inertia about the knee (printed) | — | about −30 % | |

**Notes on the table:**
- Up-and-down stiffness is traded on purpose. It roughly doubles at walk but stays at a third of the
  hard limit: the surplus went into sideways stiffness.
- **Foot compliance broken down** (mm/N, proposed, walk):
  - femur: up-and-down 0.0053, sideways bending 0.0024, twist 0.026 (today 0.36);
  - tibia: up-and-down 0.0030, sideways bending 0.027, twist 0.031.
- **How the yoke's sweep is modelled:** its sections blend linearly from today's section at s 57 to
  the shank's at s 85, which is conservative. A fuller model of the swept walls (two walls plus the
  front web, twisting as a plate couple) gives 1.29 / 1.33 mm.
- The sideways remainder is now shared between the shank's bending and its twist.
- Masses are hand estimates from section volumes (effective density 1.27 g/cm³). The build's mass
  report gives the real numbers.

## 9. Checks and model changes (the builder's to implement)

`cad/stiffness.py` today does in-plane bending only, on straight sections. It needs extending:
- **Sideways bending:** the second moment about the other axis, from the same sections.
- **Torsion:**
  - **open and closed sections:** a Prandtl solve on the skin raster, the scratchpad's
    `section_scan.py` approach. It gave the textbook numbers on a solid bar, a closed tube and an open
    channel to a few percent.
  - **plate couples:** the effective J of two plates fixed between stiff boxes, 12 E h² / (G L² (1/I₁ +
    1/I₂)). This rule applies to the hip clevis (cantilever: ÷4) and the femur's beam between its
    boxes.
- **Lattice shank:** chords only for bending. Planes through the shank cut diagonals at random angles,
  which would inflate I. Add a shear term from the diagonals: GA = E·A_d·sin²θ·cosθ per face. Use a
  Bredt J with each face's equivalent thickness, t = E·A_d·sin²θ·cosθ / (G·h).
- **The curved axis:** sections square to the tibia's bowed centreline, not to −z.
- **Load cases LC2 and LC3** with the allowables of §4.3:
  - LC1 stays the hard deflection check (`DEFLECTION_MAX`);
  - LC2's 2 mm becomes a reported row;
  - stress under LC2 and LC3 becomes a hard row.
- **Stress direction:** each part's print pose decides whether a section's bending is along or across
  its layers. Today everything is checked against 14 MPa. The new check uses 47/31/15.7 along the
  layers and keeps 14/9.3/4.7 across. The places that bend across the layers are the yoke's cheeks
  and the shank joint's bearing; those keep the across values.
- **Buckling:** the shank's chords and diagonals (Euler, pinned, at LC3 × 1.5).

**The belly plate:**
- it's a part of its own in the build (mass, print, fit);
- the femur's sections include it, fused at its screws;
- a reported row gives its clamp load against the screws' friction.

Every existing check must still pass:
- print (overhang, bridges, teardrops);
- `MIN_WALL`, with crush ribs as a named exception as in the arm-grip spec;
- fits and fold;
- the adjacent-leg sweep;
- the lidar plane;
- the cable route;
- the mass file's freshness (R45).

## 10. Impacts on other work

- **The sim:**
  - `mass_properties.json` refreshes from the build (R45), so the sim's link masses and inertias follow
    automatically.
  - The `sim-cad-looks` worktree draws the CAD's parts in MuJoCo. It will pick up the new meshes when
    rebased; the yoke and shank are two meshes on one body.
- **The arm-grip branch (`arm-grip-sts3250`)** introduces `FIT_CRUSH` and the crush-rib form. Whichever
  lands second reuses the other's constant. If this work lands first, it defines `FIT_CRUSH` = 0.2 the
  same way.
- **The STS3250 measurements** gate the final hip box and bracket. This is unchanged from R48.
- **The README:**
  - R48's "before you print the legs" note goes once this lands;
  - the leg assembly gains two steps: the belly plate after the tibia, and bolting the shank into
    the yoke;
  - the BOM gains 6 M3 screws and 6 nuts or inserts per leg (36 of each): 4 for the belly plate,
    2 for the shank joint.
- **The decisions doc:**
  - R43 (neck kept) is superseded;
  - R48 is closed by §7.1, §7.3 and §7.4.

## 11. My calls

| Call | Why | Cost to overturn |
|---|---|---|
| Load cases LC1–LC3 and the side load at 2× the sim peak | the sim gives the walking loads; stall bounds the rest; bumpy ground isn't in the sim | numbers in one place; resizing follows |
| Allowables: ÷3 fatigue, ÷1.5 ultimate, direction-aware | standard practice for printed parts; today's single 14 MPa can't tell a strong pose from a weak one | constants |
| Two-piece tibia (§6.1) | the only support-free way to the full curve and the lattice | re-model the shank as a channel ("blade") |
| A bolt-on belly plate closes the knee box (§7.1) | a printed-in floor would be a 38 mm bridge and block the plug's way in; the plate also closes the neck on the arm side and is R48's lip | one part and 4 screws per leg; dropping it leaves LC2 at about 4 mm and the neck as today |
| Knee servo ribs in z top and bottom, in y at the far end only | the output end's back gap is full; the plate is the datum | — |
| A 45° hull on the spigot's bed side; the cap's socket follows | the shank prints on its horn side; the cap's wall stays over 2 mm | — |
| Keep the femur a U; close only the knee box | the knee box is where the twist is; the U keeps the cable route | — |
| Count the gripped knee servo in torsion | crush ribs make it a structural member; the number without it is in §8 | none: it's only a prediction |
| Shank 26 → 18 × 24 → 18, symmetric, chords 5 × 5 | meets the 2 mm target with margin at the slimmest look; symmetric because the one-sided taper looked lopsided | constants |
| Joint at s 85, the yoke sweeping in on an S-curve from s 57 | the user asked for a rounded, blended transition; 8 mm wasn't room for one | the shank is 20 mm shorter; constants |
| 60° diagonals in the side faces | keeps the idler face's bridges ≤ 16 mm; same shear stiffness as 50° | — |
| The sweep: the yoke's lean carried on in one curve to the shoulder (s 152), peak 10.4 mm at s 91, no kink | the user's pick (2026-12-03): one arch from knee to toe instead of a bump mid-shin; keeps the foot and toe angle exact | one constant (`TIBIA_LEAN` is the knob) |
| Up-and-down stiffness traded down (still ≤ 0.4 mm) | the surplus is better spent sideways | add depth to the shank |
| Femur underside straight, not curved (§6.3) | the curve can't print in the femur's pose | a second web, or supports |

## 12. Left to the builder

- Fillet sizes, window outlines and exact bay positions, within the rules above: frames ≥ 3 mm,
  members ≥ the 2.1 mm skin, bridges ≤ 17 mm, no window through a bolt or axle boss.
- The joint's exact tongue and socket clearances (`FIT_SLIP`), bolt positions (≥ 12 mm apart) and
  nut-slot orientation for printing.
- The bracket's and hip box's windows once the STS3250 is measured.
- How `cad/stiffness.py` is structured to take the §9 extensions, keeping its current results for
  today's parts as a regression test.

## 13. Risks

- **Crush ribs on the knee servo:**
  - if they're loose, the box is less closed: LC2 is about 3.8 mm instead of 1.4, still better than
    today;
  - the arm-grip work will show how `FIT_CRUSH` prints before this does.
- **The belly plate's clamp:** if its screws aren't tight, it slips before it carries load. The
  neck's bottom flange and the box's closure both depend on it. Check the screws after the first hour
  of walking, with the shank joint.
- **The bow and the neighbouring legs:** the adjacent-leg check's margin is 2.3 mm at the tall stance
  today. The bow moves the shank outward along its own leg, which mostly opens the gap to the
  neighbours, but the hard check decides. If it fails, `TIBIA_LEAN` (the yoke's lean, which sets the
  sweep) is the knob.
- **Lattice print quality:** the idler face's 16 mm diagonal bridges are at the precedent's edge.
  Print one shank first.
- **The shank joint:**
  - bolt preload can creep in PETG; nyloc nuts or a dab of threadlocker on the screw (not the
    plastic);
  - check the joint after the first hour of walking.
- **The torsion model** has been checked against textbook sections, not against a printed part. A
  sideways push test on the first printed leg (a luggage scale at the foot, a dial gauge or a ruler)
  would confirm the 2 mm.
