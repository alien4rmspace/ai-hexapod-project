# Hexapod CAD: decisions made while you were away

> **Update 2026-12-04: no lidar.** The user dropped the LDROBOT D500 ("we're not using lidar anymore, we're just
> using the camera on the arm now"): the camera on the SO-101's wrist is to be the robot's only sensor. The lidar,
> its mast and the body's scan-plane check are off the CAD; what this page says about them stands as history. The
> kill switch keeps its place at the deck's rear edge, in a printed cradle (`cad/parts/kill_cradle.py`) that is the
> mast's old foot.

Date: 2026-11-26. Branch: `cad`. Companion to the brief (`2026-11-24-hexapod-cad-brief.md`) and the
design spec (`2026-11-24-hexapod-cad-design.md`).

At checkpoint 2 you said: narrow the coxa to ±42°, go ahead with Tasks 14–17, and decide for you. This
page lists every call made since then.

Each entry gives:
- what was decided and why
- what it costs if you'd rather go the other way, and how to change it

The ruling numbers (R36…) match the build log, so any of them can be traced.

**Status on 2026-11-26** (sections 1–6; the leg redesign's figures are in
[section 7](#7-the-leg-redesign-r51r66)'s status, and the 210 mm tibia's, today's, in
[section 8](#8-the-210-mm-tibia-r67)): Tasks 0–17 are done on branch `cad`.
- Each task was reviewed, then a final whole-branch review and one fix round followed.
- `python -m cad.build` passes 112 of 112 must-pass checks.
- The full test suite gives 570 passed, 3 skipped.
- Re-verified on 2026-11-26 before this summary was written.
- Nothing is merged or pushed; that's your call.

The three reported rows that read FAIL are known, information-only shortfalls:
- battery travel 34 mm against the 60 mm target;
- the arm would block ±17° of the lidar scan if it rises into it;
- ground clearance at the low stance, 74 mm.

**The one thing to read before printing:** section 2.0, how the servos are held. The leg redesign closed it
(2026-12-04): see [section 7](#7-the-leg-redesign-r51r66), the redesign's decisions.

---

## 1. Your call: coxa range ±42° (R36, R37)

**Done.** `COXA_RANGE_DEG = (-42, 42)`. Everything that depends on the coxa range now follows it:
- the sim's joint limits
- the legs' sweep and the cuts in the plates around it
- the cable loop
- the checks

**Adjacent legs, closest approach (all of these must pass for the build to pass):**

| | Walk | Low | Tall |
|---|---|---|---|
| Full coxa swing, neighbours standing | 11.3 mm | 11.3 mm | 11.3 mm |
| Full coxa swing, neighbour at the sideways end of its stride | 2.6 mm | 7.9 mm | 2.3 mm |
| Both legs at the ends of their strides | > 25 mm | > 25 mm | > 25 mm |

At ±45° the middle row collided at walk and tall. At ±42° contact would start at 43.5° (walk) and 43.0°
(tall), so the margin is 1–1.5° of swing. Anything that drives a coxa past its limit would use it up.

**Battery travel (R37):** the narrower swing gave the battery 2.5 mm more room at the back.
- The travel is now **34 mm** (x −86 … −52), up from 31.5. The 60 mm target is still out of reach: the
  rear-right leg's swing reaches the bay, and 60 mm would put the pack 26 mm into it.
- The plates kept their outer size (249 × 249 mm bottom, 245.5 × 249 mm top). They kept a little more
  material, because the cut-outs for the legs' sweep shrank.

---

## 2. Decisions to review, most consequential first

### 2.0 Before you print the legs: how the servos are held (R48, from the final review)

**Closed (2026-12-04)** by the leg redesign: crush ribs grip the knee servo, the STS3250 and the coxa servo, and a
belly plate closes the knee box under the knee servo. See [R60](#710-how-the-servos-are-held-r60-closes-r48). The
text below is as written then.

**The issue (the final review's finding, with the reviewer's own estimates):**
- Every servo housing is screwed down only at its far end:
  - the femur and bracket pockets leave 0.5 mm per side;
  - the knee cavity is open below;
  - the coxa servo has nothing round its output end.
- Under load the output end can shift until a wall bears: roughly 1–2 mm of slop at the foot.
- The coxa servo's output shaft takes ~65 N sideways (130 N with the ×2 shock factor). The housing's four
  small screws carry it.

**Decision:** no geometry change now. The femur isn't final anyway: the spec holds it open until your
STS3250 measurements arrive. When they do, that rework adds:
- snug slip-fit walls round each servo's output end;
- a locating lip at the open knee cavity;
- a printed cradle round the coxa servo's output end.

The README lists this first under "before you print the legs".

**Why not now:** it changes the femur, the bracket and the body plates at once. With no review round
left, that risks every fit and assembly check that passes today.

**If you'd rather do it now:** say so. It's a focused piece of work on those three parts, and all the
checks rerun.

**Printing the body, deck and battery parts now is fine.** If you print legs before the rework, expect
some slop and plan to reprint the femurs and brackets.

### 2.1 Centre of mass without the arm: limit raised to 15 mm; the fuse stays by the battery (R38, R39)

**Measured (mass report):**
- **Robot without the arm:** 4.24 kg, centre of mass **9.2 mm behind** the body centre (4.52 kg and 10.1 mm
  when this was written, before the leg redesign and the closed-box body).
- **With the 1 kg arm:** **26.2 mm ahead** with the battery forward, 21.7 mm ahead with it fully back.
- **Stability margin:** in every case the centre of mass stays 99–113 mm inside the tripod's support
  triangle.

**What happened:**
- The plan's test wanted the no-arm centre of mass within 10 mm. The battery was already fully forward,
  so the implementer moved the fuse 57 mm forward to scrape under the limit.
- That lengthens the unfused part of the battery lead, a short-circuit risk, to gain 0.2 mm.
- I reversed it. The fuse sits beside the XT60 again.

**Decision:** the no-arm limit is now 15 mm (`COM_CENTRE_MAX`). The reasons:
- The spec only asks for this number to be reported. Its stability requirement is the tripod margin, and
  that is ~100 mm.
- The robot carries a 1 kg arm at the front, so a slightly tail-heavy no-arm robot is what you want.
- A must-pass check that cleared by 0.016 mm would flip on any mass re-estimate.

**If you want ≤ 10 mm anyway:** the battery can't move further forward, because the middle servos stop
it. The real options are:
- turn the battery 90° so it fits between the middle servos (a body rework), or
- move the lidar forward over the Jetson. That costs ~1.4 mm of centre of mass, and it widens the arm's
  blind spot in the lidar scan from ±17° to roughly ±35°.

**Also found:**
- With the arm on, the battery can't re-centre the robot. That would need the pack at x −252 mm; the
  rail ends at −86.
- Standing on the CAD masses, the rear femurs carry ~20% more load than the front ones (sim
  measurement).

### 2.2 The femur's thin neck near the knee: kept as is (R42, R43)

**R43 is superseded (2026-12-04).** Under the leg redesign's side and stall loads the neck is the leg's peak, at
×1.00 of the ultimate allowable at walk, and its "about 5×" below no longer holds. See
[R59](#79-the-femurs-neck-stays-the-peak-r59-supersedes-r43). Since your bar A (R64, 2026-12-04) the neck passes
LC3 by ×2.34. The text below is as written then.

**What the check found:** the stiffness check now samples every 0.5 mm. It found a short neck in the
femur at ~110 mm from the hip, where the knee hub hole overlaps the bus-plug window (x 107.5–110.45).
Its bending stiffness is 36× lower than the old 5 mm sampling reported.

**Deflection** (limit 1 mm; this check must pass):

| Load | Walk | Low |
|---|---|---|
| Heaviest foot with the arm on, ×2 shock (43.7 N) | 0.21 mm | **0.41 mm** |
| The plan's 33 N | — | 0.31 mm |

If printed PETG is as soft as Prusament's datasheet says (1.5 GPa, not the spec's 1.8), low becomes
~0.50 mm, still under 1 mm.

**Stress at the neck:** 8.7 MPa under the 43.7 N load. I added this check; nothing in the plan checked
strength.
- Against PETG's layer-to-layer strength (14 MPa, conservative) that is 0.62.
- The femur prints lying flat, so this stress runs along the layers. There printed PETG is ~47 MPa, so
  0.19, a factor of ~5 even at double load.
- The calculation also ignores the 40% infill and the knee servo that spans the neck. The real margin is
  larger.

**Decision:** no geometry change. Shortening the plug window to remove the neck risks the cable lay-in
and plug-path checks, which all pass today.

**If you'd rather:** stop the plug window short of x 107.5 mm. That removes the neck; the cable checks
then need to pass again. This is also the fix if a femur ever cracks there.

### 2.3 The stiffness check uses the real robot's weight (R41)

**What the plan used:** a fixed 33 N foot force, derived from the sim's old 4.2 kg estimate.

**What the check uses now:** the larger of that 33 N and the heaviest foot's static load × 2 for shock.
- The heaviest foot is worked out from the CAD robot (4.24 kg since the leg redesign and the closed-box body) with
  the arm on, at both battery positions and both stances.
- On 2026-11-26 (4.52 kg, the 1 kg arm) that was the left-middle foot: 21.9 N, × 2 = **43.7 N**. Since the leg
  redesign and the closed-box body it is 38.4 N (section 7).
- The result passes either way. This only makes the check honest.

### 2.4 Mass file check: hash must match, numbers reported (Task 14 review)

**The committed file:** `cad/out/mass_properties.json` must match the current `params.py`. That check
must pass for the build to pass.

**Why the number comparison is only reported:**
- The servo STEP file isn't in git. A fresh clone without it falls back to a datasheet box, which shifts
  the masses slightly.
- So "do the committed numbers match this machine's CAD" is now a reported check. It names which bought
  parts came from a STEP and which from a box; the JSON records the same.
- When you add the Jetson and D500 STEPs, regenerate the mass file. The reported row will tell you.

### 2.5 Four sim tests now test the estimate path (R40)

Four sim tests asserted the old 4.2 kg estimate against the default config. With the CAD masses loaded,
the default was then 4.52 kg (4.34 since the leg redesign). They were pinned to
`RobotConfig(mass_props=None)`, as their sibling tests already are, with the assertions unchanged.

Also, the plan's own box-inertia test had a unit slip (6e-6, a volume in m³). It was corrected to the
mass, 6e-3 kg.

### 2.6 URDF and MuJoCo model: load the MJCF in MuJoCo (R26, R44)

`python -m cad.build` writes `cad/urdf/hexapod.urdf` (with STL meshes) and `cad/urdf/hexapod_cad.xml`
(MJCF). Both are gitignored outputs.

**What's in them:**
- 18 joints; limits from `params.py`: coxa ±42°, femur −60…90°, knee 28…160° (the sim's tibia −62…70°).
  The plan's test hard-coded the old knee range; it now reads params.
- Effort and speed from the servo specs: STS3215 at the coxa and knee, STS3250 at the femur.
- Each foot carries the real 5.8 g of its TPU cap. MuJoCo would otherwise give a massless foot 7.2 g of
  fake mass.

**Self-collision fix:** the first version collided with itself at rest. The body was one convex shell
that swallowed the six hip brackets: 20 contacts, up to 6.9 kN.
- Now the body and the hip brackets never collide (they sit 0.15 mm apart at the yaw joint by design).
- The body's collision shape is 28 convex pieces, so the femurs and tibias still collide with it
  realistically.
- 107 poses were checked with zero contacts: the stances, the stride ends, every joint limit and the
  gait poses.

**Things to know:**
- MuJoCo ignores contact rules written inside a URDF, so a **MuJoCo user should load `hexapod_cad.xml`**,
  not the URDF. The URDF's header says so.
- The coupled limit (the knee can't fold below 34.5° while the femur is at −60°) can't be written in
  URDF. The gait never goes there.

### 2.7 The build, STEP files, parts list and README (R45, R46)

`python -m cad.build` takes ~4.5 min. It runs every check, and the build exits 1 if any must-pass check
fails, naming the part or check that failed. Each run writes:
- one STEP per printed part, already in print orientation: `cad/out/step/<part>_x<count>.step`
- the whole robot as `hexapod_walk.step`
- the mass report, the URDF/MJCF and renders
- the parts list, rewritten into `cad/README.md`

**Decisions:**
- **When the mass file is rewritten (R45, R46):** only when it is stale, or when this machine has more
  vendor STEPs than the file was built with. OCCT's last-digit noise would otherwise leave a meaningless
  git change after every build. A second build leaves git clean.
- **A failing must-pass check stops the build before it writes any files**, so you never get a STEP of a
  part that failed.
- **The assembly STEP keeps a label for every part.** Without the fix, copies of one part all read back
  with the same name (six "body_spacer_5").

**Parts list highlights:**
- **Filament:** about 2.16 kg PETG and 35 g TPU.
- **Screws and nuts:** 12 × M3×8, 46 × M3×10, 1 × M3×12, 4 × M3×35 and 63 M3 nuts. Plus 4 nuts for the
  arm mount later, listed on their own line.
- **Bearings:** 18 × 623.
- **Bought parts, with which ones are still datasheet boxes:** 12 × STS3215, 6 × STS3250, and the
  electronics.

**Walking video:** `videos/cad_walk.mp4` shows the sim on the CAD masses.
- It walks 0.41 m in 4 s, body steady at 117–118 mm, tilt under 0.13°.
- The busiest servo works at 17% of stall.

### 2.8 Final whole-branch review and its fixes (R47–R50)

The final review found nothing critical and judged all 46 earlier rulings sound. One fix wave addressed
its findings. Now the build passes **112 of 112** must-pass checks; the full suite is 570 passed,
3 skipped.

**What changed:**
- **The servo STEP matters for printing (R47).** The servo pads and the femur are trimmed to the real
  STS3215 shape. Without `STS3215_03a.step` in `cad/vendor/`:
  - the pads come out ~19% smaller and don't fill the housing's recess;
  - the build says so and names the affected parts;
  - the README's Build section now starts with "put the STEP in first".
- **Battery removal is now checked.** A must-pass check confirms the pack slides out past the rear legs
  with the rear legs at coxa 0, as the README tells you to do. It still clears with the rear coxas turned
  up to about 28°.
- **Ground clearance reports the true lowest point (R50):** 100.0 mm at walk, the coxa brackets' idler
  arms. The belly (107 mm) is shown alongside.
- **`params.py` computes the values derived from other values (R49).** Every value is unchanged (258
  checked). Change the arm bolt pattern, for example, and the pad, ribs and spacer walls follow. The
  README has a new "Changing params.py" section.
- **Main README updated.** The sim now takes its masses from the CAD (4.24 kg since the leg redesign and the
  closed-box body; 4.52 then); `total_mass` and `com_forward` apply only in estimate mode.
- **Sim payload:** the default payload sits on top of the CAD body box, which means above the lidar. It
  was hidden inside the box before.
- **Servo bus IDs:** none were defined anywhere, so the README defines them. They follow the sim's
  actuator order: LF coxa = 1, LF femur = 2, LF tibia = 3, … RR tibia = 18. Set each before assembly;
  they all ship as ID 1.
- **Smaller safeguards:**
  - a check run with an error now shows a failed row instead of crashing;
  - a check that your STS3250 measurements reach the bracket's rear clearance;
  - a guard that handles odd vendor STEPs (several solids, or no volume) before the Jetson and D500
    files arrive.
- **README wording:** brim ≤ 3 mm on the 249 mm plates (the auto 5 mm brim won't fit the bed), what
  "strap" means, how the fuse and Jetson are held.

---

## 3. Left open by this run (small, nothing blocks printing the body)

- **Four values in `params.py` are still typed-in numbers.** Their comments say they follow `MIN_WALL`:
  - `BODY_BOTTOM_RIM` 6 and `DECK_WEB` 6 (2 × MIN_WALL);
  - `BODY_BOTTOM_THIN` 4 and `BODY_SPACER_T` 4 (MIN_WALL + 1).

  They are correct today. If you change `MIN_WALL` they won't follow, and the params docstring and the
  README's "Changing params.py" claim they do. The fix is four one-line formulas. The final fix round had
  no second pass, so I'm leaving it here for you instead of patching it unreviewed.
- **Error reporting:** when a check crashes, the build shows a failed row but no traceback. Add a stack
  trace if you ever debug a check.
- **Multi-body vendor STEPs:** if the Jetson or D500 STEP arrives as several bodies that can't be fused,
  the loader keeps the largest body and warns you. The clearance checks then ignore the rest. Check the
  warning when you add those files.
- **Stale wording in code comments** (not the README):
  - `params.py` and `body.py` still mention a lidar seated on the deck without a mast;
  - `params.py` and `deck.py` still say "the kit's own screws";
  - the root README's example `--payload-pos 0.05 0.02 0.08` puts the payload inside the body box.

## 4. Still open from checkpoint 2 (nothing changed)

- **Lidar at the rear** (−80, 0), behind the Jetson.
  - Its scan clears everything, and the arm blocks ±17° of it.
  - It sits on the deck's ~89 mm rear overhang with the kill switch. That overhang's stiffness and
    vibration aren't analysed.
- **Plates at 249 mm:** right at the P1P's 250 mm usable bed. Expect a real warping risk in PETG; use a
  brim and an enclosure or draft shield.
- **Servo adapter:** likely ~2 bus ports for 6 leg chains. You'll need a bus hub or spliced leads.
  Please confirm your board.
- **XT60:** unplugged from under the robot.
- **ESP32:** under the deck, next to the Jetson.

## 5. Only you can provide

- **Jetson Orin Nano STEP:** needs an NVIDIA login. Put it in `cad/vendor/` and regenerate the mass
  file. Its size is an estimate until then.
- **LDROBOT D500 3D model:** say yes in chat and I'll download it. Its size and scan height
  (`D500_SCAN_H` 24 mm) are estimates.
- **STS3250-C002:** its drawing or caliper measurements. The femur servo is a placeholder modelled on the
  STS3215 until then.
- **A Feetech bus lead and plug:** measured, to confirm the cable envelopes.
- **The Waveshare adapter:** its bus port count.

## 6. Every ruling, one line each

R36–R50 were made while you were away. Section 1 and section 2 above give each one's cost and how to
undo it. R1–R35 came earlier, and their main ones were shown at checkpoints 1 and 2. R51–R66 are the leg
redesign's (2026-12-04 and 05), in [section 7](#7-the-leg-redesign-r51r66). R67 is the 210 mm tibia, in
[section 8](#8-the-210-mm-tibia-r67). The last row is the top plate's part of the arm's pan turntable (2026-12-12),
whose own calls are in
[the arm's decisions, section 20](2026-12-02-so101-arm-decisions.md#20-the-pan-turntable-2026-12-12).

| # | Decision |
|---|---|
| R1–R9 | Pre-flight: shared helpers live once (density, servo sizes); nut flats ⟂ x; the controller does downloads; mass checks join the check table; units rule; keep the three checkpoints; low-stance clearance asserted by consistency; work on `cad` in the main checkout. |
| R10 | Stance tolerance 0.75° (plan arithmetic slip). |
| R11 | STS3250 = parametric placeholder from STS3215 numbers until measured (your call). |
| R12 | Keep the 623 bearing idlers (your call). |
| R13 | Servo case screws: Ø2.4 clearance holes (2.2 since R74) for the supplied M2 self-tappers, not in the BOM. |
| R14 | Femur prints on its support-free face; bearing seats get a teardrop roof. |
| R15–R17, R20, R24 | Named thin-wall exceptions set by the servo or bearing (623 spacer boss, hub inner wall, case-screw pads, horn cheek, nut-slot faces); idler cheeks 7 mm. |
| R18 | Hip pitch stack centred on y = 0. |
| R19 | Hub holes become slots; horn centre screw goes in last. |
| R21 | Every idler-axle nut in a side-loaded captured slot. |
| R22 | 0.3 mm assembly play at each hub face. |
| R23 | Assembly order: axle screw, horn screws, then the centre screw with medium threadlocker (one made for plastics since R74). |
| R25 | Knee-lead protection solved in the leg task. |
| R26 | Knee range 28–160° (tibia clears from 27.1°; the gait needs ≥ 33°). |
| R27 | Femur −60° with knee < 34.5° is a documented coupled limit (the gait never goes there). |
| R28 | Open lay-in cable slots, so stock pre-crimped Feetech leads fit. |
| R29 | Battery travel is whatever the structure allows (was 31.5 mm, now 34 mm). |
| R30 | Extra part: 6 servo back-gap pads. |
| R31 | Kill switch on its own rear-facing mount. |
| R32 | Lidar at (−80, 0) behind the Jetson. |
| R33 | Four nut bosses under the top plate for the deck posts. |
| R34 | Adjacent-leg check split (superseded by R36 at ±42°). |
| R35 | Check run ~4–5 min, accepted for full coverage. |
| R36 | Coxa ±42° (your call); all adjacent-leg checks must pass. |
| R37 | Battery rail extended to 34 mm. |
| R38 | Centre-of-mass fixes move components, not the lidar. |
| R39 | Fuse stays by the XT60; no-arm centre-of-mass limit 15 mm. |
| R40 | Four sim tests on the estimate path; the plan's box-inertia unit slip fixed. |
| R41 | Stiffness load from the real robot with the arm (43.7 N). |
| R42 | Stiffness samples every 0.5 mm; bending stress reported. |
| R43 | Femur neck kept; it prints flat, ~5× margin along the layers. **Superseded** by [R59](#79-the-femurs-neck-stays-the-peak-r59-supersedes-r43): under LC3 the neck is the peak, at ×1.00. |
| R44 | MuJoCo model: body–hip-bracket contacts excluded; body collision split into 28 convex pieces. |
| R45 | The build rewrites the mass file only when it is stale (no git churn from OCCT noise). |
| R46 | …or when this machine has more vendor STEPs. A failing check stops the build before it writes any files. The assembly STEP keeps a label for every part. |
| R47 | Print parts stay trimmed to the real servo STEP. The build and README flag a missing STEP. |
| R48 | Servo output-end location deferred to the STS3250 femur rework; listed first in the README. **Closed** by [R60](#710-how-the-servos-are-held-r60-closes-r48): crush ribs and the belly plate. |
| R49 | Derived params computed from their formulas (values unchanged); "Changing params.py" in the README. |
| R50 | Ground clearance rows report the true lowest point (100.0 mm at walk), not the belly. |
| parked | Four `MIN_WALL`-derived literals left in `params.py` (section 3). |
| R51 | Leg redesign: load cases LC1–LC3 and allowables by layer direction ([7.1](#71-load-cases-and-allowables-r51)). |
| R52 | Two-piece tibia, a yoke and a lattice shank butted at s 85 on a key and two M3 × 16 (your call to keep it; [7.2](#72-your-call-the-two-piece-tibia-and-its-butt-joint-r52)). |
| R53 | Belly plate: your (a), built with one M3 heat-set insert, a hinge lip and an ear; your M3 × 6 and 5 × 4 inserts ([7.3](#73-your-call-the-belly-plates-fixing-r53)). |
| R54 | A 45° hull on the spigot's bed side; the cap's socket follows; cap wall 2.49 mm ([7.4](#74-the-spigots-hull-and-the-caps-socket-r54)). |
| R55 | The gripped knee servo's housing counts in torsion; the LC2 sideways row is judged with it ([7.5](#75-the-knee-servos-housing-counted-in-torsion-r55)). |
| R56 | Stiffness: unit-load deflection, stations in series, stress at the weakest sample ([7.6](#76-the-stiffness-method-r56)). |
| R57 | The LC2 gate takes the plate fused over its anchored span; the ear-only lower bound is reported ([7.7](#77-the-lc2-gates-model-and-its-bracket-r57)). |
| R58 | Belly plate retention at LC3 by end bearing; its named thin walls; the ear's crush ribs crush 0.1 mm, so the rebate's stop holds even if its root takes all ([7.8](#78-the-belly-plates-retention-at-lc3-and-its-thin-walls-r58)). |
| R59 | The femur's neck stays the peak; the plate can't reach it. Supersedes R43. Since bar A (R64) it passes LC3 by ×2.34 ([7.9](#79-the-femurs-neck-stays-the-peak-r59-supersedes-r43)). |
| R60 | Crush ribs hold the knee servo, the STS3250 and the coxa servo (a two-cheek cradle). Closes R48 ([7.10](#710-how-the-servos-are-held-r60-closes-r48)). |
| R61 | Tibia departures from the spec: a slimmer lattice, a 6.2 mm end block, 62° idler-face diagonals, nut channels print-up ([7.11](#711-the-tibia-where-the-build-departs-from-the-spec-r61)). |
| R62 | Coxa bracket: a pentagon roof window, 76.9 g against the spec's 73 (77.6 with R65), the buttress's edges square ([7.12](#712-the-coxa-bracket-r62)). |
| R63 | Mass: 30.5 g less per leg, against the spec's goal of about 50 ([7.13](#713-mass-against-the-specs-goal-r63)). |
| R64 | Your call: bar A, a 3.5 mm bar closing the knee's plug window below; the neck's LC3 margin ×1.00 → ×2.34 for 0.3 g ([7.14](#714-your-call-bar-a-under-the-plug-window-r64)). |
| R65 | Your call: the coxa bracket's corner filleted under the horn arm (option A) and its case screws made the stiff path; its weakest spot ×0.46 / ×0.63 → ×0.57 / ×0.79 for 0.7 g ([7.15](#715-your-call-the-coxa-brackets-corner-and-its-case-screws-r65)). |
| R66 | Main merged in (your call); the coxa servo's cradle ported unchanged onto the closed-box top plate, its cheeks hanging free (no wall within 24.2 mm of a hip axis), 3.0 g of ASA; this branch's crush-rib module builds main's arm ribs identically ([7.16](#716-main-merged-in-the-coxa-servos-cradle-on-the-closed-box-body-r66)). |
| R67 | Your call: the tibia 210 mm (approach A); the low stance 85 / 110, the knee from 26°, R27 at 36.5° set by the body, the sideways target 2.6 mm, and 4.2 mm chords for the 17 mm bridge rule; the knee's load in the sim 92.6 → 84.1 % of its sustained limit, 87.8 with the knee free past its 26° stop, which it meets mid-swing; the stop kept, your call ([8.1](#81-your-call-the-tibia-30-mm-longer-r67)). |
| Arm pad (pan turntable) | The arm pad takes the pan turntable unit: a window through it (x 50.0 to 102.4, y −24.1 to 30.1, `cad.turntable.window()`) that the bare pan servo passes straight down through, `SERVO_CLEAR` all round; six nut pockets under it, one under each of the unit's M3 × 12 flange bolts at (107, ±28.5), (90, ±33) and (73, ±28.5), in place of the arm base's four; and no 20 mm cable hole (`ARM_PASS_D` removed): the pan servo's leads come up the unit's carrier instead. The pad's thickening now follows the unit's flange outline, clipped at the body's front face (x 118). The top plate is 0.7 g lighter (`body_top` 194.7 g in the BOM, the torso 1923.3 g) and must be reprinted. At the pick the pad twists 0.0362 deg/(N·m), stiffer than the 0.0475 before (its baseline, the goal's, is 0.3034), and the body's twist is 37.02 N·m/deg (36.48 before); the structure 371.7 g (372.4). |
| R72 | Your call: the foot spigot's point cut 2.9 mm short and the TPU caps printed solid; 5.8 mm of TPU under the tip (2.8), 11.8 g on the robot; the rest pad in a print class of its own ([13.1](#131-your-call-a-blunt-spigot-under-a-solid-cap-r72-2026-12-28)). |
| R73 | Your call: the legs in ASA, as you print them; 158 g off the robot, the foot's sideways give 2.48 → 2.29 mm, the tripod's femur under its limit with the bottle (99.5 %); the shank joint's nuts 7 % over ASA's allowable at stall, accepted and held there ([14.1](#141-your-call-the-legs-print-in-asa-r73-2026-12-28)). |
| R74 | Your call: snug screw holes (2.2 and 3.2 mm), the femur's plug window rounded at 2 mm, 20-tooth gripper gears with rounded roots, and a threadlocker made for plastics ([15.1](#151-your-call-snug-screw-holes-a-rounded-window-20-tooth-gears-r74-2026-12-29)). |

---

## 7. The leg redesign (R51–R66)

Date: 2026-12-04. Branch: `leg-redesign`. Companion to the leg redesign's spec
(`2026-12-02-leg-redesign-design.md`) and plan (`../plans/2026-12-02-leg-redesign.md`).

The redesign rebuilt the femur, the coxa bracket and the tibia, which is now two prints: a yoke and a lattice
shank. It added a belly plate under the femur's knee box and a cradle round each coxa servo, and it judges the leg
under three load cases. Entries marked "your call" are your decisions; the rest were made during the run. Each
gives what was decided and why, and what it costs if it is wrong.

**Status:**
- `python -m cad.build` passes 148 of 148 must-pass checks, and 37 of 41 reported rows (with main merged in, R66,
  2026-12-05). The four misses are the known ones: battery travel 34 of 60 mm, ground clearance 74 mm at the low
  stance, the arm's pan servo plugs, and the closed-box body's structure mass (385.9 g against at most 346.5; the
  user chose twist over mass).
- The full test suite gives 1057 passed, 2 skipped, no warnings (2026-12-05).
- Main is merged into this branch; nothing is merged into main or pushed; that's your call.
- Since R67 ([section 8](#8-the-210-mm-tibia-r67)) the tibia is 210 mm: this section's figures are the 180 mm
  tibia's, and section 8 sets them against the 210 mm one's.

**The old leg and the new, on the same model.** The old leg's figures are Task 3's baseline, measured before any
part changed (spec §5's hand figures in brackets). Each leg is loaded with its own robot's governing force. Since
main's merge (R66) the new leg's robot is the one on the closed-box body; on the old body the new leg read 39.0 N,
LC1 0.311 / 0.280 mm and the tibia's LC2 peak 2.15 / 2.07 MPa, the rest as here.

| | Old leg | New leg | Criterion |
|---|---|---|---|
| The governing foot force (R41) | 40.4 N | 38.4 N | |
| LC1 foot deflection, walk / low | 0.157 / 0.266 mm | 0.306 / 0.276 mm | ≤ 1 mm, hard; target ≤ 0.5 |
| LC2 sideways, the knee servo's housing counted | — (nothing grips it) | 1.56 / 1.67 mm | ≤ 2 mm target, reported |
| LC2 sideways, not counted | 6.40 / 5.67 mm (6.07 / 5.38) | 5.56 / 5.18 mm | |
| LC2 peak, femur, walk / low | 12.65 / 14.17 MPa, the neck | 11.30 / 10.72 MPa, the neck | 15.67, hard |
| LC2 peak, tibia | 1.48 / 1.28 MPa | 2.14 / 2.06 MPa | 4.67, across the layers |
| LC3 peak, femur | 31.22 / 30.55 MPa, the neck | 13.39 / 11.83 MPa, the neck | 31.33, hard |
| LC3 peak, tibia | 4.12 / 4.07 MPa | 4.55 / 4.55 MPa | 9.33, across the layers |
| Lattice buckling at LC3 × 1.5 | — | ×5.2 (chords), ×6.2 and ×7.6 (diagonals) | the Euler load over LC3 × 1.5 ≥ 1, hard |
| Shank joint at LC3 | — | the nuts bear 24.6 MPa | 31.33, hard |
| Printed per leg | 279.7 g | 249.2 g (−30.5) | about 50 g less |
| The robot without the arm | 4518.8 g (4422.2 on the closed-box body) | 4242.1 g on the closed-box body (−180.0) | |

### 7.1 Load cases and allowables (R51)

**Decided** (spec §4): the leg is judged under three load cases, at the walk and low stances.

| Case | Foot forces | Check |
|---|---|---|
| LC1, standing and walking | the governing force, vertical: the heaviest foot with the arm stowed, ×2 for shock (R41) | deflection ≤ 1 mm, hard, as before |
| LC2, bumpy ground | LC1 plus 16.3 N sideways, twice the sim's peak of 8.13 N | stress ≤ the fatigue allowable, hard; sideways deflection ≤ 2 mm, reported |
| LC3, the stall envelope | both pitch servos at stall (STS3250 4.90 N·m, STS3215 2.94 N·m) in all four sign pairs, plus the coxa's side-load cap (17.8 N walk, 16.3 N low) | stress ≤ the ultimate allowable, hard; the lattice's buckling at LC3 × 1.5, hard |

**Allowables,** by the print's layer direction:

| | Along the layers | Across them |
|---|---|---|
| Printed PETG | 47 MPa | 14 MPa |
| Fatigue (LC2): ÷ 3 | 15.67 | 4.67 |
| Ultimate (LC3): ÷ 1.5 | 31.33 | 9.33 |

- Stress is σ_eq = √((σ_in + σ_lat)² + 3τ²).
- Every main load path bends along the layers, except the tibia's cheeks and the shank joint's bearing faces. Those
  keep the across values.

**Why:** the old checks looked at the vertical load only, against one 14 MPa. The stall torques are a ceiling: no
foot load can pass them without back-driving a servo. The sideways load is the one the old leg was soft under.

**If you'd rather:** the factors and strengths are constants (`LATERAL_FACTOR`, `FATIGUE_FACTOR`,
`ULTIMATE_FACTOR`, `PETG_STRENGTH_ALONG_MPA`, `PETG_STRENGTH_MPA`); every row follows.

### 7.2 Your call: the two-piece tibia and its butt joint (R52)

**Decided:** the tibia is two prints, butted end to end at s 85 (`TIBIA_JOINT_S`).
- **The yoke** (`tibia`), from the knee to s 85, prints on its front face as before.
- **The lattice shank** (`tibia_shank`), from s 85 to the foot, prints on its horn-side face: four 4 mm chords, with
  diagonals in all four faces. It tapers from 26 × 24 mm to 18 × 18.
- **The joint:** the shank's seam face butts on the yoke's end.
  - A 12 × 4 × 3 mm key on the seam face sits in a pocket in the yoke, a slip fit (`TIBIA_JOINT_KEY`).
  - Two M3 × 16 run along the axis, 14.1 mm apart, down the yoke's channel into nuts in slots in the shank's top
    block, a washer under each head.
  - The "strength: shank joint (LC3)" row checks it: at worst 420 N a bolt (LC3 walk 1), its nut bearing 24.6 MPa
    and its washer 14.3, of 31.3 along the layers.

**Why** (spec §6.1): it is the only support-free way to the full curve and the lattice.

**Your decision (2026-12-04):** keep it, after being offered one piece printed with supports (on its side, a
support block of about 49 mm under the far cheek).

**What it costs:** two prints and two bolts per leg, and a joint to re-check after the first hour of walking: PETG
creeps under a bolt's preload. The README's assembly says so.

### 7.3 Your call: the belly plate's fixing (R53)

**The plate** (spec §7.1, R48's locating floor): 3 mm of PETG under the knee servo, x 81–116, closing the femur's
knee box from below. It goes on last: servo, plug and lead, tibia, then the plate.

**Your decision (2026-12-04): "(a) Inserts + lip"**, of the three options put to you:
- (a) M3 heat-set inserts in the arm, and a hinge lip in a groove along the plate wall;
- (b) no plate, relying on the gripped housing;
- (c) a snap-in plate, no fasteners.

**What was built, and where it departs from (a) as offered:**
- **One insert, not two, agreed with you at the gate.** Two Ø4 holes don't fit in the arm between the arm-side
  case screw's counterbore and the plug window: only centres at x 94.45–98.12 keep the walls, so two would overlap.
  One insert sits at x 95.45, y 19.9. A local boss on the arm's servo-side face leaves 2.1 mm of skin round it.
- **Your hardware** (your parts sheet):
  - The insert is modelled as yours: M3, 5 mm across, 4 mm long (`HEAT_SET_INSERT_OD`, `HEAT_SET_INSERT_L`). The
    skin round it is measured from its 5 mm outside, which the brass fills once set.
  - You stock M3 screws from 6 to 25 mm, and no 5. So the plate's counterbore is 0.9 mm deep
    (`BELLY_SCREW_CBORE`), and an M3 × 6 reaches the same 3.9 mm into the insert. Its head stands under the plate
    to z −18, 3.0 mm off the tibia at nearest (knee 28°). 5 is no longer in `M3_LENGTHS`.
- **The ear.** On its +y edge the plate has an ear that fills a 2.6 mm rebate in the arm's underside. Four crush
  ribs on the rebate's end faces close on the ear's ends, so it is held along x without play.
- **The lip.** On its −y edge a lip runs in a 1 mm groove along the plate wall's inner face, x 84.5–106, stopped at
  both ends. The lip's ends meet the stops line to line: shave them if a print runs long. The plate goes on lip
  first, tilted about 10° (`BELLY_SWING_DEG`), and swings up into its seat.
- **BOM:** 1 insert and 1 M3 × 6 per leg, 6 of each.

**Why one screw:** the lip's and the ear's ends hold the plate along x by bearing (R58). The screw only holds it up.

**Cost if wrong:** a second fixing, found elsewhere later. A screw on the lip side is the candidate (R57).

### 7.4 The spigot's hull and the cap's socket (R54)

**The problem** (spec §7.2): the shank prints on its horn side. That would leave the foot's round spigot (r 9)
touching the bed along a line, with a band steeper than 45° along its press-fit face.

**Decided:**
- The spigot's bed side gets a 45° hull: the convex hull of the round and a flat in the bed plane.
- The TPU cap's socket is the spigot grown (`spigot_solid`), so it takes the same hull. The cap's outside is
  unchanged.
- **The cap's thinnest wall is 2.49 mm,** not the spec's 2.26. The spec assumed the bed plane at y −9; the shank's
  taper puts it at −8.30. Still over `FOOT_CAP_WALL_MIN` (2.0).
- The cap's cross-bolt now prints as a vertical hole. Its nut slot's roof is a level 5.8 mm bridge.

**Why:** no supports, and the cap still seats as before. The foot and the toe angle are unchanged.

**Cost if wrong:** nothing structural: a slightly thicker TPU wall. The spigot and the cap change together, through
`spigot_solid`.

### 7.5 The knee servo's housing counted in torsion (R55)

**Decided** (spec §7.1): crush ribs grip the knee STS3215 top and bottom, on the top flange's underside and the belly
plate's top at x 90 and 104. Gripped so, its housing helps close the knee box against twisting.
- The model counts it from the far-end wall to the knee axis, as a tube of 2 mm walls at a shear modulus of
  1000 MPa (`STS3215_HOUSING_WALL`, `STS3215_HOUSING_G`). Both are estimates.
- LC2 sideways with it: 1.56 / 1.67 mm, against the 2 mm target (with bar A, R64).
- Without it, the fallback if the ribs are loose: 5.56 / 5.18 mm. The spec's fallback figure was 3.85 / 3.63; it
  assumed four clamping screws on the plate (R57).
- The sideways row is judged with it; the hard strength rows are judged without it (R56).

**Why:** a gripped housing is a structural member. The figure without it is always reported alongside.

**Cost if wrong:** if the ribs print loose or the housing is softer, the foot moves sideways toward the figure
without it. Nothing that must pass depends on it. A sideways push test on the first printed leg (a luggage scale at
the foot, a dial gauge) would confirm the 2 mm; it is a follow-up.

### 7.6 The stiffness method (R56)

**Decided** (the run's rulings, Tasks 2–4):
- **The unit-load method** gives the foot's deflection along the in-plane force and sideways.
  - Along: bending, plus shear where the femur's truss web or the lattice sets a shear stiffness.
  - Sideways: sideways bending and twist.
  - The hard LC1 row uses it from Task 4, so it counts the web's and the lattice's shear and the tibia's bow.
- **Each 5 mm station** takes its samples in series for the deflection (1/I the mean of their 1/I; J from Prandtl
  solves at most 2 mm apart), and its weakest sample for the stress.
- **The LC2 sideways row is judged with the knee servo's housing** (R55), the spec's target. The hard strength rows
  are judged without it.
- **The torsion solver's two test tolerances were loosened** against the textbook formulas: peak shear to 20 %,
  open-channel J to 30 %. Both misses shrink as the raster gets finer. A higher τ errs safe, and only open sections
  (the old tibia) are affected.
- **The twisting shear reads low on thin strips** (the neck study, 2026-12-04). On the femur's 2.1 mm skin strips the
  Prandtl solve's p99 peak, which every row's τ is, reads 11 % low in the far field and 20 % low at the converged
  peak (fine grid, outside 2.1 mm of the re-entrant corners): p99 dilutes the peak, the skin-to-void face halves the
  boundary gradient, and the 0.2 mm raster rounds the flange up. The rows keep the solver's figure. With every row's
  τ raised 20 %, after bar A (R64), the LC2 and LC3 rows all still pass; the lowest are the femur's LC2 rows, at the
  neck: ×1.39 → ×1.16 at walk and ×1.46 → ×1.22 low. LC3: the femur ×2.34 → ×2.00, the tibia ×2.05 → ×1.99. No hard
  LC2 or LC3 row is under ×1.25 as the repo reads it, and none would fail at τ +20 %. Before bar A the neck read
  ×1.00 at LC3 and would have failed (×0.97 by the repo's rule, ×1.09 pointwise).
- **Inside the femur's plate couples** (the hip clevis, s 0–20, and the beam, s 40–80.5) a row takes the couple's
  J and its plates' in-plane shear, 1.5 T / (h A) on the thinner plate (the final review: it took none). That shear
  is about 0.6 MPa at LC3; with it those rows read under 3 MPa of 31.3. Not counted: the plates' in-plane bending,
  about 1.0 MPa at the clevis's root and 1.6 at the beam's ends by hand. A station joins a couple by its centre,
  while its stress is taken at its weakest sample, so one straddling a couple's end mixes the two.

**Why:** deflection is an integral, springs in series; strength is a local peak. Under the first rule, every row its
weakest sample, one low spot's J stood for a whole 5 mm. The old leg's LC2 sideways then read 8.64 / 7.64 mm, 42 %
over the spec's hand figure. In series it reads 6.40 / 5.67, 5 % over.

**Cost if wrong:**
- Stations in series: the hard LC1 row reads 20–40 % lower than R42's rule did: the old leg's 0.16 / 0.27 mm
  against 0.19 / 0.38. The limit is 1 mm. Going back is a few lines in `cad/stiffness.py`.
- The unit-load method in the hard LC1 row: it reads about 0.1 mm differently from the old method. Cheap to revert.
- The LC2 tests: if the housing split is wrong, one test moves back (the without-housing test, now Task 10's).
- The torsion tolerances: the solver over-states an open channel's J by up to about 25 %. That matters only for
  open sections (the old tibia), and makes the old leg's LC2 baseline slightly stiff.
- The sideways row judged with the housing: flip one flag.

### 7.7 The LC2 gate's model and its bracket (R57)

**The question:** how much of the plate counts in the femur's sections. The spec fused the plate on at four
clamping screws. With one screw and slip-fit locks, the plate is held without play only where it is locked.

**Decided:**
- The femur's sections take the plate fused on over its anchored span, x 84.5–106: the groove's span, where the
  keyed lip ends and the ear's crush ribs hold it without play at both ends of each edge.
- The test that the new leg beats the old one sideways without the housing runs on this model.
- A reported row, "belly plate: LC2 sideways, fused over the ear only", gives the lower bound: the plate fused only
  over the screw-held ear, x 91.75–99.15.

| Model | Without the housing, walk / low | With it |
|---|---|---|
| Anchored span (the gate) | 5.56 / 5.18 mm | 1.56 / 1.67 mm |
| Ear only (the lower bound) | 6.47 / 5.98 mm | 1.60 / 1.70 mm |
| The old leg | 6.07 / 5.38 mm, spec §5 (6.40 / 5.67 on Task 3's model) | — |

With the housing, the leg as used, both models are under the 2 mm target.

**Why:** both edges are held without play at both ends, so the truth lies between the two models.

**Cost if wrong:** without the servo's help, the leg could be up to 7 % (walk) and 11 % (low) softer sideways than
the old leg: the ear-only figures against 6.07 / 5.38 (1 % and 5 % against Task 3's 6.40 / 5.67). Figures with bar A
(R64). The fix would be a
second fixing on the lip edge. You were told; it is yours to overturn.

### 7.8 The belly plate's retention at LC3, and its thin walls (R58)

**The check** ("belly plate: retention at LC3", reported): at the stall envelope (LC3 walk 3, a torque of
2606 N·mm), the knee box's shear flow is 1.02 N/mm: 22.0 N along each of the plate's edges over its anchored span.
End bearing holds the plate along x, not friction: the screw's clamp alone gives 20 N.

| Where | Figure | Allowable |
|---|---|---|
| The lip's ends, bearing | 18.1 MPa (+x end), 14.7 (−x) | 31.3 MPa, along the layers |
| The ear's ends, bearing | 1.2 MPa (+x), 0.7 (−x) | 31.3 MPa |
| The groove's +x stop, 1.5 mm of wall before the hub slot: shear-out, its y-load bearing into the wall behind it | σ_eq 7.1 MPa (×1.31) | 9.33 MPa, across the layers |
| The groove's +x stop's face: its side's whole y-bearing, 65 N on 3.0 mm² (it closes first, so it can take more than its area's 16.7 N) | 21.6 MPa | 31.3 MPa, along the layers |
| The rebate's +x stop, 2.3 mm before the plug window: since bar A (R64) the end of the bar under the window, held by its root and by the bar. The ear's 22.0 N and its two crush ribs' standing preload, 42.7 N (2 × 0.427 mm² crushed 0.1 mm × 50 MPa, unrelaxed), its root taking 0.56 and 0.76 of them by stiffness | σ_eq 5.8 MPa (×1.61); 2.3 without the preload | 9.33 MPa |
| The same stop, its root taking every x-load (none along the bar): the bound on that stiffness share | σ_eq 8.4 MPa (×1.11) | 9.33 MPa |
| The bar under the plug window: the stop's x-loads whole, and its face's 27.5 N of the couple in bending | 3.4 MPa | 31.3 MPa, along the layers |

- **The crush ribs' preload is counted** (the final review, F1): each rib's crushed area, measured on its section in
  the face's plane, at `CRUSH_RIB_FLOW_MPA` 50, about printed PETG's yield (an estimate; creep relaxes it). Before
  bar A the stop was a stub held by its root alone: 6.0 MPa without the preload, 17.6 with it, a miss (both with
  that state's 13.7 N of the couple on its face).
- **How the stop is modelled now.** The bar joins the stop's whole +x face, so the stop is no longer a cantilever.
  The ear's end and the ribs push on it; its root and the bar share the push by stiffness (the root a cantilever
  whose end the bar keeps from turning, in shear and bending; the bar along its length). That gives the root 0.56
  of the ear's push and 0.76 of the ribs'. A 2D plane-stress check (scratch) gave 0.34 and 0.46, with almost no
  bending at the root, so the row errs safe. The bar is also checked as if it took all of both.
- **The ribs on the rebate's ends crush 0.1 mm, not 0.2** (`BELLY_EAR_CRUSH`, Task 12, 2026-12-04). At 0.2 their
  preload was 75.9 N and the stop read ×1.08 on the stiffness share above, which is a hand model: with the root
  taking everything it read 12.7 MPa, and with its end free to turn 11.7, both misses, and the share's own figure
  failed at a flow pressure of about 55 MPa (the final re-review). At 0.1 the preload is 42.7 N: ×1.61 on the share
  (failing past about 97 MPa), and the row now holds the stop to the bound as well, the root taking every x-load
  (8.4 MPa, ×1.11, failing past about 60 MPa). With the share but the stop's end free to turn it reads 7.7 (failing
  past about 68 MPa). Only both at once, the root taking all with its end free, as with the window open below, would
  miss (11.3); the bar rules that out. Each rib still stands 0.1 mm into the ear's end across its 0.15 mm slip, so
  the ear is held along x without play; the crush check stays exact. A root fillet was not added: the ribs run the
  rebate's full 2.6 mm height to its ceiling (a rib needs more than its 2 mm lead-in), so a fillet there would bury
  their bearing ends.
- **The figure is nominal.** Stresses in `cad/` carry no stress-concentration factor, and the root meets the
  rebate's ceiling in a sharp inside corner.
- The plate's in-plane couple is taken as y-bearing either side of the screw. The 45° hinge faces are left out,
  which errs safe. The faces the plate's +y edge bears on are measured on the solids, as the ends are: the pad's,
  and past the ear one unbroken face (the stop's, the bar's under the window and the arm's past it), shared along
  x.

**Named thin walls** (in the femur's and the plate's docstrings):
- 1.45 mm under the plate-side lower case screw's through-hole, where its pad is trimmed to the plate's top;
- the groove's top, 1.2 mm (diagonally) off that screw's counterbore;
- the rim the plate's counterbore leaves round the screw's head, 0.65 mm along x;
- on the load path, and checked by this row: the groove's 1.5 mm stop and the rebate's 2.3 mm stop;
- the insert's 2.1 mm skin round its 5 mm outside, under `MIN_WALL` (3.0).

**Cost if wrong:** a local thickening where a wall cracks.

### 7.9 The femur's neck stays the peak (R59; supersedes R43)

**What R43 said:** keep the neck. Under the vertical load alone it had a margin of about 5 along the layers.

**What the load cases show** (before bar A): the neck, s 110.25 (where the knee hub's hole meets the plug window), is
the leg's peak in every case.
- LC3: 31.22 MPa at walk and 30.55 low, of 31.33 (×1.00 and ×1.03).
- LC2: 12.59 and 13.99 MPa, of 15.67 (×1.24 and ×1.12).

**Decided:** the plate can't reach it. No fixing fits past x 110.5: the plate's hub slot and the plug window leave no
wall to fix it to. So the sections leave the plate out past x 106, and the neck is as before. Task 4's top-edge
chamfer stops short of the neck so as not to tip it.

Before bar A the hard LC3 row passed by about 0.4 % at walk; with it, by ×2.34 (the update below). The femur
prints flat, so the neck bends along the layers.

**Next:** a separate neck-strengthening option will be put to you after this plan. Until then, any change that
weakens the neck fails the hard LC3 row.

**Update (2026-12-04): your bar A** ([R64](#714-your-call-bar-a-under-the-plug-window-r64)) closes the plug window
below, so the neck has a bottom chord. The neck is still the femur's peak, at the same s 110.25, but now by its
twist rather than its bending: LC3 13.39 MPa at walk and 11.83 low (×2.34 and ×2.65), LC2 11.30 and 10.72 (×1.39
and ×1.46), now its lowest margin; the leg's lowest hard strength margin is the shank joint's nuts, ×1.27 at
LC3.

### 7.10 How the servos are held (R60; closes R48)

R48 deferred the fix for servos held only by their far-end case screws to the femur rework: walls at the output
ends, a locating lip at the knee cavity, a cradle round the coxa servo. The redesign answers all three with crush
ribs and the belly plate. The ribs are the arm-grip work's form (`cad/parts/crush_rib.py`), each standing
`FIT_CRUSH` (0.2 mm) into the housing, so they grip it.
- **The knee STS3215:** opposed ribs in z, on the top flange's underside and on the belly plate's top, at x 90 and 104
  (`KNEE_RIB_X`). The belly plate is the locating floor.
  - None on the arm's face: the far-end case-screw pads already hold the housing's back, and a rib there would print
    lying down.
  - None at the output end: the back gap holds the idler horn, the axle boss, the nut channel and the plug.
- **The STS3250 in the coxa bracket:** ribs on the pocket's roof and floor, running along the slide-in, their
  lead-ins at the entry end.
  - They are placed on the STS3250's placeholder geometry, every number UNVERIFIED until you measure the servo. The
    row names the placeholders.
- **The coxa STS3215:** a cradle under the top plate. Two opposed cheeks, one beside each of the housing's flat side
  faces at its output end, each with a rib.
  - Not a closed ring: a wall across the output end would start in mid-air over the plate's hub slot, a 25 mm bridge
    (the rule is 17).
  - **Not modelled:** the cheeks' strength under the servo's sideways load (a 3 × 8 mm root, 8 mm tall, bending
    across the layers), like the bracket's.
- Their rows are hard, and pass: the knee servo's 2 ribs over it and the belly plate's 2 under it (and 4 on the
  plate's ear), the STS3250's 2 and the cradles' 12, each within 10 % of its designed crush.

**Cost if wrong:** a reprint of the part whose ribs come out loose or tight. The STS3250's measurements still gate
the final hip box, the bracket's windows and its ribs. If the coxa servo's two open cheeks don't hold it, a cradle
redesign.

### 7.11 The tibia: where the build departs from the spec (R61)

- **The lattice is slimmer than the spec drew,** to meet its 62 g and its swing target:
  - chords 4 mm (spec 5), diagonals 3 × 3 mm (spec 5 × 3), side-face diagonals at 62° (spec 60);
  - 62° is forced by the 17 mm bridge rule with 4 mm chords;
  - its members still take at least 5.2 times their LC3 force × 1.5 before they buckle.
  - Cost if wrong: a heavier lattice, and the 62 g missed.
- **The yoke's end block is 6.2 mm** (`TIBIA_END_BLOCK`), its bolt heads at s 78.8, inside the spec's approximate
  s 77–97.
  - A build guard pins it at least the key pocket's depth plus `MIN_WALL`, and the bolt still engages its nut fully.
  - Cost if wrong: about 1.1 g to find in the shank instead.
- **The front and back faces' diagonals are at 62°, not 50°** (`SHANK_FB_DEG`), with a level wedge, up to about
  3 mm and about 1 g, under each idler-face member.
  - The symmetric taper tilts the idler face 8° off the bed. At 50°, the idler chords would rest on nodes 35 mm
    apart, a bridge over the 17 mm rule.
  - Cost if wrong: 3 % less shear stiffness in those faces (torsion), and about 1 g.
- **The joint's nut channels open print-up** (+y, the idler face) instead of out the back: no roof to bridge.
  - Cost if wrong: two nut slots show on the idler face (looks).

### 7.12 The coxa bracket (R62)

- **Its roof window is a pentagon,** not triangles: as triangles it would bridge 17.29 mm, over the 17 mm rule.
- **It weighs 76.9 g,** down from 85.5, against the spec's hand estimate of about 73. Its test's limit is 78. With
  R65's fillet and case-screw fix, 77.6 g.
- **The buttress's sloping edges stay square.** An R3 round would remove material the spine-and-buttress test
  probes, and the spine and buttress are the bracket's unmodelled load path. Cost: a cosmetic edge.
- **Its strength isn't modelled,** as before: no load case reaches the spine, the buttress or the roof. A study
  since has measured it once ([R65](#715-your-call-the-coxa-brackets-corner-and-its-case-screws-r65)).
- Its windows and ribs are drawn from the STS3250's placeholder: final once you measure it.

### 7.13 Mass against the spec's goal (R63)

The spec aimed for about 50 g less per leg, about 0.3 kg off the robot, and about 30 % less swing inertia in the
tibia about the knee.

| Part | Old (g) | New (g) | Spec's estimate (g) |
|---|---|---|---|
| femur | 110.6 | 99.7 | about 97 |
| belly plate | — | 4.5 | about 4 |
| coxa bracket | 85.5 | 77.6 | about 73 |
| tibia (the yoke) | 77.9 | 38.4 | about 57 for both pieces |
| tibia shank | — | 23.3 | |
| foot cap, TPU | 5.8 | 5.7 | |
| **Printed, per leg** | **279.7** | **249.2** | |
| Per leg with its servos (the mass file's coxa, femur and tibia links) | 409.2 | 378.7 | |
| The robot without the arm, on the closed-box body (R66) | 4422.2 | 4242.1 | |

The parts are rounded to 0.1 g; the totals are the mass file's.

- **The goal is missed.** Each leg is 30.5 g lighter, not about 50: 19.5 g short (bar A, R64, put 0.3 g back on
  the femur, and R65's fillet and screw fix 0.7 g on the bracket). The robot loses 180 g, not about 0.3 kg: 183 g
  off the legs, less the 3.0 g of ASA the body's six cradles add (on the old body, 4518.8 → 4339.1 g, the cradles
  3.3 g of PETG).
- **Where it went:** every part came out heavier than the spec's hand estimates. The femur, tibia and bracket weigh
  239.0 g against the spec's about 225 (274.0 before), and the plate adds 4.5 g.
- **The tibia's swing** (the yoke and shank about the knee) is 0.750 of the old one's: 25 % less, against the spec's
  "about 30 %". Its test asks for no more than 0.8.
- **The stiffness targets are met:** LC1 0.31 / 0.28 mm (target 0.5); LC2 sideways 1.56 / 1.67 mm with the housing
  (target 2), 5.56 / 5.18 without (the old leg's 6.40 / 5.67).

### 7.14 Your call: bar A under the plug window (R64)

**The question** (R59's "next"): the femur's neck, s 110.25, where the knee plate's hub slot meets the arm's
bus-plug window, passed LC3 by 0.4 % at walk. The neck study (2026-12-04) found that figure was two errors
cancelling: the solver reads the twisting shear about 20 % low (R56), and the repo's rule adds stress peaks from
different points of the section, which reads high. Before the bar, at the build:

| LC3, PETG 5 walls | Walk | Low |
|---|---|---|
| The repo's rule, as built | 31.22 MPa, ×1.004 | 30.55, ×1.026 |
| The repo's rule, the shear corrected | ×0.97 | ×1.00 |
| Pointwise, the shear corrected | ×1.09 | ×1.11 |

Short of the ×1.15 the study aimed for. The study weighed three fixes: A, a bar under the window; B, a narrower
window; C, a shorter one.

**Decided (your call, 2026-12-04: "Yes, add bar A"):** the window is cut at its nominal `BUS_PLUG_WINDOW`, 9 × 24 mm
about the plug (z ±12), instead of open through the arm's underside. A 3.5 mm bar (`FEMUR_PLUG_BAR_T`, the knee
box's underside to the window) closes it below, the arm's full thickness, x 101.45–110.45. The window is a slot
closed all round, open to both faces of the arm.

| After the bar, at the build | Walk | Low |
|---|---|---|
| LC3, the femur's peak (still the neck, now its twist) | 13.39 MPa, ×2.34 | 11.83, ×2.65 |
| LC3, with τ + 20 % | ×2.00 | ×2.28 |
| LC2, the femur's peak (the neck) | 11.30 MPa, ×1.39 | 10.72, ×1.46 |
| LC2, with τ + 20 % | ×1.16 | ×1.22 |
| LC1 foot deflection | 0.311 mm (was 0.316) | 0.280 (0.309) |
| LC2 sideways, without / with the housing | 5.56 / 1.56 mm (5.60 / 1.57) | 5.18 / 1.67 (5.22 / 1.67) |

The study's own figures for A, on its scratch copy: ×2.11 / ×2.40 at LC3 with its corrected shear, ×2.21 / ×2.56
pointwise.

- **Mass:** femur 99.7 g (+0.28), under the 100 g test; +1.7 g on the robot.
- **Printing:** the bar's window-side face is a 9 mm flat bridge (the femur prints upside down), within the 17 mm
  bridge rule; a pointed roof won't fit, the plug comes within 1.9 mm. The support-free scan passes.
- **Re-checked with the bar built in:** the plugs going on after the servo (both ports), the knee lead laying in
  before the servo and its groove, the femur's lay-in stations, the servo fit, the nut slot, the rider and the tibia
  going on, the knee's whole range against the femur's end (the tibia comes 1.15 mm from the bar at knee 28°, the
  gap it already keeps to the arm's face), the belly plate's fit, swing and screw path, adjacent legs (2.63 mm walk,
  7.91 low, unchanged). All pass.
- **The belly plate's rebate stop** is now the bar's end, held by its root and the bar
  ([R58](#78-the-belly-plates-retention-at-lc3-and-its-thin-walls-r58)): with the ear's crush ribs' preload counted
  at full flow pressure it read ×1.08, where as a stub it would miss. Since their crush was halved to 0.1 mm (Task
  12) it reads ×1.61, and ×1.11 with its root taking every x-load.
- **A test pins it:** the window's bottom closed by the bar (its extent and volume, the window above it empty), so it
  can't be reopened silently.
- **The spec's note is superseded:** spec §5 said the window "stays open below until the plate goes on". The plug
  path never used the open bottom: the lead lays into the window from inside the servo pocket and the plug goes on
  along its pins through the window's sides. Nothing passes through the closed window. Worth one dry fit on the first
  print.

**Cost if wrong:** if a plug won't go on, the bar is the change to undo: `FEMUR_PLUG_BAR_T` and one line in
`femur.py`'s window cut; the neck then goes back to ×1.00.

### 7.15 Your call: the coxa bracket's corner and its case screws (R65)

**The question** (the final review's minor; R62 left the bracket's strength unmodelled): the neck study's hand check
read the windowed bracket at about ×0.42 at LC2 in its spine. A study (2026-12-04) checked that two ways, on this
branch's bracket and on main's old one, under this branch's load cases:
- **2-D slices:** Prandtl torsion and bending on cuts through the spine and the box, at the 3-D model's support
  heights.
- **3-D voxel FE:** 0.5 mm hexahedra (about 0.47 M), the walls' skin only (5 × 0.42 mm), isotropic PETG, solved on
  a GPU (about 17 minutes a variant); stress averaged over a 2.1 mm cube, judged across the layers (the bracket
  prints on its plate face, its layers y-planes) and along them. A local FE of the STS3250's roof strip besides.

"×" is the allowable over the stress (LC2 ÷ 3, LC3 ÷ 1.5 of PETG's 14 MPa across the layers).

| Weakest spot (3-D FE) | This branch's bracket | Main's old bracket | A (built) |
|---|---|---|---|
| Across the layers, LC2 / LC3 | ×0.46 / ×0.63 | ×0.47 / ×0.64 | **×0.57 / ×0.79** |
| Along the layers, LC2 | ×0.85 | ×0.82 | ×1.07 |
| Mass | 76.9 g | 85.5 g | 77.6 g |

- **The weakest spot is not the windows:** it is the inside corner where the horn arm's underside meets the spine,
  on its print-top edge, in both brackets (main's has the same corner). The interlayer shear comes from the arm's
  own bending and twist. The windows cost the spine and the box some margin but didn't make the weakest spot.
- **Real factors at the corner** (the strength over the stress) with A: about 1.7 walking (LC2) and 1.2 at stall
  (LC3), against the 3 and 1.5 asked. Before it, about 1.4 and 0.95.
- **No option tested reached ×1.15.** B (the upper spine windows filled, 80.7 g) read ×0.55 / ×0.76; C (B and a
  full-depth buttress, 84.5 g) ×0.63 / ×0.80. With the fillet the peak moves out along the horn arm's edge (x about
  31): the arm's size, set by the femur and servo stack, is the remaining limit.
- **No build row checks the bracket's strength.** The FE takes about 17 minutes on a GPU, so these are the study's
  figures, on the STS3250's placeholder geometry (UNVERIFIED).

**Decided (your call, 2026-12-04: "A with screw fix"),** not the heavier C and not a study of a thicker horn arm:
- **A, the fillet** (`COXA_HORN_FILLET_R` 10, `COXA_HORN_FILLET_DROP` 6): a concave R10 fillet under the horn arm,
  tangent to its underside, down the spine's inner face to 6 mm below the arm (z 32.15; the coxa lead leaves the face
  at z 30.75). It is kept outside r = `COXA_SPINE_X` of the yaw axis, the body's nose disc's clearance, so it is
  nothing at y = 0 and grows toward the two edges, where the hot spots are. The arm's edge round and bed chamfer
  are filled back over it. It prints without supports (its steepest new overhang 39.5°). Its first layer, as built
  with the snug holes: 1605.9 mm² (today's 1553.1; the test asks 1500).
- **A thin flap, kept** (the Task 12 review): fused after the windows, the fillet closes the top 3 mm (z 32.15 to
  35.15) of the upper spine window's inner opening, the spine open behind it: a flap 0.6–2.8 mm thick over y 7–21,
  under `MIN_WALL`. Named as a deliberate thin wall: it is the solid the study's FE judged, it carries no corner load
  (the solid spine and the window's frame back its edges), and it prints as a vertical fin.
- **The screw fix** (the study's §6). The STS3250's crush ribs sit on the roof's end strip, and that strip is weak
  if a rib carries the servo's reaction (108 N at LC2, 136 at LC3): ×0.23 / ×0.36 at today's rib, 58 N/mm stiff.
  So the four case screws, all at the far end, are made the stiff path:
  - **Snug holes,** 2.2 mm (`COXA_CASE_SCREW_HOLE`; were the shared 2.4). Ruling: 2.2 nominal, since a printed hole
    comes out about 0.1 under and the supplied M2 self-tapper's 2.0 thread still clears it, so the screw doesn't
    thread into the bracket and stop its head clamping; the play that let the rib carry the reaction is gone.
  - **4 mm of print under each head** (`COXA_CASE_SCREW_GRIP`; was the shared `SERVO_SCREW_GRIP` 3, which the arm
    base, the top plate, the servo pads and the femur keep): the head's bearing ×1.01 → ×1.35. On the plate that is
    its whole 4 mm, so those two heads sit on its outer face, not counterbored.
  - With the screw group about 1.4 × 10⁶ N·mm/rad against the strip's 58–362 N/mm, the rib takes about 5–25 % of
    the reaction and the strip holds at least ×2.4 at LC2, either torque direction (hand estimates).
  - The ribs' own standing crush preload (as on the belly plate's stop, R58) is left out of that strip check. The
    strip bounds it: 0.2 mm of crush against 58 N/mm is about 12 N, against the servo's 108 N.
  - The extra 1 mm of grip takes 1 mm of each screw's engagement in the servo's case, and the supplied screws'
    length is unverified (R13). The README's bracket step says: check each still bites about 3 mm into the case; if
    not, use M2 self-tappers 1 mm longer.
- **Mass:** 77.6 g (+0.74), under the bracket test's 78.
- **Checked:** every bracket test (the femur's insertion path and range, the servo sliding in, the ribs' grip, the
  coxa servo, the body's envelope, the print pose, the windows' supports and bridges, the counterbores' walls), and
  the body, coxa-lead and adjacent-leg sweeps. New tests pin the fillet near both edges (open on the bracket before
  it), its lowest point, the holes' 2.2 mm and the grip under each head.
- **Print one first:** the README asks you to print one bracket, fit its servos and femur and lever the femur hard by
  hand, looking for whitening or a crack at that corner, before printing the other five.

**Cost if wrong:** a bracket cracking at the corner under the horn arm; the fix then is a thicker horn arm, which
the femur and servo stack sets, or C's extra 7 g. If a printed hole grips its screw's thread, the head won't clamp:
open it with a 2.2 mm drill.

### 7.16 Main merged in; the coxa servo's cradle on the closed-box body (R66)

**What happened** (your call, 2026-12-05: "Merge main first"): main (d928911) came into this branch by one merge
commit, not a rebase. It brought the closed-box body in Polymaker ASA (walls hung from the top plate in place of the
spacer walls), the lidar off (its mast's foot kept as the kill switch's cradle), the hip lobes' cable-loop fan off
(the plates 249 × 246.5 mm), the arm's STS3250 shoulder lift with crush ribs holding its pan servo, and the servos'
rotor inertia 0.028 kg·m². The body's own rulings are BR1–BR47 in `2026-12-02-body-closed-box-decisions.md`; BR47
points here.

- **Who owns what.** The body (plates, walls, lobes, fuse panel, kill cradle), the arm and the sim follow main; the
  leg's parts and checks follow this branch. No constant was changed on both sides: the two sides' `params.py`
  changes touch different names, and both blocks of new crush-rib constants were kept (this branch's
  `CRUSH_RIB_SKEW` and `CRUSH_RIB_FLOW_MPA`, main's arm rib positions; `FIT_CRUSH`, `CRUSH_RIB_W`, `_H` and `_LEAD`
  were added alike on both). Where a file differed on both sides, each took its owner's lines: the top README's and
  `hexapod/config.py`'s text main's, with the merged build's figures; `PART_COUNTS` main's body parts and this
  branch's leg parts; the checks both sides' rows.
- **One crush-rib module.** Both sides grew `cad/parts/crush_rib.py` from the same G1 design. This branch's is the
  superset (a rib's gap, crush and skew; its contact patch and preload; `crush_problems`). With its defaults (gap
  `SERVO_CLEAR`, crush `FIT_CRUSH`, no skew) it builds main's 14 arm ribs to the same solids (0 mm³ apart) and the
  same designed crush: `arm_base` and its collar weigh what main's do (23.2 and 12.9 g), and main's arm tests pass
  unchanged.
- **The cradle on main's walls.** Main's walls and their bosses stand 24.2 mm or more from every hip axis (the
  nearest, a foot boss on W4 by each rear hip); a cheek reaches r 17.4. So no wall stands where a cheek would, and
  none could carry a rib in a cheek's place. The cradle is Task 9's, unchanged (R60): at every hip two cheeks,
  `CRADLE_WALL` thick, 8 mm along the servo and 8 mm deep, hanging free from the plate's underside, a crush rib on
  each; 12 ribs, each crushing its designed 0.2 mm (`FIT_CRUSH`), as before. The plate's outline, walls, windows and
  lobes are main's, as built.
  - **Its build on main's plate:** the cheeks fuse on after main's last cut (the walls' bolts); `build()` is the
    plate's one cache again. Main's window and wall searches and its tests rebuild the plate by clearing that
    cache, and the plate without its ribs had a cache of its own that they didn't clear, so it could go stale; it
    now comes with each build. The STS3215's measured half-width the ribs stand off has a name of its own
    (`STS3215_STEP_HALF_W`, = `ARM_PAN_HOUSING[1]`, 12.4).
  - **Mass:** body_top 188.2 → 191.2 g of ASA, +3.0 g for the six cradles (3.3 g of PETG on the old plate).
  - **ASA.** The cradle prints in ASA with the plate. Its ribs keep G1's form and `FIT_CRUSH`; no ASA figure was made
    up for them. No check applies `CRUSH_RIB_FLOW_MPA` (a PETG estimate) to an ASA part: only the belly plate's ear
    ribs, on the PETG femur, use it. How much an ASA rib relaxes is as unknown as a PETG one's.
  - **The shell model sees the cheeks.** The body's stiffness model samples the top plate over `ARM_PAD_T` (8 mm) down
    from its top face, so each cheek's top 4 mm counts as plate in its cells, as the hip pads do. The body's rows
    barely move: the twist 29.07 N·m/deg, the worst hip 0.43, the arm pad 0.15 and the battery floor 0.53 read as on
    main; the structure 382.9 → 385.9 g, the cradles' 3.0 g, still the reported miss the user chose (twist over
    mass). The fresh-clone figures, 383.5 g and 29.05 N·m/deg (380.6 and 29.04 before), were measured in one process
    with `vendor_parts.VENDOR_DIR` pointed at an empty folder, not in a separate checkout as BR46's were.
  - **The peak stress, 8.3 → 8.0 MPa, is the lighter legs', not the cheeks'.** The body model is linear and takes
    its peak at the real load, the governing foot force (`cad/body_stiffness.py`'s cases), which fell from main's
    39.8 N to 38.4 N with the merged robot's lighter legs: 8.3 × 38.4 / 39.8 = 8.0.
- **The tests that met it.** Main's test that lowers the top plate over the servos lets the whole plate stand into
  each coxa servo by no more than its two ribs' designed crush and `CLEAR_VOL`, at every height (the ribs stand into
  the housing by design; `cradle_problems` checks them seated). The yaw-stack test now checks that round every hip,
  within the lobe's collar, only the two cheeks' volume stands down from the plate (Task 9's minor: the bottom plate's
  check mirrored). New tests pin each cheek's root over plate material, every wall and boss clear of the cradles, and
  the plate without its ribs following a cleared and rebuilt plate (a clear error if it can't). The collar test takes
  the collar's cylinder, not an 80 mm box, which now takes in walls.
- **The leg against main's body:** every leg-body check passes at all three stances: the coxa 0.15 mm (the bracket
  to its own coxa servo), the femur 4.95 mm, the leads' keep-outs 2.90 mm, the R27 boundary pose 7.75 mm, the
  neighbouring legs 11.95 mm. The bracket's plate-side case-screw heads (R65: 2 mm proud of the plate's outer face)
  clear the body by 1.18 mm at the closest, body_bottom with LR at coxa 42°, as on the old body, and their
  neighbours' parts by 6.2 mm at worst (the tall stance).
- **Figures from the merged build** (148 of 148 hard checks, 37 of 41 reported rows): the robot 4242.1 g without the
  arm (4422.2 on main: 183.0 g off the legs, 3.0 g on for the cradles) and 4837.8 g with it; its CoM (−9.21, 0.22,
  24.82) mm without the arm, (3.61, 0.35, 47.48) with it stowed; the tripod margin 113.8 mm, 118.7 with the arm; the
  governing foot force 38.4 N (LM, 19.2 N × 2), 39.0 on the old body. The leg's own figures follow it (LC1
  0.31 / 0.28 mm at 38.4 N; LC2 sideways 1.56 / 1.67 mm with the housing, 5.56 / 5.18 without; the femur's LC2 peak
  11.3 / 10.7 MPa, the tibia's 2.1 / 2.1; LC3 13.4 / 11.8 and 4.5; the lattice ×5.2, the shank joint 24.6 MPa: section
  7's table). The sim's figures (the stow at speed, the pick's 0.897 N·m and drift) weren't re-run.

**Cost if wrong:** if the cheeks were wanted on main's walls, there are none near enough: a wall that close would
cross the coxa lead's loop (`COXA_LOOP_R`). If a cheek's ASA rib holds the servo less well than PETG would, a reprint
of the top plate with a different `FIT_CRUSH`, as for any rib. The merge itself: one merge commit in the history.

---

## 8. The 210 mm tibia (R67)

Date: 2026-12-05. Branch: `claude/focused-raman-d692f7`, from main at dea76c9 (the leg redesign and bar A on it).
Companion to the design (`2026-12-04-tibia-210-design.md`) and plan (`../plans/2026-12-04-tibia-210.md`).

**Status:**
- `python -m cad.build` passes 148 of 148 must-pass checks and 37 of 41 reported rows. The four misses are
  section 7's, with the low stance's ground clearance now 90 mm (74 before).
- The full test suite gives 1068 passed, 2 skipped, no warnings (2026-12-05).
- Nothing is merged into main or pushed; that's your call.

### 8.1 Your call: the tibia 30 mm longer (R67)

**Decided** (approach A, your pick on 2026-12-04): `TIBIA_LEN` 180 → 210 mm, knee axis to foot contact. The walk
stance stays 85 mm out and 120 mm high, the tall one 81 / 129. The femur isn't touched.

**Why:** the knee servo runs closest to its sustained limit, and at speed its load is mostly its own rotor's inertia
(the reflected 0.028 kg·m², against the tibia's 0.0007). A longer tibia puts the knee nearly over the foot (the femur
48.5° up at walk instead of 29.4°; the knee 210 mm off the ground, 179 before), so the knee turns less per step. In
the sim (a 20 s tripod walk at full forward speed, the arm on; the worst knee's 1 s RMS as a share of its sustained
limit, its mean from 5 s and its peak):

| | 180 mm | 210 mm |
|---|---|---|
| Knee, tripod | 92.6 / 95.6 % | 84.1 / 85.9 % |
| Knee, tripod, free past its stop (below) | 92.6 / 95.6 % (never at it) | 87.8 / 89.3 % |
| Femur, tripod | 44.0 / 45.4 % | 49.1 / 51.3 % |
| Coxa, tripod | 76.6 / 80.8 % | 73.3 / 77.4 % |
| Knee, ripple | 98.6 / 102.7 % | 92.7 / 97.3 % |
| Knee, wave | 95.8 / 103.2 % | 96.0 / 99.8 % |
| Walked in 20 s, tripod | 3.33 m | 3.30 m |

The design expected 91.7 → 80.0 % (the knee's mean): this build takes 8.5 points off it, not 11.7. The design
measured on a scratch copy of the leg redesign, before bar A, main's merge and the thicker chords below. The femur
takes more (about half its limit), the coxa less.

**The knee meets its stop mid-swing** (found by the final review). The sim's start-up check (`check_gait_params`)
and the CAD's gait poses try the stride's ends and the swing's top, not the path between, where the foot moves in
and up at once. At full speed in tripod that path asks the knee to fold to 21.9° at the walk height, under its 26°
limit, and the controller holds it at 26° for 6.7 % of the legs' control steps. At 180 mm it never met its 28°
stop at the walk height (34.8° at the least). The 84.1 counts the stop: with the knee free to fold (the sim's
range opened to 15°) it reads 87.8 / 89.3 %, so about 3.7 of the 8.5 points come from the stop and the
like-for-like gain is about 4.8. At the low stance the path asks for 15.9° going forward and 12.3° sideways, under
the 17.5° where the tibia meets the femur, so a wider range can't clear it there; a lower step or a shorter stride
at that height would. The check missed the swing's path before R67 too: at 180 mm the low stance asked for 23.7°
against 28° (8 % of steps). R67 brings it into the walk stance, where the sim's figures are taken.

**Decided** (your call, 2026-12-05): **keep the 26° stop.** Measured with the stop at 22° instead (the sim only, the
same runs):
- **The knee's load:** tripod 87.8 / 89.2 %, giving back 3.7 of the 8.5 points; ripple 97.6 / 102.8 %, giving
  back 4.9 of 5.9 (its peak as at 180 mm); wave 96.1 / 99.8 %, unchanged (it never meets the stop). The femur,
  the coxa and the distance walked don't change.
- **What the stop costs:** the swing's path, not its lift. Held at 26°, the swinging foot runs up to 14 mm wide
  of its path going forward and 23 mm sideways at the walk height, and at most 2 mm low (0.2 and 9 mm at 22°).
  At the low stance both stops bite (12 % of steps at 26°, 9 % at 22°).
- **What 22° would cost the CAD:** the yoke 0.66 mm off the femur's belly plate (1.15 at 26°; they touch at
  about 19°), under the yoke's 1 mm `PITCH_CLEVIS_CLEAR`. The bus keep-outs stay clear from 22°.
- A servo with its limit at 26° holds the knee there as the sim does, so 84.1 % is the robot's figure. **Set the
  knee servo's limit to 26°.** The start-up check still tries only the swing's ends and top: a gait change that
  folds the knee deeper won't be flagged.

**What came with it** (each in `params.py`, its comment naming R67):
- **The low stance,** `LOW_REACH, LOW_HEIGHT` 100, 94 → 85, 110. At 94 mm the longer tibia put the femur's neck 46 %
  over its LC2 fatigue allowable and folded the gait's knee to 18°. The cost is crouch: in the low stance the body
  stands 90 mm off the ground, not 74 (the reported "ground clearance: low" row; 100 is the walk's minimum). The low
  stance now shares the walk's reach, so:
  - the gait poses checked at each height come from two reaches, not three;
  - the LC3 side-load cap is 17.8 N at both stances (16.3 low before);
  - the brief's force (`FEMUR_LOAD_NM` at the low stance's reach, × 2) grows from 33.0 to 38.8 N and now governs
    LC1, just over the heaviest foot's 19.3 N × 2.
- **The knee from 26°,** `KNEE_RANGE_DEG` (28, 160) → (26, 160): at the gait poses checked, the low stance folds the
  knee to 26.8° (the swing between them asks for more: above).
  - The two-piece tibia meets the femur only below about 17.5°. The self-collision, bus keep-out and range rows pass
    from 26°.
  - `TIBIA_FOLD_DEG` stays 30. The yoke keeps `PITCH_CLEVIS_CLEAR` off the femur's flank from 30° up; below that the
    margin is the measured one, and the hard "knee range" row sweeps from 26°.
  - The gait keeps the femur above +37°.
- **R27 at 36.5°, now set by the body,** `KNEE_MIN_AT_FEMUR_MIN` 34.5 → 36.5. With the femur at −60° the longer
  tibia's foot cap meets the body's bottom plate below 36.5°. The leg alone folds to 33.5°, where the shank's foot
  end, no longer the foot cap, meets the bracket's bearing arm. The two rows that disagreed (the design left them to
  the build):
  - "R27 boundary pose vs body" reads clear at 36.5°: 1.12 mm, RF's foot cap to the bottom plate (7.75 mm at 180,
    when the leg set the param). The gap is small by construction: 36.5 is the first clear 0.5° step, and a test
    pins that the body is hit one step under it.
  - "knee floor at the femur's floor (R27)" reads the leg alone. It now passes when the leg's floor is at or under
    the param and says the body sets it; it still fails, with the value to set, if the leg's floor rises above it.
  - The leg's own limit eases as the femur rises: 32.5° at −55°, 30.5° at −50°, gone from about −40°. Only −60° is
    checked against the body, as before.
- **The sideways target 2.6 mm,** `LATERAL_DEFLECTION_TARGET` 2.0 → 2.6. LC2 sideways reads 2.47 mm at walk and
  2.48 low (1.56 / 1.67 at 180). Without the housing, if the ribs were loose: 6.30 / 5.74 (5.56 / 5.18 at 180), about
  what the old one-piece 180 mm leg gave on this model (6.40 / 5.67). Spec 8 asked the new leg without the housing to
  beat the old leg's 6.07 / 5.38; at 210 mm it no longer does, and its test now pins today's figures instead.
- **Chords 4.2 mm,** `SHANK_CHORD` 4.0 → 4.2 (not in the design: found by the shank's bridge test).
  - The shank's depth tapers from 24 mm at the seam to 18 at the foot block, over 87 mm now, not 57. Where the
    lattice starts (s 95) it is 23.3 mm deep, so with 4 mm chords the idler face's diagonals would bridge 17.34 mm,
    over the 17 mm rule (`PRINT_BRIDGE_MAX`; R61 turned down a 17.29 mm roof by the same rule).
  - With 4.2 mm chords they bridge 16.89 mm (16.93 at 180). The side angle, the top block and the taper stay.
  - It costs 0.55 g a shank, and the chords buckle later: ×5.0, against ×4.1 with 4 mm.
- **The tibia swings harder than the old one-piece did.** Spec 7.2 and 8 asked for a lighter tibia that swings about
  30 % easier than the one-piece 180 mm one. At 210 mm it is still lighter (67.6 g against 77.9) but swings 11 %
  harder about the knee. That's the trade R67 makes: the tibia's own inertia is a fortieth of the rotor's.

**Figures from the build,** the 180 mm tibia (main at dea76c9) against the 210 mm one:

| | 180 mm | 210 mm | Criterion |
|---|---|---|---|
| The governing foot force (R41) | 38.4 N, the heaviest foot | 38.8 N, the brief's | |
| LC1 foot deflection, walk / low | 0.31 / 0.28 mm | 0.20 / 0.21 mm | ≤ 1 mm, hard |
| LC2 sideways, the knee servo's housing counted | 1.56 / 1.67 mm | 2.47 / 2.48 mm | ≤ 2.6 mm target, reported |
| LC2 sideways, not counted | 5.56 / 5.18 mm | 6.30 / 5.74 mm | |
| LC2 peak, femur (the neck), walk / low | 11.3 / 10.7 MPa | 11.1 / 10.4 MPa | 15.67, hard |
| LC2 peak, tibia | 2.1 / 2.1 MPa | 2.1 / 2.4 MPa | 4.67, across the layers |
| LC3 peak, femur (the neck) | 13.4 / 11.8 MPa | 13.3 / 12.5 MPa (×2.35) | 31.33, hard |
| LC3 peak, tibia | 4.5 MPa | 4.9 MPa | 9.33, across the layers |
| Lattice buckling at LC3 × 1.5 | ×5.2, ×6.2, ×7.6 | ×5.0 (chords), ×7.7, ×8.2 (diagonals) | ≥ 1, hard |
| Shank joint at LC3 | the nuts bear 24.6 MPa | 30.8 MPa | 31.33, hard |
| Tibia link | 67.5 g | 73.3 g | |
| Tibia shank (prints) | 34.1 × 95.2 × 26.1 mm, 23.3 g | 34.3 × 125.4 × 26.1 mm, 29.1 g | bed fit, hard |
| The robot without the arm / with it | 4242.1 / 4837.8 g | 4277.0 / 4872.6 g | |
| Ground clearance, low stance | 74 mm | 90 mm | 100, reported |
| Adjacent legs, coxa margin, walk / tall | 43.5° / 43° | 45° / 44.5° | reported |

- **The femur's neck (the design's gate):** with bar A it passes LC3 at 210 mm by ×2.35 (13.3 MPa at walk); without
  the bar it would read 31.5, against 31.3. Nothing in the femur changed.
- **The shank joint is now the closest hard row:** its nuts bear 30.8 MPa of 31.3 (×1.02), as the design measured.
- **Against main's body and arm:** every leg-body row passes as on main (the coxa 0.15 mm, the femur 4.95, the
  keep-outs 2.90); the arm's stow (8.00 mm clear), its box, the pick poses (8.00 mm) and the shoulder sweep (2.000 mm)
  all pass. The shank's support-free scan finds no overhang.

**Left open:**
- **The arm camera's view of the knees** isn't checked: the CAD has no model of the wrist camera. The knees now
  stand 210 mm off the ground at walk.
- **The neck study's sensitivity** (the twisting shear raised 20 %: LC3 ×2.00, LC2 ×1.16) is the study's, at 180 mm;
  it wasn't re-run.
- **The sim's arm figures** (the stow at speed, the pick's torque and drift) weren't re-run.
- **The sim's gait options narrowed:** with the other settings at their defaults the start-up check now takes a
  step up to about 0.037 m (0.05 fitted at 180 mm), a stride up to about 0.098 m (0.12 fitted) and a reach from
  0.16 m. The low stance sets these. The README's wave example lifts 0.035 m now (0.04 before), and a test keeps
  the README's commands inside the check.

**Cost if wrong:** back to 180 mm is the params above (`TIBIA_LEN` 180; `LOW_REACH, LOW_HEIGHT` 100, 94;
`KNEE_RANGE_DEG` (28, 160); `KNEE_MIN_AT_FEMUR_MIN` 34.5; `LATERAL_DEFLECTION_TARGET` 2.0; `SHANK_CHORD` 4.0), the
tests' pins and a rebuild. If a 17.3 mm bridge prints clean for you, `SHANK_CHORD` can go back to 4.0 and save
0.55 g a shank. Approach B (a wider shank, to bring the sideways sag under 2 mm) makes heavier tibias, retunes the
lattice's bridges, and may not get there, since part of the bending is in the yoke. Approach C (keeping the 94 mm
low stance by reworking the femur and the belly plate) is a big redesign for 16 mm of crouch.

## 9. The mass model against the slicer (R68)

### 9.1 Your call: printed masses as the slicer lays them, the body at 4 walls (R68)

**Why:** you sliced the bottom plate in OrcaSlicer (ASA at 1.13 g/cm³, 4 walls, 20 % infill, 5 top and 3 bottom
layers of 0.2 mm) and got 162 g, where the build's BOM said 176 g at 3 walls, and its rule would have said 218 g at
4. The rule (`cad.part.effective_density`) laid a skin of the print class's walls (× 0.42 mm) over every face, the
big flat top and bottom faces included, where a slicer lays a few thin layers: a plate 4–7 mm thick came out 84 %
solid skin.

**What changed** (your answers of 2026-12-05):
- The skin is laid in the part's print pose: faces within 45° of flat (`PRINT_SKIN_FLAT_DEG`) take
  `PRINT_TOP_LAYERS` (5) or `PRINT_BOTTOM_LAYERS` (3) of `PRINT_LAYER_H` (0.2 mm), the rest the walls. The bottom
  plate reads 156.9 g against the slicer's 162 (3 % light). Your slice of the top plate (2026-12-06, the same profile)
  gave 178.0 g, which the model reads 195.5 g (10 % heavy): its 42 mm hanging walls are about 3 mm thick, and each
  side takes 4 lines (1.68 mm), more than the wall holds, while the skin is capped only for the part as a whole.
  Together the plates read 352.4 g against 340 (3.6 % heavy). `test_plate_masses_match_the_slicer` holds each plate
  within 10 % (`SLICED_BODY_BOTTOM_G`, `SLICED_BODY_TOP_G`, `SLICED_MASS_TOL`) and the pair within 5 %
  (`SLICED_TOTAL_TOL`). Your density stays Polymaker's 1.13.
- The frame (the body's ASA parts) prints at 4 walls (`PRINT_SETTINGS`), as you print it. The body's shell model
  counts that skin too (4 × 0.42 mm), so the body reads stiffer.
- The body's baselines were measured again, because the shell model's own rule is that changing it means measuring
  the old body again: b2d4da5's PETG body, on an export of fcb2684 (the commit that first measured it) with only the
  4 walls and the new skin patched in. Twist 10.10 N·m/deg (was 8.00), structure 361.6 g (was 407.6).

**What it moved:**
- The robot: 4790.7 g with the arm (was 4876.5), 4194 g without (4281); each leg 373.6 g (384.5). The sim reads
  these from `cad/out/mass_properties.json`.
- The body against its baseline: twist 36.47 N·m/deg, 3.61 × (was 3.64 ×: the goal holds like for like); every hip,
  pad and floor row still at or under its baseline. The structure is 372.5 g, 3.0 % heavier than the baseline body,
  where the old rule read a 4.4 % cut: it weighed the old body's big flat plates the heaviest. The mass row was
  already a reported FAIL (twist over mass, 2026-12-04); it now fails by more.
- All 149 hard rows pass. The README's fresh-clone pair (without `STS3215_03a.step`) reads 370.4 g and
  36.43 N·m/deg, measured as BR47's were.

**Left open:**
- Two slicer figures back the rule: the two plates. The legs (PETG, 5 walls, 40 %) are thicker parts, where the old
  and new rules differ less, but no leg has been weighed against a slice.
- A thin wall's skin isn't capped at its thickness, which reads the top plate 10 % heavy. Capping it per wall would
  need each face's local thickness; the plates' sum is close enough for the sim.
- The shell model's skin is still the walls on every face. A flat-printed plate's bending skins are really its top and
  bottom layers (1.0 and 0.6 mm, against 1.68), so its absolute stiffness reads high; its ratios to the baseline,
  measured the same way, hold.
- Infill was taken as the class's 20 %: your slice's infill wasn't recorded.

**Cost if wrong:** `PRINT_SETTINGS` back to 3 frame walls, the old `effective_density`, the baselines back to their
2026-12-03 values, and a rebuild.

## 10. The deck carries what the parts sheet buys (R69)

> **Since R70 ([section 11](#11-the-jetson-in-its-case-on-the-deck-r70)):** the Jetson rides in its case, in a recess
> in the deck. The PDB hangs under the deck on four screws and the diode box is taped under it, so the straps and
> their slots (`TIED`, `DECK_TIE_SLOT`) are gone. The URT-2 stack moved out beside the case. Every post screw is driven
> from above before the adapter frame and the arm's URT-2 go on, so `DECK_POST_PRELOAD` is empty.

### 10.1 Your call: the deck's parts from the parts sheet, the URT-2s stacked (R69)

**Why:** the deck was laid out from the first CAD brief (2026-11-24): an ESP32, a servo buck and a Jetson buck, a
Waveshare servo adapter with a reserved box for the arm's, and a kill switch in a printed cradle. Your parts sheet, the
real shopping list, has none of them. The Jetson drives both servo buses over two Feetech FE-URT-2 USB adapters; a
Matek PDB-XPW feeds the legs, the arm and the Jetson straight from the pack, the Jetson's feed through an XL0401 ideal
diode and a 1000 µF capacitor; and the robot switches on and off at the XT60 ("we also don't have any kill switches",
2026-12-06). The design: `docs/superpowers/specs/2026-12-06-deck-electronics-design.md`.

**What changed** (your answers of 2026-12-06: update it, no kill switch, approach B, stacked):
- Out: the ESP32, both bucks, the Waveshare adapter and its reserved box, the kill switch and its cradle
  (`kill_cradle`), and the deck's rear part over the battery bay, which carried the Jetson's buck and the kill switch
  (its 89 mm overhang was never analysed). Three hard rows went with them ("ESP32 near the Jetson", "kill switch
  reachable", "kill switch strapped down").
- In, from the listings: `pdb` (58 × 36 × 10.5 mm, 11 g, with its XT60PW) on the Jetson's left, 2 mm off it, its
  socket end `PDB_PLUG_ROOM` (16 mm) short of the deck's front edge; `jetson_diode` (28 × 13 × 25 mm, 8 g, an
  estimate) behind it. Both are strapped down: the PDB across its middle, the diode box along it (see 10.2).
- Two URT-2s (`urt2`: 55.8 × 36.6 × 11.5 mm, 12.5 g, M3 holes 48.8 × 28.8). The legs' (`urt2_legs`) lies on the deck on
  the Jetson's right, where the Waveshare was, its ports forward by the lead notch. The arm's (`urt2_arm`) sits one
  hole pitch back, `ADAPTER_STACK_GAP` (5 mm) over it, on a printed `adapter_frame` (ASA, 3.7 g), so the two boards
  share two bolts. The bolts go up from under the deck, their heads in the `M3_HEAD_H` room `DECK_Z` already keeps
  over the pack: two M3 × 8 through the legs' board's front holes, and four M3 × 25 through the frame's tubes and the
  arm's board (two of them through the legs' board too). Their six nuts sit loose on the boards
  (`BuiltPart.loose_nuts`, in the BOM's hex nut row).
- The deck keeps the front part, from the web behind the Jetson forward, and a tab behind that web under the arm
  board's rear bolts, to x −65.9. It is 38.7 g (was 43.5; 36.4 before 10.2's strap slots took some of its
  windows).
- "adapter ports have room" covers both URT-2s; "airflow over the Jetson" keeps the air over it; the `COMPONENT_POS`
  rules give the URT-2s' places (`component_pos_targets`).

**What it moved:**
- The torso: 1846.3 g (was 1952.6 in main's mass file), 106.3 g lighter: 153.9 g off (ESP32 10, Waveshare 20,
  bucks 60 and 25, kill switch 20, cradle 14.1, and the deck 4.8 net: its rear part off, the tab on) and 47.7 g on
  (URT-2s 25, PDB 11, diode box 8, frame 3.7), to rounding. The robot is 4088.2 g without the arm (4194.4) and 4862.2
  g with it since the claw gripper, 25.6 g lighter, was merged in (2026-12-07; the SO-101 arm decisions, §12).
  With the Fin-Ray blades it was 4887.8 g (4886.7 before `main`'s 46 mm camera bracket, 2.5 g heavier, was merged
  in; 4889.2 until that bracket went ASA, 1.4 g lighter, 2026-12-07).
  The sim reads these from `cad/out/mass_properties.json`.
- The CoM moves forward: (−8.23, −0.22, 29.75) mm without the arm, (15.66, −0.04, 50.71) with it stowed,
  with the claws at the −83° stow and 30° camera (the SO-101 arm decisions, §15; (16.25, −0.12, 51.40) at the −70°
  stow; (17.42, −0.09, 52.06) with the Fin-Ray blades; (17.47, −0.09, 52.11) before the ASA bracket). The battery
  rail would now need the pack at x −157.8 mm to centre it (−161.8 at the −70° stow; −170 with the Fin-Ray blades;
  −163 before the deck), past the rail's −86. The tripod margins are 114.7 mm without the arm and 108.2 mm with it
  (107.7 at the −70° stow; 113.7 and 107.8 before the deck; 106.7 with the Fin-Ray blades, 106.6 before the ASA
  bracket).
- All 165 hard rows pass: 167, less the three that went, and 10.2's "deck post screws go in".

**My calls:**
- One printed frame, not four spacers: a 6 mm tube alone stands on about 20 mm² of bed, under
  `PRINT_FIRST_LAYER_MIN` (100). The frame stands on 758 mm².
- The arm's board steps back one hole pitch (48.8 mm), not the reserved box's 20 mm, so its front holes line up with
  the legs' board's rear holes.
- The URT-2s are bolted, not strapped: no strap slots beside them.
- The URT-2's box keeps 6.5 mm round each hole top to bottom (`BOX_HOLES`), where the frame's 6 mm tubes stand on the
  lower board.

**Left open:**
- Where the ports are on the URT-2 (`ADAPTER_PORTS`, 6.5 mm from its +x end) and how many: an estimate, as the
  Waveshare's were. The legs' six chains need a hub or spliced leads, which also bring the PDB's servo power in.
- Not placed: those hubs or splices, the servo groups' and the 5 V line's capacitors, the anti-spark module and the
  USB cables. The PDB's and the URT-2s' underside parts aren't modelled.
- The diode box's size and mass are an estimate.
- The frame's strength isn't analysed; it carries a 12.5 g board.

**Cost if wrong:** revert R69's commits and rebuild; the old deck, its rear part and the kill cradle come back.

### 10.2 The final review's two fixes (R69, 2026-12-07)

The whole-branch review found two things a builder would hit; both are fixed, each with a test that failed first.

**The PDB's strap crossed its plug.** Strapped along its length, the PDB's front strap ran down over the XT60PW's
face, 1 mm ahead of it, where the pack's plug goes in. Now:
- The strap goes across the PDB's middle (`cad.parts.deck.TIED`: "y"), through a slot either side. The inner slot sits
  in the 2 mm gap by the Jetson, half under its edge, so the README straps the PDB before the Jetson goes on.
- The diode box comes 3 mm forward (x −37.5, was −40.5): its front strap slot `MIN_WALL` behind the PDB's rear edge,
  since the PDB has no slot there now.
- `test_no_strap_across_the_pdb_plug`: no strap slot in the plug's room, and `MIN_WALL` of deck round every slot.

**A post screw couldn't go in.** The arm's URT-2 overhangs the rear-right deck post's M3 head by 0.85 mm, 16.5 mm up,
so in the README's order that M3 × 40 couldn't reach its post. Now:
- `DECK_POST_PRELOAD` lists that post. README step 8 drops its screw in, taped, before the arm's board goes on, and
  step 9 lets it lead the deck onto the top plate and drives it past the board's edge with a 2.5 mm hex driver.
- `cad.body.post_screw_problems`, the hard row "deck post screws go in": every post's screw head has a clear way in
  from above, or the post is listed; a listed post must really be blocked; and a hex driver (`HEX_KEY_D` across)
  reaches every head.

**My calls:**
- The strap across the PDB, not bolts on its 30.5 mm holes (the CAD doesn't know where they sit on the board) or
  slots behind the XT60PW.
- The screw dropped in first, not the URT-2 stack moved (0.85 mm toward the Jetson leaves 1.15 mm by it) or the post
  moved (the boss under the top plate that takes its M3 would move with it).

**Cost if wrong:** if the strap can't pass the gap by the Jetson, the PDB moves 1 mm further out. The driver clears
the board's edge by about 0.3 mm on the listing's size; a bigger board needs a ball-end driver at an angle.

## 11. The Jetson in its case on the deck (R70)

### 11.1 Your call: the case on the deck, its cover held by magnets (R70)

**Why:** the Jetson Orin Nano Super dev kit now rides in a printed case, your download "Orin_nano_case": a cover
("main", 114 × 103 × 34.77 mm) and a 4 mm base, joined by four M3s in heat-set inserts. You wanted the case on the
robot with the cover held by 6 × 2 mm N52 disc magnets instead of screws, so it comes off without tools. The design:
`docs/superpowers/specs/2026-12-06-jetson-case-magnet-mount-design.md`; the plan:
`docs/superpowers/plans/2026-12-06-jetson-case-magnet-mount.md`.

**What changed** (your answers of 2026-12-06: the deck is the plate, and it replaces the case's base; the deck
magnets stand 1 mm proud and the deck isn't thickened; the kit's flat bottom drops into a 1 mm recess; the ports face
+y; a script edits your mesh, approach 1; the PDB hangs under the deck; the deck prints right side up on separate
tubes):
- **The cover.** `cad/jetson_case.py` reads your 3MF with `zipfile` and `xml.etree` only (nothing in it runs) and
  checks its size and sha256. It sews the mesh into a solid, fills the four insert holes, adds an ear round each new
  pocket (1.2 mm of wall, `CASE_POCKET_WALL`, with a 45° cone over it) and cuts the Ø6.4 × 3.2 mm pockets
  (`CASE_COVER_POCKET`), 0.65 mm further out than the insert holes. `python -m cad.jetson_case` writes it as a 3MF
  beside your file, rim up. Neither file is in git: the case names no licence and the repo is public. The numbers
  measured from it are `params.py`'s `CASE_*`, and `tests/cad/test_jetson_case.py` re-measures them when the file is
  there.
- **In the model,** the cover is a body solid, `jetson_cover` (ASA, 116.33 × 105.23 mm with its ears), weighing
  70.96 g with its eight magnets (`CASE_COVER_MASS_G`, 67.6 g, plus 8 × 0.42). The kit (`VENDOR["jetson"]`) is now
  the case's inside at the rim less 0.3 mm a side, to its ceiling: 103.0 × 90.5 × 32.77 mm (was 100 × 79 × 60), its
  mass still the estimated 175 g. Its four M3 holes (`JETSON_HOLE_PITCH`) are gone.
- **The deck** takes the kit in a 1 mm recess the shape of the case's inside at the rim (103.6 × 91.1 mm,
  `CASE_RECESS_D`), and the four deck magnets in Ø6.2 × 1.0 mm pockets under the cover's (`CASE_DECK_POCKET`), glued
  so they stand 1 mm proud. The case's front (its ears) is on the deck's front edge, its centre at x −9.165
  (`CASE_X`) and, since 11.4, y 0.5 (`CASE_Y`). The deck prints right side up on its flat underside: 122.3 × 180.0
  × 3.0 mm, 33.9 g (was 38.7 with its posts). Its posts are a new part, `deck_post`: four ASA tubes, 12 mm across
  and 29 mm long, 3.0 g each.
- **The boards round the case:** the URT-2 stack moved out beside the case's −y face, the legs' board to
  (10.0, −70.9) and the arm's to (−38.8, −70.9) (were (12.0, −59.8) and (−36.8, −59.8)). The PDB hangs under the
  deck at (16.0, 57.24), turned 90°, and the diode box lies taped under the deck at (14.0, −15.0) (11.2 below). The straps
  and their slots are gone (`TIED`, `DECK_TIE_SLOT`).
- **Keep-outs:** "jetson_ports", the room off the case's port face to the deck's edge over the openings' measured
  span; "pdb_plug", 16 mm at the PDB's XT60PW (`PDB_PLUG_ROOM`); and the air over the cover's top, not the kit's.
  Two reported rows are new: "URT-2s beside the case" (the gap) and "Jetson case cover" (your mesh or the stand-in),
  and a hard one, "Jetson case cover lifts off" (11.4).
- **The BOM** adds the eight magnets, four M3 × 10 countersunk screws (ISO 10642) for the PDB, the deck's and the
  frame's loose nuts, the epoxy and foam tape, and a note to print the cover from the written 3MF. Two magnet coupons
  (`cad/magnet_coupon.py`, `cad/out/step/test/`) test the fit before the deck and the cover are printed.

**What it moved:**
- The torso: 1924.1 g (was 1846.3 in main's mass file), 77.8 g heavier: the cover with its eight magnets 70.96 g,
  the deck and its tubes 45.9 g (was 38.7 for the deck with its posts), and the adapter frame 3.5 g (3.7), to
  rounding. The robot is 4165.9 g without the arm (4088.2) and 4939.9 g with it (4862.2). The sim reads these from
  `cad/out/mass_properties.json`.
- The CoM: (−8.39, −0.38, 29.71) mm without the arm (was (−8.23, −0.22, 29.75)), and (15.73, −0.26, 51.02) with it
  stowed (was (16.25, −0.12, 51.40)). The battery rail would now need the pack at x −160.0 mm to centre it (−161.8),
  still past the rail's −86; at −86 the CoM is at x 10.78 (11.2). The tripod margins are 114.4 mm without the arm
  (114.7), 108.1 with it (107.7) and 112.4 with the battery rearmost (112.1). The pick's CoM margin is 193.0 mm
  (192.2). The torso's box in the sim, which the payload block sits on, now tops out at the cover's top, z 103.9 mm
  (129.2 at the old kit's 60 mm box).
- The camera's USB route to the Jetson measures 1558 mm (1570): its last leg ends at the kit's box, which is lower
  now. The cable still has to be at least 1.6 m.
- All 171 hard rows pass (168 on main: the post tubes add a bed-fit and a nut-wall row, and the cover's lift-off
  one more, 11.4), and 39 of 44 reported rows, the same five FAILs as before. The two new reported rows pass: the
  URT-2s 1.6 mm off the case, and the cover from your mesh.

**Left open:**
- The kit's height is the case's ceiling plus the recess, not a measurement; its mass is still an estimate. If the
  kit rattles in the case, a 1 mm foam pad goes between its top and the cover's ceiling, clear of the fan.
- The PDB's board (taken as 36 mm square, `PDB_BOARD`, with a 1.6 mm PCB) and where its holes sit on it are
  estimates, and so is the diode box (28 × 25 × 13 mm, 8 g).
- The magnets' pull isn't analysed: a 6 × 2 mm N52 pair pulls roughly 1 kg (unverified), against a 70.96 g cover.
- There is no Jetson STEP, and none is read: `VENDOR["jetson"]` names no file (since 2026-12-08), as the box is the
  case's inside, wanted as is.

**Cost if wrong:** revert R70's commits and rebuild: the deck takes the bare kit on its four holes again, with its
posts and the strapped PDB. The cover and the coupons are prints; nothing else changes.

### 11.2 Calls made while planning (R70)

The design left these details to the builder. Pinning them turned up problems, so the plan settled them, for you
to check.

1. **The post screws stay M3 × 40 socket heads, in 1.0 mm counterbores (`DECK_HEAD_SINK`), with no washer.** The
   design put the head and a washer on the deck's top face. That needs an M3 × 45 (a 38.6 mm grip), whose end would
   run about 1.5 mm into the top plate's wall under the nut: the hole stops near z 25.5, and an M3 × 45's end would
   reach 24.65. The counterbore leaves 2.0 mm of deck under the head, the same as the recess's floor. The heads stand
   2 mm proud.
2. **No spigot.** The screws locate the deck and the tubes (Ø3.4 holes on an M3). A spigot's bore under a
   counterbored head would leave only 1.4 mm of deck.
3. **The tubes are Ø12 (`DECK_POST_D` 10 → 12).** A Ø10 tube standing on its end has a 69.5 mm² first layer, under
   the 100 mm² minimum (`PRINT_FIRST_LAYER_MIN`); Ø12 gives 104 mm². The horn arms clear posts up to Ø18.
4. **The PDB hangs turned 90° (its long side across the robot), its XT60PW toward the middle.** It sits on M3 nuts as
   spacers, held by four flush M3 × 10 countersunk screws (ISO 10642) from the deck's top. The case's +y port
   openings run about 102 of its 114 mm, so the plugs' room covers the whole left strip, and socket heads there would
   sit under the plugs. Under the deck behind x −17 is the 110 mm wide battery pack, so the left strip is free only
   ahead of the bay, too short for the board lengthwise with its plug's 16 mm.
5. **The diode and capacitor box lies down (28 × 25 × 13 mm) under the deck, ahead of the bay,** held by
   double-sided foam tape, so nothing passes through the recess's floor.
6. **The legs' URT-2 sits 1.6 mm off the case (2 mm wanted), at the deck's edge.** The plan's figure was 1.9 mm. It
   shrank to 1.1 mm in the build: the stack must also keep `MIN_WALL` (3.0 mm) of deck outside its outer bolt row, so
   it moved out to y −70.9, and back to x 10.0 to clear the (42, −80) post. The case's move 0.5 mm toward +y (11.4)
   gave the 0.5 mm back. The case's −y face has a 51 mm side opening (from the rim to 20 mm up) behind the stack;
   nothing of ours plugs in there.

**Cost if wrong:** each is a `params.py` value or two and a rebuild, except the PDB lengthwise, which needs room the
left strip doesn't have.

### 11.3 Calls made while building (R70)

- **The kit and the cover are mates** in the overlap checks (`body._SOLID_MATES`): the kit is an envelope box, and the
  case was drawn round the real kit, so its ledges and ribs hang into the box.
- **The cover's mass is a committed constant,** as the Fin-Ray blades' was, so the masses don't depend on your file
  being there. Its CoM and inertia come from the mesh, or from the stand-in without it.
- **The cover is exempt from the no-overhangs rule.** Its overhangs are the case designer's, printed as the case
  prints. Only our edits must add none, and they add none (the ears' cones are 45°).
- **The stand-in** without your file is the cover's 114 × 103 mm box with a post at each ear, inside the cover's plan
  and height. A plain plan-size box stood 0.015 mm into both URT-2s with the case on y 0, so a clone without the file
  would have failed the overlap rows. A test places the stand-in where the cover goes, with or without your file:
  it overlaps nothing but the kit and lifts off clear (11.4).
- **Your mesh counts as a real source, like a vendor STEP** (`vendor_sources` records `"jetson_cover": "mesh"`). A
  clone without it doesn't rewrite the committed mass file from the stand-in.
- **The port openings' span is the measured (−51.5, 52.0) mm** about the case's centre (`CASE_PORT_SPAN`), not the
  plan's probe, (−51.3, 51.3): the plugs' keep-out is 0.9 mm longer.
- **The assembly order** changed so every post screw is driven from above. The arm's URT-2 covers
  the (−42, −80) post's head, and with the stack at the deck's edge the adapter frame's outer rail does too. So the
  frame and the arm's board go on after the deck is screwed down (`DECK_AFTER_POSTS`; `DECK_POST_PRELOAD` is empty).
  The frame's four M3 × 25 go up through the deck on the bench, each held there by a nut run down onto the deck (or
  the legs' board), and the frame's tube feet rise a nut's height to sit on them (8 loose nuts, was 4). If a top nut
  turns its bolt, tighten the lower nut first, or swap to M3 hex standoffs.
- **The PDB and the diode box go on at the bench,** with the legs' URT-2 and the frame's bolts and their lower nuts:
  the PDB on its nut spacers with its countersunk screws, the diode box taped under the deck. The deck's magnets are
  glued there too. A fitted deck leaves only 29 mm under it. The deck goes down straight, so the boards under it pass
  only through the room above their own places, which is the deck's own; the PDB passes 2 mm from the (42, 80) post's
  tube. The fuse's lead is plugged into the PDB just before the deck goes down, as the body leads are into the legs'
  board.
- **Tight spots:** the cover's rear right ear passes the arm's URT-2's edge about 0.49 mm away as the cover lifts
  (11.4). The frame's inner rear tube, at about (−63.2, −56.5), stands about 1.4 mm off that ear (0.89 with the case on
  y 0), and its lower nut about 1.2 mm (0.7; nuts aren't modelled). The two left post screws' heads, at (±42, 80),
  stand 2 mm proud inside the plan of the ports' keep-out, 26 to 31 mm off the port face: a 2 mm bump under the
  plugs' cables, low risk (heads aren't modelled).
- **The BOM's "no 3MF row" test** bans .3mf in the tables' rows only, so the cover's note can name your file.

**Cost if wrong:** the stand-in and the mates touch only the checks. The stack back at the plan's 1.9 mm off the case
(y −71.7) would leave 2.2 mm of deck outside its outer bolts, under `MIN_WALL`; the frame's tube would gain the
0.8 mm.

### 11.4 Your call: the case 0.5 mm toward +y, so its cover lifts off clear (R70, 2026-12-08)

**Why:** the final review lifted the cover straight up against the body. Its rear right (−x, −y) ear reaches
y −52.613, and the arm's URT-2 above it has its edge at y −52.600, from z 85.65 to 97.15. Seated, the ear's top is
7.9 mm under the board, so the static rows passed; lifted 12.3 mm, the ear touches the board. The cover exists to come
off without tools, and that board is also what it is lowered past while its magnets' epoxy is wet. The stack had
moved 0.8 mm toward the case to keep `MIN_WALL` round its outer bolts (call 6, 11.2), and nothing checked the cover
on its way off. The design centred the case on y 0. On 2026-12-08 you moved it 0.5 mm toward +y, over thinning the
deck's edge by the URT-2s' bolts by about 0.5 mm (measuring the stack's gap from the ears instead of the case's face).

**What changed:**
- `CASE_Y = 0.5`, the case's centre, beside `CASE_X`. Everything that took the case on y 0 takes it: the kit's place
  (`COMPONENT_POS["jetson"]`), the cover's (`jetson_case.cover_location`), the deck's recess, its magnet pockets and
  the band it keeps solid under the cover, the air over the cover and the ports' keep-out, and the URT-2 gap's
  measure. The URT-2s stay where they were: the rule that places them still stops at the deck's edge.
- A hard row, "Jetson case cover lifts off" (`cad.checks.cover_lift`): the cover lifted straight up from its seat in
  0.1 mm steps, until its rim is over the kit's top (31.77 mm), against every body solid but the kit and the deck. It
  wants `CASE_LIFT_CLEAR`, 0.3 mm, all the way up: between two steps a clearance can fall at most half a step under
  the nearer one's, so the row takes the closest step's clearance less 0.05 mm. Steps, not a swept solid, since the
  cover is your mesh of flat triangles. It reads 0.487 mm at the closest step (the ear to the arm's board, lifted
  12.3 mm), at least 0.437 between steps; the stand-in reads 0.485 and 0.435. With the case on y 0 it fails: the ear
  touches the board, and a test keeps that as the reason.
- A test places the stand-in where the cover goes, whether or not your file is here: it overlaps nothing but the kit
  (it touches the deck) and lifts off clear.

**What it moved:**
- The URT-2s stand 1.6 mm off the case's −y face (1.1): the case came 0.5 mm away from them. The stack's rule still
  stops at the deck's edge, so the reported row still shows 1.6 of the 2 wanted.
- The frame's inner rear tube stands about 1.4 mm off the cover's rear right ear (0.89), and its lower nut about
  1.2 mm (0.7; nuts aren't modelled). The arm's board passes that ear about 0.49 mm away as the cover lifts (it
  touched with the case on y 0).
- The ports' room, from the case's +y face to the deck's edge, is 38.0 mm (38.5).
- The masses don't move at 0.1 g: the torso 1924.1 g, the robot 4165.9 g without the arm and 4939.9 g with it. The
  CoM moves 0.03 mm toward +y: (−8.39, −0.38, 29.71) mm without the arm (−0.41) and (15.73, −0.26, 51.02) with it
  (−0.28). The tripod's margins are 114.4 mm without the arm (114.4), 108.1 with it (108.0) and 112.4 with the
  battery rearmost (112.4); the pick's CoM margin is 193.0 mm (193.0).
- The camera's USB route to the Jetson measures 1558 mm (1557).
- All 171 hard rows pass (170), and 39 of 44 reported rows, the same five FAILs.

**Cost if wrong:** set `CASE_Y` back to 0 and rebuild; the lift row then fails until the gap is found elsewhere.
The other way was the stack 0.5 mm further out, its outer bolts 2.5 mm from the deck's edge, under `MIN_WALL`.

### 11.5 Merged with `main`: the arm's −83° stow (2026-12-09)

**Why:** your "Merge to main". `main` had moved on to the arm's −83° stow with its camera 30° down (`42ebe02`; the
SO-101 arm decisions, §13 to §15), so `main` was merged into `jetson-case` first, and `main` was then fast-forwarded to
the merge. The conflicts were all in prose and in the mass file: `main`'s stow prose and sim figures, with this
branch's note that the sim's runs predate the case, and every figure that depends on both re-measured on the merge.
The SO-101 arm decisions' §16 has the arm's side.

**What it moved:** the stow moves no mass, so the torso stays 1924.1 g, the robot 4165.9 g without the arm and
4939.9 g with it, and the CoM without the arm (−8.39, −0.38, 29.71) mm, its margin 114.4 mm. With the arm stowed
(11.4's figures at the −70° stow first, then `main`'s at the −83° stow without the case):
- The CoM is at (15.15, −0.17, 50.34) mm ((15.73, −0.26, 51.02); (15.66, −0.04, 50.71)), and the tripod's margin is
  108.6 mm (108.1; 108.2).
- With the battery rearmost, the CoM is at x 10.20 mm and the margin 113.0 mm (10.78 and 112.4; 10.6 and 112.6).
  The rail would need the pack at x −156.0 mm to centre it (−160.0; −157.8), still past the rail's −86.
- The pick's CoM margin is 193.0 mm (193.0).
- The stowed arm's nearest pair is its own: the shoulder's servo 5.54 mm from the forearm's wrist holder. Over the
  kit's old box, the −83° stow came 3.05 mm from the Jetson's air gap, which made −83° the lowest whole degree that
  kept 3 mm (−84° came 1.83 mm near). Over the case that air sits lower and further off. The pick paths' closest box
  gap is likewise the arm's own, 5.34 mm at the stow (2.95 to the air gap).
- All 171 hard rows pass, and 40 of 44 reported rows. The 30° camera passes its grams row, which read FAIL at the
  −70° stow, so four FAILs remain: the battery's travel, the low stance's ground clearance, the pan plug estimate
  and the body's structure mass.
- The sim wasn't re-run, for R70 or for this merge: the READMEs' stowed-walk figures are `main`'s, measured before
  the case's 77.8 g.
  *Update (2026-12-10):* re-run with the case on `main` (`78079c6`), the stowed walk's and the picks' figures
  stand as the READMEs give them (the SO-101 arm decisions' §17).

**Cost if wrong:** none of it is a choice of mine but where each side's prose went; the figures are the merge's
build. `params.py`'s comment on `ARM_STOW_LIFT_DEG` still gives the old box's reason (3.05 mm, −84° 1.83 mm near):
editing it changes `params.py`'s hash and with it the committed mass file, so it waits for the next change there.

### 11.6 Your call: the cover's 3MF with the print STEPs (2026-12-11)

**Why:** you asked why the magnet cover sat in `cad/vendor/orin_case/` and not with the other print files, "so it's
singular and less confusing", and said to move it. It had gone beside your download to keep everything made from it in
one gitignored folder, but `cad/out/` is gitignored too. And only `python -m cad.jetson_case` wrote it, so a rebuild
never refreshed it.

**What changed:**
- The build writes the cover with the print STEPs, `cad/out/step/jetson_case_cover_x1.3mf` (`jetson_case.OUT_NAME`,
  named like them; `build.write_case_cover`), whenever your verified download is in `cad/vendor/orin_case/`. Without
  it the build writes none and says why. `python -m cad.jetson_case` writes the same file, alone.
- It stays a 3MF: the case is a mesh, and a STEP of its triangles would gain nothing. Your slicer opens both.
- The BOM's cover line, the CAD README's build and printing notes and the vendor manifest name the new place. Tests
  check that git ignores it there and tracks nothing of it, and that the build writes it, or nothing without the
  download.
- The old `Orin_nano_case_main_magnets.3mf` copies were deleted from `cad/vendor/orin_case/`; your download stays.

**Cost if wrong:** none in the print: the mesh is the one written before, under a new name and folder. Put
`OUT_3MF` back in `CASE_DIR` to undo it.

---

## 13. The foot's blunt tip and solid cap (R72)

(Section 12 and R71 are the refit's, written on another branch and not on `main` yet.)

### 13.1 Your call: a blunt spigot under a solid cap (R72, 2026-12-28)

**Why:** you asked whether to redesign the feet, TPU caps included, and said the robot will mostly walk on floors and
pavement. The 24 mm ball is right for that, so it stays. Its tip was the weak spot: the spigot inside ended in a 45°
point, leaving the least TPU exactly where the foot lands (in the sim, within about 10° of the tip on flat ground), and
the caps printed at 15 % infill. The design: `docs/superpowers/specs/2026-12-28-foot-tip-design.md`.

**What changed:**
- The spigot's end cone stops in a flat 2.9 mm short of its point (`TIBIA_SPIGOT_TIP_CUT`), about 6 mm across. The
  cap's socket is the same solid grown by the press fit (`spigot_solid`), so its floor follows.
- You approved 3 mm. The first build's "support-free: foot_cap" row failed on it: the socket's ceiling, a bridge in
  the print, was 6.08 mm across, over the 6 mm allowed (`PRINT_TEARDROP_MIN_D`). At 2.9 it is 5.88. A test holds it.
- The TPU under the tip goes from 2.84 to 5.80 mm, and 10° off it from 3.74 to 5.70 mm.
- The caps print solid: the "foot" class is 3 walls and 100 % (15 % before).
- The arm's rest pad shared the feet's class. It has its own now, "pad", at the settings it had, so its print and its
  mass don't change (my call: you approved the caps only).

**What it moved:** a cap weighs 7.1 g (5.1), the tibia link 74.3 g (72.4) and the robot 11.8 g more.
With the arm the robot weighs 5078.4 g (5066.6), its CoM is 0.36 mm lower, at (17.05, −0.15, 49.89) mm, and the
tripod's margin stays 106.9 mm (111.2 with the battery rearmost, 111.1 before). The foot still bends 0.22 mm under
the governing load. All 194 hard rows pass and 40 of 44 reported rows, the same four FAILs as before. The sim's walk
tests pass with the new masses; the READMEs' measured sim figures weren't re-run for 11.8 g.

**Not modelled:** the TPU's wear and its real grip. Print one cap with the first leg, check its fit, and drag it over
your floor and the pavement before printing the other five.

**Cost if wrong:** set `TIBIA_SPIGOT_TIP_CUT` to 0 and the "foot" class back to (3, 0.15), and rebuild. A shank
already printed with the point takes the new cap once 3 mm is filed off it.

---

## 14. The legs in ASA (R73)

### 14.1 Your call: the legs print in ASA (R73, 2026-12-28)

**Why:** you print the legs in ASA (your call of 2026-12-06; today, "im printing the legs in asa too"), while the CAD
still had them in PETG. On your "Merge and switch", `main` (`7cba982`, R72's feet) was merged into `arm-asa`, and the legs
switched there: the coxa bracket, the femur, the belly plate, the tibia and its shank (`LEG_MATERIAL`). No part changed
shape, so the print files are the same solids, still at 5 walls and 40 % infill.

**You accepted one miss:** the shank joint's nuts. With both leg servos at stall (LC3), each nut bears 30.8 MPa on the
shank. ASA allows 28.7 along its layers (43 / `ULTIMATE_FACTOR` 1.5), PETG allowed 31.3. That leaves 1.4 times to
ASA's strength instead of the 1.5 asked. The "strength: shank nut bearing (LC3)" row reports it as a FAIL.

**My calls:**
- **The nuts are still guarded.** The hard "strength: shank joint (LC3)" row holds them to `SHANK_NUT_ACCEPTED_MPA`, 31
  MPa, just over today's 30.8, and the washers to the allowable (18.0). A change that loads the nuts more stops the
  build. *Otherwise:* raise or drop that figure.
- **Strength across the layers: 15 MPa** (`LEG_LAYER_MPA`), half the data sheet's 30, as the arm's parts have, before
  each load case's own factor. PETG's was 14, its sheet's layer adhesion; Polymaker gives none for ASA. *Otherwise:* at
  10.5 (PETG's 14 scaled by the makers' own Z figures) the tibia's cheeks still pass: 2.4 MPa of 3.5 at LC2, 4.9 of 7.0
  at LC3. The belly plate's reported hold wouldn't: its rebate stop takes 8.3 MPa in the worst bound, its groove stop 7.0.
- **Stiffness: 1965 MPa** (`LEG_E`), the sheet's lower, Z figure, for every direction. The femur bends along its layers,
  where the sheet reads 2379, so the real leg should be a little stiffer than these figures.
- **The belly plate's screw friction and its crush ribs' pressure keep their PETG figures** (0.2 and 50 MPa): the first
  is a low guess for either plastic, and the second errs high for ASA.

**What it moved:**

| | PETG | ASA | Limit |
|---|---|---|---|
| Femur; coxa bracket | 94.1; 73.8 g | 83.7; 65.7 g | |
| Tibia; shank; belly plate | 38.1; 29.1; 3.9 g | 33.9; 25.9; 3.4 g | |
| Robot, with the arm; without | 5071; 4177 g | 4913; 4019 g | |
| CoM with the arm stowed, x and z; tripod margin | 16.8, 50.4 mm; 107.1 mm | 17.3, 50.9 mm; 106.7 mm | |
| Foot sideways on bumpy ground (LC2), low stance | 2.48 mm | 2.29 mm | 2.6 |
| Femur's neck, LC2 at walk | 11.1 MPa of 15.7 | 11.1 of 14.3 | |
| Femur's neck, LC3 at walk | 13.3 MPa of 31.3 | 13.3 of 28.7 | |
| Tibia's cheeks, LC3 | 4.9 MPa of 9.3 | 4.9 of 10 | |
| Shank lattice, buckling at LC3 × 1.5 | ×5.0 | ×5.5 | 1 |
| Shank joint's nuts, LC3 | 30.8 MPa of 31.3 | **30.8 of 28.7** | |
| Tripod sideways, stowed: femur; knee, 1 s RMS | 99.3; 93.9 % | 98.3; 92.6 % | 100 % |
| Tripod sideways, carrying the bottle: femur | 100.4 % | 99.5 % | 100 % |

- **The carry's finding clears.** Walking sideways in the tripod with the bottle, the femur no longer goes past its
  sustained limit. At 99.5 % it has no margin, so the advice stands: carry in ripple or wave, or the tripod forward.
- Turning and every other direction stay under too: 98.4 % at most, a tripod femur walking right.
- The femur's neck has the least margin of the leg's stress rows, ×1.29 at LC2 (×1.41 in PETG). With the neck
  study's 20 % more twisting shear it is about ×1.06.
- The build: 194 of 194 hard rows pass and 40 of 45 reported. The new row, the nuts', is the fifth FAIL.
- The full test suite, in parallel groups: 1642 passed, 1 skipped.
- Filament for one robot: 1911 g of ASA, 67 g of TPU and 34 g of PETG (the gripper's jaws and the coupling's discs). The
  arm's stock links, about 150 g more ASA, aren't in it.

The PETG column's walks and CoM are from §22 of the arm decisions, measured at 5059 g, before R72's 11.8 g of feet.

**Not checked:** the coxa bracket's corner under the horn arm (R65), which no build row covers, stays the leg's likeliest
crack, more so than in PETG. Compared like for like (the makers' own Z figures, 32 MPa for PETG's 42.8), its study's
margins fall from ×0.57 (walking) and ×0.79 (stall) of what is asked to about ×0.43 and ×0.59: it would hold about 1.3
times its walking load and 0.9 times the stall load. Print one bracket first and lever it by hand, as `cad/README.md`
says. On the same comparison the shank's nuts are 14 % over, not 7 (27.0 MPa allowed). You had both figures on
2026-12-06, when you chose to print the legs in ASA as drawn. ASA also shrinks more than PETG, so try the servos, the
bearings and the insert in the first leg before printing the other five.

**Cost if wrong:** set `LEG_MATERIAL` back to "PETG", with `LEG_E`, `LEG_G`, `LEG_LAYER_MPA` and `LEG_ALONG_MPA` to
PETG's 1800, 667, 14 and 47 MPa, and rebuild.

## 15. Screw holes, the plug window and the gripper's gears (R74)

### 15.1 Your call: snug screw holes, a rounded window, 20-tooth gears (R74, 2026-12-29)

**Why:** you asked for ways to improve the whole CAD. The review's list had eight items. You set aside the first four (a
stiffer coxa bracket, 6 walls, a bigger yaw bearing, steel rings under the 623s) and said "Make the changes" to the
rest. The short design is [here](2026-12-29-joint-fits-and-gear-teeth-design.md).

- **Snug holes.** `SERVO_SCREW_CLEAR` 2.4 → 2.2 mm and `HORN_SCREW_CLEAR` 3.4 → 3.2. The horn joints hold by the screws'
  friction. When a clamp relaxes, the part can shift by the slack in the hole, and that slack is now half as much for
  both. R65 had already done it for the coxa bracket's case screws. The arm's servo mounts share the constants, so they
  follow.
- **The femur's plug window** has 2 mm corners (`FEMUR_PLUG_WINDOW_R`). It cuts the femur's most stressed section.
- **The gripper's gears** have 20 teeth instead of 21, with a 0.6 mm fillet in each root corner (`TWIN_ROOT_FILLET`). The
  search rounded to the nearest count, 21, which needs a negative profile shift, and that narrows every tooth. It now
  rounds down, so the shift widens them, and picks the least stressed module. Module 2 and the 6 mm face stay.
- **Threadlocker.** The README asked for medium (blue) threadlocker. The usual one's data sheet (Loctite 243) warns that
  it can crack thermoplastics. It now asks for Loctite 425, a low-strength grade for screws in metal and plastic, and
  says how to use it: one screw at a time, a day to cure, no acetone near the prints (it dissolves ASA).
- **The check after the first hour** covers the horn, centre and axle screws too, not only the joint bolts and the belly
  plate's screw, with the robot switched off and on a stand.

**My calls:**
- **The jaws stay PETG,** though the gear formula's 28.6 MPa is now under ASA's 43. The formula leaves out the root
  corner's peak. A finite-element tooth loaded at its tip puts that near 55 MPa, 40 averaged over 0.25 mm (109 and 73
  before). The peak is over PETG's 47 too, in a spot smaller than a printed line, so the jaws keep the stronger of the
  two. *Otherwise:* ASA jaws would need a test squeeze at full stall first.
- **The holes assume M3 horn screws and M2 case screws** on both servo models, which nobody has measured. *Otherwise:*
  the README says what to change, and which drill opens a tight hole.

**What it moved:**

| | Before | After | Limit |
|---|---|---|---|
| Room round a case screw; a horn screw | 0.4; 0.4 mm | 0.2; 0.2 mm | |
| Femur's neck, LC2 at walk; low | 11.1; 10.4 MPa | 10.6; 10.0 MPa | 14.3 |
| Femur's neck, LC3 at walk; low | 13.3; 12.5 MPa | 12.7; 12.0 MPa | 28.7 |
| Gripper tooth at the servo's full stall, one jaw alone | 45.9 MPa | 28.6 MPa | 47 (PETG) |
| Contact ratio of the gears | 1.67 | 1.32 | 1.2 or more |
| The two jaws and the palm | 66.7 g | 66.5 g | |
| Robot, with the arm; without | 4913; 4019 g | 4913; 4019 g | |

- The build: 194 of 194 hard rows pass and 40 of 45 reported, the same five FAILs as before.
- The tests: 1652 pass, the slow ones among them, and 1 is skipped, as before (the STS3250 has no STEP file here).
- The gears' contact ratio fell because fewer, thicker teeth overlap less. Above 1.2 one pair still hands over to the next
  smoothly. More in the arm decisions'
  [section 23](2026-12-02-so101-arm-decisions.md#23-20-tooth-gripper-gears-2026-12-29).
- Two figures in `cad/README.md` that were already out of date are corrected: the CoM's margins while picking (190.6 mm)
  and carrying (224.5 mm).

**What to print again:** nothing has to be. Parts you already have still fit. The two jaws only work as a pair, so print
both or neither: 20 teeth don't mesh with 21. The palm you have fits the new jaws: checked at 52 angles over the
gripper's range, it clears them by as much as the new one.

**Not checked:** Loctite 425 on ASA. Its data sheet lists plastics but doesn't name ASA, so try it on scrap. It grips less
than the blue one, so the first-hour check matters more. The gear figures are a formula and a 2-D model, not a test.

**Cost if wrong:** each is one constant in `cad/params.py`; for the gears, `gear_choice`'s rule as well.
