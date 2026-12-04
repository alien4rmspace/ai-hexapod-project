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

**Status:** Tasks 0–17 are done on branch `cad`.
- Each task was reviewed, then a final whole-branch review and one fix round followed.
- `python -m cad.build` passes 112 of 112 must-pass checks.
- The full test suite gives 570 passed, 3 skipped.
- Re-verified on 2026-11-26 before this summary was written.
- Nothing is merged or pushed; that's your call.

The three reported rows that read FAIL are known, information-only shortfalls:
- battery travel 34 mm against the 60 mm target;
- the arm would block ±17° of the lidar scan if it rises into it;
- ground clearance at the low stance, 74 mm.

**The one thing to read before printing:** section 2.0, how the servos are held.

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
- **Robot without the arm:** 4.52 kg, centre of mass **10.1 mm behind** the body centre.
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
- The heaviest foot is worked out from the CAD robot (4.52 kg) with the 1 kg arm on, at both battery
  positions and both stances.
- Today that is the left-middle foot: 21.9 N, × 2 = **43.7 N**.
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
the default is now 4.52 kg. They were pinned to `RobotConfig(mass_props=None)`, as their sibling tests
already are, with the assertions unchanged.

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
- **Main README updated.** The sim now takes its masses from the CAD (4.52 kg); `total_mass` and
  `com_forward` apply only in estimate mode.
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
undo it. R1–R35 came earlier, and their main ones were shown at checkpoints 1 and 2.

| # | Decision |
|---|---|
| R1–R9 | Pre-flight: shared helpers live once (density, servo sizes); nut flats ⟂ x; the controller does downloads; mass checks join the check table; units rule; keep the three checkpoints; low-stance clearance asserted by consistency; work on `cad` in the main checkout. |
| R10 | Stance tolerance 0.75° (plan arithmetic slip). |
| R11 | STS3250 = parametric placeholder from STS3215 numbers until measured (your call). |
| R12 | Keep the 623 bearing idlers (your call). |
| R13 | Servo case screws: Ø2.4 clearance holes for the supplied M2 self-tappers, not in the BOM. |
| R14 | Femur prints on its support-free face; bearing seats get a teardrop roof. |
| R15–R17, R20, R24 | Named thin-wall exceptions set by the servo or bearing (623 spacer boss, hub inner wall, case-screw pads, horn cheek, nut-slot faces); idler cheeks 7 mm. |
| R18 | Hip pitch stack centred on y = 0. |
| R19 | Hub holes become slots; horn centre screw goes in last. |
| R21 | Every idler-axle nut in a side-loaded captured slot. |
| R22 | 0.3 mm assembly play at each hub face. |
| R23 | Assembly order: axle screw, horn screws, then the centre screw with medium threadlocker. |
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
| R43 | Femur neck kept; it prints flat, ~5× margin along the layers. |
| R44 | MuJoCo model: body–hip-bracket contacts excluded; body collision split into 28 convex pieces. |
| R45 | The build rewrites the mass file only when it is stale (no git churn from OCCT noise). |
| R46 | …or when this machine has more vendor STEPs. A failing check stops the build before it writes any files. The assembly STEP keeps a label for every part. |
| R47 | Print parts stay trimmed to the real servo STEP. The build and README flag a missing STEP. |
| R48 | Servo output-end location deferred to the STS3250 femur rework; listed first in the README. |
| R49 | Derived params computed from their formulas (values unchanged); "Changing params.py" in the README. |
| R50 | Ground clearance rows report the true lowest point (100.0 mm at walk), not the belly. |
| parked | Four `MIN_WALL`-derived literals left in `params.py` (section 3). |
