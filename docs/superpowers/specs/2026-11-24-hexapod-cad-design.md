# Hexapod CAD (build123d) — Design

Status: approved 2026-11-25

> **Update 2026-12-04: no lidar.** The user dropped the LDROBOT D500 ("we're not using lidar anymore, we're just
> using the camera on the arm now"): the camera on the SO-101's wrist is to be the robot's only sensor. The lidar,
> its mast and the body's scan-plane check are off the CAD; what this page says about them stands as history. The
> kill switch keeps its place at the deck's rear edge, in a printed cradle (`cad/parts/kill_cradle.py`) that is the
> mast's old foot.

Requirements live in the user's brief,
[2026-11-24-hexapod-cad-brief.md](2026-11-24-hexapod-cad-brief.md) (third version: 180 mm
tibia, walking / low / tall stances, ≥ 100 mm ground clearance). This document adds what was
decided since and the builder's calls. Where the two disagree, the brief wins unless a
decision below says otherwise.

## Intent

A printable PETG/TPU body and six legs for the trash-picking hexapod, so the real robot can be
printed and assembled. The same numbers drive the MuJoCo simulator in this repo, so the sim
walks the robot that actually gets printed. That matters now for gait testing and later for
training a walking policy that transfers to the hardware. The arm comes later: this design
only reserves its mount and leaves room for its mass.

## Goals

- Everything in the brief's deliverables (§1): parametric build123d project, one module per
  part, STEP per printed part plus assembly, mass/CoM/inertia report, URDF (+ MJCF), README.
- One source of truth: `cad/params.py` feeds both the CAD parts and the sim's `config.py`.
- The sim uses CAD-measured mass, CoM and inertia for the torso and every leg link.

## Non-goals

- Arm, gripper, arm camera mount (mount pad and cable pass-through only).
- FEA. Stiffness is checked with beam calculations (see Checks).
- Wiring harness, schematics, firmware.
- Changing gaits or the controller beyond what the new dimensions require.
- Isaac Lab setup (the URDF is ready for it, nothing more).

## Anti-goals

- Sim and CAD numbers drifting apart without anything noticing.
- Parts that fail on the P1P: too big for the bed, supports everywhere, threads in plastic.
- Bought parts modelled from guesses when a STEP file can be had.
- Making the sim need build123d installed just to run.

## Decisions made with the user

1. The third version of the brief replaces the earlier two. Its walking stance is the design
   stance: the assembly pose, and the pose for the clearance, CoM and adjacent-leg checks.
2. The CAD drives the sim, through approach 1 below.

With the 180 mm tibia, the sim's current gait (30 mm step, 80 mm stride) fits inside the
brief's joint limits at every body height from 67 to 199 mm, checked with the sim's own IK and
gait limits. So the gait defaults stay as they are.

## Approaches considered (how the sim gets the CAD's numbers)

1. **Plain params file + generated mass-properties JSON (chosen).** `cad/params.py` is plain
   Python the sim can import for dimensions and joint limits. Each CAD build writes
   `cad/out/mass_properties.json`, which the sim reads for masses and inertias. Sim stays fast,
   keeps stable primitive contact shapes, and doesn't need build123d. Cost: the JSON is only as
   fresh as the last CAD build, so a test catches staleness.
2. **Sim loads the CAD-generated MJCF.** True shapes and mesh collisions, but the actuators,
   sensors, terrain and payload block in `model_builder.py` would move into the CAD generator,
   mesh foot contacts are slower and less stable, and most model tests get rewritten.
3. **Sim measures the CAD at start-up.** Always in sync, but every sim start spends seconds
   building solids and needs the CAD install. Ruled out.

## Project layout

```
cad/
  params.py         every dimension (mm, deg), joint range, bought-part mass and placement;
                    pure Python, no build123d import
  vendor/           bought-part STEP files (gitignored) + MANIFEST.md (source URL, date, sha256)
  vendor_parts.py   loads a vendor STEP; falls back to a datasheet-sized box and flags it
  fasteners.py      M3 clearance hole, captive nut pocket, nut slot, 623 bearing seat helpers;
                    every call registers itself in the fastener BOM
  parts/            one module per printed part (coxa bracket, femur, tibia, foot cap,
                    body plates, spacers, battery rail and latch, electronics deck,
                    lidar mast, arm pad ...)
  leg.py            one leg built in the sim's joint frames; forward kinematics from params
  assembly.py       all parts at the design stance; assembly STEP
  checks.py         bed fit, range-of-motion collisions, clearances, beam deflection
  mass_report.py    out/mass_properties.json + out/mass_report.md
  urdf.py           urdf/hexapod.urdf + urdf/meshes/ (visual + coarse collision);
                    MJCF by compiling the URDF with MuJoCo and saving it
  render.py         PNG renders through MuJoCo's offscreen renderer (no new dependency)
  build.py          `python -m cad.build` runs every step and prints the checks
  README.md         assumptions, unresolved items, M3 screw list by length, nut count
  out/              build output; gitignored except mass_properties.json
requirements-cad.txt  build123d==0.13.0 (sim's requirements.txt unchanged)
```

Printed-part STEPs are exported in their print pose (flat face on z = 0) so they go straight
to the slicer; the assembly STEP uses the assembled pose.

## Conventions

- `params.py` is in mm and degrees; `config.py` converts to m and rad.
- Printed parts aren't solid, so masses aren't either (builder's call, correctable). Each part
  type has `PRINT_WALLS`, `PRINT_LINE_W` and `PRINT_INFILL`. Defaults: coxa brackets, femurs
  and tibias 5 walls / 40 % gyroid; plates, spacers, deck and mast 3 walls / 20 %; TPU feet
  3 walls / 15 %. The mass report treats each part as a solid skin (surface area × wall
  thickness, capped at the part volume) plus infill at that fraction, and spreads the result
  as a uniform effective density for CoM and inertia. The stiffness check counts the skin only
  and ignores infill, which errs on the safe side.
- Body frame: x forward, y left, z up. Origin at the body centre in the hip plane (z = 0 at
  the femur axes; coxa yaw never changes their height).
- Link frames are the sim's (`hexapod/kinematics.py`): coxa frame on the hip yaw axis with x
  outward; femur frame on the femur axis, rotating about −y, zero = femur level; tibia frame on
  the knee axis, zero = tibia perpendicular to the femur. Each part is modelled in its link's
  zero-pose frame, and `assembly.py` poses links with the same forward kinematics as the sim,
  so the CAD foot and the sim foot land in the same place.
- Knee angle (brief) = 90° + sim tibia angle. Brief range 20°–160° → sim −70° to +70°.
  The printed tibia only clears the femur from 27.1°, so `KNEE_RANGE_DEG` is 28°–160°
  (sim −62° to +70°); the gait needs ≥ 33°.
- Foot: TPU cap with a hemispherical tip of radius `FOOT_R`, its sphere centre on the tibia
  axis at `TIBIA_LEN − FOOT_R` from the knee. The sim uses
  `tibia_length = TIBIA_LEN − FOOT_R` and `foot_radius = FOOT_R`.
- Stances are set by foot position: reach (femur axis to foot, horizontal) and height (femur
  axis to ground), as `WALK_REACH` / `WALK_HEIGHT`, `LOW_*`, `TALL_*`. The angles are
  derived:

  | Stance | Reach | Height | Femur | Knee | Sim tibia |
  |---|---|---|---|---|---|
  | Walking (design) | 85 mm | 120 mm | 29.4° | 53.9° | −36.1° |
  | Low | 100 mm | 94 mm | 45.3° | 50.0° | −40.0° |
  | Tall | 81 mm | 129 mm | 23.8° | 56.3° | −33.7° |

  These agree with the brief's angles within 0.75°. Taken alone, the brief's walking angles
  would put the foot 83 mm out instead of 85 mm; reach and height win.

## Sim integration

- `RobotConfig` defaults for body width/length, corner angle, link lengths, foot radius, joint
  ranges and servo masses come from `cad.params`. `GaitParams` defaults come from the walking
  stance: `body_height` 0.120 m, `stance_reach` 0.165 m (coxa axis to foot). The body-height
  keys span the low to tall stances: `min_body_height` 0.094 m, `max_body_height` 0.129 m.
  Step height and stride stay at 30 mm and 80 mm. The sim keeps one stance reach at every
  height, so its low and tall poses put the feet 85 mm out rather than the brief's 100 mm and
  81 mm; the CAD checks use the brief's exact poses. The `config.py` header changes to say
  geometry lives in `cad/params.py`; sim-only numbers stay in config.
- When `cad/out/mass_properties.json` exists, `model_builder.py` gives the torso and each
  link an `<inertial>` (mass, CoM, full inertia) from it and the collision geoms become
  massless. Without the JSON, today's estimates are used, so the sim keeps working before the
  CAD exists. `total_mass` becomes the CAD total plus `MASS_WIRING_ALLOWANCE`.
- The JSON stores a hash of `params.py`. A test fails when they don't match; the sim prints a
  warning.
- Collision shapes stay primitive: capsules, foot spheres, a torso box sized from the CAD body
  envelope.
- Tests that hard-code old numbers (150 mm tibia in `test_kinematics.py`, 150 mm width,
  height-clamp limits, ...) are updated to read from config. The payload block feature stays.
- All work happens on a branch. The sim integration step waits until the user has committed
  their current uncommitted sim edits.

## Mechanical architecture (builder's calls, correctable)

- **Clearance floor:** `BODY_FLOOR = −20 mm` (below the femur axis) is the lowest any body
  part may go: plate undersides, coxa servos, nut heads, battery rail. The coxa brackets swing
  right under the body edge, so they obey the same floor even though they belong to the legs.
  Only the femur servo housings (centred on the femur axis, ±12.4 mm with their long side
  horizontal) and the femur and tibia links go lower.
- **Body:** bottom and top PETG plates sandwich the six coxa servos, tied by printed spacer
  walls with through-bolts. The bottom plate's underside, nut heads included, sits at
  `BODY_FLOOR`; the body rises from there. Each plate is one piece if it fits 250 × 250 mm,
  otherwise split at x = 0 with a bolted lap joint.
- **Coxa:** STS3215 standing vertically in the body, its lowest point at or above
  `BODY_FLOOR`. The coxa bracket is a C around the plate edge: horn on one side, 623 bearing on
  an M3 axle on the other. The brief only demands dual support for pitch joints; it's added
  here too because the coxa carries the whole leg's bending moment. The bracket carries the
  STS3250 femur servo with its axis horizontal, 80 mm out.
- **Femur:** ribbed link, horn side on the STS3250 output, 623 idler on the far side. Carries
  the tibia STS3215 at the knee end (where the sim already puts that mass).
- **Tibia:** I-beam or ribbed section, prints flat on its side; knee clevis (horn + 623 idler)
  at the top, spigot at the tip for the TPU cap, which is retained by one M3 through-bolt.
- **Battery:** sits on the bottom plate at the rear on a slotted rail and slides out the back
  between the rear legs; held by a printed latch with M3 hardware; passes through a top-plate
  cutout if it's taller than the gap. Rail travel `BATT_RAIL_TRAVEL` is as long as the rear
  structure allows (target ≥ 60 mm). The battery alone can't centre the CoM once the arm is on:
  a 1.0 kg `ARM_MASS` about 0.2 m ahead of centre would need the 690 g battery about 0.29 m
  further back, more than the whole hip-to-hip length. So the report gives the CoM and the
  tripod stability margin with the battery fully rearward, and balancing the arm is left to the
  arm design.
- **Electronics deck** above the top plate: Jetson with its fan side open, ESP32 beside it,
  Waveshare adapter plus a reserved slot for a second, buck converters in the airflow. BNO085 on
  the bottom plate at the geometric centre. Kill switch on the rear face; fuse and XT60s inline
  between the battery leads and power distribution.
- **Arm pad:** front of the top plate, centred, `ARM_MOUNT_*` bolt pattern, local ribs tying it
  into both plates, cable pass-through to the interior.
- **Lidar:** on top of the body near its centre, raised on a printed mast of height
  `LIDAR_MAST_H` if needed. Its scan plane must clear the knees: about 59 mm above the femur
  axis at the walking stance and 85 mm at the low stance. At the low stance the top of a 30 mm
  step lifts them to about 111 mm, plus the knee servo's housing. Default: the scan plane sits
  10 mm above the highest leg point across the low-to-tall range, and the mast is zero if the
  deck already clears that. The arm's future blocked sector is reported, not solved.
- **Cables:** each link gets a cable channel and clip points; a slack loop at each joint sized
  for its full range; a cable keep-out envelope is part of the range-of-motion sweep.

## Checks (run and printed by `python -m cad.build`)

- Bed fit: every printed part in its print pose ≤ 250 × 250 × 250 mm (3 mm margin), flat
  face on z = 0.
- Ground clearance (hard requirement): the lowest body point is ≥ 100 mm off the ground at
  the walking stance, i.e. nothing below `BODY_FLOOR`. The build fails if not. Clearance at
  the low and tall stances is reported (low comes out around 74 mm, as the brief expects).
- Range of motion, at all three stances: each leg sweeps its full coxa range with neighbours
  at that stance; also neighbours at opposite stride extremes of the tripod gait. Femur and
  knee limits swept for link-to-link and link-to-body interference. Minimum clearances
  reported. The gait uses the knee down to 33° and the femur up to 68° (low stance, top of the
  step). The sweep must show those are physically reachable, and it reports how far the full
  20° knee fold and +90° femur actually get.
- CAD foot at the design stance matches the sim's forward kinematics within 0.5 mm.
- Every nut pocket has ≥ 2 mm of material around it (checked by the fastener helper).
- Stiffness: foot deflection under the worse of the walking and low stance loads (femur
  1.65 N·m, tibia 0.3 N·m) × `SHOCK_FACTOR` (default 2), from beam theory on each link's
  weakest section, PETG modulus `PETG_E` (default 1.8 GPa). Target < 1 mm. Not FEA; the
  report says so.
- Mass: per link and total; CoM without the arm and with `ARM_MASS`; with the arm on, the CoM
  and tripod stability margin at full rearward battery travel, plus the battery position that
  would centre it (reported, not designed for).
- Lidar scan-plane clearance over the legs, and the leg shadow sectors (if any).

## Bought parts

| Part | STEP source | Status |
|---|---|---|
| STS3215 | SO-ARM100 GitHub repo (TheRobotStudio); to confirm | ask before download |
| STS3250 | none public found. Retailers list 45.22 × 24.72 × 35 mm, 74.5 g, 25T spline, double shaft; the STS3215 is listed at 45.2 × 24.7 × 35 mm | needs a vendor STEP or the user's measurements of horn and hole pattern before the femur is final |
| Jetson Orin Nano Super dev kit | NVIDIA Jetson Download Center (needs login); same hardware as the Orin Nano dev kit | user downloads into `cad/vendor/` |
| LDROBOT D500 | Waveshare D500 wiki, "3D model" resource (sensor 54 × 46.29 × 35 mm, 45 g) | ask before download |
| Battery (DIY) | box from `BATT_*` | — |
| ESP32, Waveshare adapter, BNO085, bucks, kill switch, fuse, XT60 | datasheet-sized boxes | flagged in README |

Each bought-part mass in `params.py` carries a comment with its source. The STS3250 goes to
74.5 g (retailer listing) from the sim's current 72 g estimate. Vendor STEPs stay out of git:
NVIDIA's file is unlikely to be redistributable, and the manifest records where each came from.

## Open items (defaults in place, listed in the README)

- Buck converter part: placeholder envelopes `BUCK_SERVO_SIZE` (×2) and `BUCK_JETSON_SIZE`.
- Arm bolt pattern: placeholder 4× M3 on a 40 × 40 mm square.
- STS3250 geometry, until a STEP or measurements arrive.

## Left to the builder

Exact part shapes, rib layouts, print orientations, fastener placement and screw lengths
(rounded to standard M3 lengths), within the brief's rules and the calls above.
