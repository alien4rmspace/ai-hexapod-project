# Hexapod CAD Design Brief

> **Update 2026-12-04: no lidar.** The user dropped the LDROBOT D500 ("we're not using lidar anymore, we're just
> using the camera on the arm now"): the camera on the SO-101's wrist is to be the robot's only sensor. The lidar,
> its mast and the body's scan-plane check are off the CAD; what this page says about them stands as history. The
> kill switch keeps its place at the deck's rear edge, in a printed cradle (`cad/parts/kill_cradle.py`) that is the
> mast's old foot.

Design a 3D-printable hexapod chassis and legs in **build123d** for a trash-picking robot. **Scope: body and six legs only.** Do not design the arm, gripper, or arm camera mount; just reserve a mounting point for the arm (section 6). Work incrementally: build one part, render it, measure it, then move on. Import manufacturer STEP files for every bought part instead of modeling them from guesses.

## 1. Deliverables

- One build123d project with **every dimension below as a named variable** at the top of a `params.py` (no magic numbers in part code).
- One module per part; a top-level `assembly.py` that places all parts at the design stance.
- STEP for every printed part, plus a full-assembly STEP. No STL exports for printing; parts are sliced from STEP.
- A report of mass, center of mass, and inertia per link and for the whole robot (PETG density 1.27 g/cm³, TPU 1.21 g/cm³, bought parts at their real masses).
- A URDF (and MJCF if easy) generated from the same parameters, with inertias, joint axes, and joint limits. The URDF script writes its own per-link meshes (a visual mesh and a simplified collision mesh) into `urdf/meshes/` as build output; these are only for the simulator.
- A short README listing assumptions and anything you could not resolve.

## 2. Leg geometry (from the torque simulator)

| Parameter | Value | Definition |
|---|---|---|
| `COXA_LEN` | 80 mm | hip yaw axis → femur pitch axis, horizontal |
| `FEMUR_LEN` | 120 mm | femur pitch axis → knee axis |
| `TIBIA_LEN` | 180 mm | knee axis → foot contact point. Prioritize stiffness (ribbed or I-beam section) |
| Joints per leg | 3 | coxa yaw, femur pitch, tibia pitch |
| Legs | 6 | 18 leg servos total |

**Hard requirement:** ≥ 100 mm ground clearance (ground to the lowest point of the body, including hanging servos, nut heads and battery rail) at the walking stance.

Walking stance (main assembly pose):
- Foot reach from femur axis: 85 mm horizontal
- Femur axis height above ground: 120 mm
- Femur ≈ 29° up from level, knee ≈ 54° (femur-to-tibia)

To meet the clearance requirement, nothing on the body may hang more than 20 mm below the femur pitch axis. Mount the hip servos so the body sits mostly above the femur axes.

Low stance (from the simulator's latest saved pose; stable, but does not meet the 100 mm clearance — use on slopes or under heavy load, and check for collisions here too):
- Foot reach 100 mm, femur axis height 94 mm, femur 45°, knee 50°

Tall stance (obstacles and curbs; check for collisions here too):
- Foot reach 81 mm, femur axis height 129 mm, femur ≈ 24°, knee ≈ 57°

## 3. Body layout

| Parameter | Value |
|---|---|
| `BODY_WIDTH` (hip axis to hip axis, left ↔ right) | 180 mm |
| `BODY_LENGTH` (front hip axes to rear hip axes) | 180 mm |
| `CORNER_SPLAY` | 60° from straight sideways, corner legs angled toward front/rear (spider-style) |
| Middle legs | point straight sideways |

With body center at the origin (X forward, Y left, Z up), corner-leg hip yaw axes sit at X = ±90 mm, Y = ±90 mm, and middle-leg hip yaw axes at X = 0, Y = ±90 mm.

## 4. Servos

| Joint | Servo | Notes |
|---|---|---|
| Coxa (hip yaw) | Feetech **STS3215** (12 V, 30 kg·cm) | ×6 |
| Femur (pitch) | Feetech **STS3250** (12 V, 50 kg·cm) | ×6 — highest load joint |
| Tibia (knee) | Feetech **STS3215** | ×6 |

- Import official STEP models. Do **not** assume the STS3250 and STS3215 have identical bodies, horns, or hole patterns — check each.
- Every pitch joint is **dual-supported**: servo horn on one side, a ball bearing on the opposite side. Use an **M3 screw as the idler axle** through a **623 bearing (3 × 10 × 4 mm)**, secured with an M3 nut; expose bearing dimensions as parameters.
- Leave room for each servo's daisy-chained bus cable to route along the leg without pinching at any joint limit.

Static loads at the design stance (worst leg, tripod gait, 4.2 kg robot): walking stance femur ≈ 1.4 N·m (~29% of STS3250 stall), tibia ≈ 0.3 N·m (~11% of STS3215 stall); low stance femur ≈ 1.65 N·m (~34%), tibia ≈ 0.26 N·m (~9%); coxa near zero. Links must stay stiff under these loads plus walking shocks; target < 1 mm foot deflection.

## 5. Joint ranges (defaults — make them parameters)

- Coxa yaw: ±45°
- Femur pitch: −60° to +90° from level
- Knee (femur-to-tibia angle): 20° to 160°

No self-collision between adjacent legs across the full coxa range at the design stance.

## 6. Payload and components to place on the body

| Component | Placement / constraint |
|---|---|
| Arm mount (reserved, not designed) | Flat, rigid pad at the front of the body, centered, with a parametric bolt pattern (`ARM_MOUNT_*` variables; placeholder 4× M3 on a 40 × 40 mm square). Keep the area free of other components, and leave a cable pass-through to the body interior. A later arm will hold trash while walking, so stiffen this area. |
| Battery: DIY LiFePO4 **4S2P, 8× 26650 cells**, brick layout (cells lying with axes fore–aft, 4 across × 2 stacked) | Envelope ≈ **110 wide × 70 long (fore–aft) × 56 tall mm** (`BATT_*` parameters), ≈ **690 g**. Rear of the body, low as possible. Both main leads exit the front face of the pack (toward the body center). Mount it on a slotted rail so it can slide fore–aft to rebalance once the arm is added. Must be removable for charging without disassembling the robot. |
| NVIDIA Jetson Orin Nano Super dev kit | Inside or on top of body with airflow to its fan. Import its STEP. |
| ESP32 dev board | Near the Jetson. |
| Waveshare Bus Servo Adapter (A) | One for the legs now; leave space for a second (arm) later. |
| Buck converters: servo rail(s) + Jetson rail | Mounted with airflow; size from the chosen part's datasheet. |
| LDROBOT **D500** 2D lidar | Top of the body, unobstructed 360° view — nothing above its scan plane. |
| BNO085 IMU | Near the body's geometric center, rigidly mounted. |
| Kill switch, fuse, XT60 connectors | Kill switch reachable from outside. |

Report where the combined center of mass lands without the arm; it should sit near the body center at the design stance. Also report it with a placeholder mass at the arm mount (parameter `ARM_MASS`, default 1.0 kg, centered 100 mm forward of the mount and 80 mm above it) so the battery position needed later is known.

## 7. Manufacturing rules

- Printer: Bambu Lab P1P, build volume **256 × 256 × 256 mm**. Every part must fit and have a flat face to print on without supports where possible.
- Frame and links: **PETG**. Feet: **TPU** caps that press or bolt onto the tibia tip.
- Fasteners: **M3 screws and M3 hex nuts only** — no heat-set inserts, no M2, no self-tapping into plastic. Every printed-to-printed joint is a through-bolt with a nut.
  - Clearance hole: 3.4 mm (`M3_CLEAR`).
  - Captive nut pocket: hexagonal, 5.8 mm across flats, 2.8 mm deep (`M3_NUT_AF`, `M3_NUT_DEPTH`), oriented so the nut can't spin while tightening. Where possible, print pockets so they don't need supports (hex pocket opening on the build-plate side, or a sliding nut slot from the side).
  - Keep ≥ 2 mm of material around every nut pocket.
  - Exception: servo-to-horn and servo case screws are the ones supplied with the Feetech servos.
- In the README, list every M3 screw by length and count, plus the total nut count.
- Clearances: 0.2 mm for press fits, 0.3 mm for slip fits.
- Minimum wall: 3 mm on load-bearing parts; add ribs on the femur link.
- Split the body into plates or shells that fit the bed and bolt together.

## 8. Working order

1. Import servo STEPs, build the femur link and its bracket first; render and measure.
2. Coxa bracket, then tibia with foot.
3. Assemble one leg at the design stance; check range-of-motion collisions.
4. Body plates with the six hip mounts.
5. Place components, check clearances and center of mass.
6. Pattern the remaining legs, export STEP, generate URDF.

## 9. Open items (use the default, list it in the README)

- Exact buck converter part (determines its footprint).
- Final arm mount bolt pattern (replace the placeholder once the arm base is designed).
