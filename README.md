# Hexapod gait simulator (MuJoCo)

A MuJoCo model of the hexapod (18 leg servos: STS3215 on coxa and tibia, STS3250 on
femur) with tripod, ripple and wave gaits, keyboard driving, and a live readout of
each servo's load against its sustained limit. It carries a LeRobot SO-101 arm (five
more STS3215s and an STS3250 on its shoulder lift) folded on its top plate, and the arm
can pick an item off the ground.

## Install

```powershell
pip install -r requirements.txt
```

Python 3.11+ and MuJoCo 4.0+.

## Drive it

```powershell
python view.py
```

Click the viewer window, then:

| Key | Action |
|---|---|
| ↑ / ↓ | forward / back (0.02 m/s per press) |
| ← / → | turn left / right (0.1 rad/s per press) |
| Home / End | strafe left / right |
| Page Up / Page Down | body up / down (5 mm per press, 110–129 mm: the CAD's low and tall stances) |
| Insert | next gait (tripod → ripple → wave), switches at the end of the current cycle |
| Delete | stop |

The driving keys sit on the arrow/navigation block because MuJoCo's viewer already
uses letters, digits and F-keys for its own display toggles. Speed stops rising once
the gait's stride limit is reached: at the defaults 0.16 m/s forward in tripod, 0.08 in
ripple and 0.032 in wave.

The top-left panel shows the gait and command. The top-right panel shows each servo's
load as a percentage of stall: the **1 s RMS / recent peak** (the peak fades over
a few seconds). `!` marks a servo whose RMS is over its sustained limit, its rated load:
32% for the STS3250s (the femurs and the arm's shoulder lift), 33% for the STS3215s. The
terminal also prints a line when a servo crosses its limit. Every run is logged to `logs/run_<date>_<time>.csv`.

Options for `view.py` and `record.py`:

```powershell
python view.py --gait wave --swing 0.4 --step-height 0.035 --height 0.12 --terrain bumpy
```

| Option | Default | Meaning |
|---|---|---|
| `--gait` | tripod | tripod, ripple or wave |
| `--swing` | 0.5 | seconds each leg's swing takes, in every gait; the cycle is 2× this in tripod, 3× in ripple, 6× in wave |
| `--step-height` | 0.03 | foot lift, m (up to about 0.037) |
| `--stride` | 0.08 | longest foot travel per step, m (caps speed; up to about 0.098) |
| `--height` | 0.12 | hip height above ground, m (0.11–0.129: the CAD's low and tall stances) |
| `--reach` | 0.165 | horizontal hip-to-foot distance, m (0.16 or more) |
| `--terrain` | flat | flat, or bumpy: a 6 m × 6 m patch of bumps up to 3 cm with flat ground beyond (`--seed` picks the layout) |
| `--payload` | 0 | extra mass carried on the body, kg (see below) |
| `--payload-pos` | centred on top | payload centre from the body centre: forward, sideways (+ right), up, in m |
| `--no-arm` | off | the bare robot, without the SO-101 arm |
| `--pick X Y` | none | pick up an item at X, Y mm (see below) |

Settings the legs can't reach, at any body height the keys allow, are rejected at
start-up with a message. If the robot is ever asked for an out-of-reach foot position
while running, the end-of-run summary says how often.

## The arm

The default robot carries the SO-101 arm folded: 24 servos, the legs' 0–17 and the
arm's 18–23 (`shoulder_pan`, `shoulder_lift`, `elbow_flex`, `wrist_flex`,
`wrist_roll`, `gripper`), in the actuator order. `--no-arm` gives the bare robot.

The arm has these parts of our own:
- **A pan turntable** in place of the stock base. The arm turns on two 6808 bearings in a
  unit that drops into the top plate's arm pad, so the bearings carry its weight and
  tipping. The pan servo hangs under the plate and only turns it, through a coupling of
  two thin flexure discs. A new shoulder bracket, cut from the stock one, bolts to the
  unit's hub.
- **A twin-jaw gripper** in place of the stock one. The gripper servo turns one jaw,
  and a pair of printed gears turns the other jaw the same amount the other way, so
  the two close evenly from both sides. Each jaw holds a soft TPU claw,
  which bends round what it holds. It opens from −4.5° (closed) to 96° (fully open).
  In the sim the second jaw follows the first through a joint equality, not a servo.
- **A wrist camera,** an Orbbec Gemini 336 depth camera, on a printed bracket on the
  gripper's side. It looks down past the fingers at what it grips, and ahead when the
  arm is folded. In the sim it is the camera `arm_wrist_cam`, at its colour lens.
- **A rest pad** on the upper arm that the forearm lies on when folded (below).

```powershell
python view.py --pick 300 0
```

```powershell
python record.py --seconds 12 --pick 300 0 --out videos/arm_pick.mp4
```

`--pick X Y` puts a 150 g box (60 × 40 × 40 mm) on the ground at X, Y mm in the body
frame (forward, left) and plays the scripted pick: the arm reaches above the box,
lowers its open jaws round it, closes them, lifts it 80 mm, holds it for 1 s, puts it
back, lets go and folds back onto its rest. It leaves the fold elbow-first. The robot
stands still meanwhile. The box must be in the pick zone: x 260 to 340 mm and y −60 to
60 mm, just ahead of the front feet. The grasp is a weld that turns on once the jaws
close on the box, not friction.

### The stowed fold

The arm folds with its forearm lying on a printed rest. The arm stows this way so that
its wrist camera looks ahead and down, and so that the elbow rests on the pad instead of
holding the forearm up.

- **The pose** (`ARM_STOW_DEG` in `cad/params.py`): pan 0°, shoulder lift −83°, elbow
  88.28°, wrist flex 5°, wrist roll −87.21°, gripper 96° (fully open). The −83° lift was
  chosen on 2026-12-07 (`ARM_STOW_LIFT_DEG`): it lays the fold flatter, with the elbow
  23 mm lower and 3 mm above the Jetson's 10 mm air gap.
- **Where the camera looks:** 30.3° below horizontal, straight ahead, its picture level.
  The 30° was chosen on 2026-12-07 (`ARM_STOW_LOOK_DEG`) so the camera sees what the
  robot walks up to. The ground shows from 206 mm past the front feet (304 mm at the
  earlier 20°), and the camera still sees 0.5 to 2 m ahead. The wrist roll is −87.21°,
  not −90°: the official SO-101 model's roll zero sits 2.79° off, and at −90° the
  picture was rolled 3°. The gripper's approach axis points ahead and 10.3° down.
- **How far it reaches:** the gripper ends 16 mm past the front feet (x 249 mm, the feet
  at 232.9 mm). Up to 80 mm is allowed. Every other part stays behind the front feet.
- **The open jaws:** they stand out sideways to |y| 111.3 mm, past the 60 mm band that
  the rest of the arm keeps to. This was chosen on 2026-12-06. The lowest jaw part past
  60 mm is 153.6 mm high, above the legs' top (136.0 mm) and its 3 mm clearance, so the
  jaws ride above the legs. Keep that in mind for anything mounted beside the robot.
- **The rest pad:** two small cheek pads, printed as one part and one set, in TPU (the
  "pad" class). Each is 4 mm thick: 20.5 × 9.2 mm and 20.5 × 11.3 mm. They are bonded to
  the upper arm's two cheeks with a flexible polyurethane adhesive (the shoe-repair
  type), `ARM_REST_PAD_BOND`. No official part is cut, drilled or reprinted. The pad
  moves the elbow's seat from 90.72° to 88.28°.
  - The forearm's rounded edges land on the pads' inner corners, not on their faces.
    The load is a few newtons on TPU. The pads may take a set, and printed with their
    outer face down, those edges are the first layer's and may flare.
  - With the shoulder lift above 65°, a pad comes within 2 mm of the shoulder. It
    touches the shoulder from 91°. No pick goes above 61.4°. Whether to limit the lift
    in software is your call.
- **The weight on the servos while stowed:** the elbow's gravity torque is 0.78 N·m. The
  pad takes it, with a push of about 8.5 N, so the elbow servo holds nothing in the CAD's
  statics. The wrist flex holds 0.211 N·m, 87 % of its cap of 0.243 N·m. That is the
  thinnest margin (82 % at the earlier 20° camera: tipping the camera down moves its
  weight further ahead of the wrist).

#### On the robot

While stowed, limit each arm servo's torque. Use `stow_torque_fractions()` in
`hexapod/arm.py`. It gives each servo's cap as a fraction of its stall torque: 0.0825 for
the five STS3215s (0.243 N·m of 2.94) and 0.08 for the STS3250 on the shoulder lift
(0.392 N·m of 4.9; it holds 0.203 N·m there, 52 % of that). Write that fraction through
the servo's torque-limit register.

- Set the limits when the arm is stowed. Put them back to full before the arm unfolds.
- Unfold the elbow first: it opens 30° off the seat, and then the other joints move. Fold
  back in reverse, with the elbow last.
- Command the elbow at the seat (88.28°), never past it. Past the seat the elbow
  pushes into the pad, but with the stow limits on it never holds more than 0.243 N·m.
- In the sim, `reset()` sets the stow limits, and the scripted pick lifts them before it
  leaves the stow and sets them again once it is back.

In the sim at the tripod's top speed (0.16 m/s, 4 s), the stowed arm stays seated on the
pad in every step after the first second, and touches nothing else. With full limits it
stays within 0.40° of the stow; with the stow limits, within 0.49°. Both worst cases are
the wrist flex. The wrist flex's mean torque is 0.212 N·m, 87 % of its cap. The elbow
servo carries about 0.120 N·m (49 % of its cap) while seated, because the sim's contact
is soft: the forearm sinks about 0.25° into the pad. These runs carry the Jetson's case
on the deck (R70); its 77.8 g moves none of these figures. (Re-measured 2026-12-12 at
the rotor inertia and the STS3250 limit under Known limits.) Re-run on 2026-12-19 on the
pan turntable, which made the arm about 127 g heavier, most of it on the pan axis, they
are unchanged.

### Commanding the carry

The arm can also carry a 150 g item to a bin. It holds the item in its closed jaws with the forearm raised off its
rest, then the robot walks. The pose is `ARM_CARRY_DEG` in `cad/params.py`: pan 0°, shoulder lift −85°, elbow −10°,
wrist flex 89°, wrist roll −87.21°, gripper −4.5° (the closed end). Unlike the stow, nothing rests: the servos hold
the whole arm, so the carry has caps of its own, 50 % of each servo's sustained torque.

The camera sees little while it carries. It looks 14° below horizontal, and the item sits between the jaws, in the
middle of its view. A lying soda can or 500 ml bottle hides about 95 % of the ground 0.5 to 2 m ahead, the pick's
box 77 %. The robot walks to the bin seeing almost none of the ground ahead. You chose this on 2026-12-12 over a
holder on the deck or a body camera, knowing that. The details are in
[decisions section 19](docs/superpowers/specs/2026-12-02-so101-arm-decisions.md).

- **Getting in:** once the jaws hold the item (the pick's "lift"), go to the unfold pose with the jaws still
  closed on it. Then open the elbow alone, from the unfold pose's 58.28° to −10°, off the rest, and only then move
  the other joints to the carry pose. Let it settle, then write the carry caps and command the gripper to −4.5°.
  The stow's order, the elbow last, drives a lying can or bottle into the arm's own shoulder on the way.
- **Getting out:** stop walking and wait until every foot is down (1.5 s in the sim). Put the full limits back on
  every servo but the gripper. Move the other joints back to the unfold pose's angles first, the elbow still at
  −10°, then the elbow to 58.28°. Then drop the item, or in the sim lower it, open the jaws, give the gripper its
  full limit back and stow.
- **Keep the gripper on its carry cap, commanded to −4.5°, from the grasp to the release.** With its full limit
  and that target it would squeeze at its stall torque, 2.94 N·m, six times its cap. The sim's pick holds the item
  by a weld from "close" until the carry has settled, the gripper on its full limit at the angle where it stopped
  on the item. The real robot has no weld, so its gripper should go onto its carry cap at the grasp.
- **The gripper is commanded to its closed end,** −4.5°, never to the angle where the claws meet the item (10.7°
  for the box, 19.1° for the can, 18.7° for the bottle). The servo pushes against the item up to its cap, and the
  cap sets the squeeze. A servo held at the contact angle would squeeze almost nothing. The squeeze needs 0.437
  N·m to hold 150 g at 2 g with friction 0.5; the gripper's cap is 0.485 N·m.
- **The caps as register fractions:** `carry_torque_fractions()` in `hexapod/arm.py` gives each servo's cap as a
  fraction of its stall torque, joint by joint:

  | Joint | Cap (N·m) | Register fraction |
  |---|---|---|
  | shoulder_pan | 0.485 | 0.165 |
  | shoulder_lift (STS3250) | 0.784 | 0.16 |
  | elbow_flex | 0.485 | 0.165 |
  | wrist_flex | 0.485 | 0.165 |
  | wrist_roll | 0.485 | 0.165 |
  | gripper | 0.485 | 0.165 |

  The wrist flex is the thinnest: it holds 0.445 N·m, 92 % of its cap. The elbow holds 0.350 N·m (72 %) and the
  shoulder lift 0.395 N·m (50 %).
- **In the sim,** `PickScript(sim, (x, y), carry=4.0)` runs the pick, takes the item into the carry pose,
  walks the tripod for 4 s at its top speed (0.16 m/s), stands 1.5 s while the gait stops, and then unfolds,
  lowers, releases and stows. There is no `view.py` flag for it yet. `RobotConfig(arm_item_shape="can")` or
  `"bottle"` swaps the box for a lying can or bottle. With each of the three, the item ends 0.66 m ahead of where
  it was picked, and the arm touches it only with its jaws.

In the sim at the tripod's top speed, forward and sideways, with the bottle held and the carry caps on, every arm
joint stays within 0.79° of the carry pose (the wrist flex; the shoulder lift's worst is 0.48°). The wrist flex's
mean torque is 92 % of its cap, with peaks of 109 to 110 %. The tool point's peak acceleration, gravity included, is
1.07 to 1.08 g (the grip is sized for 2 g). The walks start settled; from the spawn's 5 mm landing the wrist flex sags
1.10 to 1.13°. (Re-run on 2026-12-19 on the pan turntable: the same.) The leg servos' loads
with the arm carrying are in decisions sections 19 and 21: on the pan turntable, the tripod's femur walking sideways
with the bottle goes past its sustained limit, to 100.5 % (see Known limits).

The arm's meshes and STEP files stay out of git; `python -m cad.vendor_fetch so101`
fetches them. The gripper's, the camera's, the rest pad's and the pan turntable's meshes
are made on your machine from those files and the camera's STEP (the claws are drawn
from our own parameters): see the Build section of
[cad/README.md](cad/README.md#build) for the commands. The turntable's meshes (the new
shoulder bracket and the parts that turn with it) come from `python -m cad.turntable`:
if you wrote the arm's meshes before the turntable (2026-12-12), run it once. Without
the meshes the sim draws the arm, or the parts whose meshes are missing, as their
collision boxes and works the same.

## Carry a payload

```powershell
python view.py --payload 1.0
```

```powershell
python view.py --payload 1.0 --payload-pos 0.05 0.02 0.08
```

The payload is a gold block on the body, added on top of the robot's own mass (5.08 kg
from the CAD with the arm, 4.18 kg without, so `--payload 1.0` makes a 6.08 kg robot).
By default it sits centred on top of the body: on the top of the CAD body's bounding
box, level with the top of the Jetson's case. It is a notional mass, so the stowed
arm passes through it without touching it.
`--payload-pos` places its centre relative to the body centre: forward, sideways
(positive to the right) and up, in metres. A higher block raises the centre of mass;
an off-centre block shifts load onto the legs on that side. The top-left panel and
the end-of-run summary show the payload and total mass. To keep a payload
permanently, set `payload_mass`, `payload_pos` and `payload_size` in
[hexapod/config.py](hexapod/config.py).

## Record a video

```powershell
python record.py --gait ripple --vx 0.07 --seconds 8
```

Writes `videos/ripple.mp4` and `videos/ripple.csv`, and prints distance walked and
the worst servo loads. `--vy` strafes and `--wz` turns. Keep `--fps` at 50 or below,
because the controller runs at 50 Hz.

## Plot a run

```powershell
python plot_log.py videos/ripple.csv
```

Saves a PNG of every servo's load over time, with the sustained limits. The curves
are a 1 s moving RMS, like the live readout.

## Change the robot

The robot's geometry comes from the CAD: body size, leg lengths, joint ranges, servo
masses and the walking stance are in [cad/params.py](cad/params.py), which
[hexapod/config.py](hexapod/config.py) converts to SI. `config.py` keeps the sim-only
numbers (servo torque and speed, damping, timestep, gait defaults). Change a number
in either; the model, kinematics and gaits all follow.

Masses, centres of mass and inertias come from the CAD too:
`cad/out/mass_properties.json`, committed, written by the CAD build from the printed
and bought parts (4.18 kg without the arm). The arm adds 901 g: the pan turntable
unit's fixed half with the pan servo (142 g), from the same file, and 759 g on the pan.
That is the SO-101's links from its official model, but the shoulder's, which is built
from its parts (the new bracket, the STS3250 and the turntable's turning half), plus the
gripper, the camera on its bracket and the rest pad, from their measured masses in
`cad/params.py`. After changing `cad/params.py`, rebuild it with
`python -m cad.build` and commit the file; until then the sim warns that it is out of
date. The CAD, its build and its checks are described in [cad/README.md](cad/README.md).

The sim draws the CAD's own parts too, coloured as the CAD renders: `cad/out/sim_visuals/`,
written by the CAD build (or on its own, in about 20 s, by `python -m cad.sim_visuals`).
They're for looks only. Contact still uses the sim's simple shapes (a box for the body,
capsules for the legs, spheres for the feet), which are then hidden (geom group 3), so
walking and picking behave the same with or without them. Without the folder (it's
generated and stays out of git), or after `cad/params.py` changes until you rebuild, the
sim draws the simple shapes instead, and warns when the folder is out of date.

`total_mass` (4.2 kg), the link masses and `com_forward` / `com_sideways` in
`config.py` are the original estimate. They apply only with
`RobotConfig(mass_props=None)` (or without the mass file): then the body's mass
(frame, battery, electronics) is whatever is left of `total_mass` after the legs and
servos, and `com_forward` / `com_sideways` move its centre of mass.

`python build_model.py` writes the generated model to `models/hexapod.xml` if you want
to inspect it or open it in MuJoCo's own viewer.

## What's modelled

- **Servos.** Each servo's drive (P term plus a D term, `servo_damping_ratio`) is
  capped at stall: 4.90 N·m for the STS3250, 2.94 N·m for the STS3215. On top of that
  is the motor's back-EMF damping (stall ÷ no-load speed). The servo slows under
  load, reaching zero torque at its datasheet top speed. The arm's shoulder lift is
  an STS3250; its other five use the legs' 12 V STS3215 model.
- **Load readout.** This is the servo's total motor torque, which tracks current and
  therefore heating. The readout is the RMS (root-mean-square) over a 1 s time
  constant, because heating goes with torque squared: a leg that swings between
  heavy stance and light swing reads about 20% higher than its plain average. Brief
  swing spikes aren't flagged; the recent peak shows them.
- **Sensors.** IMU (`imu_quat`, `imu_gyro`, `imu_acc`) plus, for every joint:
  - `{joint}_pos` and `{joint}_vel`;
  - `{joint}_load`, the drive output, which corresponds to the STS "present load"
    reading.

  Motor torque = load − back-EMF damping × velocity (`hexapod.telemetry.servo_torques`).
- **Gaits.** Foot targets move with the ground while lifting off and setting down,
  so the feet don't skid even when speeding up or turning. A few mm/s of slow creep
  remains from MuJoCo's soft contacts. The command is scaled down if a stride would
  exceed `--stride`. Every gait swings a leg in the same time (`--swing`, 0.5 s), so
  the gaits with more feet down have longer cycles: tripod 1 s, ripple 1.5 s, wave 3 s.
  They are slower, and gentler on the servos: their feet share the weight and their
  swings are no faster than the tripod's.

## Known limits

- **Estimated values** come from datasheets or guesses and need checking against
  hardware:
  - servo speeds and masses;
  - link masses;
  - rotor inertia (`servo_armature`: 0.0280 kg·m², Rhoban BAM's pendulum-bench fit
    of the 12 V STS3215, its model m1, and the SO-101 model's own value; taken for the
    STS3250 too, which nobody has measured);
  - the sustained limits (each servo's rated load over its stall torque: 10 of
    30 kg·cm for the STS3215, 16 of 50 kg·cm for the STS3250; the STS3250's was 40%
    until 2026-12-12);
  - servo stiffness (`servo_stall_error_deg`, the position error at which a servo
    reaches stall);
  - the D term (`servo_damping_ratio`);
  - foot friction.

  The D term shifts the simulated walking speed by a few percent, so tune it against
  a step response recorded on the real robot.
- **Not modelled:** gear friction, backlash, deadband, bus latency and battery sag.
- **No leg-to-leg collisions.** The leg shapes are placeholders, so collisions
  between legs would be meaningless. Legs only collide with the ground, the arm and
  the pick's item.
  The arm collides with the legs, itself, the ground and the item, as boxes fitted to
  its meshes, but not with the body: the CAD checks its clearance to the body.
- **Gait switching.** A switch waits for the end of the cycle, but no gait has all
  six feet down at that moment. One or two feet jump between the ground and
  mid-swing, and those servos briefly spike. The robot stays upright.
- **Tripod at full speed.** At its top speed the tripod runs close to the sustained
  limits, and sideways it has almost no margin: the femur servos' 1 s RMS reaches 99%
  of their limit walking sideways (the knees 94%), and forward the knees reach 86%
  (the femurs 84%). No servo goes over, also backward, diagonally or turning (99.4% at
  most, a tripod femur walking left). Ripple and wave
  stay well inside every limit at theirs (the femurs 72% and 66% forward, 74% and 64%
  sideways; the knees 62% and 57%, 65% and 60%). A longer `--swing` eases the tripod
  but lowers every gait's top speed. No servo's peak reaches stall at any gait's top
  speed, forward or sideways (98% at most, a tripod femur walking sideways). A servo
  being pushed backwards can momentarily exceed its stall torque. (Measured
  2026-12-19 with the arm on the pan turntable, stowed at −83°, and the Jetson's case on
  the deck, 9 s at top speed after 3 s to settle; the sweep of directions 12 s each from
  a standing start. Before the turntable: 98%, 93%, 85% and 82%, 98.5% at most.)
- **Tripod sideways, carrying.** With the bottle held in the carry pose, the tripod's
  femur walking sideways goes past its sustained limit: its 1 s RMS peaks at 100.5%
  (99.5% before the turntable). It doesn't stay over: the monitor's flag is clear at the
  end of the 9 s. Forward it reaches 82.5%, and the knees 95% sideways. Ripple and wave
  carry with room (the femurs 77% at most). To keep inside every limit, walk a carry in
  ripple or wave, or the tripod forward (decisions section 21).
- **Knee at its stop.** The ranges in the table hold each option's other settings at
  their defaults: the start-up check tries the stride's ends and the swing's top at every
  height the keys reach (with the 210 mm tibia the low stance limits them; with the
  180 mm one, 0.05 m steps and 0.12 m strides fitted). It doesn't try the swing's path in
  between, where the foot moves in and up at once. At full speed in tripod the knee is
  asked to fold to about 22° at the walk height and 16° at the low one, under its 26°
  limit, and the controller holds it at 26° (about 7% of each leg's steps at the walk
  height forward, 5% sideways; 4% or less in ripple and wave). The knee figures above
  count that. The stop is kept on purpose (R67): it eases the knee, and the foot
  swings at most 14 mm wide of its path (23 mm sideways) and 2 mm low.
- **Not included yet:** carrying an item while walking (the pick puts it back), driving
  the arm from the keyboard, RL training and real-robot code.

## Tests

```powershell
python -m pytest
```

`python -m pytest -m "not slow"` leaves out the CAD's long re-measure tests (minutes each). One test opens the viewer window for 2 seconds to check that it starts.

## Layout

| Path | What |
|---|---|
| `hexapod/config.py` | the sim's robot config (geometry from `cad/params.py`), servo specs, gait defaults |
| `hexapod/cad_props.py` | reads the CAD's mass file, `cad/out/mass_properties.json` |
| `hexapod/cad_visuals.py` | reads the CAD parts the sim draws, `cad/out/sim_visuals/` (looks only) |
| `hexapod/kinematics.py` | leg inverse/forward kinematics |
| `hexapod/arm.py` | the SO-101's kinematics, IK and statics, and the scripted pick |
| `hexapod/model_builder.py` | generates the MuJoCo model |
| `hexapod/gaits.py` | tripod / ripple / wave foot trajectories |
| `hexapod/controller.py` | command → foot targets → servo targets, settings check |
| `hexapod/telemetry.py` | servo load monitor and CSV logger |
| `hexapod/sim.py` | one simulation (used by every script and test) |
| `hexapod/keys.py` | viewer key map |
| `hexapod/cli.py` | options shared by `view.py` and `record.py`, run summary |
| `view.py`, `record.py`, `plot_log.py`, `build_model.py` | the scripts |
| `cad/` | the build123d CAD: parts, checks, STEP files, the mass file ([cad/README.md](cad/README.md)) |
| `docs/superpowers/` | design and implementation plan |
| `docs/commit-hash-map.md` | old commit hashes (cited in docs, comments and STEP names) to the current ones |

## License

Apache License 2.0: see [LICENSE](LICENSE). Copyright 2026 Alien4rmSpace.

The SO-101 arm model in `cad/vendor/so101/` (and the meshes and STEPs that
`python -m cad.vendor_fetch so101` downloads) comes from TheRobotStudio's
[SO-ARM100](https://github.com/TheRobotStudio/SO-ARM100), also Apache-2.0; its own
copy of the license sits beside it.
