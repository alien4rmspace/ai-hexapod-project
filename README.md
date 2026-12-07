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
| Page Up / Page Down | body up / down (5 mm per press, 80–170 mm) |
| Insert | next gait (tripod → ripple → wave), switches at the end of the current cycle |
| Delete | stop |

The driving keys sit on the arrow/navigation block because MuJoCo's viewer already
uses letters, digits and F-keys for its own display toggles. Speed stops rising once
the gait's stride limit is reached (0.16 m/s forward in tripod at the defaults).

The top-left panel shows the gait and command. The top-right panel shows each servo's
load as a percentage of stall: the **1 s RMS / recent peak** (the peak fades over
a few seconds). `!` marks a servo whose RMS is over its sustained limit: 50% for
the STS3250 femurs, 33% for the STS3215s. The terminal also prints a line when a servo
crosses its limit. Every run is logged to `logs/run_<date>_<time>.csv`.

Options for `view.py` and `record.py`:

```powershell
python view.py --gait wave --cycle 1.5 --step-height 0.04 --height 0.12 --terrain bumpy
```

| Option | Default | Meaning |
|---|---|---|
| `--gait` | tripod | tripod, ripple or wave |
| `--cycle` | 1.0 | seconds per full gait cycle |
| `--step-height` | 0.03 | foot lift, m |
| `--stride` | 0.08 | longest foot travel per step, m (caps speed) |
| `--height` | 0.13 | hip height above ground, m (0.08–0.17) |
| `--reach` | 0.19 | horizontal hip-to-foot distance, m |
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

The arm has three parts of our own:
- **A twin-jaw gripper** in place of the stock one. The gripper servo turns one jaw,
  and a pair of printed gears turns the other jaw the same amount the other way, so
  the two close evenly from both sides. Each jaw holds two soft TPU Fin-Ray blades,
  which bend round what they hold. It opens from −4.8° (closed) to 96° (fully open).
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

- **The pose** (`ARM_STOW_DEG` in `cad/params.py`): pan 0°, shoulder lift −70°, elbow
  88.28°, wrist flex −18°, wrist roll −90°, gripper 96° (fully open).
- **Where the camera looks:** 20.3° below horizontal, straight ahead. The gripper's
  approach axis points ahead and 0.28° down. The camera sits at 20° to that axis, so
  15° down is out of reach with this camera mount. The 20° was accepted on 2026-12-06.
  The CAD's "no 15 deg pose" line is a permanent report, not a fault, while that
  mount tilt is 20°.
- **How far it reaches:** the gripper ends 28 mm past the front feet (x 261 mm, the feet
  at 232.9 mm). Up to 80 mm is allowed. Every other part stays behind the front feet.
- **The open jaws:** they stand out sideways to |y| 111.9 mm, past the 60 mm band that
  the rest of the arm keeps to. This was chosen on 2026-12-06. The lowest jaw part past
  60 mm is 153.6 mm high, above the legs' top (128.8 mm) with 3 mm to spare, so the
  jaws ride above the legs. Keep that in mind for anything mounted beside the robot.
- **The rest pad:** two small cheek pads, printed as one part and one set, in TPU (the
  foot class). Each is 4 mm thick: 20.5 × 9.2 mm and 20.5 × 11.3 mm. They are bonded to
  the upper arm's two cheeks with a flexible polyurethane adhesive (the shoe-repair
  type), `ARM_REST_PAD_BOND`. No official part is cut, drilled or reprinted. The pad
  moves the elbow's seat from 90.72° to 88.28°.
  - The forearm's rounded edges land on the pads' inner corners, not on their faces.
    The load is a few newtons on TPU. The pads may take a set, and printed with their
    outer face down, those edges are the first layer's and may flare.
  - With the shoulder lift above 65°, a pad comes within 2 mm of the shoulder. It
    touches the shoulder from 91°. No pick goes above 61.1°. Whether to limit the lift
    in software is your call.
- **The weight on the servos while stowed:** the elbow's gravity torque is 0.80 N·m. The
  pad takes it, with a push of about 8.7 N, so the elbow servo holds nothing in the CAD's
  statics. The wrist flex holds 0.221 N·m, 91 % of its cap of 0.243 N·m. That is the
  thinnest margin.

#### On the robot

While stowed, limit each arm servo's torque. Use `stow_torque_fractions()` in
`hexapod/arm.py`. It gives each servo's cap as a fraction of its stall torque: 0.0825 for
the five STS3215s (0.243 N·m of 2.94) and 0.125 for the STS3250 on the shoulder lift
(0.6125 N·m of 4.9). Write that fraction through the STS3215's torque-limit register.

- Set the limits when the arm is stowed. Put them back to full before the arm unfolds.
- Unfold the elbow first: it opens 30° off the seat, and then the other joints move. Fold
  back in reverse, with the elbow last.
- Command the elbow at the seat (88.28°), never past it. Past the seat the elbow
  pushes into the pad, but with the stow limits on it never holds more than 0.243 N·m.
- In the sim, `reset()` sets the stow limits, and the scripted pick lifts them before it
  leaves the stow and sets them again once it is back.

In the sim at the tripod's top speed (0.16 m/s, 4 s), the stowed arm stays seated on the
pad in every step after the first second, and touches nothing else. With full limits it
stays within 0.48° of the stow; with the stow limits, within 0.69°. Both worst cases are
the landing at the start. The wrist flex's mean torque is 0.221 N·m, 91 % of its cap.
The elbow servo carries about 0.127 N·m (52 % of its cap) while seated, because the
sim's contact is soft: the forearm sinks about 0.25° into the pad.

The arm's meshes and STEP files stay out of git; `python -m cad.vendor_fetch so101`
fetches them. The gripper's, the camera's and the rest pad's meshes are made on your
machine from those files, the blades' 3MF and the camera's STEP: see the Build section of
[cad/README.md](cad/README.md#build) for the commands. Without the meshes the sim draws
the arm as its collision boxes and works the same.

## Carry a payload

```powershell
python view.py --payload 1.0
```

```powershell
python view.py --payload 1.0 --payload-pos 0.05 0.02 0.08
```

The payload is a gold block on the body, added on top of the robot's own mass (5.32 kg
from the CAD with the arm, 4.52 kg without, so `--payload 1.0` makes a 6.32 kg robot).
By default it sits centred on top of the body: on the top of the CAD body's bounding
box, level with the lidar's top. It is a notional mass, so the stowed arm passes
through it without touching it.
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
and bought parts (4.52 kg without the arm). The arm adds 798 g: its base with the pan
servo (91 g), from the same file, and 707 g on the pan. That is the SO-101's links from
its official model, with the STS3250's extra 19.5 g on the shoulder, plus the gripper,
the camera on its bracket and the rest pad, from their measured masses in
`cad/params.py`. After changing `cad/params.py`, rebuild it with
`python -m cad.build` and commit the file; until then the sim warns that it is out of
date. The CAD, its build and its checks are described in [cad/README.md](cad/README.md).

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
  exceed `--stride`.

## Known limits

- **Estimated values** come from datasheets or guesses and need checking against
  hardware:
  - servo speeds and masses;
  - link masses;
  - rotor inertia (`servo_armature`);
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
- **Fast swings.** At a 1 s cycle, wave and ripple swing each leg in 0.17 s and
  0.33 s, so servo peaks briefly reach 100–115% of stall. A servo being pushed
  backwards can momentarily exceed its stall torque. A longer `--cycle` eases this.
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
