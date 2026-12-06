# Hexapod gait simulator (MuJoCo)

A MuJoCo model of the hexapod (18 leg servos: STS3215 on coxa and tibia, STS3250 on
femur) with tripod, ripple and wave gaits, keyboard driving, and a live readout of
each servo's load against its sustained limit. It carries a LeRobot SO-101 arm (five
more STS3215s and an STS3250 on its shoulder lift) stowed on its top plate, and the arm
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
python view.py --gait wave --cycle 1.5 --step-height 0.035 --height 0.12 --terrain bumpy
```

| Option | Default | Meaning |
|---|---|---|
| `--gait` | tripod | tripod, ripple or wave |
| `--cycle` | 1.0 | seconds per full gait cycle |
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

The default robot carries the SO-101 arm stowed: 24 servos, the legs' 0–17 and the
arm's 18–23 (`shoulder_pan`, `shoulder_lift`, `elbow_flex`, `wrist_flex`,
`wrist_roll`, `gripper`), in the actuator order. `--no-arm` gives the bare robot.

```powershell
python view.py --pick 300 0
```

```powershell
python record.py --seconds 12 --pick 300 0 --out videos/arm_pick.mp4
```

`--pick X Y` puts a 150 g box (60 × 40 × 40 mm) on the ground at X, Y mm in the body
frame (forward, left) and plays the scripted pick: the arm reaches above the box,
lowers its open jaws round it, closes them, lifts it 80 mm, holds it for 1 s, puts it
back, lets go and stows. The robot stands still meanwhile. The box must be in the pick
zone: x 260 to 340 mm and y −60 to 60 mm, just ahead of the front feet. The grasp is a
weld that turns on once the jaws close on the box, not friction.

The arm's meshes and STEP files stay out of git; `python -m cad.vendor_fetch so101`
fetches them. Without them the sim draws the arm as its collision boxes and works the
same.

## Carry a payload

```powershell
python view.py --payload 1.0
```

```powershell
python view.py --payload 1.0 --payload-pos 0.05 0.02 0.08
```

The payload is a gold block on the body, added on top of the robot's own mass (4.87 kg
from the CAD with the arm, 4.28 kg without, so `--payload 1.0` makes a 5.87 kg robot).
By default it sits centred on top of the body: on the top of the CAD body's bounding
box, level with the Jetson's top. It is a notional mass, so the stowed arm passes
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
and bought parts (4.28 kg without the arm). The arm adds its printed base, from the
same file, and the SO-101's links, from its official model with the STS3250's extra
19.5 g on the shoulder (596 g in all). After changing `cad/params.py`, rebuild it with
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
  - rotor inertia (`servo_armature`: the SO-101 model's STS3215 value, 0.028 kg·m²,
    taken for the STS3250 too);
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
  0.33 s. At full speed, servo peaks briefly reach about 100% of stall in ripple and
  140% in wave. A servo being pushed backwards can momentarily exceed its stall
  torque. The knee servos' 1 s RMS also runs close to their sustained limit at full
  speed: the worst knee's peaks at 86% of it in tripod, 97% in ripple and 100% in wave
  (96%, 103% and 103% before the 210 mm tibia). A longer `--cycle` eases this.
- **Knee at its stop.** The ranges in the table hold each option's other settings at
  their defaults: the start-up check tries the stride's ends and the swing's top at every
  height the keys reach (with the 210 mm tibia the low stance limits them; with the
  180 mm one, 0.05 m steps and 0.12 m strides fitted). It doesn't try the swing's path in
  between, where the foot moves in and up at once. At full speed in tripod the knee is
  asked to fold to about 22° at the walk height and 16° at the low one, under its 26°
  limit, and the controller holds it at 26° (about 7% of each leg's steps at the walk
  height). The knee's 86% above counts that; were the knee free to fold that far, it
  would read 89%. The stop is kept on purpose (R67): it eases the knee, and the foot
  swings at most 14 mm wide of its path (23 mm sideways) and 2 mm low.
- **Not included yet:** carrying an item while walking (the pick puts it back), driving
  the arm from the keyboard, RL training and real-robot code.

## Tests

```powershell
python -m pytest
```

One test opens the viewer window for 2 seconds to check that it starts.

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
