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
the gait's stride limit is reached: at the defaults 0.16 m/s forward in tripod, 0.08 in
ripple and 0.032 in wave.

The top-left panel shows the gait and command. The top-right panel shows each servo's
load as a percentage of stall: the **1 s RMS / recent peak** (the peak fades over
a few seconds). `!` marks a servo whose RMS is over its sustained limit: 40% for
the STS3250 femurs, 33% for the STS3215s. The terminal also prints a line when a servo
crosses its limit. Every run is logged to `logs/run_<date>_<time>.csv`.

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

The payload is a gold block on the body, added on top of the robot's own mass (4.79 kg
from the CAD with the arm, 4.19 kg without, so `--payload 1.0` makes a 5.79 kg robot).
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
and bought parts (4.19 kg without the arm). The arm adds its printed base, from the
same file, and the SO-101's links, from its official model with the STS3250's extra
19.5 g on the shoulder (596 g in all). After changing `cad/params.py`, rebuild it with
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
  - rotor inertia (`servo_armature`: 0.0261 kg·m², Rhoban BAM's pendulum-bench fit
    of the 7.4 V STS3215, its model m1; the SO-101 model's 0.028 is 7% higher; taken
    for our 12 V STS3215 and the STS3250 too);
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
- **Tripod at full speed.** At its top speed the tripod's knee servos run closest to
  their sustained limit: a 1 s RMS of 83% of it walking forward, 90% sideways.
  Ripple and wave stay well inside every limit at theirs (knees 60% and 53% forward,
  62% and 56% sideways). A longer `--swing` eases the tripod but lowers every gait's
  top speed. No servo's peak reaches stall at any gait's top speed, forward or
  sideways (97% at most, a tripod femur walking sideways). A servo being pushed
  backwards can momentarily exceed its stall torque. (Measured 2026-12-06 with the
  210 mm tibia, 9 s at top speed after 3 s to settle.)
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

One test opens the viewer window for 2 seconds to check that it starts.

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
