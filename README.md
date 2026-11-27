# Hexapod gait simulator (MuJoCo)

A MuJoCo model of the hexapod (18 servos: STS3215 on coxa and tibia, STS3250 on
femur) with tripod, ripple and wave gaits, keyboard driving, and a live readout of
each servo's load against its sustained limit.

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
load as a percentage of stall: the **1 s average / recent peak** (the peak fades over
a few seconds). `!` marks a servo whose average is over its sustained limit: 50% for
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

Settings the legs can't reach, at any body height the keys allow, are rejected at
start-up with a message. If the robot is ever asked for an out-of-reach foot position
while running, the end-of-run summary says how often.

## Carry a payload

```powershell
python view.py --payload 1.0
```

```powershell
python view.py --payload 1.0 --payload-pos 0.05 0.02 0.08
```

The payload is a gold block on the body, added on top of the robot's own mass (4.52 kg
from the CAD, so `--payload 1.0` makes a 5.52 kg robot). By default it sits centred on
top of the body: on the top of the CAD body's bounding box, level with the lidar's top.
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
are a 1 s moving average.

## Change the robot

The robot's geometry comes from the CAD: body size, leg lengths, joint ranges, servo
masses and the walking stance are in [cad/params.py](cad/params.py), which
[hexapod/config.py](hexapod/config.py) converts to SI. `config.py` keeps the sim-only
numbers (servo torque and speed, damping, timestep, gait defaults). Change a number
in either; the model, kinematics and gaits all follow.

Masses, centres of mass and inertias come from the CAD too:
`cad/out/mass_properties.json`, committed, written by the CAD build from the printed
and bought parts (4.52 kg in all). After changing `cad/params.py`, rebuild it with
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
  load, reaching zero torque at its datasheet top speed.
- **Load readout.** This is the servo's total motor torque, which tracks current and
  therefore heating. The average uses a 1 s time constant, so brief swing spikes
  aren't flagged; the recent peak shows them.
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
  between legs would be meaningless. Legs only collide with the ground.
- **Gait switching.** A switch waits for the end of the cycle, but no gait has all
  six feet down at that moment. One or two feet jump between the ground and
  mid-swing, and those servos briefly spike. The robot stays upright.
- **Fast swings.** At a 1 s cycle, wave and ripple swing each leg in 0.17 s and
  0.33 s, so servo peaks briefly reach 100–115% of stall. A servo being pushed
  backwards can momentarily exceed its stall torque. A longer `--cycle` eases this.
- **Not included yet:** the gripper, RL training and real-robot code.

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
