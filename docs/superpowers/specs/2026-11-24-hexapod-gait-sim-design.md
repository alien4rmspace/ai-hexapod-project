# Hexapod Gait Simulator (MuJoCo) — Design

Status: approved 2026-11-24

## Intent

A MuJoCo simulation of the user's real hexapod for testing walking gaits.
Later it should be the base for training a walking policy that transfers
to the hardware (sim-to-real), so the model must track the real robot's
geometry, mass and servo limits, and expose only sensors the robot has.

## Goals

- Model generated from one config file (`config.py`) so CAD numbers can
  replace placeholders without code changes.
- Servo models: STS3215 on coxa and tibia, STS3250 on femur. Position
  control, torque capped at stall, speed limited like the real servo.
- Gaits: tripod, ripple, wave, switchable at runtime. Tunable stride
  length, step height, cycle time, body height, stance width.
- Keyboard control in the viewer: forward/back, strafe, turn, gait
  switch, body height up/down.
- Live per-servo torque as % of stall; flag servos over sustained limits
  (femur 50 %, tibia 33 %). Every run logged to CSV.
- Headless mode that records a video.
- Sensors in the model: IMU (orientation, gyro, accelerometer) plus servo
  position, velocity and torque.
- Tests: IK vs model forward kinematics, and a walking smoke test.

## Non-goals (this version)

- RL training environment.
- Gripper / object manipulation.
- Real-robot driver code.

## Robot parameters (placeholders until CAD)

| Parameter | Value |
|---|---|
| Body width, hip to hip | 150 mm |
| Body length, front to rear hips | 180 mm |
| Corner leg angle from sideways | 60° (form field; note under it said 40°) |
| CoM offset | 0, 0 |
| Coxa / femur / tibia | 80 / 120 / 150 mm |
| Mass with payload | 4.2 kg |
| Femur servo | STS3250, 4.9 N·m stall, sustained 50 % |
| Tibia servo | STS3215, 2.94 N·m stall, sustained 33 % |
| Coxa servo | STS3215, 2.94 N·m stall |

## Approaches considered

1. **Python driving the MuJoCo passive viewer, IK gait generator (chosen).**
   Full control of gait timing, keyboard steering, torque readout, logging.
2. **Static MJCF opened in MuJoCo's stock `simulate` app.** No code, but
   only per-joint sliders; cannot produce coordinated gaits.
3. **Browser / other front end.** Extra complexity with no benefit.

## Builder's calls (correctable)

- STS speed limits and servo/body masses use datasheet estimates, in config.
- Flat floor by default, optional bumpy terrain.
- Position actuator gain chosen so a full-stall torque is reached at a
  modest position error, approximating the STS internal controller.
