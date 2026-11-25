# Hexapod Gait Simulator Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** A MuJoCo simulator of the user's hexapod for testing tripod, ripple and wave gaits, with realistic STS servo limits and a torque readout against sustained limits.

**Architecture:** One config module holds every robot number; a builder turns it into MJCF. A pure-Python gait generator produces foot targets in the body frame, analytic IK turns them into joint targets, and MuJoCo position actuators (torque-capped, back-EMF damping) play the servos. A `Simulation` class wraps one control period and is shared by the viewer, the video recorder and the tests.

**Tech Stack:** Python 3.13, mujoco 4.0.1, numpy, imageio + imageio-ffmpeg (video), matplotlib (plots), pytest.

**Spec:** `docs/superpowers/specs/2026-11-24-hexapod-gait-sim-design.md`

## Global Constraints

- All robot dimensions/masses/servo specs live only in `hexapod/config.py`; no other file hard-codes them.
- Units: SI (m, kg, rad, N·m, s). Body frame: x forward, y left, z up. "Sideways positive to the right" for `com_sideways` (so y = -com_sideways).
- Leg order everywhere: `LEG_NAMES = ("LF", "LM", "LR", "RF", "RM", "RR")`; joint order within a leg: coxa, femur, tibia. Actuator/joint index = `3 * leg_index + joint_index`.
- Servos: coxa STS3215, femur STS3250, tibia STS3215. Stall 2.94 / 4.90 N·m. Sustained fraction 0.33 (STS3215) / 0.50 (STS3250).
- Physics timestep 0.002 s, integrator `implicitfast`; control period 0.02 s (10 substeps).
- Project is not a git repository: there are no commit steps.
- Windows: scripts run with `python <script>.py` from the project root.

## Review Focus

1. Holding a drive key far past what the legs can reach → command is scaled down, joint targets stay finite and inside joint ranges (test in Task 5).
2. Switching gait while walking → robot stays upright and keeps moving (test in Task 5).
3. Body height pushed to its limits → clamped to [0.08, 0.17] m, IK stays reachable (test in Task 5).
4. Config edited with CAD numbers (e.g. 40° corner angle, 100/130/160 mm legs) → model FK still matches IK and the robot still stands (tests in Tasks 3 and 5).
5. Viewer window closed mid-run → CSV log is complete and readable (test in Task 5).

---

### Task 1: Project setup and config

**Files:**
- Create: `requirements.txt`, `hexapod/__init__.py`, `hexapod/config.py`
- Test: `tests/test_config.py`

**Interfaces:**
- Produces:
  - `ServoSpec(name: str, stall_torque: float, no_load_speed: float, sustained_fraction: float, mass: float)` frozen dataclass; constants `STS3215 = ServoSpec("STS3215", 2.94, 4.72, 0.33, 0.055)`, `STS3250 = ServoSpec("STS3250", 4.90, 7.87, 0.50, 0.072)` (speeds 0.222 s/60° and 0.133 s/60°, masses: datasheet estimates, comment them as such).
  - `RobotConfig` frozen dataclass with defaults: `body_width=0.150, body_length=0.180, body_thickness=0.040, corner_angle_deg=60.0, com_forward=0.0, com_sideways=0.0, coxa_length=0.080, femur_length=0.120, tibia_length=0.150, foot_radius=0.012, total_mass=4.2, coxa_link_mass=0.030, femur_link_mass=0.050, tibia_link_mass=0.040, coxa_servo=STS3215, femur_servo=STS3250, tibia_servo=STS3215, servo_stall_error_deg=5.0, servo_armature=0.01, coxa_range_deg=(-60.0, 60.0), femur_range_deg=(-100.0, 100.0), tibia_range_deg=(-100.0, 100.0), timestep=0.002, control_dt=0.02`.
  - `RobotConfig.leg_mass_each() -> float` = coxa servo + femur servo + tibia servo + three link masses. `RobotConfig.body_core_mass() -> float` = `total_mass - 6 * leg_mass_each()` (raise `ValueError` if ≤ 0).
  - `RobotConfig.servos() -> tuple[ServoSpec, ServoSpec, ServoSpec]` (coxa, femur, tibia).
  - `GaitParams` mutable dataclass: `cycle_time=1.0, step_height=0.03, max_stride=0.08, body_height=0.13, stance_reach=0.19, min_body_height=0.08, max_body_height=0.17`. (`body_height` = hip-joint height above ground; `stance_reach` = horizontal coxa-joint→foot distance at neutral.)
  - `LEG_NAMES`, `JOINT_NAMES = ("coxa", "femur", "tibia")`.
  - `LegMount(name: str, hip_xy: tuple[float, float], yaw: float)` frozen dataclass; `leg_mounts(cfg) -> tuple[LegMount, ...]` in `LEG_NAMES` order. Hips: F at x=+L/2, M at 0, R at −L/2; left y=+W/2, right −W/2. Yaw (rad from +x, CCW): LM +90°, RM −90°, LF 90°−corner, LR 90°+corner, RF −(90°−corner), RR −(90°+corner).

- [ ] **Step 1:** Write `requirements.txt` (`mujoco>=4.0`, `numpy`, `imageio`, `imageio-ffmpeg`, `matplotlib`, `pytest`) and run `pip install -r requirements.txt`. Expected: installs cleanly.
- [ ] **Step 2: Write the failing tests** in `tests/test_config.py`:

```python
def test_servo_assignment():
    cfg = RobotConfig()
    coxa, femur, tibia = cfg.servos()
    assert (coxa.name, femur.name, tibia.name) == ("STS3215", "STS3250", "STS3215")
    assert femur.stall_torque == 4.90 and tibia.stall_torque == 2.94
    assert femur.sustained_fraction == 0.50 and tibia.sustained_fraction == 0.33

def test_mass_budget_adds_up():
    cfg = RobotConfig()
    assert cfg.body_core_mass() + 6 * cfg.leg_mass_each() == pytest.approx(4.2)
    assert cfg.body_core_mass() > 1.0

def test_too_heavy_legs_rejected():
    with pytest.raises(ValueError):
        RobotConfig(total_mass=0.5).body_core_mass()

def test_leg_mounts():
    m = {lm.name: lm for lm in leg_mounts(RobotConfig())}
    assert m["LF"].hip_xy == pytest.approx((0.09, 0.075))
    assert m["RR"].hip_xy == pytest.approx((-0.09, -0.075))
    assert m["LM"].yaw == pytest.approx(math.pi / 2)
    assert m["LF"].yaw == pytest.approx(math.radians(30))
    assert m["LR"].yaw == pytest.approx(math.radians(150))
    assert m["RF"].yaw == pytest.approx(math.radians(-30))
```

- [ ] **Step 3:** Run `pytest tests/test_config.py -v`. Expected: FAIL (import error).
- [ ] **Step 4:** Implement `hexapod/config.py` per Interfaces.
- [ ] **Step 5:** Run `pytest tests/test_config.py -v`. Expected: PASS.

---

### Task 2: Leg kinematics

**Files:**
- Create: `hexapod/kinematics.py`
- Test: `tests/test_kinematics.py`

**Interfaces:**
- Consumes: `RobotConfig`, `LegMount`.
- Produces:
  - `leg_fk(angles: np.ndarray, cfg: RobotConfig) -> np.ndarray` — foot centre (3,) in the leg frame.
  - `leg_ik(foot: np.ndarray, cfg: RobotConfig) -> tuple[np.ndarray, bool]` — angles (3,) [coxa, femur, tibia] and whether the point was reachable (unreachable points are clamped onto the workspace boundary along the same direction).
  - `body_to_leg(p_body: np.ndarray, mount: LegMount) -> np.ndarray` and `leg_to_body(p_leg, mount) -> np.ndarray` — (3,) points; leg frame origin at the coxa joint (hip, z = 0 in torso frame), x along `mount.yaw`.

Leg frame and joint conventions (the model in Task 3 must match these):
coxa rotates about +z; femur and tibia rotate about −y (so positive femur raises the leg, positive tibia swings the foot outward). Zero pose: femur horizontal, tibia pointing straight down.

```
FK:  r = f*cos(femur) + t*sin(femur + tibia)
     z = f*sin(femur) - t*cos(femur + tibia)
     x, y = (c + r)*cos(coxa), (c + r)*sin(coxa)
IK:  coxa = atan2(y, x);  r = hypot(x, y) - c
     d = hypot(r, z) clamped to [|f-t| + 1e-6, f + t - 1e-6]  (reachable = no clamping needed; rescale (r, z) to d)
     q2 = -acos((d² - f² - t²) / (2 f t))          # knee-up solution
     femur = atan2(z, r) - atan2(t*sin(q2), f + t*cos(q2))
     tibia = q2 + π/2
```

- [ ] **Step 1: Write the failing tests:**

```python
def test_zero_pose_fk():
    cfg = RobotConfig()
    assert leg_fk(np.zeros(3), cfg) == pytest.approx([0.200, 0.0, -0.150])

def test_ik_fk_round_trip():
    cfg = RobotConfig(); rng = np.random.default_rng(0)
    for _ in range(200):
        p = np.array([rng.uniform(0.12, 0.28), rng.uniform(-0.08, 0.08), rng.uniform(-0.17, -0.05)])
        angles, ok = leg_ik(p, cfg)
        if ok:
            assert leg_fk(angles, cfg) == pytest.approx(p, abs=1e-9)

def test_neutral_stance_angles():
    cfg = RobotConfig()
    angles, ok = leg_ik(np.array([0.19, 0.0, -(0.13 - 0.012)]), cfg)
    assert ok
    assert np.degrees(angles) == pytest.approx([0.0, 15.4, -17.6], abs=0.3)

def test_unreachable_is_clamped():
    cfg = RobotConfig()
    angles, ok = leg_ik(np.array([0.6, 0.0, 0.0]), cfg)
    assert not ok and np.all(np.isfinite(angles))
    assert np.linalg.norm(leg_fk(angles, cfg)[[0, 2]] - [0.08, 0]) == pytest.approx(0.27, abs=1e-5)

def test_body_leg_frame_round_trip():
    mount = leg_mounts(RobotConfig())[0]
    p = np.array([0.3, 0.2, -0.1])
    assert leg_to_body(body_to_leg(p, mount), mount) == pytest.approx(p)
```

- [ ] **Step 2:** Run `pytest tests/test_kinematics.py -v`. Expected: FAIL (import error).
- [ ] **Step 3:** Implement `hexapod/kinematics.py` with the formulas above.
- [ ] **Step 4:** Run `pytest tests/test_kinematics.py -v`. Expected: PASS.

---

### Task 3: MJCF model builder

**Files:**
- Create: `hexapod/model_builder.py`, `build_model.py` (CLI: writes `models/hexapod.xml`)
- Test: `tests/test_model.py`

**Interfaces:**
- Consumes: Task 1 config, `leg_ik`, `body_to_leg`.
- Produces:
  - `build_mjcf(cfg: RobotConfig, gait_params: GaitParams, terrain: str = "flat", seed: int = 0) -> str` (use `xml.etree.ElementTree`; `terrain` in {"flat", "bumpy"}, else `ValueError`).
  - `load_model(cfg=RobotConfig(), gait_params=GaitParams(), terrain="flat", seed=0) -> mujoco.MjModel`.
  - `stand_pose(cfg, gait_params) -> np.ndarray` — 18 joint angles with every foot at neutral (hip + `stance_reach` along mount yaw, z = −body_height + foot_radius).
  - Names: free joint `root` on body `torso`; bodies `{leg}_coxa/_femur/_tibia`; joints and position actuators `{leg}_{joint}`; sites `{leg}_foot` (tibia end) and `imu` (torso origin); camera `track` (mode `trackcom`, behind-right, looking at torso); keyframe `stand` (torso at z = body_height + 0.005, identity quat, `stand_pose`, ctrl = `stand_pose`).
  - Sensors: `imu_quat` (framequat of site imu), `imu_gyro`, `imu_acc`, and per joint `{leg}_{joint}_pos` (jointpos), `_vel` (jointvel), `_torque` (actuatorfrc).

Model rules:
- Option: timestep from cfg, integrator `implicitfast`.
- Torso: visual/collision box half-sizes (L/2, W/2, thickness/2) with `density="0"`; a hidden mass box (same size, group 3, contype=conaffinity=0) at (com_forward, −com_sideways, 0) with `mass=body_core_mass()`; a coxa-servo box (contype/conaffinity 0, `mass=coxa_servo.mass`) at each hip.
- Each hip: body `{leg}_coxa` at (hip_x, hip_y, 0), `euler="0 0 yaw"`. Coxa capsule fromto 0→(c,0,0) with `mass=coxa_link_mass` plus femur-servo box at (c,0,0). `{leg}_femur` body at (c,0,0): capsule to (f,0,0) `mass=femur_link_mass` plus tibia-servo box at (f,0,0). `{leg}_tibia` body at (f,0,0): capsule to (0,0,−t) `mass=tibia_link_mass`, foot sphere at (0,0,−t) radius `foot_radius`, `density="0"`, friction "1.0 0.02 0.001".
- Joint axes: coxa `0 0 1`, femur and tibia `0 -1 0`; ranges from cfg (degrees → radians); `damping = stall_torque / no_load_speed`; `armature = servo_armature`.
- Actuators: `<position>` with `kp = stall_torque / radians(servo_stall_error_deg)`, `forcerange = ±stall_torque`, `forcelimited="true"`, `ctrlrange` = joint range.
- Collisions: robot geoms `contype=1 conaffinity=2`; floor `contype=2 conaffinity=1` (robot never collides with itself).
- Floor: checker-textured plane for "flat"; for "bumpy" a 61×61 hfield over 3 m × 3 m, `size="1.5 1.5 0.03 0.05"`, elevation from a seeded sum of Gaussian bumps normalised to [0, 1], forced to 0 within 0.35 m of the origin.
- Visual: skybox, headlight, distinct leg/body colours.

- [ ] **Step 1: Write the failing tests:**

```python
def test_model_compiles_with_named_parts():
    m = load_model()
    assert m.nu == 18
    for i, leg in enumerate(LEG_NAMES):
        for j, joint in enumerate(JOINT_NAMES):
            assert mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_ACTUATOR, f"{leg}_{joint}") == 3 * i + j
            assert m.jnt_qposadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, f"{leg}_{joint}")] == 7 + 3 * i + j

def test_total_mass_matches_config():
    assert load_model().body_mass.sum() == pytest.approx(4.2, abs=1e-6)

def test_servo_limits_in_model():
    m = load_model()
    femur = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_ACTUATOR, "LF_femur")
    tibia = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_ACTUATOR, "LF_tibia")
    assert m.actuator_forcerange[femur] == pytest.approx([-4.90, 4.90])
    assert m.actuator_forcerange[tibia] == pytest.approx([-2.94, 2.94])
    assert m.dof_damping[m.jnt_dofadr[m.actuator_trnid[femur, 0]]] == pytest.approx(4.90 / 7.87)

@pytest.mark.parametrize("cfg", [RobotConfig(), RobotConfig(corner_angle_deg=40, coxa_length=0.1, femur_length=0.13, tibia_length=0.16)])
def test_model_fk_matches_ik(cfg):
    m = load_model(cfg); d = mujoco.MjData(m); rng = np.random.default_rng(1)
    for i, mount in enumerate(leg_mounts(cfg)):
        target_leg = np.array([rng.uniform(0.15, 0.24), rng.uniform(-0.05, 0.05), rng.uniform(-0.15, -0.08)])
        angles, ok = leg_ik(target_leg, cfg); assert ok
        d.qpos[7 + 3 * i: 10 + 3 * i] = angles
    mujoco.mj_kinematics(m, d)
    # torso at qpos[0:3] = 0, identity quat → world == body frame
    ...assert d.site(f"{leg}_foot").xpos == leg_to_body(target_leg, mount) to 1e-6 for each leg

def test_bumpy_terrain():
    m = load_model(terrain="bumpy")
    assert m.nhfield == 1 and m.hfield_data.max() == pytest.approx(1.0)
```

(Set `d.qpos[3] = 1` for the identity quaternion in the FK test.)

- [ ] **Step 2:** Run `pytest tests/test_model.py -v`. Expected: FAIL (import error).
- [ ] **Step 3:** Implement `hexapod/model_builder.py` and `build_model.py` (argparse `--terrain`, writes `models/hexapod.xml`, prints the path).
- [ ] **Step 4:** Run `pytest tests/test_model.py -v`. Expected: PASS. Run `python build_model.py`. Expected: `models/hexapod.xml` written.

---

### Task 4: Gait generator

**Files:**
- Create: `hexapod/gaits.py`
- Test: `tests/test_gaits.py`

**Interfaces:**
- Consumes: `LegMount`, `GaitParams`, `LEG_NAMES`.
- Produces:
  - `GAITS: dict[str, tuple[float, dict[str, float]]]` — name → (duty, swing start fraction per leg):
    - `tripod`: duty 1/2; LF, RM, LR: 0; RF, LM, RR: 1/2
    - `ripple`: duty 2/3; LR 0, LM 1/3, LF 2/3, RR 1/2, RM 5/6, RF 1/6
    - `wave`: duty 5/6; LR 0, LM 1/6, LF 2/6, RR 3/6, RM 4/6, RF 5/6
  - `GaitGenerator(mounts, params: GaitParams, gait: str = "tripod")` (unknown gait → `ValueError`)
    - `.gait -> str`; `.set_gait(name)` — queued, applied when the cycle clock wraps.
    - `.neutral_feet() -> np.ndarray` (6, 2): hip + `stance_reach` along yaw.
    - `.clamp_command(vx, vy, wz) -> tuple[float, float, float]` — scales all three by `min(1, max_stride / max_i |D_i|)`.
    - `.update(dt, vx, vy, wz) -> tuple[np.ndarray, np.ndarray]` — feet (6, 3): body-frame x, y and lift height above ground (≥ 0); stance mask (6,) bool. Uses the clamped command.

Algorithm (per leg i; τ ∈ [0, 1) advances by dt / cycle_time):

```
s = (τ - swing_start_i + duty) mod 1;   stance = s < duty
D_i = (v + wz × p0_i) * duty * cycle_time        # v = (vx, vy); wz × (x, y) = (-wz*y, wz*x)
stance: p ← Rot(-wz*dt) @ p - v*dt;  lift = 0
swing:  on entering swing (or at a gait switch) store p_lift = p
        w = (s - duty) / (1 - duty);  p_land = p0_i + D_i / 2
        p = p_lift + (p_land - p_lift) * (3w² - 2w³)
        lift = step_height * min(1, |p_land - p_lift| / 0.005) * sin(π w)
```

The `min(1, …/0.005)` term means a foot already at its landing spot does not lift, so a robot with a zero command stands still instead of marching.

- [ ] **Step 1: Write the failing tests:**

```python
@pytest.mark.parametrize("gait,n_stance", [("tripod", 3), ("ripple", 4), ("wave", 5)])
def test_stance_count_constant(gait, n_stance):
    g = GaitGenerator(leg_mounts(RobotConfig()), GaitParams(), gait)
    for _ in range(200):
        _, stance = g.update(0.005 + 1e-4, 0.05, 0, 0)   # offset avoids landing exactly on boundaries
        assert stance.sum() == n_stance

def test_tripod_groups():
    g = GaitGenerator(leg_mounts(RobotConfig()), GaitParams(), "tripod")
    _, stance = g.update(0.01, 0.05, 0, 0)
    assert [LEG_NAMES[i] for i in np.flatnonzero(stance)] == ["LM", "RF", "RR"]

def test_stance_feet_move_backward_when_walking_forward():
    g = GaitGenerator(leg_mounts(RobotConfig()), GaitParams(), "tripod")
    f0, s0 = g.update(0.01, 0.1, 0, 0); f1, s1 = g.update(0.01, 0.1, 0, 0)
    both = s0 & s1
    assert np.allclose(f1[both, 0] - f0[both, 0], -0.1 * 0.01)

def test_feet_paths_are_continuous():
    g = GaitGenerator(leg_mounts(RobotConfig()), GaitParams(), "ripple")
    prev, _ = g.update(0.002, 0.08, 0.02, 0.2)
    for _ in range(2000):
        f, _ = g.update(0.002, 0.08, 0.02, 0.2)
        assert np.abs(f - prev).max() < 0.004
        prev = f

def test_zero_command_feet_stay_down():
    g = GaitGenerator(leg_mounts(RobotConfig()), GaitParams(), "tripod")
    for _ in range(300):
        f, _ = g.update(0.01, 0, 0, 0)
        assert np.all(f[:, 2] == 0) and np.allclose(f[:, :2], g.neutral_feet())

def test_command_clamped_to_max_stride():
    g = GaitGenerator(leg_mounts(RobotConfig()), GaitParams(), "tripod")
    vx, vy, wz = g.clamp_command(5.0, 0, 0)
    assert vx * 0.5 * 1.0 == pytest.approx(0.08)

def test_gait_switch_waits_for_cycle_wrap():
    g = GaitGenerator(leg_mounts(RobotConfig()), GaitParams(), "tripod")
    g.update(0.3, 0.05, 0, 0); g.set_gait("wave")
    assert g.gait == "tripod"
    g.update(0.8, 0.05, 0, 0)
    assert g.gait == "wave"
```

- [ ] **Step 2:** Run `pytest tests/test_gaits.py -v`. Expected: FAIL (import error).
- [ ] **Step 3:** Implement `hexapod/gaits.py`.
- [ ] **Step 4:** Run `pytest tests/test_gaits.py -v`. Expected: PASS.

---

### Task 5: Controller, telemetry and Simulation (walking robot)

**Files:**
- Create: `hexapod/controller.py`, `hexapod/telemetry.py`, `hexapod/sim.py`
- Test: `tests/test_telemetry.py`, `tests/test_walk.py`

**Interfaces:**
- Consumes: everything above.
- Produces:
  - `HexapodController(model, cfg, gait_params, gait="tripod")`
    - `.set_command(vx, vy, wz)` (target), `.command -> tuple` (smoothed, clamped: accel ≤ 0.5 m/s², yaw accel ≤ 1.5 rad/s²)
    - `.set_gait(name)`, `.gait -> str`
    - `.set_body_height(h) -> float` (clamped to [min_body_height, max_body_height]; returns applied value), `.body_height -> float`
    - `.compute_targets(dt) -> np.ndarray` (18,) — gait update → foot z = −body_height + foot_radius + lift → `body_to_leg` → `leg_ik` → clip to actuator ctrlrange.
    - `.stance -> np.ndarray` (6,) bool from the last update.
  - `servo_torques(model, data) -> np.ndarray` (18,) = `actuator_force − dof_damping · qvel` for each actuated dof (the servo's total motor torque).
  - `TorqueMonitor(names: list[str], stall: np.ndarray, sustained: np.ndarray, time_constant: float = 1.0)`; `TorqueMonitor.from_model(model, cfg)`; `.update(torques, dt)`; arrays `.pct_now`, `.pct_avg` (EMA of |τ|/stall·100), `.pct_peak`; `.over_limit() -> list[str]` (avg > sustained·100); `.report() -> str` (6 rows × coxa/femur/tibia, "avg% (peak%)", `!` after any over limit).
  - `CsvLogger(path, joint_names)` context manager; `.log(t, gait, command, base_pos, base_rpy, q, targets, torques)`; `.close()`. Creates parent dirs. Header: `time,gait,cmd_vx,cmd_vy,cmd_wz,x,y,z,roll,pitch,yaw,` then `{j}_q,{j}_target,{j}_torque` per joint. Flushes every row.
  - `Simulation(cfg=RobotConfig(), gait_params=GaitParams(), gait="tripod", terrain="flat", log_path: str | None = None)` with `.model`, `.data`, `.controller`, `.monitor`, `.time`; `.reset()` (keyframe `stand`); `.step()` (one control period: targets → `data.ctrl` → 10 × `mj_step`, monitor updated every substep, one log row); `.base_position() -> (3,)`; `.base_rpy() -> (3,)` (roll, pitch, yaw rad); `.close()`.

- [ ] **Step 1: Write the failing tests** — `tests/test_telemetry.py`:

```python
def test_monitor_flags_sustained_overload():
    mon = TorqueMonitor(["a", "b"], np.array([4.9, 2.94]), np.array([0.5, 0.33]))
    for _ in range(500):
        mon.update(np.array([0.6 * 4.9, 0.2 * 2.94]), 0.01)
    assert mon.over_limit() == ["a"]
    assert mon.pct_avg == pytest.approx([60, 20], abs=0.5)

def test_short_spike_not_flagged():
    mon = TorqueMonitor(["a"], np.array([4.9]), np.array([0.5]))
    mon.update(np.array([4.9]), 0.05)
    for _ in range(100): mon.update(np.array([0.5]), 0.01)
    assert mon.over_limit() == [] and mon.pct_peak[0] == pytest.approx(100)

def test_csv_logger_complete_after_exception(tmp_path):
    path = tmp_path / "sub" / "run.csv"
    with pytest.raises(RuntimeError):
        with CsvLogger(path, ["LF_coxa"]) as log:
            log.log(0.0, "tripod", (0, 0, 0), np.zeros(3), np.zeros(3), np.zeros(1), np.zeros(1), np.zeros(1))
            raise RuntimeError
    rows = list(csv.reader(open(path)))
    assert rows[0][:3] == ["time", "gait", "cmd_vx"] and len(rows) == 2
```

`tests/test_walk.py` (helper `run(sim, seconds)` calls `sim.step()` in a loop):

```python
def test_stands_still():
    sim = Simulation(); run(sim, 2.0)
    assert sim.base_position()[2] == pytest.approx(0.13, abs=0.015)
    assert sim.monitor.over_limit() == []

@pytest.mark.parametrize("gait,vx", [("tripod", 0.10), ("ripple", 0.07), ("wave", 0.05)])
def test_walks_forward(gait, vx):
    sim = Simulation(gait=gait); sim.controller.set_command(vx, 0, 0); run(sim, 6.0)
    x, y, z = sim.base_position(); roll, pitch, yaw = sim.base_rpy()
    assert x > 0.6 * vx * 6 and abs(y) < 0.1 and abs(yaw) < 0.2 and z > 0.07
    assert abs(roll) < math.radians(15) and abs(pitch) < math.radians(15)

def test_turns_in_place():
    sim = Simulation(); sim.controller.set_command(0, 0, 0.3); run(sim, 6.0)
    assert sim.base_rpy()[2] > 1.0 and np.linalg.norm(sim.base_position()[:2]) < 0.15

def test_gait_switch_while_walking():
    sim = Simulation(); sim.controller.set_command(0.06, 0, 0); run(sim, 2.0)
    for g in ("ripple", "wave", "tripod"):
        sim.controller.set_gait(g); run(sim, 2.0)
    roll, pitch, _ = sim.base_rpy()
    assert sim.base_position()[0] > 0.3 and abs(roll) < math.radians(15) and abs(pitch) < math.radians(15)

def test_extreme_command_is_safe():
    sim = Simulation(); sim.controller.set_command(10, 10, 10)
    for _ in range(100):
        sim.step()
        assert np.all(np.isfinite(sim.data.ctrl))
        assert np.all(sim.data.ctrl >= sim.model.actuator_ctrlrange[:, 0]) and np.all(sim.data.ctrl <= sim.model.actuator_ctrlrange[:, 1])

def test_body_height_clamped():
    sim = Simulation()
    assert sim.controller.set_body_height(1.0) == 0.17 and sim.controller.set_body_height(0.0) == 0.08
    run(sim, 2.0); assert sim.base_position()[2] > 0.06

def test_cad_like_config_stands():
    sim = Simulation(cfg=RobotConfig(corner_angle_deg=40, coxa_length=0.1, femur_length=0.13, tibia_length=0.16))
    run(sim, 2.0); assert sim.base_position()[2] == pytest.approx(0.13, abs=0.02)

def test_bumpy_terrain_walks():
    sim = Simulation(terrain="bumpy"); sim.controller.set_command(0.08, 0, 0); run(sim, 6.0)
    assert sim.base_position()[0] > 0.25
```

- [ ] **Step 2:** Run `pytest tests/test_telemetry.py tests/test_walk.py -v`. Expected: FAIL (import errors).
- [ ] **Step 3:** Implement `hexapod/telemetry.py`, `hexapod/controller.py`, `hexapod/sim.py` per Interfaces.
- [ ] **Step 4:** Run `pytest -v`. Expected: all tests PASS. If a walking test fails, debug the physics (foot slip, IK sign, gains) rather than loosening thresholds; report any threshold change.

---

### Task 6: Viewer, video, plotting and README

**Files:**
- Create: `view.py`, `record.py`, `plot_log.py`, `README.md`
- Test: manual runs below (GUI); `tests/test_scripts.py` for record/plot.

**Interfaces:**
- Consumes: `Simulation`, `GAITS`, `GaitParams`.
- Shared CLI flags (`view.py`, `record.py`): `--gait {tripod,ripple,wave}`, `--cycle`, `--step-height`, `--stride` (max_stride), `--height` (body height), `--reach` (stance_reach), `--terrain {flat,bumpy}`, `--seed`.
- `view.py`: also `--no-log`. Opens `mujoco.viewer.launch_passive(..., key_callback=...)`, camera tracks the torso, steps `Simulation` in real time (sleep to wall clock), logs to `logs/run_YYYYmmdd_HHMMSS.csv` unless `--no-log`. Overlay via `viewer.set_texts`: top-left = gait, command, body height, key help; top-right = `monitor.report()`. Prints a terminal line when a servo goes over / back under its sustained limit. Keys (GLFW codes; chosen because the stock viewer uses letters, digits and F-keys for its own toggles):
  - ↑ / ↓ (265/264): forward speed ±0.02 m/s
  - ← / → (263/262): turn rate ±0.1 rad/s (left positive)
  - Home / End (268/269): strafe left / right ±0.02 m/s
  - Page Up / Page Down (266/267): body height ±0.005 m
  - Insert (260): next gait (tripod → ripple → wave)
  - Delete (261): stop (zero command)
- `record.py`: `--seconds 8 --vx 0.1 --vy 0 --wz 0 --out videos/<gait>.mp4 --fps 30 --width 960 --height-px 540`; offscreen `mujoco.Renderer` with camera `track`; writes MP4 via imageio; also writes the CSV log next to the video; prints the summary (distance walked, max avg torque % per joint type, any over-limit servos).
- `plot_log.py <csv>`: plots torque % of stall over time for coxa/femur/tibia (one subplot each, six legs), dashed lines at sustained limits; saves `<csv stem>.png`.

- [ ] **Step 1: Write the failing test** `tests/test_scripts.py`: run `record.py --seconds 1 --out <tmp>/t.mp4` via `subprocess` → returns 0, `t.mp4` exists and is > 10 kB, and a CSV exists beside it; run `plot_log.py` on that CSV → PNG exists.
- [ ] **Step 2:** Run `pytest tests/test_scripts.py -v`. Expected: FAIL.
- [ ] **Step 3:** Implement `record.py` and `plot_log.py`. Run test. Expected: PASS.
- [ ] **Step 4:** Implement `view.py`. Run `python view.py` for ~10 s (background, then close): no exceptions in output, a CSV appears in `logs/`.
- [ ] **Step 5:** Record `videos/tripod.mp4`, `videos/ripple.mp4`, `videos/wave.mp4`; extract a mid-run frame from each and inspect it visually (legs on the ground, body level, robot advanced).
- [ ] **Step 6:** Write `README.md`: install, run viewer, key map, record, plot, where to change robot numbers (`hexapod/config.py`), what's modelled (servo model, sustained limits) and what isn't (self-collision, gripper, RL).
- [ ] **Step 7:** Run `pytest -v`. Expected: all PASS.
