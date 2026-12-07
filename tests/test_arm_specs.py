"""The SO-101's specs in the sim (spec D6, D7, D10): the scripted pick at the zone's centre and two far corners lifts
the item and keeps the body still, the gripper within its range and the item welded on while it is up (spec G8), the
150 g hold at every zone point stays inside every servo's sustained limit, the pick touches nothing but the item (and
the rest it starts and ends on), the twin jaws mirror each other all through it (R15), the pick lifts the stow caps and
sets them again (SR6) and leaves and comes back elbow-first (SR7), the stowed arm rides a tripod walk at top speed
seated on its rest, on the full limits and on its stow caps (rule 6 of the fold design), a seat pressed past the rest
stays within the elbow's cap, and a pick outside the zone is refused."""
import math

import mujoco
import numpy as np
import pytest

from cad import params as P
from hexapod import arm as harm
from hexapod.arm import PickScript
from hexapod.config import RobotConfig, arm_servos
from hexapod.sim import Simulation
from hexapod.telemetry import servo_torques
from tests.test_arm_model import MIRROR_TOL_MM, jaws_mirror_miss_mm

PICKS = [(300, 0), (340, 60), (260, -60)]      # mm, body frame: the zone's centre and two far corners
JAWS = ("arm_moving_jaw_so101_v1", "arm_jaw_b")     # the twin jaws' links, jaw A's and jaw B's (not the palm's)
ITEM_SPAWN_Z = P.ARM_ITEM_SIZE[2] / 2 / 1000   # m: the item's centre resting on the ground, as it spawns
SETTLE = 1.0                                   # s: the robot spawns SPAWN_CLEARANCE up and settles before a pick
HOLD_SETTLE, HOLD_AVERAGE = 1.0, 0.2           # s: the holding test settles this long, then averages over the last
GRIP_RANGE_TOL = math.radians(0.5)             # the gripper stays within its range to this through a pick (spec G8)
WALK_TIME, SEATED_AFTER = 4.0, 1.0             # s: rule 6's walks, and the start their seated share leaves out
SEATED_SHARE = 0.95                            # rule 6: the forearm on its rest in this share of the control steps
PRESS_DEG, PRESS_TIME = 1.0, 2.0               # Review Focus 1: the elbow commanded this far past the seat, this long
UNFOLD_TOL = 0.5                               # deg: a joint's target this far off the stow has left it (SR7, F7)
OPENED_TOL = 1e-6                              # deg: the elbow's target this near the unfold waypoint's is at it


def _run(sim, seconds):
    for _ in range(round(seconds / sim.cfg.control_dt)):
        sim.step()


def _standing(xy):
    """A robot settled on its walk stance, the item on the ground at xy (mm, body frame: the world's at spawn)."""
    sim = Simulation(RobotConfig(arm_item=(xy[0] / 1000, xy[1] / 1000)))
    _run(sim, SETTLE)
    return sim


def item_height(sim):
    """m: the item centre's rise above its spawn height."""
    return sim.data.body("item").xpos[2] - ITEM_SPAWN_Z


def _arm_q(sim):
    return np.array([sim.data.joint(f"arm_{j}").qpos[0] for j in harm.ARM_JOINTS])


def _hold_item_at_grasp(sim, q):
    """The arm set to q (its joints and targets, jaw B at its mimic angle), the item's centre on arm_grasp and welded
    there."""
    for name, angle in zip(harm.ARM_JOINTS, q):
        sim.data.joint(f"arm_{name}").qpos[0] = angle
    (jaw_b,) = harm.mimic_angles(q)
    sim.data.joint("arm_jaw_b").qpos[0] = jaw_b
    sim.set_arm_targets(q)
    mujoco.mj_kinematics(sim.model, sim.data)
    joint = sim.model.joint("item")
    sim.data.qpos[joint.qposadr[0]:joint.qposadr[0] + 3] = sim.data.site("arm_grasp").xpos
    sim.data.qvel[joint.dofadr[0]:joint.dofadr[0] + 6] = 0.0
    mujoco.mj_forward(sim.model, sim.data)
    assert sim.set_grasp(True)


@pytest.mark.parametrize("xy", PICKS)
def test_scripted_pick(xy):
    """The pick lifts the item and puts it back, the body still and every servo within its sustained limit; and (spec
    G8) the gripper stays within its range, to GRIP_RANGE_TOL, and the grasp weld holds the item through "lift",
    "hold" and "lower", at every step."""
    sim = _standing(xy)
    p0, r0 = sim.base_position(), sim.base_rpy()
    script = PickScript(sim, xy); lifted = 0.0; over = set()
    lo, hi = harm.joint_limits()[-1]
    weld = sim.model.equality("grasp").id
    out, loose = [], set()
    while not script.step():
        if script.phase == "hold":
            lifted = max(lifted, item_height(sim))
        over.update(sim.monitor.over_limit())
        grip = sim.data.joint("arm_gripper").qpos[0]
        if not lo - GRIP_RANGE_TOL <= grip <= hi + GRIP_RANGE_TOL:
            out.append((script.phase, round(math.degrees(grip), 2)))
        if script.phase in ("lift", "hold", "lower") and not sim.data.eq_active[weld]:
            loose.add(script.phase)
    assert not out, out[:5]
    assert not loose, loose
    assert lifted >= P.ARM_LIFT / 1000 * 0.9
    assert np.linalg.norm(sim.base_position() - p0) <= P.ARM_PICK_DRIFT / 1000
    assert np.degrees(np.abs(sim.base_rpy()[:2] - r0[:2])).max() <= P.ARM_PICK_TILT_DEG
    assert not sim.monitor.over_limit()        # sustained limits, legs and arm
    assert not over                            # at every step, not only at the end
    assert item_height(sim) == pytest.approx(0.0, abs=0.002)                 # put back down
    assert np.abs(_arm_q(sim) - harm.stow_pose()).max() < np.radians(2.0)   # and stowed again


def test_pick_phases_in_order():
    sim = _standing(PICKS[0])
    script = PickScript(sim, PICKS[0])
    phases = [script.phase]
    while not script.step():
        if script.phase != phases[-1]:
            phases.append(script.phase)
    assert phases == ["stow", "above", "down", "close", "lift", "hold", "lower", "release", "stow"]
    assert script.step() is True and script.phase == "done"


def test_run_plays_to_the_end_or_times_out():
    script = PickScript(_standing(PICKS[0]), PICKS[0])
    script.run()
    assert script.phase == "done"
    script = PickScript(_standing(PICKS[0]), PICKS[0])
    with pytest.raises(TimeoutError, match="above"):
        script.run(timeout=1.0)


def test_holding_150g_every_zone_point():
    """Every pick_targets() point: the arm at the script's grasp pose with the item's centre there, the 150 g item
    welded at arm_grasp (where the jaws hold it), settled 1 s; each servo's torque averaged over the last 0.2 s is at
    or under its sustained limit. The item's contacts are off: at the pick height its underside is on the ground,
    which would carry it. So are the contacts of the two jaw links' geoms (JAWS): at the pick height the loaded arm
    sags 2.4 mm (x 260) to 7.1 mm (x 340, y +-60), so from x 300 on its finger boxes reach the ground, which would carry
    the arm and understate the servo torques (P.ARM_TIP_CLEAR's comment)."""
    sim = Simulation(RobotConfig(arm_item=(PICKS[0][0] / 1000, PICKS[0][1] / 1000)))
    model = sim.model
    jaws = {model.body(name).id for name in JAWS}
    off = [model.geom("item").id] + [g for g in range(model.ngeom) if model.geom_bodyid[g] in jaws]
    assert model.geom_contype[off[1:]].any(), "no collision geoms on the jaw links"
    model.geom_contype[off] = model.geom_conaffinity[off] = 0
    limit = sim.monitor.sustained * sim.monitor.stall
    worst = []
    for centre in harm.pick_targets():
        ik = harm.grasp_ik(centre)
        assert ik.ok, centre
        sim.reset()
        sim.set_arm_torque_limits(None)      # the held pose is out of the stow: the full limits, as the pick has (SR6)
        _hold_item_at_grasp(sim, ik.q)
        torques = []
        for k in range(round(HOLD_SETTLE / sim.cfg.control_dt)):
            sim.step()
            if k >= round((HOLD_SETTLE - HOLD_AVERAGE) / sim.cfg.control_dt):
                torques.append(np.abs(servo_torques(sim.model, sim.data)))
        held = np.mean(torques, axis=0)
        worst.append(held / limit)
        over = [(sim.monitor.names[i], round(held[i], 3), round(limit[i], 3)) for i in np.flatnonzero(held > limit)]
        assert not over, (centre * 1000, over)
    # The held item loads the arm, so the check isn't vacuous: the STS3250 shoulder lift carries about 0.65 of its
    # 1.96 N*m sustained at the worst point (1.28 N*m at x 340, y +-60, with the claws; 0.68 and 1.33 with the
    # blades), and an unloaded arm would read near 0.
    assert np.max(worst) > 0.3


@pytest.mark.parametrize("xy", PICKS)
def test_pick_poses_touch_nothing_but_the_item(xy):
    """Every control step of the scripted pick: the arm touches only the item, and the floor only with its jaws (and,
    stowed at its start and end, its rest: skip_rest)."""
    sim = _standing(xy)
    script = PickScript(sim, xy)
    bad = set()
    while not script.step():
        for arm, other in sim.contacts("arm_", skip_rest=True):
            if other != "item" and not (other == "world" and arm in JAWS):
                bad.add((script.phase, arm, other))
    assert not bad


def test_jaws_mirror_through_the_pick():
    """R15 at every control step of the scripted pick at the zone's centre, the squeeze on the item included: jaw B,
    which only the joint equality turns, stays jaw A's mirror image to MIRROR_TOL_MM (the coupling doesn't go soft
    under load)."""
    sim = _standing(PICKS[0])
    script = PickScript(sim, PICKS[0])
    worst, phases = (0.0, None), set()
    while not script.step():
        phases.add(script.phase)
        worst = max(worst, (jaws_mirror_miss_mm(sim), script.phase), key=lambda w: w[0])
    assert {"close", "lift", "hold"} <= phases
    assert worst[0] <= MIRROR_TOL_MM, worst


def _walk_stowed(sim):
    """WALK_TIME s of the tripod at the controller's top forward speed from the stow (rule 6): the speed commanded, each
    arm joint's worst deviation from the stow (deg), the share of the control steps after the first SEATED_AFTER s with
    the forearm on its rest (Simulation.rest_force() > 0), each arm servo's mean |torque| (N m) and the arm's contacts
    other than its rest."""
    vx = sim.controller.clamp_command(10.0, 0.0, 0.0)[0]
    sim.controller.set_command(vx, 0.0, 0.0)
    stow, worst, seated, torques, touched = harm.stow_pose(), np.zeros(len(harm.ARM_JOINTS)), [], [], set()
    for k in range(round(WALK_TIME / sim.cfg.control_dt)):
        sim.step()
        worst = np.maximum(worst, np.degrees(np.abs(_arm_q(sim) - stow)))
        if k >= round(SEATED_AFTER / sim.cfg.control_dt):
            seated.append(sim.rest_force() > 0.0)
        torques.append(np.abs(servo_torques(sim.model, sim.data)[sim._arm]))
        touched.update(sim.contacts("arm_", skip_rest=True))
    return vx, worst, float(np.mean(seated)), np.mean(torques, axis=0), touched


def test_walks_tripod_with_arm_stowed():
    """Rule 6's demand run (amends spec D7): on the full limits, 4 s at the tripod's top forward speed. The stowed arm's
    joints stay within 5 deg of the stow, it touches nothing but its rest, the forearm stays seated in 95 % of the
    control steps after the first second, and each arm servo's mean |torque| is within its stow cap."""
    sim = Simulation()
    sim.set_arm_torque_limits(None)
    vx, worst, seated, mean, touched = _walk_stowed(sim)
    assert sim.base_position()[0] > 0.5 * vx * WALK_TIME      # it walked, at speed
    assert worst.max() <= 5.0, worst
    assert not touched, touched
    assert seated >= SEATED_SHARE, seated
    assert np.all(mean <= harm.stow_torque_limits()), (mean, harm.stow_torque_limits())


def test_walks_tripod_on_the_stow_caps():
    """Rule 6's stowed-limits run: the same walk on reset()'s stow caps (SR6). A servo that needs more than its cap
    shows as sag: every arm joint stays within 1 deg of the stow, the forearm seated as above, touching nothing else."""
    sim = Simulation()
    vx, worst, seated, _, touched = _walk_stowed(sim)
    assert sim.base_position()[0] > 0.5 * vx * WALK_TIME
    assert worst.max() <= 1.0, worst
    assert not touched, touched
    assert seated >= SEATED_SHARE, seated


def test_seat_pressed_stays_within_the_cap():
    """Review Focus 1: the elbow commanded PRESS_DEG past the seat (closing, as a pad printed thin or a seat measured
    off would leave it) for PRESS_TIME s, standing, on the stow caps. It presses the forearm into its rest, but its
    |actuator force| never passes its cap, and every other arm joint stays within 1 deg of the stow."""
    sim = Simulation()
    elbow = harm.ARM_JOINTS.index("elbow_flex")
    stow, others = harm.stow_pose(), [j for j in range(len(harm.ARM_JOINTS)) if j != elbow]
    target = stow.copy()
    target[elbow] += math.radians(PRESS_DEG)
    sim.set_arm_targets(target)
    cap = harm.stow_torque_limits()[elbow]
    actuator = sim.model.actuator("arm_elbow_flex").id
    force, worst = [], 0.0
    for _ in range(round(PRESS_TIME / sim.cfg.control_dt)):
        sim.step()
        force.append(abs(sim.data.actuator_force[actuator]))
        worst = max(worst, np.degrees(np.abs(_arm_q(sim) - stow)[others]).max())
    assert max(force) <= cap + 1e-9, (max(force), cap)
    assert force[-1] == pytest.approx(cap) and sim.rest_force() > 0.0     # it does press, at its cap
    assert worst <= 1.0, worst


def test_pick_lifts_the_stow_caps():
    """F6, SR6: the pick leaves the stow on the full limits (the built +-stall, all through "above") and sets the stow
    caps again once it is stowed and settled."""
    sim = _standing(PICKS[0])
    caps, stall = harm.stow_torque_limits(), np.array([s.stall_torque for s in arm_servos()])
    script = PickScript(sim, PICKS[0])
    above = 0
    while not script.step():
        if script.phase == "above":
            above += 1
            assert sim.model.actuator_forcerange[sim._arm] == pytest.approx(np.column_stack([-stall, stall]))
    assert above > 0
    assert sim.model.actuator_forcerange[sim._arm] == pytest.approx(np.column_stack([-caps, caps]))


def test_pick_unfolds_elbow_first():
    """SR7, F7: the pick at the zone's centre leaves the stow elbow-first. The elbow's target opens to unfold_pose()'s
    (PICK_UNFOLD_DEG off the rest, every other joint the stow's) before any other joint's target leaves the stow by
    more than UNFOLD_TOL. It comes back the same way reversed: every other joint's target is back within UNFOLD_TOL
    before the elbow's closes past the unfold angle, the gripper's too, at the stow's opening at the waypoint."""
    sim = _standing(PICKS[0])
    script = PickScript(sim, PICKS[0])
    targets = []
    while not script.step():
        targets.append(sim.arm_targets.copy())
    t = np.degrees(targets)
    elbow = harm.ARM_JOINTS.index("elbow_flex")
    others = [j for j in range(len(harm.ARM_JOINTS)) if j != elbow]
    stow, unfold = np.degrees(harm.stow_pose()), np.degrees(harm.unfold_pose())
    assert harm.PICK_UNFOLD_DEG == 30.0
    assert unfold[elbow] == pytest.approx(stow[elbow] - harm.PICK_UNFOLD_DEG)     # opened, off the rest
    assert unfold[others] == pytest.approx(stow[others])
    off = np.flatnonzero(np.abs(t[:, others] - stow[others]).max(1) > UNFOLD_TOL)   # another joint off the stow
    opened = np.flatnonzero(t[:, elbow] <= unfold[elbow] + OPENED_TOL)              # the elbow at the unfold or past
    assert len(off) and len(opened)
    assert opened[0] < off[0], (opened[0], off[0])                  # leaving: the elbow opens before anything moves
    assert t[opened[0]] == pytest.approx(unfold, abs=OPENED_TOL)
    assert off[-1] < opened[-1], (off[-1], opened[-1])              # returning: all back before the elbow closes
    assert t[opened[-1]] == pytest.approx(unfold, abs=OPENED_TOL)   # the waypoint, the jaws at the stow's opening


def test_pick_outside_zone_rejected():
    with pytest.raises(ValueError, match="pick zone"):
        PickScript(Simulation(RobotConfig(arm_item=(0.40, 0.0))), (400, 0))


@pytest.mark.parametrize("xy", [(250, 0), (300, 70), (300, -61)])
def test_pick_zone_edges(xy):
    with pytest.raises(ValueError, match="pick zone"):
        PickScript(Simulation(RobotConfig(arm_item=(xy[0] / 1000, xy[1] / 1000))), xy)


def test_pick_needs_the_item_where_it_is_said_to_be():
    with pytest.raises(ValueError, match="item"):
        PickScript(Simulation(RobotConfig(arm_item=(0.30, 0.05))), (300, 0))
    with pytest.raises(ValueError, match="item"):
        PickScript(Simulation(), (300, 0))


def test_grasp_ik_puts_the_grasp_point_on_the_centre():
    """grasp_ik: the grasp point, the tool point itself between the twin jaws (GRASP_OFFSET 0), on the item's centre,
    the gripper down within the tilt bound, its closing axis level and within 20 deg of y either way (across the item's
    40 mm side; the approach plane turns up to 19.5 deg at the zone's near corners; the twin jaws are the same turned a
    half turn, so the axis's sign is the roll's choice), the wrist roll inside its window (ruling S31)."""
    assert harm.GRASP_OFFSET == 0.0
    lo, hi = harm.joint_limits()[harm.ARM_JOINTS.index("wrist_roll")]
    for centre in harm.pick_targets():
        ik = harm.grasp_ik(centre)
        tool = harm.tool_transform(ik.q)
        assert ik.ok and np.linalg.norm(tool[:3, 3] - centre) < 1e-4
        assert abs(tool[2, 2]) < np.sin(np.radians(1.0))              # the closing axis level,
        assert abs(tool[1, 2]) > np.cos(np.radians(20.0))             # across the item's 40 mm side
        assert lo <= ik.q[harm.ARM_JOINTS.index("wrist_roll")] <= hi


def test_level_roll_takes_the_root_inside_the_roll_window(monkeypatch):
    """_level_roll (ruling S31): of the two rolls that level the closing axis, a half turn apart, the one inside the
    wrist roll's limits; with both inside, the one nearer the start roll. At the zone's middle pick both roots (about
    -87 and +93 deg) lie in the window (-92, 97): a start at 80 deg takes +93, one at -80 takes -87. With the window's
    top end cut to 90 deg, +93 is out and the 80 deg start takes -87 too."""
    roll = harm.ARM_JOINTS.index("wrist_roll")
    centre = harm.pick_targets()[len(harm.pick_targets()) // 2]
    q = harm.grasp_ik(centre).q.copy()
    q[roll] = math.radians(80.0)
    up = harm._level_roll(q)
    q[roll] = math.radians(-80.0)
    down = harm._level_roll(q)
    assert 85.0 < math.degrees(up) < 97.0 and -92.0 < math.degrees(down) < -85.0
    assert up - down == pytest.approx(math.pi, abs=1e-9)                  # the same level, a half turn apart
    real = harm.joint_limits

    def cut() -> np.ndarray:
        lim = real().copy()
        lim[roll, 1] = math.radians(90.0)
        return lim
    monkeypatch.setattr(harm, "joint_limits", cut)
    q[roll] = math.radians(80.0)
    assert harm._level_roll(q) == pytest.approx(down, abs=1e-9)
