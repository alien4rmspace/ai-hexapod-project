import math

import numpy as np
import pytest
from build123d import Align, Box, Location, Vector

from cad import leg
from cad import params as P
from cad import vendor_parts
from cad.parts import coxa_bracket as bracket_mod
from cad.parts import femur as femur_mod
from cad.stances import STANCES
from hexapod.config import RobotConfig
from hexapod.kinematics import leg_fk
from tests.cad.paths import hits, path_overlaps

WALK = STANCES["walk"]


def _sim_foot(a):
    return tuple(leg_fk(np.radians(a), RobotConfig(mass_props=None)) * 1000)


# --- forward kinematics: the CAD leg puts its foot where the sim does ---

@pytest.mark.parametrize("name", ["walk", "low", "tall"])
def test_foot_matches_sim_fk(name):
    a = STANCES[name].sim_angles_deg()
    sim = leg_fk(np.radians(a), RobotConfig(mass_props=None)) * 1000
    assert tuple(leg.foot_centre(a)) == pytest.approx(tuple(sim), abs=0.5)


@pytest.mark.parametrize("a", [(30.0, 10.0, -20.0), (-45.0, -60.0, 70.0), (45.0, 90.0, -62.0), (-20.0, 68.0, -57.0)])
def test_foot_matches_sim_fk_off_stance(a):
    """Yawed and at the range ends too."""
    assert tuple(leg.foot_centre(a)) == pytest.approx(_sim_foot(a), abs=0.5)


def test_link_frames_sit_on_the_part_datums():
    """The femur frame's origin is the bracket's femur_axis datum, the tibia's the femur's
    knee_axis datum, posed by the coxa yaw; zero angles give the parts' build frames."""
    bracket, femur = bracket_mod.build(), femur_mod.build()
    a = (30.0, 20.0, -40.0)
    locs = leg.link_locations(a)
    yaw = Location((0, 0, 0), (0, 0, 1), a[0])
    assert tuple(locs["coxa"].position) == pytest.approx((0, 0, 0))
    assert tuple(locs["femur"].position) == pytest.approx(tuple((yaw * Location(
        tuple(bracket.datums["femur_axis"].position))).position))
    knee = (locs["femur"] * Location(tuple(femur.datums["knee_axis"].position))).position
    assert tuple(locs["tibia"].position) == pytest.approx(tuple(knee))
    zero = leg.link_locations((0, 0, 0))
    assert tuple(zero["femur"].position) == pytest.approx((P.COXA_LEN, 0, 0))
    assert tuple(zero["tibia"].position) == pytest.approx((P.COXA_LEN + P.FEMUR_LEN, 0, 0))
    for loc in zero.values():
        assert tuple(loc.z_axis.direction) == pytest.approx((0, 0, 1))
        assert tuple(loc.x_axis.direction) == pytest.approx((1, 0, 0))


def test_link_solids():
    labels = {link: [label for label, _ in items] for link, items in leg.link_solids().items()}
    assert labels == {"coxa": ["coxa_bracket", "sts3250"], "femur": ["femur", "sts3215"],
                      "tibia": ["tibia", "foot_cap"]}
    assert len(leg.posed(WALK.sim_angles_deg())) == 6


# --- self-collision ---

def _gait_grid():
    """The grid less its one pose past the coupled limit (R27: femur -60 with the knee under
    KNEE_MIN_AT_FEMUR_MIN), which test_knee_fold_limit_at_the_femur_floor pins instead."""
    for f in (-60, -20, 30, 68, 90):
        for k in (33, 60, 100, 160):
            if not (f == P.FEMUR_RANGE_DEG[0] and k < P.KNEE_MIN_AT_FEMUR_MIN):
                yield f, k


@pytest.mark.parametrize("femur,knee", list(_gait_grid()))
def test_no_self_collision_over_gait_range(femur, knee):
    """Solids of different links overlap by under COLLISION_VOL and no solid enters a bus-cable
    keep-out (plugs may touch only their own servo's pins)."""
    assert leg.collisions((0, femur, knee - 90)) == []


def test_knee_fold_limit_at_the_femur_floor():
    """R27: with the femur at the bottom of its range the knee folds only to KNEE_MIN_AT_FEMUR_MIN:
    one ROM_RESOLUTION_DEG below it the foot cap runs into the bracket's yaw idler arm under the yaw
    axis (and only that); from it up the leg is clear. rom_report() reports it."""
    f, k0 = P.FEMUR_RANGE_DEG[0], P.KNEE_MIN_AT_FEMUR_MIN
    below = leg.collisions((0, f, k0 - P.ROM_RESOLUTION_DEG - 90))
    assert [(a, b) for a, b, _ in below] == [("coxa_bracket", "foot_cap")]
    assert [(a, b) for a, b, _ in leg.collisions((0, f, 33 - 90))] == [("coxa_bracket", "foot_cap")]
    for k in (k0, k0 + P.ROM_RESOLUTION_DEG, 40.0, 60.0, 100.0, P.KNEE_RANGE_DEG[1]):
        assert leg.collisions((0, f, k - 90)) == [], k
    assert leg.rom_report()["knee_min_at_femur_min"] == pytest.approx(k0)


def test_collisions_are_caught():
    """The checker is not blind: at knee 20 (below the 27.1 deg the tibia clears) the tibia runs
    into the femur."""
    hits = leg.collisions((0, WALK.femur_deg, 20 - 90))
    assert any({a, b} == {"tibia", "femur"} and v > 100 for a, b, v in hits)


def _vol(a, b):
    common = a & b
    return 0.0 if common is None else common.volume


@pytest.mark.parametrize("a", [(15.0, 45.0, -70.0), (0.0, -60.0, -57.0)])
def test_collisions_match_a_brute_force_check(a):
    """The cached pair checks agree with every posed solid and keep-out tested directly (at two
    poses that collide)."""
    links = {label: link for link, items in leg.link_solids().items() for label, _ in items}
    solids = leg.posed(a)
    want = []
    for i, (la, sa) in enumerate(solids):
        for lb, sb in solids[i + 1:]:
            if links[la] != links[lb] and _vol(sa, sb) > P.COLLISION_VOL:
                want.append((la, lb))
    for k, shape in zip(leg.keep_out_parts(), leg.keep_outs(a)):
        for label, s in solids:
            if label not in k.mates and _vol(shape, s) > P.COLLISION_VOL:
                want.append((k.name, label))
    assert want and sorted((x, y) for x, y, _ in leg.collisions(a)) == sorted(want)


# --- range of motion ---

def test_rom_covers_the_gait():
    r = leg.rom_report()
    assert r["knee_min"] <= 33 and r["femur_max"] >= 68


def test_rom_is_capped_at_the_parameter_ranges():
    r = leg.rom_report()
    assert set(r) == {"femur_min", "femur_max", "knee_min", "knee_max", "knee_min_at_femur_min"}
    assert P.FEMUR_RANGE_DEG[0] <= r["femur_min"] < r["femur_max"] <= P.FEMUR_RANGE_DEG[1]
    assert P.KNEE_RANGE_DEG[0] <= r["knee_min"] < r["knee_max"] <= P.KNEE_RANGE_DEG[1]
    assert r["knee_min"] <= r["knee_min_at_femur_min"] <= r["knee_max"]


# --- bus cable (R25) ---

def _keep_out(name):
    return next(k for k in leg.keep_out_parts() if k.name == name)


def test_bus_keep_outs_at_both_pitch_joints():
    """Two plugs on each pitch servo's connector, proud of its pocket mouth; a lead from the
    STS3250 to the knee STS3215 in a coxa part and a femur part, and the coxa lead; a CABLE_LOOP_D
    slack loop on each pitch axis, outboard of the rider's idler cheek."""
    bracket, femur = bracket_mod.build(), femur_mod.build()
    names = {k.name for k in leg.keep_out_parts()}
    assert names == {"hip_plug_0", "hip_plug_1", "knee_plug_0", "knee_plug_1", "knee_lead_hip",
                     "knee_lead_femur", "coxa_lead", "hip_loop", "knee_loop"}
    for joint, part, datum, cable, g in (("hip", bracket, "femur_servo", "femur_cable", P.STS3250_GEOM),
                                         ("knee", femur, "tibia_servo", "knee_cable", P.STS3215_GEOM)):
        servo, exit_ = part.datums[datum], part.datums[cable]
        for i in (0, 1):
            k = _keep_out(f"{joint}_plug_{i}")
            assert k.mates == ({"hip": "sts3250", "knee": "sts3215"}[joint],)
            c = (servo.inverse() * Location(tuple(k.shape.center()))).position     # in the servo frame
            assert c.X == pytest.approx(g.cable_exit[0])
            assert c.Y == pytest.approx((1 - 2 * i) * P.BUS_PLUG[1] / 2)
            assert c.Z == pytest.approx(g.cable_exit[2] - P.BUS_PLUG[2] / 2)
            assert k.shape.volume == pytest.approx(math.prod(P.BUS_PLUG))
        assert tuple(exit_) == pytest.approx(tuple(_at(servo, *g.cable_exit)))
    for name, axis, rider_face in (("hip_loop", bracket.datums["femur_axis"], _hip_idler_face()),
                                   ("knee_loop", femur.datums["knee_axis"], _knee_idler_face())):
        loop = _keep_out(name).shape
        bb = loop.bounding_box()
        assert (bb.size.X, bb.size.Z) == pytest.approx((P.CABLE_LOOP_D, P.CABLE_LOOP_D))
        assert ((bb.min.X + bb.max.X) / 2, (bb.min.Z + bb.max.Z) / 2) == pytest.approx(
            (axis.position.X, axis.position.Z))
        near = min(abs(bb.min.Y - rider_face), abs(bb.max.Y - rider_face))
        assert near == pytest.approx(P.CABLE_LOOP_GAP)
        assert bb.size.Y == pytest.approx(P.BUS_LEAD[0])
        assert abs((bb.min.Y + bb.max.Y) / 2) > abs(rider_face)                 # outboard of the cheek


def _at(loc, x, y, z):
    return (loc * Location((x, y, z))).position


def _hip_idler_face():
    s = femur_mod.pitch_stack(P.STS3250_GEOM)
    return _at(bracket_mod.build().datums["femur_servo"], 0, 0, s.idler_cheek_out).Y


def _knee_idler_face():
    s = femur_mod.pitch_stack(P.STS3215_GEOM)
    return _at(femur_mod.build().datums["tibia_servo"], 0, 0, s.idler_cheek_out).Y


def test_holders_leave_room_for_plugs_and_leads():
    """Each link's own solids stay out of its keep-outs: the bracket and the femur hold their
    plugs in the arm window and their leads in their lay-in slots, groove and channel."""
    hits = leg.keep_out_hits(WALK.sim_angles_deg())
    links = {k.name: k.link for k in leg.keep_out_parts()}
    own = {label: link for link, items in leg.link_solids().items() for label, _ in items}
    assert [h for h in hits if links[h[0]] == own[h[1]]] == []


def test_knee_lead_stays_inside_the_femur_arm():
    """R25: in the knee box (from the far-end wall on) the plugs and the lead stay MIN_WALL inside
    the femur arm's outer face, which the tibia's idler cheek passes 1.15 mm outside: nothing of
    the lead sits where the cheek could pinch it."""
    g, s = P.STS3215_GEOM, femur_mod.pitch_stack(P.STS3215_GEOM)
    knee = femur_mod.build().datums["tibia_servo"]
    arm_face = _at(knee, 0, 0, s.arm_out).Y
    x_box = _at(knee, g.body[0] - g.shaft_from_end + P.SERVO_CLEAR, 0, 0).X     # far-end wall, servo side
    box = Box(200, 200, 200, align=(Align.MIN, Align.CENTER, Align.CENTER)).moved(Location((x_box, 0, 0)))
    for name in ("knee_plug_0", "knee_plug_1", "knee_lead_femur"):
        assert (_keep_out(name).shape & box).bounding_box().max.Y + P.MIN_WALL <= arm_face + 1e-9, name
    gap = _at(knee, 0, 0, s.idler_cheek_in).Y - arm_face
    assert gap == pytest.approx(P.PITCH_AXIAL_GAP + P.PITCH_ASSY_CLEAR / 2)   # the 1.15 mm


_LAY_INS = ("bracket_arm_slot", "bracket_tie", "bracket_spine_slot", "femur_rise", "femur_tie_0", "femur_tie_1",
            "femur_tie_2", "femur_bay", "femur_far_wall")


def test_lay_in_stations_cover_the_lead_paths():
    assert tuple(s.name for s in leg.lay_in_stations()) == _LAY_INS


@pytest.mark.parametrize("name", _LAY_INS)
def test_leads_lay_in_from_outside(name):
    """R28: stock leads have plugs crimped on both ends, so no lead passes a closed hole: where a
    lead crosses or runs along its part, it lies in a slot open to an accessible face, and a plug
    (BUS_PLUG, as carried on the lead: its depth along the lead, its thin side across the slot)
    laid in sideways along a straight line from that face down to the lead clears the part."""
    st = next(s for s in leg.lay_in_stations() if s.name == name)
    part = {label: s for label, s in leg.link_solids()[st.link]}[{"coxa": "coxa_bracket", "femur": "femur"}[st.link]]
    plug = leg.lay_in_plug(st)
    assert path_overlaps(plug, [part], tuple(st.into), step=1.0) == []
    assert plug.is_inside(Vector(*st.point))                                    # it reaches the lead


def _tie_pairs(link):
    """A part's zip-tie slot pairs (link frame)."""
    return {"coxa": bracket_mod, "femur": femur_mod}[link].tie_slot_pairs()


def _leads(link):
    return [k.shape for k in leg.keep_out_parts() if k.link == link and "lead" in k.name]


@pytest.mark.parametrize("link", ["coxa", "femur"])
def test_no_lead_covers_a_tie_slot(link):
    """No lead keep-out lies over a tie slot's mouth: a tie threaded through the slot comes out
    beside the lead and can wrap it."""
    for pair in _tie_pairs(link):
        for cut in pair.slots:
            for lead in _leads(link):
                assert hits(cut, lead) < 0.01, cut.center()


def _tie_band(pair, s0, s1, between=False):
    """A box over a tie pair's footprint (from one slot's outer edge to the other's, the slots' width
    along), from s0 to s1 along the pair's `out` (measured as point . out). between: only the span
    between the two slots' facing edges."""
    a, b = (c.bounding_box() for c in pair.slots)
    amin, amax, bmin, bmax = (tuple(v) for v in (a.min, a.max, b.min, b.max))
    k = max(range(3), key=lambda i: abs(pair.out[i]))
    lo = [min(amin[i], bmin[i]) for i in range(3)]
    hi = [max(amax[i], bmax[i]) for i in range(3)]
    if between:
        j = max((i for i in range(3) if i != k), key=lambda i: abs(amin[i] + amax[i] - bmin[i] - bmax[i]))
        lo[j], hi[j] = min(amax[j], bmax[j]), max(amin[j], bmin[j])
    lo[k], hi[k] = sorted((s0 * pair.out[k], s1 * pair.out[k]))
    return Box(*(h - l for l, h in zip(lo, hi))).moved(Location(tuple((l + h) / 2 for l, h in zip(lo, hi))))


@pytest.mark.parametrize("link", ["coxa", "femur"])
def test_ties_close_round_their_leads(link):
    """Each tie can close round its lead: its band over the open face (1 mm deep, beyond a lead
    lying on that face, BUS_LEAD[1] out) and its run behind the wall (1 mm past the back face) span
    the pair and no lead enters them, and a lead passes under the band, between it and the wall,
    between the two slots."""
    t = P.BUS_LEAD[1]
    for pair in _tie_pairs(link):
        where = pair.slots[0].center()
        over = _tie_band(pair, pair.face + t, pair.face + t + 1.0)
        behind = _tie_band(pair, pair.back - 1.0, pair.back)
        under = _tie_band(pair, pair.back, pair.face + t, between=True)
        for lead in _leads(link):
            assert hits(over, lead) < 0.01, ("a lead crosses the band over the face", where)
            assert hits(behind, lead) < 0.01, ("a lead crosses the run behind the wall", where)
        assert any(hits(under, lead) > P.COLLISION_VOL for lead in _leads(link)), ("no lead to tie", where)


def test_knee_lead_is_tied_on_both_sides_of_the_hip():
    """The knee lead's slack loop has a tie at each end: a pair through the bracket arm at
    COXA_KNEE_CABLE_X, where the lead leaves the arm's slot, and the femur's first pair in the
    first bay past the hip box (before FEMUR_RIBS[0])."""
    x0, x1 = P.COXA_KNEE_CABLE_X
    assert any(x0 <= a.center().X <= x1 and a.center().Z * b.center().Z < 0
               for a, b in (pair.slots for pair in _tie_pairs("coxa")))
    first = min(pair.slots[0].center().X for pair in _tie_pairs("femur"))
    assert P.FEMUR_HIP_BOX_END < first < P.FEMUR_RIBS[0]


def test_knee_lead_lies_in_before_the_knee_servo():
    """R28: the knee lead is laid into the femur's groove from the servo cavity before the knee
    STS3215 goes in (its plug end out through the window); the servo then slides in, far end
    first, past the laid lead."""
    femur = femur_mod.build()
    servo = vendor_parts.load("sts3215").solid.moved(femur.datums["tibia_servo"])
    lead = _keep_out("knee_lead_femur").shape
    assert path_overlaps(servo, [lead], tuple(femur.datums["tibia_servo"].x_axis.direction), step=2.0) == []


def _sweep(lo, hi, step):
    n = math.ceil((hi - lo) / step)
    return [lo + (hi - lo) * i / n for i in range(n + 1)]


@pytest.mark.parametrize("joint", ["femur", "knee"])
def test_bus_keep_outs_clear_over_the_joint_ranges(joint):
    """No solid enters a plug, lead or loop keep-out anywhere in a joint's range (femur every
    5 deg, knee every 4 deg, the other joints at the walk stance)."""
    base = list(WALK.sim_angles_deg())
    if joint == "femur":
        poses = [(0.0, f, base[2]) for f in _sweep(*P.FEMUR_RANGE_DEG, 5.0)]
    else:
        poses = [(0.0, base[1], k - 90.0) for k in _sweep(*P.KNEE_RANGE_DEG, 4.0)]
    bad = {a: h for a in poses if (h := leg.keep_out_hits(a))}
    assert bad == {}


@pytest.mark.parametrize("joint", ["hip", "knee"])
def test_plugs_go_on_after_the_servo_is_seated(joint):
    """The servo slides into its holder far end first, from the open near end. Plugged before it
    goes in, its plugs would ride into the holder's arm; seated, each plug goes on straight along
    the pins (servo +z) through the arm's window, clear of the holder."""
    part, datum = {"hip": (bracket_mod.build(), "femur_servo"), "knee": (femur_mod.build(), "tibia_servo")}[joint]
    servo = part.datums[datum]
    plugs = [_keep_out(f"{joint}_plug_{i}").shape for i in (0, 1)]
    slide = path_overlaps(plugs[0] + plugs[1], [part.solid], tuple(servo.x_axis.direction))
    assert max(v for _, _, v in slide) > P.COLLISION_VOL
    for plug in plugs:
        assert path_overlaps(plug, [part.solid], tuple(servo.z_axis.direction), step=1.0) == []


@pytest.mark.parametrize("shift", [-P.PITCH_ASSY_CLEAR / 2, P.PITCH_ASSY_CLEAR / 2])
@pytest.mark.parametrize("joint", ["hip", "knee"])
def test_riders_slide_on_past_the_plugged_leads(joint, shift):
    """Assembly order (R25): servos seated, plugs on and leads laid in their grooves, then each
    rider slides on (R19, anywhere in its axial play) without touching its holder's plugs or leads."""
    if joint == "hip":
        a, link, holder, direction = (0.0, P.HIP_INSERT_FEMUR_DEG, 0.0), "femur", "coxa", P.HIP_INSERT_DIR
    else:
        a, link, holder, direction = (0.0, 0.0, P.KNEE_INSERT_DEG - 90.0), "tibia", "femur", P.KNEE_INSERT_DIR
    loc = Location((0, shift, 0)) * leg.link_locations(a)[link]
    rider = leg.link_solids()[link][0][1].moved(loc)
    obstacles = [s for k, s in zip(leg.keep_out_parts(), leg.keep_outs(a)) if k.link == holder]
    assert path_overlaps(rider, obstacles, direction) == []


def test_keep_outs_are_posed_with_their_links():
    a = (30.0, 45.0, -50.0)
    locs = leg.link_locations(a)
    for k, shape in zip(leg.keep_out_parts(), leg.keep_outs(a)):
        want = (locs[k.link] * Location(tuple(k.shape.center()))).position
        assert tuple(shape.center()) == pytest.approx(tuple(want), abs=1e-6), k.name
    hip = (locs["coxa"] * Location(tuple(bracket_mod.build().datums["femur_axis"].position))).position
    loop = leg.keep_outs(a)[[k.name for k in leg.keep_out_parts()].index("hip_loop")]
    c = loop.center()
    assert (c - hip).cross(locs["femur"].y_axis.direction).length == pytest.approx(0, abs=1e-6)  # on the hip axis
