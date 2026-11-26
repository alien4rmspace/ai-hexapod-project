"""Task 12: the battery, its rail and latch, the electronics deck, the bought components and the lidar."""
import math

import pytest
from build123d import Align, Box, Cylinder, Location, Vector

from cad import body
from cad import params as P
from cad.fasteners import NutSlot, nut_wall_violations, screw_length
from cad.parts import battery_latch, battery_rail, body_bottom, body_top, deck, lidar_mast
from hexapod.config import LEG_NAMES
from tests.cad.paths import hits

SERVOS = ("sts3215", "sts3250")
NEW_PARTS = (battery_rail, battery_latch, deck, lidar_mast)


@pytest.fixture(scope="module")
def solids():
    return body.body_solids()


def _by_label(solids):
    return {label: s for label, s, _ in solids}


def _centre(shape):
    bb = shape.bounding_box()
    return (bb.min + bb.max) * 0.5


# --- the brief's tests ---

def test_components_do_not_overlap(solids):
    """Every body solid and keep-out against every other: under COLLISION_VOL, except mates (a plug on its
    servo, a lead on the lead it continues and the adapter it plugs into). Task 11's own keep-outs join each
    other by design (the coxa lead runs into its loop), so only pairs with a solid or a Task 12 keep-out count."""
    task11 = {k.name for k in body.keep_out_parts()}
    items = [(label, s, ()) for label, s, _ in solids]
    items += [(k.name, k.shape, k.mates) for k in body.keep_out_parts() + body.component_keep_outs()]
    for i, (la, sa, ma) in enumerate(items):
        for lb, sb, mb in items[i + 1:]:
            if la in task11 and lb in task11 or lb in ma or la in mb:
                continue
            assert hits(sa, sb) < P.COLLISION_VOL, (la, lb)


@pytest.mark.parametrize("battery_x", [P.BATT_X, P.BATT_X_MIN])
def test_battery_slides_out(battery_x):
    """With the latch swung open, the pack and its leads' XT60 at its front slide along -x from where the rail
    holds them until both are past the body's rear: nothing but the rail (they ride on it) is touched, the deck,
    mast and lidar stay in place. The open latch lies under the pack's underside, clear of everything."""
    items = body.body_solids(battery_x)
    moving = [s for label, s, _ in items if label in ("battery", "xt60_pack")]
    latch_open = battery_latch.build().solid.moved(body.battery_location(battery_x) * battery_latch.open_location())
    obstacles = [(label, s) for label, s, _ in items if label not in ("battery", "xt60_pack", "battery_latch",
                                                                       "battery_rail")]
    obstacles += [(k.name, k.shape) for k in body.keep_out_parts() + body.component_keep_outs()]
    obstacles.append(("battery_latch_open", latch_open))
    assert latch_open.bounding_box().max.Z <= moving[0].bounding_box().min.Z - P.LATCH_CLEAR + 1e-6
    rail = next(s for label, s, _ in items if label == "battery_rail")
    for label, s, _ in items:                                  # the open latch only touches its rail
        if label not in ("battery_latch", "battery_rail"):
            assert hits(latch_open, s) < 0.01, label
    assert hits(latch_open, rail) < 0.01
    front = max(s.bounding_box().max.X for s in moving)
    travel = front - P.BODY_REAR_X + 1.0
    steps = [k * 4.0 for k in range(int(travel // 4.0) + 1)] + [travel]
    for d in steps:
        for s in moving:
            m = s.moved(Location((-d, 0, 0)))
            for label, o in obstacles:
                assert hits(m, o) < 0.01, (d, label)
            assert hits(m, rail) < 0.01, d                     # rides on it, never into it
    assert max(s.moved(Location((-steps[-1], 0, 0))).bounding_box().max.X for s in moving) < P.BODY_REAR_X


@pytest.mark.parametrize("battery_x", [P.BATT_X_MIN, (P.BATT_X_MIN + P.BATT_X_MAX) / 2, P.BATT_X_MAX])
def test_xt60_unplugs_from_below(battery_x):
    """Before the pack slides out its XT60 is unplugged, at any rail position: the pair sits between the plates
    ahead of the pack, the body's socket over a bottom-plate window. From under the robot, fingers reach up either
    side of it (XT60_FINGER) to its top with nothing in the way, and pull it forward off the pack's plug (the fuse
    ahead lies lower, on the floor)."""
    items = body.body_solids(battery_x)
    xb = next(s for label, s, _ in items if label == "xt60_body").bounding_box()
    g = P.XT60_FINGER
    reach = Box(xb.size.X, xb.size.Y + 2 * g, xb.max.Z - P.BODY_FLOOR + 1, align=(Align.MIN, Align.MIN, Align.MIN))
    reach = reach.moved(Location((xb.min.X, xb.min.Y - g, P.BODY_FLOOR - 1)))
    for label, o, _ in items:
        if label != "xt60_body":
            assert hits(reach, o) < 0.01, label
    for k in body.keep_out_parts() + body.component_keep_outs():
        assert hits(reach, k.shape) < 0.01, k.name
    pull = Box(10.0, xb.size.Y, xb.size.Z, align=(Align.MIN, Align.MIN, Align.MIN)).moved(
        Location((xb.max.X, xb.min.Y, xb.min.Z)))
    for label, o, _ in items:
        assert hits(pull, o) < 0.01, label


def test_battery_rail_travel():
    assert P.BATT_X_MAX - P.BATT_X_MIN >= P.BATT_RAIL_TRAVEL
    assert P.BATT_X_MIN <= P.BATT_X <= P.BATT_X_MAX
    assert P.BATT_X_MAX + P.BATT_L / 2 <= P.BATT_BAY_FRONT_X                        # the middle hips' servos
    assert P.BATT_X_MIN - P.BATT_L / 2 >= P.BATT_REAR_LIMIT_X + P.BATT_CLEAR       # the rear legs' sweep
    sweep = body.leg_sweep()                                                        # (measured, R29)
    half = P.BATT_W / 2 + P.BATT_CLEAR
    assert any(sweep.is_inside(Vector(P.BATT_REAR_LIMIT_X - 0.1, sy * half, 0), 1e-6) for sy in (-1, 1))
    assert not any(sweep.is_inside(Vector(P.BATT_REAR_LIMIT_X + 0.1, sy * half, 0), 1e-6) for sy in (-1, 1))


def test_esp32_near_jetson(solids):
    s = _by_label(solids)
    assert (_centre(s["esp32"]) - _centre(s["jetson"])).length <= 60.0


def test_imu_near_centre():
    x, y, *_ = P.COMPONENT_POS["bno085"]
    assert math.hypot(x, y) <= 15.0


def test_jetson_airflow(solids):
    """A box AIRFLOW_GAP tall over the Jetson's fan face (its top) is empty; the bucks stand in the open
    beside the Jetson, AIRFLOW_GAP of air over them too."""
    s = _by_label(solids)
    for name in ("jetson", "buck_servo", "buck_jetson"):
        bb = s[name].bounding_box()
        air = Box(bb.size.X, bb.size.Y, P.AIRFLOW_GAP, align=(Align.MIN, Align.MIN, Align.MIN))
        air = air.moved(Location((bb.min.X, bb.min.Y, bb.max.Z)))
        for label, o, _ in solids:
            assert hits(air, o) < 0.01, (name, label)
    jet = s["jetson"].bounding_box()
    for name in ("buck_servo", "buck_jetson"):                 # beside it, at its rear face
        bb = s[name].bounding_box()
        assert jet.min.X - bb.max.X <= P.AIRFLOW_GAP, name


def test_kill_switch_reachable(solids):
    """Its outer (operating) face lies on the body's outer bounding box within 1 mm, faces rearward with
    nothing behind it, above the battery's path and outside the rear legs' sweep."""
    s = _by_label(solids)
    ks = s["kill_switch"].bounding_box()
    x_min = min(o.bounding_box().min.X for _, o, _ in solids)
    assert abs(ks.min.X - x_min) <= 1.0
    behind = Box(50, ks.size.Y, ks.size.Z, align=(Align.MAX, Align.MIN, Align.MIN)).moved(
        Location((ks.min.X, ks.min.Y, ks.min.Z)))
    for label, o, _ in solids:
        if label != "kill_switch":
            assert hits(behind, o) < 0.01, label
    assert ks.min.Z >= s["battery"].bounding_box().max.Z
    sweep = body.prism(body.leg_sweep(), ks.min.Z - 1.0, ks.max.Z + 1.0)
    assert hits(sweep, s["kill_switch"]) < 0.01


def test_arm_keepout_empty(solids):
    """Nothing but the pad (the top plate) inside ARM_KEEPOUT standing on the pad's top face: no component,
    printed part or Task 12 keep-out."""
    kx, ky, kz = P.ARM_KEEPOUT
    box = Box(kx, ky, kz, align=(Align.CENTER, Align.CENTER, Align.MIN)).moved(
        Location((P.ARM_PAD_X, 0, P.BODY_TOP_Z)))
    for label, o, _ in solids:
        assert hits(box, o) < 0.01, label
    for k in body.component_keep_outs():
        assert hits(box, k.shape) < 0.01, k.name


def test_lidar_unobstructed():
    assert body.lidar_scan_z() >= body.leg_max_z() + P.LIDAR_CLEARANCE
    assert all(s.bounding_box().max.Z <= body.lidar_scan_z() for l, s, k in body.body_solids() if k != "vendor:d500")


@pytest.mark.parametrize("battery_x", [P.BATT_X_MIN, P.BATT_X_MAX])
def test_still_nothing_below_body_floor(battery_x):
    """Task 11's check over the full body, at both ends of the rail and with the latch open."""
    for label, solid, _ in body.body_solids(battery_x):
        assert solid.bounding_box().min.Z >= P.BODY_FLOOR - 1e-6, label
    latch_open = battery_latch.build().solid.moved(body.battery_location(battery_x) * battery_latch.open_location())
    assert latch_open.bounding_box().min.Z >= P.BODY_FLOOR - 1e-6


# --- placements ---

def test_component_positions(solids):
    """COMPONENT_POS covers every bought part but the servos, and body_solids puts each VENDOR part there."""
    assert set(P.COMPONENT_POS) == set(P.VENDOR) - set(SERVOS)
    s = _by_label(solids)
    from cad import vendor_parts
    for name, (x, y, z, yaw) in P.COMPONENT_POS.items():
        label = "xt60_pack" if name == "xt60" else name
        want = vendor_parts.load(name).solid.moved(Location((x, y, z), (0, 0, yaw))).bounding_box()
        got = s[label].bounding_box()
        assert tuple(got.min) == pytest.approx(tuple(want.min), abs=1e-6), name
        assert tuple(got.max) == pytest.approx(tuple(want.max), abs=1e-6), name


def test_heights_match_the_yaw_stack():
    assert P.BODY_FLOOR_TOP_Z == pytest.approx(body.bottom_z()[1])
    assert P.BODY_TOP_Z == pytest.approx(body.top_z()[1])


def test_battery_follows_battery_x():
    """The pack, its XT60s, the rail and the latch move together with battery_x; nothing else does."""
    a, b = body.body_solids(P.BATT_X_MAX), body.body_solids(P.BATT_X_MIN)
    moved = {"battery", "xt60_pack", "xt60_body", "battery_rail", "battery_latch"}
    d = P.BATT_X_MIN - P.BATT_X_MAX
    for (la, sa, _), (lb, sb, _) in zip(a, b):
        assert la == lb
        shift = d if la in moved else 0.0
        assert sb.bounding_box().min.X == pytest.approx(sa.bounding_box().min.X + shift, abs=1e-6), la


# --- battery rail and latch ---

@pytest.mark.parametrize("battery_x", [P.BATT_X_MIN, P.BATT_X_MAX])
def test_battery_at_both_ends_of_the_rail(battery_x):
    """At either end of its travel the pack, its XT60s, the rail and the latch (closed or open) clear the rest of
    the body and the legs' swept footprint, and the rail's fixing bolts stand in the floor's slots."""
    items = body.body_solids(battery_x)
    batt = {"battery", "xt60_pack", "xt60_body", "battery_rail", "battery_latch"}
    moving = [(label, s) for label, s, _ in items if label in batt]
    moving.append(("latch_open", battery_latch.build().solid.moved(
        body.battery_location(battery_x) * battery_latch.open_location())))
    rest = [(label, s) for label, s, _ in items if label not in batt]
    rest += [(k.name, k.shape) for k in body.keep_out_parts() + body.component_keep_outs()]
    sweep = body.prism(body.leg_sweep(), P.BODY_FLOOR, 100.0)
    for la, sa in moving:
        assert hits(sa, sweep) < 0.01, la
        for lb, sb in rest:
            assert hits(sa, sb) < 0.01, (la, lb)
    pack = next(s for label, s, _ in items if label == "battery").bounding_box()
    assert pack.max.X <= P.BATT_BAY_FRONT_X + 1e-6
    bottom = body_bottom.build().solid
    z0, z1 = body.bottom_z()
    for x, y in battery_rail.bolt_points():
        p = body.battery_location(battery_x) * Location((x, y, 0))
        for z in (z0 + 0.2, (z0 + z1) / 2, z1 - 0.2):
            assert not bottom.is_inside(Vector(p.position.X, p.position.Y, z)), (x, y, z)


def test_rail_fixing_slots_in_the_floor():
    """Each fixing bolt comes up from below: an M3_CLEAR slot through the floor over the whole travel, a flush
    head counterbore along it with MIN_WALL of floor above, into a NutSlot in the rail (screw from the grip)."""
    bottom = body_bottom.build().solid
    z0, z1 = body.bottom_z()
    rail = battery_rail.build()
    for x, y in battery_rail.bolt_points():
        for bx in (P.BATT_X_MIN, P.BATT_X_MAX, (P.BATT_X_MIN + P.BATT_X_MAX) / 2):
            px = bx + x
            for z in (z0 + 0.2, z1 - 0.2):                                                        # the bolt's slot
                assert not bottom.is_inside(Vector(px, y, z)), (px, y, z)
            r = (P.M3_CLEAR / 2 + P.M3_HEAD_D / 2) / 2                                         # under the head
            assert not bottom.is_inside(Vector(px, y + r, z0 + P.M3_HEAD_H - 0.2))               # its counterbore
            assert bottom.is_inside(Vector(px, y + r, z0 + P.M3_HEAD_H + 0.3))                   # floor above it
            assert bottom.is_inside(Vector(px, y + P.M3_HEAD_D / 2 + 0.6, z0 + 0.3))             # full thickness
            assert bottom.is_inside(Vector(px, y + P.M3_CLEAR / 2 + 0.3, z1 - 0.3))
    assert z1 - z0 - P.M3_HEAD_H >= P.MIN_WALL
    grip = (z1 - z0 - P.M3_HEAD_H) + P.M3_NUT_WALL
    assert rail.screws.count(screw_length(grip)) == 4
    slots = [p for p in rail.nut_pockets if isinstance(p, NutSlot)]
    assert len(slots) == rail.nuts == 5


def test_latch_holds_the_pack_and_releases_from_the_rear():
    """The closed paddle stands LATCH_UP behind the pack's rear face, centred; its pivot screw runs along x
    from a head on its rear face into the rail's NutSlot, so a hex key reaches it straight from behind the
    robot; swung a quarter turn about that screw it lies under the pack."""
    latch = battery_latch.build()
    bb = latch.solid.bounding_box()
    assert bb.max.Z >= P.LATCH_UP - 1e-6
    assert bb.max.X == pytest.approx(-P.BATT_L / 2 - P.BATT_END_GAP)
    head = latch.datums["pivot_head"]
    assert tuple(head.z_axis.direction) == pytest.approx((-1, 0, 0))
    for battery_x in (P.BATT_X_MIN, P.BATT_X_MAX):
        loc = body.battery_location(battery_x) * head
        key = Cylinder(P.M3_HEAD_D / 2, 200, align=(Align.CENTER, Align.CENTER, Align.MIN)).moved(loc)
        for label, s, _ in body.body_solids(battery_x):
            if label != "battery_latch":
                assert hits(key, s) < 0.01, (battery_x, label)
    assert latch.screws == [screw_length(P.LATCH_T + P.M3_NUT_WALL)]
    turn = battery_latch.open_location()
    assert tuple(turn.x_axis.direction) == pytest.approx((1, 0, 0))


# --- deck, mast and lidar ---

def test_deck_on_posts_over_the_top_plate():
    """The deck's posts stand on the top plate outside every horn arm's sweep; an M3 through each post and the
    plate into a NutSlot in a boss under the plate, head counterbored flush in the deck. The deck stays inside
    the plates' outline (out of the legs' sweep) and behind the arm pad's keep-out."""
    d = deck.build()
    top = body_top.build()
    for x, y in P.DECK_POSTS:
        for n in LEG_NAMES:
            rel = body.hip_location(n).inverse() * Location((x, y, 0))
            assert not body.under_horn_arm(rel.position, P.DECK_POST_D / 2 + 1.0), (x, y, n)
        assert d.solid.is_inside(Vector(x + P.DECK_POST_D / 2 - 0.5, y, P.BODY_TOP_Z + 0.5))
        assert top.solid.is_inside(Vector(x + P.DECK_POST_D / 2 - 0.5, y, P.BODY_TOP_Z - 0.5))
        assert not top.solid.is_inside(Vector(x, y, P.BODY_TOP_Z - 0.5))                    # the bolt's hole
        assert not d.solid.is_inside(Vector(x + P.M3_HEAD_D / 2 - 0.3, y, P.DECK_Z + P.DECK_T - 0.5))  # head
        assert any(isinstance(p, NutSlot) and math.hypot(p.position.X - x, p.position.Y - y) < 1e-6
                   for p in top.nut_pockets), (x, y)
    bb = d.solid.bounding_box()
    assert bb.max.X <= P.DECK_FRONT_X + 1e-6 and bb.min.Z == pytest.approx(P.BODY_TOP_Z)
    deck_plan = body.prism(body.leg_sweep(), P.DECK_Z - 1, P.DECK_Z + P.DECK_T + 1)
    assert hits(d.solid, deck_plan) < 0.01
    grip = (P.DECK_Z + P.DECK_T - P.M3_HEAD_H) - (P.BODY_TOP_Z - P.PITCH_PLATE_T - P.DECK_NUT_BOSS_T
                                                  + P.M3_NUT_WALL + P.M3_NUT_DEPTH)
    assert d.screws == [screw_length(grip)] * len(P.DECK_POSTS)


def test_deck_bridges_the_bay(solids):
    """The deck spans the battery bay above the pack's path, tying the top plate's two side strips together."""
    d = _by_label(solids)["deck"]
    pack = _by_label(solids)["battery"].bounding_box()
    for y in (-P.BATT_W / 2, 0.0, P.BATT_W / 2):
        assert d.is_inside(Vector(-60.0, y, P.DECK_Z + P.DECK_T / 2)) or d.is_inside(
            Vector(-56.0, y, P.DECK_Z + P.DECK_T / 2)), y
    assert P.DECK_Z >= pack.max.Z + P.BATT_CLEAR


def test_lidar_mast_height():
    """The mast stands on the deck and lifts the lidar's base to its scan plane less D500_SCAN_H; it would be
    zero if the deck already cleared the legs."""
    m = lidar_mast.build()
    deck_top = P.DECK_Z + P.DECK_T
    h = body.lidar_mast_h()
    assert h == pytest.approx(max(0.0, P.COMPONENT_POS["d500"][2] - deck_top))
    assert body.lidar_scan_z() == pytest.approx(P.COMPONENT_POS["d500"][2] + P.D500_SCAN_H)
    loc = lidar_mast.location()
    bb = m.solid.moved(loc).bounding_box()
    assert bb.min.Z == pytest.approx(deck_top) and bb.max.Z == pytest.approx(deck_top + h)
    assert body.lidar_scan_z() - (body.leg_max_z() + P.LIDAR_CLEARANCE) < 0.5          # no taller than needed


def test_leg_max_z_covers_the_gait():
    """The highest leg point comes from the low stance at the top of the step (spec: about 111 mm for the
    knees plus the knee servo's housing), above every walking pose."""
    z = body.leg_max_z()
    assert 111.0 < z < 140.0


def test_arm_blocked_sector():
    lo, hi = body.arm_blocked_azimuth()
    assert lo < 0 < hi and hi - lo < 60.0
    kx, ky, _ = P.ARM_KEEPOUT
    x, y = P.LIDAR_XY
    assert hi == pytest.approx(math.degrees(math.atan2(ky / 2 - y, P.ARM_PAD_X - kx / 2 - x)))


# --- bus leads ---

def _keep_out(name):
    return next(k for k in body.component_keep_outs() + body.keep_out_parts() if k.name == name)


@pytest.mark.parametrize("leg_name", LEG_NAMES)
def test_bus_lead_reaches_the_adapter(leg_name):
    """Each body bus lead continues from its groove exit (Task 11's keep-out) up through the top plate and under
    the deck into the bundle, which rises through the deck's notch to the room over the adapter's ports; where
    the lead passes the top plate the opening lets its plug through."""
    lead = _keep_out(f"{leg_name}_deck_lead").shape
    assert hits(lead, _keep_out(f"{leg_name}_body_lead").shape) > P.COLLISION_VOL
    assert hits(lead, _keep_out("deck_lead_bundle").shape) > P.COLLISION_VOL
    plug = body.lead_plug_through_top(leg_name)
    for d in range(0, 30, 2):
        assert hits(plug.moved(Location((0, 0, d))), body_top.build().solid) < 0.01, d


def test_adapter_ports_have_room(solids):
    """Over both adapters' ports (ADAPTER_PORTS, ESTIMATE) there is room for the plugs and fingers to push them
    home (PLUG_FINGER): standing on the board's top face, clear of every other body solid and keep-out (the
    overlap test checks the same with mates); the legs' bundle reaches it through the deck's notch, which is open
    to the deck's front edge (the leads lie in)."""
    s = _by_label(solids)
    m, h = P.PLUG_FINGER
    for reserved, board in ((False, s["servo_adapter"]), (True, _keep_out("servo_adapter_reserved").shape)):
        k_room = _keep_out("servo_adapter_reserved_ports" if reserved else "servo_adapter_ports")
        room = k_room.shape
        for k in body.component_keep_outs() + body.keep_out_parts():                # the twin over the first, too
            if k.name != k_room.name and k.name not in k_room.mates:
                assert hits(room, k.shape) < 0.01, (reserved, k.name)
        rb, bb = room.bounding_box(), board.bounding_box()
        assert rb.min.Z == pytest.approx(bb.max.Z) and rb.max.Z - rb.min.Z == pytest.approx(P.BUS_PLUG[2] + h)
        for p in body.adapter_ports(reserved):
            assert p.Z == pytest.approx(bb.max.Z)
            assert rb.min.X <= p.X - P.BUS_PLUG[1] / 2 - m + 1e-6 and rb.max.X >= p.X + P.BUS_PLUG[1] / 2 + m - 1e-6
            assert rb.min.Y <= p.Y - P.BUS_PLUG[0] / 2 - m + 1e-6 and rb.max.Y >= p.Y + P.BUS_PLUG[0] / 2 + m - 1e-6
            assert bb.min.X < p.X < bb.max.X and bb.min.Y < p.Y < bb.max.Y
        for label, o, _ in solids:
            assert hits(room, o) < 0.01, (reserved, label)
    bundle = _keep_out("deck_lead_bundle").shape
    assert hits(bundle, _keep_out("servo_adapter_ports").shape) > P.COLLISION_VOL
    for label, o, _ in solids:
        assert hits(bundle, o) < 0.01, label
    x0, y0, y1 = P.DECK_LEAD_NOTCH
    d = s["deck"]
    for x in (x0 + 0.5, (x0 + P.DECK_FRONT_X) / 2, P.DECK_FRONT_X - 0.2):          # open to the front edge
        assert not d.is_inside(Vector(x, (y0 + y1) / 2, P.DECK_Z + P.DECK_T / 2)), x


def test_kill_switch_strapped_down(solids):
    """A strap (KILL_STRAP) holds the switch in its cradle: over the switch's top, down outside each side wall
    through a slot in the mast's foot and the deck, across under the deck (over the pack's path). Its envelope
    clears the switch, the walls and everything else; it spans the cradle and bears on the switch's top."""
    s = _by_label(solids)
    strap = _keep_out("kill_switch_strap").shape
    for label, o, _ in solids:
        assert hits(strap, o) < 0.01, label
    sb, kb = strap.bounding_box(), s["kill_switch"].bounding_box()
    over = strap & Box(400, 400, 0.5, align=(Align.CENTER, Align.CENTER, Align.MIN)).moved(Location((0, 0, kb.max.Z)))
    ob = over.bounding_box()
    assert ob.min.Y < kb.min.Y - P.MIN_WALL and ob.max.Y > kb.max.Y + P.MIN_WALL   # over the switch and both walls
    assert kb.min.X < ob.min.X and ob.max.X < kb.max.X
    assert sb.min.Z >= s["battery"].bounding_box().max.Z + P.BATT_CLEAR             # under the deck, over the pack
    from cad.parts import lidar_mast
    for f in lidar_mast.strap_slots():                                              # through the foot and the deck
        c = f.center()
        for z in (P.DECK_Z + 0.5, P.DECK_Z + P.DECK_T + 0.5):
            assert not s["deck"].is_inside(Vector(c.X, c.Y, z)) and not s["lidar_mast"].is_inside(Vector(c.X, c.Y, z))


# --- parts ---

@pytest.mark.parametrize("mod", NEW_PARTS, ids=lambda m: m.__name__.rsplit(".", 1)[-1])
def test_new_parts_print_and_nut_walls(mod):
    part = mod.build()
    bb = part.solid.moved(part.print_location).bounding_box()
    assert bb.min.Z == pytest.approx(0, abs=1e-6), part.name
    assert max(bb.size.X, bb.size.Y, bb.size.Z) <= P.BED[0] - 2 * P.BED_MARGIN, part.name
    assert nut_wall_violations(part.solid, part.nut_pockets) == [], part.name
    assert part.nuts == len(part.nut_pockets), part.name
    assert len(part.solid.solids()) == 1, part.name
    first = part.solid.moved(part.print_location) & Box(400, 400, 0.2, align=(Align.CENTER, Align.CENTER, Align.MIN))
    assert first.volume / 0.2 > 100.0, part.name


def test_part_registry():
    from cad import parts
    for name in ("battery_rail", "battery_latch", "deck", "lidar_mast"):
        assert parts.PART_COUNTS[name] == 1
    built = parts.build_all()
    for mod in NEW_PARTS:
        part = mod.build()
        assert built[part.name] is part and part.material == "PETG" and part.print_class == "frame"


def test_top_plate_nuts_counted():
    top = body_top.build()
    assert top.nuts == len(top.nut_pockets) == P.ARM_MOUNT_HOLES + len(P.DECK_POSTS)
