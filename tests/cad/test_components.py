"""Task 12: the battery, its rail and latch, the electronics deck, the bought components and the lidar."""
import math

import pytest
from build123d import Location, Vector

from cad import body, body_walls
from cad import params as P
from cad.fasteners import NutSlot, nut_wall_violations, screw_length
from cad.part import first_layer_area, fits_bed
from cad.parts import battery_latch, battery_rail, body_bottom, body_top, deck, lidar_mast
from cad.paths import hits
from hexapod.config import LEG_NAMES

SERVOS = ("sts3215", "sts3250")
NEW_PARTS = (battery_rail, battery_latch, deck, lidar_mast)


@pytest.fixture(scope="module")
def solids():
    return body.body_solids()


def _by_label(solids):
    return {label: s for label, s, _ in solids}


# --- the brief's tests ---

def test_components_do_not_overlap():
    """Every body solid and keep-out against every other: under COLLISION_VOL, except mates (a plug on its
    servo, a lead on the lead it continues and the adapter it plugs into). Task 11's own keep-outs join each
    other by design (the coxa lead runs into its loop), so only pairs with a solid or a Task 12 keep-out count."""
    assert body.component_overlaps() == []


@pytest.mark.parametrize("battery_x", [P.BATT_X, P.BATT_X_MIN])
def test_battery_slides_out(battery_x):
    """With the latch swung open, the pack and its leads' XT60 at its front slide along -x from where the rail
    holds them until both are past the body's rear: nothing but the rail (they ride on it) is touched, the deck,
    mast and lidar stay in place. The open latch lies under the pack's underside, clear of everything."""
    items = body.body_solids(battery_x)
    moving = [s for label, s, _ in items if label in ("battery", "xt60_pack")]
    latch_open = body.open_latch(battery_x)
    assert latch_open.bounding_box().max.Z <= moving[0].bounding_box().min.Z - P.LATCH_CLEAR + 1e-6
    rail = next(s for label, s, _ in items if label == "battery_rail")
    for label, s, _ in items:                                  # the open latch only touches its rail
        if label not in ("battery_latch", "battery_rail"):
            assert hits(latch_open, s) < 0.01, label
    assert hits(latch_open, rail) < 0.01
    assert body.battery_slide_hits(battery_x) == []            # it rides on the rail, never into it
    travel = max(s.bounding_box().max.X for s in moving) - P.BODY_REAR_X + P.REACH_MARGIN
    assert max(s.moved(Location((-travel, 0, 0))).bounding_box().max.X for s in moving) < P.BODY_REAR_X


@pytest.mark.parametrize("battery_x", [P.BATT_X_MIN, (P.BATT_X_MIN + P.BATT_X_MAX) / 2, P.BATT_X_MAX])
def test_xt60_unplugs_from_below(battery_x):
    """Before the pack slides out its XT60 is unplugged, at any rail position: the pair sits between the plates
    ahead of the pack, the body's socket over a bottom-plate window. From under the robot, fingers reach up either
    side of it (XT60_FINGER) to its top with nothing in the way, and pull it forward off the pack's plug (the fuse
    ahead lies lower, on the floor)."""
    assert body.xt60_reach_hits(battery_x) == []


def test_battery_rail_travel():
    assert body.battery_travel_problems() == []


def test_esp32_near_jetson(solids):
    assert body.esp32_jetson_distance() <= P.ESP32_JETSON_MAX


def test_imu_near_centre():
    assert body.imu_centre_offset() <= P.IMU_CENTRE_MAX


def test_jetson_airflow(solids):
    """A box AIRFLOW_GAP tall over the Jetson's fan face (its top) is empty; the bucks stand in the open
    beside the Jetson, AIRFLOW_GAP of air over them too."""
    assert body.airflow_hits() == []
    assert max(body.buck_gaps().values()) <= P.AIRFLOW_GAP     # beside it, at its rear face


def test_kill_switch_reachable():
    """Its outer (operating) face lies on the body's outer bounding box within KILL_FACE_TOL, faces rearward
    with nothing in KILL_REACH behind it, above the battery's path and outside the rear legs' sweep."""
    assert body.kill_switch_problems() == []


def test_arm_keepout_empty():
    """Nothing but the pad (the top plate) inside ARM_KEEPOUT standing on the pad's top face: no component,
    printed part or Task 12 keep-out."""
    assert body.arm_keepout_hits() == []


def test_lidar_unobstructed():
    assert body.lidar_scan_z() >= body.leg_max_z() + P.LIDAR_CLEARANCE
    assert body.scan_plane_hits() == []


@pytest.mark.parametrize("battery_x", [P.BATT_X_MIN, P.BATT_X_MAX])
def test_still_nothing_below_body_floor(battery_x):
    """Task 11's check over the full body, at both ends of the rail and with the latch open."""
    for label, solid, _ in body.body_solids(battery_x):
        assert solid.bounding_box().min.Z >= P.BODY_FLOOR - 1e-6, label
    assert body.open_latch(battery_x).bounding_box().min.Z >= P.BODY_FLOOR - 1e-6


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
    """At either end of its travel the pack, its XT60s, the rail and the latch (closed or open) clear the rest of the
    body and the legs' swept footprint, and the rail's fixing bolts stand in the floor's slots."""
    assert body.battery_end_problems(battery_x) == []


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
        assert body.latch_key_hits(battery_x) == []
    assert latch.screws == [screw_length(P.LATCH_T + P.M3_NUT_WALL)]
    turn = battery_latch.open_location()
    assert tuple(turn.x_axis.direction) == pytest.approx((1, 0, 0))


# --- deck, mast and lidar ---

def test_deck_on_posts_over_the_top_plate():
    """The deck's posts stand on the top plate outside every horn arm's sweep; an M3 through each post and the
    plate into a NutSlot in its column's boss under the plate (W5 or W6, Ruling 24: BODY_WALL_BOSS_H deep, the slot
    M3_NUT_WALL off its underside), head counterbored flush in the deck: an M3 x 40, its end in the boss's hole. The
    deck stays inside the plates' outline (out of the legs' sweep) and behind the arm pad's keep-out."""
    d = deck.build()
    top = body_top.build()
    assert body.horn_arm_problems() == []
    for x, y in P.DECK_POSTS:
        assert d.solid.is_inside(Vector(x + P.DECK_POST_D / 2 - 0.5, y, P.BODY_TOP_Z + 0.5))
        assert top.solid.is_inside(Vector(x + P.DECK_POST_D / 2 - 0.5, y, P.BODY_TOP_Z - 0.5))
        assert not top.solid.is_inside(Vector(x, y, P.BODY_TOP_Z - 0.5))                    # the bolt's hole
        assert not d.solid.is_inside(Vector(x + P.M3_HEAD_D / 2 - 0.3, y, P.DECK_Z + P.DECK_T - 0.5))  # head
        slot_z = P.BODY_TOP_Z - P.PITCH_PLATE_T - P.BODY_WALL_BOSS_H + P.M3_NUT_WALL
        assert any(isinstance(p, NutSlot) and math.hypot(p.position.X - x, p.position.Y - y) < 1e-6
                   and p.position.Z == pytest.approx(slot_z) for p in top.nut_pockets), (x, y)
    bb = d.solid.bounding_box()
    assert bb.max.X <= P.DECK_FRONT_X + 1e-6 and bb.min.Z == pytest.approx(P.BODY_TOP_Z)
    deck_plan = body.prism(body.leg_sweep(), P.DECK_Z - 1, P.DECK_Z + P.DECK_T + 1)
    assert hits(d.solid, deck_plan) < 0.01
    grip = (P.DECK_Z + P.DECK_T - P.M3_HEAD_H) - (P.BODY_TOP_Z - P.PITCH_PLATE_T - P.DECK_NUT_BOSS_T
                                                  + P.M3_NUT_WALL + P.M3_NUT_DEPTH)
    assert d.screws == [screw_length(grip)] * len(P.DECK_POSTS) and screw_length(grip) == 40
    assert P.DECK_NUT_BOSS_T == P.BODY_WALL_BOSS_H
    tip = P.DECK_Z + P.DECK_T - P.M3_HEAD_H - screw_length(grip)
    for x, y in P.DECK_POSTS:
        assert not top.solid.is_inside(Vector(x, y, tip + 0.2)), (x, y)                    # room for its end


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


# --- bus leads ---

def _keep_out(name):
    return next(k for k in body.component_keep_outs() + body.keep_out_parts() if k.name == name)


@pytest.mark.parametrize("leg_name", LEG_NAMES)
def test_bus_lead_reaches_the_adapter(leg_name):
    """Each body bus lead continues from its groove exit (Task 11's keep-out) up through the top plate and under the
    deck into the bundle, which rises through the deck's notch to the room over the adapter's ports; where the lead
    passes the top plate the opening lets its plug through."""
    assert body.deck_lead_problems(leg_name) == []


def test_adapter_ports_have_room():
    """Over both adapters' ports (ADAPTER_PORTS, ESTIMATE) there is room for the plugs and fingers to push them home
    (PLUG_FINGER): standing on the board's top face, clear of every other body solid and keep-out; the legs' bundle
    reaches it through the deck's notch, which is open to the deck's front edge (the leads lie in)."""
    assert body.adapter_port_problems() == []


def test_kill_switch_strapped_down():
    """A strap (KILL_STRAP) holds the switch in its cradle: over the switch's top, down outside each side wall through
    a slot in the mast's foot and the deck, across under the deck (over the pack's path). Its envelope clears the
    switch, the walls and everything else; it spans the cradle and bears on the switch's top."""
    assert body.kill_switch_strap_problems() == []


# --- parts ---

@pytest.mark.parametrize("mod", NEW_PARTS, ids=lambda m: m.__name__.rsplit(".", 1)[-1])
def test_new_parts_print_and_nut_walls(mod):
    part = mod.build()
    assert fits_bed(part), part.name
    assert nut_wall_violations(part.solid, part.nut_pockets) == [], part.name
    assert part.nuts == len(part.nut_pockets), part.name
    assert len(part.solid.solids()) == 1, part.name
    assert first_layer_area(part) > 100.0, part.name


def test_part_registry():
    from cad import parts
    for name in ("battery_rail", "battery_latch", "deck", "lidar_mast"):
        assert parts.PART_COUNTS[name] == 1
    built = parts.build_all()
    for mod in NEW_PARTS:
        part = mod.build()
        assert built[part.name] is part and part.material == P.BODY_MATERIAL and part.print_class == "frame"


def test_top_plate_nuts_counted():
    top = body_top.build()
    feet = [b for b in body_walls.bolt_points() if b.kind == "foot"]
    assert top.nuts == len(top.nut_pockets) == P.ARM_MOUNT_HOLES + len(P.DECK_POSTS) + len(feet)


# --- the battery past the rear legs (Important 6) ---

@pytest.mark.parametrize("battery_x", [P.BATT_X_MIN, P.BATT_X_MAX])
def test_battery_slides_out_past_the_rear_legs(battery_x):
    """The README's removal: the legs at the walk stance with every coxa at 0, the pack and its XT60 slide out along
    -x until they are behind the legs' rearmost point, touching no leg solid or bus keep-out."""
    assert body.rear_legs() == ("LR", "RR")
    assert body.battery_leg_slide_hits(battery_x) == ()


def test_rear_coxa_limit_for_the_battery():
    """Reported: swung rearward far enough, the rear legs' brackets block the pack's way out (Task 12's reviewer: clear
    to about 30 deg, not at full yaw). The limit is clear and half a degree past it is not."""
    top = min(abs(a) for a in P.COXA_RANGE_DEG)
    assert body.battery_leg_slide_hits(P.BATT_X_MAX, top)                      # blocked at the range's end
    lim = body.battery_leg_slide_limit(P.BATT_X_MAX)
    assert lim is not None and 0 < lim < top
    assert body.battery_leg_slide_hits(P.BATT_X_MAX, lim) == ()
    assert body.battery_leg_slide_hits(P.BATT_X_MAX, lim + P.ROM_RESOLUTION_DEG)


# --- measured values stored as inputs (Important 7) ---

def test_batt_rear_limit_x_is_measured_and_its_row_says_what_to_set(monkeypatch):
    """BATT_REAR_LIMIT_X is where the legs' sweep reaches the pack's path, within the row's 0.1 mm; set wrong, the row
    prints the measured value to set."""
    x = body.rear_limit_x()
    assert x is not None and abs(x - P.BATT_REAR_LIMIT_X) <= 0.1
    monkeypatch.setattr(P, "BATT_REAR_LIMIT_X", P.BATT_REAR_LIMIT_X + 5.0)
    assert any(f"set BATT_REAR_LIMIT_X = {x:.2f}" in h for h in body.battery_travel_problems())


def test_fuse_ahead_of_the_socket_and_clear_of_the_lead_pass():
    """Task 8 (Ruling 30): the fuse at x 42, BODY_BOTTOM_RIM + 2 FIT_SLIP (rounded up) ahead of the body's XT60 socket
    with the pack forward; its plan stays clear of the battery leads' pass through the top plate (Ruling 3: 1.5 mm
    off in y, whatever its x)."""
    assert P.COMPONENT_POS["fuse"][0] == 42.0
    l, w, _ = P.VENDOR["fuse"].size
    fx, fy, *_ = P.COMPONENT_POS["fuse"]
    socket = P.BATT_X_MAX + P.BATT_L / 2 + 2 * P.VENDOR["xt60"].size[0]     # the socket's front, pack forward
    assert fx - l / 2 - socket >= P.BODY_BOTTOM_RIM + 2 * P.FIT_SLIP
    (px, py), (pl, pw) = P.BATT_LEAD_PASS_XY, P.BATT_LEAD_PASS
    fuse = body._rect(fx - l / 2, fx + l / 2, fy - w / 2, fy + w / 2)
    lead_pass = body._rect(px - pl / 2, px + pl / 2, py - pw / 2, py + pw / 2)
    assert fuse.distance_to(lead_pass) == pytest.approx(1.5)


def test_component_positions_follow_their_comments(monkeypatch):
    """The COMPONENT_POS literals whose comments give a rule match it; change what the rule uses (a bigger Jetson,
    when its STEP arrives) and the placement rows' hint names the values to set."""
    for (name, i), v in body.component_pos_targets().items():
        assert P.COMPONENT_POS[name][i] == pytest.approx(v), (name, i)
    assert body.component_pos_hint() == ""
    jet = P.VENDOR["jetson"]
    monkeypatch.setitem(P.VENDOR, "jetson", jet._replace(size=(jet.size[0] + 20.0, jet.size[1], jet.size[2])))
    hint = body.component_pos_hint()
    assert f"jetson x {P.DECK_FRONT_X - (jet.size[0] + 20.0) / 2:g} (now {P.COMPONENT_POS['jetson'][0]:g})" in hint
    assert "buck_jetson x" in hint and "servo_adapter" not in hint


def test_lidar_and_knee_rows_say_what_to_set():
    """The rows guarding LIDAR_SCAN_Z and KNEE_MIN_AT_FEMUR_MIN print the measured value when it no longer holds;
    LIDAR_SCAN_Z is its rule applied to the legs' measured height today."""
    from cad import checks
    legs = body.leg_max_z()
    assert checks.lidar_scan_z_rule(legs) == pytest.approx(P.LIDAR_SCAN_Z)
    assert checks.lidar_row(P.LIDAR_SCAN_Z, legs, []).ok
    low = checks.lidar_row(P.LIDAR_SCAN_Z, legs + 5.0, [])
    assert not low.ok and f"set LIDAR_SCAN_Z = {checks.lidar_scan_z_rule(legs + 5.0):g}" in low.value
    assert checks.knee_floor_row(P.KNEE_MIN_AT_FEMUR_MIN).ok
    off = checks.knee_floor_row(P.KNEE_MIN_AT_FEMUR_MIN + 1.0)
    assert not off.ok and f"set KNEE_MIN_AT_FEMUR_MIN = {P.KNEE_MIN_AT_FEMUR_MIN + 1.0:g}" in off.value


def test_lidar_mast_too_short_says_what_to_change(monkeypatch):
    """Minor 3: the mast's error names what to change and offers no option the model hasn't got."""
    monkeypatch.setattr(body, "lidar_mast_h", lambda: 10.0)
    with pytest.raises(ValueError, match="raise LIDAR_SCAN_Z") as e:
        lidar_mast.build.__wrapped__()                  # uncached: the real mast stays as it is
    assert "seat the lidar on the deck instead" not in str(e.value)
