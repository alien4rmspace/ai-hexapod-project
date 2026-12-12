"""Task 12: the battery, its rail and latch, the electronics deck and the bought components (the lidar and its mast
came off 2026-12-04; the kill switch and its cradle 2026-12-06)."""
import math

import pytest
from build123d import Location, Vector

from cad import body, body_walls, checks, jetson_case, parts, turntable
from cad import params as P
from cad.fasteners import NutSlot, nut_wall_violations, screw_length
from cad.part import first_layer_area, fits_bed, overhangs, print_bbox
from cad.parts import adapter_frame, battery_latch, battery_rail, body_bottom, body_top, deck, deck_post
from cad.paths import hits
from hexapod.config import LEG_NAMES

SERVOS = ("sts3215", "sts3250")
NEW_PARTS = (battery_rail, battery_latch, deck, deck_post, adapter_frame)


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
    holds them until both are past the body's rear: nothing but the rail (they ride on it) is touched, the deck
    stays in place. The open latch lies under the pack's underside, clear of everything."""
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


def test_imu_near_centre():
    assert body.imu_centre_offset() <= P.IMU_CENTRE_MAX


def test_jetson_airflow(solids):
    """A box AIRFLOW_GAP tall over the Jetson's fan face (its top) is empty."""
    assert body.airflow_hits() == []


def test_power_parts_from_the_parts_sheet():
    """The parts sheet's power parts (2026-12-06): no ESP32 and no buck converters; the Matek PDB-XPW (with its
    XT60PW) and the Jetson's ideal diode with its capacitor, lying down (the tests below place them under the deck)."""
    for gone in ("esp32", "buck_servo", "buck_jetson"):
        assert gone not in P.VENDOR and gone not in P.COMPONENT_POS
    assert P.VENDOR["pdb"].size == (58.0, 36.0, 10.5) and P.VENDOR["pdb"].mass_g == 11.0
    assert P.VENDOR["jetson_diode"].size == (28.0, 25.0, 13.0) and P.VENDOR["jetson_diode"].mass_g == 8.0


def test_arm_keepout_empty():
    """Nothing but the pad (the top plate) inside ARM_KEEPOUT standing on the pad's top face: no component,
    printed part or Task 12 keep-out."""
    assert body.arm_keepout_hits() == []



@pytest.mark.parametrize("battery_x", [P.BATT_X_MIN, P.BATT_X_MAX])
def test_still_nothing_below_body_floor(battery_x):
    """Task 11's check over the full body, at both ends of the rail and with the latch open."""
    for label, solid, _ in body.body_solids(battery_x):
        assert solid.bounding_box().min.Z >= P.BODY_FLOOR - 1e-6, label
    assert body.open_latch(battery_x).bounding_box().min.Z >= P.BODY_FLOOR - 1e-6


# --- placements ---

def test_component_positions(solids):
    """COMPONENT_POS covers every bought part but the servos (the two URT-2s as their VENDOR part, body.component_part),
    the arm's wrist camera and the pan turntable's 6808s, which the unit places (turntable.bearing_locations, in
    cad.assembly.arm_base_parts: tests/cad/test_arm.py's test_arm_base_is_the_unit), and body_solids puts each VENDOR
    part there."""
    assert {body.component_part(n) for n in P.COMPONENT_POS} == set(P.VENDOR) - set(SERVOS) - {"gemini_336", "6808"}
    s = _by_label(solids)
    from cad import vendor_parts
    for name, (x, y, z, yaw) in P.COMPONENT_POS.items():
        label = "xt60_pack" if name == "xt60" else name
        want = vendor_parts.load(body.component_part(name)).solid.moved(Location((x, y, z), (0, 0, yaw))).bounding_box()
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


# --- the deck ---

def test_deck_on_posts_over_the_top_plate():
    """The deck stands on four printed post tubes (deck_post) on the top plate outside every horn arm's sweep; an M3
    through each tube and the plate into a NutSlot in its column's boss under the plate (W5 or W6, BR24:
    BODY_WALL_BOSS_H deep, the slot M3_NUT_WALL off its underside), its head in a DECK_HEAD_SINK counterbore in the
    deck's top, proud of it: an M3 x 40, its end in the boss's hole. The deck stays inside the plates' outline (out of
    the legs' sweep) and behind the arm pad's keep-out. It is open at every URT-2 hole; the legs' board's two holes the
    arm board doesn't share take an M3 x 8 up through the deck and the board, a nut on top (loose: no pocket). The
    PDB's four countersunk M3s each carry two loose nuts under the deck: its spacer and the one under the board."""
    d = deck.build()
    top = body_top.build()
    assert body.horn_arm_problems() == []
    seat, n = deck.post_screw()
    assert seat == pytest.approx(P.DECK_Z + P.DECK_T - P.DECK_HEAD_SINK) and n == 40
    nut_face = P.BODY_TOP_Z - P.PITCH_PLATE_T - P.DECK_NUT_BOSS_T + P.M3_NUT_WALL + P.M3_NUT_DEPTH
    for x, y in P.DECK_POSTS:
        assert not top.solid.is_inside(Vector(x, y, P.BODY_TOP_Z - 0.5))                    # the bolt's hole
        hx = x + P.M3_HEAD_D / 2 - 0.3
        assert not d.solid.is_inside(Vector(hx, y, seat + 0.5))                             # the counterbore is open
        assert d.solid.is_inside(Vector(hx, y, seat - 0.5))                                 # deck under the head
        slot_z = P.BODY_TOP_Z - P.PITCH_PLATE_T - P.BODY_WALL_BOSS_H + P.M3_NUT_WALL
        assert any(isinstance(p, NutSlot) and math.hypot(p.position.X - x, p.position.Y - y) < 1e-6
                   and p.position.Z == pytest.approx(slot_z) for p in top.nut_pockets), (x, y)
        assert seat - n <= nut_face - P.M3_NUT_H - P.M3_PROTRUDE + 1e-6
        assert not top.solid.is_inside(Vector(x, y, seat - n + 0.2))                        # room for its end
    bb = d.solid.bounding_box()
    assert bb.max.X <= P.DECK_FRONT_X + 1e-6 and bb.min.Z == pytest.approx(P.DECK_Z)
    deck_plan = body.prism(body.leg_sweep(), P.DECK_Z - 1, P.DECK_Z + P.DECK_T + 1)
    assert hits(d.solid, deck_plan) < 0.01
    assert d.screws == [n] * len(P.DECK_POSTS) + [8] * 2
    assert d.loose_nuts == 2 + 8 and screw_length(P.DECK_T + P.URT2_PCB_T) == 8
    for x, y in body.board_holes("urt2_legs") + body.board_holes("urt2_arm"):
        assert not d.solid.is_inside(Vector(x, y, P.DECK_Z + P.DECK_T / 2)), (x, y)
    assert P.DECK_NUT_BOSS_T == P.BODY_WALL_BOSS_H


def test_deck_posts_are_tubes(solids):
    t = deck_post.build()
    bb = t.solid.bounding_box()
    assert parts.PART_COUNTS["deck_post"] == 4 and len(t.solid.solids()) == 1
    assert (bb.min.Z, bb.max.Z) == (pytest.approx(P.BODY_TOP_Z), pytest.approx(P.DECK_Z))
    assert first_layer_area(t) >= P.PRINT_FIRST_LAYER_MIN and fits_bed(t)
    assert not t.solid.is_inside(Vector(0, 0, (P.BODY_TOP_Z + P.DECK_Z) / 2))
    s = _by_label(solids)
    for i, (x, y) in enumerate(P.DECK_POSTS):
        assert s[f"deck_post_{i}"].bounding_box().center().X == pytest.approx(x)


def test_deck_prints_on_its_underside():
    d = deck.build()
    assert print_bbox(d).size.Z == pytest.approx(P.DECK_T)
    assert first_layer_area(d) >= P.PRINT_FIRST_LAYER_MIN and overhangs(d) == []


def test_deck_recess_and_magnet_pockets():
    d, top = deck.build().solid, P.DECK_Z + P.DECK_T
    edge = P.CASE_Y + P.CASE_INNER[1] / 2                                           # the recess's +y edge
    assert not d.is_inside(Vector(P.CASE_X, edge - 2.0, top - 0.5))                 # the recess
    assert d.is_inside(Vector(P.CASE_X, edge - 2.0, top - P.CASE_RECESS_D - 0.5))    # its floor, in the web band
    assert d.is_inside(Vector(P.CASE_X, edge + 1.5, top - 0.5))                      # under the rim
    for x, y in deck.magnet_pockets():
        assert not d.is_inside(Vector(x, y, top - 0.5))
        assert d.is_inside(Vector(x, y, top - P.CASE_DECK_POCKET[1] - 0.5))
        assert d.is_inside(Vector(x + P.CASE_DECK_POCKET[0] / 2 + 0.5, y, top - 0.5))


def test_case_on_the_deck(solids):
    s, top = _by_label(solids), P.DECK_Z + P.DECK_T
    c, k = s["jetson_cover"].bounding_box(), s["jetson"].bounding_box()
    assert c.min.Z == pytest.approx(top) and c.max.X == pytest.approx(P.DECK_FRONT_X, abs=0.05)
    assert c.center().Y == pytest.approx(P.CASE_Y, abs=0.05) and k.min.Z == pytest.approx(top - P.CASE_RECESS_D)
    assert (k.center().X, k.center().Y) == (pytest.approx(P.CASE_X), pytest.approx(P.CASE_Y, abs=1e-6))
    assert body._SOLID_MATES == {frozenset({"jetson", "jetson_cover"})}


def test_body_without_the_case_mesh(monkeypatch, tmp_path):
    monkeypatch.setattr(jetson_case, "THREE_MF", tmp_path / "absent.3MF")
    jetson_case.cover.cache_clear()
    shape, from_mesh = jetson_case.cover_or_box()
    bb = shape.bounding_box()
    assert not from_mesh and (bb.size.X, bb.size.Y, bb.size.Z) == pytest.approx((*P.CASE_PLAN, P.CASE_OUTER[2]))


def test_cover_lifts_off_clear(solids, monkeypatch):
    """The cover lifted straight up off its magnets, until its rim is over the kit's top, stays CASE_LIFT_CLEAR off
    every body solid but the kit (its mate) and the deck it sits on, between the lift's steps too. A hard row in
    run_all. Why the case sits CASE_Y toward +y (the final review's Important 1, the user's call): on y 0 its rear
    right ear meets the arm's URT-2 on the way up."""
    lift = checks.cover_lift()
    assert lift.clears, (lift.report.closest, lift.report.collisions[:3])
    assert lift.least >= P.CASE_LIFT_CLEAR and not lift.report.collisions
    s = _by_label(solids)
    kit_top = s["jetson"].bounding_box().max.Z
    assert lift.lift == pytest.approx(kit_top - s["jetson_cover"].bounding_box().min.Z)
    monkeypatch.setattr(P, "CASE_Y", 0.0)
    on_y0 = checks.cover_lift()
    assert not on_y0.clears and on_y0.report.closest[:3] == (0.0, "jetson_cover", "urt2_arm")


def test_stand_in_clears_the_body(solids):
    """The stand-in that takes the cover's place in a clone without the case's mesh (cad.jetson_case._stand_in),
    placed where the cover goes, with or without the mesh here: it overlaps no body solid by CLEAR_VOL but the kit, its
    mate (it only touches the deck it sits on), and it lifts off as the cover must (the lift row's sweep)."""
    stand_in = jetson_case._stand_in()
    placed = stand_in.moved(jetson_case.cover_location())
    for label, s, _ in solids:
        if label not in ("jetson", "jetson_cover"):
            assert hits(placed, s) < P.CLEAR_VOL, label
    lift = checks.cover_lift(stand_in)
    assert lift.clears, (lift.report.closest, lift.report.collisions[:3])


def test_post_screws_go_in_from_above(monkeypatch):
    """Each deck post's M3 x 40 goes in from above along its axis, its head's way and a 2.5 mm hex key's (HEX_KEY_D)
    clear of every body solid but the deck and what goes on after the post screws are driven (DECK_AFTER_POSTS): the
    adapter frame drops over its bolts' tips and the arm's URT-2 goes on it last, as both cover the rear-right post's
    head (Rulings 1 and 8). No post needs its screw dropped in first (DECK_POST_PRELOAD is empty). A hard row in
    run_all."""
    assert body.post_screw_problems() == []
    assert P.DECK_POST_PRELOAD == ()
    assert P.DECK_AFTER_POSTS == ("adapter_frame", "urt2_arm")
    assert body.post_screw_hits((-42.0, -80.0)) == []
    monkeypatch.setattr(P, "DECK_AFTER_POSTS", ())             # why they go on last: both are in that head's way
    assert body.post_screw_hits((-42.0, -80.0)) == ["adapter_frame", "urt2_arm"]


def test_deck_bridges_the_bay(solids):
    """The deck spans the battery bay above the pack's path, tying the top plate's two side strips together: the web
    behind the Jetson's case runs across it over the bay."""
    d = _by_label(solids)["deck"]
    pack = _by_label(solids)["battery"].bounding_box()
    x = sum(deck._rear_web_x()) / 2
    assert P.BATT_X_MIN - P.BATT_L / 2 < x < P.BATT_BAY_FRONT_X                 # over the pack's path
    for y in (-P.BATT_W / 2, 0.0, P.BATT_W / 2):
        assert d.is_inside(Vector(x, y, P.DECK_Z + P.DECK_T / 2)), y
    assert P.DECK_Z >= pack.max.Z + P.BATT_CLEAR


def test_no_kill_switch_and_no_rear_deck(solids):
    """No kill switch (the parts sheet has none, 2026-12-06): not the switch, its cradle or the deck's rear part
    over the bay that carried them. No lidar is left either: not the D500, its placement or the mast that lifted it
    (they came off 2026-12-04)."""
    from cad import parts
    assert "kill_switch" not in P.VENDOR and "kill_switch" not in P.COMPONENT_POS
    assert "kill_cradle" not in parts.PART_COUNTS and "kill_cradle" not in P.BODY_PART_NAMES
    assert "d500" not in P.VENDOR and "d500" not in P.COMPONENT_POS and "lidar_mast" not in parts.PART_COUNTS
    d = _by_label(solids)["deck"]
    assert not d.is_inside(Vector(-100.0, 0.0, P.DECK_Z + P.DECK_T / 2))      # the rear part is gone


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


def test_urt2_stack(solids):
    """The two Feetech URT-2s (the parts sheet, 2026-12-06; no Waveshare adapter): the arm's stacked over the legs',
    ADAPTER_STACK_GAP between their envelopes, one hole pitch behind it so its two front holes are the legs' board's
    two rear holes (one bolt each). Each board's envelope keeps URT2_HOLE_KEEP round its holes, where the frame's tubes
    stand."""
    s = _by_label(solids)
    legs, arm = s["urt2_legs"].bounding_box(), s["urt2_arm"].bounding_box()
    assert arm.min.Z == pytest.approx(legs.max.Z + P.ADAPTER_STACK_GAP)
    back = sorted(body.board_holes("urt2_legs"))[:2]
    front = sorted(body.board_holes("urt2_arm"))[2:]
    assert sum(back, ()) == pytest.approx(sum(front, ()))   # the shared bolts (approx doesn't reach into tuples)
    assert "servo_adapter" not in P.VENDOR and body.component_part("urt2_arm") == "urt2"
    assert P.VENDOR["urt2"].size == (55.8, 36.6, 11.5) and P.VENDOR["urt2"].mass_g == 12.5
    from cad import vendor_parts
    box = vendor_parts.load("urt2").solid
    assert not box.is_inside(Vector(P.URT2_HOLE_PITCH[0] / 2, P.URT2_HOLE_PITCH[1] / 2, 5.0))


def test_urt2s_beside_the_case(solids):
    """The legs' URT-2 beside the case's -y face, as near the 2 mm wanted as its outer holes keeping MIN_WALL to the
    deck's edge allow (Ruling 8), and clear of the (42, -80) post's counterbore and tube."""
    bb = _by_label(solids)["urt2_legs"].bounding_box()
    edge_y = P.DECK_HALF_W - P.MIN_WALL - P.M3_CLEAR / 2 - P.URT2_HOLE_PITCH[1] / 2     # the board's centre, at most
    face = P.CASE_Y - P.CASE_OUTER[1] / 2                                               # the case's -y face
    assert body.urt2_case_gap() == pytest.approx(face + edge_y - P.VENDOR["urt2"].size[1] / 2)
    assert bb.max.Y == pytest.approx(face - body.urt2_case_gap()) and bb.min.Y >= -P.DECK_HALF_W - 1e-6
    px, py = P.DECK_POSTS[1]                                    # (42, -80)
    assert bb.max.X <= px - (P.M3_HEAD_D + P.FIT_SLIP) / 2 - 0.5 + 1e-6
    for hx, hy in body.board_holes("urt2_legs"):
        assert math.hypot(hx - px, hy - py) >= P.DECK_POST_D / 2 + P.M3_HEAD_D / 2 + 0.5 - 1e-6


def test_pdb_hangs_under_the_deck_on_flush_screws(solids):
    s, d = _by_label(solids), deck.build()
    bb, top = s["pdb"].bounding_box(), P.DECK_Z + P.DECK_T
    assert bb.max.Z == pytest.approx(P.DECK_Z - P.PDB_SPACER)
    assert bb.min.Z > P.DECK_Z - P.BODY_LEAD_DROP - 1.0          # over the body leads' run
    for hx, hy in body.pdb_holes():
        assert abs(hy - P.CASE_Y) - (P.M3_CSK_D + P.FIT_SLIP) / 2 >= P.CASE_INNER[1] / 2 + 1.0   # off the recess
        assert not d.solid.is_inside(Vector(hx + P.M3_CSK_D / 2 - 0.3, hy, top - 0.2))
        assert d.solid.is_inside(Vector(hx + P.M3_CSK_D / 2 - 0.3, hy, top - P.M3_CSK_H - 0.3))
    assert d.countersunk == [10] * 4 and d.loose_nuts == 2 + 8


def test_deck_holes_keep_min_wall_to_its_edge():
    """Every bolt hole through the deck (the URT-2s' and the adapter frame's, deck.urt2_bolts) and every PDB
    countersink (at its top, Ø M3_CSK_D + FIT_SLIP) keeps at least MIN_WALL of deck to the deck's outline in plan
    (Ruling 8: the URT-2 stack at the deck's edge had left 2.2 mm)."""
    edge = deck._sheet().outer_wire()
    holes = [(h, P.M3_CLEAR / 2) for h in sum(deck.urt2_bolts(), [])]
    holes += [(h, (P.M3_CSK_D + P.FIT_SLIP) / 2) for h in body.pdb_holes()]
    for (x, y), r in holes:
        assert edge.distance_to(Vector(x, y, 0)) - r >= P.MIN_WALL - 1e-6, (x, y)


def test_hanging_boards_clear_of_the_bay(solids):
    s = _by_label(solids)
    for name in ("pdb", "jetson_diode"):
        bb = s[name].bounding_box()
        assert bb.min.X >= P.BATT_BAY_FRONT_X + P.BATT_CLEAR and bb.max.Z <= P.DECK_Z + 1e-6
    bb = s["jetson_diode"].bounding_box()
    (px, py), (wx, wy) = P.BATT_LEAD_PASS_XY, P.BATT_LEAD_PASS
    assert bb.max.X <= px - wx / 2 or bb.max.Y <= py - wy / 2 or bb.min.Y >= py + wy / 2
    x0, x1, y0, y1 = deck.footprint("jetson_diode")
    d = deck.build().solid
    assert all(d.is_inside(Vector(x, y, P.DECK_Z + 0.5)) for x in (x0 + 2, x1 - 2) for y in (y0 + 2, y1 - 2))


def test_adapter_frame_holds_the_arm_board(solids):
    """The adapter frame (ASA, one part): a tube round each of the arm board's holes from a nut's height over the deck's
    top (or the legs' board's PCB, at the shared holes) up to two rails under the arm board, joined by a bar; an M3 x
    25 up from under the deck through each tube and the arm board, a nut under the tube (run down on the bench,
    clamping the deck and the legs' board) and one on top (loose: eight). It prints on the rails' top face."""
    f = adapter_frame.build()
    s = _by_label(solids)
    assert len(f.solid.solids()) == 1 and f.loose_nuts == 8 and f.screws == [25] * 4
    assert f.solid.bounding_box().max.Z == pytest.approx(s["urt2_arm"].bounding_box().min.Z)
    assert f.solid.bounding_box().min.Z == pytest.approx(P.DECK_Z + P.DECK_T + P.M3_NUT_H)
    assert first_layer_area(f) >= P.PRINT_FIRST_LAYER_MIN and fits_bed(f)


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
    for name in ("battery_rail", "battery_latch", "deck", "adapter_frame"):
        assert parts.PART_COUNTS[name] == 1
    assert parts.PART_COUNTS["deck_post"] == len(P.DECK_POSTS)
    built = parts.build_all()
    for mod in NEW_PARTS:
        part = mod.build()
        assert built[part.name] is part and part.material == P.BODY_MATERIAL and part.print_class == "frame"


def test_top_plate_nuts_counted():
    top = body_top.build()
    feet = [b for b in body_walls.bolt_points() if b.kind == "foot"]
    assert top.nuts == len(top.nut_pockets) == len(turntable.flange_bolts()) + len(P.DECK_POSTS) + len(feet)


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
    """Task 8 (BR30): the fuse at x 42, BODY_BOTTOM_RIM + 2 FIT_SLIP (rounded up) ahead of the body's XT60 socket
    with the pack forward; its plan stays clear of the battery leads' pass through the top plate (BR3: 1.5 mm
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
    """The COMPONENT_POS literals whose comments give a rule match it; change what the rule uses (a bigger case, the
    Jetson's place since 2026-12-07, when it is re-measured) and the placement rows' hint names the values to set."""
    for (name, i), v in body.component_pos_targets().items():
        assert P.COMPONENT_POS[name][i] == pytest.approx(v), (name, i)
    assert body.component_pos_hint() == ""
    plan = P.CASE_PLAN
    monkeypatch.setattr(P, "CASE_PLAN", (plan[0] + 20.0, plan[1]))
    hint = body.component_pos_hint()
    assert f"jetson x {P.DECK_FRONT_X - (plan[0] + 20.0) / 2:g} (now {P.COMPONENT_POS['jetson'][0]:g})" in hint
    assert "pdb" not in hint and "jetson_diode" not in hint


def test_knee_row_says_what_to_set():
    """The row guarding KNEE_MIN_AT_FEMUR_MIN prints the measured value when the leg alone needs more; under it the
    body sets the param (R67), and the row says so."""
    from cad import checks
    assert checks.knee_floor_row(P.KNEE_MIN_AT_FEMUR_MIN).ok
    off = checks.knee_floor_row(P.KNEE_MIN_AT_FEMUR_MIN + 1.0)
    assert not off.ok and f"set KNEE_MIN_AT_FEMUR_MIN = {P.KNEE_MIN_AT_FEMUR_MIN + 1.0:g}" in off.value
    under = checks.knee_floor_row(P.KNEE_MIN_AT_FEMUR_MIN - 3.0)
    assert under.ok and "set KNEE_MIN_AT_FEMUR_MIN" not in under.value and "body" in under.value
