import dataclasses
import math

import pytest
from build123d import Align, Box, Location, Plane, Vector

from cad import body, checks, leg
from cad import params as P
from cad import vendor_parts
from cad.fasteners import nut_wall_violations, screw_length
from cad.part import first_layer_area, fits_bed, overhangs
from cad.parts import body_bottom, body_servo_pad, body_spacer, body_top, crush_rib
from cad.parts import coxa_bracket as bracket_mod
from cad.parts import femur as femur_mod
from cad.paths import hits
from cad.stances import STANCES
from hexapod.config import LEG_NAMES

needs_servo_step = pytest.mark.skipif(not vendor_parts.load("sts3215").from_step,
                                      reason="cad/vendor/STS3215_03a.step isn't here")

S = femur_mod.pitch_stack(P.STS3215_GEOM)          # the yaw stack, coxa (leg) frame z = COXA_SERVO_Z + s
Z_BOT_OUT, Z_BOT_IN = P.COXA_SERVO_Z + S.arm_out, P.COXA_SERVO_Z + S.arm_in   # bottom plate -11.85 .. -4.85
Z_TOP_IN, Z_TOP_OUT = P.COXA_SERVO_Z, P.COXA_SERVO_Z + S.plate_out           # top plate 33.15 .. 37.15


def _at(loc, x, y, z):
    return (loc * Location((x, y, z))).position


def _yaw(deg):
    return Location((0, 0, 0), (0, 0, deg))


@pytest.fixture(scope="module")
def solids():
    return body.body_solids()


def _printed(solids):
    return [(label, s) for label, s, kind in solids if kind.startswith("printed:")]


# --- the brief's tests ---

def test_nothing_below_body_floor():
    for label, solid, _ in body.body_solids():
        assert solid.bounding_box().min.Z >= P.BODY_FLOOR - 1e-6, label


@needs_servo_step
@pytest.mark.parametrize("leg_name", LEG_NAMES)
def test_coxa_servo_on_hip_axis(leg_name, solids):
    """The coxa STS3215's output axis passes through the hip xy within 0.1 mm: its servo frame sits
    on the hip, vertical, and the solid in body_solids is the STEP placed there (horn disc round the
    axis)."""
    hip = body.hip_location(leg_name).position
    loc = body.coxa_servo_location(leg_name)
    assert math.hypot(loc.position.X - hip.X, loc.position.Y - hip.Y) < 0.1
    assert tuple(loc.z_axis.direction) == pytest.approx((0, 0, 1))
    servo = {label: s for label, s, _ in solids}[f"coxa_servo_{leg_name}"]
    want = vendor_parts.load("sts3215").solid.moved(loc).bounding_box()
    got = servo.bounding_box()
    assert tuple(got.min) == pytest.approx(tuple(want.min)) and tuple(got.max) == pytest.approx(tuple(want.max))
    g = P.STS3215_GEOM
    for k in range(8):                                   # the horn disc is round the hip axis
        a = math.radians(45 * k)
        assert servo.is_inside(Vector(hip.X + (g.horn_d / 2 - 1.0) * math.cos(a),
                                      hip.Y + (g.horn_d / 2 - 1.0) * math.sin(a), Z_TOP_IN + g.horn_h - 0.5))


def _leg_parts():
    bracket = bracket_mod.build()
    return bracket.solid, vendor_parts.load("sts3250").solid.moved(bracket.datums["femur_servo"])


@pytest.mark.parametrize("coxa", (P.COXA_RANGE_DEG[0], -20, 0, 20, P.COXA_RANGE_DEG[1]))
def test_coxa_bracket_clears_body(coxa, solids):
    """The bracket and STS3250 posed at each hip with this coxa angle vs plates and spacers."""
    body_parts = _printed(solids)
    for leg_name in LEG_NAMES:
        loc = body.hip_location(leg_name) * _yaw(coxa)
        for part in _leg_parts():
            moved = part.moved(loc)
            for label, s in body_parts:
                assert hits(moved, s) < 1.0, (leg_name, label)


def test_arm_pad_hole_pattern():
    """ARM_MOUNT_HOLES (four) M3_CLEAR holes on the ARM_MOUNT_PITCH square centred on y = 0 at the front of the top
    plate (the pattern comes from params, so a new arm's pitch carries through)."""
    top = body_top.build().solid
    h, z = P.ARM_MOUNT_PITCH / 2, Z_TOP_OUT - 1.0
    assert P.ARM_MOUNT_HOLES == 4 and len(body_top.arm_holes()) == P.ARM_MOUNT_HOLES
    for sx in (-1, 1):
        for sy in (-1, 1):
            c = Vector(P.ARM_PAD_X + sx * h, sy * h, z)
            for k in range(8):
                a = math.radians(45 * k)
                d = Vector(math.cos(a), math.sin(a), 0)
                assert not top.is_inside(c + d * (P.M3_CLEAR / 2 - 0.1))
                assert top.is_inside(c + d * (P.M3_CLEAR / 2 + 0.3))
    bb = top.bounding_box()
    assert P.ARM_PAD_X - h > max(body.hip_location(n).position.X for n in LEG_NAMES) - 30.0   # at the front
    assert P.ARM_PAD_X + h + P.M3_CLEAR / 2 + P.MIN_WALL <= bb.max.X + 1e-6


def test_nothing_above_the_arm_pad(solids):
    """Brief section 6: the area over the arm pad stays free. Nothing of the body, and no fastener head
    (each sits on the first plate material under it), enters the ARM_KEEPOUT box standing on the pad's
    top face. The arm's loads reach the bottom plate through the pad's walls: under the pad's footprint
    the bottom plate is whole and full thickness (no window, no thinning)."""
    kx, ky, kz = P.ARM_KEEPOUT
    box = Box(kx, ky, kz, align=(Align.CENTER, Align.CENTER, Align.MIN)).moved(Location((P.ARM_PAD_X, 0, Z_TOP_OUT)))
    for label, s, _ in solids:
        assert hits(box, s) < 0.01, label
    assert body.arm_pad_problems() == []


@pytest.mark.parametrize("leg_name", LEG_NAMES)
def test_tie_slots_keep_min_wall_to_the_plate_edge(leg_name):
    """Every coxa-lead tie slot lies on the bottom plate with MIN_WALL of plate between it and the
    plate's edge (LF's -y side faces the bed-trimmed front edge)."""
    assert body_bottom.tie_slot_edge_wall(leg_name) >= P.MIN_WALL


def _body_parts():
    return [body_bottom.build(), body_top.build(), body_spacer.build(), body_servo_pad.build()]


def test_plates_fit_bed_and_nut_walls():
    """Every body part: print pose within the bed (flat face on z = 0), nut_wall_violations == []."""
    for part in _body_parts():
        assert fits_bed(part), part.name
        assert nut_wall_violations(part.solid, part.nut_pockets) == [], part.name
        assert part.nuts == len(part.nut_pockets), part.name


# --- layout ---

def test_hip_location_matches_sim():
    """The leg frames come from the sim's leg_mounts (metres -> mm): hip xy, z = 0, yaw."""
    assert body.hip_problems() == []


def test_part_registry():
    from cad import parts
    counts = {"body_bottom": 1, "body_top": 1, "body_spacer": len(P.BODY_SPACERS), "body_servo_pad": len(LEG_NAMES)}
    for name, n in counts.items():
        assert parts.PART_COUNTS[name] == n
    built = parts.build_all()
    for part in _body_parts():
        assert built[part.name] is part and part.material == "PETG" and part.print_class == "frame"


def test_body_solids_labels(solids):
    kinds = [kind for _, _, kind in solids]
    assert kinds.count("printed:body_bottom") == 1 and kinds.count("printed:body_top") == 1
    assert kinds.count("printed:body_spacer") == len(P.BODY_SPACERS)
    assert kinds.count("printed:body_servo_pad") == 6 and kinds.count("vendor:sts3215") == 6
    assert len({label for label, _, _ in solids}) == len(solids)
    assert body.body_solids(battery_x=None) is not None


def test_plates_at_the_yaw_stack():
    """The plates are flat sheets at the stack's heights: the bottom plate is the holder arm (z -11.85 ..
    -4.85) with the stack's spacer bosses under it (to boss_end), the top plate the holder plate
    (33.15 .. 37.15); its arm pad and the coxa servos' cradles (the leg redesign's Task 9) stand down from it
    only."""
    bottom = body_bottom.build().solid
    bb = bottom.bounding_box()
    assert (bb.min.Z, bb.max.Z) == pytest.approx((P.COXA_SERVO_Z + S.boss_end, Z_BOT_IN))
    below = bottom & Box(400, 400, 5, align=(Align.CENTER, Align.CENTER, Align.MAX)).moved(Location((0, 0, Z_BOT_OUT)))
    boss = math.pi * (P.PITCH_SPACER_D ** 2 - P.M3_CLEAR ** 2) / 4 * P.PITCH_AXIAL_GAP
    assert below.volume == pytest.approx(6 * boss, rel=1e-3)                   # only the six bosses
    bb = body_top.build().solid.bounding_box()
    low = min(Z_TOP_OUT - P.ARM_PAD_T, Z_TOP_IN + P.CRADLE_RIB_Z - P.CRADLE_RIB_L)     # the pad, the cradles' cheeks
    assert (bb.min.Z, bb.max.Z) == pytest.approx((low, Z_TOP_OUT))


def test_plates_one_piece_each():
    for part in (body_bottom.build(), body_top.build()):
        assert len(part.solid.solids()) == 1, part.name


# --- yaw joint at every hip ---

@pytest.mark.parametrize("leg_name", LEG_NAMES)
def test_top_plate_hub_slot_opens_outward(leg_name):
    """R19: plate_hole_d round the hip axis, slotted out along the leg's +x (against COXA_INSERT_DIR)
    to the plate's edge; MIN_WALL of plate beside it."""
    top = body_top.build().solid
    hip = body.hip_location(leg_name)
    z = (Z_TOP_IN + Z_TOP_OUT) / 2
    r = S.plate_hole_d / 2
    edge = max(t for t in (x * 0.5 for x in range(0, 200)) if t < P.COXA_LOOP_R[1]
               and body.plate_outline_contains(_at(hip, t, r + P.MIN_WALL, 0))
               and body.plate_outline_contains(_at(hip, t, -r - P.MIN_WALL, 0)))
    for t in (0.0, r - 0.3, r + 1.0, edge - 0.5):
        assert not top.is_inside(_at(hip, t, 0, z)), t
        for sy in (-1, 1):
            assert not top.is_inside(_at(hip, t, sy * (r - 0.3), z)), t
    for t in (3.0, edge - 0.5):                                                    # the prongs beside it
        for sy in (-1, 1):
            assert top.is_inside(_at(hip, t, sy * (r + P.MIN_WALL - 0.3), z)), t
    assert top.is_inside(_at(hip, -r - 0.3, 0, z))                              # closed behind the axis


@pytest.mark.parametrize("leg_name", LEG_NAMES)
def test_bottom_plate_holds_the_coxa_axle(leg_name):
    """The bottom plate keeps a closed M3_CLEAR axle hole on the hip axis through the stack's spacer boss
    (PITCH_SPACER_D, boss_end .. arm_out), which bears on the 623's inner race, and the axle's nut sits
    in a side-loaded NutSlot captured on both faces whose channel runs out to the plate's edge along
    the leg's +x, clear of the seated coxa servo (R21)."""
    assert body.coxa_axle_problems(leg_name) == []


def test_coxa_axle_screws_are_the_bottom_plates():
    """The bottom plate owns the six coxa axles (M3 x 10, grip 7.1 from the head on the clamped inner
    race to the nut seat) and their nuts; the head seat is the bracket's coxa_axle datum."""
    bottom = body_bottom.build()
    grip = S.nut_seat - S.axle_head
    assert grip == pytest.approx(7.1)
    assert bottom.screws.count(screw_length(grip)) >= 6 and screw_length(grip) == 10
    head = bracket_mod.build().datums["coxa_axle"].position
    assert head.Z == pytest.approx(P.COXA_SERVO_Z + S.axle_head)
    assert head.Z - P.M3_HEAD_H >= P.BODY_FLOOR - 1e-6


@pytest.mark.parametrize("shift", [-P.PITCH_ASSY_CLEAR / 2, P.PITCH_ASSY_CLEAR / 2])
@pytest.mark.parametrize("leg_name", LEG_NAMES)
def test_bracket_insertion_path_is_clear(leg_name, shift):
    """R19, R22, Task 8's contract with the real plates: at zero yaw the bracket slides along COXA_INSERT_DIR onto the
    body (both plates, the bottom one with its spacer boss, and the coxa STS3215 with its horn on, centre screw not yet
    in, its plugs on and leads laid and tied), anywhere in its axial play."""
    assert body.bracket_insertion_overlaps(leg_name, shift) == []


# --- coxa servo mount: supplied case screws, far-end pair on each face ---

@needs_servo_step
@pytest.mark.parametrize("leg_name", ["LF", "RR"])
def test_coxa_case_screws(leg_name, solids):
    """The supplied case screws, far-end pair on each face. Top pair through the top plate, counterbored
    flush with SERVO_SCREW_GRIP of plate under the heads. Bottom pair up through the bottom plate into
    the servo pad, which fills the back gap under the servo: heads counterbored up from the pad's
    underside with SERVO_SCREW_GRIP of pad above them, the plate clear for them below."""
    g = P.STS3215_GEOM
    servo = body.coxa_servo_location(leg_name)
    top, bottom = body_top.build().solid, body_bottom.build().solid
    pad = {label: s for label, s, _ in solids}[f"body_servo_pad_{leg_name}"]
    for x, y, z in femur_mod.case_screw_holes(g):
        is_top = z > -g.body[2] / 2
        out = 1.0 if is_top else -1.0
        plate = top if is_top else pad
        seat = z + out * P.SERVO_SCREW_GRIP
        face_out = S.plate_out if is_top else S.arm_in
        if not is_top:
            for zz in (S.arm_in + 0.2, (S.arm_in + S.arm_out) / 2, S.arm_out + 0.2):     # the head passes the plate
                assert not bottom.is_inside(_at(servo, x + P.M3_HEAD_D / 2 - 0.6, y, zz))
        assert not plate.is_inside(_at(servo, x, y, (seat + face_out) / 2))                # counterbore
        assert not plate.is_inside(_at(servo, x, y, face_out - out * 0.2))                 # open at the face
        r_under = (P.SERVO_SCREW_CLEAR + P.SERVO_SCREW_CBORE_D) / 4
        for depth in (0.2, P.SERVO_SCREW_GRIP - 0.2):                                     # print under the head
            assert plate.is_inside(_at(servo, x + r_under, y, z + out * depth)), (x, y, depth)
        assert not plate.is_inside(_at(servo, x, y, z + out * 1.0))                       # the screw's hole


# --- spacers ---

def test_spacer_bolts_line_up():
    """Each spacer column takes an M3 from above and one from below, each into a nut slot in the spacer,
    heads counterbored flush into the plates with MIN_WALL of plate under them (the top plate is
    thickened to BODY_TOP_SPACER_T over the walls); the plates have the holes. The heads on top stay out
    of every horn arm's sweep."""
    assert body.horn_arm_problems() == []
    spacer = body_spacer.build()
    wall = (P.PITCH_ARM_T - P.M3_NUT_DEPTH) / 2                       # the slot's face
    top_grip = P.BODY_TOP_SPACER_T - P.M3_HEAD_H + wall
    bottom_grip = (Z_BOT_IN - Z_BOT_OUT) - P.M3_HEAD_H + wall
    assert spacer.screws == [screw_length(top_grip), screw_length(bottom_grip)] * 2 == [8, 10] * 2
    assert P.BODY_TOP_SPACER_T - P.M3_HEAD_H >= P.MIN_WALL and (Z_BOT_IN - Z_BOT_OUT) - P.M3_HEAD_H >= P.MIN_WALL
    top, bottom = body_top.build().solid, body_bottom.build().solid
    for x, y in P.BODY_SPACERS:
        for c in body_spacer.columns():
            p = Vector(x + c, y, 0)
            assert not top.is_inside(Vector(p.X, p.Y, Z_TOP_OUT - P.BODY_TOP_SPACER_T + 0.5))      # the bolt's hole
            assert body.head_seat(top, p.X, p.Y, Z_TOP_OUT + 1.0) == pytest.approx(Z_TOP_OUT - P.M3_HEAD_H, abs=0.06)
            assert top.is_inside(Vector(p.X + P.M3_HEAD_D / 2 + 0.6, p.Y, Z_TOP_OUT - 0.5))
            assert not bottom.is_inside(Vector(p.X, p.Y, Z_BOT_IN - 0.5))
            assert not bottom.is_inside(Vector(p.X + P.M3_HEAD_D / 2, p.Y, Z_BOT_OUT + P.M3_HEAD_H - 0.2))
            assert bottom.is_inside(Vector(p.X + P.M3_HEAD_D / 2, p.Y, Z_BOT_OUT + P.M3_HEAD_H + 0.5))


def test_spacers_stand_between_the_plates(solids):
    """Each wall stands on the bottom plate and under the top plate's thickening over it."""
    top = body_top.build().solid
    for label, s, kind in solids:
        if kind == "printed:body_spacer":
            bb = s.bounding_box()
            assert (bb.min.Z, bb.max.Z) == pytest.approx((Z_BOT_IN, Z_TOP_OUT - P.BODY_TOP_SPACER_T)), label
    for x, y in P.BODY_SPACERS:
        for c in body_spacer.columns():                                  # the thickening sits on each column
            for dx in (-P.BODY_SPACER_BOSS[0] / 2 + 0.3, P.BODY_SPACER_BOSS[0] / 2 - 0.3):
                assert top.is_inside(Vector(x + c + dx, y, Z_TOP_OUT - P.BODY_TOP_SPACER_T + 0.3)), (x, y, c)
    assert body.body_solid_overlaps() == []                    # body parts only touch, never overlap


# --- the legs and the coxa lead ---

@pytest.mark.parametrize("stance", ["walk", "low", "tall"])
def test_legs_clear_body_over_the_coxa_range(stance, solids):
    """Whole legs (every link, and their bus-cable keep-outs) at the stance, coxa over COXA_RANGE_DEG (leg.coxa_sweep),
    against the body: nothing over COLLISION_VOL."""
    a = STANCES[stance].sim_angles_deg()
    coxa_link = {label for label, _ in leg.link_solids()["coxa"]}          # test_coxa_bracket_clears_body has them
    for leg_name in LEG_NAMES:
        hip = body.hip_location(leg_name)
        near = Box(500, 500, 300).moved(hip * Location((250 + P.COXA_SPINE_X - 20, 0, 0)))
        body_items = [(label, c) for label, s, _ in solids if (c := s & near) is not None and c.volume > 0]
        for coxa in leg.coxa_sweep():
            pose = (coxa, a[1], a[2])
            moving = [(label, s.moved(hip)) for label, s in leg.posed(pose) if label not in coxa_link]
            moving += [(k.name, s.moved(hip)) for k, s in zip(leg.keep_out_parts(), leg.keep_outs(pose))]
            for la, sa in moving:
                for lb, sb in body_items:
                    assert hits(sa, sb) <= P.COLLISION_VOL, (leg_name, coxa, la, lb)


def _keep_out(name):
    return next(k for k in body.keep_out_parts() if k.name == name)


def test_coxa_lead_keep_outs_per_hip():
    names = {k.name for k in body.keep_out_parts()}
    for n in LEG_NAMES:
        assert {f"{n}_coxa_plug_0", f"{n}_coxa_plug_1", f"{n}_coxa_lead", f"{n}_coxa_loop", f"{n}_body_lead"} <= names
    for k in body.keep_out_parts():
        assert k.mates in ((), (f"coxa_servo_{k.link}",)), k.name


def test_body_keep_outs_are_clear_of_the_body(solids):
    """Plugs touch only their own coxa servo; leads and loops touch nothing of the body."""
    for k in body.keep_out_parts():
        for label, s, _ in solids:
            if label in k.mates:
                continue
            assert hits(k.shape, s) <= P.COLLISION_VOL, (k.name, label)


@pytest.mark.parametrize("coxa", leg.coxa_sweep())
def test_bracket_clears_the_coxa_lead(coxa):
    """The moving bracket and STS3250 never cut the body-side plugs, leads or slack loop, and the
    coxa lead's exit off the spine (moving with the bracket) never meets the body."""
    for leg_name in LEG_NAMES:
        loc = body.hip_location(leg_name) * _yaw(coxa)
        moving = [p.moved(loc) for p in _leg_parts()]
        for k in body.keep_out_parts():
            if k.link != leg_name:
                continue
            for m in moving:
                assert hits(m, k.shape) <= P.COLLISION_VOL, (leg_name, k.name)
        exit_ = body.coxa_lead_exit().moved(loc)
        for label, s, _ in body.body_solids():
            assert hits(exit_, s) <= P.COLLISION_VOL, (leg_name, label)


def test_coxa_lead_reaches_the_loop_over_the_coxa_range():
    """The lead's exit off the spine (moving) overlaps the body-side loop at every coxa angle, so the loop joins the
    bracket's lead to the body's; the loop joins the body-side lead too."""
    assert body.coxa_lead_loop_problems() == []


@pytest.mark.parametrize("leg_name", ["LF", "RR"])
def test_coxa_lead_tie_closes_round_the_lead(leg_name):
    """The body-side tie: a slot pair through the bottom plate either side of the lead, past the servo's near end; the
    strap runs in a TIE_STRAP_RECESS channel in the plate's underside (flush, the idler arm passes 1.15 below), over the
    lead on the top face, where the band is free; the nut slot's channel keeps MIN_WALL off the slots."""
    assert body.coxa_lead_tie_problems(leg_name) == []


@pytest.mark.parametrize("leg_name", ["LF", "RM"])
def test_coxa_plugs_go_on_through_the_window(leg_name):
    """With the coxa servo seated, each plug goes on straight up its pins through the bottom plate's window from below,
    clear of the plate."""
    assert body.coxa_plug_overlaps(leg_name) == []


# --- battery bay ---

def test_battery_slides_out_the_back(solids):
    """A BATT_W x BATT_L x BATT_H pack on the bay floor, from the bay's front end, slides out along -x
    past the plates' rear edge without touching the bare body (Task 11's parts; Task 12's
    test_battery_slides_out checks the pack on its rail against everything); the top plate is cut away
    over it."""
    floor = Z_BOT_IN
    pack = Box(P.BATT_L, P.BATT_W, P.BATT_H, align=(Align.MAX, Align.CENTER, Align.MIN))
    pack = pack.moved(Location((P.BATT_BAY_FRONT_X - 0.1, 0, floor + 0.1)))
    assert pack.bounding_box().max.Z > Z_TOP_IN                                   # taller than the gap
    bare = [s for _, s, kind in solids if kind.startswith("printed:body_") or kind == "vendor:sts3215"]
    obstacles = bare + [k.shape for k in body.keep_out_parts()]
    travel = P.BATT_BAY_FRONT_X - P.BODY_REAR_X + 1.0
    for k in range(0, int(travel) + 1, 4):
        moved = pack.moved(Location((-k, 0, 0)))
        for s in obstacles:
            assert hits(moved, s) < 0.01, k


# --- print ---

def test_print_poses():
    """Both plates print on their flat top faces (z -4.85 and 37.15: everything else on them opens or
    stands upward in print), spacers on their flat +y face, servo pads on their underside."""
    for part, down, area in ((body_bottom.build(), (0, 0, 1), 20000), (body_top.build(), (0, 0, 1), 20000),
                             (body_spacer.build(), (0, 1, 0), 400), (body_servo_pad.build(), (0, 0, -1), 200)):
        pl = part.print_location
        d = (pl * Location(down)).position - pl.position
        assert tuple(d) == pytest.approx((0, 0, -1)), part.name
        assert first_layer_area(part) > area, part.name


# --- the leg redesign's Task 9 (spec s7.4, R48): the coxa STS3215's cradle ---

@needs_servo_step
def test_cradle_grips_every_coxa_servo():
    assert body_top.cradle_problems() == []
    assert all(len(body_top.cradle_ribs(n)) >= 2 for n in LEG_NAMES)   # opposed, on the housing's flat faces


@needs_servo_step
def test_cradle_keeps_the_body_checks():
    rows = {r.name: r for r in checks.body_checks() + checks.fit_checks()}
    assert rows[checks.CRADLE_ROW].hard
    assert all(r.ok for r in rows.values() if r.hard), [r.name for r in rows.values() if r.hard and not r.ok]


@pytest.mark.parametrize("leg_name", LEG_NAMES)
def test_cradle_ribs_from_the_plates_servo_frame(leg_name):
    """Two opposed ribs at each hip, on the coxa STS3215's flat faces either side (servo +-y) at CRADLE_RIB_X, placed
    from the frame the plate's pads and cuts at the hip take (body.coxa_servo_location): each plane SERVO_CLEAR off the
    STEP's measured housing face (ARM_PAN_HOUSING[1]), facing the servo, running up it (servo +z: the plate is lowered
    onto the servos) from its lead-in at the lower end, where the housing enters, to CRADLE_RIB_Z. Unskewed: they print
    upright (`test_cradle_prints_upright`)."""
    servo = body.coxa_servo_location(leg_name)
    s = Plane(servo)
    ribs = body_top.cradle_ribs(leg_name)
    sides = []
    for r in ribs:
        o = (servo.inverse() * Location(tuple(r.plane.origin))).position              # in the servo frame
        side = math.copysign(1.0, o.Y)
        assert (o.X, abs(o.Y), o.Z) == pytest.approx(
            (P.CRADLE_RIB_X, P.ARM_PAN_HOUSING[1] + P.SERVO_CLEAR, P.CRADLE_RIB_Z - P.CRADLE_RIB_L))
        assert tuple(r.plane.x_dir) == pytest.approx(tuple(s.z_dir))                   # up the servo, lead-in below
        assert tuple(r.plane.z_dir) == pytest.approx(tuple(s.y_dir * -side))           # toward the servo
        assert r.length == P.CRADLE_RIB_L and r.skew == 0.0 and leg_name in r.label
        sides.append(side)
    assert sorted(sides) == [-1.0, 1.0]


def test_cradle_fused_on_and_left_out_of_the_fits():
    """Each rib stands on its cheek (CRADLE_WALL behind its plane) and is fused on; without_ribs is the plate before
    that fuse, which body.body_solid_overlaps takes: the ribs stand into the coxa servos by design."""
    top, bare, extra = body_top.build().solid, body_top.without_ribs(), 0.0
    for n in LEG_NAMES:
        for r in body_top.cradle_ribs(n):
            rib, mid = crush_rib.solid(r), r.plane.origin + r.plane.x_dir * (r.length / 2)
            assert hits(top, rib) == pytest.approx(rib.volume, rel=1e-3)
            assert bare.is_inside(mid - r.plane.z_dir * (P.CRADLE_WALL - 0.3))               # the cheek behind it
            assert not bare.is_inside(mid + r.plane.z_dir * 0.3)                             # nothing but the rib
            extra += rib.volume - hits(bare, rib)
    assert extra > 0 and top.volume - bare.volume == pytest.approx(extra, rel=1e-3)


@needs_servo_step
def test_the_body_overlaps_leave_the_ribs_out():
    """The fused plate stands into a coxa servo by the ribs' designed crush, the plate less its ribs doesn't: so
    body.body_solid_overlaps (body parts only touch) takes without_ribs, and cradle_problems checks the ribs."""
    servo = vendor_parts.load("sts3215").solid.moved(body.coxa_servo_location("LF"))
    assert hits(body_top.without_ribs(), servo) < P.CLEAR_VOL < hits(body_top.build().solid, servo)


@pytest.mark.parametrize("leg_name", LEG_NAMES)
def test_cradle_inside_the_hip_collar(leg_name):
    """The cradle stays inside the coxa lead's slack loop (COXA_LOOP_R[0] of the hip axis), so inside the closed-box
    body's hip collar (r about 22): nothing of the top plate standing further down than the arm pad (ARM_PAD_T) within
    40 mm of the hip reaches past it."""
    hip = body.hip_location(leg_name)
    z_in = Z_TOP_OUT - P.ARM_PAD_T - 0.5
    near = Box(80, 80, 20, align=(Align.CENTER, Align.CENTER, Align.MAX)).moved(hip * Location((0, 0, z_in)))
    bb = (body_top.build().solid & near).moved(hip.inverse()).bounding_box()
    assert bb.min.Z == pytest.approx(Z_TOP_IN + P.CRADLE_RIB_Z - P.CRADLE_RIB_L)            # the cradle is there
    assert max(math.hypot(x, y) for x in (bb.min.X, bb.max.X) for y in (bb.min.Y, bb.max.Y)) < P.COXA_LOOP_R[0]


def test_cradle_prints_upright():
    """In the plate's print pose (on its top face) each rib runs straight down from its lead-in at the top: its flanks
    stand vertical, so it needs no skew (crush_rib.Rib.skew), and its lower end is a CRUSH_RIB_H ledge, a short bridge
    (G1: the arm base's ribs end so). The scan flags nothing on the plate."""
    top = body_top.build()
    pl, back = top.print_location, top.print_location.inverse()
    for n in LEG_NAMES:
        for r in body_top.cradle_ribs(n):
            down = (pl * Location(tuple(r.plane.x_dir))).position - pl.position
            assert tuple(down) == pytest.approx((0, 0, -1))
            flagged = overhangs(dataclasses.replace(top, solid=crush_rib.solid(r)), bridge=0.0)
            end = r.plane.origin + r.plane.x_dir * r.length
            assert len(flagged) == 1 and ((back * Location(flagged[0][1])).position - end).length < 1.0, flagged
    assert overhangs(top) == []


@needs_servo_step
def test_cradle_row(monkeypatch):
    row = checks.cradle_row()
    assert row.name == checks.CRADLE_ROW == "crush ribs: coxa STS3215 cradle (R48)" and row.hard and row.ok
    monkeypatch.setattr(body_top, "cradle_problems", lambda: ["LF cradle servo +y: 0.000 mm^3 in the servo"])
    row = checks.cradle_row()
    assert row.hard and not row.ok and "LF cradle servo +y" in row.value


def test_cradle_row_names_a_missing_step(monkeypatch):
    """The ribs are set against the STS3215 STEP's measured housing (body_top.cradle_ribs): without it, the datasheet
    box standing in, the row fails naming the file (as knee_rib_row does), before any rib is checked."""
    load = vendor_parts.load
    monkeypatch.setattr(vendor_parts, "load", lambda name: dataclasses.replace(load(name), from_step=False))
    monkeypatch.setattr(body_top, "cradle_problems", lambda: pytest.fail("the ribs were checked without the STEP"))
    row = checks.cradle_row()
    assert row.name == checks.CRADLE_ROW and row.hard and not row.ok
    assert "cad/vendor/STS3215_03a.step" in row.value and "servo +y" not in row.value
