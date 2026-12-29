import dataclasses
import math

import pytest
from build123d import Align, Box, Cylinder, GeomType, Kind, Location, Plane, Vector, offset

from cad import body, body_walls, checks, leg, turntable
from cad import params as P
from cad import vendor_parts
from cad.fasteners import NutSlot, nut_wall_violations, screw_length
from cad.part import first_layer_area, fits_bed, overhangs
from cad.parts import body_bottom, body_servo_pad, body_top, crush_rib, fuse_panel
from cad.parts import coxa_bracket as bracket_mod
from cad.parts import femur as femur_mod
from cad.paths import hits
from cad.stances import STANCES
from hexapod.config import LEG_NAMES
from tests.cad.conftest import FRONT, W3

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
    """The bracket and STS3250 posed at each hip with this coxa angle vs the body's printed parts (the plates, the
    top one with its walls)."""
    body_parts = _printed(solids)
    for leg_name in LEG_NAMES:
        loc = body.hip_location(leg_name) * _yaw(coxa)
        for part in _leg_parts():
            moved = part.moved(loc)
            for label, s in body_parts:
                assert hits(moved, s) < 1.0, (leg_name, label)


def _in_poly(poly, pt) -> bool:
    """Even-odd ray cast (shapely isn't installed): pt strictly inside the polygon (on its outline, either way)."""
    x, y = pt
    inside = False
    for (x0, y0), (x1, y1) in zip(poly, poly[1:] + poly[:1]):
        if (y0 > y) != (y1 > y) and x < x0 + (y - y0) * (x1 - x0) / (y1 - y0):
            inside = not inside
    return inside


def _poly_dist(poly, pt) -> float:
    """The point's distance to the polygon's outline."""
    px, py = pt
    out = math.inf
    for (ax, ay), (bx, by) in zip(poly, poly[1:] + poly[:1]):
        dx, dy = bx - ax, by - ay
        t = max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / (dx * dx + dy * dy)))
        out = min(out, math.hypot(px - ax - t * dx, py - ay - t * dy))
    return out


def test_arm_pad_hole_pattern():
    """The pad's M3_CLEAR holes are the turntable unit's flange bolts (turntable.flange_bolts, from TT_FLANGE_BOLTS:
    the unit's layout carries through), through the pad round the window, at the front of the top plate."""
    top = body_top.build().solid
    z = Z_TOP_OUT - 1.0
    assert body_top.arm_holes() == turntable.flange_bolts() and len(body_top.arm_holes()) >= 4
    for x, y in body_top.arm_holes():
        c = Vector(x, y, z)
        for k in range(8):
            a = math.radians(45 * k)
            d = Vector(math.cos(a), math.sin(a), 0)
            assert not top.is_inside(c + d * (P.M3_CLEAR / 2 - 0.1)), (x, y)
            assert top.is_inside(c + d * (P.M3_CLEAR / 2 + 0.3)), (x, y)
    bb = top.bounding_box()
    xs = [x for x, _ in body_top.arm_holes()]
    assert min(xs) > max(body.hip_location(n).position.X for n in LEG_NAMES) - 30.0   # at the front
    assert max(xs) + P.M3_CLEAR / 2 + P.MIN_WALL <= bb.max.X + 1e-6


def test_pad_holds_the_unit():
    """The turntable spec 5.8: the window (turntable.window) through the pad where the carrier sits, no cable hole
    (ARM_PASS_D is gone); ARM_PAD_T's thickening under the flange's outline (turntable.flange_outline) less the window,
    clipped at the body's front face (the flange overhangs it, the plate doesn't), with a nut pocket from the
    underside under each flange bolt; the unit's fixed parts (assembly.arm_base_parts) meet the plate only where the
    flange sits on the pad's top face."""
    from cad import assembly
    top = body_top.build()
    feet = [b for b in body_walls.bolt_points() if b.kind == "foot"]
    assert not hasattr(P, "ARM_PASS_D")
    assert top.nuts == len(top.nut_pockets) == len(turntable.flange_bolts()) + len(P.DECK_POSTS) + len(feet)
    z_pad = Z_TOP_OUT - P.ARM_PAD_T
    pads = [loc.position for loc in top.nut_pockets if abs(loc.position.Z - z_pad) < 1e-6]
    assert sorted((round(p.X, 6), round(p.Y, 6)) for p in pads) == sorted(turntable.flange_bolts())
    s = top.solid
    assert not s.is_inside(Vector(P.ARM_PAD_X, 0.0, Z_TOP_OUT - 1.0))                  # the window
    win = turntable.window()
    grid = [(x, y) for x in range(50, 104, 6) for y in range(-24, 31, 6)
            if _in_poly(win, (x, y)) and _poly_dist(win, (x, y)) >= 0.5]
    assert len(grid) > 20
    for x, y in grid:                                                                 # through the pad and the plate
        assert not s.is_inside(Vector(x, y, z_pad + 0.5)) and not s.is_inside(Vector(x, y, Z_TOP_OUT - 0.5)), (x, y)
    for x, y in turntable.flange_bolts():                                             # the thickening round each bolt
        assert s.is_inside(Vector(x + (P.M3_NUT_AF / 2 + 1.0), y, z_pad + 0.5)), (x, y)
    assert s.bounding_box().max.X <= P.BODY_FRONT_X + 1e-6
    assert max(x for x, _ in turntable.flange_outline()) > P.BODY_FRONT_X               # the flange overhangs the front
    for p in assembly.arm_base_parts():
        assert hits(p.solid, s) < 1e-3, p.label


def test_nothing_above_the_arm_pad(solids):
    """Brief section 6: the area over the arm pad stays free. Nothing of the body, and no fastener head
    (each sits on the first plate material under it), enters the ARM_KEEPOUT box standing on the pad's
    top face. The arm's loads reach the bottom plate through the pad's walls (W2's nose sides): under the
    pad's footprint the bottom plate is whole and full thickness (no window, no thinning)."""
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


@pytest.mark.parametrize("leg_name", LEG_NAMES)
def test_plug_window_keeps_its_wall_to_the_plate_edge(leg_name):
    """Every coxa plug window is a closed hole in the bottom plate with BODY_PLUG_WINDOW_WALL of plate between it and
    the plates' edge, so the lobe holding the coxa idler axle joins the plate on both sides of it. (With the collar
    alone the corner hips' windows met the edge: LF's lobe hung on 1.2 mm.)"""
    assert body_bottom.plug_window_edge_wall(leg_name) >= P.BODY_PLUG_WINDOW_WALL - 1e-6


def _body_parts():
    return [body_bottom.build(), body_top.build(), body_servo_pad.build()]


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
    counts = {"body_bottom": 1, "body_top": 1, "body_servo_pad": len(LEG_NAMES)}
    for name, n in counts.items():
        assert parts.PART_COUNTS[name] == n
    assert "body_spacer" not in parts.PART_COUNTS                    # the walls replaced the spacers (Task 6)
    built = parts.build_all()
    for part in _body_parts():
        assert built[part.name] is part and part.material == P.BODY_MATERIAL and part.print_class == "frame"


def test_the_torso_prints_in_the_body_material_and_the_rest_keeps_its_own():
    """Every printed part of the torso takes BODY_MATERIAL (ASA), and the feet stay TPU. The legs take LEG_MATERIAL and
    the arm's own parts ARM_MATERIAL, both ASA too (the user, 2026-12-28), as the wrist camera's bracket already did
    (2026-12-07); the coupling's flexure discs stay PETG."""
    from cad import parts
    assert P.BODY_MATERIAL == "ASA"
    built = parts.build_all()
    assert set(P.BODY_PART_NAMES) <= set(built)
    arm_asa = {"wrist_cam_bracket", *(n for n in built if n.startswith("arm_pan_") and n != "arm_pan_disc")}
    assert len(arm_asa) == 8 and P.ARM_MATERIAL == "ASA"
    legs = {"coxa_bracket", "femur", "tibia", "tibia_shank", "belly_plate"}
    assert legs <= set(built) and P.LEG_MATERIAL == "ASA"
    for name, part in built.items():
        assert (part.material == "ASA") == (name in P.BODY_PART_NAMES or name in arm_asa | legs), name
    assert built["arm_pan_disc"].material == "PETG"
    assert built["foot_cap"].material == "TPU"


def test_body_solids_labels(solids):
    kinds = [kind for _, _, kind in solids]
    assert kinds.count("printed:body_bottom") == 1 and kinds.count("printed:body_top") == 1
    assert "printed:body_spacer" not in kinds
    assert kinds.count("printed:body_servo_pad") == 6 and kinds.count("vendor:sts3215") == 6
    assert len({label for label, _, _ in solids}) == len(solids)
    assert body.body_solids(battery_x=None) is not None


def test_plates_at_the_yaw_stack():
    """The plates are flat sheets at the stack's heights: the bottom plate is the holder arm (z -11.85 ..
    -4.85) with the stack's spacer bosses under it (to boss_end), the top plate the holder plate
    (33.15 .. 37.15); its arm pad thickens it downward, and its walls hang from it to the bottom plate's top face. Round
    each hip axis (within the lobe's collar, BODY_HIP_COLLAR_R) only the coxa servo's cradle (the leg redesign's Task
    9) stands down from it: its two cheeks' volume exactly, as only the bosses stand under the bottom plate."""
    bottom = body_bottom.build().solid
    bb = bottom.bounding_box()
    assert (bb.min.Z, bb.max.Z) == pytest.approx((P.COXA_SERVO_Z + S.boss_end, Z_BOT_IN))
    below = bottom & Box(400, 400, 5, align=(Align.CENTER, Align.CENTER, Align.MAX)).moved(Location((0, 0, Z_BOT_OUT)))
    boss = math.pi * (P.PITCH_SPACER_D ** 2 - P.M3_CLEAR ** 2) / 4 * P.PITCH_AXIAL_GAP
    assert below.volume == pytest.approx(6 * boss, rel=1e-3)                   # only the six bosses
    bb = body_top.build().solid.bounding_box()
    assert (bb.min.Z, bb.max.Z) == pytest.approx((Z_BOT_IN, Z_TOP_OUT))
    cheeks = 2 * P.CRADLE_CHEEK_W * P.CRADLE_WALL * (P.CRADLE_RIB_L - P.CRADLE_RIB_Z)   # a hip's two, under the plate
    collar = Cylinder(P.BODY_HIP_COLLAR_R, Z_TOP_IN - Z_BOT_IN, align=(Align.CENTER, Align.CENTER, Align.MAX))
    for n in LEG_NAMES:                                                          # the ribs aside (without_ribs)
        below = body_top.without_ribs() & collar.moved(body.hip_location(n) * Location((0, 0, Z_TOP_IN)))
        assert below.volume == pytest.approx(cheeks, rel=1e-3), n                 # only the cradle's cheeks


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
        for off, inside in ((-0.05, False), (0.05, True)):                                # snug (2026-12-29): its edge
            assert plate.is_inside(_at(servo, x + P.SERVO_SCREW_CLEAR / 2 + off, y,
                                       z + out * P.SERVO_SCREW_GRIP / 2)) == inside, (x, y, off)


# --- the walls (Task 6) ---

FACE = (P.PITCH_ARM_T - P.M3_NUT_DEPTH) / 2              # R24: a wall nut slot's face toward the bolt's head


def test_walls_join_the_plates(solids):
    """Spec section 2: the walls are the top plate's (printed with it): each wall's mid-length is solid 1 mm under the
    plate. Every foot boss reaches down to the bottom plate, and the deck posts' and spare bolts' bosses hang under the
    plate (BR20: each probed beside its bolt's hole). The body's parts only touch, never overlap."""
    top = body_top.build().solid
    for w in body_walls.walls():
        assert top.is_inside(Vector((w.x0 + w.x1) / 2, (w.y0 + w.y1) / 2, Z_TOP_IN - 1.0)), w
    for b in body_walls.bolt_points():
        z = Z_BOT_IN + 1.0 if b.kind == "foot" else Z_TOP_IN - 1.0
        assert top.is_inside(Vector(b.x + P.M3_CLEAR, b.y, z)), b
    assert body.body_solid_overlaps() == []


def test_middle_leads_and_battery_leads_pass_the_top_plate():
    """Spec section 4's openings: each middle leg's plug goes up through its riser's opening, and the battery leads'
    pass (BATT_LEAD_PASS at BATT_LEAD_PASS_XY) is cut through the plate inside the main box, MIN_WALL inside the W1s
    and between W3 and W2's jog."""
    assert body.deck_lead_problems("LM") == [] and body.deck_lead_problems("RM") == []
    top = body_top.build().solid
    (px, py), (cx, cy) = P.BATT_LEAD_PASS, P.BATT_LEAD_PASS_XY
    ws = body_walls.walls()
    w3 = next(w for w in ws if w.name == "W3")
    jog = next(w for w in ws if w.name == "W2" and not w.along_x)
    w1_left = min(w.y0 for w in ws if w.name == "W1" and w.y0 > 0)
    w1_right = max(w.y1 for w in ws if w.name == "W1" and w.y1 < 0)
    assert w3.x1 + P.MIN_WALL <= cx - px / 2 and cx + px / 2 <= jog.x0 - P.MIN_WALL
    assert w1_right + P.MIN_WALL <= cy - py / 2 and cy + py / 2 <= w1_left - P.MIN_WALL
    for fx in (0.05, 0.5, 0.95):
        for fy in (0.05, 0.5, 0.95):
            for z in (Z_TOP_IN + 0.2, Z_TOP_OUT - 0.2):
                assert not top.is_inside(Vector(cx + (fx - 0.5) * px, cy + (fy - 0.5) * py, z)), (fx, fy, z)


def test_wall_bolts_line_up():
    """Spec section 2: each foot bolt is an M3 up from below through a clearance hole in the bottom plate, its head
    counterbored flush (its seat M3_HEAD_H over the underside), into a NutSlot in its wall's foot boss on the same
    axis, the nut on R24's 2.1 mm face, the screw's end in the boss's hole. The screws are M3 x 10 on the bottom
    plate's line; the nuts are the top plate's."""
    top, bottom = body_top.build(), body_bottom.build()
    feet = [b for b in body_walls.bolt_points() if b.kind == "foot"]
    assert sorted(body_bottom.wall_bolt_holes()) == pytest.approx(sorted((b.x, b.y) for b in feet))
    grip = (Z_BOT_IN - Z_BOT_OUT) - P.M3_HEAD_H + FACE
    assert screw_length(grip) == 10 and bottom.screws[-len(feet):] == [10] * len(feet)
    tip = Z_BOT_OUT + P.M3_HEAD_H + screw_length(grip)
    for b in feet:
        assert not bottom.solid.is_inside(Vector(b.x, b.y, (Z_BOT_OUT + Z_BOT_IN) / 2)), b               # the hole
        seat = body.head_seat(bottom.solid, b.x, b.y, Z_BOT_OUT - 1.0, up=True)
        assert seat == pytest.approx(Z_BOT_OUT + P.M3_HEAD_H, abs=0.06), b                              # flush
        slot = body_top.wall_nut_slot(b)
        assert any(isinstance(p, NutSlot) and (p.position - slot.position).length < 1e-6
                   for p in top.nut_pockets), b
        assert (slot.position.X, slot.position.Y) == pytest.approx((b.x, b.y)), b
        assert tuple(slot.z_axis.direction) == pytest.approx((0, 0, -1)), b                       # to the head
        assert slot.position.Z - P.M3_NUT_DEPTH == pytest.approx(Z_BOT_IN + FACE), b              # the nut's seat
        assert not top.solid.is_inside(Vector(b.x, b.y, tip + 0.2)), b                            # room for its end


def test_top_plate_lowers_into_place(solids):
    """Review Focus 1, BR19 and BR25: the top plate, walls and all, goes down square (README Body step 6) over what
    is placed before it: from 45 mm up to home, 5 mm at a time, it meets none of the bottom plate, the coxa servos and
    their pads, the BNO085, the fuse, the battery rail and latch, or the body leads (each *_body_lead, and each
    *_deck_lead up to the top plate's top face) by CLEAR_VOL. The plugs go up through their openings
    (deck_lead_problems). Against each coxa servo the whole plate, its cradle's crush ribs on, by no more than those
    ribs' designed crush (crush_rib.designed_crush) and CLEAR_VOL at every height (R66): the ribs stand FIT_CRUSH into
    the housing's flat sides and slide down them by design. A rib moved (CRADLE_RIB_X, _Z) onto anything standing
    proud of those sides, the top cover or a tab, would stand further in at some height and fail here; one moved onto
    a chamfer or off the housing's end crushes less, which cradle_problems (seated) catches."""
    top = body_top.build().solid
    crush = {n: sum(crush_rib.designed_crush(r) for r in body_top.cradle_ribs(n)) for n in LEG_NAMES}
    placed = [(label, s) for label, s, _ in solids
              if label in ("body_bottom", "bno085", "fuse", "battery_rail", "battery_latch")
              or label.startswith(("coxa_servo_", "body_servo_pad_"))]
    below = Box(1000, 1000, 1000, align=(Align.CENTER, Align.CENTER, Align.MAX)).moved(Location((0, 0, Z_TOP_OUT)))
    placed += [(k.name, k.shape) for k in body.keep_out_parts() if k.name.endswith("_body_lead")]
    placed += [(k.name, k.shape & below) for k in body.component_keep_outs() if k.name.endswith("_deck_lead")]
    assert len(placed) == 5 + 4 * len(LEG_NAMES)
    for d in range(0, 50, 5):
        moved = top.moved(Location((0, 0, d)))
        for label, s in placed:
            allowed = crush[label.removeprefix("coxa_servo_")] if label.startswith("coxa_servo_") else 0.0
            assert hits(moved, s) < allowed + P.CLEAR_VOL, (d, label)


def test_wall_nut_channels_open_to_free_space():
    """Review Focus 2, BR21 and BR22: each wall nut's channel (foot, deck and spare slots) runs on past its boss's
    face into free space, so the nut slides in with the top plate on the bench: a box M3_NUT_AF wide and
    M3_NUT_DEPTH deep, continuing the channel 10 mm past the boss, meets nothing of body_top."""
    top = body_top.build().solid
    for boss in body_walls.bosses():
        p = boss.point
        slot = body_top.wall_nut_slot(p)
        d = slot.x_axis.direction
        reach = {(1, 0): boss.x1 - p.x, (-1, 0): p.x - boss.x0, (0, 1): boss.y1 - p.y,
                 (0, -1): p.y - boss.y0}[(round(d.X), round(d.Y))]
        box = Box(10.0, P.M3_NUT_AF, P.M3_NUT_DEPTH, align=(Align.MIN, Align.CENTER, Align.MIN))
        assert hits(box.moved(slot * Location((reach, 0, 0))), top) < P.CLEAR_VOL, boss


def test_wall_bolts_clear_of_the_idler_arms():
    """Review Focus 3: no foot bolt's head (and a mm round it) lies where a bracket's idler arm sweeps under the bottom
    plate, so each is reached and tightened last, with the legs on (README Body step 11)."""
    for x, y in body_bottom.wall_bolt_holes():
        for n in LEG_NAMES:
            assert not body.under_horn_arm((body.hip_location(n).inverse() * Location((x, y, 0))).position,
                                           P.M3_HEAD_D / 2 + 1.0), (x, y, n)


def test_top_plate_solid_over_w4():
    """Spec section 2: over W4 (the bay walls) and BODY_TOP_WEB round it the top plate stays whole: no window and no
    lead opening. Its only holes there are the spare bolts' and a hip's own (the corner and middle servos' top case
    screws)."""
    top = body_top.build().solid
    g = P.BODY_TOP_WEB
    for w in body_walls.walls():
        if w.name != "W4":
            continue
        zone = body.faces(body._rect(w.x0 - g, w.x1 + g, w.y0 - g, w.y1 + g).intersect(body_top._sheet()))
        probe = body.prism(zone, Z_TOP_IN + 0.5, Z_TOP_OUT - 0.5)
        for b in body_walls.bolt_points():
            if b.kind == "spare":
                probe -= bracket_mod._zcyl(P.M3_CLEAR / 2 + 0.05, Z_TOP_IN, Z_TOP_OUT, b.x, b.y)
        for n in LEG_NAMES:
            probe -= body_top._hip_cuts().moved(body.hip_location(n))
        missing = probe - top
        assert missing.volume < P.CLEAR_VOL, (w, missing.volume)


def test_spare_bolt_points_ready():
    """Approach B (spec section 2): BODY_SPARE_BOLTS points along each W4, each a clearance hole through the top plate
    into a NutSlot in a boss under it, walled as every slot is. They carry no nuts or screws: their slots are
    reserved_nut_slots, not nut_pockets."""
    top = body_top.build()
    slots = body_top.reserved_nut_slots()
    assert len(slots) == 2 * P.BODY_SPARE_BOLTS
    assert nut_wall_violations(top.solid, slots) == []
    for b in body_walls.bolt_points():
        if b.kind != "spare":
            continue
        assert not top.solid.is_inside(Vector(b.x, b.y, (Z_TOP_IN + Z_TOP_OUT) / 2)), b                  # the hole
        slot = body_top.wall_nut_slot(b)
        assert any((s.position - slot.position).length < 1e-6 for s in slots), b
        assert not any((p.position - slot.position).length < 1e-6 for p in top.nut_pockets), b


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
    stands upward in print, the top plate's walls up), servo pads on their underside."""
    for part, down, area in ((body_bottom.build(), (0, 0, 1), 20000), (body_top.build(), (0, 0, 1), 20000),
                             (body_servo_pad.build(), (0, 0, -1), 200)):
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
    STEP's measured housing face (STS3215_STEP_HALF_W), facing the servo, running up it (servo +z: the plate is lowered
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
            (P.CRADLE_RIB_X, P.STS3215_STEP_HALF_W + P.SERVO_CLEAR, P.CRADLE_RIB_Z - P.CRADLE_RIB_L))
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


def test_without_ribs_follows_a_rebuilt_plate():
    """R66: the closed box's window and wall searches rebuild the plate with build.cache_clear(), so without_ribs must
    give the rebuilt plate's solid before its ribs, never the old plate's."""
    old = body_top.build()
    old_bare = body_top.without_ribs()
    body_top.build.cache_clear()
    new = body_top.build()
    new_bare = body_top.without_ribs()
    assert new is not old and new_bare is not old_bare
    assert [(built is new, solid is new_bare) for built, solid in body_top._WITHOUT_RIBS] == [(True, True)]
    assert new.solid.volume - new_bare.volume == pytest.approx(old.solid.volume - old_bare.volume, rel=1e-6)
    assert new.solid.volume > new_bare.volume


def test_without_ribs_says_when_it_has_no_plate(monkeypatch):
    """A broken invariant (no rib-less solid kept for the current build()) raises a clear error, not a bare
    StopIteration."""
    body_top.build()
    monkeypatch.setattr(body_top, "_WITHOUT_RIBS", [])
    with pytest.raises(RuntimeError, match="no rib-less solid kept for the current build"):
        body_top.without_ribs()


@needs_servo_step
def test_the_body_overlaps_leave_the_ribs_out():
    """The fused plate stands into a coxa servo by the ribs' designed crush, the plate less its ribs doesn't: so
    body.body_solid_overlaps (body parts only touch) takes without_ribs, and cradle_problems checks the ribs."""
    servo = vendor_parts.load("sts3215").solid.moved(body.coxa_servo_location("LF"))
    assert hits(body_top.without_ribs(), servo) < P.CLEAR_VOL < hits(body_top.build().solid, servo)


@pytest.mark.parametrize("leg_name", LEG_NAMES)
def test_cradle_inside_the_hip_collar(leg_name):
    """The cradle stays inside COXA_LOOP_R[0] of the hip axis, clear of the coxa lead's loop, so inside the closed-box
    body's hip collar (BODY_HIP_COLLAR_R): of the top plate within the collar, what stands further down than the arm
    pad (ARM_PAD_T) is the cradle, and it reaches no further out than COXA_LOOP_R[0]."""
    hip = body.hip_location(leg_name)
    z_in = Z_TOP_OUT - P.ARM_PAD_T - 0.5
    near = Cylinder(P.BODY_HIP_COLLAR_R, z_in - Z_BOT_IN, align=(Align.CENTER, Align.CENTER, Align.MAX))
    bb = (body_top.build().solid & near.moved(hip * Location((0, 0, z_in)))).moved(hip.inverse()).bounding_box()
    assert bb.min.Z == pytest.approx(Z_TOP_IN + P.CRADLE_RIB_Z - P.CRADLE_RIB_L)            # the cradle is there
    assert max(math.hypot(x, y) for x in (bb.min.X, bb.max.X) for y in (bb.min.Y, bb.max.Y)) < P.COXA_LOOP_R[0]


@pytest.mark.parametrize("leg_name", LEG_NAMES)
def test_no_wall_where_a_cheek_stands(leg_name):
    """R66: the closed box's walls and their bosses stand clear of every cradle (24.2 mm from a hip axis at the nearest,
    the cheeks' outer corners at r 17.4), so the cheeks hang free from the plate, none doubling a wall."""
    hip = body.hip_location(leg_name).position
    for w in list(body_walls.walls()) + list(body_walls.bosses()):
        dx, dy = max(w.x0 - hip.X, 0.0, hip.X - w.x1), max(w.y0 - hip.Y, 0.0, hip.Y - w.y1)
        assert math.hypot(dx, dy) > P.BODY_HIP_COLLAR_R, w


def test_cradle_cheeks_hang_from_plate_material():
    """Task 9's minor, for the closed box's plate: each cheek's root stands on the plate's material, not under its hub
    slot, a window or an opening. The plate less its ribs is solid 0.5 mm above the underside over every corner of each
    cheek's top face (0.2 mm in from its edges)."""
    bare, zi = body_top.without_ribs(), body.top_z()[0]
    w = P.CRADLE_CHEEK_W / 2
    for n in LEG_NAMES:
        for r in body_top.cradle_ribs(n):
            up = zi - r.plane.origin.Z + 0.5                       # along the rib (up the servo), into the plate
            for y in (-w + 0.2, w - 0.2):
                for z in (-P.CRADLE_WALL + 0.2, -0.2):             # z: out of the cheek's face, behind the rib
                    assert bare.is_inside((r.plane.location * Location((up, y, z))).position), (r.label, y, z)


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


# --- slimmer hip lobes (Task 4; the fan came off 2026-12-04) ---

R_NOSE = P.COXA_SPINE_X - P.BODY_LEG_CLEAR


def test_outline_only_shrinks():
    old = body.outline_with(body._disc(R_NOSE))
    assert old.cut(body.plate_outline()).area > 4000                  # about 5 070 mm^2 trimmed
    extra = body.plate_outline().cut(old)
    assert extra is None or extra.area < 1e-3


def test_hip_lobe_is_the_collar_and_its_tabs():
    """No fan over the coxa lead's slack loop (the user's choice, 2026-12-04): each lobe is the collar, the tab
    round the lead's tie and the tab round the coxa plug window (BODY_PLUG_WINDOW_WALL, the user's call the same
    day), their inside corners rounded."""
    w0, w1, v0, v1 = body.plug_window_xy()
    m = P.BODY_PLUG_WINDOW_WALL
    window_tab = body._rect(w0 - m, w1 + m, v0 - m, v1 + m)
    core = body._one(body._disc(P.BODY_HIP_COLLAR_R).fuse(body.hip_tie_tab()).fuse(window_tab))
    nose = body.hip_nose()
    missing = core.cut(nose)
    assert missing is None or sum(f.area for f in body.faces(missing)) < 1e-3   # all of the collar and the tab
    assert nose.area - core.area < 20.0                                         # plus only the inside fillets


def test_tie_tab_holds_both_tie_slots_with_its_wall():
    bb = body.hip_tie_tab().bounding_box()
    w, h, off = P.FEMUR_TIE_SLOT
    x, y, m = P.COXA_LEAD_TIE_X, P.COXA_LEAD_Y, P.BODY_TIE_TAB_WALL
    assert (bb.min.X, bb.max.X) == pytest.approx((x - w / 2 - m, x + w / 2 + m))
    assert (bb.min.Y, bb.max.Y) == pytest.approx((y - off - h / 2 - m, y + off + h / 2 + m))


@pytest.mark.parametrize("leg_name", LEG_NAMES)
def test_coxa_loops_hang_free(leg_name):
    """The fan is gone: where it covered the loop ahead of the hip and on its +y side (leg frame, outside the
    collar and the tab), the plates aren't."""
    for x, y in ((30.0, 0.0), (35.0, 0.0), (26.0, 15.0)):
        assert not body.plate_outline_contains((body.hip_location(leg_name) * Location((x, y, 0))).position)


def test_plates_249_long_and_the_tie_tabs_set_their_width():
    """Without the fan the plates are narrower; the LR and RF tie tabs, pointing straight out sideways, set the width
    (246.5 mm, from 249)."""
    bb = body.plate_outline().bounding_box()
    tabs = max(abs(y) for n in LEG_NAMES for b in [body.hip_tie_tab().moved(body.hip_location(n)).bounding_box()]
               for y in (b.min.Y, b.max.Y))
    assert bb.size.X == pytest.approx(249.0)
    assert bb.size.Y == pytest.approx(2 * tabs) and bb.size.Y < 247.0


def test_lobe_corners_rounded():
    n, r = body.hip_nose(), P.BODY_LOBE_FILLET_R
    closed = offset(offset(n, r, kind=Kind.ARC), -r, kind=Kind.ARC)
    assert closed.area == pytest.approx(n.area, rel=0.005)


def test_plate_holes_keep_min_wall_to_the_edge():
    for part in (body_bottom.build(), body_top.build()):
        assert body.edge_wall_problems(part) == [], part.name


# --- the skins: thinning, hip cores, isogrid (Task 9) ---

def test_thin_is_not_the_windows(monkeypatch):
    """The brief's test, at the build's zones and with every zone windowed (as the search would try them)."""
    assert sum(f.area for f in body_bottom._thin()) > 1.5 * sum(f.area for f in body_bottom._windows())
    _all_zones(monkeypatch)
    assert sum(f.area for f in body_bottom._thin()) > 1.5 * sum(f.area for f in body_bottom._windows())


def test_floor_is_thinned_wherever_a_pocket_fits():
    """BR37 (v): the thinned floor has no minimum area, only a minimum width. Inside the rim and off the
    full-thickness zones, the webs and the XT60's opening, what stays full thickness is narrower than
    BODY_BOTTOM_THIN_MIN_W: none of it survives opening by half that (RF's lobe pocket, 382 mm^2, is thinned like
    LF's)."""
    out = list(offset(body.plate_outline(), amount=-P.BODY_BOTTOM_RIM, kind=Kind.ARC).faces())
    for k in body_bottom._solid_zones() + body_bottom._webs() + [body_bottom.xt60_opening()]:
        out = [piece for f in out for piece in body.faces(f.cut(k))]
    left = out
    for g in body_bottom._thin():
        left = [piece for f in left for piece in body.faces(f.cut(g))]
    assert all(body.opened(f, P.BODY_BOTTOM_THIN_MIN_W / 2 + 1e-3) == [] for f in left), [
        (round(f.area), f.center()) for f in left if body.opened(f, P.BODY_BOTTOM_THIN_MIN_W / 2 + 1e-3)]


def _material(solid, x, y, z) -> bool:
    return solid.is_inside(Vector(x, y, z))


def test_floor_is_thin_off_the_cores():
    """Spec section 4: the floor is BODY_BOTTOM_THIN, its underside stepped up, except round each hip's yaw stack
    features, under the wall bolts' and the rail's counterbores, under the IMU's nut pockets and over the fuse panel's
    lap, which stay full thickness. Each full-thickness probe stands 1.5 off its cut (inside the zone's margin)."""
    plate = body_bottom.build().solid
    z0, z1 = body.bottom_z()
    x, y = -75.0, 20.0                                   # the bay floor, between the isogrid's windows
    assert any(f.is_inside(Vector(x, y, 0)) for f in body_bottom._thin())
    assert not _material(plate, x, y, z0 + 1) and _material(plate, x, y, z1 - P.BODY_BOTTOM_THIN + 0.5)
    off = (P.M3_HEAD_D + P.FIT_SLIP) / 2 + 1.5           # past a counterbore's edge
    probes = {f"hip {n}": tuple(_at(body.hip_location(n), 20.0, P.M3_NUT_AF / 2 + 1.5, 0))[:2] for n in LEG_NAMES}
    for x, y in body_bottom.wall_bolt_holes():
        d = math.hypot(x, y)
        probes[f"wall bolt {x:g}, {y:g}"] = (x - off * x / d, y - off * y / d)        # toward the body's centre
    probes |= {f"rail slot {y:g}": (x0 - off, y) for x0, _, y in body_bottom.rail_slots()}
    probes |= {f"imu {x:g}": (x + off, y) for x, y in body_bottom.imu_holes()}
    probes["panel rim"] = (fuse_panel.outline().bounding_box().min.X + 2.0, P.COMPONENT_POS["fuse"][1])
    for name, (x, y) in probes.items():
        assert _material(plate, x, y, z0 + 0.5), name


def _corners(face) -> list[str]:
    """Where two straight edges of the face's outline meet at an angle (over 2 deg: polygon arcs meet at 1)."""
    edges = list(face.outer_wire().order_edges())
    return [f"{e @ 1}" for e, f in zip(edges, edges[1:] + edges[:1])
            if e.geom_type == GeomType.LINE and f.geom_type == GeomType.LINE
            and e.tangent_at(1).get_angle(f.tangent_at(0)) > 2.0]


def _all_zones(monkeypatch):
    """Every candidate zone windowed on both plates, as the stiffness check's search would try them."""
    monkeypatch.setattr(P, "BODY_TOP_WINDOW_ZONES", tuple(body.window_zones("body_top")))
    monkeypatch.setattr(P, "BODY_BOTTOM_WINDOW_ZONES", tuple(body.window_zones("body_bottom")))


def _round(windows):
    for f in windows:
        arcs = [e for e in f.edges() if e.geom_type == GeomType.CIRCLE]
        assert arcs and min(e.radius for e in arcs) >= P.BODY_WINDOW_FILLET_R - 1e-6, f.center()
        assert _corners(f) == [], f.center()


def test_windows_have_round_corners(monkeypatch):
    """BR5: every window's corners rounded to BODY_WINDOW_FILLET_R, after clipping too: no corner where two
    straight edges meet. The build's windows (none until the search keeps a zone), and every zone's as the search would
    try them."""
    _round(body_bottom._windows() + body_top._windows())
    _all_zones(monkeypatch)
    windows = body_bottom._windows() + body_top._windows()
    assert windows
    _round(windows)


def test_isogrid_windows_on_a_sample_region():
    """BR5's isogrid on a 100 x 60 rectangle: corners rounded, at least the rib between windows, all inside the
    region, pieces too narrow for the fillet or under _MIN_WINDOW dropped (a narrow strip is left whole)."""
    region = body._rect(0, 100, 0, 60)
    args = P.BODY_ISOGRID_PITCH, P.BODY_BOTTOM_RIM, P.BODY_WINDOW_FILLET_R
    windows = body.isogrid_windows(region, *args)
    assert len(windows) >= 2 and all(f.area >= body._MIN_WINDOW for f in windows)
    _round(windows)
    for f in windows:
        assert sum(g.area for g in body.faces(region.intersect(f))) == pytest.approx(f.area, rel=1e-6)
    for i, f in enumerate(windows):
        for g in windows[i + 1:]:
            assert f.distance_to(g) >= P.BODY_BOTTOM_RIM - 1e-6
    assert body.isogrid_windows(body._rect(0, 100, 0, 8), *args) == []     # 5 past the rib on y = 0: under 2 fillets


def test_opening_keeps_both_sides_of_a_neck():
    """BR37 (v): a piece whose opening splits it at a neck keeps both sides (build123d's offset raises alike for a
    split and for nothing left), each rounded; a piece too small for the opening leaves nothing."""
    r = P.BODY_WINDOW_FILLET_R
    necked = body._one(body._rect(0, 30, 0, 30).fuse(body._rect(30, 40, 13, 17)).fuse(body._rect(40, 70, 0, 30)))
    sides = body.opened(necked, r)
    assert len(sides) == 2 and all(f.area >= body._MIN_WINDOW for f in sides)
    assert sorted(round(f.center().X) for f in sides) == [15, 55]
    _round(sides)
    assert body.opened(body._rect(0, 5, 0, 30), r) == []
    holed = body._rect(0, 50, 0, 50).cut(body._rect(20, 30, 20, 30))
    assert len(body.opened(holed, r)) == 1 and len(body.opened(holed, r)[0].inner_wires()) == 1


def test_windows_keep_off_walls_fixings_and_w4(monkeypatch):
    """BR37: every zone windowed, no window within MIN_WALL of a wall's footprint, a bolt point's boss, the arm pad
    (the turntable unit's flange outline) or a lead opening (top), the floor's full-thickness zones, the rail's bolt
    lines or its two openings (bottom), or a hip's keep features (hip_keep, ungrown: BODY_HIP_MARGIN is that MIN_WALL);
    none within its plate's rim of the plate's edges (BODY_TOP_WEB, the bay's cut included, and BODY_BOTTOM_RIM); on
    the top plate none within BODY_TOP_WEB of W4 or of the turntable's window."""
    _all_zones(monkeypatch)
    walls = {w: body._rect(w.x0, w.x1, w.y0, w.y1) for w in body_walls.walls()}
    bosses = [body._rect(b.x0, b.x1, b.y0, b.y1) for b in body_walls.bosses()]
    top_keep = ([f for w, f in walls.items() if w.name != "W4"] + bosses
                + [body._polygon(turntable.flange_outline())] + body_top.lead_openings())
    bottom_keep = (list(walls.values()) + body_bottom._solid_zones() + body_bottom._rail_webs()
                   + [body_bottom.xt60_opening(), body_bottom.fuse_opening()])
    w4 = [f for w, f in walls.items() if w.name == "W4"] + [body._polygon(turntable.window())]
    for windows, keep, far, sheet, rim, leads in (
            (body_top._windows(), top_keep, w4, body_top._sheet(), P.BODY_TOP_WEB, False),
            (body_bottom._windows(), bottom_keep, [], body.plate_outline(), P.BODY_BOTTOM_RIM, True)):
        assert windows
        hips = [body.hip_keep(0.0, leads).moved(body.hip_location(n)) for n in LEG_NAMES]   # the features, ungrown
        for f in windows:
            assert min(f.distance_to(w) for w in sheet.wires()) >= rim - 1e-3, f.center()
            for k in keep:
                assert f.distance_to(k) >= P.MIN_WALL - 1e-3, (f.center(), k.center())
            for k in far:
                assert f.distance_to(k) >= P.BODY_TOP_WEB - 1e-3, (f.center(), k.center())
            for k in hips:
                assert f.distance_to(k) >= P.BODY_HIP_MARGIN - 1e-3, (f.center(), k.center())


def test_openings_kept():
    assert body.xt60_reach_hits(P.BATT_X_MIN) == [] and body.xt60_reach_hits(P.BATT_X_MAX) == []


# --- the walls trimmed by the stiffness check (Task 9c) ---

def _zone_areas() -> dict:
    return {p: {k: round(sum(f.area for f in v), 3) for k, v in body.window_zones(p).items()}
            for p in ("body_top", "body_bottom")}


def test_window_zones_find_their_walls_by_name(monkeypatch):
    """Task 9 (a)'s deferred minor: window_zones finds each wall by its name, not by its place in BODY_WALLS, and draws
    the main box's rear and nose on BODY_MAIN_BOX_REAR_X and BODY_MAIN_BOX_NOSE_X (W3's and the jog's rear faces, where
    they stay if the wall search cuts those walls). A row added (a new wall) or taken out (W3 and every piece of W2)
    leaves every zone where it was."""
    before = _zone_areas()
    assert before["body_top"]["main box"] > 0 and before["body_bottom"]["bay floor"] > 0
    added = P.BODY_WALLS + (("W8", -100.0, -97.0, -10.0, 10.0, False, True),)
    taken = tuple(r for r in P.BODY_WALLS if r[0] not in ("W2", "W3"))
    for rows in (added, taken):
        monkeypatch.setattr(P, "BODY_WALLS", rows)
        assert _zone_areas() == before, rows


def test_cut_segments_leave_the_plates_and_the_bom(cut_walls):
    """Task 9c: W3 and W2's front wall cut. W3's own foot bolt leaves the bottom plate (no hole), the top plate's nut
    slots and the BOM (an M3 x 10 and a nut fewer). The front wall's middle bolt holds the arm pad, so it stays as a
    post: a column from plate to plate round its bolt, its nut walled in its slot. Nothing of the walls meets a part,
    a keep-out or the XT60's reach, and the top plate still prints without supports."""
    cut_walls()
    n_screws, n_nuts = len(body_bottom.build().screws), body_top.build().nuts
    cut_walls(W3, FRONT)
    top, bottom = body_top.build(), body_bottom.build()
    holes = body_bottom.wall_bolt_holes()
    assert (-6.0, 32.0) not in holes and (112.0, 0.0) in holes
    assert len(bottom.screws) == n_screws - 1 and top.nuts == len(top.nut_pockets) == n_nuts - 1
    assert not any((p.position.X, p.position.Y) == pytest.approx((-6.0, 32.0)) for p in top.nut_pockets)
    assert bottom.solid.is_inside(Vector(-6.0, 32.0, Z_BOT_IN - 1.0))                     # no hole
    post = body_top.wall_nut_slot(next(b for b in body_walls.bolt_points() if b.post))
    assert any((p.position - post.position).length < 1e-6 for p in top.nut_pockets)
    assert nut_wall_violations(top.solid, [post]) == []
    for z in (Z_BOT_IN + 1.0, (Z_BOT_IN + Z_TOP_IN) / 2, Z_TOP_IN - 1.0):                # the post, plate to plate
        assert top.solid.is_inside(Vector(112.0 + P.M3_CLEAR, 0.0, z)), z
    assert body_walls.layout_problems() == []
    assert overhangs(top) == []
