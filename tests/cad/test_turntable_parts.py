"""Task 3 of the arm turntable (spec 5.3): the unit's fixed parts, the housing (arm_pan_housing) and the servo's carrier
(arm_pan_carrier), and cad.turntable's flange bolts, flange outline, window and lead route. The tests that need the
STS3215 STEP skip without it; the print checks don't. shapely isn't installed: the plan-view tests use the small
polygon helpers below."""
import math

import pytest
from build123d import Align, Box, Cylinder, GeomType, Location, Vector, Vertex
from OCP.BRepAdaptor import BRepAdaptor_Surface

from cad import arm, turntable, vendor_parts
from cad import params as P
from cad.fasteners import nut_wall_violations, screw_length
from cad.leg import _ribbon
from cad.part import first_layer_area, fits_bed, overhangs
from cad.parts import PART_COUNTS, build_all, crush_rib
from cad.paths import hits

needs_servo_step = pytest.mark.skipif(not vendor_parts.load("sts3215").from_step,
                                      reason="cad/vendor/STS3215_03a.step isn't here")

NAMES = ("arm_pan_housing", "arm_pan_carrier")


# --- plan-view helpers (torso xy) ---

def _edges(poly):
    return list(zip(poly, poly[1:] + poly[:1]))


def _inside(poly, pt) -> bool:
    """Even-odd ray cast: pt strictly inside the polygon (a point on its outline may go either way)."""
    x, y = pt
    inside = False
    for (x0, y0), (x1, y1) in _edges(poly):
        if (y0 > y) != (y1 > y) and x < x0 + (y - y0) * (x1 - x0) / (y1 - y0):
            inside = not inside
    return inside


def _seg_dist(p, a, b) -> float:
    (px, py), (ax, ay), (bx, by) = p, a, b
    dx, dy = bx - ax, by - ay
    t = max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / (dx * dx + dy * dy)))
    return math.hypot(px - ax - t * dx, py - ay - t * dy)


def _outline_dist(poly, p) -> float:
    return min(_seg_dist(p, a, b) for a, b in _edges(poly))


def _area(poly) -> float:
    return sum(x0 * y1 - x1 * y0 for (x0, y0), (x1, y1) in _edges(poly)) / 2


def _buffer_ring(poly, r, step=0.1):
    """Points on the outline of a convex polygon grown by r (shapely's buffer): each edge offset r outward, and the
    round corners between, at most `step` apart."""
    poly = poly if _area(poly) > 0 else poly[::-1]                       # anticlockwise: outward is right of travel
    out = []
    normals = []
    for (ax, ay), (bx, by) in _edges(poly):
        L = math.hypot(bx - ax, by - ay)
        normals.append(((by - ay) / L, -(bx - ax) / L))
    for i, ((ax, ay), (bx, by)) in enumerate(_edges(poly)):
        nx, ny = normals[i]
        n = max(2, int(math.hypot(bx - ax, by - ay) / step) + 1)
        out += [(ax + (bx - ax) * k / (n - 1) + r * nx, ay + (by - ay) * k / (n - 1) + r * ny) for k in range(n)]
        mx, my = normals[(i + 1) % len(poly)]                            # the round corner at b
        a0, a1 = math.atan2(ny, nx), math.atan2(my, mx)
        a1 += 2 * math.pi if a1 < a0 else 0.0
        m = max(2, int((a1 - a0) * r / step) + 1)
        out += [(bx + r * math.cos(a0 + (a1 - a0) * k / (m - 1)), by + r * math.sin(a0 + (a1 - a0) * k / (m - 1)))
                for k in range(m)]
    return out


def _wall_faces() -> tuple[float, float]:
    """(W2's side walls' inner face |y|, the nose's front wall's inner face x), from BODY_WALLS."""
    w2 = [w for w in P.BODY_WALLS if w[0] == "W2"]
    side = min(w[3] for w in w2 if w[2] - w[1] > w[4] - w[3])
    front = min(w[1] for w in w2 if w[4] - w[3] > w[2] - w[1])
    return side, front


def _torso(name):
    return build_all()[name].solid.moved(arm.pan_output())


def _servo_in(frame: Location):
    return vendor_parts.load("sts3215").solid.moved(frame)


# --- the parts ---

@pytest.mark.parametrize("name", NAMES)
def test_parts_print(name):
    p = build_all()[name]
    assert fits_bed(p) and not overhangs(p) and nut_wall_violations(p.solid, p.nut_pockets) == []
    assert first_layer_area(p) >= P.PRINT_FIRST_LAYER_MIN and p.nuts == len(p.nut_pockets)
    assert p.material == "PETG" and p.print_class == "link"


def test_part_registry():
    for name in NAMES:
        assert PART_COUNTS[name] == 1 and build_all()[name].name == name


def test_seats_press_the_outer_races():
    """Each seat's bore is the race's OD + FIT_PRESS (R6, fasteners.bearing_seat's): measured on the housing's
    cylindrical faces of that radius, which span each race from its bottom to its top (the lower one's to within
    FIT_PRESS / 2, where the cone above it meets the race's corner). Each race is stopped by a ledge on the gap's side
    and free the other way (it presses in from outside the pair), the ledge clear of the inner ring, which turns."""
    housing = _torso("arm_pan_housing")
    d, D, w = P.BEARING_6808
    r = (D + P.FIT_PRESS) / 2
    spans = []
    for f in housing.faces():
        if f.geom_type == GeomType.CYLINDER and abs(BRepAdaptor_Surface(f.wrapped).Cylinder().Radius() - r) < 1e-6:
            c = f.axis_of_rotation.position
            if abs(c.X - P.ARM_PAD_X) < 1e-6 and abs(c.Y) < 1e-6:
                bb = f.bounding_box()
                spans.append((bb.min.Z, bb.max.Z))
    inner, outer = turntable.bearing_rings()
    for i, (loc, toward_gap) in enumerate(zip(turntable.bearing_locations(), (1.0, -1.0))):
        z0 = loc.position.Z
        assert any(lo <= z0 + 1e-6 and hi >= z0 + w - P.FIT_PRESS / 2 - 1e-6 for lo, hi in spans), (i, spans)
        assert hits(outer.moved(loc), housing) < P.CLEAR_VOL                            # it sits in its seat
        step = Location((0, 0, toward_gap * P.TT_RUN_CLEAR / 2))
        assert hits(outer.moved(step * loc), housing) > P.CLEAR_VOL                     # the ledge stops it
        assert hits(outer.moved(Location((0, 0, -toward_gap * 2 * w)) * loc), housing) < P.CLEAR_VOL  # out it goes
        assert inner.moved(loc).distance_to(housing) >= P.TT_RUN_CLEAR - 1e-6           # the inner ring runs clear
    datums = build_all()["arm_pan_housing"].datums
    for key, loc in zip(("seat_lower", "seat_upper"), turntable.bearing_locations()):
        p = (arm.pan_output() * datums[key]).position
        assert (p.X, p.Y, p.Z) == pytest.approx(tuple(loc.position), abs=1e-9)


def test_unit_in_the_arm_keepout():
    for name in NAMES:
        bb = build_all()[name].solid.moved(arm.pan_output()).bounding_box()
        tol = 1e-9          # float noise (not a dimension): the flange's rear edge lies on the keep-out's
        assert P.ARM_PAD_X - P.ARM_KEEPOUT[0] / 2 - tol <= bb.min.X and bb.max.X <= P.ARM_PAD_X + P.ARM_KEEPOUT[0] / 2
        assert max(-bb.min.Y, bb.max.Y) <= P.ARM_KEEPOUT[1] / 2
        assert bb.min.Z >= P.BODY_FLOOR_TOP_Z and bb.max.Z <= P.TT_HUB_TOP_Z    # under the hub's top, over the floor


def test_flange_is_its_outline():
    """The housing's flange, TT_HOUSING_FLANGE_T on the pad's top face, fills flange_outline() (its plan extent)."""
    housing = _torso("arm_pan_housing")
    xs, ys = zip(*turntable.flange_outline())
    bb = housing.bounding_box()
    assert (bb.min.X, bb.max.X, bb.min.Y, bb.max.Y) == pytest.approx((min(xs), max(xs), min(ys), max(ys)), abs=1e-6)
    assert bb.min.Z == pytest.approx(P.BODY_TOP_Z, abs=1e-6)
    x, y = max(turntable.flange_outline(), key=lambda p: p[1])                     # a point on the flange's edge
    top = P.BODY_TOP_Z + P.TT_HOUSING_FLANGE_T
    assert housing.is_inside(Vector(x, y - 0.1, top - 0.1)) and not housing.is_inside(Vector(x, y - 0.1, top + 0.1))


@needs_servo_step
def test_servo_in_its_carrier():
    """SERVO_CLEAR all round the servo but at its far case screws' pads, which bear on the top's shoulders, and the
    crush ribs, which stand FIT_CRUSH into its flat sides; the pads' holes on the servo's far top case holes (R5)."""
    from cad.parts import arm_pan_carrier
    carrier = build_all()["arm_pan_carrier"]
    servo = _servo_in(carrier.datums["servo"])
    ribs = arm_pan_carrier.ribs()
    assert len(ribs) == 2 * len(P.TT_CARRIER_RIB_X)
    assert crush_rib.crush_problems(ribs, servo, carrier.solid) == []
    pads = arm_pan_carrier.screw_pads()
    bare = carrier.solid - pads
    for r in ribs:
        bare = bare - crush_rib.solid(r)
    assert bare.distance_to(servo) >= P.SERVO_CLEAR - 1e-6
    assert hits(pads, servo) < P.CLEAR_VOL and hits(pads, servo.moved(Location((0, 0, 0.05)))) > P.CLEAR_VOL
    for x, y, z in P.STS3215_GEOM.case_holes[2:4]:                                  # the far top pair
        on = carrier.datums["servo"]
        assert not carrier.solid.is_inside((on * Location((x, y, z + 1.0))).position)
        ring = P.SERVO_SCREW_CLEAR / 2 + 0.3
        assert carrier.solid.is_inside((on * Location((x + ring, y, z + 1.0))).position)
    for x, y, z in P.STS3215_GEOM.case_holes[0:2]:                                  # the near pair: no screws
        assert not carrier.solid.is_inside((carrier.datums["servo"] * Location((x, y, z + 1.0))).position)


@needs_servo_step
def test_the_top_strip_is_measured():
    """TT_SERVO_STRIP_HALF_W is the STEP's: its top cover's raised strip, sliced between the shoulders and the top."""
    servo = vendor_parts.load("sts3215").solid
    z = P.STS3215_GEOM.case_holes[0][2] / 2
    strip = servo & Box(20, 40, 0.2, align=(Align.MIN, Align.CENTER, Align.CENTER)).moved(Location((12, 0, z)))
    bb = strip.bounding_box()
    assert (bb.min.Y, bb.max.Y) == pytest.approx((-P.TT_SERVO_STRIP_HALF_W, P.TT_SERVO_STRIP_HALF_W), abs=1e-3)


def test_servo_datum_is_the_layout():
    carrier = build_all()["arm_pan_carrier"]
    got, want = arm.pan_output() * carrier.datums["servo"], turntable.servo_location()
    assert tuple(got.position) == pytest.approx(tuple(want.position), abs=1e-9)
    for v in ((1, 0, 0), (0, 1, 0), (0, 0, 1)):
        assert tuple((got * Location(v)).position) == pytest.approx(tuple((want * Location(v)).position), abs=1e-9)


def test_carrier_hangs_from_the_flange():
    """The carrier's lugs bear on the flange's underside, its two M3s (TT_CARRIER_SCREW, from below) on the housing's
    nut pockets; it stays out of the coupling's room by TT_RUN_CLEAR (R5), as the housing does."""
    housing, carrier = build_all()["arm_pan_housing"], build_all()["arm_pan_carrier"]
    h, c = _torso("arm_pan_housing"), _torso("arm_pan_carrier")
    assert hits(h, c) < P.CLEAR_VOL and hits(h, c.moved(Location((0, 0, 0.05)))) > P.CLEAR_VOL
    bolts = sorted((p.position.X, p.position.Y) for p in housing.nut_pockets)
    want = sorted(tuple((carrier.datums["servo"] * Location((P.TT_CARRIER_BOLT[0], s * P.TT_CARRIER_BOLT[1], 0)))
                        .position)[:2] for s in (1, -1))
    for b, a in zip(bolts, want):
        assert b == pytest.approx(a, abs=1e-9)
    for x, y in turntable.carrier_bolts():                         # each bolt's hole up through its lug
        z = (P.BODY_TOP_Z + c.bounding_box().min.Z) / 2
        assert not c.is_inside(Vector(x, y, z)) and c.is_inside(Vector(x + P.M3_CLEAR / 2 + 0.5, y, z))
    nut_face = P.BODY_TOP_Z + P.TT_HOUSING_FLANGE_T - P.M3_NUT_DEPTH
    lug = c.bounding_box().min.Z
    assert screw_length(nut_face - lug) == P.TT_CARRIER_SCREW and carrier.screws == [P.TT_CARRIER_SCREW] * 2
    assert carrier.nuts == 0 and housing.nuts == 2
    grip = P.TT_HOUSING_FLANGE_T - P.M3_HEAD_H + P.ARM_PAD_T - P.M3_NUT_DEPTH                     # R7: the precise grip
    assert housing.screws == [screw_length(grip)] * len(turntable.flange_bolts())
    room = turntable.coupling_room()
    keep = Cylinder(room.r + P.TT_RUN_CLEAR, room.z1 - room.z0 + P.TT_RUN_CLEAR,
                    align=(Align.CENTER, Align.CENTER, Align.MIN)).moved(
        Location((P.ARM_PAD_X, 0, room.z0 - P.TT_RUN_CLEAR)))
    assert hits(c, keep) < P.CLEAR_VOL and hits(h, keep) < P.CLEAR_VOL


# --- the window, the flange's bolts and the lead ---

def test_window_passes_the_servo():
    """Spec 5.3: the bare servo goes straight down through the window with SERVO_CLEAR all round."""
    win, foot = turntable.window(), turntable.servo_footprint()
    assert all(_inside(win, p) for p in _buffer_ring(foot, P.SERVO_CLEAR))
    for v in win:                                         # no corner of the window reaches into the grown footprint
        assert not _inside(foot, v) and _outline_dist(foot, v) >= P.SERVO_CLEAR


def test_window_is_the_carrier_with_slip():
    """The window holds the carrier's section through the pad FIT_SLIP clear (its corners, and the window's corners
    off it)."""
    win = turntable.window()
    c = _torso("arm_pan_carrier")
    zone = Box(200, 200, P.ARM_PAD_T, align=(Align.CENTER, Align.CENTER, Align.MIN)).moved(
        Location((P.ARM_PAD_X, 0, P.BODY_TOP_Z - P.ARM_PAD_T)))
    section = c & zone
    for v in section.vertices():
        assert _inside(win, (v.X, v.Y)) and _outline_dist(win, (v.X, v.Y)) >= P.FIT_SLIP - 1e-6
    for x, y in win:
        assert Vertex(x, y, P.BODY_TOP_Z - P.ARM_PAD_T / 2).distance_to(section) >= P.FIT_SLIP - 1e-6


def test_window_inside_the_pad():
    """The window lies inside the flange's outline (Task 6's pad round it), and leaves MIN_WALL or more of plate to W2's
    inner faces and the front wall's."""
    win, flange = turntable.window(), turntable.flange_outline()
    for v in win:
        assert _inside(flange, v) or _outline_dist(flange, v) < 1e-9
    side, front = _wall_faces()
    assert max(abs(y) for _, y in win) <= side - P.MIN_WALL
    assert max(x for x, _ in win) <= front - P.MIN_WALL
    for x, y in flange:
        assert P.ARM_PAD_X - P.ARM_KEEPOUT[0] / 2 <= x <= P.ARM_PAD_X + P.ARM_KEEPOUT[0] / 2
        assert abs(y) <= P.ARM_KEEPOUT[1] / 2


def test_flange_bolts_round_the_window():
    """At least four, each a pad nut's half-width and MIN_WALL outside the window, its pad nut inside W2 and the front
    wall, and a hex key (M3_HEAD_D + 2 across) clear of the housing from the head up."""
    bolts, win = turntable.flange_bolts(), turntable.window()
    assert len(bolts) >= 4 and bolts == [tuple(b) for b in P.TT_FLANGE_BOLTS]
    side, front = _wall_faces()
    corner = P.M3_NUT_AF / math.sqrt(3)
    h = _torso("arm_pan_housing")
    top = P.BODY_TOP_Z + P.TT_HOUSING_FLANGE_T
    for x, y in bolts:
        assert not _inside(win, (x, y)) and _outline_dist(win, (x, y)) >= P.MIN_WALL + P.M3_NUT_AF / 2 - 1e-9
        assert x + corner <= front and abs(y) + corner <= side
        assert _inside(turntable.flange_outline(), (x, y))
        key = Cylinder((P.M3_HEAD_D + 2) / 2, P.TT_HUB_TOP_Z - top,
                       align=(Align.CENTER, Align.CENTER, Align.MIN)).moved(Location((x, y, top)))
        assert hits(key, h) < P.CLEAR_VOL
        assert not h.is_inside(Vector(x, y, top - P.M3_HEAD_H / 2))                       # the head's counterbore
        assert not h.is_inside(Vector(x, y, P.BODY_TOP_Z + 0.5))                          # its hole
        assert h.is_inside(Vector(x + (P.M3_HEAD_D + P.FIT_SLIP) / 2 + 0.3, y, top - 0.5))


def test_lead_route_climbs_the_channel():
    """Each lead from its plug's bend (cad.arm._plug_exit, the new servo frame), under the servo to behind its far end,
    up the carrier's slot and out above the flange: clear of the housing, the carrier and the servo, rising
    TT_NOSE_CLEAR or more inside the window's edge (the plate)."""
    win = turntable.window()
    servo = _servo_in(turntable.servo_location())
    for port in (0, 1):
        route = turntable.lead_route(port)
        pts = [p for p, _ in route]
        assert pts[-1].Z > P.BODY_TOP_Z + P.TT_HOUSING_FLANGE_T
        assert _inside(win, (pts[0].X, pts[0].Y))
        x, y, _, z_run = arm._plug_exit(port)
        start = (turntable.servo_location() * Location((x + P.BUS_LEAD_BEND_R, y, z_run))).position
        assert tuple(pts[0]) == pytest.approx(tuple(start), abs=1e-9)
        assert all(h == (P.BUS_LEAD[1] / 2, P.BUS_LEAD[0] / 2, P.BUS_LEAD[1] / 2) for _, h in route)
        lead = _ribbon(route)
        for name in NAMES:
            assert hits(lead, _torso(name)) < P.CLEAR_VOL, name
        assert hits(lead, servo) < P.CLEAR_VOL
        (p, (hx, hy, _)), (q, _) = route[-2], route[-1]
        assert (p.X, p.Y) == pytest.approx((q.X, q.Y), abs=1e-12) and q.Z > p.Z           # straight up the slot
        for sx in (-1, 1):
            for sy in (-1, 1):
                c = (p.X + sx * hx, p.Y + sy * hy)
                assert _inside(win, c) and _outline_dist(win, c) >= P.TT_NOSE_CLEAR
