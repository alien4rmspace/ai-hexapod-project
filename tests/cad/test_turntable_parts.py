"""Task 3 of the arm turntable (spec 5.3): the unit's fixed parts, the housing (arm_pan_housing) and the servo's carrier
(arm_pan_carrier), and cad.turntable's flange bolts, flange outline, window and lead route. Task 4a (spec 5.4, R8):
the turning hub (arm_pan_hub) and its clamp ring (arm_pan_clamp), cad.turntable's hub bolts, and the running clearance
of the two against the fixed parts. Task 4b (spec 5.5, R9, R18): the coupling (arm_pan_disc x2, arm_pan_spacer,
arm_pan_horn_adapter and the A-nut keeper arm_pan_nut_keeper), its sizes against cad.pan_coupling's, its hardware, the
running clearance of everything that turns, and the coupling's assembly order (cad.pan_coupling) probed step by step.
The tests that need the STS3215 STEP skip without it; the print checks don't. shapely isn't installed: the plan-view
tests use the small polygon helpers below."""
import math

import pytest
from build123d import Align, Box, Cylinder, Edge, GeomType, Location, Vector, Vertex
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
TURNING = ("arm_pan_hub", "arm_pan_clamp")
COUPLING = ("arm_pan_disc", "arm_pan_spacer", "arm_pan_horn_adapter", "arm_pan_nut_keeper")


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
    assert p.material == P.ARM_MATERIAL == "ASA" and p.print_class == "link"


def test_part_registry():
    for name in NAMES + TURNING + COUPLING:
        assert PART_COUNTS[name] == (2 if name == "arm_pan_disc" else 1) and build_all()[name].name == name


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


def test_lower_seat_has_a_bed_lead_in():
    """The final review's F3: the lower seat's bore opens on the flange's underside, the bed face, where the first
    layer flares, and the lower race is started there and pushed up to its seat. Its mouth has a TT_BED_CHAMFER 45 deg
    lead-in, the hub's bed-edge precedent: TT_BED_CHAMFER wider at the bed, back to the press fit's bore
    TT_BED_CHAMFER up (probed round the axis, away from the throat behind it). The lead-in leaves MIN_WALL or more to
    the flange's six bolt holes, the carrier's two and their nut pockets."""
    from cad.fasteners import nut_pocket
    h = _torso("arm_pan_housing")
    r, c, z0 = (P.BEARING_6808[1] + P.FIT_PRESS) / 2, P.TT_BED_CHAMFER, P.BODY_TOP_Z
    eps = 0.05
    for deg in (0.0, 45.0, 90.0, -90.0, -45.0):           # the throat lies behind the axis (the servo's far end)
        u = (math.cos(math.radians(deg)), math.sin(math.radians(deg)))

        def at(rr, z):
            return Vector(P.ARM_PAD_X + rr * u[0], rr * u[1], z)
        for t in (0.1, c / 2, c - 0.1):                     # the 45 deg cone: r + c - t at height t
            assert not h.is_inside(at(r + c - t - eps, z0 + t)) and h.is_inside(at(r + c - t + eps, z0 + t)), (deg, t)
        assert not h.is_inside(at(r - eps, z0 + c + 0.1)) and h.is_inside(at(r + eps, z0 + c + 0.1))  # the press fit
    cones = [f for f in h.faces() if f.geom_type == GeomType.CONE and f.bounding_box().max.Z < z0 + c + 1e-6]
    assert cones, "no lead-in at the lower seat's mouth"
    holes = [Cylinder(P.M3_CLEAR / 2, P.TT_HOUSING_FLANGE_T, align=(Align.CENTER, Align.CENTER, Align.MIN)).moved(
        Location((x, y, z0))) for x, y in list(turntable.flange_bolts()) + list(turntable.carrier_bolts())]
    pockets = [nut_pocket().moved(arm.pan_output() * loc) for loc in build_all()["arm_pan_housing"].nut_pockets]
    assert min(f.distance_to(s) for f in cones for s in holes + pockets) >= P.MIN_WALL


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
        for off, inside in ((-0.05, False), (0.05, True)):                          # snug (2026-12-29): the hole's edge
            ring = P.SERVO_SCREW_CLEAR / 2 + off
            assert carrier.solid.is_inside((on * Location((x + ring, y, z + 1.0))).position) == inside
    for x, y, z in P.STS3215_GEOM.case_holes[0:2]:                                  # the near pair: no screws
        assert not carrier.solid.is_inside((carrier.datums["servo"] * Location((x, y, z + 1.0))).position)


@needs_servo_step
def test_carrier_fit_problems():
    """The final review's F2: arm_pan_carrier.fit_problems, which the build's TT_CARRIER_ROW reads, finds nothing on
    the seated servo (what test_servo_in_its_carrier probes), and finds the ribs, the SERVO_CLEAR gap and the pads once
    the servo sits off its seat: 0.3 toward the +y wall, or 0.3 down, off the pads."""
    from cad.parts import arm_pan_carrier
    assert arm_pan_carrier.fit_problems() == []
    assert arm_pan_carrier.servo_gap() >= P.SERVO_CLEAR - 1e-6
    on = build_all()["arm_pan_carrier"].datums["servo"]
    side = arm_pan_carrier.fit_problems(on * Location((0.0, 0.3, 0.0)))
    assert any("+y" in p for p in side) and any("-y" in p for p in side) and any("SERVO_CLEAR" in p for p in side)
    low = arm_pan_carrier.fit_problems(on * Location((0.0, 0.0, -0.3)))
    assert any("pads" in p for p in low)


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


# --- the turning parts (Task 4a: the hub and its clamp ring; R8) ---

def _radial_span(solid, z: float) -> tuple[float, float]:
    """(least, most) radius from the pan axis of the solid's material at arm z (a thin slice's)."""
    cut = solid & Box(100, 100, 0.01, align=(Align.CENTER, Align.CENTER, Align.CENTER)).moved(Location((0, 0, z)))
    bb = cut.bounding_box()
    return cut.distance_to(Edge.make_line((0, 0, z - 1), (0, 0, z + 1))), max(-bb.min.X, bb.max.X, -bb.min.Y, bb.max.Y)


def _arm_z(torso_z: float) -> float:
    return torso_z - arm.pan_output().position.Z


def _seat_spans(solid, r: float) -> list[tuple[float, float]]:
    """(z0, z1) of each cylindrical face of radius r on the pan axis (torso)."""
    spans = []
    for f in solid.faces():
        if f.geom_type == GeomType.CYLINDER and abs(BRepAdaptor_Surface(f.wrapped).Cylinder().Radius() - r) < 1e-6:
            c = f.axis_of_rotation.position
            if abs(c.X - P.ARM_PAD_X) < 1e-6 and abs(c.Y) < 1e-6:
                bb = f.bounding_box()
                spans.append((bb.min.Z, bb.max.Z))
    return spans


@pytest.mark.parametrize("name", TURNING + COUPLING)
def test_turning_parts_print(name):
    """As test_parts_print, with the hub's and the ring's named exceptions (their docstrings say why): the hub's
    shoulder's race face, which faces down in its print pose; the clamp ring's foot, and its top face, under MIN_WALL
    wide (R17: the 45 deg step from the 43 mm foot reaches only TT_CLAMP_D under the top). The coupling's parts have
    no overhang (the spacer's and the adapter's flat bridges are under the teardrop size)."""
    p = build_all()[name]
    assert fits_bed(p) and nut_wall_violations(p.solid, p.nut_pockets) == []
    assert first_layer_area(p) >= P.PRINT_FIRST_LAYER_MIN and p.nuts == len(p.nut_pockets)
    assert p.print_class == "link"
    assert p.material == ("PETG" if name == "arm_pan_disc" else P.ARM_MATERIAL)    # ASA discs push too hard (the disc's)
    bad = overhangs(p)
    axis = (p.print_location * Location((0, 0, 0))).position          # the pan axis in the print pose
    if name == "arm_pan_hub":
        assert len(bad) == 1, bad                                      # the race face, and nothing else
        _, (x, y, z) = bad[0]
        assert z == pytest.approx(P.TT_HUB_TOP_Z - P.TT_BEARING_Z[0], abs=0.1)
        assert P.TT_HUB_SEAT_D / 2 - 0.1 <= math.hypot(x - axis.X, y - axis.Y) <= P.TT_RACE_FACE_D / 2 + 0.1
        r0, r1 = _radial_span(p.solid, _arm_z((P.TT_BEARING_Z[0] + P.TT_BEARING_Z[1]) / 2))   # the tube's wall
        assert r1 - r0 == pytest.approx(P.MIN_WALL, abs=1e-6)
    elif name in COUPLING:
        assert bad == []
    else:
        assert bad == []
        z_step = P.TT_BEARING_Z[1] + P.BEARING_6808[2] + P.TT_RUN_CLEAR            # where the 45 deg step starts
        z_top = P.TT_HUB_TOP_Z - P.TT_CLAMP_GAP
        foot = _radial_span(p.solid, _arm_z(z_step - P.TT_RUN_CLEAR / 2))
        wide = _radial_span(p.solid, _arm_z(z_top - 0.15))                           # under the ribs' roots
        assert foot[1] - foot[0] == pytest.approx((P.TT_RACE_FACE_D - P.TT_CLAMP_BORE_D) / 2, abs=1e-6)  # exception 1
        assert wide[1] == pytest.approx(P.TT_RACE_FACE_D / 2 + (z_top - 0.15 + 0.005 - z_step), abs=1e-6)  # on the
        # step, at the 0.01 slice's top
        assert P.TT_CLAMP_D / 2 == pytest.approx(P.TT_RACE_FACE_D / 2 + z_top - z_step)    # the step's top, the most
        assert (P.TT_CLAMP_D - P.TT_CLAMP_BORE_D) / 2 == pytest.approx(2.85)       # exception 2: 0.15 under MIN_WALL


def test_hub_seats_and_top():
    """The hub's seats (TT_HUB_SEAT_D, the races' bore: R14's light press) span both inner races, the lower one on its
    shoulder, and only them: the tube between is relieved TT_HUB_RELIEF; its top face at TT_HUB_TOP_Z, the shoulder's
    underside at TT_HUB_BOTTOM_Z; the hub's bolts through the web (R10) with their heads' room under it in the bore; the
    web's A' NutSlots on the coupling's A axes, on the web's underside (R15); the bore leaves the coupling its room
    under the web's bosses."""
    hub, built = _torso("arm_pan_hub"), build_all()["arm_pan_hub"]
    d, _, w = P.BEARING_6808
    assert P.TT_HUB_SEAT_D == d
    spans = _seat_spans(hub, P.TT_HUB_SEAT_D / 2)
    inner, _ = turntable.bearing_rings()
    seats = [(loc.position.Z, loc.position.Z + w) for loc in turntable.bearing_locations()]
    for (z0, z1), loc in zip(seats, turntable.bearing_locations()):
        assert any(lo <= z0 + 1e-6 and hi >= z1 - 1e-6 for lo, hi in spans), spans
        assert hits(inner.moved(loc), hub) < P.CLEAR_VOL
    for lo, hi in spans:          # the press runs over each seat's width (the upper one's on up to the top's lead-in)
        assert any(z0 - 1e-6 <= lo and (hi <= z1 + 1e-6 or z0 == seats[1][0]) for z0, z1 in seats), (lo, hi)
    gap_z = (seats[0][1] + seats[1][0]) / 2
    assert not hub.is_inside(Vector(P.ARM_PAD_X + P.TT_HUB_SEAT_D / 2 - P.TT_HUB_RELIEF / 2, 0, gap_z))   # relieved
    assert hub.is_inside(Vector(P.ARM_PAD_X + P.TT_HUB_SEAT_D / 2 - P.TT_HUB_RELIEF - 0.05, 0, gap_z))
    lower = turntable.bearing_locations()[0]
    assert hits(inner.moved(Location((0, 0, -0.05)) * lower), hub) > P.CLEAR_VOL         # it sits on the shoulder
    bb = hub.bounding_box()
    assert (bb.min.Z, bb.max.Z) == pytest.approx((P.TT_HUB_BOTTOM_Z, P.TT_HUB_TOP_Z), abs=1e-6)
    assert max(-bb.min.X + P.ARM_PAD_X, bb.max.X - P.ARM_PAD_X) == pytest.approx(P.TT_RACE_FACE_D / 2, abs=1e-6)

    bolts = turntable.hub_bolts()
    assert len(bolts) == len(P.TT_HUB_BOLT_DEG) == 3
    web = P.TT_HUB_TOP_Z - P.TT_CLAMP_T
    for (x, y), a in zip(bolts, P.TT_HUB_BOLT_DEG):
        assert (x, y) == pytest.approx((P.TT_BORE_BOLT_R * math.cos(math.radians(a)),
                                        P.TT_BORE_BOLT_R * math.sin(math.radians(a))), abs=1e-9)
        X = P.ARM_PAD_X + x
        assert not hub.is_inside(Vector(X, y, web + P.TT_CLAMP_T / 2))                       # its hole
        assert hub.is_inside(Vector(X + P.M3_CLEAR / 2 + 0.3, y, web + P.TT_CLAMP_T / 2))
        head = Cylinder((P.M3_HEAD_D + P.FIT_SLIP) / 2, P.M3_HEAD_H,
                        align=(Align.CENTER, Align.CENTER, Align.MAX)).moved(Location((X, y, web)))
        assert hits(head, hub) < P.CLEAR_VOL                                               # its head's room
    assert built.screws == [screw_length(P.TT_CLAMP_T + P.TT_FLANGE_T - P.M3_NUT_DEPTH)] * 3 == [10] * 3

    slots = built.nut_pockets
    assert len(slots) == built.nuts == 2
    for slot, a in zip(slots, (P.TT_COUPLING_DEG, P.TT_COUPLING_DEG + 180)):
        R = P.TT_DISCS[0]
        assert (slot.position.X, slot.position.Y) == pytest.approx(
            (R * math.cos(math.radians(a)), R * math.sin(math.radians(a))), abs=1e-9)
        assert slot.position.Z + arm.pan_output().position.Z == pytest.approx(web)          # under the web (R15)
        x, y = P.ARM_PAD_X + slot.position.X, slot.position.Y
        pad = P.TT_WEB_BOSS_Z - P.TT_DISC_BOSS_H
        assert hub.is_inside(Vector(x + P.M3_CLEAR / 2 + 0.3, y, pad + 0.1))              # the pad
        assert not hub.is_inside(Vector(x + P.TT_DISC_BOSS_D / 2 + 0.1, y, pad + 0.1))
        assert not hub.is_inside(Vector(x, y, pad + 0.1))                                  # the A' screw's hole

    room = turntable.coupling_room()
    assert P.TT_HUB_BORE_D / 2 >= room.r
    bore = Cylinder(P.TT_HUB_BORE_D / 2, P.TT_WEB_BOSS_Z - P.TT_DISC_BOSS_H - room.z0,
                    align=(Align.CENTER, Align.CENTER, Align.MIN)).moved(Location((P.ARM_PAD_X, 0, room.z0)))
    assert hits(bore, hub) < P.CLEAR_VOL                                    # nothing in the bore under the pads


def test_hub_goes_in_from_below():
    """R8: above its shoulder nothing of the hub reaches past the inner races' bore, so it passes up through both
    bearings; the shoulder does, under the lower race. The clamp ring sits on the upper inner race (and not in it),
    slides over the hub, and its ribs stand FIT_CRUSH proud of the hub's top (R13)."""
    hub, ring = _torso("arm_pan_hub"), _torso("arm_pan_clamp")
    d, _, w = P.BEARING_6808
    h = P.TT_HUB_TOP_Z + 1.0 - P.TT_BEARING_Z[0]
    past = (Cylinder(d, h, align=(Align.CENTER, Align.CENTER, Align.MIN))
            - Cylinder(d / 2, h, align=(Align.CENTER, Align.CENTER, Align.MIN))).moved(
        Location((P.ARM_PAD_X, 0, P.TT_BEARING_Z[0])))
    assert hits(hub, past) < P.CLEAR_VOL
    r = (d / 2 + P.TT_RACE_FACE_D / 2) / 2
    assert hub.is_inside(Vector(P.ARM_PAD_X + r, 0, P.TT_BEARING_Z[0] - P.TT_HUB_LIP_T / 2))
    assert P.TT_HUB_BOTTOM_Z == pytest.approx(P.TT_BEARING_Z[0] - P.TT_HUB_LIP_T)
    inner, _ = turntable.bearing_rings()
    upper = turntable.bearing_locations()[1]
    assert hits(ring, inner.moved(upper)) < P.CLEAR_VOL
    assert hits(ring, inner.moved(Location((0, 0, 0.05)) * upper)) > P.CLEAR_VOL          # it bears on the race
    bb = ring.bounding_box()
    assert bb.min.Z == pytest.approx(upper.position.Z + w, abs=1e-6)
    assert bb.max.Z == pytest.approx(P.TT_HUB_TOP_Z + P.FIT_CRUSH, abs=1e-6)
    assert P.TT_HUB_TOP_Z - P.TT_CLAMP_T == pytest.approx(upper.position.Z + w)
    assert ring.distance_to(hub) == pytest.approx(P.FIT_SLIP / 2, abs=1e-6)               # it slides over the hub


def test_ring_ribs_are_the_clamp():
    """R13: the hub's top is the hard stop. The ring's top lies TT_CLAMP_GAP under it, and its crush ribs (the repo's
    form, CRUSH_RIB_H) stand FIT_CRUSH past it, each crushed as designed by the bracket's flange (stood in by a slab on
    the hub's top), the ring less its ribs clear of it. Their flow force, the upper race's clamp, is tens of N."""
    from cad.parts import arm_pan_clamp, crush_rib
    ring = build_all()["arm_pan_clamp"].solid
    ribs = arm_pan_clamp.ribs()
    assert len(ribs) == len(P.TT_CLAMP_RIB_DEG) and P.TT_CLAMP_GAP + P.FIT_CRUSH == pytest.approx(P.CRUSH_RIB_H)
    top = _arm_z(P.TT_HUB_TOP_Z)
    flange = Box(100, 100, 10, align=(Align.CENTER, Align.CENTER, Align.MIN)).moved(Location((0, 0, top)))
    assert crush_rib.crush_problems(ribs, flange, ring) == []
    bare = ring
    for r in ribs:
        bare = bare - crush_rib.solid(r)
    assert bare.bounding_box().max.Z == pytest.approx(top - P.TT_CLAMP_GAP, abs=1e-6)
    assert 20.0 <= arm_pan_clamp.clamp_n() <= 200.0
    assert arm_pan_clamp.clamp_n() == pytest.approx(sum(crush_rib.preload(r) for r in ribs))


def test_hub_and_ring_run_clear():
    """Review Focus 5, the hub and the clamp ring on their own (test_turning_parts_clear_the_fixed takes the whole
    turning side): each turned a full turn about the pan axis clears the housing, the carrier and both outer rings by
    TT_RUN_CLEAR; the check catches the ring set off the axis 0.1 mm past its slack, beside the upper outer race
    (R17's 43 mm foot stands (BEARING_6808_RING_D - TT_RACE_FACE_D) / 2 = 1.5 inside the model's outer ring)."""
    parts = build_all()
    _, outer = turntable.bearing_rings()
    to_arm = Location(tuple(-v for v in arm.pan_output().position))
    fixed = {n: parts[n].solid for n in NAMES}
    fixed.update({f"outer ring {k}": outer.moved(to_arm * loc)
                  for k, loc in zip(("lower", "upper"), turntable.bearing_locations())})
    assert turntable._running_gaps({n: parts[n].solid for n in TURNING}, fixed) == []
    slack = (P.BEARING_6808_RING_D - P.TT_RACE_FACE_D) / 2 - P.TT_RUN_CLEAR
    low = parts["arm_pan_clamp"].solid.moved(Location((slack + 0.1, 0, 0)))
    bad = turntable._running_gaps({"arm_pan_clamp": low}, fixed)
    assert len(bad) == 1 and "outer ring upper" in bad[0]


# --- the coupling (Task 4b: spec 5.5, R9, R18) ---

_KEY_D = 2.5 / math.cos(math.radians(30))   # a 2.5 mm hex key across its corners (the coupling's order's key)
_HORN_T = 2.5   # the horn's disc (STS3215_GEOM.horn_h's STEP note: 2.5 thick, its face horn_h over the housing top)


def _arm(torso_z: float) -> float:
    return torso_z - arm.pan_output().position.Z


def _on(axis_deg: float, r: float, z0: float, z1: float, R: float | None = None):
    """A cylinder r round the coupling axis at axis_deg (on TT_DISCS[0]), arm z z0..z1."""
    from cad.parts.femur import _zcyl
    R = P.TT_DISCS[0] if R is None else R
    return _zcyl(r, z0, z1, R * math.cos(math.radians(axis_deg)), R * math.sin(math.radians(axis_deg)))


def _hardware() -> dict:
    """The coupling's screws and nuts, fitted, arm frame: heads and the B nuts as cylinders round their hexes'
    corners (they sit at any turn); the A nuts as the keeper holds them, corners radial (M3_NUT_S)."""
    from cad.fasteners import _hex
    from cad.parts import arm_pan_horn_adapter as ad, arm_pan_spacer as sp
    t = P.TT_DISCS[2]
    lo, up = (_arm(z) for z in P.TT_DISC_Z)
    nut_r = P.M3_NUT_AF / math.sqrt(3)
    top = up + t / 2                                    # the upper disc's flat top
    h = ad.heights()
    hw = {}
    for k, a in enumerate((P.TT_COUPLING_DEG + 90, P.TT_COUPLING_DEG + 270)):
        hw[f"B' head {k}"] = _on(a, P.M3_HEAD_D / 2, top, top + P.M3_HEAD_H)
        hw[f"B bolt {k}"] = _on(a, P.M3_D / 2, top - sp.bolt_screw(), top)
        hw[f"B' nut {k}"] = _on(a, nut_r, lo + t / 2, lo + t / 2 + P.M3_NUT_H)
        hw[f"B nut {k}"] = _on(a, nut_r, lo - t / 2 - P.M3_NUT_H, lo - t / 2)
    for k, a in enumerate((P.TT_COUPLING_DEG, P.TT_COUPLING_DEG + 180)):
        hw[f"A head {k}"] = _on(a, P.M3_HEAD_D / 2, h["seat"] - P.M3_HEAD_H, h["seat"])
        hw[f"A screw {k}"] = _on(a, P.M3_D / 2, h["seat"], h["seat"] + ad.a_screw())
        R = P.TT_DISCS[0]
        hw[f"A nut {k}"] = _hex(P.M3_NUT_S, P.M3_NUT_H, corners_on_y=False, z0=lo + t / 2).moved(
            Location((R * math.cos(math.radians(a)), R * math.sin(math.radians(a)), 0), (0, 0, a)))
        hw[f"A' head {k}"] = _on(a, P.M3_HEAD_D / 2, up - t / 2 - P.M3_HEAD_H, up - t / 2)
        hw[f"A' screw {k}"] = _on(a, P.M3_D / 2, up - t / 2, up - t / 2 + sp.a_screw())
    return hw


def test_horn_adapter_screw_holes_are_snug():
    """The pan horn's four screws pass HORN_SCREW_CLEAR holes under their heads (3.2, the joint-fits design,
    2026-12-29): probed 0.05 either side of each hole's edge, half-way through the print under the heads."""
    from cad.parts import arm_pan_horn_adapter as ad
    solid, z = build_all()["arm_pan_horn_adapter"].solid, ad.heights()["face"] + P.SERVO_SCREW_GRIP / 2
    assert len(ad.horn_holes()) == 4
    for x, y in ad.horn_holes():
        for k in range(8):
            c, s = math.cos(k * math.pi / 4), math.sin(k * math.pi / 4)
            for off, inside in ((-0.05, False), (0.05, True)):
                r = P.HORN_SCREW_CLEAR / 2 + off
                assert solid.is_inside(Vector(x + r * c, y + r * s, z)) == inside, (x, y, k, off)


def test_disc_is_the_calculations():
    """Measured on the disc's solid (its own frame, mid-plane z 0): t thick across a link, b wide, its four bolt holes
    on radius R, the raised pair TT_DISC_BOSS_H proud of the lower face; the disc_locations()' mid-planes L apart."""
    from cad.parts import arm_pan_disc
    R, b, t, L = P.TT_DISCS
    disc = build_all()["arm_pan_disc"].solid
    m = Vector(R / 2, R / 2, 0)                          # mid-link, between the bosses at 0 and 90
    n = Vector(1, 1, 0).normalized()
    eps = 0.05
    for sz in (-1, 1):
        assert disc.is_inside(m + Vector(0, 0, sz * (t / 2 - eps)))
        assert not disc.is_inside(m + Vector(0, 0, sz * (t / 2 + eps)))
        assert disc.is_inside(m + n * (sz * (b / 2 - eps))) and not disc.is_inside(m + n * (sz * (b / 2 + eps)))
    holes = []
    for f in disc.faces():
        r = BRepAdaptor_Surface(f.wrapped).Cylinder().Radius() if f.geom_type == GeomType.CYLINDER else None
        if r is not None and abs(r - P.M3_CLEAR / 2) < 1e-6:
            c = f.axis_of_rotation.position
            holes.append(round(math.degrees(math.atan2(c.Y, c.X))) % 360)
            assert math.hypot(c.X, c.Y) == pytest.approx(R, abs=1e-6)
    assert sorted(set(holes)) == [0, 90, 180, 270]
    for x, y, a in arm_pan_disc.boss_centres():
        out = Vector(math.cos(math.radians(a)), math.sin(math.radians(a)), 0)
        edge = Vector(x, y, 0) + out * (P.M3_CLEAR / 2 + 0.3)
        raised = a in arm_pan_disc.RAISED_DEG
        assert disc.is_inside(edge + Vector(0, 0, -t / 2 - P.TT_DISC_BOSS_H + eps)) == raised
        assert not disc.is_inside(edge + Vector(0, 0, -t / 2 - P.TT_DISC_BOSS_H - eps))
    lower, upper = turntable.disc_locations()
    assert upper.position.Z - lower.position.Z == pytest.approx(L, abs=1e-9)
    assert _arm(P.TT_WEB_BOSS_Z - P.TT_DISC_BOSS_H) == pytest.approx(upper.position.Z + t / 2)   # on the web's pads


def test_coupling_fits_the_room():
    """Every part of the coupling lies in coupling_room() (its height and radius), and the stack's levels are the
    built parts' (cad.pan_coupling.stack, which the search checks)."""
    from cad import pan_coupling
    from cad.parts import arm_pan_horn_adapter as ad, arm_pan_spacer as sp
    room = turntable.coupling_room()
    past = turntable._annulus(room.r + 1e-3, 2 * room.r, _arm(P.TT_HUB_BOTTOM_Z), _arm(room.z1) + 1.0)   # in the bore
    for name in ("arm_pan_disc_lower", "arm_pan_spacer", "arm_pan_disc_upper", "arm_pan_horn_adapter",
                 "arm_pan_nut_keeper"):
        solid = turntable.part_solid(name)
        bb = solid.moved(arm.pan_output()).bounding_box()
        assert room.z0 - 1e-6 <= bb.min.Z and bb.max.Z <= room.z1 + 1e-6, name
        assert hits(solid, past) < P.CLEAR_VOL, name          # inside the room's radius wherever the hub is round it
    s = pan_coupling.stack(pan_coupling.Discs(*P.TT_DISCS))
    h, ah = sp._heights(), ad.heights()
    assert _arm(s["spacer_bottom"]) == pytest.approx(h["bottom"])
    assert _arm(s["groove_floor"]) == pytest.approx(h["floor"])
    assert _arm(s["pad_top"]) == pytest.approx(ah["pad_top"]) and _arm(s["plate_top"]) == pytest.approx(ah["plate_top"])
    assert pan_coupling.spacer_length(pan_coupling.Discs(*P.TT_DISCS)) == pytest.approx(h["top"] - h["bottom"])


def test_coupling_hardware():
    """The coupling's hardware as booked: the B/B' bolts reach their B nuts, the A' screws the web's nuts and the A
    screws the keeper's, each with M3_PROTRUDE past its nut; fitted, none of it overlaps a part."""
    from cad.parts import arm_pan_horn_adapter as ad, arm_pan_spacer as sp
    parts = build_all()
    t = P.TT_DISCS[2]
    lo, up = (_arm(z) for z in P.TT_DISC_Z)
    assert parts["arm_pan_spacer"].screws == [sp.bolt_screw()] * 2 + [sp.a_screw()] * 2 == [25, 25, 8, 8]
    assert parts["arm_pan_spacer"].loose_nuts == 4 and parts["arm_pan_spacer"].nut_pockets == []
    assert parts["arm_pan_horn_adapter"].screws == [ad.a_screw()] * 2 == [8, 8]
    assert parts["arm_pan_horn_adapter"].loose_nuts == 0
    assert parts["arm_pan_nut_keeper"].loose_nuts == 2 and parts["arm_pan_nut_keeper"].screws == []
    assert parts["arm_pan_disc"].screws == [] and parts["arm_pan_disc"].loose_nuts == 0
    tip_b = up + t / 2 - sp.bolt_screw()
    assert tip_b <= lo - t / 2 - P.M3_NUT_H - P.M3_PROTRUDE                          # through the B nut
    assert ad.heights()["seat"] + ad.a_screw() >= lo + t / 2 + P.M3_NUT_H + P.M3_PROTRUDE   # through the A nut
    nut_face = _arm(P.TT_WEB_BOSS_Z + P.M3_NUT_WALL)
    assert up - t / 2 + sp.a_screw() >= nut_face + P.M3_NUT_H + P.M3_PROTRUDE          # through the A' nut
    solids = {n: turntable.part_solid(n) for n in turntable.TURNING_PARTS + turntable.FIXED_COUPLING}
    for hn, hs in _hardware().items():
        for pn, ps in solids.items():
            assert hits(hs, ps) < P.CLEAR_VOL, (hn, pn)


def test_keeper_holds_the_nuts():
    """R18: the keeper's peg sits in the lower disc's open centre, clear of it, and stops the keeper turning (past
    2.5 deg) or shifting (past FIT_SLIP); each pocket stops an A nut (M3_NUT_S) turning past a few degrees and keeps it
    over its A hole; the pockets' walls are M3_NUT_WALL but on the two outer flats, which the room's radius cuts (the
    docstring's named exception); its top is TT_DISC_BOSS_H under the spacer."""
    from cad.fasteners import _hex
    from cad.parts import arm_pan_nut_keeper as kp
    keeper = turntable.part_solid("arm_pan_nut_keeper")
    disc = turntable.part_solid("arm_pan_disc_lower")
    assert hits(keeper, disc) < P.CLEAR_VOL and keeper.distance_to(disc) < 1e-6          # it lies on the disc
    assert hits(keeper.moved(Location((0, 0, 0), (0, 0, 2.5))), disc) > P.CLEAR_VOL
    assert hits(keeper.moved(Location((0, 0, 0), (0, 0, -2.5))), disc) > P.CLEAR_VOL
    for dx, dy in ((P.FIT_SLIP, 0), (0, P.FIT_SLIP), (-P.FIT_SLIP, 0), (0, -P.FIT_SLIP)):
        assert hits(keeper.moved(Location((dx, dy, 0))), disc) > P.CLEAR_VOL
    h = kp.heights()
    room = turntable.coupling_room()
    w = P.M3_NUT_WALL - 0.05
    for x, y, a in kp.a_axes():
        nut = lambda phi: _hex(P.M3_NUT_S, P.M3_NUT_H, corners_on_y=False, z0=h["bottom"]).moved(
            Location((x, y, 0), (0, 0, a + phi)))
        assert hits(nut(0), keeper) < P.CLEAR_VOL
        assert hits(nut(10), keeper) > P.CLEAR_VOL and hits(nut(-10), keeper) > P.CLEAR_VOL
        radial = Vector(math.cos(math.radians(a)), math.sin(math.radians(a)), 0)
        assert hits(nut(0).moved(Location(tuple(radial * 0.3))), keeper) > P.CLEAR_VOL   # held from sliding out
        for k in range(6):                         # the flats' normals, from the radial: 30, 90, ... 330 deg
            phi = math.radians(a + 30 + 60 * k)
            d = P.M3_NUT_AF / 2 + w
            probe = Vector(x + d * math.cos(phi), y + d * math.sin(phi), (h["bottom"] + h["top"]) / 2)
            outer = k in (0, 5)
            if not outer:
                assert keeper.is_inside(probe), (a, k)
            else:
                assert math.hypot(probe.X, probe.Y) > room.r                         # the named exception
    bb = keeper.bounding_box()
    assert bb.max.Z == pytest.approx(_arm(P.TT_DISC_Z[0]) + P.TT_DISCS[2] / 2 + P.M3_NUT_H)   # level with the nuts
    spacer_body = build_all()["arm_pan_spacer"].datums["bottom"].position.Z
    assert spacer_body - bb.max.Z == pytest.approx(P.TT_DISC_BOSS_H)


def test_turning_parts_clear_the_fixed():               # Review Focus 5
    """Everything that turns, the coupling and both inner rings included, each swept a full turn, clears the housing,
    the carrier, the servo less its horn and both outer rings by TT_RUN_CLEAR; the check catches the horn adapter set
    TT_RUN_CLEAR down, onto the servo's top."""
    assert turntable.running_gap_problems() == []
    low = turntable.part_solid("arm_pan_horn_adapter").moved(Location((0, 0, -P.TT_RUN_CLEAR)))
    bad = turntable._running_gaps({"arm_pan_horn_adapter": low}, {"servo": turntable._servo_without_horn()})
    assert len(bad) == 1 and "servo" in bad[0]


def test_coupling_goes_together():
    """cad.pan_coupling's assembly order, probed where a solid shows it: each moving part, tool or screw, swept along
    its way, against the solids already there at that step. The steps' hands-on parts (holding a subassembly up
    while a screw starts, threading a nut on a bolt's end) aren't modelled.
    - Step 3: the upper disc and spacer rise into the bore; the key goes up the key hole and pushes the A' screw from
      the groove's floor to its seat.
    - Step 4: the lower disc and keeper rise over the bolts' ends; the slim nut driver (TT_NUT_DRIVER_D) comes up each
      B axis to the B nut.
    - Step 5: the horn adapter and horn rise under the lower disc; each A screw comes up its notch from under the
      housing to its seat, its shank on into the keeper's nut."""
    from cad.parts import arm_pan_horn_adapter as ad, arm_pan_spacer as sp
    from cad.parts.femur import _zcyl
    parts = build_all()
    hw = _hardware()
    t = P.TT_DISCS[2]
    lo, up = (_arm(z) for z in P.TT_DISC_Z)
    below = _arm(P.BODY_TOP_Z) - 5.0                    # under the housing, where the tools come from
    fixed = [parts[n].solid for n in ("arm_pan_housing", "arm_pan_hub", "arm_pan_clamp")]

    def clear(moving, there, what):
        for s in there:
            assert hits(moving, s) < P.CLEAR_VOL, what

    def rises(group, there, what, travel=30.0, step=1.0):
        """The group, travel under its place, rising to it in steps."""
        for k in range(1, int(travel / step) + 1):
            for g in group:
                clear(g.moved(Location((0, 0, -k * step))), there, (what, k))

    # step 3
    upper = [turntable.part_solid("arm_pan_spacer"), turntable.part_solid("arm_pan_disc_upper")] + \
            [hw[f"B' head {k}"] for k in (0, 1)] + [hw[f"B' nut {k}"] for k in (0, 1)]
    rises(upper, fixed, "step 3: the upper disc and spacer")
    there = fixed + upper
    floor, seat = sp._heights()["floor"], up - t / 2
    for a in (P.TT_COUPLING_DEG, P.TT_COUPLING_DEG + 180):
        clear(_on(a, _KEY_D / 2, below, floor), there, "step 3: the key")
        clear(_on(a, P.M3_HEAD_D / 2, floor, seat), there, "step 3: the A' head")
        clear(_on(a, P.M3_D / 2, floor + P.M3_HEAD_H, seat + sp.a_screw()), there, "step 3: the A' shank")
    there += [hw[f"A' head {k}"] for k in (0, 1)] + [hw[f"B bolt {k}"] for k in (0, 1)]

    # step 4
    lower = [turntable.part_solid("arm_pan_disc_lower"), turntable.part_solid("arm_pan_nut_keeper")] + \
            [hw[f"A nut {k}"] for k in (0, 1)]
    rises(lower, there, "step 4: the lower disc and keeper")
    there += lower
    nut_r = P.M3_NUT_AF / math.sqrt(3)
    for a in (P.TT_COUPLING_DEG + 90, P.TT_COUPLING_DEG + 270):    # its socket a tube round the B nut and bolt
        socket = _on(a, P.TT_NUT_DRIVER_D / 2, below, lo - t / 2) - _on(a, nut_r, below - 1, lo - t / 2 + 1)
        clear(socket, there, "step 4: the nut driver")
    assert _on(P.TT_COUPLING_DEG + 90, P.TT_NUT_DRIVER_D / 2, below, lo - t / 2).distance_to(
        parts["arm_pan_hub"].solid) == pytest.approx(0.0, abs=1e-6)   # TT_NUT_DRIVER_D is the most: it meets the bore
    there += [hw[f"B nut {k}"] for k in (0, 1)]

    # step 5
    horn = _zcyl(P.STS3215_GEOM.horn_d / 2, _arm(P.TT_HORN_Z) - _HORN_T, _arm(P.TT_HORN_Z))
    adapter = [turntable.part_solid("arm_pan_horn_adapter"), horn]
    rises(adapter, there, "step 5: the adapter and horn")
    there += adapter
    seat_a = ad.heights()["seat"]
    for a in (P.TT_COUPLING_DEG, P.TT_COUPLING_DEG + 180):
        clear(_on(a, P.M3_HEAD_D / 2, below, seat_a), there, "step 5: the A head")
        clear(_on(a, P.M3_D / 2, below, lo + t / 2), there, "step 5: the A shank, up to the keeper's nut")


# --- Task 4a fix round 1: the A' nuts before the bracket; the race faces at the inner ring's abutment (R17) ---

def _a_prime_nut_way(x: float, y: float, slot) -> list:
    """An A' nut's (M3_NUT_S, corners along the channel) way into its slot, arm frame: up the bore from under the hub
    beside its boss, its corner just clear of the boss's inner face, to the slot's height, then along the channel to
    the slot. Two prisms: the rise, and the slide's sweep (the hull of its ends)."""
    from build123d import Part, Polygon, extrude
    r, s = P.M3_NUT_S / math.sqrt(3), P.M3_NUT_S
    toward = -1.0 if x > 0 else 1.0                                   # the channel runs along x toward the axis
    boss_face = x + toward * (P.M3_NUT_AF + 2 * P.M3_NUT_WALL) / math.sqrt(3)
    x0 = boss_face + toward * (r + 0.01)
    z0 = slot.position.Z - slot.depth                                 # it rests on the slot's floor
    z_low = _arm(P.TT_HUB_BOTTOM_Z) - 5.0
    hexagon = [(x0 + r * math.cos(math.radians(60 * k)), y + r * math.sin(math.radians(60 * k))) for k in range(6)]
    rise = Part(extrude(Polygon(*hexagon, align=None), amount=z0 + P.M3_NUT_H - z_low).moved(
        Location((0, 0, z_low))).wrapped)
    a, b = sorted((x0, x))
    hull = [(a - r, y), (a - r / 2, y - s / 2), (b + r / 2, y - s / 2), (b + r, y), (b + r / 2, y + s / 2),
            (a - r / 2, y + s / 2)]
    slide = Part(extrude(Polygon(*hull, align=None), amount=P.M3_NUT_H).moved(Location((0, 0, z0))).wrapped)
    return [rise, slide]


def test_a_prime_nuts_go_in_before_the_bracket():
    """Fix round 1: each A' nut's way into its web slot (up beside its boss, then along its channel) clears every solid
    there at that step: the hub, the clamp ring, the housing and both bearings. The hub's bolts' heads, fitted, would
    stand in it, which is why the nuts go in before the bracket and its bolts (cad.parts.arm_pan_hub's order)."""
    from cad.parts import arm_pan_hub
    from cad.parts.femur import _zcyl
    parts = build_all()
    to_arm = Location(tuple(-v for v in arm.pan_output().position))
    inner, outer = turntable.bearing_rings()
    there = [parts[n].solid for n in ("arm_pan_hub", "arm_pan_clamp", "arm_pan_housing")]
    there += [ring.moved(to_arm * loc) for loc in turntable.bearing_locations() for ring in (inner, outer)]
    z_web = _arm(P.TT_HUB_TOP_Z - P.TT_CLAMP_T)
    heads = [_zcyl(P.M3_HEAD_D / 2, z_web - P.M3_HEAD_H, z_web, x, y) for x, y in turntable.hub_bolts()]
    for (x, y), slot in zip(arm_pan_hub.a_axes(), arm_pan_hub.a_slots()):
        way = _a_prime_nut_way(x, y, slot)
        for w in way:
            for s in there:
                assert hits(w, s) < P.CLEAR_VOL
        assert sum(hits(w, h) for w in way for h in heads) > P.CLEAR_VOL      # the bolts' heads would block it


def test_race_faces_clear_the_seals():
    """R17: the hub's shoulder and the clamp ring's foot bear on the inner races out to TT_RACE_FACE_D, the inner ring's
    abutment; past it (the 2RS seal and the outer ring) nothing of either comes within TT_RUN_CLEAR of the bearing's
    face: under the lower bearing for the hub, over the upper for the ring."""
    hub, ring = (build_all()[n].solid for n in ("arm_pan_hub", "arm_pan_clamp"))
    assert P.TT_RACE_FACE_D == 43.0
    lower, upper = (loc.position.Z for loc in turntable.bearing_locations())
    w = P.BEARING_6808[2]
    r0, r1 = P.TT_RACE_FACE_D / 2 + 1e-3, P.BEARING_6808[1] / 2
    under = turntable._annulus(r0, r1, _arm(lower) - P.TT_RUN_CLEAR, _arm(lower))
    over = turntable._annulus(r0, r1, _arm(upper + w), _arm(upper + w) + P.TT_RUN_CLEAR)
    assert hits(hub, under) < P.CLEAR_VOL and hits(ring, over) < P.CLEAR_VOL
    assert hits(hub, over) < P.CLEAR_VOL and hits(ring, under) < P.CLEAR_VOL
    face = turntable._annulus(P.TT_HUB_SEAT_D / 2 + 0.2, P.TT_RACE_FACE_D / 2 - 0.2, _arm(lower) - 0.1, _arm(lower))
    assert hits(hub, face) > P.CLEAR_VOL                                         # the shoulder bears on the race
    top = _arm(upper + w)
    face = turntable._annulus(P.TT_CLAMP_BORE_D / 2 + 0.2, P.TT_RACE_FACE_D / 2 - 0.2, top, top + 0.1)
    assert hits(ring, face) > P.CLEAR_VOL                                        # the foot bears on the race
