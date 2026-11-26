import math

import pytest
from build123d import Align, Box, GeomType, Location, Vector
from OCP.BRepAdaptor import BRepAdaptor_Surface

from cad import params as P
from cad import vendor_parts
from cad.fasteners import NutSlot, nut_wall_violations, screw_length
from cad.parts import femur as femur_mod
from cad.parts import foot_cap as cap_mod
from cad.parts import tibia as tibia_mod
from tests.cad.paths import hits, path_overlaps, servo_without_centre_screw


def _at(loc, x, y, z):
    """A point given in loc's frame, in the tibia frame."""
    return (loc * Location((x, y, z))).position


def _same_frame(a, b):
    assert tuple(a.position) == pytest.approx(tuple(b.position))
    assert tuple(a.x_axis.direction) == pytest.approx(tuple(b.x_axis.direction))
    assert tuple(a.z_axis.direction) == pytest.approx(tuple(b.z_axis.direction))


def _posed(solid, knee_deg, shift=0.0):
    """A tibia-frame solid in the femur frame at knee angle knee_deg (brief convention): the
    tibia turns about -y by the sim angle knee_deg - 90 (zero hangs along -z)."""
    sim = knee_deg - 90.0
    return solid.moved(Location((P.FEMUR_LEN, shift, 0)) * Location((0, 0, 0), (0, -sim, 0)))


def _up():
    """Print-up in the tibia frame (x, z): into the part from its front face (the bed)."""
    a = tibia_mod.bed_angle()
    return -math.cos(a), -math.sin(a)


@pytest.fixture(scope="module")
def tibia():
    return tibia_mod.build()


@pytest.fixture(scope="module")
def cap():
    return cap_mod.build()


@pytest.fixture(scope="module")
def femur():
    return femur_mod.build()


def test_axes(tibia, cap):
    knee = tibia.datums["knee_axis"]
    assert tuple(knee.position) == pytest.approx((0, 0, 0))
    assert tuple(knee.direction) == pytest.approx((0, 1, 0))
    for part in (tibia, cap):
        assert tuple(part.datums["foot_centre"]) == pytest.approx((0, 0, -(P.TIBIA_LEN - P.FOOT_R)))


@pytest.mark.parametrize("which", ["tibia", "cap"])
def test_prints_flat_in_bed(tibia, cap, which):
    part = {"tibia": tibia, "cap": cap}[which]
    bb = part.solid.moved(part.print_location).bounding_box()
    assert bb.min.Z == pytest.approx(0, abs=1e-6)
    assert max(bb.size.X, bb.size.Y, bb.size.Z) <= P.BED[0] - P.BED_MARGIN * 2


def test_nut_walls_and_bom(tibia):
    assert nut_wall_violations(tibia.solid, tibia.nut_pockets) == []
    assert tibia.nuts == len(tibia.nut_pockets) == 1 and tibia.screws


def test_cap_is_tpu_and_carries_no_fasteners(cap):
    """The tibia owns the cap's cross-bolt and its nut (nuts never sit in TPU)."""
    assert cap.material == "TPU" and cap.print_class == "foot"
    assert cap.screws == [] and cap.nuts == 0 and cap.nut_pockets == []
    assert nut_wall_violations(cap.solid, cap.nut_pockets) == []


def test_part_registry(tibia, cap):
    from cad import parts
    assert parts.PART_COUNTS["tibia"] == 6 and parts.PART_COUNTS["foot_cap"] == 6
    built = parts.build_all()
    assert built["tibia"] is tibia and built["foot_cap"] is cap
    assert tibia.material == "PETG" and tibia.print_class == "link"


# --- foot ---

def test_contact_point_on_cap_surface(cap):
    c = cap.datums["foot_centre"]
    assert cap.solid.is_inside(c - Vector(0, 0, P.FOOT_R - 0.5))
    assert not cap.solid.is_inside(c - Vector(0, 0, P.FOOT_R + 0.5))


def test_cap_and_tibia_do_not_overlap(tibia, cap):
    assert (tibia.solid & cap.solid).volume < 1.0


def test_cap_tip_is_hemispherical(cap):
    c = cap.datums["foot_centre"]
    for deg in (0, 30, 60, 85):
        a = math.radians(deg)
        for d in (Vector(math.sin(a), 0, -math.cos(a)), Vector(0, math.sin(a), -math.cos(a))):
            assert cap.solid.is_inside(c + d * (P.FOOT_R - 0.2))
            assert not cap.solid.is_inside(c + d * (P.FOOT_R + 0.2))


def test_cap_walls_at_least_2mm(cap):
    """Along rays from the foot axis: TPU from the outer surface to FOOT_CAP_WALL_MIN in, round the
    tip and the sleeve (clear of the cross-bolt's head hole)."""
    assert P.FOOT_CAP_WALL_MIN == pytest.approx(2.0)                    # the brief's cap rule
    c = cap.datums["foot_centre"]
    rays = []
    for deg in (0, 20, 40, 60, 80):                                     # round the tip
        a = math.radians(deg)
        for k in range(8):
            b = math.radians(45 * k)
            d = Vector(math.sin(a) * math.cos(b), math.sin(a) * math.sin(b), -math.cos(a))
            rays.append((c, d))
    for z in (c.Z + 2.0, tibia_mod.shoulder_z() - 1.0):                 # round the sleeve
        for k in range(8):
            b = math.radians(45 * k)
            rays.append((Vector(0, 0, z), Vector(math.cos(b), math.sin(b), 0)))
    for o, d in rays:
        for depth in (0.2, P.FOOT_CAP_WALL_MIN / 2, P.FOOT_CAP_WALL_MIN - 0.1):
            assert cap.solid.is_inside(o + d * (P.FOOT_R - depth)), (o, d, depth)


def test_cap_press_fits_the_spigot(tibia, cap):
    """The socket is the spigot grown by FIT_PRESS (diametral): a press fit once printed."""
    z = tibia_mod.shoulder_z() - 2.0
    r = P.TIBIA_SPIGOT_R
    for d in (Vector(0, 1, 0), Vector(0, -1, 0), Vector(-1, 0, 0)):
        o = Vector(0, 0, z)
        assert tibia.solid.is_inside(o + d * (r - 0.05))
        mid = o + d * (r + P.FIT_PRESS / 4)
        assert not tibia.solid.is_inside(mid) and not cap.solid.is_inside(mid)
        assert cap.solid.is_inside(o + d * (r + P.FIT_PRESS / 2 + 0.05))


def test_cap_bolt(tibia, cap):
    """One M3 cross-bolt: its head bears on a counterbore floor in the spigot (PETG) and sits in
    the cap's hole under the cap's surface, retaining the cap; its nut sits in a side-loaded slot in
    the spigot, captured on both faces, the slot's channel closed by the cap once fitted."""
    head, nut = tibia.datums["cap_bolt"], tibia.nut_pockets[0]
    assert isinstance(nut, NutSlot)
    d = head.z_axis.direction                                            # head -> nut
    assert nut.z_axis.direction.dot(d) == pytest.approx(-1)
    off = nut.position - head.position
    assert (off - d * off.dot(d)).length == pytest.approx(0, abs=1e-6)  # coaxial
    grip = off.dot(d) - P.M3_NUT_DEPTH
    assert tibia.screws == [screw_length(grip)]
    assert grip + P.M3_NUT_H + P.M3_PROTRUDE <= tibia.screws[0] + 1e-9
    r_seat = (P.M3_CLEAR + P.M3_HEAD_D) / 4                              # under the head, beside the shank
    assert tibia.solid.is_inside(_at(head, r_seat, 0, 0.5))              # PETG under the head
    for z in (-0.2, -P.M3_HEAD_H + 0.2):                                 # the head's room
        p = _at(head, r_seat, 0, z)
        assert not tibia.solid.is_inside(p) and not cap.solid.is_inside(p)
    assert P.TIBIA_CAP_BOLT_SEAT + P.M3_HEAD_H <= P.FOOT_R               # head under the cap's surface
    r_tpu = (P.M3_HEAD_D + P.FIT_SLIP) / 2 + 0.5
    assert cap.solid.is_inside(_at(head, r_tpu, 0, -P.M3_HEAD_H + 0.5))  # TPU round the head
    # the nut, slid back out along its channel, runs into the cap
    w = P.M3_NUT_DEPTH
    path = Box(3 * P.TIBIA_SPIGOT_R, P.M3_NUT_AF, w, align=(Align.MIN, Align.CENTER, Align.MIN)).moved(nut)
    assert (path & cap.solid).volume > 1.0
    # the screw passes PETG either side of the nut
    for z in (P.TIBIA_CAP_BOLT_SEAT / 2, off.dot(d) + 0.5):
        assert tibia.solid.is_inside(_at(head, P.M3_CLEAR / 2 + 0.5, 0, z))


# --- knee: the tibia is the rider of the femur's knee holder ---

def test_knee_frames_match_the_femur(tibia, femur):
    """At knee 90 (sim 0) the tibia frame is the femur frame moved to the knee axis: the knee
    servo and the 623 sit where the femur puts them."""
    to_femur = Location(tuple(femur.datums["knee_axis"].position))
    _same_frame(to_femur * tibia.datums["knee_servo"], femur.datums["tibia_servo"])
    _same_frame(to_femur * tibia.datums["knee_bearing"], femur.datums["knee_bearing"])


def test_knee_stack_faces(tibia):
    """Hub face PITCH_ASSY_CLEAR / 2 off the horn face, idler cheek half of it off the femur's
    spacer boss (R22); nothing else between the cheeks inside PITCH_CLEVIS_R."""
    g, loc = P.STS3215_GEOM, tibia.datums["knee_servo"]
    s = femur_mod.pitch_stack(g)
    r = s.hub_d / 2 - 1.0                                                # in the hub, off the screw holes
    assert tibia.solid.is_inside(_at(loc, 0, r, s.hub_face + 0.05))
    assert not tibia.solid.is_inside(_at(loc, 0, r, s.hub_face - 0.05))
    r = (P.BRG_OD + P.FIT_PRESS) / 2 + 1.0                              # in the idler cheek, off the seat
    assert tibia.solid.is_inside(_at(loc, 0, r, s.idler_cheek_in - 0.05))
    assert not tibia.solid.is_inside(_at(loc, 0, r, s.idler_cheek_in + 0.05))
    for z in (s.hub_face - 0.5, s.plate_out, (s.arm_in + s.back) / 2, s.boss_end + 0.05):
        for k in range(12):
            a = math.radians(30 * k)
            rr = P.PITCH_CLEVIS_R - 0.3
            assert not tibia.solid.is_inside(_at(loc, rr * math.cos(a), rr * math.sin(a), z)), (z, k)


def test_horn_screw_holes_on_bolt_circle(tibia):
    g, loc = P.STS3215_GEOM, tibia.datums["knee_servo"]
    s = femur_mod.pitch_stack(g)
    for k in range(g.horn_bolts):
        a = math.radians(g.horn_bolt_angle + 360 / g.horn_bolts * k)
        r = g.horn_bolt_circle / 2
        hole = lambda rr, z: _at(loc, rr * math.cos(a), rr * math.sin(a), z)  # noqa: E731
        assert not tibia.solid.is_inside(hole(r, g.horn_h + 0.5))            # through the hub
        assert not tibia.solid.is_inside(hole(r, s.horn_cheek_out - 0.5))     # counterbore
        wall_r = r + P.HORN_SCREW_CLEAR / 2 + P.MIN_WALL
        assert tibia.solid.is_inside(hole(wall_r - 0.2, g.horn_h + 0.5))
        assert not tibia.solid.is_inside(hole(s.hub_d / 2 + 0.2, g.horn_h + 0.5))
        assert tibia.solid.is_inside(hole(r + (P.M3_HEAD_D + P.FIT_SLIP) / 2 + P.MIN_WALL - 0.2,
                                          (s.horn_cheek_in + s.horn_cheek_out) / 2))   # cheek round it


def test_hub_centre_hole_runs_through(tibia):
    """R19: the horn's centre screw goes in last, through the tibia's hub and horn cheek."""
    g, loc = P.STS3215_GEOM, tibia.datums["knee_servo"]
    s = femur_mod.pitch_stack(g)
    for z in (g.horn_h + 0.2, s.horn_cheek_in + 0.5, s.horn_cheek_out - 0.2):
        assert not tibia.solid.is_inside(_at(loc, 0, 0, z))
    r = s.centre_hole_d / 2 + 0.4                                        # between the horn screws
    for z in (g.horn_h + 1.0, (s.horn_cheek_in + s.horn_cheek_out) / 2):
        assert tibia.solid.is_inside(_at(loc, r, 0, z))


def test_idler_cheek_bearing_seat_and_lip(tibia):
    """R17: the idler cheek seats the 623 flush with its inner face, BRG_W deep, behind a
    MIN_WALL lip whose hole passes the femur's axle head."""
    s, loc = femur_mod.pitch_stack(P.STS3215_GEOM), tibia.datums["knee_servo"]
    c = tibia.datums["knee_bearing"].position
    assert not tibia.solid.is_inside(c)
    assert tibia.solid.is_inside(c + Vector(0, 0, -(P.BRG_OD / 2 + 1.5)))
    assert s.lip_in - s.idler_cheek_out == pytest.approx(P.MIN_WALL)
    r = (P.PITCH_LIP_D / 2 + (P.BRG_OD + P.FIT_PRESS) / 2) / 2           # in the lip ring
    for z in (s.lip_in - 0.2, s.idler_cheek_out + 0.2):
        assert tibia.solid.is_inside(_at(loc, 0, -r, z))                 # servo -y = tibia +z: away from the roof
        assert not tibia.solid.is_inside(_at(loc, 0, 0, z))              # the lip hole
    assert not tibia.solid.is_inside(_at(loc, 0, -r, s.lip_in + 0.2))    # the seat
    assert not tibia.solid.is_inside(_at(loc, 0, -r, s.idler_cheek_in + 0.2))   # open toward the femur
    axle_head = (Location((-P.FEMUR_LEN, 0, 0)) * femur_mod.build().datums["knee_axle"]).position
    assert not tibia.solid.is_inside(axle_head + Vector(0, P.M3_HEAD_H / 2, 0))  # the head's room


def test_bearing_seat_teardrop_roof(tibia):
    """Printed on its front face: the seat is open 22.5 deg either side of its roof (print up),
    a press fit below."""
    c = tibia.datums["knee_bearing"].position
    ux, uz = _up()
    r = (P.BRG_OD + P.FIT_PRESS) / 2 + 0.2
    for sgn in (-1, 1):
        a = math.radians(22.5 * sgn)
        dx, dz = ux * math.cos(a) - uz * math.sin(a), ux * math.sin(a) + uz * math.cos(a)
        assert not tibia.solid.is_inside(c + Vector(dx * r, 0, dz * r))
        assert tibia.solid.is_inside(c - Vector(dx * r, 0, dz * r))


def test_between_cheeks_keeps_off_the_femur(tibia):
    """Between its cheeks the tibia stays PITCH_CLEVIS_CLEAR off the femur's flank (FEMUR_HALF_H
    either side of its centre line) at TIBIA_FOLD_DEG, all along the femur."""
    sim = P.TIBIA_FOLD_DEG - 90.0
    to_tibia = Location((0, 0, 0), (0, sim, 0))                          # femur frame at the knee -> tibia
    flank = P.FEMUR_HALF_H + P.PITCH_CLEVIS_CLEAR - 0.2
    for x in range(-int(P.FEMUR_LEN), 0, 5):
        for y in (-20.0, 0.0, 20.0):
            for z in (-flank, 0.0):
                p = (to_tibia * Location((x, y, z))).position
                assert not tibia.solid.is_inside(p), (x, y, z)


def _clears_femur_end(tibia, cap, femur, knee_deg):
    servo = vendor_parts.load("sts3215").solid.moved(femur.datums["tibia_servo"])
    for part in (tibia, cap):
        posed = _posed(part.solid, knee_deg)
        assert hits(posed, femur.solid) < 1.0, (part.name, knee_deg)
        assert hits(posed, servo) < 1.0, (part.name, knee_deg)


@pytest.mark.parametrize("knee_deg", sorted(set(range(30, 161, 10)) | {33}))
def test_tibia_clears_femur_end(tibia, cap, femur, knee_deg):
    """Tibia and cap posed about the knee axis at sim tibia = knee_deg - 90 vs the femur and the
    knee STS3215 (33: the gait's deepest fold)."""
    _clears_femur_end(tibia, cap, femur, knee_deg)


@pytest.mark.parametrize("end", [0, 1])
def test_knee_range_is_physically_clear(tibia, cap, femur, end):
    """R26: both ends of KNEE_RANGE_DEG (which the sim's tibia_range_deg derives from) are poses
    where the tibia and cap clear the femur and the knee STS3215."""
    _clears_femur_end(tibia, cap, femur, P.KNEE_RANGE_DEG[end])


@pytest.mark.parametrize("shift", [-P.PITCH_ASSY_CLEAR / 2, P.PITCH_ASSY_CLEAR / 2])
def test_knee_insertion_path_is_clear(tibia, femur, shift):
    """R19 (b), R22: the tibia, at KNEE_INSERT_DEG, slides along KNEE_INSERT_DIR from clear of the
    femur to seated without touching the femur or the knee STS3215 (horn on; its centre screw goes
    in last), anywhere in its axial play: shifted half of PITCH_ASSY_CLEAR either way along the
    knee axis."""
    rider = _posed(tibia.solid, P.KNEE_INSERT_DEG, shift)
    servo = servo_without_centre_screw(vendor_parts.load("sts3215").solid, P.STS3215_GEOM)
    assert path_overlaps(rider, [femur.solid, servo.moved(femur.datums["tibia_servo"])],
                         P.KNEE_INSERT_DIR) == []


# --- beam ---

def test_ribbed_channel(tibia):
    """Side walls (the flanges) and a web on the front face make a channel open at the back,
    closed by ribs at TIBIA_RIBS."""
    fx = tibia_mod.front_x
    z = (P.TIBIA_RIBS[1] + P.TIBIA_RIBS[2]) / 2                          # between two ribs
    y_in = tibia_mod.wall_inner_y(z)                                     # (horn side, idler side)
    x_mid = (fx(z) - P.TIBIA_HALF_D) / 2
    for y, out in ((y_in[0], -1), (y_in[1], 1)):
        assert tibia.solid.is_inside(Vector(x_mid, y + out * P.TIBIA_WALL_T / 2, z))     # wall
        assert not tibia.solid.is_inside(Vector(x_mid, y + out * (P.TIBIA_WALL_T + 0.5), z))
    assert tibia.solid.is_inside(Vector(fx(z) - P.TIBIA_WEB_T / 2, 0, z))                # web
    assert not tibia.solid.is_inside(Vector(fx(z) - P.TIBIA_WEB_T - 0.5, 0, z))          # open behind it
    assert not tibia.solid.is_inside(Vector(-P.TIBIA_HALF_D + 0.5, 0, z))
    for zr in P.TIBIA_RIBS:
        if zr < tibia_mod.wall_taper_z():                                # full-depth ribs below the fold zone
            assert tibia.solid.is_inside(Vector(-P.TIBIA_HALF_D + 0.5, 0, zr))
        assert tibia.solid.is_inside(Vector(fx(zr) - P.TIBIA_WEB_T - 1.0, 0, zr))


def test_cable_clip(tibia):
    """A zip-tie tunnel through a boss on the idler wall's outer face below the knee (the clip
    point), running front to back, outside the clevis."""
    slot_w, slot_h, _ = P.FEMUR_TIE_SLOT
    y_wall = tibia_mod.wall_inner_y(P.TIBIA_CLIP_Z)[1] + P.TIBIA_WALL_T  # idler wall's outer face
    z = P.TIBIA_CLIP_Z
    fx = tibia_mod.front_x(z)
    for x in (fx - 0.5, 0.0, -P.TIBIA_HALF_D + 0.5):
        assert not tibia.solid.is_inside(Vector(x, y_wall + slot_w / 2, z))                # tunnel
        assert tibia.solid.is_inside(Vector(x, y_wall + slot_w + P.MIN_WALL / 2, z))      # bar
        assert tibia.solid.is_inside(Vector(x, y_wall - P.TIBIA_WALL_T / 2, z))           # wall
    assert tibia.solid.is_inside(Vector(0, y_wall + slot_w / 2, z + slot_h / 2 + P.MIN_WALL / 2))
    assert -P.TIBIA_KNEE_R - 25.0 < z < -P.TIBIA_KNEE_R                  # near the knee, off the cheek


# --- print pose: on the front face, support-free ---

def test_prints_on_its_front_face(tibia):
    pl = tibia.print_location
    ux, uz = _up()
    down = (pl * Location((-ux, 0, -uz))).position - pl.position
    assert tuple(down) == pytest.approx((0, 0, -1))                      # the front face's normal faces the bed
    posed = tibia.solid.moved(pl)
    first_layer = posed & Box(400, 400, 0.2, align=(Align.CENTER, Align.CENTER, Align.MIN))
    assert first_layer.volume / 0.2 > 2000                               # mm^2 on the bed


def test_bed_plane_touches_hub_and_spigot_flat(tibia):
    """The front face is tangent to the hub and meets the spigot's flat at the shoulder, where the
    flat's edges rise at PRINT_OVERHANG_DEG; nothing stands proud of it."""
    a = tibia_mod.bed_angle()
    n = Vector(math.cos(a), 0, math.sin(a))
    assert tibia_mod.front_x(0.0) * math.cos(a) == pytest.approx(P.TIBIA_HALF_D)
    assert P.TIBIA_HALF_D == pytest.approx(P.PITCH_HUB_D / 2)
    z_sh = tibia_mod.shoulder_z()
    edge = P.TIBIA_SPIGOT_R * math.cos(math.radians(P.PRINT_OVERHANG_DEG))
    assert tibia_mod.front_x(z_sh) == pytest.approx(edge)
    bb = tibia.solid.moved(tibia.print_location).bounding_box()
    assert bb.min.Z == pytest.approx(0, abs=1e-6)
    s, loc = femur_mod.pitch_stack(P.STS3215_GEOM), tibia.datums["knee_servo"]
    y_hub = _at(loc, 0, 0, (s.hub_face + s.horn_cheek_in) / 2).Y
    hub_low = (tibia.print_location * Location(tuple(n * P.TIBIA_HALF_D + Vector(0, y_hub, 0)))).position
    assert hub_low.Z == pytest.approx(0, abs=1e-6)                      # the hub rests on the bed
    # cheek round ends meet the bed at no more than PRINT_OVERHANG_DEG
    assert P.TIBIA_HALF_D / P.TIBIA_KNEE_R <= math.cos(math.radians(P.PRINT_OVERHANG_DEG)) + 1e-9


def _overhangs(part, slack_deg=1.0):
    """Faces of the print-posed part, off the bed, facing down more than PRINT_OVERHANG_DEG from
    vertical (slack for tessellation), other than the precedents (femur R14): round roofs of
    horizontal holes under PRINT_TEARDROP_MIN_D, the horn hub resting on the bed along a line, and
    flat bridges no wider than PRINT_TEARDROP_MIN_D (the teardrop roofs' tops)."""
    posed = part.solid.moved(part.print_location)
    lim = math.cos(math.radians(90.0 - P.PRINT_OVERHANG_DEG - slack_deg))
    bad = []
    for f in posed.faces():
        if f.geom_type == GeomType.CYLINDER and abs(f.axis_of_rotation.direction.Z) < 0.1:
            r = BRepAdaptor_Surface(f.wrapped).Cylinder().Radius()      # (Face.radius is None when trimmed)
            if r < P.PRINT_TEARDROP_MIN_D / 2 or abs(r - P.PITCH_HUB_D / 2) < 1e-6:
                continue
        if f.geom_type == GeomType.PLANE and f.normal_at().Z < -0.999:
            bb = f.bounding_box()
            if bb.min.Z < 0.05 or min(bb.size.X, bb.size.Y) <= P.PRINT_TEARDROP_MIN_D:
                continue
        verts, tris = f.tessellate(0.02, 0.05)
        for t in tris:
            c = (verts[t[0]] + verts[t[1]] + verts[t[2]]) / 3
            if c.Z > 0.05 and -f.normal_at(c).Z > lim:
                bad.append((f.geom_type, tuple(round(v, 1) for v in c)))
                break
    return bad


@pytest.mark.parametrize("which", ["tibia", "cap"])
def test_prints_without_supports(tibia, cap, which):
    part = {"tibia": tibia, "cap": cap}[which]
    assert _overhangs(part) == []


def test_cap_nut_slot_opens_upward_in_print(tibia):
    """The cap bolt's nut slot runs out toward print-up, so it has no roof (a corner-up hex roof
    would overhang 60 deg)."""
    pl, nut = tibia.print_location, tibia.nut_pockets[0]
    run = (pl * nut * Location((1, 0, 0))).position - (pl * nut).position
    assert run.Z > math.cos(math.radians(P.PRINT_OVERHANG_DEG))


def test_spigot_tip_chamfer_at_45(tibia):
    """The spigot's end cone is chamfered on its bed side at PRINT_OVERHANG_DEG to the print."""
    a = tibia_mod.bed_angle() - math.radians(P.PRINT_OVERHANG_DEG)
    m = Vector(math.cos(a), 0, math.sin(a))                              # the chamfer's outward normal
    z_c = -(P.TIBIA_LEN - P.FOOT_R)
    p0 = Vector(tibia_mod.front_x(z_c), 0, z_c)                          # where the chamfer starts
    along = Vector(-m.Z, 0, m.X)
    for t in (-2.0, -4.0):
        q = p0 + along * t
        assert tibia.solid.is_inside(q - m * 0.3)
        assert not tibia.solid.is_inside(q + m * 0.3)
