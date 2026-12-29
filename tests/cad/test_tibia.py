import math

import pytest
from build123d import Box, Location, Vector

from cad import checks, leg, mass_report, paths, stiffness
from cad import params as P
from cad.fasteners import nut_wall_violations
from cad.part import first_layer_area, fits_bed, overhangs, probe_misses
from cad.parts import femur as femur_mod
from cad.parts import foot_cap as cap_mod
from cad.parts import tibia as tibia_mod
from cad.parts import tibia_shank

TODAY_KNEE_INERTIA = 0.0006290291348388566   # kg m^2: Step 1's second number, main b2d4da5's one-piece tibia


def _at(loc, x, y, z):
    """A point given in loc's frame, in the tibia frame."""
    return (loc * Location((x, y, z))).position


def _same_frame(a, b):
    assert tuple(a.position) == pytest.approx(tuple(b.position))
    assert tuple(a.x_axis.direction) == pytest.approx(tuple(b.x_axis.direction))
    assert tuple(a.z_axis.direction) == pytest.approx(tuple(b.z_axis.direction))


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
    assert fits_bed({"tibia": tibia, "cap": cap}[which])


def test_nut_walls_and_bom(tibia):
    """The yoke carries the joint's two bolts and no nut: theirs sit in the shank, with its cap bolt's."""
    shank = tibia_shank.build()
    assert tibia.nuts == 0 and tibia.nut_pockets == [] and tibia.washers == 2
    assert nut_wall_violations(shank.solid, shank.nut_pockets) == []
    assert shank.nuts == len(shank.nut_pockets) == 3


def test_part_registry(tibia, cap):
    from cad import parts
    assert parts.PART_COUNTS["tibia"] == 6 and parts.PART_COUNTS["foot_cap"] == 6
    assert parts.PART_COUNTS["tibia_shank"] == 6
    built = parts.build_all()
    assert built["tibia"] is tibia and built["foot_cap"] is cap and built["tibia_shank"] is tibia_shank.build()
    assert tibia.material == P.LEG_MATERIAL and tibia.print_class == "link"


def test_contact_point_on_cap_surface(cap):
    c = cap.datums["foot_centre"]
    assert cap.solid.is_inside(c - Vector(0, 0, P.FOOT_R - 0.5))
    assert not cap.solid.is_inside(c - Vector(0, 0, P.FOOT_R + 0.5))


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
        assert not tibia.solid.is_inside(hole(r + P.HORN_SCREW_CLEAR / 2 - 0.05, g.horn_h + 0.5))      # snug: its edge
        assert tibia.solid.is_inside(hole(r + P.HORN_SCREW_CLEAR / 2 + 0.05, g.horn_h + 0.5))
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
    s = femur_mod.pitch_stack(P.STS3215_GEOM)
    c = tibia.datums["knee_bearing"].position
    assert not tibia.solid.is_inside(c)
    assert tibia.solid.is_inside(c + Vector(0, 0, -(P.BRG_OD / 2 + 1.5)))
    assert s.lip_in - s.idler_cheek_out == pytest.approx(P.MIN_WALL)
    assert probe_misses(tibia, tibia_mod.lip_probes()) == []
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
    assert probe_misses(tibia, tibia_mod.flank_probes()) == []


@pytest.mark.parametrize("knee_deg", sorted(set(range(30, 161, 10)) | {33}))
def test_tibia_clears_femur_end(tibia, cap, femur, knee_deg):
    """The tibia link (yoke, shank and cap) posed about the knee axis at sim tibia = knee_deg - 90 vs the femur and the
    knee STS3215 (33: the gait's deepest fold)."""
    assert tibia_mod.femur_end_overlaps(knee_deg) == []


@pytest.mark.parametrize("end", [0, 1])
def test_knee_range_is_physically_clear(tibia, cap, femur, end):
    """R26: both ends of KNEE_RANGE_DEG (which the sim's tibia_range_deg derives from) are poses
    where the tibia link clears the femur and the knee STS3215."""
    assert tibia_mod.femur_end_overlaps(P.KNEE_RANGE_DEG[end]) == []


@pytest.mark.parametrize("shift", [-P.PITCH_ASSY_CLEAR / 2, P.PITCH_ASSY_CLEAR / 2])
def test_knee_insertion_path_is_clear(shift):
    """R19 (b), R22: the tibia, its shank bolted on and its cap fitted, at KNEE_INSERT_DEG, slides along
    KNEE_INSERT_DIR from clear of the femur to seated without touching the femur or the knee STS3215 (horn on; its
    centre screw goes in last), anywhere in its axial play: shifted half of PITCH_ASSY_CLEAR either way along the knee
    axis."""
    assert tibia_mod.insertion_overlaps(shift) == []


# --- the yoke ---

def test_cable_clip(tibia):
    """A zip-tie tunnel through a boss on the idler wall's outer face below the knee (the clip
    point), running front to back, outside the clevis."""
    slot_w, slot_h, _ = P.FEMUR_TIE_SLOT
    z = P.TIBIA_CLIP_Z
    y_wall = tibia_mod.wall_half_width(-z)                               # idler wall's outer face
    fx, bx = tibia_mod.front_x(z), tibia_mod.front_x(z, tibia_mod.back_dist())
    for x in (fx - 0.5, (fx + bx) / 2, bx + 0.5):
        assert not tibia.solid.is_inside(Vector(x, y_wall + slot_w / 2, z))                # tunnel
        assert tibia.solid.is_inside(Vector(x, y_wall + slot_w + P.MIN_WALL / 2, z))      # bar
        assert tibia.solid.is_inside(Vector(x, y_wall - P.TIBIA_WALL_T / 2, z))           # wall
    assert tibia.solid.is_inside(Vector((fx + bx) / 2, y_wall + slot_w / 2, z + slot_h / 2 + P.MIN_WALL / 2))
    assert -P.TIBIA_KNEE_R - 25.0 < z < -P.TIBIA_KNEE_R                  # near the knee, off the cheek


def test_yoke_front_face_is_its_bed_and_leans(tibia):
    a = tibia_mod.bed_angle()
    assert tibia_mod.front_x(0.0) == pytest.approx(P.TIBIA_HALF_D / math.cos(a))
    assert tibia_mod.front_x(-P.TIBIA_JOINT_S) == pytest.approx(22.0, abs=1e-6)


def _section(s):
    """The axis point, its tangent and the section's +x (square to the axis) at s."""
    p, t = tibia_mod.axis_point(s), tibia_mod.axis_tangent(s)
    return p, t, Vector(-t.Z, 0.0, t.X)


@pytest.mark.parametrize("s", [57.0, 64.0, 71.0, 84.0])                # below the side windows (s 20-55)
def test_side_walls_sweep_symmetrically(tibia, s):
    w = tibia_mod.wall_half_width(s)
    p, _, n = _section(s)
    for side in (-1, 1):
        assert tibia.solid.is_inside(p + n * 6.0 + Vector(0, side * (w - 0.3), 0))
        assert not tibia.solid.is_inside(p + n * 6.0 + Vector(0, side * (w + 0.3), 0))
    assert tibia_mod.wall_half_width(P.TIBIA_JOINT_S) == pytest.approx(tibia_shank.half_width(P.TIBIA_JOINT_S))


def test_seam_is_flush_and_parts_dont_overlap(tibia):
    shank = tibia_shank.build()
    assert paths.hits(tibia.solid, shank.solid) <= P.COLLISION_VOL
    s = P.TIBIA_JOINT_S
    p, t, n = _section(s)
    w, d = tibia_shank.half_width(s), tibia_shank.half_depth(s)
    for x, y in ((d - 0.3, 0.0), (-(d - 0.3), 0.0), (0.0, w - 0.3), (0.0, -(w - 0.3))):
        q = p + n * x + Vector(0, y, 0)                               # on the seam plane, 0.3 in from each face
        assert tibia.solid.is_inside(q - t * 0.3) and shank.solid.is_inside(q + t * 0.3)


def test_joint_bolts(tibia):
    heads = tibia.datums["joint_bolts"]
    assert len(heads) == 2 and (heads[0].position - heads[1].position).length >= 12.0
    assert tibia.nuts == 0 and len(tibia.screws) == 2
    assert tibia_shank.build().nuts == 3 and len(tibia_shank.build().nut_pockets) == 3
    for h in heads:                                                   # along the axis, toward the shank
        assert h.z_axis.direction.dot(tibia_mod.axis_tangent(P.TIBIA_JOINT_S)) > 0.999


def test_joint_bolts_clamp_the_end_block_to_the_shank(tibia):
    """Each head sits on its washer on the end block's upper face (s 78.8), inside the channel; its clearance hole runs
    through the block to the seam, on the shank's bolt axis; the screw spans the block, the washer and the shank to its
    nut and past it."""
    shank = tibia_shank.build()
    s0, s1 = tibia_mod.end_block()
    assert (s0, s1) == pytest.approx((P.TIBIA_JOINT_S - P.TIBIA_END_BLOCK, P.TIBIA_JOINT_S))
    for head, nut in zip(tibia.datums["joint_bolts"], shank.nut_pockets[1:]):
        d = head.z_axis.direction
        face = head.position + d * P.M3_WASHER_T                     # the block's upper face, under the washer
        p, t, _ = _section(s0)
        assert (face - p).dot(t) == pytest.approx(0.0, abs=1e-6)
        assert not tibia.solid.is_inside(face - d * 0.2)              # room for the washer and head above
        assert tibia.solid.is_inside(_at(head, P.M3_WASHER_OD / 2 - 0.3, 0, P.M3_WASHER_T + 0.3))   # the seat
        for z in (P.M3_WASHER_T + 0.5, P.M3_WASHER_T + 4.0):
            assert not tibia.solid.is_inside(_at(head, 0, 0, z))       # the clearance hole
        off = nut.position - head.position
        assert (off - d * off.dot(d)).length == pytest.approx(0, abs=1e-6)   # coaxial with the shank's nut
        grip = off.dot(d) - P.M3_NUT_DEPTH
        assert grip + P.M3_NUT_H + P.M3_PROTRUDE <= min(tibia.screws) + 1e-9


def test_joint_bolts_reachable(tibia):                                # Review Focus 1
    key_paths = tibia_mod.joint_key_paths()
    assert len(key_paths) == 2
    assert all(paths.hits(k, tibia.solid) < P.CLEAR_VOL for k in key_paths)


def test_key_pocket_takes_the_shanks_key(tibia):
    """The shank's locating key stands in the end block's pocket, FIT_SLIP round it: the pocket is open just outside
    the key's sides and the block is whole beyond."""
    s = P.TIBIA_JOINT_S
    p, t, n = _section(s)
    kl, kw, kh = P.TIBIA_JOINT_KEY
    free = (n + Vector(0, 1, 0)).normalized()                         # along the key
    across = t.cross(free).normalized()
    for x in (0.0, kl / 2 - 0.5):
        for sgn in (-1, 1):
            q = p - t * (kh / 2) + free * x
            assert not tibia.solid.is_inside(q + across * sgn * (kw / 2 + P.FIT_SLIP / 4))
            assert tibia.solid.is_inside(q + across * sgn * (kw / 2 + P.FIT_SLIP / 2 + 0.5))


def test_key_pocket_floor_keeps_min_wall(tibia, monkeypatch):
    """Fix round 1: the end block (TIBIA_END_BLOCK 6.2, lightened from 8) leaves MIN_WALL between the key pocket's floor
    and the washers' face: open just short of the floor, solid from it to MIN_WALL behind it along the axis. build()
    refuses a block too short for that."""
    p, t, _ = _section(P.TIBIA_JOINT_S)
    floor = tibia_mod.key_pocket_depth()
    assert floor == pytest.approx(P.TIBIA_JOINT_KEY[2] + P.FIT_SLIP / 2)
    assert not tibia.solid.is_inside(p - t * (floor - 0.05))           # the pocket
    for d in (0.05, P.MIN_WALL / 2, P.MIN_WALL - 0.05):                 # its floor's wall
        assert tibia.solid.is_inside(p - t * (floor + d))
    s0, _ = tibia_mod.end_block()
    assert (p - tibia_mod.axis_point(s0)).dot(t) - floor >= P.MIN_WALL
    monkeypatch.setattr(P, "TIBIA_END_BLOCK", 6.0)                     # 6.04 along the axis: 2.89 behind the floor
    with pytest.raises(ValueError, match="key's pocket"):
        tibia_mod.build.__wrapped__()                                 # uncached: the real yoke stays as it is


def test_joint_bolts_engage_their_nuts_and_run_clear(tibia):
    """Fix round 1: with the heads at s 78.8 (the end block 6.2), each joint bolt's BOM length still runs through its
    nut and M3_PROTRUDE past it, and from its head to its tip it runs clear of both pieces (the washer's room, the
    clearance holes, the nut slot and the shank's bore on through its top block): it neither bottoms out nor pokes into
    anything."""
    shank = tibia_shank.build()
    r = P.M3_CLEAR / 2 - 0.15                                         # inside the hole's wall, outside the thread
    for head, nut, screw in zip(tibia.datums["joint_bolts"], shank.nut_pockets[1:], tibia.screws):
        d = head.z_axis.direction
        seat = (nut.position - head.position).dot(d) - P.M3_NUT_DEPTH  # the nut's bearing face, from the head
        assert screw >= seat + P.M3_NUT_H + P.M3_PROTRUDE
        n = int(screw / 0.25)
        for k in range(n + 1):
            for x, y in ((0, 0), (r, 0), (-r, 0), (0, r), (0, -r)):
                q = _at(head, x, y, screw * k / n)
                assert not tibia.solid.is_inside(q) and not shank.solid.is_inside(q), (screw * k / n, x, y)


def test_shank_rides_in_every_sweep(monkeypatch):                     # Review Focus 3
    links = leg.link_solids()
    assert [label for label, _ in links["tibia"]] == ["tibia", "tibia_shank", "foot_cap"]
    block = Box(30, 30, 30).moved(Location((0, 0, -15)))              # round the knee, where the femur folds in
    monkeypatch.setattr(leg, "link_solids", lambda: dict(links, tibia=links["tibia"] + [("probe_block", block)]))
    assert any(part == "probe_block" for part, _, _ in tibia_mod.femur_end_overlaps(P.TIBIA_FOLD_DEG))


def test_windows_are_open(tibia):
    """One rounded triangle in each side wall (s 20-55; the idler wall's stops short of the cable clip) and two in the
    front web (s 20-40, 47-70)."""
    pts = tibia_mod.window_points()
    assert len(pts["sides"]) == 2 and len(pts["web"]) == 2
    assert not [q for group in pts.values() for q in group if tibia.solid.is_inside(q)]


def test_edges_rounded_and_chamfered(tibia):
    """Spec 7.5: the front face's long edges (the bed side) chamfered TIBIA_BED_CHAMFER at 45 deg, the walls' back
    outer edges (print-top) rounded TIBIA_EDGE_R, down the walls and over the end block."""
    assert (P.TIBIA_BED_CHAMFER, P.TIBIA_EDGE_R) == (1.0, 2.0)          # the probes below are for these
    for s in (40.0, 81.0):
        p, _, n = _section(s)
        w = tibia_mod.wall_half_width(s)
        front, back = tibia_mod.section_faces(s)
        for su, face in ((1, front), (-1, back)):
            for sy in (-1, 1):
                at = lambda a, b: p + n * (face - su * a) + Vector(0, sy * (w - b), 0)   # noqa: E731  a, b in
                assert not tibia.solid.is_inside(at(0.3, 0.3)), (s, su, sy)            # the corner is taken off
                assert tibia.solid.is_inside(at(0.6, 0.6)), (s, su, sy)
                # 0.15 in from the face, 1.2 from the wall's outer face: past a 1 mm chamfer, inside an R2 round
                assert tibia.solid.is_inside(at(0.15, 1.2)) == (su > 0), (s, su, sy)


def test_prints_on_its_front_face(tibia):
    """On its front face: the face tangent to the hub, the hub resting on the bed along a line; the cheek round ends
    meet the bed at no more than PRINT_OVERHANG_DEG."""
    pl = tibia.print_location
    ux, uz = _up()
    down = (pl * Location((-ux, 0, -uz))).position - pl.position
    assert tuple(down) == pytest.approx((0, 0, -1))                      # the front face's normal faces the bed
    assert first_layer_area(tibia) > 2000                                # mm^2 on the bed
    a = tibia_mod.bed_angle()
    n = Vector(math.cos(a), 0, math.sin(a))
    assert tibia_mod.front_x(0.0) * math.cos(a) == pytest.approx(P.TIBIA_HALF_D)
    bb = tibia.solid.moved(pl).bounding_box()
    assert bb.min.Z == pytest.approx(0, abs=1e-6)
    s, loc = femur_mod.pitch_stack(P.STS3215_GEOM), tibia.datums["knee_servo"]
    y_hub = _at(loc, 0, 0, (s.hub_face + s.horn_cheek_in) / 2).Y
    hub_low = (pl * Location(tuple(n * P.TIBIA_HALF_D + Vector(0, y_hub, 0)))).position
    assert hub_low.Z == pytest.approx(0, abs=1e-6)                      # the hub rests on the bed
    assert P.TIBIA_HALF_D / P.TIBIA_KNEE_R <= math.cos(math.radians(P.PRINT_OVERHANG_DEG)) + 1e-9


@pytest.mark.parametrize("which", ["tibia", "cap"])
def test_prints_without_supports(tibia, cap, which):
    part = {"tibia": tibia, "cap": cap}[which]
    assert overhangs(part) == []


# --- the two-piece tibia in the leg ---

def _knee_inertia(*names):
    solids = dict(leg.link_solids()["tibia"])
    out = 0.0
    for n in names:
        i = mass_report.solid_inertial(solids[n], mass_report._density(n))
        out += i.inertia[1] + i.mass * (i.com[0] ** 2 + i.com[2] ** 2)
    return out


def test_tibia_mass_and_swing():
    """Spec 7.2 and 8, met at 180 mm: lighter than the one-piece tibia's 77.9 g (about 57 g asked) and about 30 % easier
    to swing about the knee. The 210 mm tibia (R67) stays lighter, 67.6 g, but swings 11 % harder than the one-piece
    180 mm one: R67 trades that for the knee servo's load, which is mostly its rotor's reflected inertia (0.028 kg m^2,
    40 times the tibia's). Pinned here, so a change that adds to either shows."""
    grams = mass_report.part_mass_g("tibia") + mass_report.part_mass_g("tibia_shank")
    assert grams < 77.9 and grams <= 68.0                             # 67.6 (61.x at 180 mm)
    assert _knee_inertia("tibia", "tibia_shank") <= 1.12 * TODAY_KNEE_INERTIA   # 1.11 (under 0.8 at 180 mm)


def test_lc_rows_with_the_two_piece_tibia():
    rows = {r.name: r for r in checks.stiffness_checks()}
    for name in (checks.LC2_STRENGTH_ROW, checks.LC3_STRENGTH_ROW, checks.BUCKLING_ROW, checks.JOINT_ROW):
        assert rows[name].hard and rows[name].ok, rows[name].value
    t = {r.s: r for r in stiffness.link_tables()["tibia"]}
    assert any(r.source == "lattice" for r in t.values())


def test_lc1_along_within_the_target():
    """Ruling 1's condition, the redesign spec's goal (s1, s4): LC1's foot deflection along its force within
    DEFLECTION_TARGET (0.5 mm) in both stances checked; the hard row holds it to DEFLECTION_MAX."""
    lc1 = {r.case.stance: r.along_mm for r in stiffness.case_results() if r.case.kind == "LC1"}
    assert set(lc1) == set(stiffness.STANCES_CHECKED) == {"walk", "low"}
    for stance, mm in lc1.items():
        assert 0.0 < mm <= P.DEFLECTION_TARGET, (stance, mm)


def test_joint_load_is_the_bolts_couple():
    """Each bolt's share at the seam: the in-plane and sideways moments as couples of the two bolts, and half the axial
    force; the bearing under its nut (the hex less the hole) and its washer (the round less the hole)."""
    import numpy as np
    from cad import loads
    case = next(c for c in stiffness.cases() if c.kind == "LC3")
    j = tibia_mod.joint_load(case)
    p, e = stiffness.link_point(case.stance, "tibia", P.TIBIA_JOINT_S)
    m_in, m_lat, _ = stiffness.section_loads(p, e, loads.leg_plane(case.stance).contact, np.array(case.force),
                                             case.lateral)
    bx, by = P.TIBIA_JOINT_BOLT
    want = abs(m_in) / (2 * bx) + abs(m_lat) / (2 * by) + abs(float(np.dot(case.force, e))) / 2
    assert j.bolt_n == pytest.approx(want)
    hole = math.pi * P.M3_CLEAR**2 / 4
    assert j.nut_bearing_mpa == pytest.approx(want / (math.sqrt(3) / 2 * P.M3_NUT_S**2 - hole))
    assert j.head_bearing_mpa == pytest.approx(want / (math.pi * P.M3_WASHER_OD**2 / 4 - hole))
