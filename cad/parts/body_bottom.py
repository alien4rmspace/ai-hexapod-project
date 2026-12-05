"""Body bottom plate: the floor of the body, the six coxa STS3215s' footing and their yaw holder arm.

Body frame (cad.body). One flat ASA sheet on `cad.body.plate_outline`, z -11.85 .. -4.85.
- At each hip it is the yaw stack's holder arm (pitch_stack(STS3215_GEOM) on end): a closed M3 hole
  for the coxa idler axle on the hip axis through the stack's spacer boss (PITCH_SPACER_D standing
  PITCH_AXIAL_GAP under the plate, the 623's inner race clamped on it), and the axle's nut in a
  side-loaded slot inside the plate (`axle_nut_slot`, R21: captured on both faces by the stack's
  2.1 mm, its channel running out along the leg to the plate's edge, so the nut goes in with the coxa
  servo fitted and before the bracket goes on). The plate owns the six M3 x 10 axles and their nuts
  (grip 7.1, head on the bracket's clamped 623 inner race).
- Each coxa servo's far end stands on a pad (body_servo_pad) round its bottom case screws, which come
  up from below through clearance for their heads in the plate.
- Bus cable (cad.body.lead_routes): under the servo's connector a window through the plate, where both
  plugs go on from below with the servo seated. Plug 0's lead (the coxa lead) turns in the window, out
  past the servo's -y flank, and lies on the plate's top along that flank to a zip-tie slot pair
  through the plate past the servo's near end; the strap runs flush in a TIE_STRAP_RECESS channel in
  the underside (the bracket's idler arm passes 1.15 mm below). Plug 1's lead (the body's bus) runs
  inward in a groove (FEMUR_CABLE_GROOVE x BUS_CABLE_W) under the servo and its pad to BODY_LEAD_EXIT_X.
- The walls (the top plate's, cad.body_walls) stand on it, an M3 up from below into each foot boss's nut slot
  through a clearance hole (`wall_bolt_holes`), its head counterbored flush (spec 2026-12-02 §2); a post's (a bolt
  the wall search cut the wall from, kept for the part it holds: Task 9c) alike. A cut segment's other foot bolts
  go with it, holes, counterbores, screws and their nuts. No keys or
  grooves: the holes let the plate settle on the six coxa axles before the bolts are tightened (README Body
  step 11). The plate owns the screws, the top plate the nuts.
- The battery bay (BATT_W + 2 BATT_CLEAR wide, from BATT_BAY_FRONT_X back to the rear edge) carries the
  battery rail (Task 12): each of its four fixing bolts comes up through a slot over the rail's travel
  (BATT_X_MIN .. BATT_X_MAX), its head in a counterbored slot flush with the underside.
- The BNO085 (Task 12) sits on the floor near the centre: two M3 down through its board into nut pockets
  in the underside.
- The fuse (spec 2026-12-02 section 4a) stands on its panel (cad.parts.fuse_panel) in an opening under it
  (`fuse_opening`: its footprint and the panel's tie tabs, FIT_SLIP each side), BODY_BOTTOM_RIM and more ahead of the
  XT60's finger opening (`xt60_opening`); both are cut through explicitly. The panel's four bolts come up through the
  plate into nut pockets opening on its top face; the plate is full thickness over the panel.
- The skin (spec 2026-12-02 section 4, Task 9): full thickness only in each hip's core (`cad.body.hip_core`: the
  yaw stack's features, BODY_HIP_CORE_MARGIN round each), under the arm pad's footprint, in a pad round each wall
  bolt's and rail slot's counterbore, under the BNO085, over the fuse panel's lap, and along its BODY_BOTTOM_RIM rim
  and webs (y = 0, across the middle, the rail's bolt lines); elsewhere (`_thin`) its underside steps up to leave
  BODY_BOTTOM_THIN. Isogrid lightening windows (`_windows`) go only in the zones BODY_BOTTOM_WINDOW_ZONES names (the
  stiffness check's window search kept every zone), BODY_BOTTOM_RIM in from the plate's edge and between windows,
  MIN_WALL off the full-thickness zones, the rail's bolt lines, the hips' keep zones (`cad.body.hip_keep`), the walls
  and the openings. Nothing but the bosses stands below the underside, and nothing stands on the top face.
Print pose: on its flat top face, without supports: the bosses, the counterbores, the strap channels
and the thinned areas open upward; the nut slots, the lead groove and the counterbore steps are short
bridges.
"""
from __future__ import annotations

import functools

from build123d import Face, Kind, Location, Part, offset

from cad import body, body_walls, vendor_parts
from cad import params as P
from cad.fasteners import NutSlot, clearance_hole, counterbore, nut_pocket, nut_slot, screw_length
from cad.part import BuiltPart
from cad.parts import battery_rail, body_servo_pad, coxa_bracket
from cad.parts.coxa_bracket import _zcyl
from cad.parts.femur import _EPS, _OVER, _at, _box, _frame, pitch_stack


def _local_nut_slot() -> NutSlot:
    """The coxa axle's nut slot in the leg frame: on the hip axis, +z toward the screw head (down), its
    channel along the leg's +x (against COXA_INSERT_DIR) out to the plate's edge."""
    s = pitch_stack(P.STS3215_GEOM)
    out = tuple(-c for c in P.COXA_INSERT_DIR)
    return NutSlot(_frame((0, 0, P.COXA_SERVO_Z + s.nut_slot_in), (0, 0, -1), out))


def tie_slots(leg: str) -> list[Face]:
    """The body-side coxa lead tie's two slots through the plate at a hip, plan rectangles in the body frame."""
    slot_w, slot_h, off = P.FEMUR_TIE_SLOT
    x, y = P.COXA_LEAD_TIE_X, P.COXA_LEAD_Y
    return [body._rect(x - slot_w / 2, x + slot_w / 2, y + sy * off - slot_h / 2, y + sy * off + slot_h / 2)
            .moved(body.hip_location(leg)) for sy in (-1, 1)]


def tie_slot_edge_wall(leg: str) -> float:
    """mm of plate between the hip's tie slots and the plates' outer edge (negative: a slot off the plate); it must be
    MIN_WALL (LF's -y side faces the bed-trimmed front edge). test_body and cad.checks.run_all check it."""
    edge = body.plate_outline().outer_wire()
    return min(s.distance_to(edge) * (1.0 if body.plate_outline_contains(s.center()) else -1.0) for s in tie_slots(leg))


def plug_window_edge_wall(leg: str) -> float:
    """mm of plate between the hip's coxa plug window and the plates' outer edge; negative, how far a corner of the
    window lies off the plate (0 where it meets the edge). It must be BODY_PLUG_WINDOW_WALL: the lobe that holds the
    coxa idler axle joins the plate on both sides of the window. test_body and cad.checks.run_all check it."""
    loc = body.hip_location(leg)
    w0, w1, v0, v1 = body.plug_window_xy()
    corners = [(loc * Location((x, y, 0.0))).position for x in (w0, w1) for y in (v0, v1)]
    edge = body.plate_outline().outer_wire()
    off = [edge.distance_to(p) for p in corners if not body.plate_outline_contains(p)]
    if off:
        return -max(off)
    return body.plug_window().moved(loc).outer_wire().distance_to(edge)


def axle_nut_slot(leg: str) -> NutSlot:
    """The coxa axle's nut slot at that hip, body frame."""
    return NutSlot(body.hip_location(leg) * _local_nut_slot())


@functools.cache
def _hip_cuts() -> Part:
    """Everything cut at a hip, leg frame: the axle hole and nut slot, the plug window, the two lead
    paths, the coxa lead's tie and its strap channel, the case screws' holes and counterbores."""
    s = pitch_stack(P.STS3215_GEOM)
    z0, z1 = body.bottom_z()
    servo = coxa_bracket.build().datums["coxa_servo"]
    z_boss = P.COXA_SERVO_Z + s.boss_end
    cuts = [_zcyl(P.M3_CLEAR / 2, z_boss - _OVER, z1 + _OVER),
            nut_slot(P.COXA_SPINE_X + _OVER).moved(_local_nut_slot())]

    # plug window round the connector (BUS_PLUG_WINDOW), through, run out past the servo's -y flank to
    # the coxa lead's line; the body lead's groove from it inward under the servo
    w0, w1, v0, v1 = body.plug_window_xy()
    c = P.BUS_CABLE_W / 2
    cuts.append(_box(w0, w1, v0, v1, z0 - _OVER, z1 + _OVER))
    cuts.append(_box(P.BODY_LEAD_EXIT_X - P.BUS_LEAD[1], w0 + _EPS, -c, c, z1 - P.FEMUR_CABLE_GROOVE, z1 + _OVER))

    # the coxa lead's tie: a slot pair through the plate either side of its line, the strap's channel
    # between them in the underside
    slot_w, slot_h, off = P.FEMUR_TIE_SLOT
    x, y = P.COXA_LEAD_TIE_X, P.COXA_LEAD_Y
    for sy in (-1, 1):
        cuts.append(_box(x - slot_w / 2, x + slot_w / 2, y + sy * off - slot_h / 2, y + sy * off + slot_h / 2,
                         z0 - _OVER, z1 + _OVER))
    cuts.append(_box(x - slot_w / 2, x + slot_w / 2, y - off, y + off, z0 - _OVER, z0 + P.TIE_STRAP_RECESS))

    # bottom case screws: up through the plate (clearance for their heads) into the servo pad
    for h in body_servo_pad.screw_holes():
        p = _at(servo, *h)
        cuts.append(_zcyl(P.SERVO_SCREW_CBORE_D / 2, z0 - _OVER, z1 + _OVER, p.X, p.Y))
    out = cuts[0]
    for cut in cuts[1:]:
        out += cut
    return Part(out.wrapped)


def rail_slots() -> list[tuple[float, float, float]]:
    """The battery rail's fixing slots (Task 12): (x0, x1, y) of each bolt's axis over the travel, body frame."""
    return [(P.BATT_X_MIN + x, P.BATT_X_MAX + x, y) for x, y in battery_rail.bolt_points()]


def imu_holes() -> list[tuple[float, float]]:
    """The BNO085's two mounting holes (Task 12), body frame."""
    x, y, *_ = P.COMPONENT_POS["bno085"]
    return [(x + sx * P.BNO085_HOLE_PITCH / 2, y) for sx in (-1, 1)]


def wall_bolt_holes() -> list[tuple[float, float]]:
    """The walls' foot bolts' axes (x, y), body frame: each an M3 up through the plate into its foot boss's nut slot
    (cad.parts.body_top.wall_nut_slot)."""
    return [(b.x, b.y) for b in body_walls.bolt_points() if b.kind == "foot"]


@functools.cache
def wall_bolt_cutter() -> Part:
    """The foot bolts' cuts in the plate: at each a clearance hole through it and the head's counterbore, flush with
    the underside."""
    z0, z1 = body.bottom_z()
    out = None
    for x, y in wall_bolt_holes():
        at = Location((x, y, z0 - _OVER))
        cut = clearance_hole(z1 - z0 + 2 * _OVER).moved(at) + counterbore(P.M3_HEAD_H + _OVER).moved(at)
        out = cut if out is None else out + cut
    return Part(out.wrapped)


def fuse_seat(grow: float) -> Face:
    """The fuse's footprint at COMPONENT_POS with a tab out of each long side at its middle (FUSE_PANEL_NOTCH, where
    the panel's tie slots go), grown by `grow` all round (plan, body frame)."""
    fx, fy, *_ = P.COMPONENT_POS["fuse"]
    length, w, _ = P.VENDOR["fuse"].size
    a, d = P.FUSE_PANEL_NOTCH
    g = grow
    out = body._rect(fx - length / 2 - g, fx + length / 2 + g, fy - w / 2 - g, fy + w / 2 + g)
    for sy in (-1, 1):
        out = out.fuse(body._rect(fx - a / 2 - g, fx + a / 2 + g, *sorted((fy, fy + sy * (w / 2 + d + g)))))
    return body._one(out)


def fuse_opening() -> Face:
    """The floor's opening under the fuse (plan, spec section 4a): its footprint and the panel's tie tabs, FIT_SLIP
    each side; the fuse panel (cad.parts.fuse_panel) closes it from below."""
    return fuse_seat(P.FIT_SLIP)


def xt60_opening() -> Face:
    """The XT60's finger opening (plan): cad.body.xt60_reach_hits' reach box over the rail's travel, the body's socket
    XT60_FINGER either side, from the pack fully back to fully forward."""
    boxes = [vendor_parts.load("xt60").solid.moved(Location((P.VENDOR["xt60"].size[0], 0, 0))
                                                   * body.component_location("xt60", bx)).bounding_box()
             for bx in (P.BATT_X_MIN, P.BATT_X_MAX)]
    return body._rect(min(b.min.X for b in boxes), max(b.max.X for b in boxes),
                      min(b.min.Y for b in boxes) - P.XT60_FINGER, max(b.max.Y for b in boxes) + P.XT60_FINGER)


def _slot(x0: float, x1: float, y: float, d: float, z0: float, z1: float) -> Part:
    """A round-ended slot d wide along x, its axis x0 .. x1 at y, z0 .. z1."""
    return _box(x0, x1, y - d / 2, y + d / 2, z0, z1) + _zcyl(d / 2, z0, z1, x0, y) + _zcyl(d / 2, z0, z1, x1, y)


def _solid_zones() -> list[Face]:
    """Where the plate keeps its full thickness inside its rim (plan; spec 2026-12-02 section 4): each hip's core
    (cad.body.hip_core); the arm pad's footprint (brief section 6, cad.body.arm_pad_problems: the arm's loads reach
    it through the pad's walls); a pad round each wall bolt and along each of the battery rail's slots, its
    counterbore (M3_HEAD_D + FIT_SLIP) and BODY_BOTTOM_RIM round it; under the BNO085 and BODY_BOTTOM_RIM round it (its
    nut pockets); and over the fuse panel's lap (cad.parts.fuse_panel.outline: the floor round its opening, its bolts'
    nut pockets)."""
    from cad.parts import fuse_panel                                   # it imports this module
    rim = P.BODY_BOTTOM_RIM
    keep = [f.moved(body.hip_location(n)) for n in body.LEG_NAMES for f in body.hip_core()]
    a = P.ARM_PAD_HALF
    keep.append(body._rect(P.ARM_PAD_X - a, P.ARM_PAD_X + a, -a, a))
    c = (P.M3_HEAD_D + P.FIT_SLIP) / 2 + rim
    keep += [body._rect(x - c, x + c, y - c, y + c) for x, y in wall_bolt_holes()]
    keep += [body._rect(sx0 - c, sx1 + c, y - c, y + c) for sx0, sx1, y in rail_slots()]
    keep.append(fuse_panel.outline())
    ix, iy, _ = P.VENDOR["bno085"].size
    x, y, *_ = P.COMPONENT_POS["bno085"]
    return keep + [body._rect(x - ix / 2 - rim, x + ix / 2 + rim, y - iy / 2 - rim, y + iy / 2 + rim)]


def _rail_webs() -> list[Face]:
    """Strips along the battery rail's two bolt lines (Task 12), from the rear edge to the bay's front, tying the slots'
    pads in: the rail's bars bear on them."""
    rim = P.BODY_BOTTOM_RIM
    return [body._rect(P.BODY_REAR_X - _OVER, P.BATT_BAY_FRONT_X + rim, y - rim / 2, y + rim / 2)
            for y in sorted({y for _, y in battery_rail.bolt_points()})]


def _webs() -> list[Face]:
    """Strips the plate keeps whole and full thickness: along y = 0 and across the middle (cad.body.cross_webs), and
    along the rail's bolt lines (`_rail_webs`)."""
    return body.cross_webs(P.BODY_BOTTOM_RIM) + _rail_webs()


def _windows() -> list[Face]:
    """Isogrid lightening windows (plan, cad.body.isogrid_windows) in the zones BODY_BOTTOM_WINDOW_ZONES names
    (cad.body.window_zones; BR37): BODY_BOTTOM_RIM in from the plate's edge, BODY_BOTTOM_RIM ribs between them,
    MIN_WALL off the full-thickness zones (the hip cores, the pads, the IMU, the fuse panel's lap), the rail's bolt
    lines, the two openings and the walls' footprints, and off each hip's keep zone, which carries its own MIN_WALL
    (the hub slot, the nut slot's channel and the coxa lead's tie stay whole). The isogrid's ribs stand in for the
    cross webs where it goes."""
    if not P.BODY_BOTTOM_WINDOW_ZONES:
        return []
    zones = body.window_zones("body_bottom")
    keep = _solid_zones() + _rail_webs() + [xt60_opening(), fuse_opening()]
    keep += [body._rect(w.x0, w.x1, w.y0, w.y1) for w in body_walls.walls()]
    hips = [body.hip_keep(P.BODY_HIP_MARGIN, leads=True).moved(body.hip_location(n)) for n in body.LEG_NAMES]
    region = body.window_region([f for name in P.BODY_BOTTOM_WINDOW_ZONES for f in zones[name]],
                                body.plate_outline(), P.BODY_BOTTOM_RIM, keep, hips)
    return [w for r in region
            for w in body.isogrid_windows(r, P.BODY_ISOGRID_PITCH, P.BODY_BOTTOM_RIM, P.BODY_WINDOW_FILLET_R)]


def _thin() -> list[Face]:
    """Where the plate's underside steps up to leave BODY_BOTTOM_THIN (plan; spec 2026-12-02 section 4): inside its
    BODY_BOTTOM_RIM rim, off the full-thickness zones, the webs and the XT60's finger opening (cut through), opened by
    BODY_BOTTOM_THIN_MIN_W / 2 so no sliver of pocket is left (cad.body.opened), however small a pocket is. The windows
    are cut through it."""
    out = list(offset(body.plate_outline(), amount=-P.BODY_BOTTOM_RIM, kind=Kind.ARC).faces())
    for k in _solid_zones() + _webs() + [xt60_opening()]:
        out = [piece for f in out for piece in body.faces(f.cut(k))]
    return [g for f in out for g in body.opened(f, P.BODY_BOTTOM_THIN_MIN_W / 2)]


@functools.cache
def build() -> BuiltPart:
    from cad.parts import fuse_panel                                   # it imports this module
    z0, z1 = body.bottom_z()
    s = pitch_stack(P.STS3215_GEOM)
    solid = body.prism(body.plate_outline(), z0, z1)
    if (windows := _windows()):
        solid -= body.prism(windows, z0 - _OVER, z1 + _OVER)
    solid -= body.prism(_thin(), z0 - _OVER, z1 - P.BODY_BOTTOM_THIN)
    boss = _zcyl(P.PITCH_SPACER_D / 2, P.COXA_SERVO_Z + s.boss_end, z0 + _EPS)   # the yaw stack's spacer boss
    cuts = _hip_cuts()
    for n in body.LEG_NAMES:
        solid += boss.moved(body.hip_location(n))
    for n in body.LEG_NAMES:
        solid -= cuts.moved(body.hip_location(n))
    # the walls: an M3 up from below into each foot boss, head counterbored flush
    solid -= wall_bolt_cutter()
    # battery rail (Task 12): its fixing bolts come up through slots over the travel, heads counterbored flush
    for x0, x1, y in rail_slots():
        solid -= _slot(x0, x1, y, P.M3_CLEAR, z0 - _OVER, z1 + _OVER)
        solid -= _slot(x0, x1, y, P.M3_HEAD_D + P.FIT_SLIP, z0 - _OVER, z0 + P.M3_HEAD_H)
    # BNO085 (Task 12): two M3 down through the board into nut pockets in the underside
    imu_pockets = []
    for x, y in imu_holes():
        solid -= clearance_hole(z1 - z0 + 2 * _OVER).moved(Location((x, y, z0 - _OVER)))
        solid -= nut_pocket().moved(Location((x, y, z0 - _EPS)))
        imu_pockets.append(Location((x, y, z0)))            # opening on the underside, +z into it
    # the fuse's opening, closed by its panel from below, and the XT60's finger opening: explicit cuts
    solid -= body.prism([fuse_opening(), xt60_opening()], z0 - _OVER, z1 + _OVER)
    # the fuse panel's bolts: up through the plate into nut pockets opening on its top face
    panel_pockets = []
    for x, y in fuse_panel.bolt_points():
        solid -= clearance_hole(z1 - z0 + 2 * _OVER).moved(Location((x, y, z0 - _OVER)))
        solid -= nut_pocket().moved(Location((x, y, z1 + _EPS), (180, 0, 0)))
        panel_pockets.append(Location((x, y, z1), (180, 0, 0)))    # opening on the top face, +z down into it
    solid = Part(solid.wrapped)

    turn = Location((0, 0, 0), (180, 0, 0))                 # print pose: on its top face
    bb = solid.moved(turn).bounding_box()
    print_location = Location((-bb.min.X, -bb.min.Y, -bb.min.Z)) * turn
    bracket = coxa_bracket.build()
    datums = {f"coxa_axle_{n}": body.hip_location(n) * bracket.datums["coxa_axle"] for n in body.LEG_NAMES}
    n_legs = len(body.LEG_NAMES)
    imu_grip = P.BNO085_BOARD_T + (z1 - z0) - P.M3_NUT_DEPTH    # the board, then the floor over the nut
    wall_grip = (z1 - z0) - P.M3_HEAD_H + (P.PITCH_ARM_T - P.M3_NUT_DEPTH) / 2   # the plate over the head, R24's face
    pockets = [axle_nut_slot(n) for n in body.LEG_NAMES] + imu_pockets + panel_pockets
    return BuiltPart(
        name="body_bottom", solid=solid, material=P.BODY_MATERIAL, print_class="frame",
        print_location=print_location, datums=datums,
        screws=([screw_length(s.axle_grip)] * n_legs + [screw_length(imu_grip)] * len(imu_pockets)
                + [screw_length(wall_grip)] * len(wall_bolt_holes())),
        nuts=len(pockets), nut_pockets=pockets,
    )
