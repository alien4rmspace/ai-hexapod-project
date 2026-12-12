"""Body top plate: the six coxa STS3215s' top, their yaw holder plate, the arm pad and the closed box's walls.

Body frame (cad.body). One flat ASA sheet on `cad.body.plate_outline`, z 33.15 .. 37.15, lying on the
coxa housings' tops; its top face stays flat (the brackets' horn arms sweep 1 mm above it).
- At each hip it is the yaw stack's holder plate: the stack's plate_hole_d round the hip axis, slotted
  out along the leg to the plate's edge (R19, `hub_slot` against COXA_INSERT_DIR), so the one-piece
  bracket slides on from outside with both plates and the coxa servo in place.
- The coxa servo's top case screws (the far-end pair, supplied) pass it, counterbored flush with
  SERVO_SCREW_GRIP of plate under their heads; small pads under it fill the housing's recess round
  their mouths, trimmed to the servo.
- Arm pad (the 2026-12-10 arm turntable spec 5.8) at the front centre, round (ARM_PAD_X, 0): the pan turntable
  unit's window (cad.turntable.window) through it, where its carrier and the pan servo hang into the body; the plate
  thickened to ARM_PAD_T under the housing's flange (cad.turntable.flange_outline) less the window, clipped at the
  body's front face (the flange may overhang it, the plate doesn't); an M3_CLEAR hole under each flange bolt
  (`arm_holes`, cad.turntable.flange_bolts) with an M3 nut pocket from the underside, the housing's M3s down into
  them. Its ribs are W2's nose sides either side (ARM_PAD_RIB_Y).
- Cut away over the battery bay (BATT_W + 2 BATT_CLEAR wide, from BATT_BAY_FRONT_X back): the 56 mm
  pack stands taller than the 38 mm between the plates.
- The walls (cad.body_walls, spec 2026-12-02 §2) hang from it to the bottom plate's top face, printed with
  it, W3's door and the arches cut. Their M3s, each into a NutSlot in a boss (`wall_nut_slot`, R21 with R24's
  2.1 mm faces), its channel the way the bolt point says:
  - each foot bolt comes up through the bottom plate (cad.parts.body_bottom owns the screw) into its foot
    boss, its hole up the boss past the screw's end; the nut is this part's. Where the wall search (Task 9c) cut
    a bolt's wall and the bolt holds another part, its boss is a post from the plate to the bottom plate's top
    face, the hole and slot as in a foot boss;
  - each deck post's M3 (Task 12) comes down through the plate into its column's boss in W5 or W6 under
    it (BR24), its hole past the M3 x 40's end;
  - each spare point (approach B) has a clearance hole through the plate into its slot
    (`reserved_nut_slots`): approach A puts no nut or screw in it.
- The openings it keeps (`lead_openings`, spec §4): each body bus lead's riser, the corner legs' in the side
  boxes and the middle legs' in the main box, each passing its far plug; and the battery leads' pass
  (BATT_LEAD_PASS) beside the fuse.
- Isogrid lightening windows (Task 9, `_windows`) only in the zones BODY_TOP_WINDOW_ZONES names (the stiffness
  check's window search kept every zone), BODY_TOP_WEB in from the sheet's edges and between windows, MIN_WALL off
  every fixing (the walls' footprints, every bolt point's boss, the arm pad), the openings and each hip's keep zone,
  and BODY_TOP_WEB off W4 (so the plate stays whole over it). Nothing stands on its top face.
- The leg redesign's Task 9 (spec s7.4, R48): at each hip a cradle round the coxa servo's output end, so its four case
  screws no longer carry its sideways load alone: a cheek hanging from the plate's underside beside each of the
  housing's flat side faces, a crush rib on each (`cradle_ribs`, cad.parts.crush_rib) running along the plate's way
  down onto the servo, its lead-in at the lower end. The ribs are fused on after every cut (`build`, `without_ribs`).
  Open toward the output end, where the hub slot runs out; inside COXA_LOOP_R[0] of the hip axis, clear of the coxa
  lead's loop. On the closed box since R66: no wall or boss stands within 24 mm of a hip axis, so none stands where a
  cheek does, and the cheeks hang free from the sheet as on the spacer-wall body. They print in ASA with the plate.
Print pose: on its top face, walls up, without supports: the pads, the walls and their bosses and the
pad's nut pockets open upward; the arches' roofs and the foot bosses' shoulders slope at
PRINT_OVERHANG_DEG, and the nut slots' roofs and the counterbores' steps are short bridges. The cradles' cheeks stand
up, their ribs upright with their lead-ins on top and their lower ends CRUSH_RIB_H ledges, short bridges (G1).
"""
from __future__ import annotations

import dataclasses
import functools

from build123d import Face, Kind, Location, Part, Plane, offset

from cad import body, body_walls, turntable
from cad import params as P
from cad import vendor_parts
from cad.fasteners import NutSlot, clearance_hole, nut_pocket, nut_slot
from cad.part import BuiltPart
from cad.parts import coxa_bracket, crush_rib, deck
from cad.parts.coxa_bracket import _zcyl
from cad.parts.femur import _EPS, _OVER, _at, _box, _frame, case_screw_holes, hub_slot, pitch_stack


def _top_holes() -> list[tuple[float, float, float]]:
    """The coxa servo's top case holes in use (the far-end pair), servo frame."""
    g = P.STS3215_GEOM
    return [h for h in case_screw_holes(g) if h[2] > -g.body[2] / 2]


def arm_holes() -> list[tuple[float, float]]:
    """The arm pad's bolt holes (x, y), body frame: the pan turntable housing's flange bolts
    (cad.turntable.flange_bolts)."""
    return turntable.flange_bolts()


def _arm_pad() -> Face:
    """The pad's thickened plan (body frame): the housing flange's outline (cad.turntable.flange_outline) on the sheet,
    so clipped at the body's front face where the flange overhangs it. The window is cut through it after the walls
    (`_bare`)."""
    return body._one(body._polygon(turntable.flange_outline()).intersect(_sheet()))


@functools.cache
def _hip_pads() -> Part:
    """The pads filling the housing's recess round the top case screws' mouths, leg frame."""
    zi = body.top_z()[0]
    servo = coxa_bracket.build().datums["coxa_servo"]
    r_pad = P.SERVO_SCREW_CBORE_D / 2 + P.MIN_WALL
    pads = [_box(p.X - r_pad, p.X + r_pad, p.Y - r_pad, p.Y + r_pad, p.Z, zi + _EPS)
            for p in (_at(servo, *h) for h in _top_holes())]
    return Part((pads[0] + pads[1] - vendor_parts.load("sts3215").solid.moved(servo)).wrapped)


@functools.cache
def _hip_cuts() -> Part:
    """Everything cut at a hip, leg frame: the hub slot and the top case screws."""
    s = pitch_stack(P.STS3215_GEOM)
    zo = body.top_z()[1]
    servo = coxa_bracket.build().datums["coxa_servo"]
    out = hub_slot(s, servo, P.COXA_INSERT_DIR, reach=P.COXA_SPINE_X + _OVER)
    for h in _top_holes():
        p = _at(servo, *h)
        out += _zcyl(P.SERVO_SCREW_CLEAR / 2, p.Z - _EPS, zo + _OVER, p.X, p.Y)
        out += _zcyl(P.SERVO_SCREW_CBORE_D / 2, p.Z + P.SERVO_SCREW_GRIP, zo + _OVER, p.X, p.Y)
    return Part(out.wrapped)


def _sheet():
    """The plate's plan: the outline less the battery bay."""
    half_bay = P.BATT_W / 2 + P.BATT_CLEAR
    bay = body._rect(P.BODY_REAR_X - _OVER, P.BATT_BAY_FRONT_X, -half_bay, half_bay)
    return body._one(body.plate_outline().cut(bay))


def wall_nut_slot(b: body_walls.BoltPoint) -> NutSlot:
    """The nut slot for a wall bolt point (R21), its channel the point's way out of the boss. A foot bolt's sits in
    its foot boss on R24's 2.1 mm face over the bottom plate's top face, +z down toward the head under the bottom
    plate. A deck post's or spare's sits in its boss under the plate, M3_NUT_WALL off the boss's underside (BR24), +z
    up toward the head over the plate, R24's face and the plate over the nut."""
    cx, cy = b.channel
    if b.kind == "foot":
        z = body.bottom_z()[1] + (P.PITCH_ARM_T - P.M3_NUT_DEPTH) / 2 + P.M3_NUT_DEPTH
        return NutSlot(_frame((b.x, b.y, z), (0, 0, -1), (cx, cy, 0)))
    depth = P.DECK_NUT_BOSS_T if b.kind == "deck" else P.BODY_WALL_BOSS_H
    return NutSlot(_frame((b.x, b.y, body.top_z()[0] - depth + P.M3_NUT_WALL), (0, 0, 1), (cx, cy, 0)))


def reserved_nut_slots() -> list[NutSlot]:
    """The spare bolt points' slots (approach B): cut and walled like the others, but no nut goes in them in approach
    A, so they aren't nut_pockets and the BOM lists none."""
    return [wall_nut_slot(b) for b in body_walls.bolt_points() if b.kind == "spare"]


def _reach(boss: body_walls.Boss) -> float:
    """How far a bolt point's nut channel runs from its axis: out of its boss's face, on through any wall its line
    meets there (W3's end bolts' run along W3 and out of its end), and _OVER past."""
    p = boss.point
    step = p.channel

    def to_face(x0, x1, y0, y1) -> float:
        return {(1, 0): x1 - p.x, (-1, 0): p.x - x0, (0, 1): y1 - p.y, (0, -1): p.y - y0}[step]

    reach = to_face(boss.x0, boss.x1, boss.y0, boss.y1)
    while True:
        x, y = p.x + step[0] * (reach + _EPS), p.y + step[1] * (reach + _EPS)
        w = next((w for w in body_walls.walls() if w.x0 < x < w.x1 and w.y0 < y < w.y1), None)
        if w is None:
            return reach + _OVER
        reach = to_face(w.x0, w.x1, w.y0, w.y1)


def lead_openings() -> list[Face]:
    """The openings the plate keeps (spec 2026-12-02 §4, plan): each body bus lead's riser (`deck_lead_route`), the
    corner legs' in the side boxes and the middle legs' in the main box, where its far plug (BUS_PLUG, its long side
    along x) passes with 0.5 round it (BUS_CABLE_W across); and the battery leads' pass (BATT_LEAD_PASS, ESTIMATE, at
    BATT_LEAD_PASS_XY) beside the fuse."""
    w, ln = P.BUS_CABLE_W, P.BUS_PLUG[1] + 1.0
    risers = [body.deck_lead_route(n)[1][0] for n in body.LEG_NAMES]
    out = [body._rect(r.X - ln / 2, r.X + ln / 2, r.Y - w / 2, r.Y + w / 2) for r in risers]
    (px, py), (cx, cy) = P.BATT_LEAD_PASS, P.BATT_LEAD_PASS_XY
    return out + [body._rect(cx - px / 2, cx + px / 2, cy - py / 2, cy + py / 2)]


def _windows() -> list[Face]:
    """Isogrid lightening windows (plan, cad.body.isogrid_windows) in the zones BODY_TOP_WINDOW_ZONES names
    (cad.body.window_zones; BR37): BODY_TOP_WEB in from the sheet's edges (the bay's cut included), BODY_TOP_WEB
    ribs between them, MIN_WALL off the walls' footprints, every bolt point's boss, the arm pad (the turntable
    housing's flange outline) and the openings, BODY_TOP_WEB off W4 (spec section 2: the plate stays whole over the bay
    walls) and off the turntable's window (the 2026-12-10 arm turntable spec 5.8: the plate stays whole round it, as
    round a window of its own), and off each hip's keep zone, which carries its own MIN_WALL."""
    if not P.BODY_TOP_WINDOW_ZONES:
        return []
    zones = body.window_zones("body_top")
    keep = [body._rect(w.x0, w.x1, w.y0, w.y1) for w in body_walls.walls() if w.name != "W4"]
    keep += [body._rect(b.x0, b.x1, b.y0, b.y1) for b in body_walls.bosses()]
    keep += [body._polygon(turntable.flange_outline())] + lead_openings()
    clear = [body.hip_keep(P.BODY_HIP_MARGIN, leads=False).moved(body.hip_location(n)) for n in body.LEG_NAMES]
    clear += [body._one(offset(body._rect(w.x0, w.x1, w.y0, w.y1), amount=P.BODY_TOP_WEB, kind=Kind.ARC))
              for w in body_walls.walls() if w.name == "W4"]
    clear.append(body._one(offset(body._polygon(turntable.window()), amount=P.BODY_TOP_WEB, kind=Kind.ARC)))
    region = body.window_region([f for name in P.BODY_TOP_WINDOW_ZONES for f in zones[name]], _sheet(), P.BODY_TOP_WEB,
                                keep, clear)
    return [w for r in region
            for w in body.isogrid_windows(r, P.BODY_ISOGRID_PITCH, P.BODY_TOP_WEB, P.BODY_WINDOW_FILLET_R)]


# --- the leg redesign's Task 9 (spec s7.4, R48): the coxa servo's cradle ---

def cradle_ribs(leg_name: str) -> list[crush_rib.Rib]:
    """The coxa STS3215's crush ribs at the hip `leg_name` (spec s7.4, R48; cad.parts.crush_rib), body frame: one on
    each of the housing's flat side faces (servo +-y) at CRADLE_RIB_X along it (its output end), placed from the frame
    the plate's pads and cuts at the hip take (body.coxa_servo_location). Each plane lies SERVO_CLEAR off the housing's
    face as the STS3215 STEP measures it (STS3215_STEP_HALF_W), so each crushes FIT_CRUSH. Each runs up the servo
    (servo +z), CRADLE_RIB_L long to CRADLE_RIB_Z, from its lead-in at the lower end, where the housing enters as the
    plate is lowered on. In the print pose (on the plate's top face) that stands it upright: no skew."""
    servo = body.coxa_servo_location(leg_name)
    s, y = Plane(servo), P.STS3215_STEP_HALF_W + P.SERVO_CLEAR
    out = []
    for side, label in ((1.0, "+y"), (-1.0, "-y")):
        origin = _at(servo, P.CRADLE_RIB_X, side * y, P.CRADLE_RIB_Z - P.CRADLE_RIB_L)
        plane = Plane(origin=origin, x_dir=s.z_dir, z_dir=-side * s.y_dir)
        out.append(crush_rib.Rib(f"{leg_name} cradle servo {label}", plane, P.CRADLE_RIB_L))
    return out


def _cheek(r: crush_rib.Rib) -> Part:
    """The cheek a cradle rib stands on (body frame): CRADLE_WALL thick behind the rib's plane, CRADLE_CHEEK_W along the
    servo centred on the rib, from the rib's lower end up _EPS into the plate's underside."""
    w, h = P.CRADLE_CHEEK_W / 2, body.top_z()[0] - r.plane.origin.Z + _EPS
    return _box(0.0, h, -w, w, -P.CRADLE_WALL, 0.0).moved(r.plane.location)


_WITHOUT_RIBS: list[tuple[BuiltPart, Part]] = []    # build()'s plate and its solid before the ribs (`without_ribs`)


@functools.cache
def build() -> BuiltPart:
    """The plate: every cut made and the cradles' cheeks on (`_bare`), then the coxa servos' crush ribs
    (`cradle_ribs`) fused on. The plate's one cache (R66): the closed box's window and wall searches
    (cad.body_stiffness) and its tests rebuild the plate by clearing it (build.cache_clear), so the solid before the
    ribs is kept here, with the plate it belongs to, not in a cache of its own that they wouldn't clear."""
    bare = _bare()
    ribs = [crush_rib.solid(r) for n in body.LEG_NAMES for r in cradle_ribs(n)]
    top = dataclasses.replace(bare, solid=Part((bare.solid + ribs).wrapped))
    _WITHOUT_RIBS[:] = [(top, bare.solid)]
    return top


def without_ribs() -> Part:
    """The plate's solid before its crush ribs are fused on: what body.body_solid_overlaps takes (the ribs stand into
    the coxa servos by design, and `cradle_problems` checks them). The current build()'s, so a cleared and rebuilt
    plate brings its own."""
    top = build()
    bare = next((solid for built, solid in _WITHOUT_RIBS if built is top), None)
    if bare is None:
        raise RuntimeError("body_top.without_ribs: no rib-less solid kept for the current build() (its cache was "
                           "filled without build() running, or _WITHOUT_RIBS was changed)")
    return bare


def cradle_problems() -> list[str]:
    """R48: at every hip the coxa servo's cradle ribs against its STEP, seated (crush_rib.crush_problems): each crushes
    as designed, and the plate less its ribs clears the servo. What fails, if anything."""
    top, servo = build().solid, vendor_parts.load("sts3215").solid
    out = []
    for n in body.LEG_NAMES:
        out += crush_rib.crush_problems(cradle_ribs(n), servo.moved(body.coxa_servo_location(n)), top)
    return out


def _bare() -> BuiltPart:
    """The plate with every cut made and the cradles' cheeks on, before its crush ribs are fused on (`build`, which
    caches both)."""
    zi, zo = body.top_z()
    solid = body.prism(_sheet(), zi, zo)
    z_pad = zo - P.ARM_PAD_T
    solid += body.prism(_arm_pad(), z_pad, zi + _EPS)
    solid -= body.prism(_windows() + lead_openings(), zi - _OVER, zo + _OVER)
    solid += body_walls.solid()                               # the walls hang from the sheet
    solid -= body.prism(body._polygon(turntable.window()), z_pad - _OVER, zo + _OVER)    # the turntable's window
    pads, cuts = _hip_pads(), _hip_cuts()
    for n in body.LEG_NAMES:
        solid += pads.moved(body.hip_location(n))
    for n in body.LEG_NAMES:
        solid -= cuts.moved(body.hip_location(n))

    # arm pad: the flange's bolt holes, a nut pocket from the underside under each
    pockets = []
    for x, y in arm_holes():
        solid -= clearance_hole(P.ARM_PAD_T + 2 * _OVER).moved(Location((x, y, z_pad - _OVER)))
        loc = Location((x, y, z_pad))                       # pocket opening on the underside, +z into it
        solid -= nut_pocket().moved(Location((x, y, z_pad - _EPS)))
        pockets.append(loc)

    # the walls' bolts: a hole up each foot boss past its screw's end, or down through the plate and the boss under it
    # (a deck post's past its screw's end), and the nut's slot out of the boss
    z0 = body.bottom_z()[1]
    seat, length = deck.post_screw()
    ends = {"foot": z0 + P.BODY_WALL_BOSS_H, "deck": seat - length - _OVER, "spare": zi - P.BODY_WALL_BOSS_H - _OVER}
    for boss in body_walls.bosses():
        p = boss.point
        lo, hi = (z0 - _OVER, ends["foot"]) if p.kind == "foot" else (ends[p.kind], zo + _OVER)
        solid -= clearance_hole(hi - lo).moved(Location((p.x, p.y, lo)))
        slot = wall_nut_slot(p)
        solid -= nut_slot(_reach(boss)).moved(slot)
        if p.kind != "spare":
            pockets.append(slot)
    # the coxa servos' cradles (the leg redesign's Task 9): the cheek behind each crush rib, after every cut
    solid += [_cheek(r) for n in body.LEG_NAMES for r in cradle_ribs(n)]
    solid = Part(solid.wrapped)

    turn = Location((0, 0, 0), (180, 0, 0))                 # print pose: on its top face, walls up
    bb = solid.moved(turn).bounding_box()
    print_location = Location((-bb.min.X, -bb.min.Y, -bb.min.Z)) * turn
    datums = {"arm_pad": Location((P.ARM_PAD_X, 0, zo))}    # the pad's top face centre, +z up
    return BuiltPart(
        name="body_top", solid=solid, material=P.BODY_MATERIAL, print_class="frame",
        print_location=print_location, datums=datums,
        screws=[], nuts=len(pockets), nut_pockets=pockets,
    )
