"""Electronics deck: an ASA plate over the top plate on four printed post tubes, bridging the battery bay.

Body frame (cad.body). DECK_T thick at z DECK_Z (1 mm over the pack's top, plus room for M3 heads under it over
the bay), so the pack slides out under it.
- Plan: inside the plates' outline (out of every leg's sweep) and behind the arm pad's keep-out (DECK_FRONT_X):
  |y| <= DECK_HALF_W from the web behind the Jetson forward (its rear part over the bay, which carried the Jetson's
  buck and the kill switch, came off 2026-12-06). Lightening windows inside DECK_WEB webs (along y = 0, over the
  posts' lines and behind the Jetson), clear of every fixing; a window that would leave a fixing's pad as an island
  is split by a web through it.
- Posts (DECK_POSTS) stand on the top plate's side strips over W5 and W6, outside every horn arm's sweep. Each is a
  separate printed tube (cad.parts.deck_post, DECK_POST_D) under the deck's underside, so the deck's underside is flat.
  An M3 from the deck's top (its head in a DECK_HEAD_SINK counterbore, the rest of the head proud of the top face)
  runs through the deck, the tube and the top plate into a NutSlot in its column's boss in the wall under the plate
  (`post_screw`, cad.parts.body_top; BR24).
- On top: the Jetson (four M3_CLEAR holes, JETSON_HOLE_PITCH, ESTIMATE; the kit's own screws); the legs' URT-2
  beside it (its ports open upward) and the arm's on the adapter frame over it (cad.parts.adapter_frame), bolted
  through the deck: M3 up from under it, heads in the room DECK_Z keeps over the pack, nuts on the boards; a tab
  behind the web takes the arm board's rear bolts. The power board (PDB) and the Jetson's diode beside the Jetson's
  other side are strapped down through DECK_TIE_SLOT pairs either side.
- The bus leads gather under the deck and rise as one bundle through a notch in its front edge
  (DECK_LEAD_NOTCH, open to the edge so they are laid in) to the legs' URT-2's ports.
Print pose: as built, on its flat underside.
"""
from __future__ import annotations

import functools
import math

from build123d import Face, Location, Part

from cad import body
from cad import params as P
from cad.fasteners import clearance_hole, counterbore, screw_length
from cad.part import BuiltPart
from cad.parts.femur import _OVER

TIED = {"pdb": "y", "jetson_diode": "x"}  # boards strapped to the deck, the strap along x or y (the URT-2s are bolted;
                                          # the PDB's strap goes across it, clear of its XT60PW's plug)


def footprint(name: str) -> tuple[float, float, float, float]:
    """A placed bought part's plan box (x0, x1, y0, y1) from COMPONENT_POS; yaw 0 or 90 only."""
    x, y, _, yaw = P.COMPONENT_POS[name]
    sx, sy, _ = P.VENDOR[body.component_part(name)].size
    if round(yaw) % 180 == 90:
        sx, sy = sy, sx
    elif round(yaw) % 180 != 0:
        raise ValueError(f"{name}: the deck lays boards square to its axes")
    return x - sx / 2, x + sx / 2, y - sy / 2, y + sy / 2


def tie_slots() -> list[Face]:
    """The strap slots (plan): a pair either side of each tied board, at its middle, the strap along TIED's axis."""
    a, c = P.DECK_TIE_SLOT
    g = P.DECK_TIE_GAP + c / 2
    out = []
    for name, axis in TIED.items():
        x0, x1, y0, y1 = footprint(name)
        xm, ym = (x0 + x1) / 2, (y0 + y1) / 2
        if axis == "x":
            out += [body._rect(xc - c / 2, xc + c / 2, ym - a / 2, ym + a / 2) for xc in (x0 - g, x1 + g)]
        else:
            out += [body._rect(xm - a / 2, xm + a / 2, yc - c / 2, yc + c / 2) for yc in (y0 - g, y1 + g)]
    return out


def lead_notch() -> Face:
    """The bus-lead bundle's notch in the deck's front edge (plan), open to the edge."""
    x0, y0, y1 = P.DECK_LEAD_NOTCH
    return body._rect(x0, P.DECK_FRONT_X + _OVER, y0, y1)


def jetson_holes() -> list[tuple[float, float]]:
    x, y, *_ = P.COMPONENT_POS["jetson"]
    hx, hy = P.JETSON_HOLE_PITCH[0] / 2, P.JETSON_HOLE_PITCH[1] / 2
    return [(x + sx * hx, y + sy * hy) for sx in (-1, 1) for sy in (-1, 1)]


def urt2_bolts() -> tuple[list[tuple[float, float]], list[tuple[float, float]]]:
    """The URT-2s' bolts up through the deck (x, y): the legs' board's own (its holes the arm board doesn't share: an
    M3 through the deck and that board), and the adapter frame's (the arm board's four, two of them through the legs'
    board too)."""
    arm = body.board_holes("urt2_arm")
    legs = [h for h in body.board_holes("urt2_legs") if all(math.dist(h, a) > 1e-6 for a in arm)]
    return legs, arm


def _rear_web_x() -> tuple[float, float]:
    """The web across the deck behind the Jetson, its rear edge."""
    jx0 = footprint("jetson")[0]
    return jx0 - P.DECK_WEB, jx0


def _sheet() -> Face:
    """The deck's plan: full width from the web behind the Jetson forward, and a tab behind it under the arm's URT-2
    (to the board's rear edge or its rear bolts' pads, whichever is further back; across the board and the pads),
    inside the plates' outline less their hip lobes (a trimmed lobe's cap would be a neck under 2 DECK_WEB wide)."""
    xw = _rear_web_x()[0]
    front = body._rect(xw, P.DECK_FRONT_X, -P.DECK_HALF_W, P.DECK_HALF_W)
    pad = P.M3_CLEAR / 2 + P.MIN_WALL
    bx0, _, by0, by1 = footprint("urt2_arm")
    rear = [h for h in urt2_bolts()[1] if h[0] < xw]
    x0 = min([bx0] + [x - pad for x, _ in rear])
    y0, y1 = min([by0] + [y - pad for _, y in rear]), max([by1] + [y + pad for _, y in rear])
    tab = body._rect(x0, xw + P.DECK_WEB / 2, y0, y1)
    core = body.outline_with(body._disc(1.0))        # the plates less their hip lobes
    return body._one(body._one(front.fuse(tab)).intersect(core))


def _bridged(windows: list[Face]) -> list[Face]:
    """Windows with the islands they would leave (a fixing's pad inside a window) tied in: each window that
    holds one is split by a DECK_WEB strip along x through it."""
    out = []
    for f in windows:
        pieces = [f]
        for w in f.inner_wires():
            y = w.center().Y
            strip = body._rect(P.BODY_REAR_X - _OVER, P.DECK_FRONT_X + _OVER, y - P.DECK_WEB / 2, y + P.DECK_WEB / 2)
            pieces = [q for p in pieces for q in body.faces(p.cut(strip))]
        out += pieces
    return [f for f in out if f.area >= body._MIN_WINDOW]


def _windows() -> list[Face]:
    """Lightening windows (plan) inside DECK_WEB of the edges, clear of every fixing's pad (posts, the Jetson's
    holes, the URT-2s' bolts, the strap slots), split by webs along y = 0, behind the Jetson and over the posts'
    lines."""
    web = P.DECK_WEB
    pad = P.M3_CLEAR / 2 + P.MIN_WALL
    keep = [body._rect(x - P.DECK_POST_D / 2 - web, x + P.DECK_POST_D / 2 + web,
                       y - P.DECK_POST_D / 2 - web, y + P.DECK_POST_D / 2 + web) for x, y in P.DECK_POSTS]
    keep += [body._rect(x - pad, x + pad, y - pad, y + pad) for x, y in jetson_holes() + sum(urt2_bolts(), [])]
    w = P.MIN_WALL
    for f in tie_slots() + [lead_notch()]:
        bb = f.bounding_box()
        keep.append(body._rect(bb.min.X - w, bb.max.X + w, bb.min.Y - w, bb.max.Y + w))
    xs = sorted({x for x, _ in P.DECK_POSTS})
    keep += [body._rect(_rear_web_x()[0], P.DECK_FRONT_X, -web / 2, web / 2),        # along y = 0
             body._rect(*_rear_web_x(), -P.DECK_HALF_W, P.DECK_HALF_W)]              # behind the Jetson
    keep += [body._rect(x - web / 2, x + web / 2, -P.DECK_HALF_W, P.DECK_HALF_W) for x in xs]   # over the posts
    return _bridged(body.windows(_sheet(), web, keep))


def post_screw() -> tuple[float, int]:
    """A post's M3: its head's seat (body z, the counterbore's floor, DECK_HEAD_SINK under the deck's top face) and its
    length, from there
    through the post and the top plate into the nut in its column's boss under the plate (DECK_NUT_BOSS_T deep, the
    nut M3_NUT_WALL off its underside)."""
    seat = P.DECK_Z + P.DECK_T - P.DECK_HEAD_SINK
    nut_face = P.BODY_TOP_Z - P.PITCH_PLATE_T - P.DECK_NUT_BOSS_T + P.M3_NUT_WALL + P.M3_NUT_DEPTH
    return seat, screw_length(seat - nut_face)


@functools.cache
def build() -> BuiltPart:
    z0, z1 = P.DECK_Z, P.DECK_Z + P.DECK_T
    solid = body.prism(_sheet(), z0, z1)
    solid -= body.prism(_windows(), z0 - _OVER, z1 + _OVER)
    for x, y in P.DECK_POSTS:
        solid -= clearance_hole(P.DECK_T + 2 * _OVER).moved(Location((x, y, z0 - _OVER)))
        solid -= counterbore(P.DECK_HEAD_SINK + _OVER).moved(Location((x, y, z1 - P.DECK_HEAD_SINK)))
    own, frame = urt2_bolts()
    for x, y in jetson_holes() + own + frame:
        solid -= clearance_hole(P.DECK_T + 2 * _OVER).moved(Location((x, y, z0 - _OVER)))
    solid -= body.prism(tie_slots() + [lead_notch()], z0 - _OVER, z1 + _OVER)
    solid = Part(solid.wrapped)

    bb = solid.bounding_box()                                      # print pose: as built, on its underside
    return BuiltPart(
        name="deck", solid=solid, material=P.BODY_MATERIAL, print_class="frame",
        print_location=Location((-bb.min.X, -bb.min.Y, -bb.min.Z)),
        datums={"top": Location((0, 0, z1))},
        screws=[post_screw()[1]] * len(P.DECK_POSTS) + [screw_length(P.DECK_T + P.URT2_PCB_T)] * len(own), nuts=0,
        nut_pockets=[], loose_nuts=len(own),
    )
