"""The new shoulder bracket (spec 5.6 of the 2026-12-10 arm turntable design): the stock bracket
(Rotation_Pitch_SO101.step) cut at arm z TT_BRACKET_CUT_Z, with a flange fused under the cut that bolts to the
turntable hub's top face. Built in the stock bracket's mesh frame (rotation_pitch_so101_v1's: so101.turntable_meshes
puts it where the stock one was on the shoulder link); its pieces are made in the arm frame (cad.turntable.ARM_FRAME)
and moved by cad.turntable.arm_to_mesh. Heights below are arm z.

The solid:
- the stock bracket from the cut up, untouched: every face, hole and screw seat it holds the motor holder and the
  shoulder-lift STS3250 by, where the stock part has them, so the stock holder and servo go on with their own screws
  (spec 5.6). The U's web below the cut and its lower arm under the pan servo go;
- plus the flange, TT_FLANGE_T under the cut (-9 to -4), its underside on the hub's top face (TT_HUB_TOP_Z, the hard
  stop). Its outline (`outline`) is the convex hull of
  - the cut's section (the stock's faces on the cut: the web, x 22.8 to 47.6, |y| <= 19.7), so the kept stock stands
    wholly on it;
  - the ribs' disc (`rib_disc_r`, r 23.15 about the pan axis): flat over the hub's top and over the clamp ring's crush
    ribs all the way round, as the ring turns on the hub and sits up to FIT_SLIP / 2 off its centre, so the flange
    flattens the ribs by FIT_CRUSH until it seats on the hub (R13, R19);
  - the hub bolts' nut walls, which lie inside that disc.
  So it reaches r 23.15 behind and beside the pan axis and r 50.6 ahead, at the web's far corners. It passes r 33, the
  housing's flange bolts' circle, only within about 40 deg either side of the arm's direction;
- less the hub's three M3s (cad.turntable.hub_bolts): an M3_CLEAR hole through the flange at each, and a hex pocket
  for its nut M3_NUT_DEPTH deep in the flange's top face (`nut_pockets`). The M3 x 10 (booked on the hub:
  cad.parts.arm_pan_hub.bolt_screw) comes up through the hub's web, its tip 2.0 over the flange's top (`tip_z`).

Over the bolts the stock bracket leaves a slot 4 mm tall between the flange's top and its top plate's underside (arm z
0: the plate the stock horn met), open outward. Each nut goes in along it from the side, outward of its bolt
(`nut_ways`), and drops into its pocket; hold it there with a thin blade while its screw takes it from below. build()
raises ValueError if the stock bracket stands in a nut's way or over a screw's tip.

Print pose: upright, the flange's underside on the bed. The stock part's own overhangs (its top plate's underside over
that slot, the STS3250's cradle) take supports, as the stock part's do. The three nuts; the screws are the hub's. Not
in cad.parts.PART_COUNTS: it is cut from the fetched STEP (cad.build.ARM_STEP_PARTS), so build() raises
FileNotFoundError naming the fetch without it.
"""
from __future__ import annotations

import functools
import math

from build123d import Align, Box, Edge, Face, Location, Part, Wire, extrude, make_hull

from cad import params as P
from cad import turntable
from cad.fasteners import clearance_hole, nut_pocket
from cad.part import BuiltPart
from cad.parts import arm_pan_hub

NAME = "arm_shoulder_bracket"
STOCK = "rotation_pitch_so101_v1"   # the stock bracket's mesh (so101.STEP_FOR_MESH: Rotation_Pitch_SO101.step)
FAR = 200.0                # mm: past anything of the bracket, for the cut's box and the nuts' ways
OVER = 1.0                 # mm: a hole runs this far past the faces it opens through (no coplanar cut)
EDGE_TOL = 1e-6            # mm: a hull edge shorter than this is make_hull's degenerate join (not a part dimension)


def _to_mesh() -> Location:
    """The arm frame in the stock bracket's mesh frame (turntable.arm_to_mesh)."""
    return turntable.arm_to_mesh(STOCK)


def _z() -> tuple[float, float]:
    """(arm z) the flange's underside, on the hub's top face, and its top, the cut."""
    return P.TT_BRACKET_CUT_Z - P.TT_FLANGE_T, P.TT_BRACKET_CUT_Z


def tip_z() -> float:
    """Arm z of the hub bolts' tips: each M3 (arm_pan_hub.bolt_screw) with its head on the web's underside,
    TT_CLAMP_T under the hub's top."""
    return P.TT_HUB_TOP_Z - P.TT_CLAMP_T + arm_pan_hub.bolt_screw() - (P.BODY_TOP_Z + P.ARM_BASE_PAN_Z)


def rib_disc_r() -> float:
    """The flange's least radius about the pan axis: over the clamp ring's ribs (out to TT_CLAMP_D / 2) wherever the
    ring turns, and with the ring FIT_SLIP / 2 off centre on the hub (its bore's slip)."""
    return (P.TT_CLAMP_D + P.FIT_SLIP) / 2


@functools.cache
def _stock_kept() -> Part:
    """The stock bracket from the cut up, in its mesh frame. Cut from arm.step_solid's own solid, not a deep copy, so
    the faces it keeps share their surfaces with the stock's: OCCT can't cut a solid by a copy of itself (a copy's
    faces are new surfaces, and their coincidence goes unseen), and test_stock_interface_kept measures what the stock
    loses above the cut by just that cut. FileNotFoundError naming the fetch without the official STEPs."""
    from cad import arm
    arm._need_official_steps()
    below = Box(2 * FAR, 2 * FAR, FAR, align=(Align.CENTER, Align.CENTER, Align.MAX)).moved(
        Location((0.0, 0.0, P.TT_BRACKET_CUT_Z)))
    return Part((arm.step_solid(STOCK) - below.moved(_to_mesh())).wrapped)


def section_edges() -> list[Edge]:
    """The outer edges of the stock's faces on the cut (its section there), arm frame."""
    kept = _stock_kept().moved(_to_mesh().inverse())
    z_cut = P.TT_BRACKET_CUT_Z
    faces = [f for f in kept.faces() if abs(f.center().Z - z_cut) < EDGE_TOL and f.normal_at(f.center()).Z < 0]
    if not faces:
        raise ValueError(f"the stock bracket has no face on the cut at arm z {z_cut:g}")
    return [e for f in faces for e in f.outer_wire().edges()]


@functools.cache
def outline() -> Face:
    """The flange's plan outline at the cut, arm frame: the convex hull (exact, arcs and all) of the cut's section and
    the ribs' disc, rib_disc_r() about the pan axis. The hub bolts' nut walls lie inside that disc."""
    circle = Edge.make_circle(rib_disc_r()).moved(Location((0.0, 0.0, P.TT_BRACKET_CUT_Z)))
    hull = make_hull([*section_edges(), circle])
    return Face(Wire([e for e in hull.edges() if e.length > EDGE_TOL]))


def nut_pockets() -> list[Location]:
    """Each hub bolt's nut pocket, arm frame: origin on the flange's top face at the bolt, +z down into the pocket, its
    x (the pocket's flats square to it) out from the pan axis, the way its nut comes in."""
    z_cut = P.TT_BRACKET_CUT_Z
    return [Location((x, y, z_cut), (0.0, 0.0, math.degrees(math.atan2(y, x)))) * Location((0, 0, 0), (180.0, 0, 0))
            for x, y in turntable.hub_bolts()]


def nut_ways() -> list[Part]:
    """Each hub bolt's nut's way in, arm frame: on the flange's top face, M3_NUT_H + FIT_SLIP tall, the nut's width
    across its corners, from over its pocket out from the pan axis to past the bracket."""
    corners = P.M3_NUT_AF / math.sqrt(3)
    out = []
    for x, y in turntable.hub_bolts():
        way = Box(FAR + corners, 2 * corners, P.M3_NUT_H + P.FIT_SLIP, align=(Align.MIN, Align.CENTER, Align.MIN))
        turn = Location((x, y, P.TT_BRACKET_CUT_Z), (0.0, 0.0, math.degrees(math.atan2(y, x))))
        out.append(Part(way.moved(turn * Location((-corners, 0.0, 0.0))).wrapped))
    return out


def _blocked() -> list[str]:
    """One line per hub bolt whose nut's way or screw's tip the stock bracket stands in (arm frame)."""
    kept = _stock_kept().moved(_to_mesh().inverse())
    out = []
    for (x, y), way in zip(turntable.hub_bolts(), nut_ways()):
        tip = Part(clearance_hole(tip_z() + OVER - P.TT_BRACKET_CUT_Z).moved(
            Location((x, y, P.TT_BRACKET_CUT_Z))).wrapped)
        for what, room in (("its nut's way in", way), ("its screw's tip", tip)):
            hit = kept & room
            if hit is not None and hit.solids() and hit.volume > P.CLEAR_VOL:
                out.append(f"the stock bracket stands in {what} at the hub bolt ({x:.1f}, {y:.1f}): "
                           f"{hit.volume:.2f} mm^3")
    return out


@functools.cache
def build() -> BuiltPart:
    from cad import arm
    arm._need_official_steps()          # here too: _stock_kept's cache may hold the STEP from before it went
    to_mesh = _to_mesh()
    kept = _stock_kept()
    if (problems := _blocked()):
        raise ValueError("; ".join(problems))
    z_bot, _ = _z()

    flange = extrude(outline(), amount=-P.TT_FLANGE_T)
    pockets = nut_pockets()
    for (x, y), pocket in zip(turntable.hub_bolts(), pockets):
        flange -= clearance_hole(P.TT_FLANGE_T + 2 * OVER).moved(Location((x, y, z_bot - OVER)))
        flange -= nut_pocket().moved(pocket)
    solid = Part((kept + flange.moved(to_mesh)).wrapped)
    if len(solid.solids()) != 1:
        raise ValueError(f"the shoulder bracket is {len(solid.solids())} solids, not one")

    bb = solid.moved(to_mesh.inverse()).bounding_box()       # upright: the flange's underside on the bed
    return BuiltPart(
        name=NAME, solid=solid, material=P.ARM_MATERIAL, print_class="link",
        print_location=Location((-bb.min.X, -bb.min.Y, -bb.min.Z)) * to_mesh.inverse(),
        datums={"pan_output": to_mesh, "flange_underside": to_mesh * Location((0.0, 0.0, z_bot))},
        screws=[], nuts=len(pockets), nut_pockets=[to_mesh * p for p in pockets])
