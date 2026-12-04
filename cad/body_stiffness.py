"""The body's stiffness (the closed-box spec, section 5): a flat-shell finite-element model (cad.shell_fe) of the plates
and the walls between them, sampled from the built solids, under the spec's load cases. Task 3 records today's body's
numbers as the baseline (`baseline_params`).

    python -m cad.body_stiffness                          prints every case
    python -m cad.body_stiffness --baseline COMMIT DATE   prints the params.py block of the baseline
    python -m cad.body_stiffness --search-windows         runs the window search (`window_search`, Task 9): a line per
                                                          try, then the zone params it keeps
    python -m cad.body_stiffness --search-walls           runs the wall search (`wall_search`, Task 9c): a line per try,
                                                          then the walls, lattice and zone params it keeps

The model (`model`; fixed before the baseline: changing it means re-measuring the old body from its commit):
- Plates: a grid each on the plate's nominal mid-plane (bottom z -8.35, top 35.15), square cells MESH on a side on a
  lattice fixed in the body frame (its nodes on multiples of MESH) that covers the outline's bounding box. A cell's
  thickness is the plate solid's material along z through the cell's centre (a centre on an edge along x reads the
  side toward y = 0, so mirror-image edges read alike), sampled every SAMPLE_DZ over the plate's band: bottom_z() for
  the bottom plate; ARM_PAD_T down from the top plate's top face, so the arm pad's thickening and what hangs under the
  plate count. On a wall's own footprint (cad.body.wall_lines: its line, +- its half less WALL_SAMPLE_PAST) a cell
  takes at most the plate's nominal thickness, so the wall's material isn't counted twice (and a hole there stays a
  hole); a cell whose centre lies past the wall's face holds none of it, so it keeps its own.
- Walls: a vertical grid per wall line from the bottom plate's mid-plane to the top's, u along the line, its square
  cells a whole number in that height (so both its edges lie in the plates' planes). A cell's thickness is the
  labelled solid's material across the line (+- half) through the cell's centre, sampled every SAMPLE_DZ; a cell inside
  a plate's band copies the nearest cell outside it. Each wall is tied to both plates: bolted wall feet count as bonded.
  A wall that would tie to no node of a plate ties instead to the material cells under its own footprint (shell_fe's
  tie slack: its half-width, WALL_SAMPLE_PAST less than its line's half): a wall flush with the plates' edge (W2's
  front wall) stands in the lattice's edge cell, whose centre on the edge reads empty. Only such a wall: the baseline
  body had none (its model built), so its numbers stand; a slack on every wall would read it about 30 % stiffer in
  twist.
- Every grid counts its skins only (shell_fe.skin_section): the frame print class's walls x PRINT_LINE_W.
- Hips: a rigid body per leg, its master on the hip axis at z 0, over the top plate's nodes round the coxa servo's top
  case screws and the bottom plate's round its bottom case screws and the axle's boss: the servo block and the rigid
  coxa bracket, the spec's load path. The arm pad (the top plate's nodes round its bolts, the master on the pad's top
  face) and the battery rail (the bottom plate's nodes round its bolts at BATT_X, the master at the pack's underside)
  are rigid bodies too. Each rigid body joins at least _RIGID_MIN_NODES nodes, or it could turn about a plate's normal;
  each hip's spots do, spot by spot (`hip_spot_nodes`), so a spot the plates' cut-outs empty raises instead of dropping.
- The fuse panel (cad.parts.fuse_panel, Task 8): its own grid on the body's lattice, on its lap's mid-plane (z -14.85),
  its cells' thickness sampled over the panel's whole height (the lap and the plug up to the floor's top face). It is
  joined to the floor at its bolts only (spec section 4a: the cautious case; the plug's bearing on the opening's edge is
  left out): a rigid body per bolt over the panel's nodes and the floor's within M3_HEAD_D / 2 + MIN_WALL of its axis,
  each of the two spots joining at least _RIGID_MIN_NODES nodes.
Left out: the deck, the battery and the rail as structure; the fasteners' slip; the servo housings' give.

The cases. F is stiffness.governing_force(); the model is linear, so the per-unit-load numbers don't depend on it.
Supports hold a hip master's translations only. "Held at a tripod": z at its three hips, x and y at its first
(LEG_NAMES order), y at its second.
- Twist (`twist`): z held at LR and RR, x and y at LR, x at RR, the mean z of LF and RF at zero; +F z at LF and -F at
  RF. N*m per degree of the front hips' turn, and the turn's shares between TWIST_STATIONS (each section's turn is the
  least-squares dz/dy of both plates' nodes within half a cell of its x): behind the middle hips, at them, ahead.
- Each hip at the walk and low stances (`hip_cases`), held at the other tripod: F up and the moment of F at the foot's
  plan offset r, at the hip's master. Its tilt about the moment's axis and its shift move the foot shift + tilt |r|.
- The arm pad (`pad_cases`), z held at all six hips, x and y at LF, x at RF: the weight of the arm and the held item x
  SHOCK_FACTOR as a force and its moment at the pad's master, stowed and at the far pick corner with the larger
  moment. The pad's tilt (|(theta x, theta y)| of its master) per N*m of the load's horizontal moment, and the
  gripper's movement (the tilt x the item's distance from the pad). Stowed, the case is force-dominated: the weight
  lies near the pad, so most of the tilt is the plate bending under the force, and deg/(N*m) is large there.
- The battery floor (`floor_cases`), held at each tripod: the pack's weight x SHOCK_FACTOR down at the rail's master.
- `peak_stresses`: each case's peak skin stress at its real load. An indicator: it sits at the rigid bodies' edges and
  depends on the mesh.
One factorized solver lives at a time (about 310 MB at MESH): each support set's cases are solved together.

Accuracy. The grids read the CAD at their cells' centres and a rigid body catches whole nodes, so where the lattice
falls against the holes, windows and spots moves the absolute numbers more than the mesh does. Measured 2026-12-03 on
today's body (branch feat/body-closed-box), shifting the plates' lattice by half a cell in x, y or both: the twist
7.14 to 8.46 N*m/deg at MESH (+-9 %) and 8.00 to 8.72 at 0.75 MESH (+-4 %); the LF walk hip +-8 % and +-4 %; the
floor +-9 % and +-4 %; the pick pad +-12 % and +-11 %. A change's ratio scatters far less: the bottom plate's windows
filled made the twist x1.253 to x1.320 and the LF walk hip's mm/N x0.796 to x0.824 over those shifts at both meshes
(+-3 % and +-2 %). So the lattice is fixed in the body frame (`_lattice`): a body and its baseline share its
alignment wherever their CAD agrees. test_twist_converges_with_the_mesh checks such ratios within 5 %, and the
absolute twist and pick pad within 15 %. The stowed pad's deg/(N*m) hangs on the alignment: 0.77 at MESH against
0.47 at 0.75 MESH, and 0.32 to 0.90 over the shifts at MESH (its tilt is small and mostly the force's), so Task 3
reports it only; the pick pad governs the pad.

Units: mm, N, MPa and rad, but N*m and degrees where a name says so.
"""
from __future__ import annotations

import argparse
import functools
import math
from typing import Iterator, NamedTuple, Sequence

import numpy as np
from build123d import Location, Plane, Shape
from OCP.BRepAdaptor import BRepAdaptor_Curve
from OCP.BRepAlgoAPI import BRepAlgoAPI_Section
from OCP.GCPnts import GCPnts_TangentialDeflection
from OCP.TopAbs import TopAbs_EDGE
from OCP.TopExp import TopExp_Explorer
from OCP.TopoDS import TopoDS

from cad import arm, body, body_walls, mass_report, shell_fe, stiffness
from cad import params as P
from cad.part import effective_density
from cad.parts import battery_rail, body_bottom, body_servo_pad, body_top, fuse_panel
from hexapod.config import LEG_NAMES

BASELINE_RTOL = 1e-9                        # a row is ok within this of its baseline (not a part dimension)
MESH = 4.0                                  # mm, the grids' node spacing (not a part dimension)
TWIST_STATIONS = (-90.0, -20.0, 20.0, 90.0)  # body x of the sections the twist's shares lie between (not a part
                                            # dimension)
SAMPLE_DZ = 0.5                             # mm between thickness samples (not a part dimension)
_ARC_DEFLECTION = (0.05, 0.01)              # rad and mm: a section's curved edges as chords this close (not a part
                                            # dimension)
_RAY_NUDGE = 1e-6                           # mm: a sample's ray passes this far off its row, toward y = 0 (not a part
                                            # dimension)
_RIGID_MIN_NODES = 3                       # a rigid body joins at least this many nodes (not a part dimension)
_SHARES = ("behind", "at", "ahead")         # the twist's shares, between successive TWIST_STATIONS


# --- sampling the solids ---

def _section_segments(solid: Shape, plane: Plane) -> np.ndarray:
    """(n, 2, 2): the solid's section by the plane as straight segments, in the plane's x and y."""
    section = BRepAlgoAPI_Section(solid.wrapped, plane.wrapped, False)
    section.Build()
    return _segments(section.Shape(), plane)


def _segments(shape, plane: Plane) -> np.ndarray:
    """(n, 2, 2): the edges of an OCCT shape lying in the plane as straight segments (chords), in its x and y."""
    origin, axes = np.array(tuple(plane.origin)), np.array([tuple(plane.x_dir), tuple(plane.y_dir)])
    out, edges = [], TopExp_Explorer(shape, TopAbs_EDGE)
    while edges.More():
        chords = GCPnts_TangentialDeflection(BRepAdaptor_Curve(TopoDS.Edge(edges.Current())), *_ARC_DEFLECTION)
        xy = (np.array([chords.Value(k).Coord() for k in range(1, chords.NbPoints() + 1)]) - origin) @ axes.T
        out.append(np.stack([xy[:-1], xy[1:]], axis=1))
        edges.Next()
    return np.concatenate(out) if out else np.zeros((0, 2, 2))


def _inside(segments: np.ndarray, xs: np.ndarray, ys: np.ndarray) -> np.ndarray:
    """(len(xs), len(ys)): whether each point (xs[i], ys[j]) lies inside the closed loops the segments make (even-odd:
    a ray from it along +x crosses them an odd number of times). The ray runs _RAY_NUDGE off the row: a ray through a
    vertex, where two edges' chords meet to within OCCT's round-off, could count it twice or not at all. It is nudged
    toward y = 0 (the body's centre line; a wall's line), so a point on an edge and its mirror image read alike."""
    a, b = segments[:, 0], segments[:, 1]
    out = np.zeros((len(xs), len(ys)), dtype=bool)
    for j, y in enumerate(ys - np.where(ys > 0, _RAY_NUDGE, -_RAY_NUDGE)):
        crossing = (a[:, 1] > y) != (b[:, 1] > y)
        p, q = a[crossing], b[crossing]
        x = np.sort(p[:, 0] + (y - p[:, 1]) * (q[:, 0] - p[:, 0]) / (q[:, 1] - p[:, 1]))
        out[:, j] = (len(x) - np.searchsorted(x, xs, side="right")) % 2 == 1
    return out


def _samples(lo: float, hi: float) -> tuple[np.ndarray, float]:
    """The middles of lo .. hi's steps of about SAMPLE_DZ, and the step."""
    n = max(1, round((hi - lo) / SAMPLE_DZ))
    step = (hi - lo) / n
    return lo + step * (np.arange(n) + 0.5), step


def _mid(band: tuple[float, float]) -> float:
    return (band[0] + band[1]) / 2


def _top_band() -> tuple[float, float]:
    """The top plate's sampled band: ARM_PAD_T down from its top face."""
    return body.top_z()[1] - P.ARM_PAD_T, body.top_z()[1]


def _skin() -> float:
    """mm, one printed skin of the frame print class (the plates' and the walls')."""
    return P.PRINT_SETTINGS["frame"][0] * P.PRINT_LINE_W


def _on_footprint(line: body.WallLine, xs: np.ndarray, ys: np.ndarray) -> np.ndarray:
    """(len(xs), len(ys)): whether each plan point lies on the wall's own footprint: its line +- its half less
    body.WALL_SAMPLE_PAST, the wall's own half-width (a point past it holds no wall material to count twice)."""
    a, b = np.array(line.a), np.array(line.b)
    length = float(np.linalg.norm(b - a))
    u = (b - a) / length
    dx, dy = xs[:, None] - a[0], ys[None, :] - a[1]
    along, across = dx * u[0] + dy * u[1], dy * u[0] - dx * u[1]
    return (along >= 0) & (along <= length) & (np.abs(across) <= line.half - body.WALL_SAMPLE_PAST)


def _lattice(mesh: float) -> tuple[tuple[float, float], tuple[int, int]]:
    """The plate grids' origin (x, y) and cells along x and y: a lattice anchored in the body frame (its nodes on
    multiples of mesh), covering the outline's bounding box. Every body, today's and later ones, samples on it, so a
    rigid body's spots catch the same nodes in both and an outline change only adds or drops edge cells."""
    bb = body.plate_outline().bounding_box()
    x0, y0 = mesh * math.floor(bb.min.X / mesh), mesh * math.floor(bb.min.Y / mesh)
    return (x0, y0), (math.ceil((bb.max.X - x0) / mesh - 1e-9), math.ceil((bb.max.Y - y0) / mesh - 1e-9))


def _plate_grid(name: str, solid: Shape, plate: tuple[float, float], band: tuple[float, float],
                mesh: float) -> shell_fe.Grid:
    """The plate (nominally z plate[0] .. plate[1]) as a grid on its nominal mid-plane, on the body's lattice
    (`_lattice`), its cells' thickness sampled over the band (`model`)."""
    (x0, y0), (nx, ny) = _lattice(mesh)
    xs, ys = x0 + mesh * (np.arange(nx) + 0.5), y0 + mesh * (np.arange(ny) + 0.5)
    zs, step = _samples(*band)
    t = sum(_inside(_section_segments(solid, Plane.XY.offset(z)), xs, ys).astype(float) for z in zs) * step
    for line in body.wall_lines():
        on = _on_footprint(line, xs, ys)
        t[on] = np.minimum(t[on], plate[1] - plate[0])
    return shell_fe.Grid(name, (x0, y0, _mid(plate)), (1.0, 0.0, 0.0), (0.0, 1.0, 0.0), mesh, t, _skin())


def _wall_grid(line: body.WallLine, solid: Shape, mesh: float) -> shell_fe.Grid:
    """The wall as a vertical grid from the bottom plate's mid-plane to the top's, centred on its line (`model`)."""
    z0, z1 = _mid(body.bottom_z()), _mid(body.top_z())
    rows = max(1, round((z1 - z0) / mesh))
    h = (z1 - z0) / rows
    a, b = np.array(line.a), np.array(line.b)
    length = float(np.linalg.norm(b - a))
    u = (b - a) / length
    cols = max(1, round(length / h))
    start = (length - cols * h) / 2                       # along the line from a to the grid's first cell
    along, zs = start + h * (np.arange(cols) + 0.5), z0 + h * (np.arange(rows) + 0.5)
    across, step = _samples(-line.half, line.half)
    bands = (body.bottom_z(), _top_band())
    outside = [j for j, z in enumerate(zs) if not any(lo <= z <= hi for lo, hi in bands)]
    if not outside:
        raise ValueError(f"wall {line.name}: every cell lies in a plate's band at mesh {mesh}")
    t = np.zeros((cols, rows))
    for j in outside:
        plane = Plane(origin=(a[0], a[1], zs[j]), x_dir=(u[0], u[1], 0.0), z_dir=(0.0, 0.0, 1.0))
        t[:, j] = _inside(_section_segments(solid, plane), along, across).sum(axis=1) * step
    for j in set(range(rows)) - set(outside):
        t[:, j] = t[:, min(outside, key=lambda k: abs(zs[k] - zs[j]))]
    origin = (a[0] + start * u[0], a[1] + start * u[1], z0)
    return shell_fe.Grid(line.name, origin, (u[0], u[1], 0.0), (0.0, 0.0, 1.0), h, t, _skin())


def _panel_z() -> tuple[float, float]:
    """The fuse panel's lap, nominally: FUSE_PANEL_T under the bottom plate."""
    z0 = body.bottom_z()[0]
    return z0 - P.FUSE_PANEL_T, z0


@functools.cache
def grids(mesh: float = MESH) -> dict[str, shell_fe.Grid]:
    """The model's grids sampled from body_solids(): "body_bottom", "body_top", "fuse_panel", then each wall line's by its
    name."""
    solids = {label: s for label, s, _ in body.body_solids()}
    out = {"body_bottom": _plate_grid("body_bottom", solids["body_bottom"], body.bottom_z(), body.bottom_z(), mesh),
           "body_top": _plate_grid("body_top", solids["body_top"], body.top_z(), _top_band(), mesh),
           "fuse_panel": _plate_grid("fuse_panel", solids["fuse_panel"], _panel_z(), (_panel_z()[0], P.BODY_FLOOR_TOP_Z),
                                     mesh)}
    for line in body.wall_lines():
        out[line.name] = _wall_grid(line, solids[line.label], mesh)
    return out


# --- the model ---

class BodyModel(NamedTuple):
    fe: shell_fe.ShellModel
    hips: dict[str, int]    # each leg's rigid hip's master node
    pad: int                # the arm pad's
    rail: int               # the battery rail's
    mesh: float             # mm, the plates' cells


@functools.cache
def model(mesh: float = MESH) -> BodyModel:
    """The body's shell model at the mesh (see the module's docstring). ValueError if a wall ties to no node of a plate,
    even under its own footprint (it would float), a rigid body joins under _RIGID_MIN_NODES nodes, or a hip's spot or a
    fuse panel bolt's spot on the panel or on the floor does."""
    return _build(grids(mesh))


def _build(gs: dict[str, shell_fe.Grid]) -> BodyModel:
    """The model on these grids (keyed as grids() keys them; "fuse_panel" may be left out, for a body without one): ties,
    then rigid bodies. See model()."""
    fe = shell_fe.ShellModel(P.MATERIAL_E[P.BODY_MATERIAL], P.MATERIAL_NU[P.BODY_MATERIAL])
    for grid in gs.values():
        fe.add_grid(grid)
    for line in body.wall_lines():
        for plate in ("body_bottom", "body_top"):
            if (fe.tie(line.name, plate) == 0
                    and fe.tie(line.name, plate, slack=line.half - body.WALL_SAMPLE_PAST) == 0):
                raise ValueError(f"wall {line.name} ties to no node of {plate}: it would float")
    where = {g: fe.nodes(g, lambda p: True) for g in ("body_bottom", "body_top", "fuse_panel") if g in gs}
    xyz = {g: np.array([fe.position(n) for n in ids]) for g, ids in where.items()}
    joined: set[int] = set()

    def caught(g: str, p, r: float) -> set[int]:
        return {where[g][k] for k in np.flatnonzero(np.linalg.norm(xyz[g] - p, axis=1) <= r)}

    def rigid(name: str, master, spots: list[tuple[str, tuple[float, float, float], float]],
              each_spot: bool = False) -> int:
        # plate nodes are joined only by these rigid bodies (the ties join wall nodes), so these are the ones it takes;
        # each_spot: every spot must join _RIGID_MIN_NODES of its own (a pair of spots that must both hold)
        mine = set().union(*(caught(*spot) for spot in spots))
        if len(mine - joined) < _RIGID_MIN_NODES:
            raise ValueError(f"rigid body {name} joins {len(mine - joined)} nodes, under {_RIGID_MIN_NODES}")
        for g, p, r in spots if each_spot else ():
            if (k := len(caught(g, p, r) - joined)) < _RIGID_MIN_NODES:
                raise ValueError(f"rigid body {name}'s spot on {g} at ({p[0]:.1f}, {p[1]:.1f}) joins {k} nodes, "
                                 f"under {_RIGID_MIN_NODES}")
        joined.update(mine)
        return fe.rigid(name, tuple(master), spots)

    z_bottom, z_top = _mid(body.bottom_z()), _mid(body.top_z())
    r_bolt = P.M3_HEAD_D / 2 + P.MIN_WALL
    hips = {n: rigid(f"hip_{n}", tuple(body.hip_location(n).position), _hip_spots(n), each_spot=True)
            for n in LEG_NAMES}
    pad = rigid("arm_pad", tuple(body_top.build().datums["arm_pad"].position),
                [("body_top", (x, y, z_top), r_bolt) for x, y in body_top.arm_holes()])
    batt = body.battery_location()
    rail = rigid("rail", tuple(batt.position),
                 [("body_bottom", (p.X, p.Y, z_bottom), r_bolt)
                  for p in ((batt * Location((x, y, 0.0))).position for x, y in battery_rail.bolt_points())])
    if "fuse_panel" in gs:                     # joined to the floor at its bolts only
        z_panel = _mid(_panel_z())
        for k, (x, y) in enumerate(fuse_panel.bolt_points()):
            rigid(f"fuse_panel_bolt_{k}", (x, y, body.bottom_z()[0]),
                  [("fuse_panel", (x, y, z_panel), r_bolt), ("body_bottom", (x, y, z_bottom), r_bolt)], each_spot=True)
    return BodyModel(fe, hips, pad, rail, gs["body_bottom"].h)


def _hip_spots(leg: str) -> list[tuple[str, tuple[float, float, float], float]]:
    """The hip's rigid body's spots (grid, centre, radius): round the coxa servo's two top case screws on the top plate,
    its two bottom case screws and the axle's boss on the bottom plate."""
    z_bottom, z_top = _mid(body.bottom_z()), _mid(body.top_z())
    r_screw = P.SERVO_SCREW_CBORE_D / 2 + P.MIN_WALL
    hip, servo = body.hip_location(leg).position, body.coxa_servo_location(leg)
    screws = [("body_top", (servo * Location(h)).position, z_top) for h in body_top._top_holes()]
    screws += [("body_bottom", (servo * Location(h)).position, z_bottom) for h in body_servo_pad.screw_holes()]
    spots = [(g, (p.X, p.Y, z), r_screw) for g, p, z in screws]
    return spots + [("body_bottom", (hip.X, hip.Y, z_bottom), P.PITCH_SPACER_D / 2 + P.MIN_WALL)]


def hip_spot_nodes(mesh: float = MESH) -> dict[str, list[int]]:
    """Each leg's hip spots' node counts, in _hip_spots order (top case screws, bottom case screws, the axle's boss)."""
    fe = model(mesh).fe
    return {n: [len(fe.nodes(g, lambda p, c=c, r=r: math.dist(p, c) <= r)) for g, c, r in _hip_spots(n)]
            for n in LEG_NAMES}


def panel_spot_nodes(mesh: float = MESH) -> list[tuple[int, int]]:
    """(panel, floor): the nodes each fuse panel bolt's rigid spots catch, in fuse_panel.bolt_points() order."""
    fe, r = model(mesh).fe, P.M3_HEAD_D / 2 + P.MIN_WALL
    z_panel, z_bottom = _mid(_panel_z()), _mid(body.bottom_z())
    near = lambda x, y, z: (lambda p: math.dist(p, (x, y, z)) <= r)
    return [(len(fe.nodes("fuse_panel", near(x, y, z_panel))), len(fe.nodes("body_bottom", near(x, y, z_bottom))))
            for x, y in fuse_panel.bolt_points()]


def _tripod_held(bm: BodyModel, tripod: Sequence[str]) -> dict[int, tuple[int, ...]]:
    """Held at the tripod: z at its three hips, x and y at its first (LEG_NAMES order), y at its second."""
    first, second, *rest = sorted(tripod, key=LEG_NAMES.index)
    held = {bm.hips[first]: (0, 1, 2), bm.hips[second]: (1, 2)}
    held.update({bm.hips[n]: (2,) for n in rest})
    return held


def _force() -> float:
    """N, F: the legs' check's governing foot force (R41)."""
    return stiffness.governing_force().newtons


# --- the cases ---

class Twist(NamedTuple):
    nm_per_deg: float           # N*m per degree of the front hips' turn
    shares: dict[str, float]    # of the turn between TWIST_STATIONS: "behind", "at" and "ahead" of the middle hips


def _section_turn(bm: BodyModel, s: shell_fe.Solution, x: float) -> float:
    """rad: the section's turn about x, the least-squares dz/dy of both plates' nodes within half a cell of x."""
    near = lambda p: abs(p[0] - x) <= bm.mesh / 2 + 1e-9
    nodes = [n for g in ("body_bottom", "body_top") for n in bm.fe.nodes(g, near)]
    y, w = np.array([bm.fe.position(n)[1] for n in nodes]), np.array([s.u(n)[2] for n in nodes])
    return float(np.polyfit(y, w, 1)[0])


def _twist(bm: BodyModel) -> tuple[Twist, shell_fe.Solution]:
    f = _force()
    lf, rf, lr, rr = (bm.hips[n] for n in ("LF", "RF", "LR", "RR"))
    solver = bm.fe.solver({lr: (0, 1, 2), rr: (0, 2)}, means=[([lf, rf], 2)])
    s = solver.solve({lf: (0.0, 0.0, f, 0.0, 0.0, 0.0), rf: (0.0, 0.0, -f, 0.0, 0.0, 0.0)})
    del solver
    span = bm.fe.position(lf)[1] - bm.fe.position(rf)[1]
    angle = (s.u(lf)[2] - s.u(rf)[2]) / span
    turns = [_section_turn(bm, s, x) for x in TWIST_STATIONS]
    shares = {k: (turns[i + 1] - turns[i]) / (turns[-1] - turns[0]) for i, k in enumerate(_SHARES)}
    return Twist(f * span / 1000.0 / math.degrees(angle), shares), s


def twist(mesh: float = MESH) -> Twist:
    """The twist case: the body's stiffness in N*m per degree of the front hips' turn, and where the turn happens."""
    return _twist(model(mesh))[0]


class HipCase(NamedTuple):
    leg: str
    stance: str
    tilt_deg: float     # the hip master's turn about the leg's moment's axis
    shift_mm: float     # its rise
    foot_mm: float      # the foot's rise they make: |shift + tilt |r||
    mm_per_n: float


def _hip_runs(bm: BodyModel) -> Iterator[tuple[HipCase, shell_fe.Solution]]:
    f = _force()
    for tripod in mass_report.tripods():
        solver = bm.fe.solver(_tripod_held(bm, tripod))
        for leg in (n for n in LEG_NAMES if n not in tripod):
            hip = bm.fe.position(bm.hips[leg])
            for stance in stiffness.STANCES_CHECKED:
                foot = stiffness.feet(stance, [leg])[0]
                r = np.array([foot.X - hip[0], foot.Y - hip[1], 0.0])
                moment = np.cross(r, (0.0, 0.0, f))
                s = solver.solve({bm.hips[leg]: (0.0, 0.0, f, *moment)})
                u = s.u(bm.hips[leg])
                tilt, shift = float(u[3:] @ moment / np.linalg.norm(moment)), float(u[2])
                foot_mm = abs(shift + tilt * float(np.linalg.norm(r)))
                yield HipCase(leg, stance, math.degrees(tilt), shift, foot_mm, foot_mm / f), s
        del solver


def hip_cases() -> list[HipCase]:
    """Each hip at the walk and low stances, held at the other tripod: F and its moment at the hip (LEG_NAMES order)."""
    order = lambda c: (LEG_NAMES.index(c.leg), stiffness.STANCES_CHECKED.index(c.stance))
    return sorted((c for c, _ in _hip_runs(model(MESH))), key=order)


class PadCase(NamedTuple):
    pose: str           # "stowed" or "pick"
    tilt_deg: float     # the pad's turn about a horizontal axis, |(theta x, theta y)| of its master
    gripper_mm: float   # the held item's movement it makes: the tilt x the item's distance from the pad
    deg_per_nm: float   # tilt per N*m of the load's horizontal moment


class _ArmLoad(NamedTuple):
    force: np.ndarray   # N, at the pad's master
    moment: np.ndarray  # N*mm, about it
    item: np.ndarray    # mm, the held item's centre


def _arm_load(q_deg: Sequence[float], pad: np.ndarray) -> _ArmLoad:
    """The arm at q_deg with the held item: its weight x SHOCK_FACTOR and the weight's moment about the pad."""
    a, kg = arm.arm_inertial(q_deg), arm.item_kg()
    item = arm.held_item_point(np.radians(np.asarray(q_deg, dtype=float))) / mass_report.M_PER_MM
    mass = a.mass + kg
    com = (a.mass * np.array(a.com) / mass_report.M_PER_MM + kg * item) / mass
    force = np.array([0.0, 0.0, -mass * stiffness.GRAVITY * P.SHOCK_FACTOR])
    return _ArmLoad(force, np.cross(com - pad, force), item)


def _pad_runs(bm: BodyModel) -> Iterator[tuple[PadCase, shell_fe.Solution]]:
    if arm.steps_missing():
        return
    pad = bm.fe.position(bm.pad)
    loads = {"stowed": _arm_load(P.ARM_STOW_DEG, pad),
             "pick": max((_arm_load(np.degrees(r.q), pad) for _, r in arm.far_corners()),
                         key=lambda load: float(np.linalg.norm(load.moment)))}
    held = {bm.hips[n]: (2,) for n in LEG_NAMES}
    held.update({bm.hips["LF"]: (0, 1, 2), bm.hips["RF"]: (0, 2)})
    solver = bm.fe.solver(held)
    for pose, load in loads.items():
        s = solver.solve({bm.pad: (*load.force, *load.moment)})
        tilt = float(np.hypot(*s.u(bm.pad)[3:5]))     # rad, its turn about any horizontal axis
        moment = float(np.linalg.norm(load.moment[:2]))
        yield PadCase(pose, math.degrees(tilt), tilt * float(np.linalg.norm(load.item - pad)),
                      math.degrees(tilt) / (moment / 1000.0)), s
    del solver


def pad_cases() -> list[PadCase]:
    """The arm pad, stowed and at the far pick corner with the larger moment; [] without the arm's STEPs."""
    return [c for c, _ in _pad_runs(model(MESH))]


class FloorCase(NamedTuple):
    tripod: tuple[str, ...]
    mm: float           # the rail's master's drop
    mm_per_n: float


def _floor_runs(bm: BodyModel) -> Iterator[tuple[FloorCase, shell_fe.Solution]]:
    w = P.BATT_MASS_G * mass_report.KG_PER_G * stiffness.GRAVITY * P.SHOCK_FACTOR
    for tripod in mass_report.tripods():
        solver = bm.fe.solver(_tripod_held(bm, tripod))
        s = solver.solve({bm.rail: (0.0, 0.0, -w, 0.0, 0.0, 0.0)})
        del solver
        mm = abs(float(s.u(bm.rail)[2]))
        yield FloorCase(tuple(tripod), mm, mm / w), s


def floor_cases() -> list[FloorCase]:
    """The battery floor under the pack's weight x SHOCK_FACTOR, held at each tripod."""
    return [c for c, _ in _floor_runs(model(MESH))]


def peak_stresses() -> dict[str, tuple[float, str]]:
    """Each case's peak skin stress (MPa) at its real load and its grid: "twist", "hip LF walk", ..., "arm pad stowed",
    "arm pad pick", "floor LF LR RM", ... An indicator only: it sits at the rigid bodies' edges and depends on the
    mesh."""
    return {name: s.peak_stress_mpa()[:2] for name, s in _named_runs(model(MESH))}


def _named_runs(bm: BodyModel) -> Iterator[tuple[str, shell_fe.Solution]]:
    """Every case's solution by its name, one support set's solver alive at a time."""
    yield "twist", _twist(bm)[1]
    for c, s in _hip_runs(bm):
        yield f"hip {c.leg} {c.stance}", s
    for c, s in _pad_runs(bm):
        yield f"arm pad {c.pose}", s
    for c, s in _floor_runs(bm):
        yield f"floor {' '.join(c.tripod)}", s


# --- the rows' pass rules (one definition: cad.checks' rows and the searches' `_judge` both use them) ---

def gain_ok(gain: float) -> bool:
    """The twist row's rule: its stiffness at least BODY_TWIST_GAIN_MIN x the baseline's, within BASELINE_RTOL."""
    return gain >= P.BODY_TWIST_GAIN_MIN * (1 - BASELINE_RTOL)


def softer(now: dict[str, float], baseline: dict[str, float]) -> bool:
    """The hips', arm pad's and battery floor's rows' rule, failed: some case is softer than its baseline beyond
    BASELINE_RTOL (a larger value is softer), or isn't a number (NaN: not measured, so not shown to be stiff)."""
    return any(not v <= baseline[k] * (1 + BASELINE_RTOL) for k, v in now.items())


def worst_ratio(now: dict[str, float], baseline: dict[str, float]) -> tuple[str, float]:
    """The case whose value is the largest multiple of its baseline, and the multiple."""
    case = max(now, key=lambda k: now[k] / baseline[k])
    return case, now[case] / baseline[case]


# --- the baseline and the report ---

def _table(name: str, rows: Sequence[tuple[str, float]], per_line: int) -> list[str]:
    """`name = {...}` as params.py lines, per_line entries a line; each value at full precision (repr), so the
    measured body's own numbers compare equal to it."""
    items = [f'"{k}": {v!r}' for k, v in rows]
    return ([f"{name} = {{"] + ["    " + ", ".join(items[k:k + per_line]) + "," for k in range(0, len(items), per_line)]
            + ["}"])


def baseline_params(commit: str, date: str) -> str:
    """The params.py block of the baseline (Task 3): today's body's per-unit-load numbers, measured on `commit`.
    FileNotFoundError without the arm's STEPs (the pad cases need them)."""
    if (missing := arm.steps_missing()):
        raise FileNotFoundError(f"the arm pad's baseline needs the arm's STEPs: {missing}")
    measured = f"measured {date} on {commit} (python -m cad.body_stiffness --baseline)"
    lines = ["# The body's stiffness baseline: the two-plate body with its spacer walls, "
             + measured.split(" (")[0] + ",",
             "# by python -m cad.body_stiffness --baseline. Per unit load, so the rows' ratios don't depend on the "
             "loads",
             f"BODY_BASELINE_TWIST_NM_PER_DEG = {float(twist().nm_per_deg)!r}   # N*m/deg, the twist case"]
    lines += _table("BODY_BASELINE_HIP_MM_PER_N", [(f"{c.leg} {c.stance}", c.mm_per_n) for c in hip_cases()], 2)
    lines += _table("BODY_BASELINE_PAD_DEG_PER_NM", [(c.pose, c.deg_per_nm) for c in pad_cases()], 2)
    lines += _table("BODY_BASELINE_FLOOR_MM_PER_N", [(" ".join(c.tripod), c.mm_per_n) for c in floor_cases()], 2)
    return "\n".join(lines)


# --- the window search (Task 9; the build never runs it) ---

_ZONE_PARAMS = {"body_bottom": "BODY_BOTTOM_WINDOW_ZONES", "body_top": "BODY_TOP_WINDOW_ZONES"}
_PLATES = {"body_bottom": body_bottom, "body_top": body_top}


class WindowTry(NamedTuple):
    nm_per_deg: float       # the twist case after the try
    gain: float             # its stiffness over the baseline's
    worst: str              # the case softest against its baseline: "hip LF walk", "arm pad pick", "floor LF LR RM"
    worst_ratio: float      # its per-unit-load number over its baseline's (1 or less passes)
    ok: bool                # every row passes: twist at least BODY_TWIST_GAIN_MIN x, no case softer than its baseline


def _set_zones(zones: dict[str, tuple[str, ...]]) -> None:
    """Set the plates' window-zone params and forget everything built from them: the plates, the outline (the brief
    lists it), the model and its grids."""
    for plate, name in _ZONE_PARAMS.items():
        setattr(P, name, tuple(zones[plate]))
    for f in (body_bottom.build, body_top.build, body.plate_outline, model, grids):
        f.cache_clear()


def _plates_g() -> float:
    """Grams: both plates at the mass model's effective density (the walls are the top plate's)."""
    return sum(mass_report.solid_inertial(m.build().solid, effective_density(m.build())).mass / mass_report.KG_PER_G
               for m in _PLATES.values())


def _judge() -> WindowTry:
    """The body as it now is against the goals the searches keep, by the rows' own rules (`gain_ok`, `softer`): the
    twist, the hips, the arm pad's pick pose (its stowed pose is reported only: BR14) and the battery floor."""
    tw = twist().nm_per_deg
    gain = tw / P.BODY_BASELINE_TWIST_NM_PER_DEG
    groups = [({f"hip {c.leg} {c.stance}": c.mm_per_n for c in hip_cases()},
               {f"hip {k}": v for k, v in P.BODY_BASELINE_HIP_MM_PER_N.items()}),
              ({f"arm pad {c.pose}": c.deg_per_nm for c in pad_cases() if c.pose == "pick"},
               {f"arm pad {k}": v for k, v in P.BODY_BASELINE_PAD_DEG_PER_NM.items()}),
              ({f"floor {' '.join(c.tripod)}": c.mm_per_n for c in floor_cases()},
               {f"floor {k}": v for k, v in P.BODY_BASELINE_FLOOR_MM_PER_N.items()})]
    groups = [(now, base) for now, base in groups if now]            # the pad's are none without the arm's STEPs
    worst, ratio = max((worst_ratio(now, base) for now, base in groups), key=lambda r: r[1])
    ok = gain_ok(gain) and not any(softer(now, base) for now, base in groups)
    return WindowTry(tw, gain, worst, ratio, ok)


def _line(head: str, grams: float, t: WindowTry, verdict: str) -> str:
    return (f"{head}: {grams:.1f} g saved; twist {t.nm_per_deg:.2f} N*m/deg ({t.gain:.2f} x); worst {t.worst} "
            f"{t.worst_ratio:.2f}; {verdict}")


def window_search(log=print) -> list[tuple[str, str, float, bool]]:
    """`_window_search`'s tries."""
    return _window_search(log)[0]


def _window_search(log) -> tuple[list[tuple[str, str, float, bool]], dict[str, tuple[str, ...]]]:
    """The skins' windows (spec 2026-12-02 section 4, Task 9): from no windows, try each plate's zones in the spec's
    order (cad.body.window_zones: "bay floor", "noses", "tab", "side boxes", "main box"; each zone on the bottom plate,
    then the top), each on top of the zones kept so far. A try sets the zone params and clears the caches; it keeps the
    zone only if every row still passes (`_judge`). A zone that adds no window is "nothing to cut", with no model run.
    Then one more line: every zone on at once, kept if it passes (BR37: a point past the kept set for Task 10).
    Each line goes to `log`. Returns (plate, zone, grams saved, kept), the last ("both", "all zones", grams saved
    against no windows, kept), and the zones kept by plate. The zone params are put back as they were. ValueError if the start (no windows) is under
    BODY_TWIST_GAIN_MIN: BR27 then turns lattice families off first, which this doesn't do."""
    before = {plate: getattr(P, name) for plate, name in _ZONE_PARAMS.items()}
    kept: dict[str, tuple[str, ...]] = {plate: () for plate in _ZONE_PARAMS}
    out = []
    try:
        _set_zones(kept)
        start, grams = _judge(), _plates_g()
        log(_line(f"start, no windows ({grams:.1f} g of plates)", 0.0, start, "the start"))
        if start.gain < P.BODY_TWIST_GAIN_MIN:
            raise ValueError(f"the start is {start.gain:.2f} x, under BODY_TWIST_GAIN_MIN: BR27's lattice step "
                             "comes first")
        for zone in dict.fromkeys(z for plate in _ZONE_PARAMS for z in body.window_zones(plate)):   # bottom's, top's
            for plate in (p for p in _ZONE_PARAMS if zone in body.window_zones(p)):
                area = sum(f.area for f in _PLATES[plate]._windows())
                trial = {**kept, plate: kept[plate] + (zone,)}
                _set_zones(trial)
                if sum(f.area for f in _PLATES[plate]._windows()) <= area + 1e-3:
                    log(f"{plate} {zone}: nothing to cut")
                    out.append((plate, zone, 0.0, False))
                    _set_zones(kept)
                    continue
                g = _plates_g()
                t = _judge()
                log(_line(f"{plate} {zone}", grams - g, t, "kept" if t.ok else "dropped"))
                out.append((plate, zone, grams - g, t.ok))
                if t.ok:
                    kept, grams = trial, g
                _set_zones(kept)
        every = {plate: tuple(body.window_zones(plate)) for plate in _ZONE_PARAMS}
        _set_zones({plate: () for plate in _ZONE_PARAMS})
        g0 = _plates_g()
        _set_zones(every)
        g = _plates_g()
        t = _judge()
        log(_line("both plates, every zone", g0 - g, t, "kept" if t.ok else "dropped"))
        out.append(("both", "all zones", g0 - g, t.ok))
        if t.ok:
            kept = every
        log(f"kept: {_ZONE_PARAMS['body_top']} = {kept['body_top']!r}; "
            f"{_ZONE_PARAMS['body_bottom']} = {kept['body_bottom']!r}")
    finally:
        _set_zones(before)
    return out, kept


# --- the wall search (Task 9c; the build never runs it) ---

_LATTICE_CELLS = (25.0, 30.0)   # mm: the BODY_LATTICE_CELL sizes the wall search tries (not a part dimension)


class WallTry(NamedTuple):
    stage: str              # "alone" (on the start) or "apply" (on top of what is kept so far)
    candidate: str          # "BODY_LATTICE_CELL 25", "lattice on W3 x ...", "cut W1 x -12..25 y 48..51"
    grams: float            # the structure's grams saved against the body it was tried on
    nm_per_deg: float       # the twist case after the try
    gain: float             # its stiffness over the baseline's
    worst: str              # the case softest against its baseline
    worst_ratio: float      # its per-unit-load number over its baseline's
    ok: bool                # every row passes (`_judge`)


class _WallState(NamedTuple):
    cell: float             # BODY_LATTICE_CELL
    cut: frozenset          # the BODY_WALLS rows cut
    lattice: bool           # every row's lattice flag on


def _structure_g() -> float:
    """Grams: the structure as the body's rows count it (mass_report.structure_mass_g)."""
    return mass_report.structure_mass_g()


def _clear_wall_caches() -> None:
    """Forget everything built from the walls, their bolts and the lattice: the layout, the plates (the walls are the
    top plate's, the foot bolts' cuts the bottom's), the fuse panel (its lap's notches round the foot bolts), the
    model and its grids."""
    body_walls.cache_clear()
    for f in (body_top.build, body_bottom.build, body_bottom.wall_bolt_cutter, fuse_panel.outline, fuse_panel.build,
              model, grids):
        f.cache_clear()


def _row_label(r: tuple) -> str:
    return f"{r[0]} x {r[1]:g}..{r[2]:g} y {r[3]:g}..{r[4]:g}"


def _never_cut(r: tuple, rows: Sequence[tuple]) -> bool:
    """The side boxes stay whole: W5, W6 and W7, and a row along x within a W5 or W6 row's x (W1 over the front side
    box, W4 over the rear one)."""
    name, x0, x1, y0, y1 = r[:5]
    if name in ("W5", "W6", "W7"):
        return True
    return x1 - x0 >= y1 - y0 and any(b[1] <= x0 and x1 <= b[2] for b in rows if b[0] in ("W5", "W6"))


def wall_search(log=print) -> list[WallTry]:
    """Trim the walls for weight (Task 9c), the side boxes kept, every row passing (`_judge`: twist at least
    BODY_TWIST_GAIN_MIN x). From the start (the params as they are, today's windows):
    - Alone: each candidate on the start: each of _LATTICE_CELLS for BODY_LATTICE_CELL (one that can't be laid is
      logged "can't", not tried); the lattice on every row whose lattice is off ("nothing to cut" if none is); each
      BODY_WALLS row cut but the side boxes' (`_never_cut`). Cutting a row takes its wall, arches, door, lattice and
      foot bolts (cad.body_walls: a bolt that holds a part stays as a post); BODY_SPARE_BOLTS follows W4's feet
      (the start's, or body_walls.spare_room's if fewer). Each: grams saved, twist, worst ratio, passes or fails.
    - Rank: by grams saved per N*m/deg of twist lost; one losing none first, by grams saved.
    - Apply in that order, each on top of those kept so far, kept only if every row passes (one model run each). One
      that failed alone isn't re-tried, one that saves no mass isn't applied, and at most one cell size is kept.
    - If a segment is kept cut: the window search (`_window_search`) once on the kept body, its zones kept.
    Each line goes to `log`; the last two give the params kept. Returns the tries. The params are put back as they
    were and the caches cleared, however it ends. ValueError if the start fails a row."""
    names = ("BODY_WALLS", "BODY_LATTICE_CELL", "BODY_SPARE_BOLTS", *_ZONE_PARAMS.values())
    before = {n: getattr(P, n) for n in names}
    rows, spares = tuple(P.BODY_WALLS), P.BODY_SPARE_BOLTS
    out: list[WallTry] = []

    def put(state: _WallState) -> None:
        P.BODY_LATTICE_CELL = state.cell
        P.BODY_WALLS = tuple(r[:6] + (True,) if state.lattice else r for r in rows if r not in state.cut)
        _clear_wall_caches()
        P.BODY_SPARE_BOLTS = min(spares, body_walls.spare_room())   # spare_room reads the feet only, which don't
                                                                    # hang on BODY_SPARE_BOLTS: the layout comes later

    def run(stage: str, label: str, state: _WallState, base_g: float) -> tuple[WallTry, float]:
        put(state)
        g = _structure_g()                       # builds the plates first: a lattice that can't be laid raises here
        t = _judge()
        return WallTry(stage, label, base_g - g, t.nm_per_deg, t.gain, t.worst, t.worst_ratio, t.ok), g

    try:
        start = _WallState(P.BODY_LATTICE_CELL, frozenset(), False)
        put(start)
        start_g = _structure_g()
        st = _judge()
        log(f"start: {start_g:.1f} g of structure; twist {st.nm_per_deg:.2f} N*m/deg ({st.gain:.2f} x); worst "
            f"{st.worst} {st.worst_ratio:.2f}; {'passes' if st.ok else 'fails'}")
        if not st.ok:
            raise ValueError("the start fails a row: the wall search starts from a body that passes")
        solid = [r for r in rows if not r[6]]
        changes = [(f"BODY_LATTICE_CELL {c:g}", lambda s, c=c: s._replace(cell=c), "cell") for c in _LATTICE_CELLS]
        changes.append(("lattice on " + ", ".join(_row_label(r) for r in solid) if solid
                        else "lattice on the solid walls", (lambda s: s._replace(lattice=True)) if solid else None,
                        "lattice"))
        changes += [(f"cut {_row_label(r)}", lambda s, r=r: s._replace(cut=s.cut | {r}), "cut")
                    for r in rows if not _never_cut(r, rows)]
        alone = []
        for label, change, kind in changes:
            if change is None:
                log(f"alone: {label}: nothing to cut: every wall's lattice is on")
                continue
            try:
                t, _ = run("alone", label, change(start), start_g)
            except ValueError as e:
                log(f"alone: {label}: can't: {e}")
                continue
            log(_line(f"alone: {label}", t.grams, t, "passes" if t.ok else "fails"))
            out.append(t)
            alone.append((t, change, kind))

        def rank(item) -> tuple:
            t = item[0]
            lost = st.nm_per_deg - t.nm_per_deg
            return (0, -t.grams) if lost <= 0 else (1, -t.grams / lost)

        alone.sort(key=rank)
        log("rank: " + ", ".join(t.candidate for t, _, _ in alone))
        kept, kept_g, cell_kept = start, start_g, False
        for t0, change, kind in alone:
            label = t0.candidate
            if not t0.ok:
                log(f"apply: {label}: skipped: failed alone")
                continue
            if t0.grams <= 0:
                log(f"apply: {label}: skipped: {'adds mass' if t0.grams < 0 else 'saves nothing'}")
                continue
            if kind == "cell" and cell_kept:
                log(f"apply: {label}: skipped: a cell size is kept")
                continue
            trial = change(kept)
            try:
                t, g = run("apply", label, trial, kept_g)
            except ValueError as e:
                log(f"apply: {label}: can't: {e}")
                continue
            log(_line(f"apply: {label}", t.grams, t, "kept" if t.ok else "dropped"))
            out.append(t)
            if t.ok:
                kept, kept_g, cell_kept = trial, g, cell_kept or kind == "cell"
        put(kept)
        zones = {plate: getattr(P, name) for plate, name in _ZONE_PARAMS.items()}
        if kept.cut:
            zones = _window_search(log)[1]
        log(f"kept: BODY_LATTICE_CELL = {P.BODY_LATTICE_CELL!r}; BODY_SPARE_BOLTS = {P.BODY_SPARE_BOLTS}; "
            f"{_ZONE_PARAMS['body_top']} = {tuple(zones['body_top'])!r}; "
            f"{_ZONE_PARAMS['body_bottom']} = {tuple(zones['body_bottom'])!r}")
        log(f"kept: BODY_WALLS = {P.BODY_WALLS!r}")
    finally:
        for n, v in before.items():
            setattr(P, n, v)
        _clear_wall_caches()
    return out


def main(argv: Sequence[str] | None = None) -> int:
    ap = argparse.ArgumentParser(prog="python -m cad.body_stiffness", description="The body's shell model's cases.")
    ap.add_argument("--baseline", nargs=2, metavar=("COMMIT", "DATE"), help="print the params.py block of the baseline")
    ap.add_argument("--search-windows", action="store_true", help="run the window search (Task 9), a line per try")
    ap.add_argument("--search-walls", action="store_true", help="run the wall search (Task 9c), a line per try")
    args = ap.parse_args(argv)
    if args.baseline:
        print(baseline_params(*args.baseline))
        return 0
    if args.search_windows:
        window_search(lambda line: print(line, flush=True))
        return 0
    if args.search_walls:
        wall_search(lambda line: print(line, flush=True))
        return 0
    f = stiffness.governing_force()
    print(f"the body's shell model, mesh {MESH:g} mm; F {f.newtons:.2f} N ({f.source})")
    tw = twist()
    print(f"twist: {tw.nm_per_deg:.3f} N*m/deg; its shares: " + ", ".join(f"{k} {v:.3f}" for k, v in tw.shares.items())
          + f" (the rear: behind the middle hips, {tw.shares['behind']:.3f})")
    print("hips (held at the other tripod):")
    for c in hip_cases():
        print(f"  {c.leg} {c.stance}: tilt {c.tilt_deg:.4f} deg, shift {c.shift_mm:.4f} mm, foot {c.foot_mm:.4f} mm, "
              f"{c.mm_per_n:.3e} mm/N")
    pads = pad_cases()
    print("arm pad (held at the six hips):" if pads
          else f"arm pad: skipped: arm STEP files missing ({arm.steps_missing()})")
    for c in pads:
        print(f"  {c.pose}: tilt {c.tilt_deg:.4f} deg, gripper {c.gripper_mm:.3f} mm, {c.deg_per_nm:.4f} deg/(N*m)")
    print("battery floor (held at the tripod):")
    for c in floor_cases():
        print(f"  {' '.join(c.tripod)}: {c.mm:.4f} mm, {c.mm_per_n:.3e} mm/N")
    print("peak stress (an indicator: it sits at the rigid bodies' edges and depends on the mesh):")
    for name, (mpa, grid) in peak_stresses().items():
        print(f"  {name}: {mpa:.2f} MPa in {grid}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
