"""Foot deflection from beam theory (Task 15). Not FEA.

Each printed link, the femur and the tibia, is a beam along its axis, integrated over stations (`stations`: equal
steps of at most STATION_STEP, a station at the middle of each). Each step is cut square to the axis at samples at
most SAMPLE_STEP apart (R42), so a short neck (the femur's, where the knee plate's hub hole meets the arm's plug
window) is not stepped over: for the deflection a station takes its samples in series (`link_tables`: 1/I the mean of
their 1/I, so the neck counts over its own length), for the stress its weakest sample; a sample on a part face square
to the axis is taken just either side of it and the weaker kept, so no section depends on which side OCCT returns. A
section
counts its skin only (`section_properties`): the section less its inward 2D offset by the link print class's walls x
PRINT_LINE_W (PRINT_SETTINGS["link"]), so the infill counts for nothing, which errs on the safe side (the spec). A
face OCCT can't offset whole is offset wire by wire (`_inside_by_wire`); where that fails too or the offset leaves
nothing inside, the whole section face is skin. That fallback is right for a face thinner
than the skin, not for one whose offset OCCT fails on (then the face's infill counts as skin): `offset_fallbacks`
counts both kinds, and cad.checks.run_all's "stiffness: weakest sections" row reports them. The leg stands at a stance, the force F
vertical at the foot's contact point (straight under the foot sphere's centre), and the unit-load method gives the
foot's vertical deflection

    delta = sum over the stations of F d(s)^2 ds / (LEG_E I(s))  +  F e_u(s)^2 ds / GA(s) where a web carries shear

with d(s) the horizontal lever from the station (on the link's axis) to the foot in the leg plane and I(s) the
station's sections in series, each section's second moment about its centroid, bending about the joint-parallel axis
(y in both link frames); GA(s) the shear stiffness of the femur's truss web over its span (femur.web_ga, the leg
redesign's Task 4) and e_u the axis's horizontal component there (`compliance`, through `link_deflection`).
Ignored: the coxa bracket's and the servos' compliance (the bracket, the STS3250 and the knee STS3215 count as
rigid, and the femur's knee box counts without the servo inside it, unless `link_tables(housing=True)` counts its
housing in torsion), shear and axial strain elsewhere, the TPU foot cap and the joints' play. Task 17's README says
so. The femur is cut without its crush ribs (femur.without_ribs).

The foot force (R41) is the larger of
- the brief's F = FEMUR_LOAD_NM / LOW_REACH x SHOCK_FACTOR (`brief_force`, 33 N: the low stance's femur torque, from
  the sim's 4.2 kg estimate, as a force at the low stance's reach), and
- the worst leg's static vertical foot force x SHOCK_FACTOR (`static_foot_loads`): the CAD robot with the arm
  (cad.mass_report.robot_inertial, its CoM at the walk stance) with the battery at either end of its rail, on
  either tripod, the feet at the walk or the low stance; each tripod's three forces come from statics (they carry
  the weight and balance its moments about x and y at the CoM).
The deflection is worked out in the walk and the low poses (the spec: the worse of the walking and low stance
loads); cad.checks.run_all's hard row is the worse against DEFLECTION_MAX. Reported (R42): the bending stress M c / I
under that force, M = F x the sample's lever and c its section's farthest fibre, at each link's weakest section and
at its peak, against LEG_LAYER_MPA.

The leg redesign's load cases (cad.loads: LC1 the governing force, LC2 with a sideways force, LC3 the stall envelope)
take the leg in three directions (`evaluate`). Each link is a table of rows, one per station (`link_tables`); the
tibia's are cut from its yoke and shank fused (cad.parts.tibia.link_solid) square to its bowed axis, but for its
shank's lattice, whose rows are formulas (cad.parts.tibia_shank.lattice_section; `lattice_member_forces` for its
chords and diagonals). For the
deflection, its samples in series: their second moments about the joint axis (in-plane bending) and about the
in-plane axis square to it (sideways bending), and the torsion constants of Prandtl solves on their skins (cad.torsion)
at most TORSION_STEP apart, except where the femur's plate couples carry its torsion
(cad.parts.femur.torsion_couples). For the stress, its weakest sample: its farthest fibres, section moduli and the
peak shear of its own Prandtl solve (inside a plate couple, its plates' in-plane shear). At each row
`section_loads` takes the foot forces' moment about the section (in-plane, sideways and the torque) at its point in the
leg plane (`link_point`); the unit-load method (`link_deflection`) sums the foot's deflection along the in-plane force
and sideways, and each row's sigma_eq = sqrt((sigma_in + sigma_lat)^2 + 3 tau^2) is judged against
cad.loads.allowable_mpa, along or across the print's layers (the tibia's cheeks bend across them).

Units: mm, N and MPa (N/mm^2); the robot's mass and CoM come from cad.mass_report in kg and m.
"""
from __future__ import annotations

import functools
import math
from typing import Callable, NamedTuple, Sequence

import numpy as np
from build123d import Compound, Face, GeomType, Location, Plane, Shape, Vector
from OCP.BRepAlgoAPI import BRepAlgoAPI_Common, BRepAlgoAPI_Cut
from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeFace
from OCP.BRepClass import BRepClass_FaceClassifier
from OCP.BRepGProp import BRepGProp
from OCP.BRepOffsetAPI import BRepOffsetAPI_MakeOffset
from OCP.BRep import BRep_Tool
from OCP.BRepTools import BRepTools
from OCP.GeomAbs import GeomAbs_Arc
from OCP.GProp import GProp_GProps
from OCP.Standard import Standard_Failure
from OCP.TopAbs import TopAbs_FACE, TopAbs_IN, TopAbs_VERTEX, TopAbs_WIRE
from OCP.TopExp import TopExp_Explorer
from OCP.TopoDS import TopoDS

from cad import assembly, leg, loads, mass_report
from cad import params as P
from cad.parts import femur as femur_mod
from cad.parts import tibia as tibia_mod
from cad.parts import tibia_shank
from cad.stances import STANCES

STATION_STEP = 5.0     # mm, the brief's station spacing along a link (not a part dimension)
SAMPLE_STEP = 0.5      # mm, R42: the section samples within a station's step lie at most this far apart
TORSION_STEP = 2.0     # mm: a station's torsion is solved at samples at most this far apart (each solve ~0.1 s; the
                       # spec's model solved every 2 mm), not a part dimension
GRAVITY = 9.81         # m/s^2, MuJoCo's default
STANCES_CHECKED = ("walk", "low")   # the spec's walking and low stances
_AREA_TOL = 1e-9       # mm^2: an offset region no bigger than this has vanished (not a part dimension)
_CLASSIFY_TOL = 1e-7   # mm, the point-in-face test's tolerance (not a part dimension)
_ON_FACE_TOL = 1e-6    # mm: a sample this close to a part face square to the beam lies on it (not a part dimension)
_FACE_NUDGE = 0.01     # mm: such a sample is taken this far either side of the face (not a part dimension)


# --- sections ---

def _explore(topo, kind) -> list:
    out, ex = [], TopExp_Explorer(topo, kind)
    while ex.More():
        out.append(ex.Current())
        ex.Next()
    return out


def _moments(face, origin: np.ndarray, a: np.ndarray, b: np.ndarray) -> np.ndarray:
    """(area, first moment, second moment) of a planar face for bending about the axis a through `origin`: the
    moments of its distance along b (in the plane, square to a) from origin. mm^2, mm^3, mm^4."""
    g = GProp_GProps()
    BRepGProp.SurfaceProperties_s(face, g)
    area, c, j = g.Mass(), g.CentreOfMass(), g.MatrixOfInertia()        # the tensor about the centroid
    jc = np.array([[j.Value(r + 1, k + 1) for k in range(3)] for r in range(3)])
    v = float((np.array([c.X(), c.Y(), c.Z()]) - origin) @ b)
    return np.array([area, area * v, float(a @ jc @ a) + area * v * v])


FAILED, VANISHED = "failed", "vanished"   # why a face's offset fell back to the whole face (_inside_offset)


def _inside_offset(face, skin: float, origin, a, b) -> tuple[np.ndarray | None, str]:
    """The moments of what the face's inward 2D offset by `skin` leaves inside (OCCT's offset of all its wires
    together): each closed offset loop as a face, signed by how many other loops hold it (a hole's loop inside the
    outer one's counts negative), and "". Where OCCT can't offset the face whole, it is offset wire by wire
    (_inside_by_wire). (None, FAILED) when both fail or it leaves more than the face, (None, VANISHED) when it leaves
    nothing (the face is thinner than twice the skin)."""
    try:
        mo = BRepOffsetAPI_MakeOffset(face, GeomAbs_Arc)
        mo.Perform(-skin)
        done = mo.IsDone()
        wires = _explore(mo.Shape(), TopAbs_WIRE) if done else []
        loops = [BRepBuilderAPI_MakeFace(TopoDS.Wire(w), True) for w in wires]
        loops = [m.Face() for m in loops if m.IsDone()]
    except Standard_Failure:
        done = False
    if done:
        if not loops:
            return None, VANISHED
        total = np.zeros(3)
        for k, loop in enumerate(loops):
            p = BRep_Tool.Pnt_s(TopoDS.Vertex(_explore(loop, TopAbs_VERTEX)[0]))
            depth = sum(BRepClass_FaceClassifier(other, p, _CLASSIFY_TOL).State() == TopAbs_IN
                        for m, other in enumerate(loops) if m != k)
            total += (-1) ** depth * _moments(loop, origin, a, b)
    else:
        total = _inside_by_wire(face, skin, origin, a, b)
        if total is None:
            return None, FAILED
    face_area = _moments(face, origin, a, b)[0]
    if total[0] <= _AREA_TOL:
        return None, VANISHED
    return (total, "") if total[0] < face_area else (None, FAILED)


def _offset_loops(wire, depth: float) -> list | None:
    """Faces of the closed loops OCCT's 2D offset of the region inside `wire` by `depth` (outward when positive)
    leaves, or None when it fails."""
    try:
        mo = BRepOffsetAPI_MakeOffset(BRepBuilderAPI_MakeFace(wire, True).Face(), GeomAbs_Arc)
        mo.Perform(depth)
        if not mo.IsDone():
            return None
        return [BRepBuilderAPI_MakeFace(TopoDS.Wire(w), True).Face() for w in _explore(mo.Shape(), TopAbs_WIRE)]
    except Standard_Failure:
        return None


def _inside_by_wire(face, skin: float, origin, a, b) -> np.ndarray | None:
    """The moments of the face's inward offset by `skin`, wire by wire, where OCCT's offset of the face whole fails
    (it can where a thin wall's offset is about to vanish: the tibia's hollow foot block at s 151.4, Task 6): the
    region inside the outer wire shrunk by it (its pieces: a shrunk region holds no holes) less each hole grown by it
    (to one loop: a hole whose growth would ring an island gives None). None when an offset fails."""
    outer = BRepTools.OuterWire_s(face)
    holes = [TopoDS.Wire(w) for w in _explore(face, TopAbs_WIRE) if not TopoDS.Wire(w).IsSame(outer)]
    pieces, grown = _offset_loops(outer, -skin), [_offset_loops(h, skin) for h in holes]
    if pieces is None or any(g is None or len(g) != 1 for g in grown):
        return None
    total = np.zeros(3)
    for piece in pieces:
        for g in grown:
            piece = BRepAlgoAPI_Cut(piece, g[0]).Shape()
        for f in _explore(piece, TopAbs_FACE):
            total += _moments(TopoDS.Face(f), origin, a, b)
    return total


def _skin() -> float:
    """mm, the skin a section counts: the link print class's walls x PRINT_LINE_W."""
    return P.PRINT_SETTINGS["link"][0] * P.PRINT_LINE_W


def _section_faces(solid: Shape, plane: Plane) -> list:
    bb = solid.bounding_box()
    reach = (bb.center() - plane.origin).length + bb.diagonal / 2      # the solid lies this close to the origin
    cut = Face.make_rect(4 * reach, 4 * reach, plane)
    return [TopoDS.Face(f) for f in _explore(BRepAlgoAPI_Common(solid.wrapped, cut.wrapped).Shape(), TopAbs_FACE)]


class Section(NamedTuple):
    i: float       # mm^4, the second moment about the centroidal axis
    c: float       # mm, the farthest fibre from that axis, square to it in the plane
    faces: int = 0     # the section's faces
    failed: int = 0    # of them, faces whose skin offset failed: counted whole as skin
    vanished: int = 0  # faces the offset left nothing of (thinner than the skin): whole skin, rightly


def section_properties(solid: Shape, plane: Plane, axis: Vector, skin_only: bool = True) -> Section:
    """The solid's section by the plane, bending about `axis` (in the plane): its second moment about its centroid
    and its farthest fibre from the centroidal axis. skin_only: the section less its inward 2D offset by the link
    print class's walls x PRINT_LINE_W, the centroid the skin's (its farthest fibre is the section's, on the outline);
    where a section face's offset fails (whole and wire by wire: _inside_offset) or vanishes, that whole face counts
    as solid."""
    n, a = np.array(tuple(plane.z_dir)), np.array(tuple(axis.normalized()))
    if abs(float(n @ a)) > 1e-9:
        raise ValueError(f"the bending axis {tuple(axis)} must lie in the section plane")
    b, origin = np.cross(n, a), np.array(tuple(plane.origin))
    faces = _section_faces(solid, plane)
    if not faces:
        raise ValueError(f"no material in the section at {tuple(plane.origin)}")
    skin = _skin()
    total = np.zeros(3)
    why = []
    for f in faces:
        m = _moments(f, origin, a, b)
        inner, reason = _inside_offset(f, skin, origin, a, b) if skin_only else (None, "")
        why.append(reason)
        total += m if inner is None else m - inner
    area, first, second = total
    centre = first / area                                                # along b from the plane's origin
    local = Plane(origin=plane.origin, x_dir=tuple(a), z_dir=tuple(n))  # its y is b
    bb = local.to_local_coords(Compound([Face(f) for f in faces])).bounding_box()
    return Section(float(second - first * first / area), float(max(bb.max.Y - centre, centre - bb.min.Y)),
                   len(faces), why.count(FAILED), why.count(VANISHED))


def section_second_moment(solid: Shape, plane: Plane, axis: Vector, skin_only: bool = True) -> float:
    """mm^4: the second moment of the solid's section by the plane about the section's centroid, bending about
    `axis` (in the plane), as section_properties."""
    return section_properties(solid, plane, axis, skin_only).i


# --- beams ---

class Sample(NamedTuple):
    s: float       # mm along the beam from its start
    i: float       # mm^4, the section's second moment
    c: float       # mm, its farthest fibre
    faces: int = 0     # its section's faces, and of them those whose skin offset failed or vanished (Section)
    failed: int = 0
    vanished: int = 0
    i_lat: float = 0.0  # mm^4 and mm: the same about the in-plane axis square to the bending axis (sideways bending)
    c_lat: float = 0.0


class Station(NamedTuple):
    s: float                     # mm along the beam from its start
    ds: float                    # mm of beam it stands for
    samples: tuple[Sample, ...]  # its step's sections, at most SAMPLE_STEP apart

    @property
    def weakest(self) -> Sample:
        return min(self.samples, key=lambda x: x.i)

    @property
    def i(self) -> float:
        """mm^4, the step's weakest section: what beam_deflection takes (the leg's rows take its samples in series)."""
        return self.weakest.i


def stations(length: float, step: float = STATION_STEP) -> list[tuple[float, float]]:
    """(s, ds): 0 .. length in equal steps of at most `step`, a station at the middle of each."""
    n = math.ceil(length / step - 1e-9)
    return [((k + 0.5) * length / n, length / n) for k in range(n)]


def _square_faces(solid: Shape, plane: Plane) -> list[float]:
    """Where the solid's planar faces square to the plane's normal lie along it, from the plane's origin."""
    n = Vector(plane.z_dir)
    return [(f.center() - plane.origin).dot(n) for f in solid.faces()
            if f.geom_type == GeomType.PLANE and abs(abs(f.normal_at().dot(n)) - 1.0) < 1e-9]


def _sample(solid: Shape, cut: Callable[[float], Plane], axis: Vector, s: float, skin_only: bool,
            faces: Sequence[float]) -> Sample:
    """The section by cut(s), bending about `axis` and about the in-plane axis square to it (i_lat, c_lat); on a part
    face square to the beam, the weaker of the two just either side."""
    def section(v: float) -> Sample:
        plane = cut(v)
        lat = section_properties(solid, plane, plane.z_dir.cross(axis), skin_only)
        return Sample(v, *section_properties(solid, plane, axis, skin_only), i_lat=lat.i, c_lat=lat.c)
    at = [s - _FACE_NUDGE, s + _FACE_NUDGE] if any(abs(s - f) < _ON_FACE_TOL for f in faces) else [s]
    return min((section(v) for v in at), key=lambda x: x.i)


def beam_stations(solid: Shape, plane: Plane, length: float, axis: Vector, skin_only: bool = True,
                  step: float = STATION_STEP, sample_step: float = SAMPLE_STEP,
                  plane_at: Callable[[float], Plane] | None = None, start: float = 0.0) -> tuple[Station, ...]:
    """The solid as a beam along `plane`'s normal from its origin, from `start` along it, `length` long: per station,
    its step's sections (by the plane moved along its normal, or by plane_at(s) when given: a curved axis's planes;
    bending about `axis`) at samples at most sample_step apart, one at the middle of each sub-step. The part faces a
    sample is nudged off are those square to `plane`'s normal, where they lie along it."""
    faces, cut = _square_faces(solid, plane), plane_at or plane.offset
    return tuple(Station(start + s, ds, tuple(_sample(solid, cut, axis, start + s - ds / 2 + u, skin_only, faces)
                                              for u, _ in stations(ds, sample_step)))
                 for s, ds in stations(length, step))


def beam_deflection(beam: Sequence[Station], lever: Callable[[float], float], force: float) -> float:
    """mm, the integration helper: sum of force d(s)^2 ds / (LEG_E I(s)) over the beam's stations, d = lever(s) the
    station's lever (mm) to the force (N)."""
    return sum(force * lever(st.s) ** 2 * st.ds / (P.LEG_E * st.i) for st in beam)


# --- the leg ---

def _beam_planes() -> dict[str, tuple[Plane, float]]:
    """Each link's beam in its link frame: the section plane at its start (normal along the beam), its length."""
    return {"femur": (Plane(origin=(0, 0, 0), x_dir=(0, 1, 0), z_dir=(1, 0, 0)), P.FEMUR_LEN),
            "tibia": (_section_plane("tibia", 0.0), P.TIBIA_LEN - P.FOOT_R)}


def _section_plane(link: str, s: float) -> Plane:
    """The link's section plane s along its beam, in its link frame: the femur's moved along its straight axis, the
    tibia's on its bowed axis (tibia.axis_point), square to it."""
    if link == "tibia":
        t = tibia_mod.axis_tangent(s)
        return Plane(origin=tuple(tibia_mod.axis_point(s)), x_dir=(-t.Z, 0.0, t.X), z_dir=tuple(t))
    plane, _ = _beam_planes()[link]
    return plane.offset(s)


def _link_solid(link: str, plate: tuple[float, float] | None = None) -> Shape:
    """The link's printed parts, in its link frame: the femur without its crush ribs (crushed by design, they carry
    nothing) and the belly plate fused on where it is anchored, or over `plate` (x0, x1) instead (femur.link_solid, the
    leg redesign's Task 10); the tibia's yoke and shank fused (tibia.link_solid)."""
    return femur_mod.link_solid(plate) if link == "femur" else tibia_mod.link_solid()


def _lattice_span() -> tuple[float, float]:
    """s of the tibia shank's lattice, between its two blocks: its rows are tibia_shank.lattice_section's."""
    return P.TIBIA_JOINT_S + P.SHANK_TOP_BLOCK, tibia_shank.foot_block_top_s()


def _cut_spans(link: str) -> list[tuple[float, float]]:
    """The spans of the link cut into sections: the femur whole; the tibia either side of its shank's lattice."""
    _, length = _beam_planes()[link]
    if link == "femur":
        return [(0.0, length)]
    a, b = _lattice_span()
    return [(0.0, a), (b, length)]


@functools.cache
def _beam(link: str, plate: tuple[float, float] | None = None) -> tuple[Station, ...]:
    """The link's stations (`link_beams`), the femur's belly plate fused over `plate` if given (`_link_solid`)."""
    plane, _ = _beam_planes()[link]
    joint = Vector(0, 1, 0)                     # both pitch joints turn about the link frames' y
    return sum((beam_stations(_link_solid(link, plate), plane, b - a, joint, start=a,
                              plane_at=functools.partial(_section_plane, link)) for a, b in _cut_spans(link)), ())


@functools.cache
def _link_beams() -> tuple[tuple[str, tuple[Station, ...]], ...]:
    return tuple((link, _beam(link)) for link in _beam_planes())


def link_beams() -> dict[str, tuple[Station, ...]]:
    """The femur (from its axis to the knee) and the tibia (from the knee to the foot centre, less its shank's
    lattice, which has no sections to cut) as beams: their printed parts' skins, bending about the joint axis."""
    return dict(_link_beams())


class Row(NamedTuple):
    """A link's station as the load cases take it (link_tables): i_in, i_lat and j are stiffnesses, for the deflection;
    c_in, c_lat, z_in, z_lat and tau are for the stress."""
    s: float                 # mm along the link from its start
    ds: float                # mm of link it stands for
    i_in: float              # mm^4, bending in the leg plane (about the joint axis)
    i_lat: float             # mm^4, bending sideways (about the in-plane axis square to the joint axis)
    c_in: float              # mm, the farthest fibre from each of those axes
    c_lat: float
    j: float                 # mm^4, the torsion constant
    tau: float               # MPa per N.mm of torque, the peak shear stress
    ga: float | None = None  # N, the shear stiffness where a lattice or a truss web carries the shear (else rigid)
    along: bool = True       # the section bends along the print's layers (else across them)
    source: str = "cut"      # "cut" (a section cut), "couple" (its j a plate couple's) or "lattice"
    z_in: float | None = None   # mm^3, the section moduli for the stress; None: i / c
    z_lat: float | None = None
    s_stress: float | None = None   # mm, where the stress fields' section lies (the stress is taken there); None: s


def _stress_s(r: Row) -> float:
    """mm along the link, where the row's stress is taken: its stress sample's s, else its own."""
    return r.s if r.s_stress is None else r.s_stress


def _in_couple(r: Row, couples: Sequence) -> Row:
    """The row with its j and its peak shear per N.mm from the plate couple whose span holds it, if any (the couple's
    plates' in-plane shear, femur.torsion_couples). Membership is by the station's centre (r.s), while its bending
    stress is taken at its weakest sample (s_stress): a station straddling a couple's end takes the couple's tau with
    a sample's moduli from either side of it. The plates' in-plane bending isn't counted (femur.torsion_couples)."""
    c = next((c for c in couples if c.s0 <= r.s < c.s1), None)
    return r if c is None else r._replace(j=c.j, tau=c.tau, source="couple")


def _series(values: Sequence[float]) -> float:
    """The stiffness of equal lengths in series: 1 / the mean of 1 / each."""
    return len(values) / sum(1.0 / v for v in values)


def _torsion_samples(st: Station) -> list[tuple[Sample, float]]:
    """The samples a station's torsion is solved at, at most TORSION_STEP apart, each with the length it stands for:
    its samples split into ceil(ds / TORSION_STEP) runs of neighbours, each run's middle one."""
    n = len(st.samples)
    runs = np.array_split(np.arange(n), math.ceil(st.ds / TORSION_STEP - 1e-9))
    return [(st.samples[run[len(run) // 2]], st.ds * len(run) / n) for run in runs]


@functools.cache
def _prandtl(link: str, s: float, plate: tuple[float, float] | None = None) -> tuple[float, float]:
    """(J mm^4, peak shear per N.mm) of the link's skin cut s along it (cad.torsion), the femur's belly plate fused
    over `plate` if given (`_link_solid`)."""
    from cad import torsion          # here, not at the top: cad.torsion imports this module
    r = torsion.raster(_link_solid(link, plate), _section_plane(link, s))
    return torsion.prandtl(torsion.skin(r, _skin()), r.res)


def _lattice_rows() -> list[Row]:
    """The tibia shank's lattice as rows, a station at most STATION_STEP long each (tibia_shank.lattice_section: the
    chords for bending, Bredt J with the faces' lattice-equivalent thickness, the side faces' GA for shear), along the
    layers (it prints on its horn-side face, its axis on the bed)."""
    a, b = _lattice_span()
    out = []
    for s, ds in stations(b - a):
        x = tibia_shank.lattice_section(a + s)
        out.append(Row(a + s, ds, x.i_in, x.i_lat, x.c_in, x.c_lat, x.j, x.tau, ga=x.ga, source="lattice"))
    return out


@functools.cache
def _rows(link: str, plate: tuple[float, float] | None = None) -> tuple[Row, ...]:
    """The link's rows (`link_tables`, without the housing), the femur's belly plate fused over `plate` if given."""
    rows = []
    for st in _beam(link, plate):
        w = st.weakest
        j = st.ds / sum(ds / _prandtl(link, x.s, plate)[0] for x, ds in _torsion_samples(st))
        rows.append(Row(st.s, st.ds, _series([x.i for x in st.samples]), _series([x.i_lat for x in st.samples]),
                        w.c, w.c_lat, j, _prandtl(link, w.s, plate)[1],
                        along=not (link == "tibia" and w.s < P.TIBIA_KNEE_R),    # the cheeks bend across them
                        z_in=w.i / w.c, z_lat=w.i_lat / w.c_lat, s_stress=w.s))
    if link == "femur":
        x0, x1, ga = femur_mod.web_ga()                      # the truss web carries the shear over its span
        couples = femur_mod.torsion_couples()
        return tuple(_in_couple(r, couples)._replace(ga=ga if x0 <= r.s < x1 else None) for r in rows)
    return tuple(sorted(rows + _lattice_rows(), key=lambda r: r.s))


@functools.cache
def _link_tables() -> tuple[tuple[str, tuple[Row, ...]], ...]:
    return tuple((link, _rows(link)) for link in _beam_planes())


def housing_j() -> float:
    """mm^4, the knee STS3215's housing as a torsion constant in the legs' plastic (spec s7.1, s8; the leg redesign's Task 7): Bredt on
    its walls' mid-lines, (body[2] - wall) x (body[1] - wall), J = 4 A^2 / (perimeter / wall), wall
    STS3215_HOUSING_WALL, scaled by STS3215_HOUSING_G / LEG_G (both estimates)."""
    g, t = P.STS3215_GEOM, P.STS3215_HOUSING_WALL
    a, b = g.body[2] - t, g.body[1] - t
    return 4 * (a * b) ** 2 / (2 * (a + b) / t) * P.STS3215_HOUSING_G / P.LEG_G


def _housed(link: str, rows: Sequence[Row]) -> tuple[Row, ...]:
    """The rows with the knee servo's housing in the femur's torsion (`housing_j` in femur.housing_zone)."""
    lo, hi = femur_mod.housing_zone()
    j = housing_j()
    return tuple(r._replace(j=r.j + j) if link == "femur" and lo <= r.s < hi else r for r in rows)


@functools.cache
def _housed_tables() -> tuple[tuple[str, tuple[Row, ...]], ...]:
    return tuple((link, _housed(link, rows)) for link, rows in _link_tables())


def link_tables(housing: bool = False) -> dict[str, tuple[Row, ...]]:
    """Per link, a Row per station of link_beams (Task 3's ruling):
    - for the deflection, its samples in series: i_in and i_lat over every sample, j over Prandtl solves on their
      skins (cad.torsion) at most TORSION_STEP apart (`_torsion_samples`), except inside the femur's plate couples
      (femur.torsion_couples), which set j; the femur's rows inside its truss web's span (femur.web_ga) take the
      web's shear stiffness ga;
    - for the stress, its weakest sample (the smallest in-plane I), at its own s (s_stress): its farthest fibres,
      section moduli and the peak shear of its own Prandtl solve (inside a couple, its plates' in-plane shear).
    The tibia's rows whose stress sample is short of TIBIA_KNEE_R (in its cheeks) bend across the layers. Between its
    shank's two blocks the tibia's rows are its lattice's (`_lattice_rows`, source "lattice": no sections, so no
    stress sample; the stress is the chords' M c / I and the diagonals' shear per N.mm). housing: count the knee
    servo's housing, gripped by its crush ribs, in the femur's torsion: `housing_j` on top of j in each femur row whose
    s is in femur.housing_zone (its tau unchanged: the strength rows read the tables without it)."""
    return dict(_housed_tables() if housing else _link_tables())


def lever(stance: str, link: str, s: float) -> float:
    """mm, the horizontal lever in the leg plane from the point s along the link's axis to the foot, the leg at the
    stance."""
    angles = STANCES[stance].sim_angles_deg()
    p = (leg.link_locations(angles)[link] * Location(tuple(_section_plane(link, s).origin))).position
    foot = leg.foot_centre(angles)
    return math.hypot(p.X - foot.X, p.Y - foot.Y)


def link_point(stance: str, link: str, s: float) -> tuple[np.ndarray, np.ndarray]:
    """The point s along the link's axis and the axis's unit tangent there, in the leg plane (cad.loads.LegPlane's
    (u, w), mm: from the femur's axis, u toward the foot, w up), the leg at the stance."""
    locs = leg.link_locations(STANCES[stance].sim_angles_deg())
    plane = _section_plane(link, s)
    p, q = ((locs[link] * Location(tuple(v))).position for v in (plane.origin, plane.origin + plane.z_dir))
    hip, tangent = locs["femur"].position, np.array([q.X - p.X, q.Z - p.Z])
    return np.array([p.X - hip.X, p.Z - hip.Z]), tangent / np.linalg.norm(tangent)


def compliance(stance: str) -> dict[str, float]:
    """mm/N per link: the foot's deflection along a vertical 1 N at the stance's contact, by the unit-load method over
    link_tables (`link_deflection`: in-plane bending, and shear where a row has ga)."""
    contact, unit = loads.leg_plane(stance).contact, np.array([0.0, 1.0])
    return {link: link_deflection(rows, [link_point(stance, link, r.s) for r in rows], contact, unit, 0.0)[0]
            for link, rows in link_tables().items()}


def weakest_sections() -> dict[str, Sample]:
    """Each link's weakest section: its sample with the smallest second moment."""
    return {link: min((st.weakest for st in beam), key=lambda x: x.i) for link, beam in link_beams().items()}


class Fallbacks(NamedTuple):
    samples: int    # the link's section samples
    faces: int      # their section faces
    failed: int     # faces whose skin offset failed: their infill counted as skin (not conservative)
    vanished: int   # faces too thin for the offset: counted whole as skin, rightly


def offset_fallbacks() -> dict[str, Fallbacks]:
    """Per link, over every section sample of its beam: how often the skin offset fell back to the whole face
    (section_properties)."""
    out = {}
    for link, beam in link_beams().items():
        xs = [x for st in beam for x in st.samples]
        out[link] = Fallbacks(len(xs), sum(x.faces for x in xs), sum(x.failed for x in xs),
                              sum(x.vanished for x in xs))
    return out


# --- the foot force (R41) ---

def brief_force() -> float:
    """N, the brief's foot force: FEMUR_LOAD_NM at the low stance's reach, x SHOCK_FACTOR."""
    return P.FEMUR_LOAD_NM / (P.LOW_REACH / 1000.0) * P.SHOCK_FACTOR


def tripod_forces(feet: Sequence[Sequence[float]], com: Sequence[float], weight: float) -> list[float]:
    """The three feet's vertical forces (plan positions `feet`) holding `weight` at `com`: they sum to the weight and
    balance its moments about x and y at the CoM."""
    a = np.array([[1.0] * 3, [f[0] for f in feet], [f[1] for f in feet]])
    return [float(v) for v in np.linalg.solve(a, weight * np.array([1.0, com[0], com[1]]))]


def feet(stance: str, legs: Sequence[str]) -> list[Vector]:
    """The legs' foot centres (body frame, mm) at the stance, every coxa at 0: their contact points lie straight
    below."""
    return [assembly.foot_centre(n, assembly.leg_angles(stance)) for n in legs]


class FootLoad(NamedTuple):
    battery_x: float
    stance: str                 # where the feet stand
    legs: tuple[str, ...]       # the tripod
    forces: tuple[float, ...]   # N, each leg's static vertical force


@functools.cache
def static_foot_loads() -> tuple[FootLoad, ...]:
    """Each tripod's static foot forces with the arm on, the battery at BATT_X_MIN and BATT_X_MAX (the robot's CoM at
    the walk stance, cad.mass_report), the feet at the walk and the low stances."""
    out = []
    for x in (P.BATT_X_MIN, P.BATT_X_MAX):
        robot = mass_report.robot_inertial(None if x == P.BATT_X else x, arm=True)  # its default, BATT_X: one build
        com = [v / mass_report.M_PER_MM for v in robot.com[:2]]
        for stance in STANCES_CHECKED:
            for legs in mass_report.tripods():
                xy = [(p.X, p.Y) for p in feet(stance, legs)]
                out.append(FootLoad(x, stance, tuple(legs), tuple(tripod_forces(xy, com, robot.mass * GRAVITY))))
    return tuple(out)


class FootForce(NamedTuple):
    newtons: float
    source: str                 # what sets it


def worst_static_load() -> tuple[float, str, FootLoad]:
    """The largest static foot force (N), its leg and its case."""
    return max(((f, n, r) for r in static_foot_loads() for n, f in zip(r.legs, r.forces)), key=lambda t: t[0])


def governing_force() -> FootForce:
    """R41: the larger of the brief's force and the worst static foot force x SHOCK_FACTOR."""
    f, n, r = worst_static_load()
    static = FootForce(f * P.SHOCK_FACTOR, f"{n} static {f:.1f} N x SHOCK_FACTOR {P.SHOCK_FACTOR:g}: arm on, battery "
                                           f"x {r.battery_x:g}, feet at {r.stance}, tripod {' '.join(r.legs)}")
    brief = FootForce(brief_force(), f"the brief's FEMUR_LOAD_NM / LOW_REACH x SHOCK_FACTOR {P.SHOCK_FACTOR:g}")
    return max(static, brief, key=lambda g: g.newtons)


def deflection_mm(stance: str, force: float) -> float:
    """mm, the foot's vertical deflection under `force` (N) at the stance's pose (`compliance`: LC1's along_mm)."""
    return force * sum(compliance(stance).values())


def foot_deflection_mm(stance: str = "low") -> float:
    """mm, the foot's vertical deflection at the stance's pose under the governing force (R41)."""
    return deflection_mm(stance, governing_force().newtons)


# --- bending stress (R42, reported) ---

def bending_stress_mpa(stance: str, link: str, sample: Sample, force: float) -> float:
    """MPa, M c / I at a link's section sample under `force` (N) at the foot, the leg at the stance: M = force x the
    sample's lever, I and c its skin's."""
    return force * lever(stance, link, sample.s) * sample.c / sample.i


class Stress(NamedTuple):
    mpa: float
    stance: str
    at: Sample


def stresses() -> dict[str, tuple[Stress, Stress]]:
    """Per link, under the governing force in the worse of the walk and low poses: the bending stress at its weakest
    section, and its peak over every sample."""
    f, weak = governing_force().newtons, weakest_sections()

    def worst(link: str, samples: Sequence[Sample]) -> Stress:
        return max((Stress(bending_stress_mpa(st, link, x, f), st, x) for st in STANCES_CHECKED for x in samples),
                   key=lambda r: r.mpa)
    return {link: (worst(link, [weak[link]]), worst(link, [x for st in beam for x in st.samples]))
            for link, beam in link_beams().items()}


# --- the load cases LC1-LC3 (cad.loads): both bending axes and torsion ---

def section_loads(p: np.ndarray, e: np.ndarray, contact: np.ndarray, force: np.ndarray,
                  lateral: float) -> tuple[float, float, float]:
    """(m_in, m_lat, torque), N.mm, at the section through p whose axis is the unit e (leg-plane (u, w) 2-vectors)
    under the foot force (u, w) N and the sideways force `lateral` N at the contact: their moment about p, the leg
    plane's u, the sideways direction and w taken as x, y and z. m_in bends in the leg plane, cross(contact - p,
    force); m_lat bends sideways, the moment about the in-plane normal to e; the torque is the moment about e."""
    du, dw = contact - p
    m_in = du * force[1] - dw * force[0]
    mx, mz = -dw * lateral, du * lateral
    return float(m_in), float(-mx * e[1] + mz * e[0]), float(mx * e[0] + mz * e[1])


def link_deflection(rows: Sequence[Row], points: Sequence[tuple[np.ndarray, np.ndarray]], contact: np.ndarray,
                    force: np.ndarray, lateral: float) -> tuple[float, float]:
    """mm, one link's share of the foot's deflection by the unit-load method, each row standing for its ds at its
    (point, unit tangent) in `points` (section_loads):
    - along the in-plane force: sum of m_in m_in' / (LEG_E i_in) ds, plus V V' / ga ds where the row has ga (V the
      force's component square to the axis), the primed loads under a unit force along `force`;
    - sideways: sum of (m_lat m_lat' / (LEG_E i_lat) + T T' / (LEG_G j)) ds, the primed under a unit sideways
      force."""
    size = float(np.hypot(*force))
    unit = force / size if size > 0 else np.zeros(2)
    along = side = 0.0
    for r, (p, e) in zip(rows, points, strict=True):
        m_in, m_lat, t = section_loads(p, e, contact, force, lateral)
        m_in_1, _, _ = section_loads(p, e, contact, unit, 0.0)
        _, m_lat_1, t_1 = section_loads(p, e, contact, np.zeros(2), 1.0)
        along += m_in * m_in_1 / (P.LEG_E * r.i_in) * r.ds
        if r.ga is not None:
            normal = np.array([-e[1], e[0]])
            along += float(force @ normal) * float(unit @ normal) / r.ga * r.ds
        side += (m_lat * m_lat_1 / (P.LEG_E * r.i_lat) + t * t_1 / (P.LEG_G * r.j)) * r.ds
    return along, side


def cases() -> list[loads.LoadCase]:
    """LC1-LC3 (cad.loads.load_cases) with the governing force (R41) as the vertical."""
    return loads.load_cases(governing_force().newtons)


class Peak(NamedTuple):
    mpa: float           # sigma_eq at the row
    allowable: float     # MPa, its allowable (cad.loads.allowable_mpa)
    link: str
    s: float             # mm along the link: where the row's stress is taken (its stress sample)
    case: str            # the load case's name


class CaseResult(NamedTuple):
    case: loads.LoadCase
    along_mm: float          # the foot's deflection along the case's in-plane force (both links)
    lateral_mm: float        # and sideways, along the sideways force
    peaks: dict[str, Peak]   # per link, the row with the largest sigma_eq / allowable


def _stress_mpa(r: Row, m_in: float, m_lat: float, torque: float) -> float:
    """MPa, sigma_eq = sqrt((sigma_in + sigma_lat)^2 + 3 tau^2) at the row's section under those loads (N.mm): sigma_in
    = |m_in| / z_in, sigma_lat = |m_lat| / z_lat (i / c where z is None), tau = |torque| x the row's peak shear per
    N.mm."""
    z_in = r.i_in / r.c_in if r.z_in is None else r.z_in
    z_lat = r.i_lat / r.c_lat if r.z_lat is None else r.z_lat
    return math.hypot(abs(m_in) / z_in + abs(m_lat) / z_lat, math.sqrt(3) * abs(torque) * r.tau)


def evaluate(case: loads.LoadCase, housing: bool = False) -> CaseResult:
    """The case on the leg (link_tables(housing)): the foot's deflection along its in-plane force and sideways (each
    row at its station's centre), and per link its peak, the row with the largest sigma_eq over its allowable (the
    case's kind, along or across the layers; LC1, which has none, against LC2's, for reporting only), its loads taken
    at its stress sample's own section."""
    contact, force = loads.leg_plane(case.stance).contact, np.array(case.force)
    kind = "LC2" if case.kind == "LC1" else case.kind
    along = side = 0.0
    peaks = {}
    for link, rows in link_tables(housing).items():
        a, b = link_deflection(rows, [link_point(case.stance, link, r.s) for r in rows], contact, force, case.lateral)
        along, side = along + a, side + b
        peaks[link] = max((Peak(_stress_mpa(r, *section_loads(*link_point(case.stance, link, _stress_s(r)), contact,
                                                               force, case.lateral)),
                                loads.allowable_mpa(kind, r.along), link, _stress_s(r), case.name) for r in rows),
                          key=lambda k: k.mpa / k.allowable)
    return CaseResult(case, along, side, peaks)


@functools.cache
def _case_results(housing: bool) -> tuple[CaseResult, ...]:
    return tuple(evaluate(c, housing) for c in cases())


def case_results(housing: bool = False) -> tuple[CaseResult, ...]:
    """Every load case (`cases`) evaluated, with or without the knee servo's housing in the femur's torsion."""
    return _case_results(bool(housing))


def lc2_lateral(plate: tuple[float, float] | None = None, housing: bool = False) -> dict[str, float]:
    """mm per stance, the foot's LC2 sideways deflection (as `evaluate`'s lateral_mm), the femur cut with its belly
    plate fused over `plate` (x0, x1) instead of where it is anchored (None: the leg's own tables), with or without the
    knee servo's housing in its torsion: a sensitivity (the leg redesign's Task 10, cad.checks' PLATE_SPAN_ROW)."""
    tables = dict(_link_tables())
    tables["femur"] = _rows("femur", plate)
    if housing:
        tables = {link: _housed(link, rows) for link, rows in tables.items()}
    out = {}
    for case in cases():
        if case.kind == "LC2":
            contact, force = loads.leg_plane(case.stance).contact, np.array(case.force)
            out[case.stance] = sum(link_deflection(rows, [link_point(case.stance, link, r.s) for r in rows], contact,
                                                   force, case.lateral)[1] for link, rows in tables.items())
    return out


class MemberForce(NamedTuple):
    newtons: float
    s: float             # mm along the tibia: the lattice row where it peaks


def lattice_member_forces(case: loads.LoadCase) -> tuple[MemberForce, MemberForce, MemberForce]:
    """(chord, side-face diagonal, front/back-face diagonal): the largest member forces in the tibia shank's lattice
    under the case, over its rows (tibia_shank.member_forces with the loads at the row's point on the bowed axis: m_in,
    m_lat, the torque, the foot force's component square to the axis in the leg plane as the side faces' shear, the
    sideways force as the front and back faces', and the foot force along the axis as the axial)."""
    contact, force = loads.leg_plane(case.stance).contact, np.array(case.force)
    worst = [MemberForce(0.0, 0.0)] * 3
    for r in link_tables()["tibia"]:
        if r.source != "lattice":
            continue
        p, e = link_point(case.stance, "tibia", r.s)
        m_in, m_lat, torque = section_loads(p, e, contact, force, case.lateral)
        f = tibia_shank.member_forces(m_in, m_lat, torque, float(force @ np.array([-e[1], e[0]])), case.lateral,
                                      float(force @ e), r.s)
        worst = [max(w, MemberForce(n, r.s)) for w, n in zip(worst, f)]
    return tuple(worst)
