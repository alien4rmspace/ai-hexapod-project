"""Foot deflection from beam theory (Task 15). Not FEA.

Each printed link, the femur and the tibia, is a beam along its axis, integrated over stations (`stations`: equal
steps of at most STATION_STEP, a station at the middle of each). Each step is cut square to the axis at samples at
most SAMPLE_STEP apart (R42), and its station takes its weakest sample's section, so a short neck (the femur's, where
the knee plate's hub hole meets the arm's plug window) is not stepped over; a sample on a part face square to the axis
is taken just either side of it and the weaker kept, so no section depends on which side OCCT returns. A section
counts its skin only (`section_properties`): the section less its inward 2D offset by the link print class's walls x
PRINT_LINE_W (PRINT_SETTINGS["link"]), so the infill counts for nothing, which errs on the safe side (the spec); where
the offset fails or leaves nothing inside, the whole section face is skin. That fallback is right for a face thinner
than the skin, not for one whose offset OCCT fails on (then the face's infill counts as skin): `offset_fallbacks`
counts both kinds, and cad.checks.run_all's "stiffness: weakest sections" row reports them. The leg stands at a stance, the force F
vertical at the foot's contact point (straight under the foot sphere's centre), and the unit-load method gives the
foot's vertical deflection

    delta = sum over the stations of F d(s)^2 ds / (PETG_E I(s))

with d(s) the horizontal lever from the station (on the link's axis) to the foot in the leg plane and I(s) the
section's second moment about its centroid, bending about the joint-parallel axis (y in both link frames).
Ignored: the coxa bracket's and the servos' compliance (the bracket, the STS3250 and the knee STS3215 count as
rigid, and the femur's knee box counts without the servo inside it), shear and axial strain, the TPU foot cap
and the joints' play. Task 17's README says so.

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
at its peak, against PETG_STRENGTH_MPA.

Units: mm, N and MPa (N/mm^2); the robot's mass and CoM come from cad.mass_report in kg and m.
"""
from __future__ import annotations

import functools
import math
from typing import Callable, NamedTuple, Sequence

import numpy as np
from build123d import Compound, Face, GeomType, Location, Plane, Shape, Vector
from OCP.BRepAlgoAPI import BRepAlgoAPI_Common
from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeFace
from OCP.BRepClass import BRepClass_FaceClassifier
from OCP.BRepGProp import BRepGProp
from OCP.BRepOffsetAPI import BRepOffsetAPI_MakeOffset
from OCP.BRep import BRep_Tool
from OCP.GeomAbs import GeomAbs_Arc
from OCP.GProp import GProp_GProps
from OCP.Standard import Standard_Failure
from OCP.TopAbs import TopAbs_FACE, TopAbs_IN, TopAbs_VERTEX, TopAbs_WIRE
from OCP.TopExp import TopExp_Explorer
from OCP.TopoDS import TopoDS

from cad import assembly, leg, mass_report
from cad import params as P
from cad.parts import femur as femur_mod
from cad.parts import tibia as tibia_mod
from cad.stances import STANCES

STATION_STEP = 5.0     # mm, the brief's station spacing along a link (not a part dimension)
SAMPLE_STEP = 0.5      # mm, R42: the section samples within a station's step lie at most this far apart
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
    outer one's counts negative), and "". (None, FAILED) when the offset fails or leaves more than the face, (None,
    VANISHED) when it leaves nothing (the face is thinner than twice the skin)."""
    try:
        mo = BRepOffsetAPI_MakeOffset(face, GeomAbs_Arc)
        mo.Perform(-skin)
        if not mo.IsDone():
            return None, FAILED
        loops = [BRepBuilderAPI_MakeFace(TopoDS.Wire(w), True) for w in _explore(mo.Shape(), TopAbs_WIRE)]
        loops = [m.Face() for m in loops if m.IsDone()]
    except Standard_Failure:
        return None, FAILED
    if not loops:
        return None, VANISHED
    total = np.zeros(3)
    for k, loop in enumerate(loops):
        p = BRep_Tool.Pnt_s(TopoDS.Vertex(_explore(loop, TopAbs_VERTEX)[0]))
        depth = sum(BRepClass_FaceClassifier(other, p, _CLASSIFY_TOL).State() == TopAbs_IN
                    for m, other in enumerate(loops) if m != k)
        total += (-1) ** depth * _moments(loop, origin, a, b)
    face_area = _moments(face, origin, a, b)[0]
    if total[0] <= _AREA_TOL:
        return None, VANISHED
    return (total, "") if total[0] < face_area else (None, FAILED)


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
    where a section face's offset fails or vanishes, that whole face counts as solid."""
    n, a = np.array(tuple(plane.z_dir)), np.array(tuple(axis.normalized()))
    if abs(float(n @ a)) > 1e-9:
        raise ValueError(f"the bending axis {tuple(axis)} must lie in the section plane")
    b, origin = np.cross(n, a), np.array(tuple(plane.origin))
    faces = _section_faces(solid, plane)
    if not faces:
        raise ValueError(f"no material in the section at {tuple(plane.origin)}")
    skin = P.PRINT_SETTINGS["link"][0] * P.PRINT_LINE_W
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


class Station(NamedTuple):
    s: float                     # mm along the beam from its start
    ds: float                    # mm of beam it stands for
    samples: tuple[Sample, ...]  # its step's sections, at most SAMPLE_STEP apart

    @property
    def weakest(self) -> Sample:
        return min(self.samples, key=lambda x: x.i)

    @property
    def i(self) -> float:
        """mm^4, the step's weakest section: what the integration takes."""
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


def _sample(solid: Shape, plane: Plane, axis: Vector, s: float, skin_only: bool, faces: Sequence[float]) -> Sample:
    """The section s along the plane's normal; on a part face square to it, the weaker of the two just either side."""
    at = [s - _FACE_NUDGE, s + _FACE_NUDGE] if any(abs(s - f) < _ON_FACE_TOL for f in faces) else [s]
    return min((Sample(v, *section_properties(solid, plane.offset(v), axis, skin_only)) for v in at),
               key=lambda x: x.i)


def beam_stations(solid: Shape, plane: Plane, length: float, axis: Vector, skin_only: bool = True,
                  step: float = STATION_STEP, sample_step: float = SAMPLE_STEP) -> tuple[Station, ...]:
    """The solid as a beam along `plane`'s normal from its origin, `length` long: per station, its step's sections
    (by the plane moved along its normal, bending about `axis`) at samples at most sample_step apart, one at the
    middle of each sub-step."""
    faces = _square_faces(solid, plane)
    return tuple(Station(s, ds, tuple(_sample(solid, plane, axis, s - ds / 2 + u, skin_only, faces)
                                      for u, _ in stations(ds, sample_step)))
                 for s, ds in stations(length, step))


def beam_deflection(beam: Sequence[Station], lever: Callable[[float], float], force: float) -> float:
    """mm, the integration helper: sum of force d(s)^2 ds / (PETG_E I(s)) over the beam's stations, d = lever(s) the
    station's lever (mm) to the force (N)."""
    return sum(force * lever(st.s) ** 2 * st.ds / (P.PETG_E * st.i) for st in beam)


# --- the leg ---

def _beam_planes() -> dict[str, tuple[Plane, float]]:
    """Each link's beam in its link frame: the section plane at its start (normal along the beam), its length."""
    return {"femur": (Plane(origin=(0, 0, 0), x_dir=(0, 1, 0), z_dir=(1, 0, 0)), P.FEMUR_LEN),
            "tibia": (Plane(origin=(0, 0, 0), x_dir=(1, 0, 0), z_dir=(0, 0, -1)), P.TIBIA_LEN - P.FOOT_R)}


@functools.cache
def _link_beams() -> tuple[tuple[str, tuple[Station, ...]], ...]:
    solids = {"femur": femur_mod.build().solid, "tibia": tibia_mod.build().solid}
    joint = Vector(0, 1, 0)                     # both pitch joints turn about the link frames' y
    return tuple((link, beam_stations(solids[link], plane, length, joint))
                 for link, (plane, length) in _beam_planes().items())


def link_beams() -> dict[str, tuple[Station, ...]]:
    """The femur (from its axis to the knee) and the tibia (from the knee to the foot centre) as beams: their
    printed parts' skins, bending about the joint axis."""
    return dict(_link_beams())


def lever(stance: str, link: str, s: float) -> float:
    """mm, the horizontal lever in the leg plane from the point s along the link's axis to the foot, the leg at the
    stance."""
    angles = STANCES[stance].sim_angles_deg()
    plane, _ = _beam_planes()[link]
    p = (leg.link_locations(angles)[link] * Location(tuple(plane.origin + plane.z_dir * s))).position
    foot = leg.foot_centre(angles)
    return math.hypot(p.X - foot.X, p.Y - foot.Y)


def compliance(stance: str) -> dict[str, float]:
    """mm/N per link: the foot's vertical deflection under 1 N at the stance."""
    return {link: beam_deflection(beam, functools.partial(lever, stance, link), 1.0)
            for link, beam in link_beams().items()}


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
    """mm, the foot's vertical deflection under `force` (N) at the stance's pose."""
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
