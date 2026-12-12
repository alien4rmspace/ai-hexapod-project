"""Task 2 (spec D2): the SO-101 arm's base on the arm pad (arm_base, arm_base_collar, the pan STS3215) and the
shoulder sweep. The tests that need the SO-101 STEPs (or meshes) skip without them; the print checks don't."""
import struct
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import pytest
from build123d import Align, Cylinder, Location, Plane, Vector

from cad import arm, checks, paths, so101, vendor_parts
from cad import params as P
from cad.fasteners import NutSlot, nut_wall_violations, screw_length
from cad.part import first_layer_area, fits_bed, overhangs
from cad.parts import PART_COUNTS, arm_base, arm_base_collar, body_top, crush_rib

needs_official_steps = pytest.mark.skipif(not so101.official_steps_present(), reason=arm.official_steps_missing())
needs_steps = pytest.mark.skipif(not so101.steps_present(), reason=arm.steps_missing())
needs_meshes = pytest.mark.skipif(not so101.assets_present(), reason=so101.assets_missing())
needs_servo_step = pytest.mark.skipif(not vendor_parts.load("sts3215").from_step,
                                      reason="cad/vendor/STS3215_03a.step isn't here")

MODS = (arm_base, arm_base_collar)


def _arm_frame(v: Vector) -> tuple[float, float, float]:
    """A torso-frame point in the arm frame (origin on the pan output, axes the torso's)."""
    o = arm.pan_output().position
    return v.X - o.X, v.Y - o.Y, v.Z - o.Z


# --- the parts ---

@pytest.mark.parametrize("mod", MODS, ids=lambda m: m.__name__.rsplit(".", 1)[-1])
def test_parts_print(mod):
    part = mod.build()
    assert fits_bed(part) and first_layer_area(part) > 0 and not overhangs(part)
    assert not nut_wall_violations(part.solid, part.nut_pockets) and part.nuts == len(part.nut_pockets)


def test_part_registry():
    assert PART_COUNTS["arm_base"] == 1 and PART_COUNTS["arm_base_collar"] == 1
    for mod in MODS:
        part = mod.build()
        assert part.name == mod.__name__.rsplit(".", 1)[-1] and part.material == "PETG"


def test_pan_axis_on_the_pad_centre():
    o = arm_base.build().datums["pan_output"].position
    assert (o.X, o.Y, o.Z) == pytest.approx((P.ARM_PAD_X, 0.0, P.BODY_TOP_Z + P.ARM_BASE_PAN_Z), abs=1e-6)
    assert arm_base_collar.build().datums["pan_output"].position == o
    s = arm.link_locations([0.0] * len(so101.joint_names()))["shoulder"].position     # the official shoulder frame
    assert (s.X, s.Y, s.Z) == pytest.approx((o.X, o.Y, o.Z), abs=1e-6)
    m = arm.mount_location()
    assert m.orientation == pytest.approx(Vector(0, 0, 0), abs=1e-9)                  # a translation only


def test_pan_servo_on_the_official_pose():
    """The pan STS3215 stands output up on the pan axis, its horn face on the shoulder frame (the official
    sts3215_03a_v1 geom on the base body), its far end toward the rear (-x)."""
    loc = arm_base.build().datums["pan_servo"]
    assert arm_base_collar.build().datums["pan_servo"] == loc
    o = arm.pan_output().position
    axis = loc * Location((0, 0, 1))
    assert (axis.position - loc.position).normalized() == pytest.approx(Vector(0, 0, 1), abs=1e-9)
    horn = (loc * Location((0, 0, P.STS3215_GEOM.horn_h))).position
    assert (horn.X, horn.Y, horn.Z) == pytest.approx((o.X, o.Y, o.Z), abs=1e-4)
    far = (loc * Location((1, 0, 0))).position - loc.position
    assert far == pytest.approx(Vector(-1, 0, 0), abs=1e-9)


def test_bolts_on_the_pad_pattern():
    """The flange's four holes are body_top's arm pad holes (within 1e-6 mm): an M3 clear through the flange on
    each axis, material round it at the pad."""
    holes = arm_base.pad_holes()
    assert sorted(holes) == pytest.approx(sorted(body_top.arm_holes()), abs=1e-6)
    solid = arm_base.build().solid
    z0, z1 = P.BODY_TOP_Z, P.BODY_TOP_Z + P.ARM_BASE_FLANGE_T
    for x, y in holes:
        bore = Cylinder(P.M3_CLEAR / 2 - 0.05, z1 - z0, align=(Align.CENTER, Align.CENTER, Align.MIN))
        common = solid & bore.moved(Location((x, y, z0)))
        assert common is None or common.volume < 1e-6, (x, y)
        assert solid.is_inside(Vector(x + P.M3_CLEAR / 2 + 0.3, y, z0 + 0.3)), (x, y)


def test_screws_and_nuts():
    """arm_base takes the pad's nuts with ARM_MOUNT_HOLES screws, and holds the collar's two through-bolts' nuts in
    side-loaded slots; the collar carries no fasteners of its own."""
    base, collar = arm_base.build(), arm_base_collar.build()
    pad = P.ARM_BASE_FLANGE_T - P.M3_HEAD_H + P.ARM_PAD_T - P.M3_NUT_DEPTH    # flange under the head, pad over the nut
    assert sorted(base.screws) == sorted([screw_length(pad)] * P.ARM_MOUNT_HOLES
                                         + [screw_length(arm_base.collar_bolt_grip())] * 2)
    assert base.nuts == 2 and all(isinstance(p, NutSlot) for p in base.nut_pockets)
    assert collar.screws == [] and collar.nuts == 0


def test_collar_within_the_stock_holder():
    """The collar stays inside the stock Base_motor_holder_SO101's envelope (ARM_COLLAR_ENVELOPE, arm frame)."""
    bb = arm_base_collar.build().solid.bounding_box()
    lo, hi = _arm_frame(bb.min), _arm_frame(bb.max)
    for k, (a, b) in enumerate(P.ARM_COLLAR_ENVELOPE):
        assert a - 1e-6 <= lo[k] and hi[k] <= b + 1e-6, (k, lo[k], hi[k], (a, b))


def test_base_in_the_arm_keepout():
    """Both base parts stand in ARM_KEEPOUT on the pad, ahead of the deck."""
    kx, ky, kz = P.ARM_KEEPOUT
    for mod in MODS:
        bb = mod.build().solid.bounding_box()
        assert bb.min.X >= P.ARM_PAD_X - kx / 2 - 1e-6 and bb.max.X <= P.ARM_PAD_X + kx / 2 + 1e-6
        assert bb.min.Y >= -ky / 2 - 1e-6 and bb.max.Y <= ky / 2 + 1e-6
        assert bb.min.Z >= P.BODY_TOP_Z - 1e-6 and bb.max.Z <= P.BODY_TOP_Z + kz + 1e-6


def test_parts_follow_pan_z():
    """The base's builder takes the pan height: the flange stays on the pad, the rest rides with the pan output."""
    a, b = arm_base.make(P.ARM_BASE_PAN_Z), arm_base.make(P.ARM_BASE_PAN_Z + 3.0)
    ba, bb = a.solid.bounding_box(), b.solid.bounding_box()
    assert ba.min.Z == pytest.approx(P.BODY_TOP_Z) and bb.min.Z == pytest.approx(P.BODY_TOP_Z)
    assert bb.max.Z == pytest.approx(ba.max.Z + 3.0)
    ca, cb = arm_base_collar.make(P.ARM_BASE_PAN_Z), arm_base_collar.make(P.ARM_BASE_PAN_Z + 3.0)
    assert cb.solid.bounding_box().min.Z == pytest.approx(ca.solid.bounding_box().min.Z + 3.0)


def test_fits_need_no_steps():
    """The pan servo in both parts and the base on the pad (the run_all rows; the servo one needs the STEP)."""
    from cad import paths
    base, collar = arm_base.build(), arm_base_collar.build()
    pad = body_top.build().solid
    assert paths.hits(base.solid, pad) < P.CLEAR_VOL and paths.hits(collar.solid, base.solid) < P.CLEAR_VOL


@needs_servo_step
def test_pan_servo_fits():
    assert arm.servo_fit_overlaps() == []


# --- the crush ribs (G1) ---

def _test_rib(length=20.0):
    return crush_rib.Rib("t", Plane(origin=(0, 0, 0), x_dir=(1, 0, 0), z_dir=(0, 0, 1)), length)


def test_rib_shape():
    r = _test_rib()
    bb = crush_rib.solid(r).bounding_box()
    assert bb.size.X == pytest.approx(20.0) and bb.size.Y == pytest.approx(P.CRUSH_RIB_W)
    assert bb.size.Z == pytest.approx(P.CRUSH_RIB_H)
    assert P.CRUSH_RIB_H == pytest.approx(P.SERVO_CLEAR + P.FIT_CRUSH)    # FIT_CRUSH may be tuned (cad/README)
    assert crush_rib.solid(r).volume == pytest.approx(
        0.5 * P.CRUSH_RIB_W * P.CRUSH_RIB_H * (20.0 - P.CRUSH_RIB_LEAD / 2), rel=1e-6)
    full = 0.5 * P.CRUSH_RIB_W * P.FIT_CRUSH ** 2 / P.CRUSH_RIB_H       # the tip's section past SERVO_CLEAR
    assert full * (20.0 - P.CRUSH_RIB_LEAD) < crush_rib.designed_crush(r) < full * 20.0


def test_ribs_where_the_design_puts_them():
    base, collar = arm_base.ribs(P.ARM_BASE_PAN_Z), arm_base_collar.ribs(P.ARM_BASE_PAN_Z)
    assert len(base) == 2 * len(P.ARM_TOWER_RIB_X) + len(P.ARM_TOWER_RIB_Y) == 8
    assert len(collar) == 2 * len(P.ARM_COLLAR_RIB_X) + len(P.ARM_COLLAR_RIB_Y) == 6
    assert len({r.label for r in base + collar}) == 14
    for part, ribs in ((arm_base.build(), base), (arm_base_collar.build(), collar)):
        for r in ribs:                                        # fused on, and standing clear of the lead slot
            assert paths.hits(part.solid, crush_rib.solid(r)) == pytest.approx(crush_rib.solid(r).volume, rel=1e-3)
    assert all(abs(r.plane.origin.Y) - P.CRUSH_RIB_W / 2 > P.BUS_CABLE_W / 2
               for r in base if " rear " in r.label)


@needs_servo_step
def test_ribs_crush_the_servo_as_designed():
    assert arm.rib_crush_problems() == []
    assert all(crush_rib.designed_crush(r) > P.CLEAR_VOL
               for r in arm_base.ribs(P.ARM_BASE_PAN_Z) + arm_base_collar.ribs(P.ARM_BASE_PAN_Z))


def test_rib_row_without_steps(monkeypatch):
    """The fit and crush-rib rows need the official STEPs (arm.official_steps_missing): without them they fail hard,
    naming the fetch."""
    monkeypatch.setattr(arm, "official_steps_missing", lambda: f"the STEPs aren't here: {arm.FETCH}")
    rows = {r.name: r for r in checks.arm_fit_rows()}
    for name in (checks.ARM_FIT_ROW, checks.ARM_RIB_ROW):
        assert rows[name].hard and not rows[name].ok and arm.FETCH in rows[name].value, name


@needs_official_steps
def test_stock_parts_need_only_the_official_steps(tmp_path, monkeypatch):
    """A clone without the arm's STLs (the camera's here) still checks the stock parts, which need only the official
    STEPs: the stock base, the shoulder at a pan angle, the pan servo's fit and its crush ribs. The whole arm's
    solids name the missing STLs."""
    monkeypatch.setattr(so101, "ASSETS_DIR", tmp_path)
    assert arm.official_steps_missing() == "" and so101.CAMERA_FETCH in arm.steps_missing()
    assert set(arm.stock_base()) == {"base_so101_v2", "base_motor_holder_so101_v1", arm.PAN_SERVO}
    assert arm.pan_angle_clears(0.5)
    rows = {r.name: r for r in checks.arm_fit_rows()}
    assert rows[checks.ARM_FIT_ROW].ok and rows[checks.ARM_RIB_ROW].ok


# --- measured values ---

@needs_servo_step
def test_pan_servo_measures():
    """The STS3215 STEP's values the base and the sweep use: the horns that turn with the shoulder (each within
    ARM_PAN_TURN_R), the bottom cover the tower steps round, the housing's far end and half-width, and its bottom
    edge's chamfer, which the tower's crush ribs stop above (G1)."""
    under, idler_top, r = arm.pan_horn_faces()
    assert (under, idler_top) == pytest.approx((P.ARM_PAN_HORN_UNDER, P.ARM_PAN_IDLER_TOP), abs=1e-3)
    assert r <= P.ARM_PAN_TURN_R
    x1, depth = arm.pan_cover()
    assert (x1, depth) == pytest.approx((P.ARM_PAN_SEAT_X, P.ARM_PAN_COVER_DEPTH), abs=1e-3)
    assert arm.pan_housing_extent() == pytest.approx(P.ARM_PAN_HOUSING, abs=1e-3)
    assert arm.pan_bottom_chamfer() == pytest.approx(P.ARM_PAN_BOTTOM_CHAMFER, abs=1e-3)


@needs_official_steps
def test_collar_envelope_is_the_stock_holders():
    """ARM_COLLAR_ENVELOPE is the stock holder's bounding box where cad.arm places it, rounded out to 0.01 mm (the
    STEP's float noise, under 1e-4 mm, aside)."""
    holder = arm.stock_base()["base_motor_holder_so101_v1"].bounding_box()
    lo, hi = _arm_frame(holder.min), _arm_frame(holder.max)
    for k, (a, b) in enumerate(P.ARM_COLLAR_ENVELOPE):
        assert a - 1e-4 <= lo[k] < a + 0.01 and b - 0.01 < hi[k] <= b + 1e-4, (k, lo[k], hi[k])


@needs_official_steps
def test_shoulder_sweep_clears():
    """Every 1 deg over ARM_PAN_RANGE_DEG the shoulder link's solids clear both base parts, the body's solids
    (body_top, the deck, the Jetson ...) and every coxa link at all coxa angles (walk) by ARM_SWEEP_CLEAR, and touch
    nothing of the pan servo's housing (the stock bracket's own fit, under ARM_SWEEP_CLEAR by its design)."""
    r = arm.shoulder_sweep_report()
    assert not r.collisions, r.collisions
    assert r.closest.mm >= P.ARM_SWEEP_CLEAR - arm.MM_TOL, r.closest


@needs_official_steps
def test_base_pan_z_is_the_lowest_that_clears():
    r = arm.shoulder_sweep_report(pan_z=P.ARM_BASE_PAN_Z - 0.5)
    assert r.collisions or r.closest.mm < P.ARM_SWEEP_CLEAR - arm.MM_TOL


@needs_official_steps
def test_pan_range_is_the_largest_that_clears():
    """ARM_PAN_RANGE_DEG is whole degrees, at most the official range, and one more degree either way fails."""
    official = arm.official_pan_range_deg()
    assert official == pytest.approx(110.0, abs=1e-3)
    assert P.ARM_PAN_RANGE_DEG == round(P.ARM_PAN_RANGE_DEG) and P.ARM_PAN_RANGE_DEG <= official
    if P.ARM_PAN_RANGE_DEG < official:
        nxt = P.ARM_PAN_RANGE_DEG + 1
        assert not (arm.pan_angle_clears(nxt) and arm.pan_angle_clears(-nxt))


# --- the pan servo's bus lead and plugs ---

def test_pan_lead_route():
    """The lead from either plug: from where its bend off the plug ends (BUS_LEAD_BEND_R behind the connector, at the
    bend's height), to the bus slot's mouth at the tower's front, laid on the slot's floor (the flange's top) on its
    middle, and out of the rear face; the base leaves it room all the way (base_fit_problems, which needs no STEP)."""
    w, t = P.BUS_LEAD
    x, _, z = P.STS3215_GEOM.cable_exit
    floor = P.BODY_TOP_Z + P.ARM_BASE_FLANGE_T + t / 2
    for port in arm.LEAD_PORTS:
        (a, ha), (b, hb), (c, hc) = arm.pan_lead_route(port)
        y = P.BUS_PLUG[1] / 2 * (1 if port == 0 else -1)
        bend_end = (arm.pan_servo_location() * Location((x + P.BUS_LEAD_BEND_R, y, z - P.BUS_PLUG[2]
                                                         - P.BUS_LEAD_BEND_R))).position
        assert tuple(a) == pytest.approx(tuple(bend_end), abs=1e-9)
        assert (b.X, b.Y, b.Z) == pytest.approx((P.ARM_PAD_X - P.ARM_TOWER_FRONT + t / 2, 0.0, floor), abs=1e-9)
        assert (c.X, c.Y, c.Z) == pytest.approx((P.ARM_BASE_REAR_X, 0.0, floor), abs=1e-9)
        assert ha == hb == hc == (t / 2, w / 2, t / 2)
    assert arm.base_fit_problems() == []


@needs_official_steps
def test_pan_lead_clears():
    """The lead on that route is one of the shoulder sweep's obstacles (the hard row) and clears the shoulder link by
    ARM_SWEEP_CLEAR over the pan range, from either plug."""
    items, _ = arm._obstacles(P.ARM_BASE_PAN_Z)
    assert {f"arm_pan_servo lead (port {p})" for p in arm.LEAD_PORTS} <= {it.name for it in items}
    g = arm.lead_gap()
    assert g.mm >= P.ARM_SWEEP_CLEAR - arm.MM_TOL, g


@needs_official_steps
def test_pan_lead_from_its_bend_corner_fails():
    """As the pan_z - 0.5 test does for the flange: the lead's run started at its bend's corner instead (cad.leg's
    station, BUS_LEAD_BEND_R nearer the connector, inside the lead's own bend: the review's model) fails, so the
    sweep sees the lead where it binds, near the plug at the pan range's ends."""
    g = arm.lead_gap(from_corner=True)
    assert g.mm < P.ARM_SWEEP_CLEAR - arm.MM_TOL, g


@needs_official_steps
def test_plug_row_is_reported():
    """The pan servo's plugs (BUS_PLUG, unmeasured) where the stock arm puts them, and the lead's bend off them: a
    reported row (the base can't move them) naming the estimate, failing while the shoulder touches a plug or comes
    within ARM_SWEEP_CLEAR of the bend."""
    from cad import checks
    r, s = checks.arm_plug_row(), arm.plug_sweep()
    assert r.name == checks.ARM_PLUG_ROW and not r.hard
    assert "BUS_PLUG" in r.value and "unmeasured" in r.value
    assert r.ok == (s.worst is None and s.bend.mm >= P.ARM_SWEEP_CLEAR - arm.MM_TOL)
    assert len(s.touching) == len(arm.LEAD_PORTS) and all(0 <= k <= len(s.degs) for k in s.touching)
    assert (s.worst is None) == (s.depth == 0.0 and not any(s.touching))


# --- the STEPs against the official meshes ---

def _stl_vertices(path: Path) -> np.ndarray:
    """A binary STL's vertices, (n, 3), in its own units."""
    data = path.read_bytes()
    n = struct.unpack_from("<I", data, 80)[0]
    rec = np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")])
    return np.frombuffer(data, dtype=rec, count=n, offset=84)["v"].reshape(-1, 3).astype(float)


def _mesh_files() -> dict[str, tuple[Path, np.ndarray]]:
    """The XML's meshes: name (MuJoCo's default, the file's stem) -> (file, scale)."""
    out = {}
    for m in ET.parse(so101.XML_PATH).getroot().iter("mesh"):
        if m.get("file") is None:
            continue
        scale = np.array([float(v) for v in m.get("scale", "1 1 1").split()])
        out[m.get("name") or Path(m.get("file")).stem] = (so101.ASSETS_DIR / m.get("file"), scale)
    return out


def _posed(vertices_m: np.ndarray, loc: Location) -> np.ndarray:
    t = loc.wrapped.Transformation()
    r = np.array([[t.Value(i, j) for j in (1, 2, 3)] for i in (1, 2, 3)])
    p = np.array([t.Value(i, 4) for i in (1, 2, 3)])
    return (vertices_m * arm.MM) @ r.T + p


@needs_steps
@needs_meshes
def test_step_alignment_matches_meshes():
    """Each STEP_FOR_MESH solid where cad.arm places it (a turning link's in its link frame, the stock base's and our
    pan STS3215 in the torso frame) has its official mesh's bounding box there, within 0.2 mm. The stock shoulder
    bracket, which no link carries now (the turntable's bracket is cut from it in its mesh frame), at its official
    pose on the shoulder."""
    files = _mesh_files()
    placed: list[tuple[str, object, Location]] = []
    for link, items in arm.link_solids().items():
        meshes = {m.name: m for m in next(l for l in so101.links() if l.name == link).meshes}
        # only the STEPs are placed against their meshes here: the rest are built in their frames
        placed += [(name, s, arm.frame(meshes[name].pos, meshes[name].quat)) for name, s in items
                   if name in so101.STEP_FOR_MESH]
    stock = "rotation_pitch_so101_v1"
    bracket = next(m for l in so101.official_links() if l.name == arm.SHOULDER for m in l.meshes if m.name == stock)
    pose = arm.frame(bracket.pos, bracket.quat)
    placed.append((stock, arm.step_solid(stock).moved(pose), pose))
    base = {m.name: m for m in so101.links()[0].meshes}
    mount = arm.mount_location()
    placed += [(name, s, mount * arm.frame(base[name].pos, base[name].quat)) for name, s in arm.stock_base().items()]
    servo = vendor_parts.load("sts3215").solid.moved(arm_base.build().datums["pan_servo"])
    placed.append((arm.PAN_SERVO, servo, mount * arm.frame(base[arm.PAN_SERVO].pos, base[arm.PAN_SERVO].quat)))
    assert {name for name, _, _ in placed} == set(so101.STEP_FOR_MESH) - {"wrist_roll_follower_so101_v1",
                                                                          "moving_jaw_so101_v1"}
    for name, solid, loc in placed:
        path, scale = files[name]
        v = _posed(_stl_vertices(path) * scale, loc)
        bb = solid.bounding_box()
        got = np.array([bb.min.X, bb.min.Y, bb.min.Z, bb.max.X, bb.max.Y, bb.max.Z])
        want = np.concatenate([v.min(axis=0), v.max(axis=0)])
        assert np.abs(got - want).max() <= 0.2, (name, got.round(2), want.round(2))
