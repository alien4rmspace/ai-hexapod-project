"""The twin-jaw gripper's printed parts (the 2026-12-03 twin-jaw design, spec G3, G4): jaw A, on the servo's shaft,
with the stock moving jaw's hub, its gear sector and the claw's mount (the 2026-12-06 claw design, K2); jaw B, on its
pin, jaw A mirrored but at its hub and in its gear band; the palm, the stock gripper body cut for the gears and jaw B,
carrying the pin."""
import copy
import math

import numpy as np
import pytest
from build123d import Axis, Box, GeomType, Location, Vector
from pytest import approx

from cad import arm, mesh_geom, so101, twin_jaw
from cad import params as P
from cad.fasteners import NutSlot
from cad.parts import gripper_claw, gripper_jaw_a, gripper_jaw_b, gripper_palm

needs_steps = pytest.mark.skipif(not so101.official_steps_present(), reason=arm.official_steps_missing())
needs_all = pytest.mark.skipif(not so101.steps_present(), reason=arm.steps_missing())
A, B = twin_jaw.JAWS
PARTS = {A: gripper_jaw_a, B: gripper_jaw_b}
FAR = 100.0             # mm: past anything of a jaw
VOLUME_NOISE = 0.01     # mm^3: two volumes of the same piece of the follower's B-spline faces, cut by different
                        # booleans, differ by this much at most (2.5e-3 and 4e-3 seen)
CAMERA_PAD = 0.5        # mm: test_palm_keeps_the_wrist_seat leaves out the camera bosses' box grown this much (a cut on
                        # the +y face itself, where the follower's B-spline face lies, comes back empty)
PATH_FROM = 0.05        # mm: a case screw's driver's path starts this far out from its counterbore's floor (no coplanar
                        # cut)
PATH_PAST = 1.0         # mm: ... and runs this far out past the camera bosses' tops


def _vol(shape) -> float:
    return 0.0 if shape is None else shape.volume


# --- the part's record ---

@needs_steps
def test_jaw_a_is_printed_petg():
    part = gripper_jaw_a.build()
    assert (part.name, part.material, part.print_class) == ("gripper_jaw_a", "PETG", "link")
    assert part.solid.is_valid and len(part.solid.solids()) == 1


@needs_steps
def test_jaw_b_is_printed_petg():
    part = gripper_jaw_b.build()
    assert (part.name, part.material, part.print_class) == ("gripper_jaw_b", "PETG", "link")
    assert part.solid.is_valid and len(part.solid.solids()) == 1


@needs_steps
@pytest.mark.parametrize("jaw", twin_jaw.JAWS)
def test_jaw_hinge_screws_and_print_pose(jaw):
    """In the jaw's mesh frame: the hinge (jaw B's pin) is its z axis. Two M3 of the stack's length (claw_screw_length,
    35) hold its claw, through the near ear and the claw's root into the far ear's tapped holes, no nuts (P2). It
    prints on its gear band's outer face (mesh z up to 24), so the teeth print flat, in-layer (spec G6)."""
    part = PARTS[jaw].build()
    hinge = part.datums["hinge"]
    assert isinstance(hinge, Axis)
    assert tuple(hinge.position) == approx((0, 0, 0), abs=1e-12)
    assert tuple(hinge.direction) == approx((0, 0, 1), abs=1e-12)
    assert part.screws == [twin_jaw.claw_screw_length()] * 2 == [35, 35]
    assert part.nuts == 0 and part.nut_pockets == []
    posed = part.solid.moved(part.print_location)
    assert posed.bounding_box().min.Z == approx(0.0, abs=1e-6)
    up = (part.print_location * Location((0, 0, 1))).position - part.print_location.position
    assert tuple(up) == approx((0, 0, -1), abs=1e-9)                # mesh +z (the band's outer face) down
    face = part.solid.bounding_box().max.Z
    assert face == approx(twin_jaw.band_mesh_z()[1], abs=1e-6)      # 24.0: the band's outer face is the top


# --- what it keeps: the stock hub, the sector ---

@needs_steps
def test_jaw_a_keeps_the_stock_hub():
    assert _vol(twin_jaw.stock_hub() - gripper_jaw_a.build().solid) <= 1.0


@needs_steps
def test_jaw_a_leaves_the_hub_open():
    """Within 9.7 of the hinge (the reach of the stock jaw's four horn-screw holes' counterbores, r 2.7 at 7 from it,
    measured in Moving_Jaw_SO101.step) jaw A is the stock hub and no more: the band's web and arm fill none of its
    holes and recesses."""
    near = twin_jaw.about_z(9.7, -30.0, 30.0)
    assert _vol((gripper_jaw_a.build().solid & near) - twin_jaw.stock_hub()) <= 1e-3


@needs_steps
def test_jaw_a_carries_its_sector():
    assert _vol(twin_jaw.sector_solid(A) - gripper_jaw_a.build().solid) <= 1.0


def _loose(solid, r: float, z: float, lo: float, hi: float) -> list[float]:
    """The bearings (deg), every 5 from lo and hi itself, at which the point at r, mesh z, is not inside solid."""
    return [b for b in [*np.arange(lo, hi, 5.0), hi]
            if not solid.is_inside(Vector(r * math.cos(math.radians(b)), r * math.sin(math.radians(b)), z))]


@needs_steps
def test_jaw_a_backs_its_sector():
    """S22: the web joins the sector's inner edge to the hub over all its bearings, in the band below the relief: no
    free inner rim. Points 0.5 inside the inner edge (rf - 2 m = 14.283, so r 13.783) and at the web's join to the hub
    (r 10.5: the web runs from 9.8, the stock hub's back disc to 10), half-way down the band from the relief's floor
    (gripper y -19.8 to -24.1: mesh z 19.7 to 24.0, so 21.85), every 5 deg across the sector."""
    solid = gripper_jaw_a.build().solid
    z = 21.85
    assert twin_jaw.sector_inner_r() - 0.5 == approx(13.782953, abs=1e-6)
    lo, hi = twin_jaw.sector_bearings_deg(A)
    assert (lo, hi) == approx((44.0, 221.0), abs=1e-6)              # 180 - (100 + 2 x 360 / 20), 180 - (-5 - ...)
    for r in (13.782953, 10.5):
        assert not _loose(solid, r, z, lo, hi), r


@needs_steps
def test_jaw_b_backs_its_sector():
    """S22, as jaw A's: the hub disc and the band web join the sector's inner edge over all its bearings: points 0.5
    inside the inner edge (r 13.783) and at the web's join to the hub (r 10.5), at the band's middle (mesh z 21: jaw B
    has no relief), every 5 deg across the sector, all outside the pin's bore."""
    solid = gripper_jaw_b.build().solid
    z = sum(twin_jaw.band_mesh_z()) / 2
    assert z == approx(21.0, abs=1e-6)
    lo, hi = twin_jaw.sector_bearings_deg(B)
    assert (lo, hi) == approx((-41.0, 136.0), abs=1e-6)             # -5 - 2 x 360 / 20, 100 + 2 x 360 / 20
    for r in (13.782953, 10.5):
        assert r > P.TWIN_PIN_BORE / 2
        assert not _loose(solid, r, z, lo, hi), r


@needs_steps
def test_jaw_b_carries_its_sector():
    assert _vol(twin_jaw.sector_solid(B) - gripper_jaw_b.build().solid) <= 1.0


@needs_steps
def test_jaw_b_turns_on_the_pin():
    """Jaw B's hub is a disc in the band bored TWIN_PIN_BORE (3.2) for the M3 pin (spec G4): at the band's middle
    (mesh z 21), points just inside the bore's wall are outside the jaw and points 0.5 out are inside, all round.
    Above TWIN_HUB_CUT_Y jaw B is all in the band: it has nothing of the stock jaw's hub, whose horn is jaw A's."""
    solid = gripper_jaw_b.build().solid
    z = sum(twin_jaw.band_mesh_z()) / 2
    for k in range(8):
        a = k * math.pi / 4
        for r, inside in ((P.TWIN_PIN_BORE / 2 - 0.05, False), (P.TWIN_PIN_BORE / 2 + 0.5, True)):
            assert solid.is_inside(Vector(r * math.cos(a), r * math.sin(a), z)) == inside, (r, k)
    upper = (solid & twin_jaw.box(-FAR, FAR, P.TWIN_HUB_CUT_Y, FAR, -FAR, FAR)).bounding_box()
    assert (upper.min.Z, upper.max.Z) == approx(twin_jaw.band_mesh_z(), abs=1e-6)


@needs_steps
def test_jaws_mirror_outside_the_hubs():
    """R5, spec G4: below TWIN_HUB_CUT_Y and outside the gear band, jaw B is jaw A mirrored (twin_jaw.mirror_solid:
    the mesh x negated) but for jaw A's shoulder: the claw's carrier and its mount, 7015.2 mm^3 of jaw A there
    (measured; the blades' carrier was 8534.8). Outside the near ear jaw B has nothing: with the shoulder it would come
    0.36 mm from the palm (test_jaw_b_swings_clear_of_the_palm_below_the_seat)."""
    lo, hi = twin_jaw.band_mesh_z()
    region = (twin_jaw.box(-FAR, FAR, -FAR, P.TWIN_HUB_CUT_Y, -FAR, FAR)
              - twin_jaw.box(-FAR, FAR, -FAR, FAR, lo, hi))
    a = twin_jaw.mirror_solid(gripper_jaw_a.build().solid - gripper_jaw_a.shoulder()) & region
    b = gripper_jaw_b.build().solid & region
    assert a.volume == approx(7015.2, abs=1.0)
    assert _vol(a - b) <= 1.0 and _vol(b - a) <= 1.0
    assert gripper_jaw_b.build().solid.bounding_box().min.Z == approx(P.CLAW_MOUNT["ears"][0], abs=1e-6)


@needs_steps
def test_carrier_roof_keeps_min_wall():
    """Above the slot's roof (mesh y -22) the carrier stands at least MIN_WALL (3) across its width and length: the
    slab x -10.5..10.5, y -22..-19, z from the near ear's face (-15.5) to 17 (under the peg relief's ring, z 17 to 19.7)
    is all jaw. The servo's room (servo_keepout) leaves the carrier be (S24: over the travel the carrier stays
    SERVO_CLEAR off the servo on its own)."""
    near = P.CLAW_MOUNT["ears"][0]
    assert P.MIN_WALL == 3.0 and P.CLAW_MOUNT["roof"] == -22.0 and near == -15.5
    slab = Box(21.0, 3.0, 17.0 - near).moved(Location((0.0, -20.5, (near + 17.0) / 2)))
    assert _vol(slab - gripper_jaw_a.build().solid) <= 1e-3


@needs_steps
def test_jaw_a_horn_plate_joins_the_carrier():
    """The horn plate, which takes the servo's whole torque, joins the claw's carrier through at least MIN_WALL (3) of
    jaw: 3 mm of plate over the hub cut (y -15), 3 of it turning the corner under the cut, and 3 going down into the
    carrier (from z -15.5), over the width the plate and the carrier share. Until 2026-12-29 they met along an edge,
    0.14 to 1.2 mm thick."""
    jaw, wall, cut = gripper_jaw_a.build().solid, P.MIN_WALL, P.TWIN_HUB_CUT_Y
    plate = twin_jaw.box(-8.0, 6.5, cut - wall, cut + wall, -17.7 - wall, -17.7)     # -17.7: the plate's servo side
    down = twin_jaw.box(-8.0, 6.5, cut - wall, cut, -17.7, P.CLAW_MOUNT["ears"][0] + wall)
    assert _vol(plate - jaw) <= 1e-3
    assert _vol(down - jaw) <= 1e-3


@needs_steps
def test_jaw_a_joint_takes_the_servos_stall():
    """The servo's whole stall turns the horn plate about the hinge, and it crosses into the carrier through the printed
    layer at the near ear's face (z -15.5): the shear of a rectangle in torsion there (Roark's k for a x b, a >= b) is
    within PETG's strength between layers."""
    layer = gripper_jaw_a.build().solid & twin_jaw.box(-FAR, FAR, -FAR, P.TWIN_HUB_CUT_Y, -15.7, -15.6)
    assert _vol(layer) > 0, "nothing of the jaw crosses that layer under the hub cut"
    size = layer.bounding_box().size
    assert layer.volume == approx(size.X * size.Y * size.Z, rel=1e-6)                # one whole rectangle
    a, b = max(size.X, size.Y), min(size.X, size.Y)
    k = (1 - 0.63 * b / a * (1 - (b / a) ** 4 / 12)) / 3                             # torsion constant = k a b^3
    tau = 1000 * twin_jaw.teeth_torque_nm() * b / (k * a * b ** 3)                   # at the long side's middle, MPa
    assert tau <= P.PETG_STRENGTH_MPA, tau


@needs_steps
def test_jaw_a_joint_leaves_the_claw_screws_reachable():
    """Nothing of the jaw stands over the near ear within 0.5 mm of a claw screw's head, all the way out: the heads seat
    and a hex key reaches them."""
    jaw = gripper_jaw_a.build().solid
    for x, y in P.CLAW_MOUNT["lines"]:
        path = twin_jaw.about_z(P.M3_HEAD_D / 2 + 0.5, -FAR, P.CLAW_MOUNT["ears"][0] - 0.01)
        assert _vol(jaw & path.moved(Location((x, y, 0)))) <= 1e-3, (x, y)


@needs_steps
def test_jaw_a_mount_is_cut():
    assert _vol(twin_jaw.mount_cuts() & gripper_jaw_a.build().solid) <= 1e-3


def _placed_claw(pos, quat):
    return gripper_claw.build().solid.moved(arm.frame(tuple(v / 1000 for v in pos), quat))


def _near(solid, other, margin: float = 1.0):
    """solid clipped to other's bounding box grown by margin: all of it that can meet other or come within margin."""
    a, b = solid.bounding_box(), other.bounding_box()
    lo = [max(p, q) - margin for p, q in ((a.min.X, b.min.X), (a.min.Y, b.min.Y), (a.min.Z, b.min.Z))]
    hi = [min(p, q) + margin for p, q in ((a.max.X, b.max.X), (a.max.Y, b.max.Y), (a.max.Z, b.max.Z))]
    box = Box(*(h - l for h, l in zip(hi, lo))).moved(Location(tuple((h + l) / 2 for h, l in zip(hi, lo))))
    return solid & box


@needs_steps
@pytest.mark.parametrize("name", twin_jaw.JAWS)
def test_claw_sits_in_the_jaw(name):
    """The jaw's claw at P.TWIN_CLAW_POSES seats in its slot (K2, P2): it meets nothing of the jaw, its root's top on
    the slot's roof (y -22: touching, so 0 apart) and CLAW_SLOT_CLEAR (0.5) clear of each ear's wall along z; and its
    two bores run along the mount's screw lines (x -+6, y -25.5: jaw B's turned claw has them there too), through the
    near ear's clearance bores and into the far ear's tapped ones."""
    jaw = PARTS[name].build().solid
    ((pos, quat),) = P.TWIN_CLAW_POSES[name]
    claw = _placed_claw(pos, quat)
    near = _near(jaw, claw)
    assert _vol(claw & near) <= 1e-3, name
    assert claw.distance_to(near) <= 1e-6, name                       # seated on the roof
    lo, hi = P.CLAW_MOUNT["slot"]
    box = claw.bounding_box()
    assert (box.min.Z - lo, hi - box.max.Z) == approx((P.CLAW_SLOT_CLEAR,) * 2, abs=1e-6), name
    assert box.max.Y == approx(P.CLAW_MOUNT["roof"], abs=1e-6), name
    ear, far = P.CLAW_MOUNT["ears"][0], P.CLAW_MOUNT["ears"][0] + twin_jaw.claw_screw_length()
    for x, y in P.CLAW_MOUNT["lines"]:
        for z in np.linspace(ear + 0.1, far - 0.1, 9):                 # the screw's whole length runs in bores
            assert not claw.is_inside(Vector(x, y, z)) and not jaw.is_inside(Vector(x, y, z)), (name, x, z)
        assert claw.is_inside(Vector(x + P.CLAW_CLEAR_R + 0.5, y, 0.0)), (name, x)   # the root round its bore
        assert jaw.is_inside(Vector(x + P.CLAW_TAP_R + 0.5, y, (hi + far) / 2)), (name, x)  # the far ear round its bore


# --- the servo (R14, S19, S22, S23) ---

def _travel(step: int) -> list[float]:
    """TWIN_TRAVEL_DEG's ends and every step-th whole degree between, deg."""
    lo, hi = P.TWIN_TRAVEL_DEG
    return sorted({lo, hi, *map(float, range(math.ceil(lo), math.floor(hi) + 1, step))})


@needs_steps
def test_jaw_a_band_clears_the_servo():
    """S23: the jaw in the band, less the stock pivot (HORN_SEAT_MM about the hinge), revolved a full turn about the
    hinge (twin_jaw.band_envelope: a superset of every angle) stays SERVO_CLEAR off the placed servo."""
    envelope = twin_jaw.band_envelope(gripper_jaw_a.build().solid, mesh_geom.HORN_SEAT_MM)
    placed = envelope.moved(twin_jaw.location(twin_jaw.mesh_frames(0.0)[A]))
    gap = placed.distance_to(twin_jaw.stock_solid(twin_jaw.SERVO))
    assert gap >= P.SERVO_CLEAR - twin_jaw.CLEAR_TOL, gap


@needs_steps
def test_jaw_a_keeps_out_of_the_peg_relief():
    """S19: nothing of jaw A but the stock pivot enters the peg relief's ring: r under TWIN_RELIEF_R about the hinge,
    from the band's servo face (TWIN_GEAR_Y -18.1: mesh z 18.0) to TWIN_RELIEF_Y (-19.8: mesh z 19.7)."""
    ring = twin_jaw.about_z(P.TWIN_RELIEF_R, 18.0, 19.7) - twin_jaw.about_z(mesh_geom.HORN_SEAT_MM, 17.0, 20.7)
    assert (twin_jaw.mesh_z(P.TWIN_GEAR_Y), twin_jaw.mesh_z(P.TWIN_RELIEF_Y)) == approx((18.0, 19.7), abs=1e-6)
    assert _vol(gripper_jaw_a.build().solid & ring) <= 1e-3


@needs_steps
def test_jaw_a_clears_the_servo_outside_its_pivot():
    """Outside the stock pivot (HORN_SEAT_MM about the hinge) jaw A stays SERVO_CLEAR off the gripper servo across
    TWIN_TRAVEL_DEG: at both ends and every 10 deg between (twin_jaw.servo_keepout carves the hub; the carrier
    clears on its own, S24)."""
    outside = gripper_jaw_a.build().solid - twin_jaw.about_z(mesh_geom.HORN_SEAT_MM, -30.0, 30.0)
    servo = twin_jaw.stock_solid(twin_jaw.SERVO)
    gaps = {d: outside.moved(twin_jaw.location(twin_jaw.mesh_frames(d)[A])).distance_to(servo)
            for d in _travel(10)}
    assert min(gaps.values()) >= P.SERVO_CLEAR - twin_jaw.CLEAR_TOL, gaps


@needs_steps
def test_jaw_b_band_clears_the_servo():
    """S23 for jaw B, with no hub exemption: its part in the gear band stays SERVO_CLEAR off the placed servo over the
    travel, at every whole degree and both ends.

    G3's one-distance check, the band revolved a full turn (twin_jaw.band_envelope), fails for jaw B (0.0) where every
    angle of the travel passes (0.5): revolved, the carrier's slab in the band (its +z ear's top, mesh z 18..21, out
    to r 32 from the pin) sweeps through the six pegs on the servo's -y face, 26.5 mm and more from the pin, which the
    carrier never comes near over the travel. So, as ruling S23 allows, every whole degree. The band lies at gripper y
    -24.1..-18.1 at any angle, so of the servo only its part within 1 of that (y up to -17.1: its -y face and pegs)
    can come within 1 of it; the distance is taken to that part."""
    lo, hi = twin_jaw.band_mesh_z()
    band = gripper_jaw_b.build().solid & twin_jaw.about_z(FAR, lo, hi)
    near = (twin_jaw.stock_solid(twin_jaw.SERVO)
            & twin_jaw.box(-FAR, FAR, -FAR, twin_jaw.band_y()[1] + 1.0, -FAR, FAR))
    gaps = {d: band.moved(twin_jaw.location(twin_jaw.mesh_frames(d)[B])).distance_to(near) for d in _travel(1)}
    assert min(gaps.values()) >= P.SERVO_CLEAR - twin_jaw.CLEAR_TOL, {d: g for d, g in gaps.items() if g < 0.6}


@needs_steps
def test_jaw_b_clears_the_servo():
    """The whole of jaw B stays SERVO_CLEAR off the gripper servo across TWIN_TRAVEL_DEG, at both ends and every 10
    deg between, as jaw A outside its pivot (test_jaw_a_clears_the_servo_outside_its_pivot): its pin is outside the
    servo, and its carrier, jaw A's mirrored, needs no keep-out (servo_keepout is jaw A's alone)."""
    servo = twin_jaw.stock_solid(twin_jaw.SERVO)
    solid = gripper_jaw_b.build().solid
    gaps = {d: solid.moved(twin_jaw.location(twin_jaw.mesh_frames(d)[B])).distance_to(servo) for d in _travel(10)}
    assert min(gaps.values()) >= P.SERVO_CLEAR - twin_jaw.CLEAR_TOL, gaps


# --- the palm (spec G3, R9) ---

def _palm():
    """The palm's solid in the gripper frame (it is built in the follower's mesh frame): a deep copy, which the tests'
    booleans may change (twin_jaw.stock_solid) without touching the cached part."""
    return copy.deepcopy(gripper_palm.build().solid).moved(twin_jaw.palm_location())


def _outside_the_band():
    """The gripper frame from the band slab's top up, y over TWIN_GEAR_Y + M3_WASHER_T + TWIN_AXIAL_PLAY (-17.4): what
    the gears, jaw B's hub, its washers and its play leave the palm."""
    return twin_jaw.box(-FAR, FAR, P.TWIN_GEAR_Y + P.M3_WASHER_T + P.TWIN_AXIAL_PLAY, FAR, -FAR, FAR)


@needs_steps
def test_palm_is_printed_asa():
    """The palm (ARM_MATERIAL, ASA; the link print class), one solid in the follower's mesh frame. Its datum "pin" is jaw
    B's pin (twin_jaw.pin_axis) in that frame; the pin bolt is its one screw. Its nuts: the nyloc, in a side-loaded
    slot M3_NYLOC_H + FIT_SLIP thick (ruling S3), then the camera bosses' two M3 nuts, each in an M3_NUT_DEPTH slot at
    gripper_palm.camera_slots() (their screws are the camera bracket's). It prints standing on its cut
    (TWIN_PALM_CUT_Z)."""
    part = gripper_palm.build()
    assert (part.name, part.material, part.print_class) == ("gripper_palm", "ASA", "link")
    assert part.solid.is_valid and len(part.solid.solids()) == 1
    assert part.screws == [twin_jaw.pin_bolt_length()] and part.nuts == 3
    slot, *camera = part.nut_pockets
    assert isinstance(slot, NutSlot) and slot.depth == approx(P.M3_NYLOC_H + P.FIT_SLIP)
    at = twin_jaw.palm_location()
    assert len(camera) == len(gripper_palm.camera_slots()) == 2
    for got, want in zip(camera, gripper_palm.camera_slots()):
        assert isinstance(got, NutSlot) and got.depth == approx(P.M3_NUT_DEPTH)
        assert tuple((at * got).position) == approx(tuple(want.position), abs=1e-6)
        assert tuple((at * got).orientation) == approx(tuple(want.orientation), abs=1e-6)
    pin = part.datums["pin"]
    assert isinstance(pin, Axis)
    point, direction = twin_jaw.pin_axis()
    assert tuple((at * Location(pin.position)).position) == approx(tuple(point), abs=1e-6)
    ahead = (at * Location(pin.position + pin.direction)).position - (at * Location(pin.position)).position
    assert tuple(ahead) == approx(tuple(direction), abs=1e-9)
    posed = part.solid.moved(part.print_location).bounding_box()
    assert posed.min.Z == approx(0.0, abs=1e-6)
    down = (part.print_location * Location((0, 0, 1))).position - part.print_location.position
    assert tuple(down) == approx((0, 0, -1), abs=1e-9)             # mesh +z (gripper -z) down: it stands on its cut


def _lost(region) -> tuple[float, float]:
    """(mm^3 of the stock follower in region, mm^3 the palm holds of it) where the palm adds nothing of its own: each
    a box cut of one solid. OCCT can't cut the palm from the follower (their shared B-spline faces come back as garbage:
    the follower less the palm outweighs the follower), so what the palm loses there is the difference."""
    stock = twin_jaw.stock_solid(twin_jaw.FOLLOWER) & region
    return stock.volume, _vol(_palm() & region)


@needs_steps
def test_palm_keeps_the_servo_pocket_but_the_band():
    """Spec G3, the servo pocket as it is, but for R1's band: of the stock follower within 1 mm of the gripper servo
    and outside the band slab, the palm loses at most 1 mm^3. OCCT can't offset the STEP's solid, so "within 1 mm" is
    the servo's bounding box grown by 1 mm, which holds it. Jaw B's inner pin boss stands in that box at the servo's -x
    end (0.54 from it), where the palm is the boss (test_palm_holds_the_pin), so the box is taken without the boss's
    cylinder: there the palm adds nothing, and the loss is the follower's volume less the palm's (_lost)."""
    s = twin_jaw.stock_solid(twin_jaw.SERVO).bounding_box()
    (x, _, z), _ = twin_jaw.pin_axis()
    boss = twin_jaw.along_y(P.TWIN_PIN_BOSS_R + 0.01, x, z, -FAR, FAR)
    grown = twin_jaw.box(s.min.X - 1, s.max.X + 1, s.min.Y - 1, s.max.Y + 1, s.min.Z - 1, s.max.Z + 1)
    stock, kept = _lost((grown & _outside_the_band()) - boss)
    assert stock > 1.0e3                                            # the pocket is there
    assert stock - kept <= 1.0 and kept <= stock + VOLUME_NOISE, (stock, kept)


def _case_screw_counterbores() -> list[tuple[float, float, float, float]]:
    """The follower's counterbores over the gripper servo's case screws on the palm's +y side, gripper frame, mm,
    measured from the STEPs: for each of the stock STS3215's pilot holes (twin_jaw.SERVO; a cylinder along y under 1 mm
    in radius) on its +y end with a hole of the follower on its axis, (x, z, the radius of the follower's widest
    cylinder there, that cylinder's least y: the counterbore's floor). Sorted."""
    def along_y(solid) -> list[tuple[float, float, float, float]]:
        out = []
        for f in solid.faces():
            if f.geom_type == GeomType.CYLINDER and abs(abs(f.axis_of_rotation.direction.Y) - 1.0) < 1e-9:
                at = f.axis_of_rotation.position
                out.append((at.X, at.Z, f.radius, f.bounding_box().min.Y))
        return out
    follower = along_y(twin_jaw.stock_solid(twin_jaw.FOLLOWER))
    bores = set()
    for x, z, r, y in along_y(twin_jaw.stock_solid(twin_jaw.SERVO)):
        on = [c for c in follower if abs(c[0] - x) < 1e-6 and abs(c[1] - z) < 1e-6]
        if r < 1.0 and y > 0.0 and on:
            widest = max(on, key=lambda c: c[2])
            bores.add((x, z, widest[2], widest[3]))
    return sorted(bores)


@needs_steps
def test_palm_leaves_the_case_screws_driver_paths():
    """The gripper servo is held by its supplied M2 case screws (R13): two are driven along -y through the follower's +y
    face into the servo's pilot holes, their heads in that face's counterbores (x -8.8, z -13.15 and -33.65, radius
    2.0, measured from the STEPs). The palm, its camera bosses included, leaves each a straight driver's path: a
    cylinder of the counterbore's radius on its axis, from PATH_FROM past its floor to PATH_PAST past the bosses' tops,
    holds nothing of it. The camera bracket may cover them: it comes off with its two screws."""
    bores = _case_screw_counterbores()
    got = [(round(x, 2), round(z, 2), round(r, 2)) for x, z, r, _ in bores]
    assert got == [(-8.8, -33.65, 2.0), (-8.8, -13.15, 2.0)], got
    palm = _palm()
    out = P.CAMERA_BOSSES[0][1] + P.CAMERA_BOSS_H + PATH_PAST
    for x, z, r, floor in bores:
        held = _vol(palm & twin_jaw.along_y(r, x, z, floor + PATH_FROM, out))
        assert held <= VOLUME_NOISE, (f"the palm holds {held:.2f} mm^3 of the case screw's driver's path at x {x:.2f}, "
                                      f"z {z:.2f}")


@needs_steps
def test_palm_keeps_the_wrist_seat():
    """Spec G3, the wrist-horn seat as it is: of the stock above the servo's top (gripper z -11.0, where it sits under
    the follower's top plate) and outside the band slab, the palm loses at most 1 mm^3. The palm adds nothing there
    (its pin bosses are in the band slab or under z -17.7) but the camera bosses, which stand out of its +y face: the
    region leaves out their bounding box (gripper_palm.camera_bosses, grown CAMERA_PAD, out to FAR along +y). So the
    loss is the follower's volume less the palm's (_lost)."""
    top = twin_jaw.stock_solid(twin_jaw.SERVO).bounding_box().max.Z
    assert top == approx(-11.0, abs=1e-6)
    bb, pad = gripper_palm.camera_bosses().bounding_box(), CAMERA_PAD
    camera = twin_jaw.box(bb.min.X - pad, bb.max.X + pad, bb.min.Y - pad, FAR, bb.min.Z - pad, bb.max.Z + pad)
    stock, kept = _lost((_outside_the_band() & twin_jaw.box(-FAR, FAR, -FAR, FAR, top, FAR)) - camera)
    assert stock > 1.0e4                                            # the seat is there: 14997 mm^3 of the follower
    assert stock - kept <= 1.0 and kept <= stock + VOLUME_NOISE, (stock, kept)


@needs_steps
def test_palm_holds_the_pin():
    """R9: the pin's hole runs through both bosses (points on pin_axis in each are outside the palm), each holds
    MIN_WALL round its M3_CLEAR hole (8 points at M3_CLEAR / 2 + MIN_WALL - 0.1 from the axis are inside): at the
    outer boss's middle, and at the middle of each of the inner boss's nut walls (its middle is the nyloc's slot). The
    slot's channel runs from the pin out through the palm's -x end: at the slot's mid-depth, all void."""
    solid = _palm()
    point, direction = twin_jaw.pin_axis()
    stack = twin_jaw.pin_stack()

    def at(y: float, dx: float = 0.0, dz: float = 0.0) -> Vector:
        p = point + (y - point[1]) / direction[1] * direction
        return Vector(p[0] + dx, p[1], p[2] + dz)

    for name in ("outer_boss", "inner_boss"):
        for y in np.linspace(*stack[name], 9):
            assert not solid.is_inside(at(y)), (name, y)
    r, w = P.M3_CLEAR / 2 + P.MIN_WALL - 0.1, P.M3_NUT_WALL
    lo, hi = stack["inner_boss"]
    for y in (sum(stack["outer_boss"]) / 2, lo + w / 2, hi - w / 2):
        for k in range(8):
            a = k * math.pi / 4
            assert solid.is_inside(at(y, r * math.cos(a), r * math.sin(a))), (y, k)
    slot_mid = lo + w + (P.M3_NYLOC_H + P.FIT_SLIP) / 2
    x_end = twin_jaw.stock_solid(twin_jaw.FOLLOWER).bounding_box().min.X
    for x in np.linspace(point[0], x_end - 0.5, 15):
        assert not solid.is_inside(at(slot_mid, x - point[0])), x
    part = gripper_palm.build()
    assert part.nuts == len(part.nut_pockets) == 1 + len(P.CAMERA_BOSSES)     # the nyloc, then the camera bosses' nuts


@needs_steps
def test_jaw_b_swings_clear_of_the_palm_below_the_seat():
    """Below the servo's top (z -11.0), the palm stays SERVO_CLEAR off jaw B over its travel, at both ends and every 5
    deg between: the gear band and jaw B's swing room (twin_jaw.swing_room) are cut from it. Above, the palm keeps the
    stock's wrist seat whole (test_palm_keeps_the_wrist_seat): jaw B's carrier comes within SERVO_CLEAR of its -x edge
    from 94.7 deg and meets it at 96.6 (spec G5's range ends there, not at 100)."""
    top = twin_jaw.stock_solid(twin_jaw.SERVO).bounding_box().max.Z
    below = _palm() & twin_jaw.box(-FAR, FAR, -FAR, FAR, -FAR, top)
    jaw = gripper_jaw_b.build().solid
    gaps = {d: jaw.moved(twin_jaw.location(twin_jaw.mesh_frames(d)[B])).distance_to(below) for d in _travel(5)}
    assert min(gaps.values()) >= P.SERVO_CLEAR - twin_jaw.CLEAR_TOL, gaps


@needs_steps
def test_jaw_a_swings_clear_of_the_palm():
    """Jaw A turns in the gear band's disc about its hinge and clears the rest of the palm as it cleared the stock
    follower: SERVO_CLEAR off the whole palm at both ends of the travel and every 5 deg between."""
    jaw, palm = gripper_jaw_a.build().solid, _palm()
    gaps = {d: jaw.moved(twin_jaw.location(twin_jaw.mesh_frames(d)[A])).distance_to(palm) for d in _travel(5)}
    assert min(gaps.values()) >= P.SERVO_CLEAR - twin_jaw.CLEAR_TOL, gaps
