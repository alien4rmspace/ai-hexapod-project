"""The twin-jaw gripper's printed parts (the 2026-12-03 twin-jaw design, spec G4): jaw A, on the servo's shaft, with
the stock moving jaw's hub, its gear sector and the Fin-Ray blades' mount (R10)."""
import math

import numpy as np
import pytest
from build123d import Align, Axis, Box, Cylinder, Location, Vector
from pytest import approx

from cad import arm, finray, finray_fit, so101, twin_jaw
from cad import params as P
from cad.parts import gripper_jaw_a

needs_steps = pytest.mark.skipif(not so101.official_steps_present(), reason=arm.official_steps_missing())
needs_all = pytest.mark.skipif(not so101.steps_present(), reason=arm.steps_missing())
needs_finray = pytest.mark.skipif(not finray.verified(), reason=f"no Fin-Ray 3MF: {finray.FETCH}")
A = "gripper_jaw_a"


def _about_z(r: float, z0: float, z1: float):
    return Cylinder(r, z1 - z0, align=(Align.CENTER, Align.CENTER, Align.MIN)).moved(Location((0, 0, z0)))


def _vol(shape) -> float:
    return 0.0 if shape is None else shape.volume


# --- the part's record ---

@needs_steps
def test_jaw_a_is_printed_petg():
    part = gripper_jaw_a.build()
    assert (part.name, part.material, part.print_class) == ("gripper_jaw_a", "PETG", "link")
    assert part.solid.is_valid and len(part.solid.solids()) == 1


@needs_steps
def test_jaw_a_hinge_screws_and_print_pose():
    """In the jaw's mesh frame: the hinge is its z axis. Four M3x20 hold the two blades, into the rib's tapped holes,
    no nuts. It prints on its gear band's outer face (mesh z up to 24), so the teeth print flat, in-layer (spec G6)."""
    part = gripper_jaw_a.build()
    hinge = part.datums["hinge"]
    assert isinstance(hinge, Axis)
    assert tuple(hinge.position) == approx((0, 0, 0), abs=1e-12)
    assert tuple(hinge.direction) == approx((0, 0, 1), abs=1e-12)
    assert part.screws == [20, 20, 20, 20] and part.nuts == 0 and part.nut_pockets == []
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
    near = _about_z(9.7, -30.0, 30.0)
    assert _vol((gripper_jaw_a.build().solid & near) - twin_jaw.stock_hub()) <= 1e-3


@needs_steps
def test_jaw_a_carries_its_sector():
    assert _vol(twin_jaw.sector_solid(A) - gripper_jaw_a.build().solid) <= 1.0


@needs_steps
def test_jaw_a_backs_its_sector():
    """S22: the web joins the sector's inner edge to the hub over all its bearings, in the band below the relief: no
    free inner rim. Points 0.5 inside the inner edge (rf - 2 m = 14.217, so r 13.717), half-way down the band from the
    relief's floor (gripper y -19.8 to -24.1: mesh z 19.7 to 24.0, so 21.85), every 5 deg across the sector."""
    solid = gripper_jaw_a.build().solid
    r, z = 13.717066, 21.85
    assert twin_jaw.gear_radii()["rf"] - 2 * P.TWIN_MODULE - 0.5 == approx(r, abs=1e-6)
    lo, hi = twin_jaw.sector_bearings_deg(A)
    assert (lo, hi) == approx((45.714286, 219.285714), abs=1e-6)    # 180 - (100 + 2 x 360 / 21), 180 - (-5 - ...)
    assert r > finray_fit.HORN_SEAT_MM                             # outside the pivot: the web, not the stock hub
    bearings = [*np.arange(lo, hi, 5.0), hi]
    loose = [b for b in bearings
             if not solid.is_inside(Vector(r * math.cos(math.radians(b)), r * math.sin(math.radians(b)), z))]
    assert not loose


# --- the blades' mount (R10) ---

@needs_finray
def test_blade_mount_is_measured():
    got = finray_fit.blade_mount("finray_moving_jaw")
    assert got["slots"] == finray_fit.slots("finray_moving_jaw")
    want = P.FINRAY_BLADE_MOUNT
    assert set(got) == set(want) == {"slots", "roof", "bores"}
    msg = f"P.FINRAY_BLADE_MOUNT is {want}; measured {got}"
    assert np.allclose(got["slots"], want["slots"], atol=0.01), msg
    assert got["roof"] == approx(want["roof"], abs=0.01), msg
    assert len(got["bores"]) == len(want["bores"]) == 6, msg
    for (g_at, g_r, g_span), (w_at, w_r, w_span) in zip(got["bores"], want["bores"]):
        assert np.allclose([*g_at, g_r, *g_span], [*w_at, w_r, *w_span], atol=0.01), msg


@needs_steps
def test_carrier_roof_keeps_min_wall():
    """Above the slots' roof (mesh y -22) the carrier stands at least MIN_WALL (3) across its width and length: the
    slab x -10.5..10.5, y -22..-19, z -17..17 is all jaw. The servo's room (servo_keepout) leaves the carrier be
    (S24: over the travel the carrier stays SERVO_CLEAR off the servo on its own)."""
    assert P.MIN_WALL == 3.0 and P.FINRAY_BLADE_MOUNT["roof"] == -22.0
    slab = Box(21.0, 3.0, 34.0).moved(Location((0.0, -20.5, 0.0)))
    assert _vol(slab - gripper_jaw_a.build().solid) <= 1e-3


@needs_steps
def test_jaw_a_mount_is_cut():
    assert _vol(twin_jaw.mount_cuts() & gripper_jaw_a.build().solid) <= 1e-3


def _placed_blade(pos, quat):
    return arm.mesh_solid(twin_jaw.BLADE).moved(arm.frame(tuple(v / 1000 for v in pos), quat))


def _near(solid, other, margin: float = 1.0):
    """solid clipped to other's bounding box grown by margin: all of it that can meet other or come within margin."""
    a, b = solid.bounding_box(), other.bounding_box()
    lo = [max(p, q) - margin for p, q in ((a.min.X, b.min.X), (a.min.Y, b.min.Y), (a.min.Z, b.min.Z))]
    hi = [min(p, q) + margin for p, q in ((a.max.X, b.max.X), (a.max.Y, b.max.Y), (a.max.Z, b.max.Z))]
    box = Box(*(h - l for h, l in zip(hi, lo))).moved(Location(tuple((h + l) / 2 for h, l in zip(hi, lo))))
    return solid & box


@needs_all
@needs_finray
def test_blades_sit_in_the_jaw():
    """Each blade at TWIN_PLATE_POSES stands in its 11 mm slot: it meets nothing of the jaw, stands within 0.51 of it
    (the slot's walls are 0.5 off its faces) and its two bolt holes run along two of the mount's bore lines."""
    jaw = gripper_jaw_a.build().solid
    lines = [at for at, _, _ in P.FINRAY_BLADE_MOUNT["bores"]]
    assert P.TWIN_PLATE_POSES[A] == P.FINRAY_PLATE_POSES["finray_moving_jaw"]
    for pos, quat in P.TWIN_PLATE_POSES[A]:
        blade = _placed_blade(pos, quat)
        near = _near(jaw, blade)
        assert _vol(blade & near) <= 1e-3, pos
        assert blade.distance_to(near) <= 0.51, pos
        loc = arm.frame(tuple(v / 1000 for v in pos), quat)
        hit = set()
        for hole in finray_fit.plate_holes():
            c = (loc * Location(tuple(float(v) for v in hole.centre))).position
            axis = (loc * Location(tuple(float(v) for v in hole.axis))).position - loc.position
            assert abs(axis.Z) == approx(1.0, abs=1e-9), pos               # along the bores (mesh z)
            k = [i for i, (x, y) in enumerate(lines) if math.hypot(c.X - x, c.Y - y) <= 0.01]
            assert k, (pos, (c.X, c.Y))
            hit.add((round(lines[k[0]][0], 6), round(lines[k[0]][1], 6)))
        assert len(hit) == 2, pos


# --- the servo (R14, S19, S22, S23) ---

@needs_steps
def test_jaw_a_band_clears_the_servo():
    """S23: the jaw in the band, less the stock pivot (HORN_SEAT_MM about the hinge), revolved a full turn about the
    hinge (twin_jaw.band_envelope: a superset of every angle) stays SERVO_CLEAR off the placed servo."""
    envelope = twin_jaw.band_envelope(gripper_jaw_a.build().solid, finray_fit.HORN_SEAT_MM)
    placed = envelope.moved(twin_jaw.location(twin_jaw.mesh_frames(0.0)[A]))
    gap = placed.distance_to(twin_jaw.stock_solid(twin_jaw.SERVO))
    assert gap >= P.SERVO_CLEAR - twin_jaw.CLEAR_TOL, gap


@needs_steps
def test_jaw_a_keeps_out_of_the_peg_relief():
    """S19: nothing of jaw A but the stock pivot enters the peg relief's ring: r under TWIN_RELIEF_R about the hinge,
    from the band's servo face (TWIN_GEAR_Y -18.1: mesh z 18.0) to TWIN_RELIEF_Y (-19.8: mesh z 19.7)."""
    ring = _about_z(P.TWIN_RELIEF_R, 18.0, 19.7) - _about_z(finray_fit.HORN_SEAT_MM, 17.0, 20.7)
    assert (twin_jaw.mesh_z(P.TWIN_GEAR_Y), twin_jaw.mesh_z(P.TWIN_RELIEF_Y)) == approx((18.0, 19.7), abs=1e-6)
    assert _vol(gripper_jaw_a.build().solid & ring) <= 1e-3


@needs_steps
def test_jaw_a_clears_the_servo_outside_its_pivot():
    """Outside the stock pivot (HORN_SEAT_MM about the hinge) jaw A stays SERVO_CLEAR off the gripper servo across
    TWIN_TRAVEL_DEG: at both ends and every 10 deg between (twin_jaw.servo_keepout carves the hub; the carrier
    clears on its own, S24)."""
    outside = gripper_jaw_a.build().solid - _about_z(finray_fit.HORN_SEAT_MM, -30.0, 30.0)
    servo = twin_jaw.stock_solid(twin_jaw.SERVO)
    lo, hi = P.TWIN_TRAVEL_DEG
    gaps = {d: outside.moved(twin_jaw.location(twin_jaw.mesh_frames(d)[A])).distance_to(servo)
            for d in sorted({lo, hi, *map(float, range(math.ceil(lo), math.floor(hi) + 1, 10))})}
    assert min(gaps.values()) >= P.SERVO_CLEAR - twin_jaw.CLEAR_TOL, gaps
