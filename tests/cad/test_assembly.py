"""Task 13: the whole robot at its stances, and its clearance and collision checks."""
import math
import re

import numpy as np
import pytest
from build123d import Vector

from cad import arm, assembly, body, checks, leg
from cad import params as P
from cad.parts import PART_COUNTS
from cad.stances import STANCES
from hexapod.config import LEG_NAMES, GaitParams, RobotConfig, leg_mounts
from hexapod.kinematics import leg_fk, leg_to_body

STANCE_NAMES = ("walk", "low", "tall")
ADJACENT_SWEEP_CLOSEST = {"walk": 7.54, "low": 7.54, "tall": 5.55}   # mm, part (iii) at coxa +-42 (R36); the 210 mm
                                                                     # tibia (R67): 2.63, 7.91, 2.32 at 180 mm
ADJACENT_MARGIN = {"walk": 45.0, "low": None, "tall": 44.5}           # deg, where contact would start past the range


# --- the brief's tests ---

def test_ground_clearance_walking():
    """R50: the clearance is to the lowest point of everything under the body, the coxa brackets' idler arms
    included, which sit on BODY_FLOOR: exactly GROUND_CLEARANCE_MIN at the walk stance."""
    assert checks.ground_clearance("walk") >= P.GROUND_CLEARANCE_MIN - 1e-6
    assert checks.ground_clearance("walk") == pytest.approx(P.WALK_HEIGHT + P.BODY_FLOOR, abs=1e-6)


def test_ground_clearance_low_reported():
    """R8: the low stance's clearance is the walking one less the drop in height (the same lowest point)."""
    assert checks.ground_clearance("low") == pytest.approx(
        checks.ground_clearance("walk") - (P.WALK_HEIGHT - P.LOW_HEIGHT), abs=0.5)


@pytest.mark.parametrize("stance", STANCE_NAMES)
def test_adjacent_legs_never_touch(stance):
    assert checks.adjacent_leg_clearance(stance) > 0


def test_feet_on_ground_at_each_stance():
    """Every foot's contact point at z = -height within 0.5 mm, and nothing of the robot lower: the feet are what
    stands on the ground."""
    for name in STANCE_NAMES:
        h = STANCES[name].height
        feet = checks.foot_contacts(name)
        assert set(feet) == set(LEG_NAMES)
        for n, p in feet.items():
            assert p.Z == pytest.approx(-h, abs=0.5), (name, n)
        lowest = min(p.solid.bounding_box().min.Z for p in assembly.robot(name))
        assert lowest == pytest.approx(-h, abs=0.5), name


# --- the assembly ---

def test_robot_parts_and_labels():
    """The body's solids as body_solids gives them and the arm's base (arm_base_parts), then each leg's seven as
    "{LEG}_{part}" on the sim's links, then the SO-101's turning links at the stow (with its STEPs: arm_parts);
    labels unique and usable as STEP names; kinds as body_solids'."""
    parts = assembly.robot()
    arm_parts = assembly.arm_parts()
    assert parts[len(parts) - len(arm_parts):] == arm_parts
    assert len(arm_parts) == (0 if arm.steps_missing() else sum(len(v) for v in arm.link_solids().values()))
    parts = parts[:len(parts) - len(arm_parts)]
    labels = [p.label for p in parts]
    assert len(labels) == len(set(labels))
    assert all(re.fullmatch(r"[A-Za-z][A-Za-z0-9_]*", label) for label in labels)
    torso = [p for p in parts if p.link == "torso"]
    assert [(p.label, p.kind) for p in torso] == [(label, kind) for label, _, kind in body.body_solids()] + [
        ("arm_base", "printed:arm_base"), ("arm_base_collar", "printed:arm_base_collar"),
        ("arm_pan_servo", "vendor:sts3215")]
    for n in LEG_NAMES:
        for link, items in leg.link_solids().items():
            got = [p for p in parts if p.link == f"{n}_{link}"]
            assert [p.label for p in got] == [f"{n}_{label}" for label, _ in items]
            for p, (label, _) in zip(got, items):
                assert p.kind == (f"printed:{label}" if label in PART_COUNTS else f"vendor:{label}")
    assert len(parts) == len(torso) + len(LEG_NAMES) * 8    # the femur link's belly plate, the tibia's yoke, shank, cap


def test_arm_parts_at_the_stow():
    """The SO-101's turning links' solids where the shared FK puts them at ARM_STOW_DEG, labelled "arm_<link>_<label>"
    by cad.arm.link_solids' labels, each its own (a jaw's second blade "..._finray_blade_2"), kind "so101:<mesh>"
    (both blades "so101:finray_blade"), link the official one (and jaw B's, "jaw_b"); none without the STEPs. The
    twin-jaw gripper's links carry its parts: the gripper its STS3215 and the palm, each jaw link its jaw and two
    blades."""
    parts = assembly.arm_parts()
    if arm.steps_missing():
        assert parts == []
        return
    locs = arm.link_locations(np.radians(P.ARM_STOW_DEG))
    want = [(f"arm_{link}_{label}", link, f"so101:{arm.label_mesh(link, label)}", s.moved(locs[link]).bounding_box())
            for link, items in arm.link_solids().items() for label, s in items]
    assert [(p.label, p.link, p.kind) for p in parts] == [w[:3] for w in want]
    assert len({p.label for p in parts}) == len(parts)
    assert sorted(p.kind for p in parts if p.link == "gripper") == [
        "so101:gemini_336", "so101:gripper_palm", "so101:sts3215_03a_v1", "so101:wrist_cam_bracket"]
    for link, jaw in (("moving_jaw_so101_v1", "gripper_jaw_a"), ("jaw_b", "gripper_jaw_b")):
        assert [(p.label, p.kind) for p in parts if p.link == link] == [
            (f"arm_{link}_{jaw}", f"so101:{jaw}"), (f"arm_{link}_finray_blade", "so101:finray_blade"),
            (f"arm_{link}_finray_blade_2", "so101:finray_blade")]
    for p, w in zip(parts, want):
        bb = p.solid.bounding_box()
        assert tuple(bb.min) == pytest.approx(tuple(w[3].min)) and tuple(bb.max) == pytest.approx(tuple(w[3].max))


def test_legs_stand_where_the_sim_puts_them():
    """At each stance, with the legs yawed, each foot cap holds the foot centre the sim's leg_fk and leg_to_body
    give (body frame), and the femur axis sits COXA_LEN out from the hip along the yawed leg, at z = 0."""
    cfg = RobotConfig(mass_props=None)
    mounts = {m.name: m for m in leg_mounts(cfg)}
    coxa = dict(zip(LEG_NAMES, (30.0, -20.0, 10.0, *P.COXA_RANGE_DEG, 0.0)))
    for name in STANCE_NAMES:
        parts = {p.label: p for p in assembly.robot(name, coxa_deg=coxa)}
        for n in LEG_NAMES:
            a = assembly.leg_angles(name, coxa[n])
            sim = leg_to_body(leg_fk(np.radians(a), cfg), mounts[n]) * 1000
            assert tuple(assembly.foot_centre(n, a)) == pytest.approx(tuple(sim), abs=0.5)
            cap = parts[f"{n}_foot_cap"].solid
            c = Vector(*sim)
            assert cap.is_inside(c - Vector(0, 0, P.FOOT_R - 0.5)), (name, n)
            assert not cap.is_inside(c - Vector(0, 0, P.FOOT_R + 0.5)), (name, n)
            yaw = math.radians(math.degrees(mounts[n].yaw) + coxa[n])
            femur = assembly.link_location(n, "femur", a).position
            hip = body.hip_location(n).position
            assert femur.X == pytest.approx(hip.X + P.COXA_LEN * math.cos(yaw), abs=1e-6)
            assert femur.Y == pytest.approx(hip.Y + P.COXA_LEN * math.sin(yaw), abs=1e-6)
            assert femur.Z == pytest.approx(0, abs=1e-6)


def test_coxa_and_battery_follow_their_arguments():
    """coxa_deg turns only that leg's links; battery_x moves only the pack's parts."""
    base = {p.label: p.solid.bounding_box() for p in assembly.robot("walk")}
    yawed = {p.label: (p.link, p.solid.bounding_box()) for p in assembly.robot("walk", coxa_deg={"LM": 30.0})}
    for label, (link, bb) in yawed.items():
        moved = abs(bb.min.X - base[label].min.X) > 1e-6 or abs(bb.max.X - base[label].max.X) > 1e-6
        assert moved == link.startswith("LM_"), label
    back = {p.label: p.solid.bounding_box() for p in assembly.robot("walk", battery_x=P.BATT_X_MIN)}
    pack = {"battery", "xt60_pack", "xt60_body", "battery_rail", "battery_latch"}
    for label, bb in back.items():
        shift = P.BATT_X_MIN - P.BATT_X if label in pack else 0.0
        assert bb.min.X == pytest.approx(base[label].min.X + shift, abs=1e-6), label
    with pytest.raises(ValueError):
        assembly.robot("walk", coxa_deg={"XX": 1.0})


def test_assembly_compound_carries_the_labels():
    """Its children are the robot's solids labelled for STEP; the body's cached part solids keep their own labels."""
    from cad.parts import body_bottom
    before = body_bottom.build().solid.label
    comp = assembly.assembly_compound("walk")
    parts = assembly.robot("walk")
    assert [c.label for c in comp.children] == [p.label for p in parts]
    assert comp.label == "hexapod_walk"
    assert body_bottom.build().solid.label == before


# --- the body floor and the ground ---

def test_nothing_below_body_floor():
    """No body part, coxa servo, coxa bracket or rail below BODY_FLOOR (the brackets' idler arms sit on it), the
    latch open or closed, the pack at either end of its rail; the torso's own lowest point is above it."""
    z, label = checks.body_floor()
    assert z >= P.BODY_FLOOR - 1e-6
    assert label.endswith("_coxa_bracket")
    assert checks.belly_clearance("walk") > P.WALK_HEIGHT + P.BODY_FLOOR
    assert checks.belly_clearance("walk") > checks.ground_clearance("walk")


def test_ground_clearance_at_each_stance():
    """The lowest point under the body (and the torso's own) is the same body point at every stance; the clearance is
    the stance height plus its z (R8: reported, the walking one hard)."""
    z = checks.ground_clearance("walk") - P.WALK_HEIGHT
    belly = checks.belly_clearance("walk") - P.WALK_HEIGHT
    for name in STANCE_NAMES:
        assert checks.ground_clearance(name) == pytest.approx(STANCES[name].height + z, abs=1e-9)
        assert checks.belly_clearance(name) == pytest.approx(STANCES[name].height + belly, abs=1e-9)


# --- adjacent legs ---

def test_leg_ring():
    """Each leg's neighbours round the body: the sides front to back, and across the front and the rear."""
    pairs = {frozenset(p) for p in checks.neighbour_pairs()}
    assert pairs == {frozenset(p) for p in (("LF", "LM"), ("LM", "LR"), ("LR", "RR"), ("RR", "RM"), ("RM", "RF"),
                                            ("RF", "LF"))}


def test_stride_extremes_put_the_feet_on_the_ground():
    """The four stride extremes (+-max_stride / 2 along and across the leg at the stance reach, as
    hexapod.controller checks the gait's workspace; angles from leg_ik) put the foot there, on the ground."""
    h = GaitParams().max_stride * 1000 / 2
    for name in STANCE_NAMES:
        st = STANCES[name]
        r = P.COXA_LEN + st.reach
        want = {"along+": (r + h, 0.0), "along-": (r - h, 0.0), "across+": (r, h), "across-": (r, -h)}
        ext = checks.stride_extremes(name)
        assert set(ext) == set(want)
        for label, a in ext.items():
            foot = leg.foot_centre(a)
            assert (foot.X, foot.Y) == pytest.approx(want[label], abs=1e-6), (name, label)
            assert foot.Z - P.FOOT_R == pytest.approx(-st.height, abs=1e-6), (name, label)


def test_adjacent_check_is_the_sweep_and_the_stride_extremes():
    """The hard check (R34, R36), its three parts clear at every stance: (i) each leg's whole coxa sweep with its
    neighbours at the stance, (ii) both legs at their stride extremes, each of one leg's four against each of its
    neighbour's four, (iii) each leg's whole coxa sweep against its neighbours at their stride extremes; the
    clearance is the smallest of the three."""
    for name in STANCE_NAMES:
        parts = (checks.adjacent_stance_report(name), checks.adjacent_extremes_report(name),
                 checks.adjacent_sweep_report(name))
        for part in parts:
            assert part.collisions == [] and part.closest.mm > 0, (name, part.closest)
        assert checks.adjacent_leg_clearance(name) == min(p.closest.mm for p in parts)
        r = checks.adjacent_leg_report(name)
        assert r.closest == min((p.closest for p in parts), key=lambda g: g.mm) and r.collisions == []


def test_adjacent_extremes_check_sees_legs_yawed_into_each_other(monkeypatch):
    """Part (ii) is not blind: with stride extremes yawed 55 deg either way, LF and LM (and others) turned toward
    each other meet."""
    a = assembly.leg_angles("walk")
    monkeypatch.setattr(checks, "stride_extremes", lambda st: {"in": (55.0, a[1], a[2]), "out": (-55.0, a[1], a[2])})
    r = checks.adjacent_extremes_report.__wrapped__("walk")          # uncached: the real report stays as it is
    assert r.closest.mm == 0.0 and any(c.volume > P.COLLISION_VOL for c in r.collisions)


def test_adjacent_legs_clear_with_their_margins():
    """R36 (coxa +-42): every part of the adjacent check clears at every stance, by these closest distances (mm):
    (i) the coxa sweep against the neighbours at the stance, (iii) the coxa sweep against the neighbours at their
    stride extremes ((ii), extremes against extremes, stays over CLEARANCE_CAP); the reported margin, where a leg
    swung past the range would first touch a neighbour at a stride extreme: 45 deg at walk, 44.5 at tall, none out to
    45 at low (43.5 and 43 at the 180 mm tibia, R67)."""
    for name in STANCE_NAMES:
        i, ii, iii = (checks.adjacent_stance_report(name), checks.adjacent_extremes_report(name),
                      checks.adjacent_sweep_report(name))
        assert i.closest.mm == pytest.approx(11.95, abs=0.01), name   # 11.31 before Task 8 rounded the bracket's edges
        assert ii.closest.mm == P.CLEARANCE_CAP and not ii.closest.a, name
        assert iii.closest.mm == pytest.approx(ADJACENT_SWEEP_CLOSEST[name], abs=0.01), name
        assert iii.closest.a.startswith(("LM_", "RM_")), iii.closest
        assert checks.adjacent_contact_coxa(name) == ADJACENT_MARGIN[name], name


def test_adjacent_check_catches_legs_yawed_into_each_other():
    """The check is not blind: LF turned 40 deg past its range toward LM, LM at the bottom of its range toward LF,
    meet."""
    lo, hi = P.COXA_RANGE_DEG
    a = assembly.leg_angles("walk", hi)
    b = assembly.leg_angles("walk", lo)
    r = checks.leg_pair_report("LF", (a[0] + 40.0, a[1], a[2]), "LM", b)
    assert r.closest.mm == 0.0 and r.collisions
    assert all(c.volume > P.COLLISION_VOL for c in r.collisions)


# --- legs against the body ---

def test_gait_poses_at_each_height():
    """The gait's poses at a stance's height: two reaches (the low and walk stances' and the sim's are one since R67,
    the tall's the other) by the stride's four ends and the step's top, the stride extremes at the stance reach among
    them."""
    for name in STANCE_NAMES:
        poses = [checks._key(a) for a in checks.gait_poses(name)]
        assert len(poses) == 10, name
        assert {checks._key(a) for a in checks.stride_extremes(name).values()} <= set(poses)


@pytest.mark.parametrize("stance", STANCE_NAMES)
def test_legs_clear_the_body(stance):
    """Every leg over its coxa sweep and at every gait pose at the stance's height, its links and bus-cable keep-outs
    against the whole body: plates and walls, coxa servos, every Task 12 component and keep-out, and the open battery
    latch."""
    report = checks.leg_body_report(stance)
    assert set(report) == {"coxa", "femur", "tibia", "keep-outs"}
    for link, r in report.items():
        assert r.collisions == [], (link, r.collisions[:3])
        assert r.closest.mm > 0, (link, r.closest)


def test_leg_body_check_catches_a_leg_yawed_past_its_range():
    """The check is not blind: LM's bracket turned to 75 deg (past COXA_RANGE_DEG) runs into the plates."""
    a = assembly.leg_angles("walk", 75.0)
    hits = checks.leg_body_collisions("LM", a)
    assert any(c.a == "LM_coxa_bracket" and c.b in ("body_top", "body_bottom") for c in hits)


def test_body_obstacles_hold_the_whole_body():
    """Every body solid, the open latch and the battery's moving parts at both ends of the rail, every Task 11 and
    Task 12 keep-out."""
    obstacles = checks.body_obstacles()
    assert {label for label, _, _ in body.body_solids()} <= set(obstacles)
    assert {k.name for k in body.keep_out_parts() + body.component_keep_outs()} <= set(obstacles)
    for x in (P.BATT_X_MIN, P.BATT_X_MAX):
        latch = obstacles["battery_latch_open" if x == P.BATT_X else f"battery_latch_open_at_{x:g}"]
        assert tuple(latch.bounding_box().min) == pytest.approx(tuple(body.open_latch(x).bounding_box().min))
    moved = {n for n in obstacles if n.endswith(f"_at_{P.BATT_X_MIN:g}")}
    assert moved == {f"{n}_at_{P.BATT_X_MIN:g}" for n in ("battery", "xt60_pack", "xt60_body", "battery_rail",
                                                          "battery_latch", "battery_latch_open")}


def test_legs_are_checked_against_the_arm_base():
    """The legs-vs-body pairs include the arm's base on the pad (arm_base, its collar, the pan servo), each against
    the front legs; the arm's own body items (cad.arm's stow and pick checks) don't, as the shoulder sits on the pan
    servo."""
    pairs = checks._leg_body_pairs("LF", assembly.leg_angles("walk"))
    assert {"arm_base", "arm_base_collar", "arm_pan_servo"} <= {b.name for _, b in pairs}
    assert not {"arm_base", "arm_base_collar", "arm_pan_servo"} & {i.name for i in checks._body_items()}


def test_r27_boundary_against_the_body():
    """R27: the coupled boundary pose (femur at FEMUR_RANGE_DEG[0], knee KNEE_MIN_AT_FEMUR_MIN) folds the foot
    under the yaw axis; at every coxa angle of every leg it clears the body (bottom plate, its yaw bosses and
    everything under the body), so the boundary stays KNEE_MIN_AT_FEMUR_MIN. Since the 210 mm tibia (R67) the body
    sets it: one ROM_RESOLUTION_DEG under it the folded foot meets the body (the leg alone clears lower,
    test_leg.test_knee_fold_limit_at_the_femur_floor)."""
    r = checks.r27_body_report()
    assert r.collisions == [] and r.closest.mm > 0 and r.closest.a.endswith(("_tibia", "_foot_cap"))
    assert checks.r27_knee_floor() == pytest.approx(P.KNEE_MIN_AT_FEMUR_MIN)
    assert checks.r27_body_report(P.KNEE_MIN_AT_FEMUR_MIN - P.ROM_RESOLUTION_DEG).collisions


def test_femur_and_knee_ranges_clear_the_body():
    """Each pitch joint over its whole range from the stance (the other at the stance), at every leg, stance and
    coxa angle of the sweep: the femur and tibia links never meet the body (the deck over the middle hips included),
    so the full femur -60..90 and knee 28..160 get past it."""
    r = checks.body_rom_report()
    assert r == {"femur_min": (P.FEMUR_RANGE_DEG[0], ""), "femur_max": (P.FEMUR_RANGE_DEG[1], ""),
                 "knee_min": (P.KNEE_RANGE_DEG[0], ""), "knee_max": (P.KNEE_RANGE_DEG[1], "")}


# --- the checks are not blind ---

def _box_item(name, x0, x1, y0, y1, z0, z1):
    from build123d import Align, Box, Location
    box = Box(x1 - x0, y1 - y0, z1 - z0, align=(Align.MIN, Align.MIN, Align.MIN)).moved(Location((x0, y0, z0)))
    return checks._Item(name, checks._prep(box), Location(), "torso", "torso", False)


def test_r27_check_sees_what_is_under_the_body(monkeypatch):
    """A block under LM's hip, where the folded foot goes, is a collision of the R27 pose."""
    hip = body.hip_location("LM").position
    block = _box_item("probe_block", hip.X - 30, hip.X + 30, hip.Y - 30, hip.Y + 30, -60.0, -25.0)
    monkeypatch.setattr(checks, "_body_items", lambda: (block,))
    r = checks.r27_body_report.__wrapped__()                  # uncached: the real report stays as it is
    assert any(c.b == "probe_block" and c.a.startswith("LM_") for c in r.collisions)


def test_range_check_sees_what_the_femur_meets(monkeypatch):
    """A block over LM's femur axis stops its femur short of +90 deg."""
    a = assembly.leg_angles("walk")
    axis = assembly.link_location("LM", "femur", a).position
    block = _box_item("probe_block", axis.X - 40, axis.X + 40, axis.Y - 40, axis.Y + 40, 100.0, 140.0)
    monkeypatch.setattr(checks, "_body_items", lambda: (block,))
    monkeypatch.setattr(checks, "STANCES", {"walk": STANCES["walk"]})
    monkeypatch.setattr(checks, "LEG_NAMES", ("LM",))
    r = checks.body_rom_report.__wrapped__(30.0)              # uncached: the real report stays as it is
    limit, why = r["femur_max"]
    assert limit < P.FEMUR_RANGE_DEG[1] and "probe_block" in why and why.startswith("LM_")


def test_floor_and_ground_checks_see_a_low_part(monkeypatch):
    """Something hanging under the torso lowers the ground clearance and breaks BODY_FLOOR."""
    from build123d import Align, Box, Location
    low = Box(10, 10, 10, align=(Align.CENTER, Align.CENTER, Align.MAX)).moved(Location((0, 0, P.BODY_FLOOR - 5)))
    torso = assembly.torso() + [assembly.Placed("low_box", low, "torso", "vendor:bno085")]
    monkeypatch.setattr(assembly, "torso", lambda battery_x=None: torso)
    assert checks.ground_clearance("walk") == pytest.approx(P.WALK_HEIGHT + P.BODY_FLOOR - 15)
    obstacles = checks._obstacles() + (("low_box", low, Location(), False, ""),)
    monkeypatch.setattr(checks, "_obstacles", lambda: obstacles)
    monkeypatch.setattr(checks, "body_obstacles", lambda: {n: s.moved(loc) for n, s, loc, _, _ in obstacles})
    assert checks.body_floor() == (pytest.approx(P.BODY_FLOOR - 15), "low_box")


def test_feet_check_sees_a_foot_off_the_ground(monkeypatch):
    """With the femur 5 deg off its stance the feet leave the ground plane."""
    real = assembly.leg_angles
    monkeypatch.setattr(assembly, "leg_angles", lambda st, c=0.0: (lambda a: (a[0], a[1] + 5.0, a[2]))(real(st, c)))
    off = max(abs(p.Z + P.WALK_HEIGHT) for p in checks.foot_contacts("walk").values())
    assert off > P.FOOT_GROUND_TOL


def test_print_and_wall_checks_see_a_broken_part():
    """A part too long for the bed, one lifted off it, and a femur with a counterbore's wall drilled away fail."""
    from build123d import Align, Box, Cylinder, Location
    from cad.part import BuiltPart, first_layer_area, fits_bed, probe_misses
    from cad.parts import femur as femur_mod

    def part(solid):
        return BuiltPart("probe", solid, "PETG", "frame", Location(), {}, [], 0, [])
    assert fits_bed(part(Box(100, 20, 10, align=(Align.MIN, Align.MIN, Align.MIN))))
    assert not fits_bed(part(Box(P.BED[0], 20, 10, align=(Align.MIN, Align.MIN, Align.MIN))))
    lifted = part(Box(100, 20, 10, align=(Align.MIN, Align.MIN, Align.MIN)).moved(Location((0, 0, 1))))
    assert not fits_bed(lifted) and first_layer_area(lifted) == 0.0
    femur = femur_mod.build()
    probes = femur_mod.counterbore_probes()
    wall = next(p for p in probes if p.inside)
    drilled = part(femur.solid - Cylinder(1.0, 20.0).moved(Location(tuple(wall.point))))
    assert wall.label in probe_misses(drilled, probes)


# --- run_all ---

LIFTED = ("servo fits: coxa_bracket", "servo fits: femur", "STS3250 slides into the bracket",
          "nut slot captured and reachable (R21): femur", "knee lead groove (R25, R28)", "foot cap on the tibia",
          "crush ribs: knee STS3215 (R48)", "crush ribs: STS3250 in the bracket (R48)",
          "crush ribs: coxa STS3215 cradle (R48)",
          "femur range vs bracket and STS3250", "knee range: tibia and cap vs femur end and STS3215 (R26)",
          "plugs go on after the servo: hip", "knee lead lays in before the knee servo",
          "leads lay in from outside (R28)",
          "rider slides on past the plugged leads: knee", "insertion path: femur onto the bracket",
          "insertion path: tibia onto the femur", "insertion path: bracket onto the yaw-stack stand-ins",
          "insertion path: bracket onto the body", "coxa plugs go on through the window",
          "bus keep-outs clear over the knee range", "ties close round their leads", "coxa lead ties",
          "bus leads reach the adapter", "adapter ports have room", "kill switch strapped down",
          f"battery at the rail's end: x {P.BATT_X_MIN:g}",
          f"latch key turns: x {P.BATT_X_MAX:g}")
"""Some of the checks Task 13's fix round lifted out of the Task 4-12 tests (their tests call the same functions)."""

def test_run_all(monkeypatch, capsys):
    """Every check is gathered once, hard ones as the spec calls them, and every hard one passes; R34's coxa sweep
    margin past the coxa range is reported. `python -m cad.checks` prints
    the table and exits 0."""
    results = checks.run_all()
    names = [r.name for r in results]
    assert len(names) == len(set(names))
    assert all(isinstance(r, checks.CheckResult) and isinstance(r.value, str) for r in results)
    for part in PART_COUNTS:
        assert f"bed fit: {part}" in names and f"nut walls: {part}" in names
    by = {r.name: r for r in results}
    assert by["ground clearance: walk"].hard and by["ground clearance: walk"].ok
    assert not by["ground clearance: low"].hard
    assert not by["battery travel vs target"].hard
    for x in (P.BATT_X_MIN, P.BATT_X_MAX):                       # Important 6: hard, the pack out past the rear legs
        assert by[f"{checks.BATT_PAST_LEGS_ROW}: x {x:g}"].hard
    assert not by["battery slides out: rear coxa limit"].hard and by["battery slides out: rear coxa limit"].ok
    assert by["STS3250 rear boss clears the holder arm"].hard   # Minor 6
    assert not by[checks.STEP_SHAPED_ROW].hard                  # R47: reported
    assert "offset fallbacks" in by["stiffness: weakest sections"].value   # Minor 8
    assert "the torso's belly" in by["ground clearance: walk"].value       # R50
    for name in LIFTED:
        assert by[name].hard, name
    for name in STANCE_NAMES:
        assert by[f"adjacent legs: {name}"].hard and by[f"legs vs body: {name}"].hard
        margin = by[f"adjacent legs, coxa margin: {name}"]
        assert not margin.hard and margin.ok
        assert ("contact would start" in margin.value) == (ADJACENT_MARGIN[name] is not None)
    # without the arm's STEPs (a clone before `python -m cad.vendor_fetch so101`) or the Fin-Ray STLs (no 3MF) the rows
    # that need them fail hard, naming them: the stock parts' rows need only the official STEPs
    missing = {n: arm.official_steps_missing() if n in checks.ARM_OFFICIAL_STEP_ROWS else arm.steps_missing()
               for n in checks.ARM_STEP_ROWS}
    no_steps = [r for r in results if missing.get(r.name)]
    assert all(r.hard and not r.ok and missing[r.name] in r.value for r in no_steps)
    assert by[checks.ARM_SWEEP_ROW].hard and not by[checks.ARM_RANGE_ROW].hard and not by[checks.ARM_PLUG_ROW].hard
    results = [r for r in results if r not in no_steps]
    assert [r.name for r in results if r.hard and not r.ok] == []
    monkeypatch.setattr(checks, "run_all", lambda: results)
    assert checks.main() == 0
    out = capsys.readouterr().out
    assert all(r.name in out for r in results) and "FAIL  hard" not in out
