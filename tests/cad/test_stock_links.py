"""The SO-101's stock printed links at the user's print settings, 3 walls and 20 % infill in ASA (2026-12-28):
cad.stock_links and the links' inertials it measures (P.STOCK_LINK_INERTIALS)."""
import math

import pytest

from cad import arm, so101, stock_links
from cad import params as P
from cad.part import effective_density
from hexapod.cad_props import Inertial

needs_steps = pytest.mark.skipif(bool(arm.official_steps_missing()), reason=arm.official_steps_missing() or "present")


def _official(name):
    return next(l for l in so101.official_links() if l.name == name)


@needs_steps
def test_links_print_at_the_users_settings():
    """3 walls and 20 % infill (the user, 2026-12-28), in the arm's material; the shoulder's holder, which the STS3250
    hangs in, keeps the legs' class (cad.turntable.stock_holder)."""
    from cad import turntable
    assert P.PRINT_SETTINGS["arm_link"] == (3, 0.20)
    for parts in stock_links.LINK_PARTS.values():
        for mesh in parts:
            p = stock_links.part(mesh)
            assert (p.name, p.material, p.print_class) == (mesh, "ASA", "arm_link")
    assert turntable.stock_holder().print_class == "link"


def test_every_stock_printed_part_is_counted_once():
    """LINK_PARTS and the servo are all the official links' visual meshes, so nothing printed is left out."""
    assert list(stock_links.LINK_PARTS) == ["upper_arm", "lower_arm", "wrist"] == list(P.STOCK_LINK_INERTIALS)
    for name, parts in stock_links.LINK_PARTS.items():
        visual = {m.name for m in _official(name).meshes if not m.collision}
        assert visual - set(parts) in ({"sts3215_03a_v1"}, {"sts3215_03a_no_horn_v1"}), name


@needs_steps
def test_stock_link_inertials_are_params():
    got = stock_links.link_inertials()
    for name, want in P.STOCK_LINK_INERTIALS.items():
        assert got[name].mass == pytest.approx(want[0], rel=1e-6), f"{name}: re-measure (python -m cad.stock_links)"
        assert got[name].com == pytest.approx(want[1], abs=1e-9)
        assert got[name].inertia == pytest.approx(want[2], abs=1e-12)


@needs_steps
def test_link_masses_are_servo_and_plastic():
    """Each link's mass is one STS3215 and its printed parts at their density."""
    for name, parts in stock_links.LINK_PARTS.items():
        built = [stock_links.part(m) for m in parts]
        plastic = sum(effective_density(p) * p.solid.volume * 1e-9 for p in built)
        assert P.STOCK_LINK_INERTIALS[name][0] == pytest.approx(P.STS3215_MASS_G / 1000 + plastic, rel=1e-6), name


def test_links_balance_near_the_official_ones():
    """A check on where the parts are placed: the same shapes, so each CoM lies within 8 mm of the official model's."""
    for name, (_, com, _) in P.STOCK_LINK_INERTIALS.items():
        assert math.dist(com, _official(name).inertial.com) < 0.008, name


def test_the_arm_carries_them():
    fit = {l.name: l for l in so101.links()}
    for name, want in P.STOCK_LINK_INERTIALS.items():
        own = Inertial(*want)
        if name == P.ARM_REST_LINK:
            own = so101._combine(own, Inertial(*P.ARM_REST_INERTIAL))
        assert fit[name].inertial == own, name
