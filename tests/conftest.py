"""The `jaw_b_link` fixture: the twin-jaw gripper's jaw-B link (cad.so101.jaw_b_link, a mimic of the gripper joint:
ruling R6 of the 2026-12-03 twin-jaw design) on the arm for one test, before so101.links() takes it up (G10 of that
plan deletes this file). Every consumer of so101.links() (the kinematics, the stow screen, the CAD's sweeps and shadow,
the sim, the URDF) sees it.

cad.arm is imported inside the fixture, and only with build123d: a sim-only run without it still collects and runs."""
import importlib
import importlib.util

import pytest

_CACHED = ("hexapod.arm", "cad.arm_screen", "cad.arm")   # the modules whose caches read so101.links()


def _clear_caches() -> None:
    """cache_clear() on every module-level function of _CACHED's modules that has one (found by scanning each module,
    so a cache added later is cleared too); cad.arm only when build123d is installed (it needs it)."""
    for name in _CACHED:
        if name == "cad.arm" and importlib.util.find_spec("build123d") is None:
            continue
        module = importlib.import_module(name)
        for value in vars(module).values():
            if getattr(value, "__module__", None) == name and callable(getattr(value, "cache_clear", None)):
                value.cache_clear()


@pytest.fixture
def jaw_b_link(monkeypatch):
    """so101.links() with jaw B's link after the rest (its parent the gripper, its joint following the moving jaw's at
    -1), its inertial P.TWIN_INERTIALS["jaw_b"] and no meshes, and its collision boxes P.TWIN_COLLISION["jaw_b"] in
    P.ARM_COLLISION; the caches emptied before and after. Yields the link."""
    from cad import params as P
    from cad import so101
    from hexapod.cad_props import Inertial

    real = so101.links()
    moving = next(l for l in real if l.name == "moving_jaw_so101_v1")
    links = (*real, so101.jaw_b_link(moving, Inertial(*P.TWIN_INERTIALS["jaw_b"])))
    monkeypatch.setattr(so101, "links", lambda: links)
    monkeypatch.setitem(P.ARM_COLLISION, "jaw_b", P.TWIN_COLLISION["jaw_b"])
    _clear_caches()
    yield links[-1]
    monkeypatch.undo()
    _clear_caches()
