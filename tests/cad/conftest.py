import importlib.util

import pytest

collect_ignore_glob = []
if importlib.util.find_spec("build123d") is None:
    collect_ignore_glob = ["test_*.py"]

# BODY_WALLS as Task 9c split it, before the wall search cut anything: 8310c44's walls, W1 and W4 split at the side
# boxes' bounds. The tests that cut segments cut them from this, whatever the search kept.
SEGMENTS = (("W1", -12, 25.0, 48, 51, True, True), ("W1", 25.0, 50.2, 48, 51, True, True),
            ("W1", 50.2, 68, 48, 51, True, True), ("W2", 65, 68, 36.5, 51, True, True),
            ("W2", 65, 118, 36.5, 39.5, True, True), ("W2", 115, 118, -39.5, 39.5, False, True),
            ("W3", -12, -9, -51, 51, False, True), ("W4", -90, -50.2, 56, 59, True, True),
            ("W4", -50.2, -25.0, 56, 59, True, True), ("W4", -25.0, -16, 56, 59, True, True),
            ("W5", -50.2, -25.0, 79, 82, True, True), ("W6", 25.0, 50.2, 79, 82, True, True),
            ("W7", 25.0, 28.0, 51, 79, True, True), ("W7", -28.0, -25.0, 59, 79, True, True))
W1_BEHIND, W1_AHEAD = ("W1", -12, 25.0), ("W1", 50.2, 68)          # W1 behind and ahead of the front side box
JOG, NOSE, FRONT = ("W2", 65, 68), ("W2", 65, 118), ("W2", 115, 118)  # W2's jog, nose sides and front wall
W3 = ("W3", -12, -9)
W4_BEHIND, W4_AHEAD = ("W4", -90, -50.2), ("W4", -25.0, -16)       # W4 behind and ahead of the rear side box


def clear_wall_caches():
    """Forget what was built from the walls' params: their layout and solids, the plates and the fuse panel (its outline
    keeps clear of the foot bolts)."""
    from cad import body_walls
    from cad.parts import body_bottom, body_top, fuse_panel
    body_walls.cache_clear()
    for f in (body_top.build, body_bottom.build, body_bottom.wall_bolt_cutter, fuse_panel.outline, fuse_panel.build):
        f.cache_clear()


@pytest.fixture
def cut_walls(monkeypatch):
    """A function setting BODY_WALLS to SEGMENTS less the segments given (each (name, x0, x1)), and BODY_SPARE_BOLTS
    when `spares` is given, then forgetting what was built from the walls. The params and caches are put back after
    the test."""
    from cad import params as P

    def cut(*segments, spares=None):
        rows = tuple(r for r in SEGMENTS if tuple(r[:3]) not in segments)
        assert len(rows) == len(SEGMENTS) - len(segments), segments
        monkeypatch.setattr(P, "BODY_WALLS", rows)
        if spares is not None:
            monkeypatch.setattr(P, "BODY_SPARE_BOLTS", spares)
        clear_wall_caches()

    yield cut
    monkeypatch.undo()
    clear_wall_caches()
