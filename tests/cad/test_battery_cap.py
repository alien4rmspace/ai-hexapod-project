import pytest
from build123d import Vector

from cad import params as P
from cad.part import first_layer_area, fits_bed, overhangs
from cad.parts import PART_COUNTS, build_all
from cad.parts import battery_cap


def test_cap_size_and_fit():
    b = battery_cap.build().solid.bounding_box()
    assert battery_cap.bore_d() - P.CELL_D == pytest.approx(P.FIT_PRESS)        # snug
    assert battery_cap.pitch() == pytest.approx(27.0)
    assert battery_cap.ledge_proud() == pytest.approx(1.1)
    assert b.size.Y == pytest.approx(109.6, abs=1e-3)                          # 3 pitch + bore + 2 walls
    assert b.min.Z == pytest.approx(P.BATT_WRAP_T) and b.max.Z == pytest.approx(55.8, abs=1e-3)
    assert b.min.X == pytest.approx(P.CELL_L / 2 - P.BATT_CAP_BORE)           # 27.2
    assert b.max.X == pytest.approx(P.BATT_L / 2 - P.BATT_WRAP_T)             # 34.8


def test_cap_holds_each_cell_and_shows_its_end():
    s = battery_cap.build().solid
    for y, z in battery_cap.cell_centres():
        assert not s.is_inside(Vector(30.0, y, z))                             # bore open
        assert not s.is_inside(Vector(33.2, y, z))                             # window open through the lip
        assert s.is_inside(Vector(33.2, y, z + battery_cap.bore_d() / 2 - 0.5))  # lip ring holds the cell end


def test_ledge_spans_the_stop_and_latch():
    s = battery_cap.build().solid
    x = battery_cap.lip_face_x() + battery_cap.ledge_proud() / 2
    for y in (-50, -44, -38, -4.7, 0, 4.7, 38, 44, 50):
        assert s.is_inside(Vector(x, y, P.BATT_STOP_H - 0.5))
    assert not s.is_inside(Vector(x, 0, P.BATT_STOP_H + 0.5))                 # nothing proud above it


def test_wire_holes_open():
    s = battery_cap.build().solid
    for y, z in battery_cap.wire_holes():
        assert not s.is_inside(Vector(30.0, y, z))


def test_prints_standing_without_support():
    part = battery_cap.build()
    assert fits_bed(part) and first_layer_area(part) >= P.PRINT_FIRST_LAYER_MIN
    assert overhangs(part) == []


def test_registered():
    assert PART_COUNTS["battery_cap"] == 2
    part = build_all()["battery_cap"]
    assert part.material == P.BODY_MATERIAL and part.print_class == "frame" and part.nuts == 0


def test_too_long_cells_refuse_to_build(monkeypatch):
    monkeypatch.setattr(P, "CELL_L", 67.0)
    battery_cap.build.cache_clear()
    try:
        with pytest.raises(ValueError, match="BATT_STRIP_ALLOW"):
            battery_cap.build()
    finally:
        battery_cap.build.cache_clear()
