import imageio.v3 as iio
import pytest
from build123d import Box, Location

from cad import params as P
from cad.part import BuiltPart, effective_density
from cad.render import render_png, summarize


def test_render_box(tmp_path):
    out = render_png([(Box(20, 30, 40), (0.8, 0.5, 0.2, 1))], tmp_path / "box.png", view="iso", size=(320, 240))
    img = iio.imread(out)
    assert img.shape[:2] == (240, 320) and img.std() > 5


@pytest.mark.parametrize("view", ["front", "top", "side"])
def test_render_views(tmp_path, view):
    out = render_png([(Box(20, 30, 40), (0.2, 0.5, 0.8, 1))], tmp_path / f"{view}.png", view=view, size=(160, 120))
    assert iio.imread(out).std() > 5


def test_render_bad_view(tmp_path):
    with pytest.raises(ValueError):
        render_png([(Box(1, 1, 1), (1, 1, 1, 1))], tmp_path / "x.png", view="nope")


def _box_part():
    return BuiltPart("b", Box(20, 20, 20), "PETG", "link", Location(), {}, [], 0, [])


def test_effective_density():
    f = min(1, (4 * 400 * 5 * P.PRINT_LINE_W + 400 * (P.PRINT_TOP_LAYERS + P.PRINT_BOTTOM_LAYERS) * P.PRINT_LAYER_H)
            / 8000)   # walls on the sides, layers on the top and bottom
    assert effective_density(_box_part()) == pytest.approx(1270 * (f + (1 - f) * 0.40), rel=1e-6)


def test_summarize():
    s = summarize(_box_part())
    assert s["bbox_mm"] == pytest.approx((20, 20, 20), abs=1e-3)
    assert s["volume_cm3"] == pytest.approx(8.0, rel=1e-6)
    assert s["mass_g"] == pytest.approx(effective_density(_box_part()) * 8000 * 1e-6, rel=1e-6)
