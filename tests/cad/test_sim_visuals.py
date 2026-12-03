"""cad.sim_visuals: the CAD's parts per sim link, one mesh per render colour, for the sim to draw."""
import struct

import numpy as np
import pytest

pytest.importorskip("build123d")

from cad import assembly, body, leg, sim_visuals  # noqa: E402
from cad import params as P  # noqa: E402
from cad.urdf import STL_FACES_MAX, stl_triangles  # noqa: E402
from hexapod.cad_visuals import LINKS, load_visuals  # noqa: E402
from hexapod.config import RobotConfig  # noqa: E402
from hexapod.model_builder import load_model  # noqa: E402


def _vertices(path) -> np.ndarray:
    """A binary STL's vertices, mm."""
    data = path.read_bytes()
    n = struct.unpack_from("<I", data, 80)[0]
    rows = np.frombuffer(data, dtype=np.dtype([("f", "<12f4"), ("a", "<u2")]), count=n, offset=84)
    return rows["f"][:, 3:].reshape(-1, 3)


@pytest.fixture(scope="module")
def groups():
    return sim_visuals.link_groups()


@pytest.fixture(scope="module")
def out(tmp_path_factory):
    d = tmp_path_factory.mktemp("sim_visuals")
    (d / "left_over.stl").write_bytes(b"\0" * 84)                     # from an older build: removed
    sim_visuals.write(d)
    return d


def test_every_link_and_solid(groups):
    assert tuple(groups) == LINKS
    count = {link: sum(len(solids) for _, solids in g) for link, g in groups.items()}
    assert count["base_link"] == len(body.body_solids())
    assert count["arm_base"] == len(assembly.arm_base_parts())
    for link in ("coxa", "femur", "tibia"):                          # the tibia with its foot cap
        assert count[link] == len(leg.link_solids()[link])


def test_one_group_per_render_colour(groups):
    for link, g in groups.items():
        colours = [rgba for rgba, _ in g]
        assert len(set(colours)) == len(colours), link
    assert {rgba for rgba, _ in groups["base_link"]} == {body.colour(k) for _, _, k in body.body_solids()}
    assert {rgba for rgba, _ in groups["femur"]} == {leg.colour(label) for label, _ in leg.link_solids()["femur"]}


def test_write_lists_every_mesh(out, groups):
    v = load_visuals(out)
    assert v is not None and not v.is_stale()
    for link in LINKS:
        assert [m.rgba for m in v.links[link]] == [rgba for rgba, _ in groups[link]]
        for m in v.links[link]:
            assert 0 < stl_triangles(m.path) <= STL_FACES_MAX
    assert not (out / "left_over.stl").exists()


def test_meshes_in_the_link_frames(out):
    """The tibia's lowest point is the foot cap's bottom, TIBIA_LEN down its axis (the sim's tibia frame); the femur
    reaches from its axis at 0 out past FEMUR_LEN, where the knee is."""
    v = load_visuals(out)
    tibia = np.vstack([_vertices(m.path) for m in v.links["tibia"]])
    assert tibia[:, 2].min() == pytest.approx(-P.TIBIA_LEN, abs=0.5)
    femur = np.vstack([_vertices(m.path) for m in v.links["femur"]])
    assert femur[:, 0].min() < 0 < P.FEMUR_LEN < femur[:, 0].max()


def test_the_sim_loads_them(out):
    model = load_model(RobotConfig(cad_visuals=load_visuals(out)))
    assert model.nmesh >= sum(len(m) for m in load_visuals(out).links.values())
