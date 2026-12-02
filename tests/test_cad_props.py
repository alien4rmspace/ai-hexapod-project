import json
import subprocess
import sys
from pathlib import Path

import pytest

from hexapod.cad_props import dump_mass_properties, load_mass_properties, params_sha256
from hexapod.config import RobotConfig
from hexapod.model_builder import load_model

REPO = Path(__file__).resolve().parents[1]


def _link(mass, com, inertia):
    return {"mass": mass, "com": list(com), "inertia": list(inertia)}


def _fake_props(tmp_path, sha=None) -> Path:
    torso, coxa, femur, tibia = 2.0, 0.10, 0.15, 0.06
    data = {
        "params_sha256": sha if sha is not None else params_sha256(),
        "total_mass": torso + 6 * (coxa + femur + tibia),
        "torso": _link(torso, (0.01, 0.0, 0.03), (0.01, 0.02, 0.025, 0.0, 0.0, 0.0)),
        "coxa": _link(coxa, (0.02, 0.0, 0.0), (1e-5, 2e-5, 2e-5, 0.0, 0.0, 0.0)),
        "femur": _link(femur, (0.03, 0.0, 0.001), (1e-5, 3e-5, 3e-5, 0.0, 0.0, 0.0)),
        "tibia": _link(tibia, (0.0, 0.0, -0.05), (2e-5, 2e-5, 1e-5, 0.0, 0.0, 0.0)),
        "torso_box": {"center": [0.0, 0.0, 0.0], "half_size": [0.1, 0.07, 0.02]},
    }
    path = tmp_path / "mass_properties.json"
    path.write_text(json.dumps(data))
    return path


def test_missing_file_gives_none(tmp_path):
    assert load_mass_properties(tmp_path / "nope.json") is None


def test_round_trip(tmp_path):
    p = load_mass_properties(_fake_props(tmp_path))
    dump_mass_properties(p, tmp_path / "b.json")
    assert load_mass_properties(tmp_path / "b.json") == p


def test_old_json_has_no_arm_base(tmp_path):
    """A JSON written before the arm base was exported loads with arm_base and its box None."""
    p = load_mass_properties(_fake_props(tmp_path))
    assert p.arm_base is None and p.arm_base_box_center is None and p.arm_base_box_half is None


def test_arm_base_round_trip(tmp_path):
    path = _fake_props(tmp_path)
    data = json.loads(path.read_text())
    data["arm_base"] = _link(0.2, (0.09, 0.0, 0.06), (1e-4, 1e-4, 5e-5, 0.0, 1e-6, 0.0))
    data["arm_base_box"] = {"center": [0.09, 0.0, 0.05], "half_size": [0.04, 0.026, 0.028]}
    path.write_text(json.dumps(data))
    p = load_mass_properties(path)
    assert p.arm_base.mass == 0.2 and p.arm_base.com == (0.09, 0.0, 0.06)
    assert p.arm_base_box_center == (0.09, 0.0, 0.05) and p.arm_base_box_half == (0.04, 0.026, 0.028)
    dump_mass_properties(p, tmp_path / "b.json")
    assert load_mass_properties(tmp_path / "b.json") == p
    assert json.loads((tmp_path / "b.json").read_text())["arm_base_box"] == data["arm_base_box"]


def test_hash_ignores_line_endings(tmp_path):
    (tmp_path / "a.py").write_bytes(b"X = 1\nY = 2\n")
    (tmp_path / "b.py").write_bytes(b"X = 1\r\nY = 2\r\n")
    assert params_sha256(tmp_path / "a.py") == params_sha256(tmp_path / "b.py")


def test_stale_when_hash_differs(tmp_path):
    assert load_mass_properties(_fake_props(tmp_path, sha="0" * 64)).is_stale()


def test_model_uses_cad_inertials(tmp_path):
    props = load_mass_properties(_fake_props(tmp_path))
    m = load_model(RobotConfig(mass_props=props, arm=False))
    assert m.body("torso").mass[0] == pytest.approx(props.torso.mass)
    assert m.body("LF_femur").ipos == pytest.approx(props.femur.com)
    assert m.body_mass.sum() == pytest.approx(props.total_mass)


def test_payload_counts_with_cad_inertials(tmp_path):
    props = load_mass_properties(_fake_props(tmp_path))
    m = load_model(RobotConfig(mass_props=props, payload_mass=0.5, arm=False))
    assert m.body_mass.sum() == pytest.approx(props.total_mass + 0.5)


def test_old_json_with_the_arm_estimates_its_base(tmp_path):
    """A JSON without arm_base (written before the arm): the arm base falls back to ARM_BASE_EST_G, model and config
    agreeing on the mass."""
    from cad import params as P
    cfg = RobotConfig(mass_props=load_mass_properties(_fake_props(tmp_path)))
    m = load_model(cfg)
    assert m.body("arm_base").mass[0] == pytest.approx(P.ARM_BASE_EST_G / 1000)
    assert m.body_mass.sum() == pytest.approx(cfg.mass_with_payload())
    assert cfg.mass_with_payload() == pytest.approx(cfg.mass_props.total_mass + cfg.arm_mass())


def test_stale_props_warn(tmp_path):
    props = load_mass_properties(_fake_props(tmp_path, sha="0" * 64))
    with pytest.warns(UserWarning, match="out of date"):
        load_model(RobotConfig(mass_props=props))


def test_stale_props_warn_when_writing_the_model(tmp_path):
    """build_model.py writes build_mjcf's XML without loading it: it warns all the same (Minor 10)."""
    from hexapod.config import GaitParams
    from hexapod.model_builder import build_mjcf
    props = load_mass_properties(_fake_props(tmp_path, sha="0" * 64))
    with pytest.warns(UserWarning, match="out of date"):
        build_mjcf(RobotConfig(mass_props=props), GaitParams())


def test_committed_props_are_fresh():
    props = load_mass_properties()
    if props is None:
        pytest.skip("CAD not built yet")
    assert not props.is_stale()


def test_sim_runs_without_build123d():
    code = ("import sys; sys.modules['build123d'] = None\n"
            "from hexapod.model_builder import load_model; load_model()")
    assert subprocess.run([sys.executable, "-c", code], cwd=REPO).returncode == 0
