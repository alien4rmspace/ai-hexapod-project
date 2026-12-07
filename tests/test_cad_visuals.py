"""The sim draws the CAD's own parts (cad/out/sim_visuals, written by cad.sim_visuals) in place of its primitives,
for looks only: the physics is the same with or without them."""

import struct
import subprocess
import sys
import warnings
from pathlib import Path

import mujoco
import numpy as np
import pytest

from hexapod.cad_props import params_sha256
from hexapod.cad_visuals import LINKS, MESH_SCALE, dump_visuals, load_visuals
from hexapod.config import LEG_NAMES, RobotConfig
from hexapod.model_builder import load_model

REPO = Path(__file__).resolve().parents[1]
# A closed tetrahedron, faces wound outward (mm).
_TET = np.array([(0, 0, 0), (10, 0, 0), (0, 10, 0), (0, 0, 10)], float)
_TET_FACES = ((0, 2, 1), (0, 1, 3), (0, 3, 2), (1, 2, 3))
_RGBA = (0.2, 0.4, 0.6, 1.0)


def _write_stl(path):
    with open(path, "wb") as f:
        f.write(b"\0" * 80 + struct.pack("<I", len(_TET_FACES)))
        for face in _TET_FACES:
            f.write(struct.pack("<12fH", 0, 0, 0, *_TET[list(face)].ravel(), 0))


def _fake_visuals(tmp_path, sha=None, per_link=2):
    links = {}
    for link in LINKS:
        links[link] = []
        for i in range(per_link):
            _write_stl(tmp_path / f"{link}_{i}.stl")
            links[link].append((f"{link}_{i}.stl", _RGBA))
    dump_visuals(tmp_path, links, sha if sha is not None else params_sha256())
    return tmp_path


def _geoms(model, prefix):
    names = [mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, g) or "" for g in range(model.ngeom)]
    return [g for g, n in enumerate(names) if n.startswith(prefix)]


def test_no_manifest_gives_none(tmp_path):
    assert load_visuals(tmp_path) is None


def test_round_trip(tmp_path):
    v = load_visuals(_fake_visuals(tmp_path))
    assert set(v.links) == set(LINKS)
    mesh = v.links["femur"][1]
    assert mesh.path == tmp_path / "femur_1.stl" and mesh.rgba == _RGBA
    assert not v.is_stale()


def test_a_missing_mesh_gives_none(tmp_path):
    _fake_visuals(tmp_path)
    (tmp_path / "tibia_0.stl").unlink()
    assert load_visuals(tmp_path) is None


def test_stale_when_params_changed(tmp_path):
    assert load_visuals(_fake_visuals(tmp_path, sha="0" * 64)).is_stale()


def test_mesh_scale_is_mm():
    assert MESH_SCALE == 0.001


def test_the_sim_never_imports_the_cad_kernel():
    """Reading the visuals and building the model stay clear of build123d, as cad_props does."""
    code = ("import sys; import hexapod.cad_visuals, hexapod.model_builder; "
            "assert 'build123d' not in sys.modules and 'OCP' not in sys.modules")
    assert subprocess.run([sys.executable, "-c", code], cwd=REPO).returncode == 0


def test_model_draws_the_cad_parts(tmp_path):
    model = load_model(RobotConfig(cad_visuals=load_visuals(_fake_visuals(tmp_path))))
    torso = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "torso")
    body = _geoms(model, "cad_base_link_")
    assert len(body) == 2 and all(model.geom_bodyid[g] == torso for g in body)
    assert len(_geoms(model, "cad_arm_base_")) == 2                        # the arm is on by default
    for leg in LEG_NAMES:
        for link in ("coxa", "femur", "tibia"):
            gs = _geoms(model, f"{leg}_cad_{link}_")
            want = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, f"{leg}_{link}")
            assert len(gs) == 2 and all(model.geom_bodyid[g] == want for g in gs)
    cad = _geoms(model, "cad_") + [g for leg in LEG_NAMES for g in _geoms(model, f"{leg}_cad_")]
    assert all(model.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH for g in cad)
    assert all(model.geom_group[g] == 2 and model.geom_contype[g] == 0 and model.geom_conaffinity[g] == 0
               for g in cad)
    assert np.allclose(model.geom_rgba[cad], _RGBA)


def test_model_hides_the_primitives_it_draws_over(tmp_path):
    model = load_model(RobotConfig(cad_visuals=load_visuals(_fake_visuals(tmp_path))))
    name = lambda n: mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, n)   # noqa: E731
    hidden = [name("torso"), name("arm_base")] + [name(f"{leg}_foot") for leg in LEG_NAMES] \
        + [name(f"{leg}_coxa_servo") for leg in LEG_NAMES]
    for leg in LEG_NAMES:                                                  # the legs' capsules and servo boxes
        for link in ("coxa", "femur", "tibia"):
            b = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, f"{leg}_{link}")
            hidden += [g for g in range(model.ngeom) if model.geom_bodyid[g] == b
                       and model.geom_type[g] != mujoco.mjtGeom.mjGEOM_MESH]
    assert all(model.geom_group[g] == 3 for g in hidden)                  # MuJoCo draws groups 0-2 by default


def test_no_arm_leaves_out_the_arm_base(tmp_path):
    model = load_model(RobotConfig(arm=False, cad_visuals=load_visuals(_fake_visuals(tmp_path))))
    assert _geoms(model, "cad_arm_base_") == [] and len(_geoms(model, "cad_base_link_")) == 2


def test_without_visuals_the_primitives_show():
    model = load_model(RobotConfig(cad_visuals=None))
    assert _geoms(model, "cad_") == []
    torso = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "torso")
    assert model.geom_group[torso] == 0


def test_stale_visuals_are_left_out_with_a_warning(tmp_path):
    cfg = RobotConfig(cad_visuals=load_visuals(_fake_visuals(tmp_path, sha="0" * 64)))
    with pytest.warns(UserWarning, match="python -m cad.build"):
        model = load_model(cfg)
    assert _geoms(model, "cad_") == []


def _rollout(model, steps=600):
    data = mujoco.MjData(model)
    mujoco.mj_resetDataKeyframe(model, data, 0)
    base = data.ctrl.copy()
    for k in range(steps):
        data.ctrl[:] = base + 0.2 * np.sin(0.02 * k + np.arange(model.nu))
        mujoco.mj_step(model, data)
    return data.qpos.copy(), data.ncon


@pytest.mark.parametrize("estimate", [False, True], ids=["cad_masses", "estimated_masses"])
def test_looks_only_the_physics_is_unchanged(tmp_path, estimate):
    kw = {"mass_props": None} if estimate else {}
    bare = load_model(RobotConfig(cad_visuals=None, **kw))
    drawn = load_model(RobotConfig(cad_visuals=load_visuals(_fake_visuals(tmp_path)), **kw))
    for field in ("body_mass", "body_inertia", "body_ipos", "body_iquat", "dof_armature", "dof_damping"):
        assert np.array_equal(getattr(bare, field), getattr(drawn, field)), field
    q_bare, n_bare = _rollout(bare)
    q_drawn, n_drawn = _rollout(drawn)
    assert n_bare > 0 and n_bare == n_drawn                               # the feet touch the floor in both
    assert np.array_equal(q_bare, q_drawn)


def test_default_config_uses_the_exported_visuals_when_present():
    v = load_visuals()
    if v is None or v.is_stale():
        pytest.skip("no current cad/out/sim_visuals: python -m cad.build (or python -m cad.sim_visuals)")
    with warnings.catch_warnings():
        warnings.simplefilter("error")
        model = load_model()
    assert len(_geoms(model, "cad_base_link_")) == len(v.links["base_link"])
