"""cad.mesh_geom's own helpers, checked on their own (its mesh_distance is tested in test_arm.py)."""
import numpy as np
from pytest import approx

from cad import mesh_geom
from hexapod.arm import _quat_matrix


def test_quat_of_known_turns():
    """mesh_geom._quat: a rotation matrix as MuJoCo's quaternion, w >= 0 (and where w is 0, its first non-zero part
    positive): known turns, half turns about each axis (each of its four branches), and seeded random turns back
    through hexapod.arm's matrix."""
    c = np.cos(np.pi / 4)
    assert mesh_geom._quat(np.eye(3)) == approx((1.0, 0.0, 0.0, 0.0))
    assert mesh_geom._quat(np.diag([1.0, -1.0, -1.0])) == approx((0.0, 1.0, 0.0, 0.0))     # half turn about x
    assert mesh_geom._quat(np.diag([-1.0, 1.0, -1.0])) == approx((0.0, 0.0, 1.0, 0.0))     # about y (or -y)
    assert mesh_geom._quat(np.diag([-1.0, -1.0, 1.0])) == approx((0.0, 0.0, 0.0, 1.0))     # about z
    assert mesh_geom._quat(np.array([[0.0, -1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]])) == approx((c, 0, 0, c))
    rng = np.random.default_rng(3)
    turns = [_quat_matrix(q) for q in rng.normal(size=(20, 4))]
    turns += [_quat_matrix((np.cos(1.48), *(np.sin(1.48) * np.eye(3)[i]))) for i in range(3)]   # 170 deg turns
    for r in turns:
        q = mesh_geom._quat(r)
        assert q[0] >= 0 and np.linalg.norm(q) == approx(1.0) and _quat_matrix(q) == approx(r, abs=1e-12)
