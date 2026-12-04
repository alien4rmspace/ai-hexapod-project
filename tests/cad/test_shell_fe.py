"""Task 1: the shell finite-element solver against closed forms (beam theory, Bredt, a free plate's twist)."""
import numpy as np
import pytest

from cad import params as P
from cad import shell_fe

X, Y, Z = (1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0)
G = P.PETG_E / (2 * (1 + P.PETG_NU))            # MPa, PETG's shear modulus

# the cantilever strip: 120 x 12 x 4, cells 2 on a side, clamped at x 0, F down shared by the tip nodes
LENGTH, WIDTH, THICK, H, F = 120.0, 12.0, 4.0, 2.0, 10.0


def _strip(parts, ties=()):
    """The strip as grids (name, x0, length, cell side) end to end, the `ties` (a, b) applied; the first grid is
    clamped at x 0 and the last loaded at its tip. (solution, tip nodes, tie counts)."""
    model = shell_fe.ShellModel(P.PETG_E, P.PETG_NU)
    for name, x0, length, h in parts:
        cells = np.full((round(length / h), round(WIDTH / h)), THICK)
        model.add_grid(shell_fe.Grid(name, (x0, -WIDTH / 2, 0.0), X, Y, h, cells, None))
    tied = [model.tie(a, b) for a, b in ties]
    root = model.nodes(parts[0][0], lambda p: p[0] < 1e-9)
    tip = model.nodes(parts[-1][0], lambda p: p[0] > LENGTH - 1e-9)
    solution = model.solver({n: tuple(range(6)) for n in root}).solve(
        {n: (0.0, 0.0, -F / len(tip), 0.0, 0.0, 0.0) for n in tip})
    return solution, tip, tied


def _tip_deflection(solution, tip) -> float:
    return -float(np.mean([solution.u(n)[2] for n in tip]))


def test_skin_section_counts_only_the_skins():
    assert shell_fe.skin_section(2.0, 1.26) == pytest.approx((2.0, 2.0))
    m, b = shell_fe.skin_section(7.0, 1.26)
    assert m == pytest.approx(2.52) and b == pytest.approx((7.0**3 - 4.48**3) ** (1 / 3))
    assert shell_fe.skin_section(4.0, None) == (4.0, 4.0)


def test_cantilever_strip_matches_beam_theory():
    solution, tip, _ = _strip([("strip", 0.0, LENGTH, H)])
    beam = F * LENGTH**3 / (3 * P.PETG_E * WIDTH * THICK**3 / 12)
    assert _tip_deflection(solution, tip) == pytest.approx(beam, rel=0.10)


def test_cantilever_root_stress_matches_beam_theory():
    solution, _, _ = _strip([("strip", 0.0, LENGTH, H)])
    mpa, grid, point = solution.peak_stress_mpa()
    assert mpa == pytest.approx(6 * F * LENGTH / (WIDTH * THICK**2), rel=0.15)
    assert grid == "strip" and point[0] < H and abs(point[2]) == pytest.approx(THICK / 2)   # at the root, on a face


def test_closed_square_tube_twist_matches_bredt():
    # 300 long, 60 x 60 on the mid-line, t 2 all round (no warping): the webs tied to the flanges along their edges,
    # each end tied to a rigid body; one end held in all six dofs, a torque about x at the other
    length, side, t, h, torque = 300.0, 60.0, 2.0, 5.0, 1e4
    a = side / 2
    model = shell_fe.ShellModel(P.PETG_E, P.PETG_NU)
    cells = np.full((round(length / h), round(side / h)), t)
    walls = {"top": ((0.0, -a, a), Y), "bottom": ((0.0, -a, -a), Y), "left": ((0.0, a, -a), Z),
             "right": ((0.0, -a, -a), Z)}
    for name, (origin, v) in walls.items():
        model.add_grid(shell_fe.Grid(name, origin, X, v, h, cells, None))
    for web in ("left", "right"):
        for flange in ("top", "bottom"):
            assert model.tie(web, flange) == round(length / h) + 1     # the web's edge along that flange
    ends = []
    for x_end in (0.0, length):
        spots = [(g, tuple(model.position(n)), 0.1) for g in walls
                 for n in model.nodes(g, lambda p: abs(p[0] - x_end) < 1e-9)]
        ends.append(model.rigid(f"end {x_end:g}", (x_end, 0.0, 0.0), spots))
    solution = model.solver({ends[0]: tuple(range(6))}).solve({ends[1]: (0.0, 0.0, 0.0, torque, 0.0, 0.0)})
    bredt = torque * length * (4 * side / t) / (4 * (side * side) ** 2 * G)
    assert solution.u(ends[1])[3] == pytest.approx(bredt, rel=0.10)


def test_tie_joins_two_grids_like_one():
    # the strip split at x 60; the tip half's cells are 3 on a side, so its nodes at the joint fall between the root
    # half's as well as on them, and follow it by its shape functions
    whole = _tip_deflection(*_strip([("strip", 0.0, LENGTH, H)])[:2])
    solution, tip, tied = _strip([("root", 0.0, LENGTH / 2, H), ("tip", LENGTH / 2, LENGTH / 2, 3.0)],
                                 ties=[("tip", "root")])
    assert tied == [round(WIDTH / 3.0) + 1]
    assert _tip_deflection(solution, tip) == pytest.approx(whole, rel=0.02)


def test_tie_slack_reaches_a_cell_beside_the_node():
    # a plate's cells end at x 16 (its last column empty, as a lattice's edge cell reads when its centre is on the
    # part's edge); a wall standing on it at x 16.5 ties to the last material cells only with slack, one at x 18.5
    # (2.5 past them) not even then
    model = shell_fe.ShellModel(P.PETG_E, P.PETG_NU)
    cells = np.full((5, 5), 2.0)
    cells[4, :] = 0.0
    model.add_grid(shell_fe.Grid("plate", (0.0, 0.0, 0.0), X, Y, 4.0, cells, None))
    for name, x in (("near", 16.5), ("far", 18.5), ("near again", 16.5)):
        model.add_grid(shell_fe.Grid(name, (x, 0.0, 0.0), Y, Z, 4.0, np.full((5, 2), 2.0), None))
    assert model.tie("near", "plate") == 0
    assert model.tie("near again", "plate", slack=1.5) == 6           # its foot's nodes, y 0 .. 20
    assert model.tie("far", "plate", slack=1.5) == 0


def test_means_hold_without_reaction():
    # a free square plate: z held at two adjacent corners (x and y at the first, y at the second), the mean z of the
    # other two held at zero, equal and opposite z loads at those two
    side, t, h, f = 100.0, 2.0, 5.0, 1.0
    model = shell_fe.ShellModel(P.PETG_E, P.PETG_NU)
    model.add_grid(shell_fe.Grid("plate", (0.0, 0.0, 0.0), X, Y, h, np.full((20, 20), t), None))

    def corner(x, y):
        return model.nodes("plate", lambda p: abs(p[0] - x) < 1e-9 and abs(p[1] - y) < 1e-9)[0]

    a, b, c, d = corner(0, 0), corner(side, 0), corner(0, side), corner(side, side)
    solution = model.solver({a: (0, 1, 2), b: (1, 2)}, means=[((c, d), 2)]).solve(
        {c: (0.0, 0.0, f, 0.0, 0.0, 0.0), d: (0.0, 0.0, -f, 0.0, 0.0, 0.0)})
    r = solution.reactions()
    assert set(r) == {a, b, c, d}
    assert abs(sum(v[2] for v in r.values())) < 1e-6
    assert np.abs(r[c]).max() < 1e-6 and np.abs(r[d]).max() < 1e-6       # the mean carries no reaction
    assert r[a][2] == pytest.approx(-f) and r[b][2] == pytest.approx(f)  # the corners take the load's moment
    wc, wd = solution.u(c)[2], solution.u(d)[2]
    assert wc > 0 and wd == pytest.approx(-wc)                            # the plate twists
    assert wc - wd == pytest.approx(3 * f * side**2 / (G * t**3), rel=0.10)   # Kirchhoff's pure twist
    with pytest.raises(ValueError, match="free to move"):
        model.solver({a: (0, 1, 2), b: (1, 2)})                       # without the mean it turns about a-b
