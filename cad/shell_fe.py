"""A flat-shell finite-element solver (Task 1 of the closed-box body). numpy and scipy only: no CAD.

A model is made of flat, regular grids of square cells (`Grid`); each cell with material is one 4-node flat-shell
element. A node has six dofs, all in the global frame: three translations (mm), then three rotations (rad) about x, y
and z. Each element, in its grid's frame (u, v and the normal n = u x v), is
- membrane: the bilinear plane-stress quad, 2 x 2 Gauss points, at the cell's membrane thickness;
- drilling: a flat shell leaves the rotation about n free, so a weak penalty (DRILL_SHARE of the shear modulus) ties
  each node's to the element's in-plane rotation at its centre, (dv/du - du/dv) / 2: a rigid turn costs nothing;
- bending and transverse shear: MITC4 (Bathe and Dvorkin 1985), the transverse shear strains taken at the edges'
  midpoints so the element doesn't lock when thin. Bending is at the cell's bending thickness; the transverse shear
  counts its membrane thickness (the skins: the infill's shear stiffness is unknown, and small).
A printed plate counts its skins only (`skin_section`): its infill carries nothing.

Joints (`ShellModel.tie`, `ShellModel.rigid`) are applied by elimination: a joined node's dofs are a fixed
combination of other nodes' dofs, so they add no stiffness of their own and no conditioning trouble. The supports
(`ShellModel.solver`'s `held` and `means`) are eliminated too; a node held or in a mean must be unjoined. The solver
factorizes once (scipy's splu) and solves any number of load cases; it refuses supports that leave a mechanism.

Stress (`Solution.peak_stress_mpa`): at each element's 2 x 2 Gauss points, on both skin faces (+-t/2 along the
normal, t the cell's thickness), sigma = E/(1 - nu^2) [plane stress] (membrane strain + z curvature), von Mises.

Units: mm, N, MPa (N/mm^2) and rad; loads in N and N mm.
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Callable, Mapping, NamedTuple, Sequence

import numpy as np
import scipy.sparse as sp
from scipy.sparse.linalg import splu

SHEAR_CORRECTION = 5.0 / 6.0   # Reissner-Mindlin transverse shear correction factor (not a part dimension)
DRILL_SHARE = 1e-3             # the drilling penalty's modulus as a share of the shear modulus (not a part dimension)
MAX_RATIO = 1e7                # a dof whose stiffness is this many times its factor's pivot moves freely: the supports
                               # leave a mechanism (Nastran's MAXRATIO default) (not a part dimension)
_CORNERS = np.array([[-1.0, -1.0], [1.0, -1.0], [1.0, 1.0], [-1.0, 1.0]])   # an element's nodes, natural coords
_GAUSS = [(a / math.sqrt(3.0), b / math.sqrt(3.0)) for a, b in _CORNERS]    # 2 x 2 points, weight 1 each
_ON_CELL = 1e-12               # a shape function weight below this is no tie (not a part dimension)


def skin_section(t: float, skin: float | None) -> tuple[float, float]:
    """(membrane, bending) equivalent thicknesses, mm, of a plate t thick whose two skins, each `skin` thick, carry
    load and whose infill carries none: the skins' total, min(t, 2 skin), and the thickness of the solid plate with
    the skins' second moment, (t^3 - (t - 2 skin)^3)^(1/3). None: solid, (t, t)."""
    if skin is None:
        return (t, t)
    return (min(t, 2 * skin), (t**3 - max(0.0, t - 2 * skin) ** 3) ** (1 / 3))


@dataclass(frozen=True)
class Grid:
    """A flat, regular grid of square cells h on a side, t.shape cells along u and v from `origin`. t[i, j] is the
    cell's thickness, mm (0: no material), its skins `skin` thick (None: solid; `skin_section`). u and v are unit
    vectors, square to each other, with u x v the shell's normal."""
    name: str
    origin: tuple[float, float, float]
    u: tuple[float, float, float]
    v: tuple[float, float, float]
    h: float
    t: np.ndarray
    skin: float | None


# --- the element, in its grid's frame: per node u, v, w (along the normal), then the rotations about u, v, n ---

def _shape(xi: float, eta: float, h: float) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """The bilinear shape functions at natural coords (xi, eta) of a square cell h on a side, and their d/du, d/dv."""
    a, b = _CORNERS[:, 0], _CORNERS[:, 1]
    return ((1 + a * xi) * (1 + b * eta) / 4, a * (1 + b * eta) / (2 * h), b * (1 + a * xi) / (2 * h))


def _b_membrane(xi: float, eta: float, h: float) -> np.ndarray:
    """(3, 24): the strains eps_uu, eps_vv, gamma_uv from the element's local dofs."""
    _, du, dv = _shape(xi, eta, h)
    b = np.zeros((3, 24))
    b[0, 0::6], b[1, 1::6], b[2, 0::6], b[2, 1::6] = du, dv, dv, du
    return b


def _b_bending(xi: float, eta: float, h: float) -> np.ndarray:
    """(3, 24): the curvatures; the in-plane displacement at z along the normal is z (rot_v, -rot_u)."""
    _, du, dv = _shape(xi, eta, h)
    b = np.zeros((3, 24))
    b[0, 4::6], b[1, 3::6], b[2, 4::6], b[2, 3::6] = du, -dv, dv, -du
    return b


def _b_shear_plain(xi: float, eta: float, h: float) -> np.ndarray:
    """(2, 24): gamma_uz = dw/du + rot_v and gamma_vz = dw/dv - rot_u, straight from the shape functions."""
    n, du, dv = _shape(xi, eta, h)
    b = np.zeros((2, 24))
    b[0, 2::6], b[0, 4::6], b[1, 2::6], b[1, 3::6] = du, n, dv, -n
    return b


def _b_shear(xi: float, eta: float, h: float) -> np.ndarray:
    """(2, 24), MITC4: gamma_uz from the edges v = const at their midpoints, linear in v between them; gamma_vz from
    the edges u = const, linear in u (for a square cell the covariant strains are the Cartesian ones)."""
    return np.vstack([(1 - eta) / 2 * _b_shear_plain(0, -1, h)[0] + (1 + eta) / 2 * _b_shear_plain(0, 1, h)[0],
                      (1 - xi) / 2 * _b_shear_plain(-1, 0, h)[1] + (1 + xi) / 2 * _b_shear_plain(1, 0, h)[1]])


def _plane_stress(nu: float) -> np.ndarray:
    """The plane-stress matrix over E (engineering shear strain)."""
    return np.array([[1, nu, 0], [nu, 1, 0], [0, 0, (1 - nu) / 2]]) / (1 - nu * nu)


def _element_parts(h: float, nu: float) -> np.ndarray:
    """(4, 24, 24) local stiffness of a square cell h on a side per unit of: E tm (membrane), E tb^3 / 12 (bending),
    G tm (transverse shear, SHEAR_CORRECTION included) and G tm (drilling, DRILL_SHARE included)."""
    q, area = _plane_stress(nu), h * h / 4                         # area: the Gauss points' Jacobian
    membrane = sum(_b_membrane(*g, h).T @ q @ _b_membrane(*g, h) for g in _GAUSS) * area
    bending = sum(_b_bending(*g, h).T @ q @ _b_bending(*g, h) for g in _GAUSS) * area
    shear = sum(_b_shear(*g, h).T @ _b_shear(*g, h) for g in _GAUSS) * area * SHEAR_CORRECTION
    _, du, dv = _shape(0.0, 0.0, h)
    turn = np.zeros(24)                                            # the in-plane rotation at the centre
    turn[1::6], turn[0::6] = du / 2, -dv / 2
    drilling = np.zeros((24, 24))
    for k in range(4):
        g = -turn.copy()
        g[6 * k + 5] += 1.0
        drilling += np.outer(g, g) * area * DRILL_SHARE           # each node stands for a quarter of the cell
    return np.stack([membrane, bending, shear, drilling])


def _skew(d: np.ndarray) -> np.ndarray:
    """[d]x: _skew(d) @ w == d x w."""
    return np.array([[0, -d[2], d[1]], [d[2], 0, -d[0]], [-d[1], d[0], 0]])


class _Mesh(NamedTuple):
    grid: Grid
    frame: np.ndarray      # (3, 3), rows u, v, n
    ids: np.ndarray        # (nu + 1, nv + 1) node ids, -1 where no cell has material
    cells: np.ndarray      # (n, 2) the material cells' (i, j)
    elements: np.ndarray   # (n, 4) their nodes, counter-clockwise about n from (i, j)
    t: np.ndarray          # (n,) their thickness, mm
    tm: np.ndarray         # (n,) membrane thickness, mm
    tb: np.ndarray         # (n,) bending thickness, mm

    def cell_at(self, s: float, r: float, eps: float) -> tuple[int, int] | None:
        """A material cell holding the point s, r cells along u, v from the origin (eps cells of slack), or None."""
        nu, nv = self.grid.t.shape
        near = lambda x, n: sorted({min(max(math.floor(x + e), 0), n - 1) for e in (-eps, eps)})
        for i in near(s, nu):
            for j in near(r, nv):
                if self.grid.t[i, j] > 0 and i - eps <= s <= i + 1 + eps and j - eps <= r <= j + 1 + eps:
                    return i, j
        return None


class ShellModel:
    """Grids of flat-shell elements, the joints between them and rigid bodies, in one material (E in MPa, nu)."""

    def __init__(self, e_mpa: float, nu: float):
        self.e, self.nu = e_mpa, nu
        self.g = e_mpa / (2 * (1 + nu))
        self._xyz = np.zeros((0, 3))
        self._meshes: dict[str, _Mesh] = {}
        self._follows: dict[int, list[tuple[int, np.ndarray]]] = {}   # joined node -> [(node, 6 x 6 weight)]
        self._rigid: dict[str, int] = {}
        self._system: _System | None = None                           # the cached assembly, see _assembled

    def _add_nodes(self, xyz: np.ndarray) -> np.ndarray:
        first = len(self._xyz)
        self._xyz = np.vstack([self._xyz, xyz])
        self._system = None
        return np.arange(first, len(self._xyz))

    def add_grid(self, grid: Grid) -> None:
        """Add the grid's nodes (those on a material cell's corner) and one element per material cell."""
        frame = np.array([grid.u, grid.v, np.cross(grid.u, grid.v)], dtype=float)
        if grid.name in self._meshes:
            raise ValueError(f"a grid is already named {grid.name!r}")
        if not np.allclose(frame @ frame.T, np.eye(3), atol=1e-9):
            raise ValueError(f"grid {grid.name!r}: u and v must be unit vectors square to each other")
        t = np.asarray(grid.t, dtype=float)
        if t.ndim != 2 or grid.h <= 0 or (t < 0).any():
            raise ValueError(f"grid {grid.name!r}: t must be a 2D array of thicknesses >= 0 and h > 0")
        solid = t > 0
        used = np.zeros((t.shape[0] + 1, t.shape[1] + 1), dtype=bool)
        for di in (0, 1):
            for dj in (0, 1):
                used[di:di + solid.shape[0], dj:dj + solid.shape[1]] |= solid
        ids = np.full(used.shape, -1)
        ij = np.argwhere(used)
        ids[used] = self._add_nodes(np.asarray(grid.origin, dtype=float) + grid.h * ij @ frame[:2])
        cells = np.argwhere(solid)
        i, j = cells[:, 0], cells[:, 1]
        elements = np.stack([ids[i, j], ids[i + 1, j], ids[i + 1, j + 1], ids[i, j + 1]], axis=1)
        tm, tb = np.array([skin_section(x, grid.skin) for x in t[solid]]).reshape(-1, 2).T
        self._meshes[grid.name] = _Mesh(grid, frame, ids, cells, elements, t[solid], tm, tb)

    def tie(self, a: str, b: str, tol: float = 1e-6, slack: float = 0.0) -> int:
        """Every unjoined node of grid a lying in grid b's plane (within tol, mm) over one of b's material cells
        follows b by that cell's shape functions, in all six dofs. A node over none ties to a material cell within
        slack (mm, in b's plane) of it instead, following that cell's nearer edge (a wall whose foot covers material
        the lattice's cells don't reach). A node already joined (tied, or in a rigid body) keeps its joint. Returns
        how many nodes were tied."""
        if a == b:
            raise ValueError(f"grid {a!r} can't be tied to itself")
        ma, mb = self._meshes[a], self._meshes[b]
        nodes = ma.ids[ma.ids >= 0]
        rel = self._xyz[nodes] - np.asarray(mb.grid.origin, dtype=float)
        s, r = (rel @ mb.frame[:2].T / mb.grid.h).T                     # in b's cells along u and v
        eps, (nu, nv) = tol / mb.grid.h, mb.grid.t.shape
        on = ((np.abs(rel @ mb.frame[2]) <= tol) & (s >= -eps) & (s <= nu + eps) & (r >= -eps) & (r <= nv + eps))
        tied = 0
        for node, si, ri in zip(nodes[on], s[on], r[on]):
            cell = None if node in self._follows else mb.cell_at(si, ri, eps)
            if cell is None and slack > 0 and node not in self._follows:
                cell = mb.cell_at(si, ri, max(eps, slack / mb.grid.h))
            if cell is None:
                continue
            i, j = cell
            x, y = min(max(si - i, 0.0), 1.0), min(max(ri - j, 0.0), 1.0)
            weights = ((1 - x) * (1 - y), x * (1 - y), x * y, (1 - x) * y)
            corners = (mb.ids[i, j], mb.ids[i + 1, j], mb.ids[i + 1, j + 1], mb.ids[i, j + 1])
            self._follows[int(node)] = [(int(c), w * np.eye(6)) for c, w in zip(corners, weights) if w > _ON_CELL]
            tied += 1
        self._system = None
        return tied

    def rigid(self, name: str, master: tuple[float, float, float],
              spots: Sequence[tuple[str, tuple[float, float, float], float]]) -> int:
        """A rigid body: every unjoined node of grid g within r (mm) of point p, for each (g, p, r) in spots,
        follows a new master node at `master` (its translation plus its rotation x the lever, and its rotation). A
        node already joined (tied, or in another rigid body) keeps its joint. Returns the master's node id."""
        if name in self._rigid:
            raise ValueError(f"a rigid body is already named {name!r}")
        slaves: set[int] = set()
        for g, p, r in spots:
            nodes = self._meshes[g].ids[self._meshes[g].ids >= 0]
            near = nodes[np.linalg.norm(self._xyz[nodes] - np.asarray(p, dtype=float), axis=1) <= r]
            slaves.update(int(n) for n in near if n not in self._follows)
        if not slaves:
            raise ValueError(f"rigid body {name!r} joins no unjoined node")
        m = int(self._add_nodes(np.asarray(master, dtype=float).reshape(1, 3))[0])
        for n in slaves:
            block = np.eye(6)
            block[:3, 3:] = -_skew(self._xyz[n] - self._xyz[m])           # u + rot x d == u - [d]x rot
            self._follows[n] = [(m, block)]
        self._rigid[name] = m
        self._system = None
        return m

    def nodes(self, grid: str, where: Callable[[np.ndarray], bool]) -> list[int]:
        """The grid's nodes whose position (mm) satisfies `where`, in id order."""
        ids = np.sort(self._meshes[grid].ids[self._meshes[grid].ids >= 0])
        return [int(n) for n in ids if where(self._xyz[n].copy())]

    def position(self, node: int) -> np.ndarray:
        """The node's position, mm."""
        return self._xyz[node].copy()

    # --- assembly ---

    def _stiffness(self) -> sp.csr_matrix:
        """The stiffness over every node's six dofs, before any joint or support."""
        rows, cols, data = [], [], []
        for mesh in self._meshes.values():
            turn = np.kron(np.eye(8), mesh.frame)                      # global dofs -> the grid's local dofs
            parts = np.einsum("ji,pjk,kl->pil", turn, _element_parts(mesh.grid.h, self.nu), turn).reshape(4, -1)
            scale = np.stack([self.e * mesh.tm, self.e * mesh.tb**3 / 12, self.g * mesh.tm, self.g * mesh.tm], 1)
            dofs = (6 * mesh.elements[:, :, None] + np.arange(6)).reshape(-1, 24)
            rows.append(np.repeat(dofs, 24, axis=1).ravel())
            cols.append(np.tile(dofs, (1, 24)).ravel())
            data.append((scale @ parts).ravel())
        n = 6 * len(self._xyz)
        cat = lambda x: np.concatenate(x) if x else np.zeros(0)
        return sp.csr_matrix((cat(data), (cat(rows).astype(int), cat(cols).astype(int))), shape=(n, n))

    def _resolve(self, node: int, seen: frozenset = frozenset()) -> dict[int, np.ndarray]:
        """The node's dofs as {unjoined node: 6 x 6 weight}, following joints through joined nodes."""
        if node not in self._follows:
            return {node: np.eye(6)}
        if node in seen:
            raise ValueError(f"node {node}'s joints loop back to it")
        out: dict[int, np.ndarray] = {}
        for m, block in self._follows[node]:
            for k, w in self._resolve(m, seen | {node}).items():
                out[k] = out.get(k, 0) + block @ w
        return out

    def _assembled(self) -> _System:
        """The joints eliminated (cached until the model changes)."""
        if self._system is None:
            n = len(self._xyz)
            own = np.array([i for i in range(n) if i not in self._follows], dtype=int)
            index = np.full(n, -1)
            index[own] = np.arange(len(own))
            six = np.arange(6)
            rows, cols = [(6 * own[:, None] + six).ravel()], [(6 * index[own][:, None] + six).ravel()]
            vals = [np.ones(6 * len(own))]
            for node in self._follows:
                for m, w in self._resolve(node).items():
                    a, b = np.nonzero(w)
                    rows.append(6 * node + a)
                    cols.append(6 * index[m] + b)
                    vals.append(w[a, b])
            t = sp.csr_matrix((np.concatenate(vals), (np.concatenate(rows), np.concatenate(cols))),
                              shape=(6 * n, 6 * len(own)))
            self._system = _System(t, (t.T @ self._stiffness() @ t).tocsr(), index)
        return self._system

    def solver(self, held: Mapping[int, tuple[int, ...]], means: Sequence[tuple[Sequence[int], int]] = ()) -> Solver:
        """Factorize the model under its supports: held[node] are the dofs (0-2 translations, 3-5 rotations) fixed
        at zero; each (nodes, dof) in means holds that dof's mean over the nodes at zero, which takes no reaction
        under a balanced load. Every node held or in a mean must be unjoined (neither tied nor in a rigid body's
        spots; a rigid body's master is unjoined). ValueError if the supports leave the model free to move."""
        system = self._assembled()

        def dof(node: int, d: int) -> int:
            if not 0 <= node < len(system.index) or system.index[node] < 0 or d not in range(6):
                raise ValueError(f"node {node} dof {d}: supports go on an unjoined node's dofs 0-5")
            return 6 * int(system.index[node]) + d

        pairs = [(n, d) for n, ds in held.items() for d in ds]
        fixed = [dof(n, d) for n, d in pairs]
        groups = [[dof(n, d) for n in nodes] for nodes, d in means]
        every = fixed + [j for g in groups for j in g]
        if len(set(every)) != len(every) or not all(groups):
            raise ValueError("a dof is held, or in a mean, more than once; or a mean has no nodes")
        # q = S p, p the dofs left free: the held dofs drop out, and each mean's first dof is minus its others' sum
        keep = np.ones(system.k.shape[0], dtype=bool)
        keep[fixed + [g[0] for g in groups]] = False
        col = np.cumsum(keep) - 1
        rows, cols, vals = list(np.flatnonzero(keep)), list(col[keep]), [1.0] * int(keep.sum())
        for g in groups:
            rows += [g[0]] * (len(g) - 1)
            cols += [int(col[j]) for j in g[1:]]
            vals += [-1.0] * (len(g) - 1)
        s = sp.csr_matrix((vals, (rows, cols)), shape=(system.k.shape[0], int(keep.sum())))
        constrained: dict[int, np.ndarray] = {}
        for n, d in pairs + [(n, d) for nodes, d in means for n in nodes]:
            constrained.setdefault(int(n), np.zeros(6, dtype=bool))[d] = True
        return Solver(self, system, s, constrained)


class _System(NamedTuple):
    t: sp.csr_matrix       # every node's dofs = t @ q, q the unjoined nodes' dofs
    k: sp.csr_matrix       # the stiffness over q: t' K t, K the elements' over every node's dofs
    index: np.ndarray      # each node's place among the unjoined nodes, -1 if joined


class Solver:
    """A model factorized under its supports (`ShellModel.solver`)."""

    def __init__(self, model: ShellModel, system: _System, s: sp.csr_matrix, constrained: dict[int, np.ndarray]):
        self._model, self._system, self._s, self._constrained = model, system, s, constrained
        self._meshes = list(model._meshes.values())
        reduced = (s.T @ system.k @ s).tocsc()    # symmetric positive definite: no pivoting, a symmetric ordering
        self._lu = splu(reduced, permc_spec="MMD_AT_PLUS_A", diag_pivot_thresh=0.0, options={"SymmetricMode": True})
        diagonal = np.asarray(reduced[np.argsort(self._lu.perm_r), np.argsort(self._lu.perm_c)]).ravel()
        if (np.abs(diagonal) > MAX_RATIO * np.abs(self._lu.U.diagonal())).any():
            raise ValueError("the supports leave the model free to move: hold more dofs")

    def solve(self, loads: Mapping[int, Sequence[float]]) -> Solution:
        """Displacements under `loads`: a 6-vector per node, forces (N) then moments (N mm), global axes."""
        t, k, index = self._system
        f = np.zeros(t.shape[0])
        for node, load in loads.items():
            if len(load) != 6:
                raise ValueError(f"node {node}'s load must be a 6-vector")
            f[6 * node:6 * node + 6] += load
        fq = t.T @ f
        q = self._s @ self._lu.solve(self._s.T @ fq)
        r = k @ q - fq                                                  # the supports' forces, on q
        reactions = {n: np.where(mask, r[6 * index[n]:6 * index[n] + 6], 0.0) for n, mask in self._constrained.items()}
        return Solution(self._model, self._meshes, t @ q, reactions)


class Solution:
    """One load case's displacements, reactions and skin stresses."""

    def __init__(self, model: ShellModel, meshes: list[_Mesh], u: np.ndarray, reactions: dict[int, np.ndarray]):
        self._model, self._meshes, self._u, self._reactions = model, meshes, u, reactions

    def u(self, node: int) -> np.ndarray:
        """The node's displacement, shape (6,): translations (mm), then rotations (rad), global axes."""
        return self._u[6 * node:6 * node + 6].copy()

    def reactions(self) -> dict[int, np.ndarray]:
        """The supports' force on each node held or in a mean, a 6-vector (N, then N mm), zero in its unheld dofs.
        A mean's share is the same at each of its nodes, and zero under a balanced load."""
        return {n: r.copy() for n, r in self._reactions.items()}

    def peak_stress_mpa(self) -> tuple[float, str, np.ndarray]:
        """The largest von Mises stress (MPa) at a skin face, over every element's 2 x 2 Gauss points and both its
        faces; its grid's name and the point (mm, on the face)."""
        q = self._model.e * _plane_stress(self._model.nu)
        best = (-1.0, "", np.zeros(3))
        for mesh in self._meshes:
            if not len(mesh.elements):
                continue
            h, t = mesh.grid.h, mesh.t
            local = (self._u.reshape(-1, 2, 3)[mesh.elements] @ mesh.frame.T).reshape(-1, 24)
            for xi, eta in _GAUSS:
                membrane, curvature = local @ _b_membrane(xi, eta, h).T, local @ _b_bending(xi, eta, h).T
                for side in (1.0, -1.0):
                    sx, sy, sxy = ((membrane + side * t[:, None] / 2 * curvature) @ q.T).T
                    vm = np.sqrt(sx * sx - sx * sy + sy * sy + 3 * sxy * sxy)
                    k = int(np.argmax(vm))
                    if vm[k] > best[0]:
                        i, j = mesh.cells[k]
                        point = (np.asarray(mesh.grid.origin, dtype=float)
                                 + h * ((i + (1 + xi) / 2) * mesh.frame[0] + (j + (1 + eta) / 2) * mesh.frame[1])
                                 + side * t[k] / 2 * mesh.frame[2])
                        best = (float(vm[k]), mesh.grid.name, point)
        return best
