"""Torsion of a printed link's section: the Prandtl stress function solved on a raster of the section, plus the
closed-form helpers (plate couple, Bredt, lattice face) the leg's stiffness chain uses.

Infill and holes are modelled as near-void (shear modulus G_VOID times the skin's), so psi stays flat across a closed
cell and a closed tube acts as closed (Bredt), while an open channel stays soft."""
from __future__ import annotations

from typing import NamedTuple

import numpy as np
from build123d import Face, Plane, Shape, Vector
from scipy import ndimage, sparse
from scipy.sparse.linalg import spsolve

from cad import params as P
from cad.stiffness import _section_faces

# Numerical settings, not part dimensions, so they live here and not in params.py.
RES = 0.2          # mm, raster cell
G_VOID = 1e-4      # the near-void material's shear modulus, a fraction of the skin's
_TESS_TOL = 0.01   # mm, tessellation tolerance of the section faces
_TESS_ANG = 0.1    # rad
MIN_AREA = 4.0     # mm^2, a section smaller than this is a grazing cut, not a link section (about the 2.1 mm skin squared)
_PEAK_PCT = 99     # percentile of |grad psi| taken as the peak, leaving out re-entrant corner singularities


class Raster(NamedTuple):
    mask: np.ndarray   # bool, u by v: the cells whose centres lie in material
    u: np.ndarray      # mm, cell centres along plane.x_dir
    v: np.ndarray      # mm, cell centres along plane.y_dir
    res: float         # mm, the cell size


def raster(solid: Shape, plane: Plane, res: float = RES) -> Raster:
    """The solid's section by the plane as a grid of cells, padded one cell all round. Raises ValueError when the
    plane cuts no material."""
    tris = []
    for f in _section_faces(solid, plane):
        verts, tri = Face(f).tessellate(_TESS_TOL, _TESS_ANG)
        loc = np.array([tuple(plane.to_local_coords(Vector(v)))[:2] for v in verts])
        tris.extend(loc[list(t)] for t in tri)
    if not tris:
        raise ValueError(f"no material in the section at {tuple(plane.origin)}")
    lo, hi = np.min([t.min(axis=0) for t in tris], axis=0), np.max([t.max(axis=0) for t in tris], axis=0)
    n = np.ceil((hi - lo) / res).astype(int) + 2
    u, v = (lo[k] - res / 2 + res * np.arange(n[k]) for k in (0, 1))   # cell 0 is the pad; cell centres
    mask = np.zeros(n, bool)
    for a, b, c in tris:
        i0, i1 = np.searchsorted(u, [min(a[0], b[0], c[0]), max(a[0], b[0], c[0])])
        j0, j1 = np.searchsorted(v, [min(a[1], b[1], c[1]), max(a[1], b[1], c[1])])
        uu, vv = np.meshgrid(u[i0:i1], v[j0:j1], indexing="ij")
        d = (b[1] - c[1]) * (a[0] - c[0]) + (c[0] - b[0]) * (a[1] - c[1])
        if abs(d) < 1e-12:
            continue
        l1 = ((b[1] - c[1]) * (uu - c[0]) + (c[0] - b[0]) * (vv - c[1])) / d
        l2 = ((c[1] - a[1]) * (uu - c[0]) + (a[0] - c[0]) * (vv - c[1])) / d
        mask[i0:i1, j0:j1] |= (l1 >= 0) & (l2 >= 0) & (1 - l1 - l2 >= 0)
    if mask.sum() * res * res < MIN_AREA:
        raise ValueError(f"the section at {tuple(plane.origin)} has under {MIN_AREA} mm^2 of material: a sliver")
    return Raster(mask, u, v, res)


def skin(r: Raster, t: float) -> np.ndarray:
    """The material cells within t + res/2 of the outline."""
    return r.mask & (ndimage.distance_transform_edt(r.mask) * r.res <= t + r.res / 2)


def prandtl(skin_mask: np.ndarray, res: float) -> tuple[float, float]:
    """(J in mm^4, peak shear stress per N.mm of torque in 1/mm^3) of the skin cells, every other cell near-void.
    Solves -div(beta grad psi) = 2 with psi = 0 on a ghost border one cell out. Raises ValueError for a mask with
    no skin cell."""
    skin_mask = np.asarray(skin_mask, bool)
    if not skin_mask.any():
        raise ValueError("no skin cell to carry torsion")
    beta = np.where(skin_mask, 1.0, 1.0 / G_VOID)
    nu, nv = beta.shape
    idx = np.arange(nu * nv).reshape(nu, nv)
    hm = lambda p, q: 2 * p * q / (p + q)                                  # harmonic mean on a face
    bu, bv = hm(beta[:-1], beta[1:]), hm(beta[:, :-1], beta[:, 1:])        # faces along u, along v
    diag = beta.copy() * 4                                                 # the four faces; ghost faces count beta
    diag[:-1] += bu - beta[:-1]
    diag[1:] += bu - beta[1:]
    diag[:, :-1] += bv - beta[:, :-1]
    diag[:, 1:] += bv - beta[:, 1:]
    rows = np.concatenate([idx[:-1].ravel(), idx[1:].ravel(), idx[:, :-1].ravel(), idx[:, 1:].ravel()])
    cols = np.concatenate([idx[1:].ravel(), idx[:-1].ravel(), idx[:, 1:].ravel(), idx[:, :-1].ravel()])
    vals = -np.concatenate([bu.ravel(), bu.ravel(), bv.ravel(), bv.ravel()])
    a = sparse.csr_matrix((np.concatenate([diag.ravel(), vals]),
                           (np.concatenate([idx.ravel(), rows]), np.concatenate([idx.ravel(), cols]))),
                          shape=(nu * nv,) * 2)
    psi = spsolve(a.tocsc(), np.full(nu * nv, 2.0 * res * res)).reshape(nu, nv)
    j = 2.0 * float(psi.sum()) * res * res
    gu, gv = np.abs(np.diff(psi, axis=0)) / res, np.abs(np.diff(psi, axis=1)) / res
    touch_u, touch_v = skin_mask[:-1] | skin_mask[1:], skin_mask[:, :-1] | skin_mask[:, 1:]
    g = np.concatenate([gu[touch_u], gv[touch_v]])
    return j, float(np.percentile(g, _PEAK_PCT)) / j


def couple_j(span: float, h: float, i1: float, i2: float, cantilever: bool = False) -> float:
    """mm^4: the torsion constant two plates (second moments i1, i2, h apart) give a span between them by
    differential bending, 12 E h^2 / (G span^2 (1/i1 + 1/i2)), divided by 4 when one end is free (spec s9)."""
    j = 12 * P.PETG_E * h**2 / (P.PETG_G * span**2 * (1 / i1 + 1 / i2))
    return j / 4 if cantilever else j


def bredt_j(enclosed_area: float, ds_over_t: float) -> float:
    """mm^4: a thin closed section's torsion constant, 4 A^2 / the loop integral of ds/t."""
    return 4 * enclosed_area**2 / ds_over_t


def lattice_face_t(diag_area: float, angle_deg: float, h: float) -> float:
    """mm: the thickness of a solid web with the shear stiffness of a lattice face whose diagonals have cross
    section diag_area at angle_deg to the chord, h across: E A_d sin^2(th) cos(th) / (G h)."""
    th = np.radians(angle_deg)
    return float(P.PETG_E * diag_area * np.sin(th) ** 2 * np.cos(th) / (P.PETG_G * h))


class Couple(NamedTuple):
    s0: float   # mm along the link where the plate couple starts
    s1: float   # mm where it ends
    j: float    # mm^4, the plate-couple J that replaces the link's cut J between s0 and s1
    tau: float = 0.0   # MPa per N.mm of torque: its plates' peak in-plane shear (each carries the torque over their
                       # distance apart), which replaces the cut sections' between s0 and s1
