"""The CAD's own parts for the sim to draw (cad/out/sim_visuals, written by `python -m cad.sim_visuals` or the CAD
build): per link, binary STLs in mm in the link's frame, one per render colour, listed in visuals.json with their
colours and the params.py hash they were made from.

Looks only: the sim draws them in place of its primitives and keeps the primitives for contact and mass.
Pure stdlib, like cad_props: the simulator never imports build123d.
"""

from __future__ import annotations

import json
from dataclasses import dataclass
from pathlib import Path

from .cad_props import params_sha256

_REPO = Path(__file__).resolve().parents[1]
SIM_VISUALS_DIR = _REPO / "cad" / "out" / "sim_visuals"
MANIFEST = "visuals.json"
MESH_SCALE = 0.001  # the STLs are in mm
# The link frames the meshes are in: base_link the torso's (the body, z = 0 at the femur axes), arm_base the
# SO-101's base on the arm pad in the torso's frame too, coxa, femur and tibia each leg's (the tibia's with its foot
# cap), the same for every leg.
LINKS = ("base_link", "arm_base", "coxa", "femur", "tibia")

Rgba = tuple[float, float, float, float]


@dataclass(frozen=True)
class VisualMesh:
    path: Path
    rgba: Rgba


@dataclass(frozen=True)
class CadVisuals:
    links: dict[str, tuple[VisualMesh, ...]]
    params_sha256: str

    def is_stale(self) -> bool:
        return self.params_sha256 != params_sha256()


def load_visuals(directory: Path = SIM_VISUALS_DIR) -> CadVisuals | None:
    """The visuals in directory, or None when its manifest, a link of LINKS or a listed mesh isn't there."""
    directory = Path(directory)
    manifest = directory / MANIFEST
    if not manifest.exists():
        return None
    d = json.loads(manifest.read_text())
    if any(link not in d["links"] for link in LINKS):
        return None
    links = {link: tuple(VisualMesh(directory / m["mesh"], tuple(float(v) for v in m["rgba"]))
                         for m in d["links"][link]) for link in LINKS}
    if any(not m.path.exists() for meshes in links.values() for m in meshes):
        return None
    return CadVisuals(links, d["params_sha256"])


def dump_visuals(directory: Path, links: dict[str, list[tuple[str, Rgba]]], sha256: str) -> Path:
    """Write directory/visuals.json: per link its meshes' file names (in directory) and colours."""
    data = {"params_sha256": sha256, "units": "mm",
            "links": {link: [{"mesh": name, "rgba": list(rgba)} for name, rgba in meshes]
                      for link, meshes in links.items()}}
    path = Path(directory) / MANIFEST
    path.write_text(json.dumps(data, indent=2) + "\n")
    return path
