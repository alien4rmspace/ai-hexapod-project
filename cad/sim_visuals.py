"""The CAD's parts for the MuJoCo sim to draw, coloured as the renders.

    python -m cad.sim_visuals [--out DIR]    writes DIR/<link>_<n>.stl and DIR/visuals.json
                                             (default cad/out/sim_visuals, gitignored); cad.build writes them too

Per sim link (hexapod.cad_visuals.LINKS): base_link the body's solids (cad.body.body_solids) in the torso frame,
arm_base the SO-101's base on the arm pad (cad.assembly.arm_base_parts) in the same frame, coxa, femur and tibia each
leg link's (cad.leg.link_solids, the tibia's with its foot cap) in its link frame. A link's solids are grouped by their
render colour (cad.body.colour by kind, as cad.assembly's renders draw the torso's, cad.leg.colour by label) and each
group is one binary STL in mm, meshed as the URDF's visuals (cad.urdf.VISUAL_TOL). visuals.json lists them with their
colours and params.py's hash, so the sim leaves them out once params.py changes.

Looks only: the sim keeps its own primitives for contact and mass (hexapod.model_builder).
"""
from __future__ import annotations

import argparse
from collections.abc import Sequence
from pathlib import Path

from build123d import Shape

from cad import assembly, body, leg, urdf
from hexapod.cad_props import params_sha256
from hexapod.cad_visuals import LINKS, SIM_VISUALS_DIR, Rgba, dump_visuals


def _grouped(items: Sequence[tuple[Rgba, Shape]]) -> list[tuple[Rgba, list[Shape]]]:
    """The solids grouped by colour, in the order each colour first comes."""
    groups: dict[Rgba, list[Shape]] = {}
    for rgba, solid in items:
        groups.setdefault(tuple(rgba), []).append(solid)
    return list(groups.items())


def link_groups() -> dict[str, list[tuple[Rgba, list[Shape]]]]:
    """Per sim link (LINKS, in order), its solids by render colour, mm in the link's frame."""
    legs = leg.link_solids()
    return {"base_link": _grouped([(body.colour(kind), s) for _, s, kind in body.body_solids()]),
            "arm_base": _grouped([(body.colour(p.kind), p.solid) for p in assembly.arm_base_parts()]),
            **{link: _grouped([(leg.colour(label), s) for label, s in legs[link]])
               for link in ("coxa", "femur", "tibia")}}


def write(out_dir: Path = SIM_VISUALS_DIR) -> Path:
    """Write out_dir/<link>_<n>.stl per colour group and out_dir/visuals.json (any other STL there is removed); return
    the manifest's path."""
    out_dir = Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    listed, written = {}, set()
    for link, groups in link_groups().items():
        listed[link] = []
        for i, (rgba, solids) in enumerate(groups):
            path = out_dir / f"{link}_{i}.stl"
            urdf.write_stl(solids, path, urdf.VISUAL_TOL)
            written.add(path)
            listed[link].append((path.name, rgba))
    for stale in set(out_dir.glob("*.stl")) - written:
        stale.unlink()
    return dump_visuals(out_dir, listed, params_sha256())


def main(argv: Sequence[str] | None = None) -> int:
    ap = argparse.ArgumentParser(prog="python -m cad.sim_visuals")
    ap.add_argument("--out", type=Path, default=SIM_VISUALS_DIR)
    args = ap.parse_args(argv)
    print(write(args.out))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
