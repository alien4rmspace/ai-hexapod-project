"""MuJoCo-based offscreen renderer and CLI for inspecting CAD parts.

    python -m cad.render <module> [--out DIR]
"""
from __future__ import annotations

import argparse
import importlib
import tempfile
from pathlib import Path
from typing import Sequence

import imageio.v3 as iio
import mujoco
import numpy as np
from build123d import Shape, export_stl

from cad.part import BuiltPart, effective_density

VIEWS = {  # name -> (azimuth, elevation) in MuJoCo free-camera convention
    "iso": (135.0, -30.0),
    "front": (90.0, 0.0),
    "top": (90.0, -90.0),
    "side": (180.0, 0.0),
    "rear": (0.0, -15.0),       # looking along +x from behind the body, a little from above
}


def render_png(items: Sequence[tuple[Shape, tuple[float, float, float, float]]],
               path: Path, view: str = "iso", size: tuple[int, int] = (900, 700), zoom: float = 1.0) -> Path:
    """Render the shapes (with their RGBA colours) to a PNG; the camera frames their bounding sphere, `zoom` times
    closer than the default."""
    if view not in VIEWS:
        raise ValueError(f"unknown view {view!r}; choose from {sorted(VIEWS)}")
    width, height = size
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    lo = np.full(3, np.inf)
    hi = np.full(3, -np.inf)
    with tempfile.TemporaryDirectory() as tmp:
        assets, geoms = [], []
        for i, (shape, rgba) in enumerate(items):
            bb = shape.bounding_box()
            lo = np.minimum(lo, [bb.min.X, bb.min.Y, bb.min.Z])
            hi = np.maximum(hi, [bb.max.X, bb.max.Y, bb.max.Z])
            stl = Path(tmp) / f"m{i}.stl"
            export_stl(shape, str(stl), tolerance=0.1)
            assets.append(f'<mesh name="m{i}" file="{stl.as_posix()}" scale="0.001 0.001 0.001"/>')
            geoms.append(f'<geom type="mesh" mesh="m{i}" rgba="{" ".join(map(str, rgba))}"/>')
        center = (lo + hi) / 2 * 0.001
        radius = float(np.linalg.norm(hi - lo)) / 2 * 0.001
        az, el = VIEWS[view]
        xml = f"""<mujoco>
  <visual><headlight ambient="0.45 0.45 0.45" diffuse="0.7 0.7 0.7" specular="0.1 0.1 0.1"/>
    <global offwidth="{width}" offheight="{height}"/></visual>
  <asset>{''.join(assets)}</asset>
  <worldbody>{''.join(geoms)}</worldbody>
</mujoco>"""
        model = mujoco.MjModel.from_xml_string(xml)
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    cam = mujoco.MjvCamera()
    cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    cam.lookat[:] = center
    cam.distance = max(radius, 1e-3) * 3.0 / zoom
    cam.azimuth, cam.elevation = az, el
    with mujoco.Renderer(model, height, width) as renderer:
        renderer.update_scene(data, cam)
        img = renderer.render()
    iio.imwrite(path, img)
    return path


def summarize(part: BuiltPart) -> dict:
    """Bounding box (mm), volume (cm^3) and printed mass estimate (g)."""
    bb = part.solid.bounding_box()
    vol_mm3 = part.solid.volume
    return {
        "bbox_mm": (bb.size.X, bb.size.Y, bb.size.Z),
        "volume_cm3": vol_mm3 / 1000.0,
        "mass_g": effective_density(part) * vol_mm3 * 1e-6,
    }


def main(argv: Sequence[str] | None = None) -> int:
    ap = argparse.ArgumentParser(prog="python -m cad.render")
    ap.add_argument("module", help="module with build() -> BuiltPart, e.g. cad.parts.femur")
    ap.add_argument("--out", type=Path, default=Path(__file__).parent / "out" / "renders")
    args = ap.parse_args(argv)
    part = importlib.import_module(args.module).build()
    for view in VIEWS:
        print(render_png([(part.solid, (0.75, 0.75, 0.8, 1.0))], args.out / f"{part.name}_{view}.png", view=view))
    s = summarize(part)
    print(f"{part.name}: bbox {s['bbox_mm'][0]:.1f} x {s['bbox_mm'][1]:.1f} x {s['bbox_mm'][2]:.1f} mm, "
          f"volume {s['volume_cm3']:.2f} cm^3, printed mass ~{s['mass_g']:.1f} g ({part.print_class})")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
