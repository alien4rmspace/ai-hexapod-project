"""Record a video of the hexapod walking, without opening a window.

Example:
    python record.py --gait ripple --vx 0.07 --seconds 8
Writes videos/<gait>.mp4 plus a CSV log next to it, and prints a summary.
"""

import argparse
from pathlib import Path

import imageio.v2 as iio
import mujoco

from hexapod.cli import add_sim_args, sim_from_args, summary


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    add_sim_args(parser)
    c = parser.add_argument_group("command")
    c.add_argument("--vx", type=float, default=0.1, help="forward speed, m/s")
    c.add_argument("--vy", type=float, default=0.0, help="sideways speed (left +), m/s")
    c.add_argument("--wz", type=float, default=0.0, help="turn rate (left +), rad/s")
    v = parser.add_argument_group("video")
    v.add_argument("--seconds", type=float, default=8.0)
    v.add_argument("--out", type=Path, default=None, help="default: videos/<gait>.mp4")
    v.add_argument("--fps", type=int, default=30)
    v.add_argument("--width", type=int, default=960)
    v.add_argument("--height-px", type=int, default=540)
    args = parser.parse_args()

    out = args.out or Path("videos") / f"{args.gait}.mp4"
    out.parent.mkdir(parents=True, exist_ok=True)
    sim = sim_from_args(parser, args, log_path=out.with_suffix(".csv"))
    sim.controller.set_command(args.vx, args.vy, args.wz)

    renderer = mujoco.Renderer(sim.model, height=args.height_px, width=args.width)
    camera = mujoco.mj_name2id(sim.model, mujoco.mjtObj.mjOBJ_CAMERA, "track")
    frame_dt = 1.0 / args.fps
    next_frame = 0.0
    try:
        with iio.get_writer(out, fps=args.fps, codec="libx264", quality=8, macro_block_size=2) as writer:
            while sim.time < args.seconds:
                sim.step()
                if sim.time >= next_frame:
                    renderer.update_scene(sim.data, camera=camera)
                    writer.append_data(renderer.render())
                    next_frame += frame_dt
    finally:
        renderer.close()
        sim.close()

    print(summary(sim))
    print(f"Video: {out.resolve()}")
    print(f"Log:   {sim.log_path.resolve()}")


if __name__ == "__main__":
    main()
