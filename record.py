"""Record a video of the hexapod walking, without opening a window.

Examples:
    python record.py --gait ripple --vx 0.07 --seconds 8
    python record.py --pick 300 0 --seconds 12 --out videos/arm_pick.mp4   (the arm picks an item; no walking)
Writes videos/<gait>.mp4 plus a CSV log next to it, and prints a summary.
"""

import argparse
from pathlib import Path

import imageio.v2 as iio
import mujoco

from cad import params as P
from hexapod.cli import add_sim_args, pick_from_args, sim_from_args, summary


def pick_camera(x_mm: float, y_mm: float) -> mujoco.MjvCamera:
    """A fixed view of a pick from the front right, on the arm pad and the item at (x_mm, y_mm): the robot stands
    still, and the track camera, behind the robot, would see the item through the body."""
    cam = mujoco.MjvCamera()
    cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    cam.lookat[:] = ((P.ARM_PAD_X + x_mm) / 2000, y_mm / 2000, 0.16)
    cam.distance, cam.azimuth, cam.elevation = 1.1, 125.0, -20.0
    return cam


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
    pick = pick_from_args(parser, args, sim)
    if pick is None:
        sim.controller.set_command(args.vx, args.vy, args.wz)

    renderer = mujoco.Renderer(sim.model, height=args.height_px, width=args.width)
    if pick is None:
        camera = mujoco.mj_name2id(sim.model, mujoco.mjtObj.mjOBJ_CAMERA, "track")
    else:
        camera = pick_camera(*args.pick)
    frame_dt = 1.0 / args.fps
    next_frame = 0.0
    try:
        with iio.get_writer(out, fps=args.fps, codec="libx264", quality=8, macro_block_size=2) as writer:
            while sim.time < args.seconds:
                if pick is None or pick.step():   # the pick plays one control period; once it's done, stand
                    sim.step()
                if sim.time >= next_frame:
                    renderer.update_scene(sim.data, camera=camera)
                    writer.append_data(renderer.render())
                    next_frame += frame_dt
    finally:
        renderer.close()
        sim.close()

    print(summary(sim))
    if pick is not None:
        print(f"Pick: {pick.phase}")
    print(f"Video: {out.resolve()}")
    print(f"Log:   {sim.log_path.resolve()}")


if __name__ == "__main__":
    main()
