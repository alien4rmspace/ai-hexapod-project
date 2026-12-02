"""Drive the hexapod in the MuJoCo viewer.

Keys (click the viewer window first):
    Up/Down     forward / back          Home/End    strafe left / right
    Left/Right  turn                    PgUp/PgDn   body up / down
    Insert      next gait               Delete      stop
The top-right panel shows each servo's load as % of stall: 1 s average / recent peak;
'!' marks a servo whose average is over its sustained limit. Every run is logged to logs/.

Examples:
    python view.py --gait tripod --terrain bumpy --payload 0.8
    python view.py --pick 300 0     (the arm picks an item off the ground; the keys drive the robot once it's done)
"""

import argparse
import queue
import time
from datetime import datetime
from pathlib import Path

import mujoco
import mujoco.viewer

from hexapod.cli import add_sim_args, pick_from_args, sim_from_args, summary
from hexapod.keys import HELP, KeyControls


def status_text(sim, keys: KeyControls) -> tuple[str, str]:
    ctrl = sim.controller
    vx, vy, wz = ctrl.command
    gait = ctrl.gait if keys.selected_gait == ctrl.gait else f"{ctrl.gait} -> {keys.selected_gait}"
    labels = "Gait\nForward\nSideways\nTurn\nBody height\nPayload\nTime"
    values = (f"{gait}\n{vx:+.2f} m/s\n{vy:+.2f} m/s\n{wz:+.2f} rad/s\n"
              f"{ctrl.body_height * 1000:.0f} mm\n{sim.cfg.payload_mass:.2f} kg\n{sim.time:.1f} s")
    return labels, values


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    add_sim_args(parser)
    parser.add_argument("--no-log", action="store_true", help="don't write a CSV log")
    parser.add_argument("--log", type=Path, default=None, help="log file (default logs/run_<time>.csv)")
    parser.add_argument("--duration", type=float, default=None, help="close after this many seconds")
    args = parser.parse_args()

    log_path = None
    if not args.no_log:
        log_path = args.log or Path("logs") / f"run_{datetime.now():%Y%m%d_%H%M%S}.csv"
    sim = sim_from_args(parser, args, log_path)
    pick = pick_from_args(parser, args, sim)
    phase = None
    keys = KeyControls(sim.controller)
    pressed: "queue.Queue[int]" = queue.Queue()
    reported_over: set[str] = set()

    with mujoco.viewer.launch_passive(sim.model, sim.data, key_callback=pressed.put) as viewer:
        viewer.cam.type = mujoco.mjtCamera.mjCAMERA_TRACKING
        viewer.cam.trackbodyid = mujoco.mj_name2id(sim.model, mujoco.mjtObj.mjOBJ_BODY, "torso")
        viewer.cam.distance, viewer.cam.azimuth, viewer.cam.elevation = 1.1, 135, -25
        print(HELP)

        start = time.perf_counter()
        next_tick = start
        while viewer.is_running():
            if args.duration is not None and time.perf_counter() - start >= args.duration:
                break
            while not pressed.empty():
                change = keys.handle(pressed.get_nowait())
                if change not in (None, "command"):
                    print(change)

            with viewer.lock():
                if pick is None or pick.step():   # the pick plays one control period; once it's done, the keys drive
                    sim.step()
            if pick is not None and pick.phase != phase:
                phase = pick.phase
                print(f"[{sim.time:6.1f} s] pick: {phase}")
            viewer.set_texts([
                (None, mujoco.mjtGridPos.mjGRID_TOPLEFT, *status_text(sim, keys)),
                (None, mujoco.mjtGridPos.mjGRID_TOPRIGHT, *sim.monitor.columns()),
                (mujoco.mjtFontScale.mjFONTSCALE_100, mujoco.mjtGridPos.mjGRID_BOTTOMLEFT, HELP, None),
            ])
            viewer.sync()

            over = set(sim.monitor.over_limit())
            for name in sorted(over - reported_over):
                print(f"[{sim.time:6.1f} s] {name} over its sustained limit")
            for name in sorted(reported_over - over):
                print(f"[{sim.time:6.1f} s] {name} back under its sustained limit")
            reported_over = over

            next_tick += sim.cfg.control_dt
            delay = next_tick - time.perf_counter()
            if delay > 0:
                time.sleep(delay)
            elif delay < -0.25:  # fell far behind (window dragged, etc.): don't try to catch up
                next_tick = time.perf_counter()

    sim.close()
    print(summary(sim))
    if sim.log_path is not None:
        print(f"Log: {sim.log_path.resolve()}  (plot it with: python plot_log.py {sim.log_path})")


if __name__ == "__main__":
    main()
