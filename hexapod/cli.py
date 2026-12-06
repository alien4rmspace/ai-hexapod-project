"""Command-line options shared by view.py and record.py."""

from __future__ import annotations

import argparse
from pathlib import Path

from .arm import PickScript, check_pick_zone
from .config import LEG_NAMES, GaitParams, RobotConfig
from .gaits import GAITS
from .model_builder import TERRAINS
from .sim import Simulation


def add_sim_args(parser: argparse.ArgumentParser) -> None:
    d = GaitParams()
    g = parser.add_argument_group("gait")
    g.add_argument("--gait", choices=list(GAITS), default="tripod")
    g.add_argument("--swing", type=float, default=d.swing_time,
                   help="seconds each leg's swing takes, in every gait (cycle: tripod 2x, ripple 3x, wave 6x)")
    g.add_argument("--step-height", type=float, default=d.step_height, help="foot lift, m")
    g.add_argument("--stride", type=float, default=d.max_stride, help="max foot travel per step, m")
    g.add_argument("--height", type=float, default=d.body_height, help="hip height above ground, m")
    g.add_argument("--reach", type=float, default=d.stance_reach, help="hip-to-foot distance, m")
    w = parser.add_argument_group("world")
    w.add_argument("--terrain", choices=TERRAINS, default="flat")
    w.add_argument("--seed", type=int, default=0, help="terrain random seed")
    p = parser.add_argument_group("payload")
    p.add_argument("--payload", type=float, default=0.0, metavar="KG",
                   help="extra mass carried on the body, on top of the robot's own mass")
    p.add_argument("--payload-pos", type=float, nargs=3, default=None, metavar=("FWD", "SIDE", "UP"),
                   help="payload centre from the body centre in m (sideways + right); "
                        "default: centred, resting on top")
    a = parser.add_argument_group("arm")
    a.add_argument("--no-arm", action="store_true", help="the bare robot, without the SO-101 arm")
    a.add_argument("--pick", type=float, nargs=2, default=None, metavar=("X", "Y"),
                   help="put a 150 g item on the ground at X, Y mm (body frame: forward, left; in the pick zone) and "
                        "pick it up, lift it, put it back and stow; the robot stands still meanwhile")


def sim_from_args(parser: argparse.ArgumentParser, args: argparse.Namespace,
                  log_path: str | Path | None) -> Simulation:
    """Build the simulation (with --pick, the item on the ground there); bad settings exit with a usage message
    instead of a traceback."""
    params = GaitParams(swing_time=args.swing, step_height=args.step_height, max_stride=args.stride,
                        body_height=args.height, stance_reach=args.reach)
    item = None
    try:
        if args.pick is not None:
            if args.no_arm:
                raise ValueError("--pick needs the arm: drop --no-arm")
            check_pick_zone(args.pick)
            item = (args.pick[0] / 1000, args.pick[1] / 1000)     # mm, body frame -> m, world frame: alike at spawn
        cfg = RobotConfig(payload_mass=args.payload, payload_pos=tuple(args.payload_pos) if args.payload_pos else None,
                          arm=not args.no_arm, arm_item=item)
        return Simulation(cfg=cfg, gait_params=params, gait=args.gait, terrain=args.terrain,
                          seed=args.seed, log_path=log_path)
    except ValueError as err:
        parser.error(str(err))


def pick_from_args(parser: argparse.ArgumentParser, args: argparse.Namespace, sim: Simulation) -> PickScript | None:
    """The --pick script for sim (None without --pick); one it can't play exits with a usage message."""
    if args.pick is None:
        return None
    try:
        return PickScript(sim, tuple(args.pick))
    except ValueError as err:
        parser.error(str(err))


def summary(sim: Simulation) -> str:
    """Plain-text end-of-run summary."""
    x, y, _ = sim.base_position()
    dist = (x * x + y * y) ** 0.5
    legs = 3 * len(LEG_NAMES)  # the legs' servos first, then the arm's
    rms = sim.monitor.pct_rms[:legs].reshape(-1, 3)
    peak = sim.monitor.pct_peak[:legs].reshape(-1, 3)
    lines = [
        f"Robot mass {sim.cfg.mass_with_payload():.2f} kg (payload {sim.cfg.payload_mass:.2f} kg, "
        f"arm {'on' if sim.cfg.arm else 'off'})",
        f"Simulated {sim.time:.1f} s, walked {dist:.3f} m "
        f"(average {dist / max(sim.time, 1e-9):.3f} m/s), heading {sim.base_rpy()[2] * 57.2958:+.0f} deg",
        "Servo load, worst leg (% of stall): "
        + ", ".join(f"{j} rms {rms[:, k].max():.0f} / peak {peak[:, k].max():.0f}"
                    for k, j in enumerate(("coxa", "femur", "tibia"))),
    ]
    if sim.cfg.arm:
        arm_rms, arm_peak = sim.monitor.pct_rms[legs:], sim.monitor.pct_peak[legs:]
        worst = sim.monitor.names[legs + int(arm_rms.argmax())]
        lines.append(f"Arm servo load (% of stall): worst rms {arm_rms.max():.0f} ({worst}) / "
                     f"peak {arm_peak.max():.0f}")
    over = sim.monitor.over_limit()
    lines.append("Over sustained limit at end: " + (", ".join(over) if over else "none"))
    if sim.controller.unreachable_steps:
        lines.append(f"Warning: {sim.controller.unreachable_steps} control steps asked for a foot "
                     "position out of the leg's reach (targets were clamped)")
    return "\n".join(lines)
