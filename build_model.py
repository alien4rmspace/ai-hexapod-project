"""Write the generated MuJoCo model to models/hexapod.xml (open it in MuJoCo's own viewer if you like)."""

import argparse
from pathlib import Path

from hexapod.config import GaitParams, RobotConfig
from hexapod.model_builder import TERRAINS, build_mjcf


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--terrain", choices=TERRAINS, default="flat")
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument("--out", default="models/hexapod.xml")
    args = parser.parse_args()

    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(build_mjcf(RobotConfig(), GaitParams(), args.terrain, args.seed), encoding="utf-8")
    print(f"Wrote {out.resolve()}")


if __name__ == "__main__":
    main()
