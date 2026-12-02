"""Fetch the SO-101 vendor files (meshes and STEPs) that stay out of git: `python -m cad.vendor_fetch so101`.

Only a missing file, or one whose sha256 differs, is downloaded; each download is verified before it is kept. With
every file present and verified nothing is fetched. The rows are (path under cad/vendor/so101/, URL, size, sha256);
cad/vendor/MANIFEST.md lists the same files.
"""
from __future__ import annotations

import hashlib
import sys
import urllib.error
import urllib.request
from pathlib import Path

VENDOR_DIR = Path(__file__).parent / "vendor"

FILES: dict[str, tuple[tuple[str, str, int, str], ...]] = {
    "so101": (
        ('assets/base_motor_holder_so101_v1.stl', 'https://raw.githubusercontent.com/TheRobotStudio/SO-ARM100/main/Simulation/SO101/assets/base_motor_holder_so101_v1.stl', 1877084, '8cd2f241037ea377af1191fffe0dd9d9006beea6dcc48543660ed41647072424'),
        ('assets/base_so101_v2.stl', 'https://raw.githubusercontent.com/TheRobotStudio/SO-ARM100/main/Simulation/SO101/assets/base_so101_v2.stl', 471584, 'bb12b7026575e1f70ccc7240051f9d943553bf34e5128537de6cd86fae33924d'),
        ('assets/motor_holder_so101_base_v1.stl', 'https://raw.githubusercontent.com/TheRobotStudio/SO-ARM100/main/Simulation/SO101/assets/motor_holder_so101_base_v1.stl', 1129384, '31242ae6fb59d8b15c66617b88ad8e9bded62d57c35d11c0c43a70d2f4caa95b'),
        ('assets/motor_holder_so101_wrist_v1.stl', 'https://raw.githubusercontent.com/TheRobotStudio/SO-ARM100/main/Simulation/SO101/assets/motor_holder_so101_wrist_v1.stl', 1052184, '887f92e6013cb64ea3a1ab8675e92da1e0beacfd5e001f972523540545e08011'),
        ('assets/moving_jaw_so101_v1.stl', 'https://raw.githubusercontent.com/TheRobotStudio/SO-ARM100/main/Simulation/SO101/assets/moving_jaw_so101_v1.stl', 1413584, '785a9dded2f474bc1d869e0d3dae398a3dcd9c0c345640040472210d2861fa9d'),
        ('assets/rotation_pitch_so101_v1.stl', 'https://raw.githubusercontent.com/TheRobotStudio/SO-ARM100/main/Simulation/SO101/assets/rotation_pitch_so101_v1.stl', 883684, '9be900cc2a2bf718102841ef82ef8d2873842427648092c8ed2ca1e2ef4ffa34'),
        ('assets/sts3215_03a_no_horn_v1.stl', 'https://raw.githubusercontent.com/TheRobotStudio/SO-ARM100/main/Simulation/SO101/assets/sts3215_03a_no_horn_v1.stl', 865884, '75ef3781b752e4065891aea855e34dc161a38a549549cd0970cedd07eae6f887'),
        ('assets/sts3215_03a_v1.stl', 'https://raw.githubusercontent.com/TheRobotStudio/SO-ARM100/main/Simulation/SO101/assets/sts3215_03a_v1.stl', 954084, 'a37c871fb502483ab96c256baf457d36f2e97afc9205313d9c5ab275ef941cd0'),
        ('assets/under_arm_so101_v1.stl', 'https://raw.githubusercontent.com/TheRobotStudio/SO-ARM100/main/Simulation/SO101/assets/under_arm_so101_v1.stl', 1975884, 'd01d1f2de365651dcad9d6669e94ff87ff7652b5bb2d10752a66a456a86dbc71'),
        ('assets/upper_arm_so101_v1.stl', 'https://raw.githubusercontent.com/TheRobotStudio/SO-ARM100/main/Simulation/SO101/assets/upper_arm_so101_v1.stl', 1303484, '475056e03a17e71919b82fd88ab9a0b898ab50164f2a7943652a6b2941bb2d4f'),
        ('assets/waveshare_mounting_plate_so101_v2.stl', 'https://raw.githubusercontent.com/TheRobotStudio/SO-ARM100/main/Simulation/SO101/assets/waveshare_mounting_plate_so101_v2.stl', 62784, 'e197e24005a07d01bbc06a8c42311664eaeda415bf859f68fa247884d0f1a6e9'),
        ('assets/wrist_roll_follower_so101_v1.stl', 'https://raw.githubusercontent.com/TheRobotStudio/SO-ARM100/main/Simulation/SO101/assets/wrist_roll_follower_so101_v1.stl', 1439884, '4b17b410a12d64ec39554abc3e8054d8a97384b2dc4a8d95a5ecb2a93670f5f4'),
        ('assets/wrist_roll_pitch_so101_v2.stl', 'https://raw.githubusercontent.com/TheRobotStudio/SO-ARM100/main/Simulation/SO101/assets/wrist_roll_pitch_so101_v2.stl', 2699784, '6c7ec5525b4d8b9e397a30ab4bb0037156a5d5f38a4adf2c7d943d6c56eda5ae'),
        ('step/Base_motor_holder_SO101.step', 'https://raw.githubusercontent.com/TheRobotStudio/SO-ARM100/main/STEP/SO101/Base_motor_holder_SO101.step', 300211, 'f13462eea875727ae7cec7d190c59642444b9076c76cf2423bbe3c5b6c469587'),
        ('step/Base_SO101.step', 'https://raw.githubusercontent.com/TheRobotStudio/SO-ARM100/main/STEP/SO101/Base_SO101.step', 1092553, '95209ec6a3ca06b1ec084f72d9c73324bdcf9d0e17213ef293f45f95a3993288'),
        ('step/Motor_holder_SO101_Base.step', 'https://raw.githubusercontent.com/TheRobotStudio/SO-ARM100/main/STEP/SO101/Motor_holder_SO101_Base.step', 352248, 'fb2ef4603324ddea53ab655f6ecd48c7f5a72dd7603e57e92c60c0a8e67a9083'),
        ('step/Motor_holder_SO101_Wrist.step', 'https://raw.githubusercontent.com/TheRobotStudio/SO-ARM100/main/STEP/SO101/Motor_holder_SO101_Wrist.step', 346197, 'e58d86502535a5a4936677e9d934f1bda9417e83f7480f475061728c146739c4'),
        ('step/Moving_Jaw_SO101.step', 'https://raw.githubusercontent.com/TheRobotStudio/SO-ARM100/main/STEP/SO101/Follower_Specific/Moving_Jaw_SO101.step', 620823, 'dff53ace072470c9a6c84dbb68dd84f9fd0959429f181905d9d05fe3007549b5'),
        ('step/Rotation_Pitch_SO101.step', 'https://raw.githubusercontent.com/TheRobotStudio/SO-ARM100/main/STEP/SO101/Rotation_Pitch_SO101.step', 370844, 'a392681efb05bf4009c17115a9b3e37bbee9d2fcfe25e2066b11b95aaa380915'),
        ('step/Under_arm_SO101.step', 'https://raw.githubusercontent.com/TheRobotStudio/SO-ARM100/main/STEP/SO101/Under_arm_SO101.step', 626245, '677a1a57efeddc439d97ebdc309b1c2853cfcb83f14c7d695c312fcf13a89713'),
        ('step/Upper_arm_SO101.step', 'https://raw.githubusercontent.com/TheRobotStudio/SO-ARM100/main/STEP/SO101/Upper_arm_SO101.step', 551437, 'efa19a6dd2ccb459248500c76629cfa840630e7e15d9e146394d31da1525dd61'),
        ('step/Wrist_Roll_Follower_SO101.step', 'https://raw.githubusercontent.com/TheRobotStudio/SO-ARM100/main/STEP/SO101/Follower_Specific/Wrist_Roll_Follower_SO101.step', 870092, 'b7f9d59f7991f425fff784eab07f0bf65471903dd6d6177e7cb109bebcd02b35'),
        ('step/Wrist_Roll_Pitch_SO101.step', 'https://raw.githubusercontent.com/TheRobotStudio/SO-ARM100/main/STEP/SO101/Wrist_Roll_Pitch_SO101.step', 1203030, '39c5e78647d471ab4e4328ec6d00f06ad90dc48a0b1ffe4baf1a951c1304f74b'),
    ),
}
SET_DIRS = {"so101": VENDOR_DIR / "so101"}


def _verified(path: Path, size: int, sha: str) -> bool:
    return path.is_file() and path.stat().st_size == size and hashlib.sha256(path.read_bytes()).hexdigest() == sha


def _download(url: str) -> bytes:
    with urllib.request.urlopen(url, timeout=60) as r:
        return r.read()


def fetch(name: str) -> tuple[int, int, list[str]]:
    """(files already verified, files downloaded, the ones that failed verification) for a set."""
    base = SET_DIRS[name]
    kept = got = 0
    failed: list[str] = []
    for rel, url, size, sha in FILES[name]:
        path = base / rel
        if _verified(path, size, sha):
            kept += 1
            continue
        try:
            data = _download(url)
        except (urllib.error.URLError, OSError) as e:      # URLError is an OSError; a timeout or reset is too
            print(f"  could not download {rel}: {getattr(e, 'reason', e)}", file=sys.stderr)
            failed.append(rel)
            continue
        if len(data) != size or hashlib.sha256(data).hexdigest() != sha:
            failed.append(rel)
            continue
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_bytes(data)
        got += 1
    return kept, got, failed


def main(argv: list[str] | None = None) -> int:
    argv = sys.argv[1:] if argv is None else argv
    if len(argv) != 1 or argv[0] not in FILES:
        print(f"usage: python -m cad.vendor_fetch {{{'|'.join(FILES)}}}", file=sys.stderr)
        return 2
    kept, got, failed = fetch(argv[0])
    print(f"{argv[0]}: {kept} present and verified, downloaded {got}, failed {len(failed)}")
    for rel in failed:
        print(f"  failed (download error, or size or sha256 mismatch): {rel}", file=sys.stderr)
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
