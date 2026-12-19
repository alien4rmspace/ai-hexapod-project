# Vendor files

The STEP files in this folder stay out of git (`.gitignore`). Save each under the file name below.
Until a file is present, `cad.vendor_parts.load()` uses the datasheet box from
`cad/params.py` `VENDOR` in the same part frame and reports `from_step=False`.

| File | Part | Source | Downloaded | sha256 | License | Status |
|---|---|---|---|---|---|---|
| `STS3215_03a.step` (247082 B) | Feetech STS3215 servo (coxa, knee) | TheRobotStudio SO-ARM100: https://github.com/TheRobotStudio/SO-ARM100/blob/main/STEP/SO100/STS3215_03a.step | 2026-11-25 | `cacd717c2f22bec856fdace2c3bc9fa58084d54b6e70378eae90562f34df93ef` | Apache-2.0 | present; aligned, `STS3215_GEOM` measured from it |
| `jetson_orin_nano_devkit.step` | Jetson Orin Nano (Super) developer kit | NVIDIA Jetson Download Center (login needed): https://developer.nvidia.com/embedded/downloads | | | | not wanted: `VENDOR["jetson"]` names no file since the case went on (R70); the kit is the case's inside at the rim, an envelope wanted as is |
| none | Feetech STS3250-C002 servo (femur) | no public STEP found | | | | placeholder: `STS3250_GEOM` seeded from the STS3215, unverified; awaits the STS3250-C002 spec drawing or caliper measurements |
| `gemini_336.step` (19733052 B) | Orbbec Gemini 336 depth camera (the arm's wrist camera) | `[3D][STP]Gemini 336 Asm with FOV_V2.0_20241107.stp` from `Gemini336_CAD_Files_V2.0.zip`, Orbbec's "Download CAD Files (Gemini 330 Series)" page | 2026-12-03 | `79ee563a2917d94a829e26d27ea72f8ca9a97e1be274763777b8ba3ab02b2051` | not stated; not redistributed | present; gitignored. Read by `cad.wrist_camera` (not `cad.vendor_parts`: its `VENDOR` file is ""), which checks its size and sha256 (`wrist_camera.SIZE`, `wrist_camera.SHA256`) |

When a pending file arrives:

1. Save it here under the name above (convert to STEP if it comes in another format) and fill in
   the date and sha256 (`sha256sum <file>`).
2. Set its `align` in `VENDOR` (`cad/params.py`) so the part frame has its origin at the
   bottom-face centre, +z up, and render it with `cad.render.render_png` to check.
3. Run `python -m pytest tests/cad/test_vendor_parts.py`; the STEP's size check stops skipping.

The LDROBOT D500 lidar's row (`ldrobot_d500.step`, never downloaded) came off on 2026-12-04 with the lidar.

## SO-101 arm (LeRobot follower)

Downloaded 2026-12-02 with the user's approval, from TheRobotStudio SO-ARM100 (`so101_new_calib.xml` and its meshes
under `Simulation/SO101/`, the STEPs under `STEP/SO101/`). The meshes and STEPs are gitignored
(`cad/vendor/so101/assets/`, `cad/vendor/so101/step/`); `python -m cad.vendor_fetch so101` fetches any that are
missing and checks each one's size and sha256 against the rows below (the same rows as `cad.vendor_fetch.FILES`).
`cad/vendor/so101/so101_new_calib.xml` and `cad/vendor/so101/LICENSE` are committed: the LICENSE is the repo's
Apache-2.0 licence, kept beside the XML.

| File | Part | Source | Downloaded | sha256 | License | Status |
|---|---|---|---|---|---|---|
| `so101/assets/base_motor_holder_so101_v1.stl` (1877084 B) | SO-101 follower arm model file | https://raw.githubusercontent.com/TheRobotStudio/SO-ARM100/main/Simulation/SO101/assets/base_motor_holder_so101_v1.stl | 2026-12-02 | `8cd2f241037ea377af1191fffe0dd9d9006beea6dcc48543660ed41647072424` | Apache-2.0 | present; gitignored, fetched by `python -m cad.vendor_fetch so101` |
| `so101/assets/base_so101_v2.stl` (471584 B) | SO-101 follower arm model file | https://raw.githubusercontent.com/TheRobotStudio/SO-ARM100/main/Simulation/SO101/assets/base_so101_v2.stl | 2026-12-02 | `bb12b7026575e1f70ccc7240051f9d943553bf34e5128537de6cd86fae33924d` | Apache-2.0 | present; gitignored, fetched by `python -m cad.vendor_fetch so101` |
| `so101/assets/motor_holder_so101_base_v1.stl` (1129384 B) | SO-101 follower arm model file | https://raw.githubusercontent.com/TheRobotStudio/SO-ARM100/main/Simulation/SO101/assets/motor_holder_so101_base_v1.stl | 2026-12-02 | `31242ae6fb59d8b15c66617b88ad8e9bded62d57c35d11c0c43a70d2f4caa95b` | Apache-2.0 | present; gitignored, fetched by `python -m cad.vendor_fetch so101` |
| `so101/assets/motor_holder_so101_wrist_v1.stl` (1052184 B) | SO-101 follower arm model file | https://raw.githubusercontent.com/TheRobotStudio/SO-ARM100/main/Simulation/SO101/assets/motor_holder_so101_wrist_v1.stl | 2026-12-02 | `887f92e6013cb64ea3a1ab8675e92da1e0beacfd5e001f972523540545e08011` | Apache-2.0 | present; gitignored, fetched by `python -m cad.vendor_fetch so101` |
| `so101/assets/moving_jaw_so101_v1.stl` (1413584 B) | SO-101 follower arm model file | https://raw.githubusercontent.com/TheRobotStudio/SO-ARM100/main/Simulation/SO101/assets/moving_jaw_so101_v1.stl | 2026-12-02 | `785a9dded2f474bc1d869e0d3dae398a3dcd9c0c345640040472210d2861fa9d` | Apache-2.0 | present; gitignored, fetched by `python -m cad.vendor_fetch so101` |
| `so101/assets/rotation_pitch_so101_v1.stl` (883684 B) | SO-101 follower arm model file | https://raw.githubusercontent.com/TheRobotStudio/SO-ARM100/main/Simulation/SO101/assets/rotation_pitch_so101_v1.stl | 2026-12-02 | `9be900cc2a2bf718102841ef82ef8d2873842427648092c8ed2ca1e2ef4ffa34` | Apache-2.0 | present; gitignored, fetched by `python -m cad.vendor_fetch so101` |
| `so101/assets/sts3215_03a_no_horn_v1.stl` (865884 B) | SO-101 follower arm model file | https://raw.githubusercontent.com/TheRobotStudio/SO-ARM100/main/Simulation/SO101/assets/sts3215_03a_no_horn_v1.stl | 2026-12-02 | `75ef3781b752e4065891aea855e34dc161a38a549549cd0970cedd07eae6f887` | Apache-2.0 | present; gitignored, fetched by `python -m cad.vendor_fetch so101` |
| `so101/assets/sts3215_03a_v1.stl` (954084 B) | SO-101 follower arm model file | https://raw.githubusercontent.com/TheRobotStudio/SO-ARM100/main/Simulation/SO101/assets/sts3215_03a_v1.stl | 2026-12-02 | `a37c871fb502483ab96c256baf457d36f2e97afc9205313d9c5ab275ef941cd0` | Apache-2.0 | present; gitignored, fetched by `python -m cad.vendor_fetch so101` |
| `so101/assets/under_arm_so101_v1.stl` (1975884 B) | SO-101 follower arm model file | https://raw.githubusercontent.com/TheRobotStudio/SO-ARM100/main/Simulation/SO101/assets/under_arm_so101_v1.stl | 2026-12-02 | `d01d1f2de365651dcad9d6669e94ff87ff7652b5bb2d10752a66a456a86dbc71` | Apache-2.0 | present; gitignored, fetched by `python -m cad.vendor_fetch so101` |
| `so101/assets/upper_arm_so101_v1.stl` (1303484 B) | SO-101 follower arm model file | https://raw.githubusercontent.com/TheRobotStudio/SO-ARM100/main/Simulation/SO101/assets/upper_arm_so101_v1.stl | 2026-12-02 | `475056e03a17e71919b82fd88ab9a0b898ab50164f2a7943652a6b2941bb2d4f` | Apache-2.0 | present; gitignored, fetched by `python -m cad.vendor_fetch so101` |
| `so101/assets/waveshare_mounting_plate_so101_v2.stl` (62784 B) | SO-101 follower arm model file | https://raw.githubusercontent.com/TheRobotStudio/SO-ARM100/main/Simulation/SO101/assets/waveshare_mounting_plate_so101_v2.stl | 2026-12-02 | `e197e24005a07d01bbc06a8c42311664eaeda415bf859f68fa247884d0f1a6e9` | Apache-2.0 | present; gitignored, fetched by `python -m cad.vendor_fetch so101` |
| `so101/assets/wrist_roll_follower_so101_v1.stl` (1439884 B) | SO-101 follower arm model file | https://raw.githubusercontent.com/TheRobotStudio/SO-ARM100/main/Simulation/SO101/assets/wrist_roll_follower_so101_v1.stl | 2026-12-02 | `4b17b410a12d64ec39554abc3e8054d8a97384b2dc4a8d95a5ecb2a93670f5f4` | Apache-2.0 | present; gitignored, fetched by `python -m cad.vendor_fetch so101` |
| `so101/assets/wrist_roll_pitch_so101_v2.stl` (2699784 B) | SO-101 follower arm model file | https://raw.githubusercontent.com/TheRobotStudio/SO-ARM100/main/Simulation/SO101/assets/wrist_roll_pitch_so101_v2.stl | 2026-12-02 | `6c7ec5525b4d8b9e397a30ab4bb0037156a5d5f38a4adf2c7d943d6c56eda5ae` | Apache-2.0 | present; gitignored, fetched by `python -m cad.vendor_fetch so101` |
| `so101/step/Base_motor_holder_SO101.step` (300211 B) | SO-101 follower arm model file | https://raw.githubusercontent.com/TheRobotStudio/SO-ARM100/main/STEP/SO101/Base_motor_holder_SO101.step | 2026-12-02 | `f13462eea875727ae7cec7d190c59642444b9076c76cf2423bbe3c5b6c469587` | Apache-2.0 | present; gitignored, fetched by `python -m cad.vendor_fetch so101` |
| `so101/step/Base_SO101.step` (1092553 B) | SO-101 follower arm model file | https://raw.githubusercontent.com/TheRobotStudio/SO-ARM100/main/STEP/SO101/Base_SO101.step | 2026-12-02 | `95209ec6a3ca06b1ec084f72d9c73324bdcf9d0e17213ef293f45f95a3993288` | Apache-2.0 | present; gitignored, fetched by `python -m cad.vendor_fetch so101` |
| `so101/step/Motor_holder_SO101_Base.step` (352248 B) | SO-101 follower arm model file | https://raw.githubusercontent.com/TheRobotStudio/SO-ARM100/main/STEP/SO101/Motor_holder_SO101_Base.step | 2026-12-02 | `fb2ef4603324ddea53ab655f6ecd48c7f5a72dd7603e57e92c60c0a8e67a9083` | Apache-2.0 | present; gitignored, fetched by `python -m cad.vendor_fetch so101` |
| `so101/step/Motor_holder_SO101_Wrist.step` (346197 B) | SO-101 follower arm model file | https://raw.githubusercontent.com/TheRobotStudio/SO-ARM100/main/STEP/SO101/Motor_holder_SO101_Wrist.step | 2026-12-02 | `e58d86502535a5a4936677e9d934f1bda9417e83f7480f475061728c146739c4` | Apache-2.0 | present; gitignored, fetched by `python -m cad.vendor_fetch so101` |
| `so101/step/Moving_Jaw_SO101.step` (620823 B) | SO-101 follower arm model file | https://raw.githubusercontent.com/TheRobotStudio/SO-ARM100/main/STEP/SO101/Follower_Specific/Moving_Jaw_SO101.step | 2026-12-02 | `dff53ace072470c9a6c84dbb68dd84f9fd0959429f181905d9d05fe3007549b5` | Apache-2.0 | present; gitignored, fetched by `python -m cad.vendor_fetch so101` |
| `so101/step/Rotation_Pitch_SO101.step` (370844 B) | SO-101 follower arm model file | https://raw.githubusercontent.com/TheRobotStudio/SO-ARM100/main/STEP/SO101/Rotation_Pitch_SO101.step | 2026-12-02 | `a392681efb05bf4009c17115a9b3e37bbee9d2fcfe25e2066b11b95aaa380915` | Apache-2.0 | present; gitignored, fetched by `python -m cad.vendor_fetch so101` |
| `so101/step/Under_arm_SO101.step` (626245 B) | SO-101 follower arm model file | https://raw.githubusercontent.com/TheRobotStudio/SO-ARM100/main/STEP/SO101/Under_arm_SO101.step | 2026-12-02 | `677a1a57efeddc439d97ebdc309b1c2853cfcb83f14c7d695c312fcf13a89713` | Apache-2.0 | present; gitignored, fetched by `python -m cad.vendor_fetch so101` |
| `so101/step/Upper_arm_SO101.step` (551437 B) | SO-101 follower arm model file | https://raw.githubusercontent.com/TheRobotStudio/SO-ARM100/main/STEP/SO101/Upper_arm_SO101.step | 2026-12-02 | `efa19a6dd2ccb459248500c76629cfa840630e7e15d9e146394d31da1525dd61` | Apache-2.0 | present; gitignored, fetched by `python -m cad.vendor_fetch so101` |
| `so101/step/Wrist_Roll_Follower_SO101.step` (870092 B) | SO-101 follower arm model file | https://raw.githubusercontent.com/TheRobotStudio/SO-ARM100/main/STEP/SO101/Follower_Specific/Wrist_Roll_Follower_SO101.step | 2026-12-02 | `b7f9d59f7991f425fff784eab07f0bf65471903dd6d6177e7cb109bebcd02b35` | Apache-2.0 | present; gitignored, fetched by `python -m cad.vendor_fetch so101` |
| `so101/step/Wrist_Roll_Pitch_SO101.step` (1203030 B) | SO-101 follower arm model file | https://raw.githubusercontent.com/TheRobotStudio/SO-ARM100/main/STEP/SO101/Wrist_Roll_Pitch_SO101.step | 2026-12-02 | `39c5e78647d471ab4e4328ec6d00f06ad90dc48a0b1ffe4baf1a951c1304f74b` | Apache-2.0 | present; gitignored, fetched by `python -m cad.vendor_fetch so101` |

## Fin-Ray gripper

The user's own download, kept out of git (`.gitignore`): the MakerWorld Exclusive License allows personal use only,
so neither the 3MF nor anything cut from it (STLs, STEPs, renders) is committed. Nothing reads it any more: the claw
gripper (`cad.claw`) replaced the Fin-Ray blades and `cad.finray` is gone, so a fresh clone needs no 3MF. The user's local
copy stays on disk, as a record.

| File | Part | Source | Downloaded | sha256 | License | Status |
|---|---|---|---|---|---|---|
| `finray/SO101_Fin-Ray_Gripper.3mf` (1548415 B) | SO101 Robot Arm Fin-Ray Gripper by GauravMM | MakerWorld design id `USb79c437c1394c3` | 2026-12-02 (by the user) | `8d124f8226e50da1bc47462f7dee930f6dbfc1aa9a8b8952ede28a113e959a3f` | MakerWorld Exclusive License (personal use; not re-shared: stays out of git) | user download; no longer read by the build |

## Jetson Orin Nano case

The user's own download, kept out of git (`.gitignore`: `cad/vendor/orin_case/`): the 3MF names no designer or licence,
and the repo is public, so neither it nor the magnet cover made from it is committed. `cad.jetson_case` reads it (its
size and sha256 checked against `jetson_case.SIZE` and `jetson_case.SHA256`), and the build writes the magnet cover
made from it beside the print STEPs, `cad/out/step/jetson_case_cover_x1.3mf` (gitignored too). The numbers measured
from it are `cad/params.py`'s `CASE_*`, so a clone without it still builds; the tests that need the mesh skip.

| File | Part | Source | Downloaded | sha256 | License | Status |
|---|---|---|---|---|---|---|
| `orin_case/Orin_nano_case_main.3MF` (59194 B) | "Orin_nano_case" cover ("main"), the Jetson Orin Nano dev kit's case | the user's download, `Orin_nano_case_main (1).3MF` (a PrusaSlicer 2.6 3MF) | 2026-12-06 (by the user) | `f9e736aa18e4a946c1a7b48b75f7ba6a72ff7e091f908fa5a0d4d40499866ce5` | unknown; not redistributed | the user's download, not in the repo (gitignored): copy it here. Read by `cad.jetson_case`; `python -m cad.jetson_case` makes the magnet cover from it, locally |

The case's base (`Orin_nano_case_bottom`) is not used: the deck replaces it.
