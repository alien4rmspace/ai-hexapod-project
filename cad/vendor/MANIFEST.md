# Vendor files

The STEP files in this folder stay out of git (`.gitignore`). Save each under the file name below.
Until a file is present, `cad.vendor_parts.load()` uses the datasheet box from
`cad/params.py` `VENDOR` in the same part frame and reports `from_step=False`.

| File | Part | Source | Downloaded | sha256 | License | Status |
|---|---|---|---|---|---|---|
| `STS3215_03a.step` (247082 B) | Feetech STS3215 servo (coxa, knee) | TheRobotStudio SO-ARM100: https://github.com/TheRobotStudio/SO-ARM100/blob/main/STEP/SO100/STS3215_03a.step | 2026-11-25 | `cacd717c2f22bec856fdace2c3bc9fa58084d54b6e70378eae90562f34df93ef` | Apache-2.0 | present; aligned, `STS3215_GEOM` measured from it |
| `jetson_orin_nano_devkit.step` | Jetson Orin Nano (Super) developer kit | NVIDIA Jetson Download Center (login needed): https://developer.nvidia.com/embedded/downloads | | | | pending: user download |
| `ldrobot_d500.step` | LDROBOT D500 lidar | "3D Model" link on Waveshare's D500 LiDAR Kit wiki page: https://www.waveshare.com/wiki/D500_LiDAR_Kit | | | | pending: user download |
| none | Feetech STS3250-C002 servo (femur) | no public STEP found | | | | placeholder: `STS3250_GEOM` seeded from the STS3215, unverified; awaits the STS3250-C002 spec drawing or caliper measurements |

When a pending file arrives:

1. Save it here under the name above (convert to STEP if it comes in another format) and fill in
   the date and sha256 (`sha256sum <file>`).
2. Set its `align` in `VENDOR` (`cad/params.py`) so the part frame has its origin at the
   bottom-face centre, +z up, and render it with `cad.render.render_png` to check.
3. Run `python -m pytest tests/cad/test_vendor_parts.py`; the STEP's size check stops skipping.
