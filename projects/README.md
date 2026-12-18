# M9 & M10 · Robot arms and capstone projects

[M9](../docs/M09-Robot-Arms/README.md) · [M9 中文](../docs/M09-Robot-Arms/README_zh_CN.md) · [M10](../docs/M10-Integrated-Projects/README.md) · [M10 中文](../docs/M10-Integrated-Projects/README_zh_CN.md)

| Project | Offline entry point, run inside the project directory | Hardware interface |
| --- | --- | --- |
| [9.1 SO-101 pick and place](mobile_manipulation/scripts/arm_only.py) | `python scripts/arm_only.py` | Offline arm kinematics only |
| [10.1 Mobile manipulation](mobile_manipulation/) | `python scripts/replay.py` | RGB-D, SO-101 serial buses and chassis HTTP API |
| [10.2 Visual parking](visual_parking/) | `python scripts/replay.py` | Calibrated BEV, wheel feedback, ROS 2 and chassis HTTP API |

Use a separate environment for each project. The examples do not start any device services. Both M10 hardware integrations expect the existing J501 control service on loopback port 8765. Do not run two controllers at once.
