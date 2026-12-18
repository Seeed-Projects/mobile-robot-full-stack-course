# M10 · Integrated projects

[Course guide](../docs/M10-Integrated-Projects/README.md) · [中文讲义](../docs/M10-Integrated-Projects/README_zh_CN.md)

| Project | Offline entry point, run inside the project directory | Hardware interface |
| --- | --- | --- |
| [Mobile manipulation](mobile_manipulation/) | `python scripts/replay.py` | RGB-D, SO-101 serial buses and chassis HTTP API |
| [Visual parking](visual_parking/) | `python scripts/replay.py` | Calibrated BEV, wheel feedback, ROS 2 and chassis HTTP API |

Use a separate environment for each project. The examples do not start any device services. Both hardware integrations expect the existing J501 control service on loopback port 8765. Do not run two controllers at once.
