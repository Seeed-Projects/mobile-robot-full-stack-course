# Vision-guided reverse parking

[10.2 English](../../docs/M10-Integrated-Projects/10.2_Vision_Based_Parking/README_en_US.md) · [中文讲义](../../docs/M10-Integrated-Projects/10.2_Vision_Based_Parking/README_zh_CN.md) · [All projects](../)

## Offline lab

Run from this directory on a computer with Python 3.10.

```bash
python3.10 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt pytest
python scripts/replay.py
python -m pytest -q
```

The [replay](scripts/replay.py) has two independent inputs. Part A reconstructs a preview using the [saved corners](dashboard/replay/slot.json) and an assumed depth. Compare them with the [source frame](dashboard/replay/slot.jpg). Part B reads a [supervised stop](examples/supervised-stop.json) from a different run, with session IDs, device data and images removed. Expect `ready` with unverified clearance in A, then `stopped` and `verified = False` in B. No ROS graph, credentials or chassis service is needed.

## J501 integration

Keep the desktop virtual environment separate from the ROS 2 Humble Python environment. On the J501, use system Python with ROS 2 Humble, colcon, NumPy, OpenCV, SciPy, PyYAML and the ROS dependencies listed in [package.xml](src/automatic_parking/package.xml).

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select automatic_parking --symlink-install
source install/local_setup.bash
```

The package includes an optional [ROS graph smoke test](tools/smoke_replay.sh) with synthetic sensors and simulated odometry. Run it in isolation on an unused ROS domain 75. It exercises a separate replay topic. Do not bridge it to the vehicle.

For supervised use, the robot must already provide both local services below. The repository contains the parking application and its adapters. It does not install the vehicle services.

| Service | Required data |
| --- | --- |
| BEV workbench, loopback port 18090 or 8090 | `/api/status`, `/api/bev-stream?mode=edge_preview`, `/api/bev?mode=edge_owner` and `/api/bev?mode=mask`. Check calibration, frame age, camera coverage and revision. |
| Chassis, loopback port 8765 | `/api/state`, fresh wheel positions and sequence, lease acquisition and heartbeat, stop and command endpoints as used by [parking_drive.py](tools/parking_drive.py). |

The [geometry template](config/parking_geometry.json) starts in shadow mode. Leave unmeasured fields empty. Verify the actual footprint, bay dimensions, wheel calibration, stopping distance and camera coverage before any field test. A 490 mm frame alone does not describe an equipped vehicle. Site surveys and hardware-specific calibration files are excluded. Keep autonomous operation disabled.

```bash
bash scripts/start.sh --hardware --workbench-port 8090
```

Use an isolated instance, not a second copy on a running vehicle. Inspect <http://127.0.0.1:18092/> locally. Choose **视觉泊车 · 现场监护**, select the entry edge and compare the preview with the physical bay. Keep an operator at the emergency stop. Do not initiate motion if the preview or a status check is wrong. Stop and inspect the vehicle if a boundary disappears. Confirm all four chassis corners in person. Press Ctrl+C after the robot is stationary and control has been released.

## Reading the code

- [Ground coordinates](tools/ground_scene.py) align BEV frames and wheel feedback. [Bay observations](tools/bay_observation.py) check visible edges and dimensions.
- [Dashboard](tools/parking_dashboard.py) selects the observed bay. [Supervised planner](tools/parking_dec07/) and [execution](tools/parking_drive.py) share the selected geometry.
- [ROS package](src/automatic_parking/) contains the preview planner, perception nodes, controller and tests. [Web client](dashboard/) renders the video and route.
