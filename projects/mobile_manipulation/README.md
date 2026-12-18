# Mobile manipulation with SO-101

[9.1 English](../../docs/M09-Robot-Arms/9.1_SO101_Pick_and_Place/README_en_US.md) · [9.1 中文](../../docs/M09-Robot-Arms/9.1_SO101_Pick_and_Place/README_zh_CN.md) · [10.1 English](../../docs/M10-Integrated-Projects/10.1_Mobile_Manipulation/README_en_US.md) · [10.1 中文](../../docs/M10-Integrated-Projects/10.1_Mobile_Manipulation/README_zh_CN.md) · [All projects](../)

## Offline lab

Run from this directory on a computer with Python 3.10. Use a fresh virtual environment.

```bash
python3.10 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt pytest
```

### 9.1 · Check arm reach

[arm_only.py](scripts/arm_only.py) checks three left-arm poses from a corrected target in metres, without starting the app or connecting to a chassis. Try `python scripts/arm_only.py --xyz 0.90 0.14 0.05` to see the first check fail.

```bash
python scripts/arm_only.py
```

### 10.1 · Replay the approach and inspect the simulator

```bash
python scripts/replay.py
python -m pytest -q tests
bash scripts/start.sh
```

Visit <http://127.0.0.1:8791/> to inspect the simulated arms. Ctrl+C exits. The camera stays off in simulation. The replay does not require a server, ROS, a model download or a USB device.

[approach.json](examples/approach.json) provides two synthetic observations in metres in the URDF `mount_plane` frame. In [replay.py](scripts/replay.py), the detector and final arm command are stand-ins. The actual [approach loop](src/app.py), [simulated odometry](src/chassis_client.py) and [inverse kinematics](src/kinematics.py) process the observations. Look for `sim_x_m = 0.33` and `grasp_preview`. Success here means the target passed the reachability check. The preview cannot verify grip or clearance.

## J501 integration

Use a separate Jetson environment. The board snapshot used LeRobot 0.7.1 with Feetech support, PyTorch 2.11.0, torchvision 0.26.0, Ultralytics 8.4.244, NumPy and OpenCV. Keep the board's compatible CUDA and OpenCV builds. For a direct Gemini 2 connection install the Orbbec Python SDK (`pyorbbecsdk`, board distribution `pyorbbecsdk2` 2.1.3). If a running M7 camera service already owns the device, choose `--camera-source socket` to read its aligned RGB-D frames.

1. Obtain `yolo26n-seg.pt` from the [Ultralytics model release](https://github.com/ultralytics/assets/releases). Put it in `models/` or pass an absolute path via `--yolo-model`. The recorded file has SHA-256 `361fbfabab285c3237700b6bb91d7ecfa602cd945fffda8dbe1242829b71e73f`. Check the model terms before redistribution.
2. Match the two serial ports and [calibration files](config/README.md) to the physical arms. Check the [20 mm camera mount](models/dual_so101_gemini2_20mm.urdf), joint limits, gripper offsets, rest and drop poses in [robot_controller.py](src/robot_controller.py) on your setup. These poses and offsets are specific to the demonstration.
3. For mobile grasping, the existing chassis service must supply `GET /api/state` including fresh wheel odometry, control leases via `/api/control/{acquire,heartbeat,release}`, and `/api/drive/{command,stop,emergency-stop}`. The default origin is `http://127.0.0.1:8765`. A generic velocity topic alone is insufficient.
4. Run only with an operator at the stop control, the base secured for initial checks and a clear arm workspace. Verify each arm and the RGB-D overlay before enabling an approach. Connecting to hardware can energize actuators. Shutdown may fold the arms if torque is active.

```bash
bash scripts/start.sh --hardware --camera-source sdk \
  --left-port /dev/ttyACM0 --right-port /dev/ttyACM1 \
  --left-calibration config/left.json --right-calibration config/right.json
```

Keep the page on loopback. Use **运行 YOLO 识别** to review detections, side and reachability. **直接抓取** commands an arm. **底盘靠近+抓取** can move the base and then the arm. Do not use either control during inspection. A latched emergency stop requires an on-site check and manual reset. Never run the parking service as a second controller.

## Source and notices

- [RGB-D input](src/camera_rgbd.py) and [mask geometry](src/yolo_grasp.py) convert observations into targets.
- [Controller](src/robot_controller.py) drives the joints and gripper. [Web UI](web/index.html) displays the URDF and controls.
- The board model directory includes its [Apache 2.0 notice](models/LICENSE). The [Three.js files](web/vendor/LICENSE) retain their MIT notice. Check the provenance of the individual meshes before publishing a derivative. Model weights, SDK binaries, logs and motor calibration files are excluded.
