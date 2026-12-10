# M8 Active Vision Experiment Code

This directory contains the 8.1 pan-tilt control and YOLO26 banana-tracking experiment. The scripts match the version tested on the Jetson at `192.168.3.200`; tuning and closed-loop stability still depend on the particular setup.

## Files

- `gimbal_move.py`: send absolute pan and tilt target angles to the C06 controller.
- `active_gimbal_tracking.py`: YOLO26 banana detection, preview, and optional gimbal tracking.

## Setup

Python 3.10+, OpenCV with V4L2 and GUI support, NumPy, and ONNX Runtime are required. On the tested Jetson, a virtual environment can reuse the installed OpenCV:

```bash
python3 -m venv --system-site-packages .venv
.venv/bin/python -m pip install onnxruntime
mkdir -p models
curl -fL -o models/yolo26n.onnx https://github.com/ultralytics/assets/releases/download/v8.4.0/yolo26n.onnx
```

The model is downloaded separately and is not included in this directory. Refer to Ultralytics for its model license. Ensure the installed NumPy version is compatible with the Jetson's OpenCV build.

Connect and power the C06 board and set it to USART mode with its User button. The tested serial port is `/dev/ttyACM0`, and the user needs write permission. The tested RGB camera is `/dev/video10`; video node numbers can change after reconnecting devices.

## Run

From this directory, on a graphical desktop or with X11 forwarding:

```bash
.venv/bin/python active_gimbal_tracking.py --confidence 0.25
```

The default is preview-only; press `q` or Esc to exit. After checking the detection and the motion area, set the initial target and enable tracking:

```bash
.venv/bin/python gimbal_move.py 40 120
.venv/bin/python active_gimbal_tracking.py --actuate --port /dev/ttyACM0 --confidence 0.25
```

The initial target values and axis mapping are specific to the original physical assembly: horizontal increase turns the camera left, and tilt increase points it down. The C06 channels are swapped in these scripts. Verify direction, safe mechanical limits, and the camera and serial ports on a different assembly before enabling motion. The controller reports target values, not measured servo positions.

The tracking defaults use a nonlinear proportional controller with EMA filtering, a deadband, and a speed limit. Stop tracking if oscillation occurs; reduce `--kp` or `--max-speed` and retest. The speed and initial position have not been validated on every installation. When the target is lost, the program retains the last commanded position.
