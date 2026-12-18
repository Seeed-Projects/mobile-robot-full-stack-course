# 9.1 Pick and place with SO-101

**English** | [中文](README_zh_CN.md) · [M9 robot arms](../README.md) · [Offline exercise](../../../projects/mobile_manipulation/scripts/arm_only.py)

Watch the fingers as the gripper descends. They need to land on either side of the toy banana. Once they close, the arm has to lift the banana high enough to clear the fence.

![An SO-101 lifts the banana over the fence and places it in the tray](../../../assets/showcase/07-so101-grasp.gif)

*Figure 9.1-1. The camera sits between two SO-101 arms. One arm performs the pick from a fixed mounting position.*

## Learning objectives and prerequisites

- Locate an object using color and depth images.
- Check whether the gripper can hover, descend and lift.
- Use the recording to spot where a pick can fail.

[Camera calibration](../../M02-Fundamentals-of-Vision-Systems/2.3_Camera_Calibration/README_en_US.md) and [M4 object detection](../../M04-AI-Vision-And-Edge-Acceleration/README.md) provide useful background. Section 3 runs without a robot.

## 1. Locate a grasp point

![A Gemini 2 color image and its aligned depth view](assets/images/rgbd.jpg)

*Figure 9.1-2. The Gemini 2 captures color on the left and depth on the right. Some pixels have no usable depth.*

A bounding box can include straw, fence posts and gaps. We use YOLO to segment the banana and look for depth readings inside its outline.

| Camera frame | YOLO segmentation |
| :---: | :---: |
| ![RGB crop from the camera recording](assets/images/banana.png) | ![The segmented banana above the fence](assets/images/annotated.png) |

*Figure 9.1-3. We ran the robot’s YOLO26n-seg weights offline on the image at left. The score of 0.93 measures detection confidence for this frame. It tells us nothing about grip stability.*

The [vision code](../../../projects/mobile_manipulation/src/yolo_grasp.py) starts with a 5 × 5 window around the center of the target. It prefers the median of valid depth readings inside the mask. When there are too few, it checks nearby pixels, expands to 9 × 9 and then 15 × 15, and finally falls back to the median across the target.

For a rectified image, let `(u, v)` be the target pixel and `fx, fy, cx, cy` the camera intrinsics. The point in camera coordinates is

```text
X = (u - cx) × Z / fx
Y = (v - cy) × Z / fy
Z = depth in metres
```

The camera sits between the arms. The [URDF](../../../projects/mobile_manipulation/models/dual_so101_gemini2_20mm.urdf) describes its position relative to the mounting plane, `mount_plane`. Check this transform if you move the camera bracket. Even an accurate mask can lead to a consistent miss if the mount has shifted.

## 2. Which positions must the gripper reach?

In the mounting frame, `x` points forward, `y` left and `z` up. The camera measures a point on the surface of the object. To bring the fingers down on either side, the [controller](../../../projects/mobile_manipulation/src/robot_controller.py) adjusts that point using offsets for the selected arm.

Suppose the corrected grasp point is 5 cm above the mounting plane. The open gripper hovers 6 cm above that point, descends to close around the object, then lifts it 8 cm. The three heights are **11, 5 and 13 cm**.

The [inverse kinematics solver](../../../projects/mobile_manipulation/src/kinematics.py) finds joint angles for each position and uses them as the starting point for the next one. Checking all three before moving catches cases where the arm can reach the object but cannot lift it.

## 3. Offline exercise: move the banana farther away

Start at the repository root. This exercise uses the left arm model and needs no camera, serial device or running service.

```bash
cd projects/mobile_manipulation
python3.10 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
python scripts/arm_only.py
```

The default target `(0.18, 0.14, 0.05)` is a teaching example in metres with offsets already applied. The coordinates are independent of the recording.

| Output | Height | Motion to check |
| --- | ---: | --- |
| `hover` | 11 cm | Hold the open gripper above the object |
| `grasp` | 5 cm | Descend and close the fingers |
| `lift` | 13 cm | Raise the object |

All three checks should report `OK`. Move the target to 90 cm forward, keeping its lateral position and height unchanged.

```bash
python scripts/arm_only.py --xyz 0.90 0.14 0.05
```

The first line now reads `hover` and `UNREACHABLE`. The arm cannot reach the starting position above the banana, so the exercise stops. Try a few intermediate distances. How far out can the arm still reach all three positions at these heights?

## 4. Check the pick and placement on video

| Approach | Placement |
| :---: | :---: |
| ![Gripper descending toward the banana](assets/images/grip.jpg) | ![Arm carrying the banana back over the tray](assets/images/place.jpg) |

After lifting the object, the arm moves to a preset pose above the tray, opens the gripper and folds back. The exercise checks joint angles at three positions. Watch the video to verify that the banana stays between the fingers, clears the fence and lands in the tray.

| Symptom | First check |
| --- | --- |
| Detection without a grasp point | Inspect depth coverage and RGB-to-depth alignment. |
| Repeated misses in one direction | Check the camera transform, joint zeros and per-arm offsets. |
| The gripper closes on air | Check descent height from the side, wrist orientation and finger spacing. |

[Next · 10.1 Mobile manipulation](../../M10-Integrated-Projects/10.1_Mobile_Manipulation/README_en_US.md)
