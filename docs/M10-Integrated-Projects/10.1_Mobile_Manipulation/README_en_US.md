# 10.1 Mobile manipulation with SO-101

**English** | [中文](README_zh_CN.md) · [M10 capstone projects](../README.md) · [Source code](../../../projects/mobile_manipulation/)

The camera can already see the toy banana on the other side of the fence. Where should the base stop so the gripper can reach over the fence, pick up the banana and put it in the tray?

![An SO-101 lifts the banana over the fence and places it on the robot](../../../assets/showcase/07-so101-grasp.gif)

*Figure 10.1-1. The robot carries two SO-101 arms. One arm performs this pick and place.*

## Learning objectives and prerequisites

- Locate an object relative to the robot using color and depth images.
- Check whether an arm can reach the object within its joint limits.
- Trace the steps from driving closer and measuring again to grasping and placing.

[Camera calibration](../../M02-Fundamentals-of-Vision-Systems/2.3_Camera_Calibration/README_en_US.md) and [M4 object detection](../../M04-AI-Vision-And-Edge-Acceleration/README.md) provide useful background. Section 3 runs without a robot.

## 1. Locate a grasp point

![A Gemini 2 color image and its aligned depth view](assets/images/rgbd.jpg)

*Figure 10.1-2. The Gemini 2 captures color on the left and depth on the right. Some pixels have no usable depth.*

A bounding box can include straw, fence posts and gaps. We use YOLO to segment the banana and look for depth readings inside its outline.

| Camera frame | YOLO segmentation |
| :---: | :---: |
| ![RGB crop from the camera recording](assets/images/banana.png) | ![The segmented banana above the fence](assets/images/annotated.png) |

*Figure 10.1-3. We ran the robot’s YOLO26n-seg weights offline on the image at left. The score of 0.93 measures detection confidence for this frame. It tells us nothing about grip stability.*

The [vision code](../../../projects/mobile_manipulation/src/yolo_grasp.py) starts with a 5 × 5 window around the center of the target. It prefers the median of valid depth readings inside the mask. When there are too few, it checks nearby pixels, expands to 9 × 9 and then 15 × 15, and finally falls back to the median across the target.

For a rectified image, let `(u, v)` be the target pixel and `fx, fy, cx, cy` the camera intrinsics. The point in camera coordinates is

```text
X = (u - cx) × Z / fx
Y = (v - cy) × Z / fy
Z = depth in metres
```

The camera sits between the arms. The [URDF](../../../projects/mobile_manipulation/models/dual_so101_gemini2_20mm.urdf) describes its position relative to the mounting plane, `mount_plane`. Check this transform if you move the camera bracket. Even an accurate mask can lead to a consistent miss if the mount has shifted.

## 2. Decide when the base should move

![The base approaching the fence with both arms and the tray visible](assets/images/approach.jpg)

*Figure 10.1-4. Compare the distance to the fence with the height the gripper must clear.*

Targets on or left of the image centerline go to the left arm. Targets to the right go to the right arm. The [inverse kinematics solver](../../../projects/mobile_manipulation/src/kinematics.py) searches for joint angles that place the gripper at the target within the joint limits.

In [run_mobile_grasp](../../../projects/mobile_manipulation/src/app.py), the base turns to center an off-axis target and adjusts the distance along its forward axis. **Detect the object again after each move.** The object stayed still, but its coordinates relative to the robot changed. The loop allows up to three corrections and stops if the target disappears or remains out of reach.

## 3. Offline exercise: move closer

Use Python 3.10 and start at the repository root.

```bash
cd projects/mobile_manipulation
python3.10 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
python scripts/replay.py
```

The [sample](../../../projects/mobile_manipulation/examples/approach.json) contains two synthetic observations in metres. The numbers illustrate the handoff between the base and the arm and are independent of the video.

| Observation | Mounting plane (x, y, z) | Within reach of the left arm? |
| --- | --- | --- |
| First detection | (0.52, 0.025, 0.04) | No |
| After a simulated 0.33 m advance | (0.19, 0.025, 0.04) | Yes |

Look for `sim_x_m` of `0.33` and a final stage of `grasp_preview`. The example runs the approach loop and inverse kinematics with simulated wheel odometry. It stops before issuing a grasp command.

Copy the JSON file, keep only the first observation and run `python scripts/replay.py your-file.json`. The robot loses the target after moving because there is no second observation. The first position is now stale.

## 4. Pick and place on hardware

![Both arms in the 3D viewer with RGB-D input and controls](assets/images/workspace.jpg)

*Figure 10.1-5. Inspect the camera views at lower left and the detection and arm controls at right.*

1. Follow the [integration guide](../../../projects/mobile_manipulation/README.md#j501-integration) to check both serial ports, their calibration files, the Gemini 2 and the chassis service. Secure the base for initial checks. Clear the arm workspace and keep an operator at the stop control.
2. Select **运行 YOLO 识别** (run detection). Check the object, assigned arm and depth. Keep just one target of that class in view to avoid selecting another instance after a move.
3. Check fence clearance and the drop pose over the tray. Once the area is clear, use **直接抓取** for a reachable object or **底盘靠近+抓取** to try the mobile approach. Both controls trigger physical motion.
4. Follow the [arm controller](../../../projects/mobile_manipulation/src/robot_controller.py) as it opens the gripper, hovers, descends, closes, lifts, moves over the tray, releases and folds the arm.

| Approach | Placement |
| :---: | :---: |
| ![Gripper descending toward the banana](assets/images/grip.jpg) | ![Arm carrying the banana back over the tray](assets/images/place.jpg) |

## 5. Check the result

Verify that the base stops before the arm reaches out. Watch the object lift off the straw, clear the fence and land in the tray. A completed joint sequence alone cannot confirm these outcomes.

| Symptom | First check |
| --- | --- |
| Detection without a grasp point | Inspect depth coverage and RGB-to-depth alignment. |
| Repeated misses in one direction | Check the camera transform, joint zeros and per-arm offsets. |
| The gripper closes on air | Check descent height from the side, wrist orientation and finger spacing. |
| The target disappears after approach | Look for occlusion or a target outside the field of view before measuring again. |

[Next · 10.2 Vision-guided reverse parking](../10.2_Vision_Based_Parking/README_en_US.md)
