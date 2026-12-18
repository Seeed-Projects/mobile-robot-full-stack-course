# 10.1 Mobile manipulation with SO-101

**English** | [中文](README_zh_CN.md) · [M10 capstone projects](../README.md) · [Source code](../../../projects/mobile_manipulation/)

The camera can already see the toy banana on the other side of the fence. Where should the base stop so the gripper can reach over the fence, pick up the banana and put it in the tray?

![The base draws up to the fence beside the toy banana](assets/images/approach.gif)

*Figure 10.1-1. Watch the gap between the frame and the fence as the arm starts to reach out.*

## Learning objectives and prerequisites

In [9.1](../../M09-Robot-Arms/9.1_SO101_Pick_and_Place/README_en_US.md) the banana was already within reach. Now the base has to move first. In Section 3, use two observations to work out how far the base traveled and when the arm can take over.

## 1. Where should the base stop?

![The base approaching the fence with both arms and the tray visible](assets/images/approach.jpg)

*Figure 10.1-2. Compare the distance to the fence with the height the gripper must clear.*

The [approach routine](../../../projects/mobile_manipulation/src/app.py) checks two conditions. Can the assigned arm reach the target? Is its forward coordinate `x` at most 25 cm from the mounting frame origin? When both hold, the base finishes its approach and the arm checks the grasp poses.

## 2. Why measure again after every move?

If the target is still out of position, the controller aims for `x = 0.19 m` and `y = 0.025 m`. These values depend on where the camera and arms sit on this robot.

- If the target is off to one side, the base turns first. The camera measures the target again before the controller calculates travel distance.
- For a longitudinal error over 2.5 cm, the base adjusts its position using wheel feedback. The camera takes another reading once the base stops.
- The loop allows up to three adjustments. It ends the attempt if the target disappears or the handoff conditions still fail.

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

## 4. Watch the handoff on the robot

![Both arms in the 3D viewer with RGB-D input and controls](assets/images/workspace.jpg)

*Figure 10.1-3. Inspect the camera views at lower left and the detection and arm controls at right.*

1. Follow the [integration guide](../../../projects/mobile_manipulation/README.md#j501-integration) to check both serial ports, their calibration files, the Gemini 2 and the chassis service. Secure the base for initial checks. Clear the arm workspace and keep an operator at the stop control.
2. Select **运行 YOLO 识别** (run detection). Check the object, assigned arm and depth. Keep just one target of that class in view to avoid selecting another instance after a move.
3. Check fence clearance and the drop pose over the tray. With the base free to move, the path clear and an operator at the stop control, select **底盘靠近+抓取** (approach and grasp). This command moves the physical base and arm.

## 5. Check the result

| When | What to check |
| --- | --- |
| Before the base moves | Record the target class, forward distance and assigned arm. |
| After the base stops | Verify that the wheels have stopped and the new detection shows the same object. If it disappears, check the image edges and possible occlusion by the arm. |
| When the arm takes over | The base should stay still as the gripper clears the fence and drops the object into the tray. If the fingers close on air, revisit the grasp point and height in [9.1](../../M09-Robot-Arms/9.1_SO101_Pick_and_Place/README_en_US.md). |

[Next · 10.2 Vision-guided reverse parking](../10.2_Vision_Based_Parking/README_en_US.md)
