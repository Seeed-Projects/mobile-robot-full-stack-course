# Mobile robot experiments

[← Back to showcase](README.md#robot-showcase) · **English** · [中文](LABS_CN.md)

[Camera systems](#camera-systems) · [AI perception](#ai-perception) · [Mapping and localization](#mapping-and-localization) · [Path planning](#path-planning) · [Language navigation](#language-navigation) · [Chassis control](#chassis-control)

Select a title for the lesson or an animation for a closer look.

## Camera systems

| [M2.1 · Camera sync](docs/M02-Fundamentals-of-Vision-Systems/2.1_GMSL2_Automotive-Grade_Multi-Camera_Integration/README_en_US.md) | [M2.3 · Lens correction](docs/M02-Fundamentals-of-Vision-Systems/2.3_Camera_Calibration/README_en_US.md) |
| :---: | :---: |
| [![Camera sync](assets/showcase/labs/02-array.webp)](assets/showcase/labs/02-array.webp) | [![Lens correction](assets/showcase/labs/03-undistort.webp)](assets/showcase/labs/03-undistort.webp) |
| `Hardware` Compare the clock readings across all four feeds. | `Replay` Follow the curved edges of the board as the lens distortion is corrected. |

| [M2.3 · Stereo rectification](docs/M02-Fundamentals-of-Vision-Systems/2.3_Camera_Calibration/README_en_US.md) | [M2.2 · Depth projection](docs/M02-Fundamentals-of-Vision-Systems/2.2_Depth_Cameras_and_3D_Visual_Perception/README_en_US.md) |
| :---: | :---: |
| [![Stereo rectification](assets/showcase/labs/04-stereo.webp)](assets/showcase/labs/04-stereo.webp) | [![Depth projection](assets/showcase/labs/05-depth.webp)](assets/showcase/labs/05-depth.webp) |
| `Illustration` Watch matching pixels line up along a horizontal row. | `Illustration` Project pixels from a synthetic room back into 3D. |

## AI perception

| [M4.2 · Multi-object tracking](docs/M04-AI-Vision-And-Edge-Acceleration/4.2_Multi-Object_Tracking/README_en_US.md) | [M4.4 · 6D pose](docs/M04-AI-Vision-And-Edge-Acceleration/4.4_Isaac_ROS_FoundationPose_and_Acceleration/README_en_US.md) |
| :---: | :---: |
| [![Multi-object tracking](assets/showcase/labs/07-tracking.webp)](assets/showcase/labs/07-tracking.webp) | [![6D pose](assets/showcase/labs/08-pose.webp)](assets/showcase/labs/08-pose.webp) |
| `Example` Track the IDs as two pedestrians cross. | `Replay` Orbit a single recorded frame in RViz to inspect the 3D box. |

**[M4.3 · Road segmentation](docs/M04-AI-Vision-And-Edge-Acceleration/4.3_Semantic_Segmentation_and_Drivable_Area_Analysis/README_en_US.md)**

[![Road segmentation](assets/showcase/labs/09-segment.webp)](assets/showcase/labs/09-segment.webp)

`Replay` Green marks predicted road pixels. Obstacle checks are still needed.

## Mapping and localization

| [M3.1 · LiDAR scans](docs/M03-LiDAR-and-Multi-Sensor-Fusion/3.1_LiDAR_Integration_and_Point_Cloud_Preprocessing/README_en_US.md) | [M3.4 · Localization drift](docs/M03-LiDAR-and-Multi-Sensor-Fusion/3.4_EKF_and_State_Estimation/README_en_US.md) |
| :---: | :---: |
| [![LiDAR scans](assets/showcase/labs/11-lidar.webp)](assets/showcase/labs/11-lidar.webp) | [![Localization drift](assets/showcase/labs/12-localization.webp)](assets/showcase/labs/12-localization.webp) |
| `Illustration` Each ray stops where it first meets a wall or object. | `Simulation` Compare EKF and SLAM estimates against simulation ground truth. |

| [M6.1 · Mapping trajectory](docs/M06-Localization-Navigation-and-Path-Planning/6.1_Nav2_Setup_and_Configuration/README_en_US.md) | [M5.4 · Semantic point clouds](docs/M05-3D-Reconstruction-and-SLAM/5.4_Semantic_Mapping_From_Geometry_to_Scene_Understanding/README_en_US.md) |
| :---: | :---: |
| [![Mapping trajectory](assets/showcase/labs/13-survey.webp)](assets/showcase/labs/13-survey.webp) | [![Semantic point clouds](assets/showcase/labs/14-semantics.webp)](assets/showcase/labs/14-semantics.webp) |
| `Simulation` Replay 571 poses in order on the final map. | `Illustration` Color objects by class in a synthetic point cloud. |

## Path planning

**[M6.2 · Three global planners](docs/M06-Localization-Navigation-and-Path-Planning/6.2_Global_and_Local_Path_Planning/README_en_US.md)**

[![Three global planners](assets/showcase/labs/15-search.webp)](assets/showcase/labs/15-search.webp)

`Example` Each frame expands the same number of nodes. Compare search area and path length. Playback time does not measure runtime.

| [M6.3 · An unmapped cone](docs/M06-Localization-Navigation-and-Path-Planning/6.3_Dynamic_Obstacle_Avoidance_and_Pedestrian_Prediction/README_en_US.md) | [M6.2 · Planned and estimated paths](docs/M06-Localization-Navigation-and-Path-Planning/6.2_Global_and_Local_Path_Planning/README_en_US.md) |
| :---: | :---: |
| [![An unmapped cone](assets/showcase/labs/16-detour.webp)](assets/showcase/labs/16-detour.webp) | [![Planned and estimated paths](assets/showcase/labs/17-stuck.webp)](assets/showcase/labs/17-stuck.webp) |
| `Simulation` In this run, MPPI went around the cone and DWB stalled. | `Simulation` The dashed line shows the initial route. Orange marks the detected cone. |

## Language navigation

| [M7.2 · Visual memory](docs/M07-Vision-Language-Navigation/7.2_Semantic_Grounding_and_Learned_VLN/README_en_US.md) | [M7.2 · Image coordinates](docs/M07-Vision-Language-Navigation/7.2_Semantic_Grounding_and_Learned_VLN/README_en_US.md) |
| :---: | :---: |
| [![Visual memory](assets/showcase/labs/18-memory.webp)](assets/showcase/labs/18-memory.webp) | [![Image coordinates](assets/showcase/labs/19-pointing.webp)](assets/showcase/labs/19-pointing.webp) |
| `Illustration` Keep recent detail alongside earlier views of the room. | `Illustration` Map the selected pixel to a grid cell. |

**[M7.2 · Waypoint composition](docs/M07-Vision-Language-Navigation/7.2_Semantic_Grounding_and_Learned_VLN/README_en_US.md)**

[![Waypoint composition](assets/showcase/labs/20-trajectory.webp)](assets/showcase/labs/20-trajectory.webp)

`Illustration` Each turn changes the direction of the next step.

## Chassis control

**[Gamepad control](hardware/robot_drivers/README_EN.md)**

[![Steering the robot with a gamepad](assets/showcase/07-teleoperation.webp)](assets/showcase/07-teleoperation.webp)

`REAL` Watch how the heading changes as the drive wheels turn at different speeds.

[Top](#mobile-robot-experiments) · [Back to the showcase](README.md#robot-showcase)
