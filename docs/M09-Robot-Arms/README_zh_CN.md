# M9 机械臂操作

[English](README.md) | **中文** · [返回课程目录](../../README_CN.md#课程目录)

## [9.1 SO-101 机械臂抓取与放置](9.1_SO101_Pick_and_Place/README_zh_CN.md)

夹爪合上了，香蕉模型却还留在草垛上。是深度读错了，还是夹爪没降到位？这一节先看相机拍到的彩色图和深度图，再把抓取动作拆开，逐步检查夹爪的位置。

![SO-101 从草垛上取回香蕉模型](../../assets/showcase/07-so101-grasp.gif)

只用电脑就能完成[离线练习](../../projects/mobile_manipulation/scripts/arm_only.py)。改一改目标的远近和高度，看看机械臂在哪一步够不着。

后续计划介绍手眼标定、MoveIt 2、Pinocchio 和 GraspNet 抓取。
