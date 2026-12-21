# M9 机械臂操作

[English](README.md) | **中文** · [返回课程目录](../../README_CN.md#课程目录)

## [9.1 SO-101 机械臂抓取与放置](9.1_SO101_Pick_and_Place/README_zh_CN.md)

夹爪合上了，香蕉模型却还留在草垛上。是深度读错了，还是夹爪没降到位？这一节先看相机拍到的彩色图和深度图，再把抓取动作拆开，逐步检查夹爪的位置。

![SO-101 从草垛上取回香蕉模型](../../assets/showcase/07-so101-grasp.gif)

只用电脑就能完成[离线练习](../../projects/mobile_manipulation/scripts/arm_only.py)。改一改目标的远近和高度，看看机械臂在哪一步够不着。

后续计划介绍手眼标定、MoveIt 2、Pinocchio 和 GraspNet 抓取。

## 参考学习：让机械臂从示范中学习抓取

在 9.1 的离线练习里，你把香蕉放远了一点，观察夹爪还能不能够到它。换个思路，如果请人操纵机械臂，从几个不同的位置取回香蕉，怎样才能让机器人从这些示范中学会抓取？

[Seeed Studio 的 reBot Arm 与 NVIDIA Isaac 实战课程](https://www.seeedstudio.com/sim-to-real-with-seeed-rebot-and-nvidia-isaac) 以 reBot Arm B601 RS 为例，介绍如何用 LeRobot 记录遥操作示范，训练视觉语言动作（VLA）模型，再把模型部署到 Jetson 上。打开课程后，点击 **CN** 可切换到中文。

| 想了解的问题 | 推荐阅读 |
| --- | --- |
| 一次抓取示范要记录什么？ | 先看 3.1，了解怎样把相机画面、关节状态和操作者的动作按时间对应起来。 |
| 怎样利用仿真补充实机数据？ | 阅读 1.3 和 3.4～3.5，了解从仿真到现实（Sim-to-Real）的难点，以及如何用 Isaac Sim 采集示范、用 Cosmos Transfer 改变场景外观。 |
| 如何检验机械臂学会了抓取？ | 阅读 3.2～3.3，了解 GR00T 1.7 策略的训练与实机评估。第 4 章进一步介绍如何在 Jetson 上用 TensorRT 运行模型。 |

读完 3.1，回看上面的动图，试着找出夹爪开始闭合的那一帧。单看画面，你能判断夹爪离草垛还有多高吗？如果再给你同一时刻的深度图和关节角度，你会怎样检查夹爪是否降到了抓取位置？
