# 2026lle 穿戴外骨骼平地步行

本项目用 Gazebo Fortress 模拟一名虚拟受试者穿戴 2026lle 下肢外骨骼走平路。MATLAB 通过 ROS 2 Humble 发送左右髋、膝、踝的周期目标角，面板同步显示控制器目标与六个机械关节的实际角度。模型保留骨盆姿态、侧向和垂向辅助。

云电脑需要图形桌面、ROS 2、Gazebo、MATLAB 和 ROS Toolbox。安装、启动和核验步骤见[云电脑部署说明](ops/README.md)。尺寸、关节符号、步态表和对照试验见[模型与操作说明](level-walk/README.md)。

## 查看已完成的试验

| 文件 | 用途 |
|---|---|
| [MATLAB 实验存档](level-walk/results/matlab-angles/2026lle_wearer_walk_angles.mat) | 包含实际发送的 21 行步态表、全轮 21.5 秒的六轴目标角与反馈角、足底接触和验证结果。 |
| [已发送角度表](level-walk/results/matlab-angles/cycle_sent.csv) | 角度以度为单位，0% 和 100% 表示一个周期的同一姿态，膝屈曲取负。 |
| [MATLAB 面板截图](level-walk/results/matlab-angles/control_panel.png)与[六关节曲线](level-walk/results/matlab-angles/joint_tracking.png) | 查看用户可编辑的角度表及跟踪效果。 |
| [同时间戳曲线数据](level-walk/results/matlab-angles/joint_tracking.csv)、[跟踪验证](level-walk/results/matlab-angles/panel_test.json)和[足底接触核验](level-walk/results/matlab-angles/ground_check.json) | 在修改右膝目标的稳态 8 秒内，取得 200 对目标与反馈，右膝跟踪均方根误差约 0.60°。骨盆前进 2.279 m，左右单脚支撑切换 9 次。 |
| [Gazebo 行走回放](level-walk/results/wearer-level-walk.gif)与[原步态报告](level-walk/results/report.json) | 记录内置步态作为基准。 |

这些结果来自 Windows MATLAB R2023b 与本机 Ubuntu 22.04 虚拟机的已完成试验。云端重跑后的动态结果请按新生成的仿真时间、控制记录和接触记录评估。

## 模型来源与历史场景

`2026lle/lle/urdf` 和 `2026lle/lle/meshes` 保存了原始机械模型。上游文档列出了 UKMFKABRR 的三个 ROS 1 源项目及原作者署名，所述旧版演示和图片属于上游完整项目。[原始项目说明](2026lle/README.md)

[历史场景 SDF](level-walk/results/level_walk.sdf) 是本地试验生成的字节级副本，网格 URI 指向当时虚拟机的目录。云端启动器会根据当前仓库中的网格重新生成 SDF。历史 SDF 的 SHA-256 为 `b9b5bf9fe7887a8db4974cf937a081ccdc521443718ec8226bb3dafb3b3c2924`，MATLAB 存档的 SHA-256 为 `886773f612274ebc361753bbb077c65708f238dc6c3976b4087e52b7eb4fca26`。
