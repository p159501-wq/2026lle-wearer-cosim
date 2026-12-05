# 2026lle 人体穿戴外骨骼平地行走

## 打开仿真

请按云端部署说明在 Ubuntu 图形桌面构建并启动 ROS 2 Humble 和 Gazebo Fortress，再打开同一台云电脑上的 MATLAB。默认步行指令持续 18 个仿真秒，包含起步和减速，结束后保持站立。窗口左下角可以暂停和继续物理仿真。[云电脑部署说明](../ops/README.md)

## 尺寸、穿戴和驱动

| 部位 | 数值与建模方式 |
|---|---|
| 原始外骨骼 | 直接读取 2026lle 包的 URDF/Xacro 和七个未缩放的 STL，保留各段原点、轴向、质量、惯性、关节偏置及左右不对称；解除原悬挂台的世界固定关节。 |
| 机械髋、膝、踝 | 机械髋两侧轴架间距 0.520 m，右/左髋至膝的垂向尺寸分别为 0.410/0.409 m，膝至踝均为 0.403 m。 |
| 虚拟受试者 | 质量假设为 65 kg，中立站高约 1.72 m。解剖髋中心间距按 0.270 m 构造，腿位于机械侧架内侧。左右轴线对应安装，人体与外架之间采用刚性耦合。 |
| 鞋与地面 | 鞋长 0.250 m，鞋底最低面位于对应踝轴下方 0.102 m。左右鞋各有接触传感器。重力为 9.81 m/s²，平地接触摩擦系数为 0.9，积分步长为 1 ms。 |
| 自由度 | 骨盆相对地面自由运动，左右髋、膝、踝和左右肩均由力矩驱动。双臂在肩部往复摆动，手与前臂跟随同侧上臂。 |
| 助力 | 机械髋膝驱动限幅 30 N·m，踝为 10 N·m。简化人体主动关节力矩另外记录。默认骨盆前向牵引为零；骨盆保留有限的横向与姿态稳定、垂向支撑。 |

人体分段质量、惯量和主动驱动能力采用简化假设，适用范围是虚拟穿戴和台架级步态研究。模型没有采集真人尺寸、肌电、肌腱特性或绑带压力。足底接触由 Gazebo 物理引擎计算。报告中的总垂向地面反力按整机质心动量平衡估算，单位为 N，涵盖全部碰地部位。

## 在 ROS 2 Humble 中复现

云端安装和首次启动命令见部署说明。穿戴场景默认使用 ROS 域 `43` 和 Gazebo 传输分区 `lle_wearer_level_walk`。重新生成场景时，`source` 参数指向本库中的 `2026lle/lle` 模型目录。[云电脑部署说明](../ops/README.md)

可在启动前设置 `LLE_WALK_SPEED`（默认 0.30 m/s）、`LLE_WALK_PERIOD`（完整步态周期 1.60 s）、`LLE_WALK_CLEARANCE`（抬足指令 0.095 m）和 `LLE_WALK_DURATION`（默认 18 s）。`LLE_WALK_PELVIS_ASSIST=0` 将骨盆外部辅助力及力矩全部关闭，适合做依赖性对照。模型对照应保持相同的尺寸、初始状态、地面、步态和评价窗口。

## 查看原始数据

第 4–12 个仿真秒内，髋部前进 2.299 m，平均速度为 0.287 m/s，左右单脚支撑切换 9 次。右、左脚最大离地高度分别为 8.94 cm 和 8.79 cm，躯干最大倾角为 2.40°。这段时间内骨盆前向辅助力为 0 N，垂向辅助力平均为 74.6 N。关闭全部骨盆辅助后，同一模型在相同工况下跌倒。

- `results/wearer-level-walk.gif` 为本机 Gazebo 窗口实录，展示第 3.5–7.7 个仿真秒。每推进 0.10 个仿真秒采一帧，共 43 帧，接收到的 ROS 时钟值保存在 `results/frame-times.csv`。每次图形试验在来宾的 `~/lle-level-walk-runs/` 下另建带时间戳的目录。
- `results/contact.csv` 含仿真时间、髋部世界位置、躯干倾角、左右鞋底实际接触、鞋底高度和接触点滑速。
- `results/control.csv` 含骨盆辅助力与力矩、六个髋膝踝关节的参考和反馈、人体与外骨骼各自的驱动力矩，以及肩摆动记录。角度单位为 rad。
- `results/report.json` 给出采样时间、验证阈值、单脚/双脚支撑、足底打滑、穿透量及适用条件。`results/without-pelvis-assist.json` 是取消骨盆辅助的对照报告。

## 在 MATLAB 输入髋、膝、踝目标角度

先在同一图形桌面启动 Gazebo 场景，再在 MATLAB 将当前文件夹切换到本仓库根目录，运行：

```matlab
addpath(fullfile(pwd,'level-walk','matlab'))
wearer_walk_panel(43)
```

1. 等窗口底部出现 Gazebo 仿真时间。左侧表格每行代表一个步态相位，从 0% 到 100% 共 21 行。右、左髋膝踝六列使用模型的机械关节角度，单位为度。膝屈曲取负值。一个周期为 1.60 s。
2. 双击数值、输入目标角度，按 Enter，再点 **应用角度并行走**。0% 和 100% 表示同一姿势，编辑器会同步首末两行。站定时应用会重新起步，行走中应用会平滑切换目标并保持相位。
3. 右侧六幅图中，蓝色虚线为 Gazebo 控制器当前采用的目标，橙色实线为动力学模型的实际关节角。两条曲线按相同仿真时间戳配对。起步、收步及切换目标时控制器会平滑过渡，稳定行走时按输入表线性插值。
4. **平稳收步** 让模型逐渐停下。**恢复内置步态并行走** 把控制权切回原有的步态发生器。**还原表格** 只重置输入框。用 **导出曲线数据…** 保存当前试验的六组目标角、实际角、仿真时间和命令编号。

表格初值取自本模型原有平路试验 `results/control.csv` 中的控制器目标。按照原控制器相位对齐稳态四个周期，取均值后每隔 5% 采一个点，100% 复制 0% 的值。虚拟机控制器在每个物理步内插值和计算力矩，MATLAB 发送整张目标表。任意改动后的平地行走表现需要用反馈和足底接触检查；模型仍使用前述骨盆稳定辅助。

例如，在右膝一列将 75%、80%、85% 三行依次从 −62.548°、−66.990°、−62.548° 改为 −65.548°、−72.990°、−65.548°，其余数值保持模板值。这样可以观察右膝在摆动期加深屈曲时的跟踪。

本机已实跑上述例子。该轮第 4–12 秒，MATLAB 收到 200 对同时间戳样本，右膝跟踪均方根误差为 0.60°，六轴误差为 0.37° 至 1.45°。同段 Gazebo 接触记录显示髋部前进 2.279 m，左右单脚支撑切换 9 次，骨盆前向辅助力为 0 N。`results/matlab-angles/` 保存了输入表 `cycle_sent.csv`、同步曲线 `joint_tracking.csv` 与 `joint_tracking.png`、实际面板截图 `control_panel.png`，以及跟踪和足底接触检验 `panel_test.json`、`ground_check.json`。

本机使用 ROS 2 域 `43`。`/wearer_walk/trajectory_command` 接收带唯一编号的六关节 `trajectory_msgs/JointTrajectory`（弧度），`/wearer_walk/command_status` 应答是否接受。`/wearer_walk/reference` 和 `/wearer_walk/joint_states` 分别给出目标与反馈。`/wearer_walk/trial_start` 提供每轮的绝对仿真起始时间。要单独读取一帧髋膝踝反馈，可运行以下命令：

```matlab
n = ros2node("/matlab_wearer_view",43);
s = ros2subscriber(n,"/wearer_walk/joint_states","sensor_msgs/JointState","Reliability","besteffort");
j = receive(s,15);
table(string(j.name(:)),rad2deg(j.position(:)),'VariableNames',{'Joint','Angle_deg'})
```

另可订阅 `/wearer_walk/pelvis`（世界坐标中的髋轴中点，m）、`/wearer_walk/reference`、`/wearer_walk/shoulder_states`、`/wearer_walk/exo_torque`、`/wearer_walk/human_torque` 和 `/wearer_walk/support_wrench`。本版本的步态控制运行在 Gazebo 动力学插件中。
