# 在云电脑上操作 MATLAB 和 Gazebo

登录 Ubuntu 22.04 x86-64 图形云电脑，在同一位 Linux 用户的远程桌面会话中打开 Gazebo 和 MATLAB。远程桌面传输画面和键鼠操作，脚本把 ROS 2 通信限制在云机本机，两个程序使用域 `43`。连接云桌面后应能打开普通 X11 应用；Gazebo 窗口使用 OGRE2 和 Mesa 软件渲染。

## 首次配置

1. 让云电脑提供图形桌面和持久磁盘，把完整项目放在磁盘上。仓库根目录应包含 `ops/`、`level-walk/` 和 `2026lle/lle/`。原始机械模型由 `2026lle/lle/urdf/` 和 `2026lle/lle/meshes/` 提供。
2. 按 ROS 2 官方 Ubuntu 安装页配置 Humble 软件源并更新 Jammy 系统。在已配置软件源的终端安装以下组件。Gazebo 官方将 Humble 与 Fortress 配套，项目的动力学插件还需要对应 C++ 开发包。[ROS 2 Humble 安装](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html) · [Gazebo 与 ROS 的版本配套](https://gazebosim.org/docs/fortress/ros_installation/)

   ```bash
   sudo apt update
   sudo apt install ros-humble-ros-base ros-humble-ros-gz ros-dev-tools \
       libignition-gazebo6-dev build-essential cmake python3-numpy \
       wmctrl libgl1-mesa-dri
   ```

3. 用可授权这台云机的 MathWorks 账户安装 Linux 版 MATLAB R2023b，安装时勾选 **ROS Toolbox**。R2023b 的 ROS Toolbox 对应 ROS 2 Humble；此版本支持 Ubuntu 22.04。MATLAB 安装向导在云机内完成授权。[MathWorks 安装指南](https://www.mathworks.com/help/install/ug/install-products-with-internet-connection.html) · [ROS Toolbox 版本对照](https://www.mathworks.com/help/ros/gs/ros-system-requirements.html) · [R2023b Linux 系统要求 PDF](https://la.mathworks.com/content/dam/mathworks/mathworks-dot-com/support/sysreq/files/system-requirements-release-2023b-linux.pdf)

## 运行与验收

在项目根目录打开终端。第一次可先运行以下命令，构建插件、模拟 22,000 个物理步，并核算第 4–12 个仿真秒的步行结果。终端最后会显示本次报告路径，可查阅 `passed`、`forward_distance_m` 和 `alternations`。此项检查使用内置步态。GitHub 仓库里已保存的报告来自原本机试验。

```bash
bash ops/cloud-walk.sh check
```

在云桌面的第一个终端运行下列命令，打开 Gazebo 并保持终端运行。启动器会根据仓库实际位置重新生成可解析的网格路径。

```bash
bash ops/cloud-walk.sh gazebo
```

在同一云桌面的第二个终端进入项目根目录，打开 MATLAB 角度面板。

```bash
bash ops/cloud-walk.sh matlab
```

看到面板底部的 **Gazebo 仿真时间** 后，编辑左表的右/左髋、膝、踝目标角，按 Enter，再点 **应用角度并行走**。右侧六幅图显示控制器目标与 Gazebo 反馈。可用 **平稳收步** 停下模型。使用 **导出曲线数据…** 可将本轮同时间戳角度保存到云机磁盘。

重做已保存的右膝试验时，在 MATLAB 命令窗口运行以下三行，将原实验的 21 行角度放回面板。按 **应用角度并行走** 发送。命令会从已打开的面板源码位置定位项目存档。

```matlab
pkg = fileparts(fileparts(which('wearer_walk_panel')));
trial = load(fullfile(pkg,'results','matlab-angles','2026lle_wearer_walk_angles.mat'),'targetCycle_deg');
tbl = findall(wearer_walk_panel(43),'Tag','WearerCycleTable'); tbl.Data = trial.targetCycle_deg{:,:};
```

每次启动 Gazebo 的原始数据默认写入云机的 `~/.local/share/2026lle-wearer/runs/`；无界面验证结果写入同级的 `checks/`。设置了 `XDG_DATA_HOME` 时，根目录随其调整。可用绝对路径设置 `LLE_CLOUD_WORKSPACE` 指向挂载的持久数据盘，或用 `MATLAB_BIN` 指定 MATLAB 可执行文件。关闭 Gazebo 窗口会结束本次仿真，MATLAB 面板可继续用于查看或导出已采集数据。
