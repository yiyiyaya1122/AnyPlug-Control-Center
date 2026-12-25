# all-in-one 现场设备接入

本页用于工程调试验证旧控制接口。现场日常操作使用 `./help/start.sh`。Control Center 退出后会自动重启；若该 tmux 窗口已被结束，用 `./help/start.sh ui-only` 重新打开界面。

## 环境

在开启预览和 Control Center 的两个终端中，加载同一套 ROS 环境：

```bash
cd /home/midea/projects/ruiw/anyplug
source /opt/ros/humble/setup.bash
source /home/midea/projects/anyplug/install/local_setup.bash
source install/local_setup.bash
source /home/midea/projects/anyplug/src/help/config/dds.env
```

旧工作空间提供厂商驱动和原有 ROS 消息／服务，新工作空间提供 UI。现场原有的 YAML 和旧 UI 未修改。

## 相机预览

若旧系统已经发布相机图像，直接运行 `ros2 run anyplug_ui control_center`。如果相机驱动未启动，在第一终端运行：

```bash
ros2 launch anyplug_ui legacy_camera_preview.launch.py
```

在第二终端运行：

```bash
ros2 run anyplug_ui control_center
```

进入 Cameras，从 Device 选择工位 YAML 里启用的相机，并切换 RGB / Depth。Devices 列表按 `~/.ros/plugconfig/anyplug.machine.yaml` 加载。与其他使用同一相机的采集进程共用时，优先使用已发布的 ROS 话题。真实模式按被选中的相机和图像类型订阅；真实点云预览待接入。

## 机械臂和大寰

仅在现场授权后，先运行原有 Flexiv、RGI 和 task_handle 后端，结束旧 UI 和自动任务的操控，再启动：

```bash
ros2 run anyplug_ui control_center
```

Robot 页根据系统任务、控制柜状态、设备反馈时效和服务发现启用命令。End Effector 页根据夹爪反馈、控制服务和任务空闲启用命令；控制柜报告急停时仍会锁定。跨旧进程的独占控制权按现场操作规程管理。

- End Effector 有 0–1000 原始单位的直线目标、−90° 到 270° 的旋转目标、位置／旋转角／状态／夹持力速／旋转力速反馈、预设、停止旋转、初始化和清报警。轴定位通过本仓库 `end_tool_control` 提供的 ToolDahunnCtrl 服务，服务在发出指令后立即返回，到位情况看轴反馈。停止旋转按已核对的 C++ 驱动协议发送独立停止命令，界面保留实际角度反馈。
- Robot 读取关节位置／速度／力矩和 TCP 位置；通过旧版服务做模式切换、关节目标、TCP 位姿、基座／工具相对 MoveL、复位、清零 F/T 和软件停止。关节角与相对旋转用 rad，XYZ 用 m，位姿四元数按 XYZW。
- 三维视图采用 OBJ／STL 原始表面减面与着色，VTK 不可用时使用凸包预览。模型的关节链沿用 MJCF／URDF；现场工位对象仍为示意几何。

## 验证

2026-12-09 在 all-in-one 通过五包构建和 15 项自动化测试。旧版控制请求仅在独立 ROS 域上向模拟服务发送。相机测试只启动相机节点，在新版 UI 中逐一切换并解码四台 D405 的 640×480 RGB 和深度，以及 Berxel 100E 的 640×400 RGB 和深度。相机测试进程已退出。真实机械臂和大寰运动仍需现场验收。
