# 后台设备管理版本

在 all-in-one 上加载旧驱动和新工作空间，然后启动独立管理器与控制台：

```bash
cd /home/midea/projects/ruiw/anyplug
source /opt/ros/humble/setup.bash
source /home/midea/projects/anyplug/install/local_setup.bash
source install/local_setup.bash
source /home/midea/projects/anyplug/src/help/config/dds.env
ros2 launch anyplug_ui managed_control_center.launch.py
```

可由另一个已加载相同环境的终端用 `ros2 run anyplug_ui control_center --backend managed` 重新打开窗口。关闭窗口后，仍在运行的 launch 保留设备管理器。设备驱动由管理器的独立进程组运行，日志可从页面查看。

## 页面操作

1. 在 Robot、End effector 或 Cameras 中选择设备角色。
2. 点击 Configure，选择型号并保存序列号或串口等参数。首版提供一个 Flexiv 工位角色、一个大寰 RGI 工位角色和五个相机角色。每个相机角色可以配置成 D405 或 Berxel 100E。
3. 点击 Start driver。Starting 表示等待反馈，Ready 表示驱动已经提供有效反馈。相机页面可选 RGB 或 Depth，取决于驱动实际发布的话题。
4. Stop driver 停止由本管理器启动的驱动。Restart 等待旧进程和发布者退出，并应用已保存的配置。保存当前运行设备的改动属于待生效配置。
5. Failed 表示启动过程失败，Fault 表示运行中断或反馈过期。Driver log 查看最近输出。External 表示匹配的 ROS 话题已被外部程序发布，管理器跳过对该进程的启动、停止和重启。

默认配置和会话日志保存在 `~/.config/anyplug-control/`。设备配置是本机文件，启动 UI 或管理器时只恢复配置；驱动需单独启动。不要同时用旧脚本和新管理器管理同一台设备。

## 机械臂和工具

新版启动默认显示 Manual control。可使用 `controls:=false` 启动只读预览。现场授权、驱动就绪后，确认旧 UI 已退出手动控制及自动任务已停止，再勾选 Manual control。已运行的旧控制服务会被复用；没有发现时，管理器会尝试启动旧 task_handle 服务。机器人默认关闭驱动启动时自动使能，需按现场流程使能或明确选择该配置。驱动停止／重启需要任务空闲和设备静止的有效反馈。Robot 的软件停止和设备管理栏的 Stop driver 是独立操作。跨旧进程的独占控制权仍按现场操作规程管理。

## 实测记录

- 六个 ROS 2 包构建成功，设备管理器与 UI 共 21 项自动化测试通过。统一 launch 成功启动管理器和 UI。
- 隔离 ROS 域使用单台 D405。从 Cameras 页保存序列号并启动，收到 RGB 图像后显示 Ready。关闭和重新打开 UI 后，相机继续运行；随后重启和停止通过。
- 输入不存在的序列号时，驱动清理退出，页面显示 Failed 和找不到相机序列号，驱动日志保留。
- 机械臂和末端工具未进行实机启动或运动。测试相机及临时管理器已退出。

## 导入旧版组合配置

Settings 的路径框默认填入 ~/.ros/plugconfig/anyplug.machine.yaml。直接点击 Import machine YAML 执行导入；要换文件可编辑路径或使用 Browse。导入结果、错误和等待设备管理器的提示显示在路径下方。导入将 Flexiv、RGI 和启用的相机保存到当前工位；同角色配置被更新，其他设备保留。正在运行的驱动不会自动停止、启动或重载。相机名称、SDK 序列号、深度开关及已支持的分辨率、曝光、对齐等驱动参数会保留。ROS 域与任务树路径仍由现场启动环境设置。

Robot 页显示控制器当前模式和主要阻塞原因。控制柜急停或未使能、反馈过期、手动控制未授权、自动任务状态以及旧控制服务未就绪都可能让动作按钮不可用。导入中省略的 `auto_enable` 默认关闭，驱动不会因导入被使能。


## 3D 视图性能

相同设备反馈不会重复请求重绘。拖动、缩放或连续运动时使用低面数网格，停止后恢复较高细节。关节变换后的几何按姿态和细节级别缓存，鼠标输入由 Qt 定时器合并。场景仍由 CPU 绘制。

在 all-in-one 的 820×420 Qt 离屏基准中，Flexiv 场景的机器人面数从 30,283 降到静止时 6,846、交互时 1,397。Robot 视图拖动每帧中位耗时从约 345 ms 降到 21 ms；Workcell 从约 360 ms 降到 34 ms。该耗时是窗口绘制测试，不是实机控制周期。
