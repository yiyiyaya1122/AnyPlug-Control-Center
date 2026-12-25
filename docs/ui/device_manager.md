# 后台设备管理版本

在 AnyPlug Control Center 仓库根目录运行：

```bash
./help/start.sh
./help/start.sh status
./help/start.sh attach
./help/start.sh ui-only
./help/start.sh stop
```

启动脚本创建一个后台 tmux session，默认名为 `anyplug_control`，等待 Device Manager 就绪后启动 UI。Device Manager 按工位 YAML 自动启动启用的硬件，每个角色在同一 session 中拥有一个驱动窗口。驱动、Device Manager 和任务服务退出后会自动重启，最多 300 次，间隔 1 秒。需要重启某个窗口时，附着到 session 后对该窗口按 `Ctrl-C` 或 `Ctrl-\`。需要关闭某个驱动时，结束对应的 tmux 窗口。界面里的 Stop driver 和 `./help/start.sh stop` 会停止进程，不会再拉起。`Ctrl-b d` 脱离 session 后程序继续运行。关闭 UI 或在该窗口按 `Ctrl-C` 后，Control Center 也会自动重启。若窗口已被结束，可用 `./help/start.sh ui-only` 重新打开界面。

工位 YAML 默认读取本机固定路径 `~/.ros/plugconfig/anyplug.machine.yaml`。该文件放在仓库外，不进入 git。可用 `machine_yaml:=/path/to/machine.yaml` 或 `ANYPLUG_MACHINE_YAML` 指定其他文件。模板见 `config/anyplug.flexiv.example.yaml` 和 `config/anyplug.dobot.example.yaml`。使用 `auto_start:=false` 只加载配置，随后可在 UI 中逐个启动设备。使用旧驱动时，可以设置 `ANYPLUG_LEGACY_SETUP` 和 `ANYPLUG_DDS_ENV`。如果定义了 `ROS_DOMAIN_ID`，它优先于工位 YAML。脚本将同一套 ROS 环境传给各后台窗口。

`stop` 会先让 Manager 检查任务和设备状态，再停掉它启动的驱动，最后关闭 tmux session。若机械臂状态无法确认，命令会返回阻塞原因，session 继续运行。实时反馈与设备状态可在 UI 中查看，`status` 显示 tmux 内的进程是否退出。

## 页面操作

1. 在 Robot、End Effector 或 Cameras 中选择设备角色。
2. 点击 Configure，选择型号并保存序列号或串口等参数。首版提供一个 Flexiv 工位角色、一个大寰 RGI 工位角色和五个相机角色。每个相机角色可以配置成 D405 或 Berxel 100E。
3. 点击 Start driver。Starting 表示等待反馈，Ready 表示驱动已经提供有效反馈。相机页面可选 RGB 或 Depth，取决于驱动实际发布的话题。
4. Stop driver 停止由本管理器启动的驱动。Pulsa7 在停止前会先下使能；Restart 只重启驱动，不改变使能状态。Restart 等待旧进程和发布者退出，并应用已保存的配置。保存当前运行设备的改动属于待生效配置。
5. Failed 表示启动过程失败，Fault 表示运行中断或反馈过期。Driver log 查看最近输出。External 表示匹配的 ROS 话题已被外部程序发布，管理器跳过对该进程的启动、停止和重启。

默认配置和会话日志保存在 `~/.config/anyplug-control/`。设备配置是本机文件，启动 UI 或管理器时只恢复配置；驱动需单独启动。不要同时用旧脚本和新管理器管理同一台设备。

## 任务

默认启动 `anyplug_tasks` 的 `task_server`。Tasks 页从任务目录选择行为树，通过 `/task_action_server` 启动、取消和查看结果。`task_server.yaml` 的 `task_ids` 定义可执行的树。当前 `Main` 用于验证框架，仅写日志。要关闭任务服务，可用 `./help/start.sh tasks:=false`。

## 机械臂和工具

Robot 页根据设备反馈、控制器状态、服务可用性和自动任务状态启用命令。End Effector 页根据夹爪反馈、控制服务和任务空闲启用命令，不依赖机械臂驱动是否在线。打开 End Effector 页时，设备管理器会复用已运行的末端工具控制服务，或在设备就绪后启动本仓库 `end_tool_control`。打开 Flexiv Robot 页时仍会启动旧 `task_handle` 机械臂服务。可使用 `controls:=false` 启动只读预览。机械臂默认关闭驱动启动时自动使能，需按现场流程使能或明确选择该配置。驱动停止／重启需要任务空闲和设备静止的有效反馈。顶栏 Stop robot 和设备管理栏的 Stop driver 是独立操作。跨旧进程的独占控制权仍按现场操作规程管理。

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
