# AnyPlug 工作空间

目标是让同一个 Control Center 按工位配置查看和控制多厂商设备。当前是 ROS 2 Humble 工作空间骨架，已接通配置到 Mock 工位状态的链路。

- `src/anyplug_interfaces` 定义工位与设备状态 ROS 消息。
- `src/anyplug_core` 加载并校验 Mock 工位配置，发布 `/workcell_status/status`。
- `src/anyplug_bringup` 提供统一启动入口和两套工位配置。
- `src/anyplug_drivers` 存放可选构建的厂商驱动源码快照。
- `src/anyplug_description` 安装机器人模型和网格素材。

系统层以 `arm_main`、`tool_main`、`camera_wrist` 等角色识别设备。后续的 UI 和任务层消费系统契约，厂商消息及 SDK 留在各设备适配包中。运动执行、任务编排与 UI 将在接入对应功能时增加。当前状态消息描述配置中的 Mock 设备。

## 构建和启动

```bash
cd /home/midea/projects/ruiw/anyplug
source /opt/ros/humble/setup.bash
colcon build --base-paths src
source install/setup.bash
export ROS_LOCALHOST_ONLY=1
ros2 launch anyplug_bringup workcell.launch.py
```

另一终端加载同一工作空间和环境后，可以查看状态。

```bash
ros2 topic echo --once /workcell_status/status
```

先结束默认工位的 launch，再换成六轴 Mock 工位。

```bash
ros2 launch anyplug_bringup workcell.launch.py \
  profile:="$(ros2 pkg prefix --share anyplug_bringup)/config/workcells/mock_dobot.yaml"
```

默认配置是七轴 Flexiv Mock。两套配置的工具和相机也不同。当前入口只接受 `mode: mock` 以及 `driver: mock`，不会打开硬件连接。

分层与后续接入点见 [工位运行边界](docs/architecture.md)。厂商驱动和模型来源见 [来源和边界](docs/sources.md)。

## Control Center

Qt 工位操作台位于 `src/anyplug_ui`。现场用 `./help/start.sh` 启动真机工位和设备管理器。Control Center 退出后会自动重启。若该 tmux 窗口已被结束，用 `./help/start.sh ui-only` 重新打开界面。运行与测试说明见 [Control Center 文档](docs/ui/README.md)。

任务相关 ROS 包集中在 `src/tasks/`。`anyplug_tasks` 提供任务服务和行为树，`behaviortree_cpp` 提供行为树执行库。
