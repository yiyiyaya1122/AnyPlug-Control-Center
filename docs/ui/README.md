# 运行新版 AnyPlug Control Center

在 all-in-one 执行：

```bash
cd /home/midea/projects/ruiw/anyplug
source /opt/ros/humble/setup.bash
colcon build --base-paths src
source install/setup.bash
ros2 run anyplug_ui control_center
```

可传入 `--profile mock_dobot` 或 `--profile mock_sim_fixture`。也可在设置页导入和导出 Mock YAML。选用设备后可在诊断页模拟断开、超时、故障或控制权冲突，并观察按钮与事件变化。

ROS 只读模式需要先在一个终端启动工位状态节点。以下命令使用本机 ROS 域。

```bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=178
ros2 launch anyplug_bringup workcell.launch.py
```

在另一终端加载相同工作空间和环境变量后运行：

```bash
ros2 run anyplug_ui control_center --backend ros
```

GUI 测试与截图采集可以在 Qt offscreen 平台运行：

```bash
QT_QPA_PLATFORM=offscreen python3 -m pytest -q src/anyplug_ui/test
QT_QPA_PLATFORM=offscreen ros2 run anyplug_ui control_center --size 1920x1080 --screenshots docs/ui/screenshots
```

截图记录实际 Qt 窗口中的 Mock 数据。真机动作、真实传感器流、控制端点、标定求解器、外部仿真和回放的迁入状态见 [迁移计划](ui_migration_plan.md)。

[首版验证记录](verification.md)

[现场相机预览与旧硬件控制](legacy_hardware.md)

[后台设备管理版本](device_manager.md)
