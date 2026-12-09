# 现有 UI 审查

旧项目位于 all-in-one 的 `/home/midea/projects/anyplug/src`，主链路由 `task/robot_qt_ui` 提供。

- `robot_qt_ui/app.py` 使用 PyQt5、Fusion 主题及后台 ROS executor，先创建 ROS 节点再启动 Qt 事件循环。新版延续 Qt 和后台 ROS 通信的分工。
- `robot_qt_ui/ros_node.py` 导入 Flexiv ROS 消息与服务，向旧窗口转发状态。旧的运动与工具控制语义仍由原节点和 `control_panels.py` 承担。
- `robot_qt_ui/main_window.py` 和 `config_*_page.py` 已有工位配置、调试和任务入口。它们继续随旧项目部署。
- 新工作空间的 `anyplug_core/scripts/workcell_status` 发布 `anyplug_interfaces/msg/WorkcellStatus`。这个接口提供工位、运行模式和设备绑定。当前消息缺少关节数值、健康、相机帧、力反馈、任务状态和动作接口；设备清单不能作为连通证明。

新版包与旧进程并行开发。ROS 对接首期为设备清单订阅，硬件动作保持在原系统。
