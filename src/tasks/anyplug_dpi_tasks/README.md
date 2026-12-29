# DPI 动态插入

任务入口在 Control Center 的 Tasks → Behavior tree 下拉框。
默认现场配置只暴露 `Main`、`DPI_S1_Live`、`DPI_S2_Live`（不自动启动仿真）。

## 构建和启动

在 `AnyPlug-Control-Center` 根目录：

    source /opt/ros/humble/setup.bash
    colcon build --packages-select anyplug_interfaces anyplug_control anyplug_dpi_tasks anyplug_tasks anyplug_ui
    source install/local_setup.bash

真机运控节点由本工作区的 `anyplug_control` 提供（订阅 `/anyplug/perception/socket_target`）：

    ./help/start_dpi_control.sh --mode s2 --handeye /path/to/handeye_result.json --tip-mm X Y Z

## 隔离仿真回归

需要跑仿真回归时显式开启 `dpi_sim:=true`（使用 `anyplug_control` 内置仿真器，不依赖外部仓库）：

    source /opt/ros/humble/setup.bash
    source install/local_setup.bash
    export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=183

终端一运行 `ros2 launch anyplug_tasks task_server.launch.py dpi_sim:=true`。
终端二运行 `/usr/bin/python3 src/tasks/anyplug_dpi_tasks/test/smoke.py`。
