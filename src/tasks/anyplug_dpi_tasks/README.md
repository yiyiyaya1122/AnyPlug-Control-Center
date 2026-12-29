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

## 真机行为树与会话

`behavior_trees/dpi.xml` 中的 `DPI_S1_Live` 和 `DPI_S2_Live` 共用
`DPI_LiveApproach`。S2 在同一任务内继续执行 `DPI_LiveEntry`，只到起始位一次。
分别点击两次 Start 会产生两个独立会话。启动前确认插头已脱离、User 0 / Tool 0、
当前夹持 TCP、起始运动的完整路径和实体急停。即使没有识别到插座，机械臂也会先去起始位。
浅入孔前停稳并固定输送线。视觉静止检查不控制传送带。浅入孔只验证几何深度，
无力反馈确认、自动拔出或真机 S3。

### 起始运动三选一

编辑 `behavior_trees/dpi.xml` 中的 `DPI_StartPose`，仅保留一个有效运动节点。
目标可直接粘贴 Control Center 机器人页的 Copy 结果，User 0 / Tool 0。
`Flange Pose` 填入 `target_pose`，`Joint Angles` 的 `deg` 填入 `target_joint`。
逗号、分号或空格分隔都可以。未使用的目标或限幅端口可以留空。

- `MoveL target_pose` 单位为 mm 和度。已去掉运行中的 5 mm 直线偏差判定。
- `MoveJ target_pose` 默认启用，使用相同的六维法兰目标，由控制器求逆解。关节插值时法兰轨迹可能绕行。
- `MoveJ target_joint` 粘贴六个关节角，并填写经验证的正数 `max_joint_delta_deg`。按 q_actual 确认到位。
- 两种 MoveJ 的 velocity_percent 为 1 至 20，acceleration_percent 为 1 至 100。
- 位姿目标用 max_distance_mm 和 max_rotation_deg 限制起终点平移距离和相对旋转角。250 mm 和 30° 沿用旧值，尚未现场验证。关节目标用 max_joint_delta_deg 限制任一轴的绝对变化。端点限制不能验证整段路径无碰撞。请在现场验证允许的起点和完整轨迹后再填写。

### 跟随与接近

- `StartDpiSession` 检查机械臂和必需服务。起始运动完成后，`WaitSocketVisible` 清空历史并等待到位后的新观测。默认 5 秒超时，失败时停止，禁止进入伺服。
- `DynamicFollow` 在 Base Y 上跟随。默认 `y_reference="flange" y_offset_mm="0"`，法兰 Y 目标等于插座 Y。使用 tip 时针尖 Y 目标等于插座 Y 加偏移。两种模式都支持有符号偏移（±120 mm，仍受工作空间限制）。initial 保持开始时的法兰与插座 Y 差，需配置零附加偏移。
- 插座静止时持续发布有效观测即可，速度可以为零。跟随至少 1.5 秒，Y 误差不超过 1.5 mm 且指令与目标速度差不超过 2 mm/s 持续 0.25 秒，才交给 PBVS。PBVS 开始时改为针尖对孔，法兰 Y 可能继续变化。
- `PBVSApproach` 的 gap_mm 是针尖至孔面的目标轴向距离，speed_mm_s 限制接近速度。
- `AcquireNearLock` 请求 near_lock 并等待切换后的新观测通过几何校验。
- `FineAlignment` 配置 gap_mm、tolerance_mm 和 speed_mm_s。此步禁止入孔。
- `WaitSocketStationary` 重新积累静止窗口。`ShallowInsertion` 允许 depth_mm 和 speed_mm_s，并持续核验静止条件。
- `EndDpiSession` 请求停止并等待确认。交接超时或运行中断时控制器自行停止。停止未确认时锁定新任务，现场检查后再重启。

参数范围见 `anyplug_control/live_session.py` 中的 LIMITS。运动步骤只能按允许的前置条件执行。
XML 变更后重新构建 anyplug_dpi_tasks 并重启空闲 Task Server。首次升级还需同步构建接口和控制包，
并重启相应进程。真机节点使用 /dpi/live/execute_step 和 /dpi/live/start_move，
仿真继续使用 /dpi/execute_stage。禁止混用新旧控制器与插件。

### 无硬件 XML 回归

构建并 source 安装环境后，在隔离域执行。测试启动独立 Task Server，重映射任务和运动接口，
使用虚拟机械臂适配器与合成的 Base 坐标观测。

    ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=173 ANYPLUG_BT_TEST=1 /usr/bin/python3 -m pytest -q src/anyplug_control/test
