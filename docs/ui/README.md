# 运行新版 AnyPlug Control Center

现场日常启动：

```bash
./help/start.sh
```

关闭窗口后，后台仍在运行时重新打开界面：

```bash
./help/start.sh ui-only
```

Control Center 连接 Device Manager。可在隔离环境运行 UI 自动化测试。

```bash
QT_QPA_PLATFORM=offscreen python3 -m pytest -q src/anyplug_ui/test
```

[首版验证记录](verification.md)

[后台设备管理版本](device_manager.md)

工程调试旧控制接口见 [现场相机预览与旧硬件控制](legacy_hardware.md)。

## 真机手眼标定

先用 `./help/start.sh` 启动工位。Control Center 退出后会自动重启。若该 tmux 窗口已被结束，再用 `./help/start.sh ui-only` 打开界面。单独构建标定界面无需 `anyplug_tasks` 的 BehaviorTree.CPP 依赖。

在 Control Center 打开 **Calibration**。**Arm** 默认填入 `anyplug.machine.yaml` 的机械臂，显示为 **Dobot Pulsa7** 或 **Flexiv Rizon 4**。**Camera** 列出同一文件里启用的相机，例如 **cam_0**、**cam_1**。选中相机后，RGB 和 CameraInfo 话题会自动带出，当前 D405 为 `/cam_0/color/image_rect_raw` 与 `/cam_0/color/camera_info`。PULSA 7 的 `GetPose` 消息类型由 `anyplug_interfaces` 提供。

1. 选择 **Eye in hand** 并把圆点板固定在工位上，或选择 **Eye to hand** 并把圆点板装在末端。图像几何默认 **Raw (K and D)**，与当前 D405 的 CameraInfo 一致；其它相机按驱动输出选择原图或矫正图。当前现场标定板使用 4 列 × 5 行的非对称圆点阵。更换板后按实际行列数、类型和间距填写。非对称板的间距是相邻行的纵向点距，同一行的点距是其两倍。**Sampling mode** 可选 **Manual**、**Semi-Auto**、**Auto**。
2. 点 **Start calibration**。配置、相机预览和采样操作留在同一页。界面分别显示相机和机械臂状态。**Manual** 下机械臂停稳后点击 **Detect board**、**Capture sample**，变换视角并采集至少 15 组样本。尽量保持板的方向可区分，尤其是对称圆点阵。**Semi-Auto** 与 **Auto** 会显示 **Sampling** 参数：先把臂摆到能看清标定板的位置，点 **Record seed pose**，再点 **Generate poses**。系统以种子姿态为中心，按平移和转角幅度生成一组 TCP 偏移。**Start sequence** 后，PULSA 7 用 User 0 / Tool 0 的 MovL 低速走到各姿态，Flexiv 走现有 pose 接口；到位停稳后自动检测并采集。**Semi-Auto** 默认每步先停在 **Confirm next**，也可取消 **Confirm each step** 后连续执行。**Auto** 在起始检查通过后连续执行。**Pause** 会停臂并保留进度，再次 **Start sequence** 可继续；**Skip** 跳过当前姿态。连续三步检测或采集失败时序列会暂停。
3. 点 **Solve**。默认结果在 `~/.ros/anyplug/calibration/` 的本次目录，路径显示在 **Result** 中。采样时保存 `samples.json` 和标注图，求解后生成 `handeye_result.json`，内含光学帧名、末端参考、外参及求解样本的残差。用独立姿态复验标定精度。

PULSA 7 使用 **User 0 / Tool 0**。实时反馈缺少坐标系编号或当前坐标系与 0 不同时，在空闲或拖动示教状态通过 `GetPose(user=0, tool=0)` 查询。采集时分别读取曝光前后的位姿，检测到机械臂移动则舍弃该组。Flexiv 使用带时间戳的反馈 TCP。同一个 `T_tcp_camera` 只能与对应的末端参考配合使用，PULSA 7 的结果应与 Tool 0 位姿配合。此标定页从相机和驱动获取数据。**Manual** 采样位置由现场人员通过现有控制界面示教。**Semi-Auto** / **Auto** 按眼在手上、眼在手外使用不同的默认幅度：眼在手上默认 40 mm / 15°，眼在手外默认 25 mm / 10°。自动运动要求机械臂已使能且空闲，PULSA 7 不能处于拖动示教；**Stop calibration** 或 **Pause** 会下发停臂。

单独运行标定后端可用 `ros2 run anyplug_ui handeye_calibration --arm-model dobot_pulsa7`。Control Center 默认启动仓库内置后端。
