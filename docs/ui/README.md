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

在 Control Center 打开 **Calibration**，从 **Arm** 选择 **DOBOT PULSA 7**、**Flexiv Rizon 4** 或 **Active workcell arm**。PULSA 7 的 `GetPose` 消息类型由 `install/dobot/local_setup.bash` 提供。

1. 选择 **Eye in hand** 并把圆点板固定在工位上。将 RGB 和 CameraInfo 设为同一彩色流，当前 D405 使用 `/cam0/color/image_rect_raw` 和 `/cam0/color/camera_info`，图像几何使用 **Raw (K and D)**。其它相机按驱动输出选择原图或矫正图。当前现场标定板使用 4 列 × 5 行的非对称圆点阵。更换板后按实际行列数、类型和间距填写。非对称板的间距是相邻行的纵向点距，同一行的点距是其两倍。
2. 点 **Start calibration**。界面分别显示相机和机械臂状态。机械臂停稳后点击 **Detect board**、**Capture sample**，变换视角并采集至少 15 组样本。尽量保持板的方向可区分，尤其是对称圆点阵。
3. 点 **Solve**。默认结果在 `~/.ros/anyplug/calibration/` 的本次目录，路径显示在 **Result** 中。采样时保存 `samples.json` 和标注图，求解后生成 `handeye_result.json`，内含光学帧名、末端参考、外参及求解样本的残差。用独立姿态复验标定精度。

PULSA 7 使用 **User 0 / Tool 0**。实时反馈缺少坐标系编号或当前坐标系与 0 不同时，在空闲或拖动示教状态通过 `GetPose(user=0, tool=0)` 查询。采集时分别读取曝光前后的位姿，检测到机械臂移动则舍弃该组。Flexiv 使用带时间戳的反馈 TCP。同一个 `T_tcp_camera` 只能与对应的末端参考配合使用，PULSA 7 的结果应与 Tool 0 位姿配合。此标定页从相机和驱动获取数据，采样位置由现场人员通过现有控制界面示教。

单独运行标定后端可用 `ros2 run anyplug_ui handeye_calibration --arm-model dobot_pulsa7`。Control Center 默认启动仓库内置后端。
