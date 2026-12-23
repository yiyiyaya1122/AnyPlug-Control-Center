# 首版验证记录

环境为 all-in-one 上的 Ubuntu 22.04、ROS 2 Humble 和 PyQt5。GUI 测试与截图使用 Qt offscreen，使用实际应用窗口。

- `colcon build --base-paths src` 通过，构建五个工作空间包。
- `python3 -m pytest -q src/anyplug_ui/test` 通过 11 项测试。覆盖四种窗口尺寸、十页导航和折叠侧栏、三套 Mock 配置、相机及工具能力变化、故障和控制冲突、Hold-to-Jog、任务暂停和软件停止、配置导入导出、曲线日志的容量上限和模型绘图。
- ROS 集成测试启动实际 `workcell_status` 可执行文件，验证两个工位的关节数量、数据过期与恢复，以及只读模式下停止入口禁用。
- `screenshots/` 有十张 1920×1080 的七轴 Mock 运行截图。六轴 Mock 也以 1280×800 完成十页截图冒烟。
- 三维预览使用 CAD 网格和光照渲染。Mock 相机、工位力与运动仍为合成数据。真实传感流、实机控制、真实标定及外部仿真接口待接入。当前测试覆盖缓存上限，实机控制周期影响和长期驻留测试留待实际后端集成。
