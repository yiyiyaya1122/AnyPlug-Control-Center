# AnyPlug Control Center

Control Center 使用一个 Qt 主窗口和十个 Engineer 页面。原型具体参考 [工位总览](ui_prototypes/overview-reference.png) 和 [工程工作区](ui_prototypes/workspace-reference.png)。

## 状态和数据边界

- `backend.py` 提供共用设备、工位和能力模型。本地 Mock 执行可重复的任务与设备动作；ROS 客户端仅订阅现有 `WorkcellStatus` 并用单元素邮箱交给 Qt。
- `app.py` 管理窗口、路由和工位选择。`pages.py` 通过后端状态渲染设备页面，依照能力和控制权开放交互。`widgets.py` 提供共享曲线、事件和相机预览。
- `scene.py` 使用现有 Rizon 4 MJCF 和 PULSA 7 URDF 的关节链与 CAD 网格，以 VTK 光照渲染机器人和工位。这个预览用于调试和理解坐标，与物理仿真、碰撞和实机标定分开。
- 控制按钮在 Mock 后端再次校验状态和控制权，故障会停止任务和手动会话。窗口失焦、切页及松开按钮会结束 Mock Jog，单次按压最多三秒。软件停止与硬件急停使用不同标签。
- Mock 图像和六维力由本地生成。ROS 只读模式显示配置并跟踪消息到达时间，缺少的信号显示 N/A；底栏的接收间隔是本地数据年龄。事件和曲线缓存分别限制为 400 条与每来源 150 点。
