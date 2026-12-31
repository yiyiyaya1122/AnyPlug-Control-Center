"""Presentation-only translations for the Control Center.

Internal page keys, ROS values, device names, input values and command payloads
remain in their original form. The translator only changes visible Qt text.
"""

from PyQt5.QtCore import QEvent, QObject, Qt
from PyQt5.QtWidgets import (
    QApplication, QAbstractButton, QComboBox, QGroupBox, QLabel, QLineEdit,
    QMainWindow, QTabWidget, QTableWidget, QWidget,
)


ZH = {
    "AnyPlug Control Center": "AnyPlug 控制中心",
    "CONTROL CENTER": "控制中心", "WORKSPACE": "工作区", "ENGINEER MODE": "工程模式",
    "Overview": "总览", "Robot": "机械臂", "End Effector": "末端执行器",
    "Cameras": "相机", "Force / Torque": "力／力矩", "Conveyor": "传送带",
    "Tasks": "任务", "Calibration": "标定", "Diagnostics": "诊断", "Settings": "设置",
    "Stop robot": "停止机械臂", "Request a robot stop": "请求停止机械臂",
    "Robot stop service unavailable": "机械臂停止服务不可用",
    "Collapse or expand navigation": "折叠或展开导航栏",
    "System overview": "系统总览", "Synchronized workcell": "同步工作站",
    "Workcell visualization, device health and cycle execution": "工作站可视化、设备健康和周期运行",
    "Workcell view": "工作站视图", "3D workcell": "三维工作站",
    "Active device issues": "当前设备问题", "Device health": "设备健康",
    "Cycle metrics": "周期指标", "Devices": "设备", "Events": "事件",
    "Elapsed": "耗时", "Cycles": "循环次数", "Peak Fz": "Z 向峰值力",
    "Task state unavailable from ROS inventory": "ROS 设备清单中没有任务状态",
    "Robot Control": "机械臂控制", "Robot Model": "机械臂模型", "Robot State": "机械臂状态",
    "Motion": "运动", "Control loop": "控制周期", "Control": "控制",
    "Execution": "执行", "Driver": "驱动", "Mode": "模式",
    "Joint feedback, flange pose and motion control": "关节反馈、法兰位姿与运动控制",
    "AUBO-iS7 · Joint and TCP feedback": "AUBO-iS7 · 关节与 TCP 反馈",
    "Device": "设备", "Status": "状态", "State": "状态", "Health": "健康状态",
    "Ready": "就绪", "Running": "运行中", "Offline": "离线", "Unavailable": "不可用",
    "Unknown": "未知", "Fault": "故障", "Stale": "反馈过期", "Busy": "忙碌",
    "Connected": "已连接", "Connecting": "连接中", "Pending": "待处理",
    "Active": "活动", "Supported": "支持", "Unreported": "未报告",
    "Online": "在线", "Manager unavailable": "设备管理器不可用",
    "Normal": "正常", "Disabled": "已禁用", "Disconnected": "已断开",
    "Enabled": "已使能", "Idle": "空闲", "Paused": "已暂停", "Stopped": "已停止",
    "Manual": "手动", "Automatic": "自动", "Simulated": "仿真",
    "Controller": "控制柜", "Controller mode": "控制柜模式",
    "Robot status": "机械臂状态", "Telemetry": "遥测数据",
    "Global Speed": "全局速度", "Global speed": "全局速度", "Set global speed": "设置全局速度",
    "Speed fraction scales motion requests; actual speed depends on the path and controller limits.":
        "全局速度比例会影响运动请求；实际速度还取决于路径和控制柜限值。",
    "Joint Angles": "关节角", "Joint angles": "关节角",
    "TCP Pose": "TCP 位姿", "Flange Pose": "法兰位姿", "TCP Wrench": "TCP 力／力矩",
    "Feedback unavailable": "反馈不可用", "Frame unavailable": "坐标系不可用",
    "Speed ratio": "速度比例", "Jogging": "点动中", "Initializing": "初始化中",
    "Collision": "碰撞", "E-stop": "急停", "Alarm": "报警",
    "Frame and coordinates unavailable": "坐标系与坐标不可用",
    "Enable robot": "使能机械臂", "Disable robot": "禁用机械臂",
    "Enable": "使能", "Disable": "禁用", "PowerOff": "断电",
    "Power on": "上电", "Clear alarm": "清除报警", "Start drag": "开启拖动",
    "Stop drag": "停止拖动", "Set speed": "设置速度", "Stop rotation": "停止旋转",
    "Manual mode": "手动模式", "AUBO step": "AUBO 步长", "Base step": "基座步长",
    "Dobot base step · user=0": "Dobot 基座步长 · 用户坐标系 0",
    "Cartesian pose": "笛卡尔位姿", "Joint angles in degrees": "关节角（度）",
    "Move to pose": "移动到位姿", "Move to joints": "移动到关节角",
    "Move to angles": "移动到角度", "Use current pose": "使用当前位姿",
    "Use current angles": "使用当前角度", "Use current": "使用当前值",
    "MoveL speed": "直线运动速度", "MoveJ speed": "关节运动速度",
    "MovL speed": "直线运动速度", "VelJ speed": "关节运动速度",
    "Preview joint target": "预览关节目标", "Close preview": "关闭预览",
    "Base TCP in mm and rad": "基座 TCP：毫米、弧度",
    "Base · XYZ mm / RX RY RZ rad": "基座 · XYZ 毫米／RX RY RZ 弧度",
    "J1–J6 · °": "J1–J6 · 度", "Waiting for AUBO feedback": "等待 AUBO 反馈",
    "Waiting for live feedback": "等待实时反馈", "Waiting for live controller feedback.": "等待控制柜实时反馈。",
    "Command in progress · repeat request not sent.": "指令正在执行 · 未重复下发。",
    "Waiting for stable mode.": "等待模式稳定。",
    "Robot must be Running.": "机械臂须处于运行状态。",
    "Stop drag before motion.": "运动前请停止拖动模式。",
    "Safety unknown": "安全状态未知", "Hand-guiding active": "手动拖动中",
    "Feedback stale. Commands locked.": "反馈已过期，指令已锁定。",
    "Manual commands disabled for this session.": "本次会话已禁用手动指令。",
    "Check the active AUBO driver and station.": "请检查 AUBO 驱动和工作站。",
    "Power on only. Brakes stay engaged.": "仅上电，制动器保持闭合。",
    "Power on · keep brakes engaged": "上电 · 保持制动器闭合",
    "Enable · release brakes. Verify mounting, payload and TCP.": "使能 · 释放制动器。请核对安装、负载和 TCP。",
    "Enable releases the brakes. Verify the payload first.": "使能会释放制动器，请先核对负载。",
    "One straight-line step in the selected step frame, using the MoveL speed below.": "按所选步进坐标系直线移动一步，使用下方的直线运动速度。",
    "Click to send one MoveL after controller checks.": "点击后检查控制柜状态并发送一次 MoveL。",
    "MoveL and XYZ steps execute on click.": "点击即执行 MoveL 和 XYZ 步进。",
    "Requested TCP speed. The controller checks its active limit before each move.": "请求的 TCP 速度。每次运动前由控制柜核对当前限值。",
    "This shows the final pose only. Travel, limits and collisions are not checked.": "仅显示最终位姿；不检查路径、限位或碰撞。",
    "Enter six comma-separated numbers.": "请输入六个用逗号分隔的数字。",
    "Enter six finite numbers.": "请输入六个有效数字。",
    "XYZ in mm, RX RY RZ in rad.": "XYZ 单位毫米，RX RY RZ 单位弧度。",
    "Review the joint target.": "请核对关节目标。",
    "Stop requested · verify on pendant.": "已请求停止 · 请在示教器上确认。",
    "Review closed · nothing sent.": "已关闭核对窗口 · 未发送指令。",
    "Offline target · no robot commands": "离线目标 · 不发送机械臂指令",
    "View unavailable without a model viewport": "没有模型视图，无法查看",
    "View": "视图", "Base": "基座", "Tool": "工具", "Step": "步长",
    "Perspective": "透视", "Top": "俯视", "Side": "侧视", "Layers": "图层",
    "Layout": "布局", "Stream": "视频流", "Streams": "视频流",
    "Source": "来源", "Frame": "坐标系", "Axis": "轴", "Position": "位置",
    "Rotation": "旋转", "Value": "数值", "Unit": "单位", "Points": "点位",
    "Reset": "重置", "Reset pose": "重置位姿", "Copy": "复制", "Copied": "已复制",
    "Apply": "应用", "Apply target": "应用目标", "Open": "打开", "Close": "关闭",
    "Show": "显示", "Hide": "隐藏", "Yes": "是", "No": "否",
    "Warning": "警告", "Cancel": "取消", "Initialize": "初始化",
    "Machine configuration": "设备配置", "Device bindings": "设备绑定",
    "Topology": "拓扑", "Runtime": "运行状态", "Role": "角色",
    "Type": "类型", "Vendor": "厂商", "Model": "型号",
    "Capabilities": "能力", "Binding": "绑定", "Parent frame": "父坐标系",
    "Import machine YAML": "导入设备 YAML", "Browse…": "浏览…",
    "Path to machine YAML": "设备 YAML 文件路径",
    "Import saves the configuration without starting drivers.": "导入仅保存配置，不启动驱动。",
    "Inspect workcell bindings and manage device profiles": "查看工作站绑定并管理设备配置",
    "Waiting for workcell": "等待工作站", "Device Manager connected": "设备管理器已连接",
    "Device Manager connected · request in progress": "设备管理器已连接 · 请求处理中",
    "Driver lifecycle is handled by the background Device Manager.": "驱动生命周期由后台设备管理器处理。",
    "Load machine YAML": "加载设备 YAML", "Importing machine YAML…": "正在导入设备 YAML…",
    "Waiting for Device Manager status or service. Check ./help/start.sh and the ROS domain.": "等待设备管理器状态或服务。请检查 ./help/start.sh 和 ROS 域。",
    "Import failed · Device Manager unavailable or busy": "导入失败 · 设备管理器不可用或正忙",
    "Import failed · Enter a machine YAML path or use Browse.": "导入失败 · 请输入设备 YAML 路径或点击浏览。",
    "File selected. Click Import machine YAML to save its device settings.": "已选文件，点击“导入设备 YAML”保存配置。",
    "Camera": "相机", "Camera View": "相机视图", "Active Stream": "当前视频流",
    "Camera 1": "相机 1", "Camera 2": "相机 2", "Camera preview": "相机预览",
    "Waiting for camera driver": "等待相机驱动", "Waiting for camera preview": "等待相机预览",
    "Depth stream unavailable": "深度视频流不可用", "Point cloud unavailable": "点云不可用",
    "Global camera": "全局相机", "Wrist camera": "腕部相机",
    "RGB": "RGB", "Depth": "深度", "Resolution": "分辨率",
    "Detection overlay": "检测叠加层", "Probe": "探针",
    "RGB stream": "RGB 视频流", "Depth stream": "深度视频流",
    "Point cloud": "点云", "Stream Properties": "视频流属性",
    "Waiting for frames": "等待图像帧", "No camera frames": "无相机画面",
    "No configured camera": "未配置相机", "Frame stream unavailable": "图像流不可用",
    "Select an image stream and inspect camera capabilities": "选择图像流并查看相机能力",
    "Force preview  ·  N": "力预览 · 牛顿", "Wrench readback": "力／力矩反馈",
    "Task selection": "任务选择", "Task sequence": "任务序列", "Task execution requires a control session": "执行任务需要控制会话",
    "No tasks registered": "未注册任务", "Start task": "启动任务", "Cancel task": "取消任务",
    "Confirm task start": "确认启动任务", "A task is running": "任务运行中",
    "Task server unavailable": "任务服务器不可用", "Waiting for task state": "等待任务状态",
    "Calibration unavailable": "标定不可用", "Device health, status freshness and event trace": "设备健康、状态时效与事件记录",
    "Calibrate a wrist-mounted or fixed ROS camera": "标定腕装或固定式 ROS 相机",
    "Calibration session": "标定会话", "Capture sample": "采集样本",
    "Start calibration": "开始标定", "Stop calibration": "停止标定",
    "Detect board": "检测标定板", "Save samples": "保存样本",
    "Delete last": "删除最后一项", "Solve": "求解", "Configure": "配置",
    "Grid type": "网格类型", "Board columns": "标定板列数", "Board rows": "标定板行数",
    "Circle spacing": "圆点间距", "Image geometry": "图像几何",
    "Eye in hand: fix the board in the workcell. Eye to hand: mount the board on the robot.": "眼在手上：固定标定板。眼在手外：将标定板安装在机械臂上。",
    "PULSA 7 calibration uses User 0 / Tool 0. Keep the arm still during each capture.": "PULSA 7 标定使用用户坐标系 0／工具坐标系 0；采集时保持机械臂静止。",
    "Event log": "事件日志", "Backend telemetry": "后台遥测数据", "Latest": "最新",
    "Age": "时长", "Message": "消息", "Source": "来源", "Connection": "连接",
    "Network latency": "网络延迟", "Local receipt age": "本地接收时延",
    "Export CSV": "导出 CSV", "Search events": "搜索事件",
    "Export event log": "导出事件日志", "Export failed": "导出失败",
    "Auto-scroll": "自动滚动", "Freeze": "冻结", "All levels": "所有级别",
    "Time": "时间", "Level": "级别", "Module": "模块",
    "TOOL STATE": "工具状态", "Tool State": "工具状态", "Tool Control": "工具控制",
    "Tool Information": "工具信息", "No device of this type is configured.": "未配置此类设备。",
    "No devices in the machine YAML": "设备 YAML 中没有设备",
    "Readback unavailable": "反馈不可用", "Control unavailable": "控制不可用",
    "Robot Control unavailable": "机械臂控制不可用", "Alarm": "报警",
    "Axis feedback unavailable": "轴反馈不可用",
    "Source and frame unavailable": "来源和坐标系不可用",
    "Powered off": "未上电", "Powered · brakes on": "已上电 · 制动器闭合",
    "Brakes open": "制动器已释放", "Enabled · idle": "已使能 · 空闲",
    "Joint jog": "关节点动", "Cartesian jog": "笛卡尔点动",
    "Joint tracking": "关节跟踪", "Cartesian tracking": "笛卡尔跟踪",
    "Free drive": "自由拖动", "Force control": "力控",
    "Plan execution": "规划执行", "Primitive execution": "原语执行",
    "Start driver": "启动驱动", "Stop driver": "停止驱动", "Restart": "重启",
    "Driver log": "驱动日志", "Arm": "机械臂", "Behavior tree": "行为树",
    "Serial port": "串口", "Baud rate": "波特率", "Encoding": "编码",
    "Modbus address": "Modbus 地址", "Local port": "本地端口",
    "Center": "中心", "Fields": "字段", "Pixel": "像素",
    "CameraInfo topic": "CameraInfo 话题", "RGB image topic": "RGB 图像话题",
    "Mounting": "安装方式", "TCP / payload: N/A": "TCP／负载：N/A",
    "Topic": "话题", "Link": "链接", "Sample": "样本",
    "Grip force / speed": "夹持力／速度", "Rotation force / speed": "旋转力／速度",
    "Linear + Rotary": "直线＋旋转", "Linear range": "直线范围",
    "Rotary range": "旋转范围", "Move linear axis": "移动直线轴",
    "Move rotary axis": "移动旋转轴", "Line status": "直线轴状态",
    "Device identity, axis feedback and tool commands": "设备信息、轴反馈与工具指令",
    "Monitor six-axis data by source and reference frame": "按来源及坐标系查看六轴数据",
    "Upper and lower line motion and encoder readback": "上下两条传送线运动及编码器反馈",
    "Tool control requires fresh feedback, a ready service and an idle task": "工具控制需要新鲜反馈、就绪服务和空闲任务",
    "Workcell task execution": "工作站任务执行",
}

PREFIX = {
    "Import complete · ": "导入完成 · ", "Import failed · ": "导入失败 · ",
    "Blocked · ": "已阻止 · ", "Check pendant · ": "检查示教器 · ",
    "Locked · ": "已锁定 · ", "Applied · ": "已应用 · ",
    "Real hardware · ": "真机 · ",
    "Controller applied · ": "控制柜已应用 · ",
}


def translated(source, language):
    if language != "zh":
        return source
    stripped = source.strip()
    if not stripped:
        return source
    if stripped in ZH:
        return source[:len(source)-len(source.lstrip())] + ZH[stripped] + source[len(source.rstrip()):]
    if source.startswith("Selected · "):
        return source.replace("Selected · ", "设定值 · ", 1).replace("Input range · ", "输入范围 · ", 1)
    for prefix, chinese in PREFIX.items():
        if source.startswith(prefix):
            return chinese + source[len(prefix):]
    if source.startswith("Receipt age: "):
        return (source.replace("Receipt age:", "接收时延:")
                .replace("Control loop:", "控制周期:")
                .replace("Device issues:", "设备问题:")
                .replace("Hardware E-stop:", "硬件急停:")
                .replace("Controller safety:", "控制柜安全状态:"))
    return source


class LanguageController(QObject):
    """Retranslate text after page refreshes without changing command data."""

    def __init__(self, app, language="en"):
        super().__init__(app)
        self.app = app
        self.language = language
        self._active = False
        app.installEventFilter(self)

    def set_language(self, language):
        self.language = language
        self.refresh()

    def eventFilter(self, obj, event):
        if event.type() == QEvent.Show and isinstance(obj, QWidget) and obj.isWindow():
            from PyQt5.QtCore import QTimer
            QTimer.singleShot(0, self.refresh)
        return False

    def refresh(self):
        if self._active:
            return
        self._active = True
        try:
            for root in QApplication.topLevelWidgets():
                self._widget(root)
                for child in root.findChildren(QObject):
                    self._widget(child)
        finally:
            self._active = False

    def _value(self, obj, name, current, setter):
        source_key = "_language_source_" + name
        shown_key = "_language_shown_" + name
        language_key = "_language_applied_" + name
        old_source = obj.property(source_key)
        old_shown = obj.property(shown_key)
        if old_source is not None and current == old_shown and obj.property(language_key) == self.language:
            return
        if old_source is None or current != old_shown:
            old_source = current
            obj.setProperty(source_key, old_source)
        rendered = translated(old_source, self.language)
        if current != rendered:
            setter(rendered)
        obj.setProperty(shown_key, rendered)
        obj.setProperty(language_key, self.language)

    def _widget(self, obj):
        if not hasattr(obj, "property") or obj.objectName() == "languageSelector":
            return
        if isinstance(obj, (QLabel, QAbstractButton, QGroupBox)):
            self._value(obj, "text", obj.text() if not isinstance(obj, QGroupBox) else obj.title(),
                        obj.setText if not isinstance(obj, QGroupBox) else obj.setTitle)
        if isinstance(obj, QLineEdit):
            self._value(obj, "placeholder", obj.placeholderText(), obj.setPlaceholderText)
        if isinstance(obj, QMainWindow):
            self._value(obj, "window_title", obj.windowTitle(), obj.setWindowTitle)
        if isinstance(obj, QTabWidget):
            for index in range(obj.count()):
                page = obj.widget(index)
                self._value(page, "tab_title", obj.tabText(index),
                            lambda value, tab=obj, i=index: tab.setTabText(i, value))
        if isinstance(obj, QComboBox) and obj.objectName() == "translatableChoices":
            for index in range(obj.count()):
                source = obj.itemData(index, Qt.UserRole + 100)
                shown = obj.itemData(index, Qt.UserRole + 101)
                if source is None or obj.itemText(index) != shown:
                    source = obj.itemText(index)
                    obj.setItemData(index, source, Qt.UserRole + 100)
                rendered = translated(source, self.language)
                if obj.itemText(index) != rendered:
                    obj.setItemText(index, rendered)
                obj.setItemData(index, rendered, Qt.UserRole + 101)
        if isinstance(obj, QTableWidget):
            for index in range(obj.columnCount()):
                item = obj.horizontalHeaderItem(index)
                if item is not None:
                    source = item.data(Qt.UserRole + 100)
                    shown = item.data(Qt.UserRole + 101)
                    if source is None or item.text() != shown:
                        source = item.text()
                        item.setData(Qt.UserRole + 100, source)
                    rendered = translated(source, self.language)
                    if item.text() != rendered:
                        item.setText(rendered)
                    item.setData(Qt.UserRole + 101, rendered)
        if hasattr(obj, "toolTip") and hasattr(obj, "setToolTip"):
            tip = obj.toolTip()
            if tip:
                self._value(obj, "tooltip", tip, obj.setToolTip)
