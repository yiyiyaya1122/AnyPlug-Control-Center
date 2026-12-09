# Flexiv ROS2 Driver

本仓库提供 Flexiv 机器人的 ROS2 Humble 驱动程序，封装了 Flexiv RDK。驱动采用无锁设计，支持 1kHz 的高频实时控制。

安装依赖：
```bash
sudo apt update
sudo apt install ros-humble-ruckig
```

## 1. 编译安装

```bash
# 克隆仓库
git clone https://git.midea.com/IoT_SmartConnection/compound_robot/robotcontrol/flexiv_ros2_driver.git
git clone https://git.midea.com/IoT_SmartConnection/compound_robot/robotcontrol/flexiv_ros2_interfaces.git

# 编译
cd ~/ros2_ws
colcon build --packages-select flexiv_ros2_interfaces flexiv_ros2_driver

# 生效环境
source install/setup.bash
```

## 2. 启动节点

```bash
ros2 launch flexiv_ros2_driver flexiv_driver.launch.py robot_sn:=Rizon4-063075
# 注：robot_sn 根据机器人铭牌序列号更换
```

## 3. 功能测试

### 回 Home
```bash
ros2 service call /execute_primitive flexiv_ros2_interfaces/srv/ExecutePrimitive "{name: 'Home', params_yaml: '{}'}"
```

### 笛卡尔空间追踪
1. **启用追踪并配置限幅**：
```bash
ros2 service call /enable_cart_tracking flexiv_ros2_interfaces/srv/EnableCartTracking "{
  stiffness: [5000.0, 5000.0, 5000.0, 500.0, 500.0, 500.0],
  max_contact_wrench: [40.0, 20.0, 20.0, 6.0, 6.0, 6.0],
  max_linear_vel: 0.1,
  max_angular_vel: 0.5,
  max_linear_acc: 0.5,
  max_angular_acc: 2.0
}"
```

2. **发布目标位姿**：
```bash
ros2 topic pub --once /model/target_pose_arm geometry_msgs/msg/PoseStamped "{
  header: { frame_id: 'world' },
  pose: {
    position: { x: 0.6861659288406372, y: 0.16501682549715042, z: 0.3286861777305603 },
    orientation: { x: -0.001341770519502461, y: 0.9999921321868896, z: -0.003570727538317442, w: 0.001104107708670199 }
  }
}"
```

### 关节空间追踪（实时关节阻抗）

启用后为 **`RT_JOINT_IMPEDANCE`**：调用 RDK **`SetJointImpedance`**（及可选 **`SetMaxContactTorque`**），跟踪线程以 **`StreamJointPosition(位置, 速度, 加速度)`** 流式下发指令（默认速度与内部轨迹一致；若设 **`joint_tracking_stream_zero_velocity:=true`** 则速度前馈恒为 0——易与变位参考矛盾、**可能加重振荡**，一般不建议）；目标关节角通过 **`sensor_msgs/JointState`** 发到 **`/model/target_joint_arm`**，**只需 `position` 至少 7 个数**（单位 **rad**），`name` 可不填。

- **默认刚度 / 阻尼**（推荐先默认再按需标定）：节点参数 **`joint_impedance_default_Kq`**、**`joint_impedance_default_Zq`**（7 维；与 RDK 中 \(K_q\)、\(Z_q\) 一致，`Z_q` 通常在 **0.3～0.8**）。
- **关节运动限幅与轨迹生成**：默认 **`joint_tracking_use_ruckig:=true`** 使用 **[Ruckig](https://github.com/pantor/ruckig)** 在线轨迹（速度/加速度/jerk 有界，**各轴时间同步**到达目标，终点 \(\dot q=\ddot q=0\)）。设 **`joint_tracking_use_ruckig:=false`** 时回退为 **T 型速度曲线**（加速度 bang-bang：`+a_max` / `0` / `-a_max`）。`max_joint_vel`、`max_joint_acc` 可为空，否则用 **`tracking_max_joint_vel`**、**`tracking_max_joint_acc`**；**`tracking_max_joint_jerk`** 与 **`joint_tracking_jerk_per_acc`**（默认 **80**）给出 `max_jerk = max(参数 jerk, jerk_per_acc × max_acc)`。修改 **`tracking_rate`** 后需重新调用 **`enable_joint_tracking`** 以刷新 Ruckig 控制周期。**`joint_impedance_default_Zq`** 是 RDK 阻抗阻尼比，与轨迹生成无关。
- 服务字段 **`use_default_joint_impedance`** 默认为 **true**（使用上述参数）；设为 **false** 时用请求中的 **`joint_stiffness`** / **`joint_damping_ratio`**（阻尼全 0 时由 RDK 使用默认 **0.7**）。**`max_contact_torque`** 各元均 **≤0** 时不调用 **`SetMaxContactTorque`**。

**仅用默认关节阻抗：**
```bash
ros2 service call /enable_joint_tracking flexiv_ros2_interfaces/srv/EnableJointTracking "{
  max_joint_vel: 0.8,
  max_joint_acc: 4.0
}"
```

**自定义刚度与接触力矩上限（示例）：**
```bash
ros2 service call /enable_joint_tracking flexiv_ros2_interfaces/srv/EnableJointTracking "{
  use_default_joint_impedance: false,
  joint_stiffness: [600.0, 300.0, 600.0, 500.0, 240.0, 120.0, 240.0],
  joint_damping_ratio: [0.7, 0.7, 0.7, 0.7, 0.7, 0.7, 0.7],
  max_contact_torque: [40.0, 40.0, 40.0, 20.0, 20.0, 20.0, 20.0],
  max_joint_vel: 0.8,
  max_joint_acc: 4.0
}"
```

**发布关节目标（需持续或周期发布时去掉 `--once`）：**
```bash
ros2 topic pub --once /model/target_joint_arm sensor_msgs/msg/JointState "{
  position: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
}"
```
只需 **`position`**：至少 **7** 个数、单位 **rad**、顺序与机械臂关节一致；**`name` 不必发**，驱动未使用。

### 动态配置阻抗参数
```bash
ros2 service call /set_cartesian_impedance flexiv_ros2_interfaces/srv/SetCartesianImpedance "{
  stiffness: [10000.0, 10000.0, 10000.0, 600.0, 600.0, 600.0],
  max_contact_wrench: [40.0, 10.0, 10.0, 3.0, 3.0, 3.0]
}"
```

### 进入拖动状态
```bash
# 方式一：专用服务
ros2 service call /enable_free_drive flexiv_ros2_interfaces/srv/EnableFreeDrive

# 方式二：执行 Plan
ros2 service call /execute_plan flexiv_ros2_interfaces/srv/ExecutePlan "{
  name: 'PLAN-FloatingSoft',
  index: 0,
  use_index: false,
  keep_running: false
}"
```

### 停止当前操作
```bash
ros2 service call /stop_robot flexiv_ros2_interfaces/srv/StopRobot "{}"
```

## 核心特性
* **1kHz 实时控制**：笛卡尔为 **`RT_CARTESIAN_MOTION_FORCE`** + **`StreamCartesianMotionForce`**；关节为 **`RT_JOINT_IMPEDANCE`** + **`StreamJointPosition`**；基于 SPSC 无锁队列传递目标位姿与关节目标。
* **异常处理**：内置完善的使能逻辑，若急停未松开会导致超时提示，引导用户排除故障。

# IO相关
需要加上``enable_iostat:=true``才可以启动相关功能
## 获取IO信息
```bash
ros2 topic echo /robot/io_stat --once --flow-style
```
## 设置DO
index：io索引列表
data：对应的DO的输出

```bash
ros2 service call /robot/set_output flexiv_ros2_interfaces/srv/SetOutput "{
  index: [13,14,15],
  data: [true,true,true]
}"
```