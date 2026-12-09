# camera_drivers

本目录汇总深度/RGB 相机相关 ROS 2 源码（**不改变**各 ROS 包名与 `ros2 launch` 用法）。

```
camera_drivers/
├── berxel_camera/                 # Berxel 源码（ROS 包名 berxel_camera_ros2）
│   └── thirdParty/berxel_sdk/     # Berxel SDK（vendored，参考 flexiv thirdParty）
├── idmvs_camera/                  # 海康读码器 SDK（ROS 包名 idmvs_camera）
│   └── thirdParty/MvCodeReaderSDK/
└── realsense_camera/              # RealSense 源码（非 ROS 包，仅归类）
    ├── realsense2_camera/         # ROS 包：驱动
    ├── realsense2_camera_msgs/    # ROS 包：消息/服务
    ├── realsense2_description/    # ROS 包：URDF/模型
    └── scripts/                   # 项目侧 launch 辅助脚本
```

| 路径 | ROS 包 | 说明 |
|------|--------|------|
| `berxel_camera/` | `berxel_camera_ros2` | Berxel iHawk，SDK 位于 `thirdParty/berxel_sdk/` |
| `idmvs_camera/` | `idmvs_camera` | 海康 IDMVS 读码器 SDK（`thirdParty/MvCodeReaderSDK/`，当前仅 linux64） |
| `realsense_camera/realsense2_camera/` | `realsense2_camera` | Intel RealSense 驱动（含 `camera_rs_flexiv_launch.py`） |
| `realsense_camera/realsense2_camera_msgs/` | `realsense2_camera_msgs` | RealSense 消息与服务 |
| `realsense_camera/realsense2_description/` | `realsense2_description` | RealSense URDF/模型 |

---

## Berxel（berxel_camera_ros2）

### SDK 与编译

Berxel SDK 已 vendored 到 `berxel_camera/thirdParty/berxel_sdk/`（组织方式参考 `arm/flexiv/flexiv_ros2_driver/thirdParty/`）。`CMakeLists.txt` 会从该目录链接 SDK，并在 `colcon build` 时将库、头文件及 `samples/bin/` 工具安装到工作区 `install/`。

```bash
cd ~/projects/anyplug
colcon build --packages-select berxel_camera_ros2
source install/setup.bash
```

首次接 **USB** 相机：在 SDK 目录执行 `sudo ./berxel_camera/thirdParty/berxel_sdk/install.sh` 并拔插设备（见 SDK 内 `README.md`）。

若需替换 SDK 版本，将新版解压到 `thirdParty/berxel_sdk/`（保留 `Include/`、`libs/`、`samples/` 结构）后重新编译。

---

## IDMVS（idmvs_camera）

海康读码器 SDK 已 vendored 到 `idmvs_camera/thirdParty/MvCodeReaderSDK/`（来自 IDMVS_CN_STD 5.1.0，SDK 2.0.0.4）。本机为 x86_64，仓库只保留 `Libs/linux64/`。

```bash
cd ~/projects/anyplug
colcon build --packages-select idmvs_camera
source install/setup.bash
ros2 launch idmvs_camera idmvs_reader.launch.py
```

读码服务：`/idmvs/read_code`（`idmvs_camera/srv/ReadCode`）。Qt 任务面板「扫码」会手动触发；「开始任务」时若 SN 为空会先扫码再发 `DoTask`。

头文件：`Include/`（安装后为 `install/idmvs_camera/include/`）  
库：`Libs/linux64/`（`libMvCodeReaderCtrl.so` 等，安装后为 `install/idmvs_camera/lib/`）  
厂商示例：`Res/Demo/linux64/`  
文档：`Docs/`（可选，约 84MB；没有也不影响编译。需要时可从 `/opt/IDMVS/common/doc` 拷到 `thirdParty/MvCodeReaderSDK/Docs/`）

其它包链接方式：

```cmake
find_package(idmvs_camera REQUIRED)
target_link_libraries(your_node idmvs_sdk)
```

IDMVS 客户端仍在系统路径 `/opt/IDMVS`，不随本包分发。

### 启动

```bash
# 单机（默认加载 config/berxel_ihawk_100E.yaml，可按 launch 内路径改 yaml）
ros2 launch berxel_camera_ros2 berxel_camera_iHawk100.launch.py

# 多设备：按 serial 或 USB bus/port 区分
ros2 launch berxel_camera_ros2 berxel_camera_multi.launch.py
```

配置文件位于 `berxel_camera/config/`（如 `berxel_ihawk_100E.yaml`、`berxel_ihawk_100.yaml` 等），按机型与场景选用。

### 网口相机 IP（iHawk100E 默认 192.168.200.2）

Berxel 网口相机 IP **不在** ROS yaml 里配置，需用 SDK 工具改设备地址，并同步本机接相机网口 IP。

| 设备 | 网口 | IP |
|------|------|-----|
| Berxel 相机 | — | `192.168.200.2` |
| 本机（接相机） | `enp2s0`（默认） | `192.168.200.1/24` |

**改相机 IP**（需 root，相机已上电；运行时会提示选择网口和 IP）：

```bash
cd src/camera_drivers/berxel_camera/scripts
sudo bash set_camera_ip.sh
# 或: sudo bash set_camera_ip.sh enp46s0 192.168.2.203
```

脚本会调用 `thirdParty/berxel_sdk/samples/bin/HawkAutoSetNetInfo`（或 install 后的 `share/berxel_camera_ros2/berxel_sdk/bin/`）。相机重启后，请**手动**将接相机的本机网口配置为同网段 IP（建议与相机 gateway 一致，如 `192.168.200.1/24`）。若机械臂网口也在同一网段，可用 `ip route add <相机IP>/32 dev <网口>` 区分各设备。

### 深度精度与稳定性测试

`colcon build` 后可用 `depth_qa.py`：

```bash
# 终端 1
ros2 launch berxel_camera_ros2 berxel_camera_iHawk100.launch.py

# 终端 2：录 60 s，与 800 mm 实测距离对比（中心 80×80 ROI）
python3 src/camera_drivers/berxel_camera/scripts/depth_qa.py \
  --duration 60 --ground-truth-mm 800 -o /tmp/berxel_qa

# 鼠标框选 ROI
python3 src/camera_drivers/berxel_camera/scripts/depth_qa.py \
  --interactive --duration 30 --ground-truth-mm 500

# 回放 bag
ros2 bag record /camera_berxel/depth/depth_raw -o /tmp/berxel_depth_bag
python3 src/camera_drivers/berxel_camera/scripts/depth_qa.py \
  --bag /tmp/berxel_depth_bag --ground-truth-mm 800
```

输出：`depth_qa_frames.csv`、`depth_qa_summary.json`、`depth_qa_plot.png`（需 matplotlib）。依赖：`numpy`；可选 `matplotlib`、`opencv-python`（`--interactive`）。

### ROS 参数说明

参数在 `config/*.yaml` 的 `ros__parameters` 下配置，主要项如下：

| 参数 | 说明 |
|------|------|
| `stream_flag` | 流模式：`1` 单流；`2` Mix VGA（640×400）；`3` Mix HD（1280×800）；`4` Mix QVGA（320×200） |
| `stream_type` | 流类型：`1` 彩色；`2` 深度；`3` 深度+彩色；`4` 泛光源 IR；`5` 点光源 IR |
| `color_width` / `color_height` | 彩色分辨率 |
| `depth_width` / `depth_height` | 深度分辨率 |
| `ir_width` / `ir_height` | 红外分辨率（泛光源 640×400；点光源 1280×800） |
| `depth_fps` | 深度帧率 |
| `enable_align` | 深度对齐彩色 |
| `enable_pointcloud` | 发布点云 |
| `enable_color_pointcloud` | 点云贴彩色 |
| `enable_denoise` | 深度降噪 |
| `enable_device_timestamp` | `true` 用设备时间戳；`false` 用 ROS 时间 |
| `enable_temperature_compensation` | 温度补偿 |
| `enable_ordered_pointcloud` | 有序点云 |
| `enable_set_depth_Confidence` | 允许设置深度置信度（须先开启） |
| `depth_confidence` | 置信度，范围 [3–5] |
| `depth_current` | 激光电流，范围 [8–15]（×100 mA） |
| `enable_depth_ae` | 深度自动曝光 |
| `depth_exposure_time` | 曝光时间 [1–43]（0.1 ms），AE 关闭时可设 |
| `depth_gain` | 增益 [1–4]，AE 关闭时可设 |
| `enable_edge_optimization` | 边缘优化 |
| `enable_hight_fps_mode` | 固件高帧率模式 |
| `enable_adjust_ae_gain_range` | AE 下 Gain 范围调节 |
| `depth_ae_gain_range_min` / `max` | Gain 范围 [1–4]，AE 开启时有效 |

---

## RealSense（realsense2_camera）

上游为 [Intel RealSense ROS2 Wrapper](https://github.com/realsenseai/realsense-ros)。本仓库 vendored 源码于 `realsense_camera/`，并增加项目 launch `camera_rs_flexiv_launch.py`（按 `anyplug.machine.yaml` 启动多台相机）。

### 系统依赖

编译与运行需 **librealsense2**（任选其一）：

```bash
# 推荐：ROS 源安装（Humble 示例）
sudo apt install ros-humble-librealsense2 ros-humble-librealsense2-dev

# 或 Intel 官方 deb，见 https://github.com/IntelRealSense/librealsense/blob/master/doc/distribution_linux.md
```

### 编译

```bash
cd ~/projects/anyplug
colcon build --packages-select realsense2_camera_msgs realsense2_description realsense2_camera
source install/setup.bash
```

### 启动

**通用单相机**（上游 `rs_launch.py`）：

```bash
ros2 launch realsense2_camera rs_launch.py
ros2 launch realsense2_camera rs_launch.py depth_module.depth_profile:=1280x720x30 pointcloud.enable:=true
```

**本项目多机位**（须传入 `anyplug.machine.yaml` 绝对路径）：

```bash
ros2 launch realsense2_camera camera_rs_flexiv_launch.py \
  machine_yaml:=/path/to/anyplug.machine.yaml
```

YAML 中 `cameras` 为列表；每项至少包含 `camera_name`、`serial_no`。无有效 `cameras` 时不启动任何节点。示例配置见 `help/config/anyplug.machine.yaml`。

### 常用说明

- 参数列表：`ros2 param list`；读写见 `ros2 param get/set`。
- 深度对齐彩色：`align_depth.enable:=true`；点云：`pointcloud.enable:=true`。
- 坐标系：发布为 optical frame；静态 TF 见 `/tf_static`。
- 完整参数、话题、滤波器、服务说明见 [上游 README](https://github.com/realsenseai/realsense-ros/blob/ros2-master/README.md)。

---

## 快速对照

| 相机 | 典型启动 |
|------|----------|
| Berxel | `ros2 launch berxel_camera_ros2 berxel_camera_iHawk100.launch.py` |
| RealSense（整机） | `ros2 launch realsense2_camera camera_rs_flexiv_launch.py machine_yaml:=…` |
