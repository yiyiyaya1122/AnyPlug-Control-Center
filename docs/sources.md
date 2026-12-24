# 厂商驱动与模型来源

以下来源均位于 all-in-one。驱动按 Git 提交导入，保留源码和已有许可证。Dobot 驱动包名为 `dobot_bringup`，来源仍记为 V4。

- Flexiv 机械臂取自 `/home/midea/projects/anyplug/src/arm/flexiv`。驱动提交 `9a47a1e306ee6fbbe6de015261da850a8266cf57`，消息提交 `a756673da20c50a565f278332cf43ea730a78fe9`。原工作树中未提交的驱动修改未纳入。
- 大寰 RGI 以及 RealSense、Berxel、IDMVS 取自 `/home/midea/projects/anyplug/src` 的 `14aac3d838f06355359923188874b610155ed519`。
- DOBOT V4 取自 `/home/midea/projects/ruiw/DOBOT_6Axis_ROS2_V4` 的 `7807ef8fb31e8f86a76cd474a4a9cddffef6eca9`。驱动包为 `dobot_bringup`，接口并入 `anyplug_interfaces` 的 `msg/dobot` 与 `srv/dobot`，许可证保留在驱动目录。PULSA 7 的协议、固件和控制能力需要针对实机确认。
- Flexiv Rizon 4、DOBOT PULSA 7、遨博 iS7(FT) 模型参考 `/home/midea/projects/ruiw/dynamic_plug_insertion/robot_models` 的 `f434f9510969227caae96666c3b4faee2a771220`。迁入 MJCF 或 URDF 及引用网格。两份 URDF 的 ROS 资源路径指向 `anyplug_description` 的安装目录；Flexiv 沿用 MJCF 的相对资源路径。PULSA 7 的模型关节约定和法兰位姿还需与控制器核对。

`src/anyplug_drivers/COLCON_IGNORE` 隔离厂商源码。可为单个厂商建立独立的构建和安装目录。例如，在加载 Humble 环境后单独构建 DOBOT 包。

```bash
colcon build --packages-select anyplug_interfaces
source install/local_setup.bash
colcon --log-base log/dobot build \
  --base-paths src/anyplug_drivers/arms/dobot \
  --build-base build/dobot --install-base install/dobot
```

SDK、运行依赖和原生 launch 参数参考对应驱动包。Mock 工位不依赖这些包，也不执行其启动文件。

旧 AnyPlug 的 Flexiv、RGI 和部分相机驱动仍依赖 `common_utils_cpp` 或 `plug_interface`。这两个原版包的快照放在 `src/anyplug_drivers/legacy_support`，仅供对应厂商构建使用。构建 Flexiv、RGI 或 Berxel 时，将此路径与所选厂商目录一起传入 `--base-paths`。

RGI 驱动包位于 `src/anyplug_drivers/tools/rgi_gripper`。状态与命令接口放在 `anyplug_interfaces` 的 `RgiState` 和 `RgiCommand`。构建时先安装本工作空间的 `anyplug_interfaces`，再加载 Humble 与 `install/legacy-vendor` 后执行：

```bash
colcon --log-base log/legacy-vendor build \
  --base-paths src/anyplug_drivers/legacy_support src/anyplug_drivers/tools/rgi_gripper \
  --build-base build/legacy-vendor --install-base install/legacy-vendor \
  --packages-select rgi_gripper
```

末端工具控制包位于 `src/anyplug_drivers/tools/end_tool_control`。它提供 RGI 夹爪的 ToolDahunnCtrl 服务，后续可在同一包中接入其他末端工具。构建时加载 Humble、`install/legacy-vendor` 和 `install/vendor` 后执行：

```bash
colcon --log-base log/vendor build \
  --base-paths src/anyplug_drivers/tools/end_tool_control \
  --build-base build/vendor --install-base install/vendor \
  --packages-select end_tool_control
```

模型目录中的上游 README 也保留了原项目的转换与回放说明。那些工具仍归 `dynamic_plug_insertion`，本工作空间安装模型描述与素材。

## 初次构建验证

在 all-in-one 的 ROS 2 Humble 环境中，四个系统包通过默认构建。Flexiv、RGI、RealSense、Berxel、IDMVS 通过旧驱动独立构建，DOBOT 驱动包通过单独构建。Berxel SDK 在 x86_64 上产生调用约定属性警告。此处的验证范围为源码构建及安装。

两套 Mock 工位均通过 ROS 状态发布检查。Flexiv 七轴和 DOBOT 六轴配置中的关节名与安装后的模型一致，三套模型的网格引用均可解析。实机兼容性和运动仍待单独验证。
