# AUBO-iS7(FT)

iS7(FT) 六轴模型取自遨博官方 [aubo_description 固定版本](https://github.com/AuboRobot/aubo_description/tree/47fa5e02fa873f27f7e812d31f31e3f4cf5e56b1)。保留官方关节定义、七个 DAE 外观文件、七个 STL 碰撞文件和上游 package.xml。本地 URDF 为 DAE 增加了 0.001 的显示缩放，将装配后的毫米坐标换算成米；导出时对照同一连杆的原厂碰撞网格逐件检查包围盒。遨博也提供[本体 STEP 及尺寸图](https://developer.aubo-robotics.cn/en/hardware/robot_arm_is_models_drawings.html)。

在工位页面选择 AUBO-iS7(FT)。工位使用 URDF 的关节坐标、轴向、速度上限和法兰末端 wrist3_Link，沿法兰局部 +Z 使用现有仿真工具偏移 120 mm。按当前工位配置将 J3 行程限制为 ±162°。其余关节沿用 URDF 的范围。[iS 系列规格书](https://www.aubo-robotics.cn/ossab/files/02/02/%C2%A9%20AUBO%20Robotics%20ZH%20IS%20Series-7.pdf)

在 dynamic_plug_insertion 根目录执行以下命令可从工位 TCP 轨迹重新生成该机型的网格和逐帧逆解。运行需要 Python、NumPy 和 SciPy。

```bash
python3 "robot_models/aubo_is7(FT)/make_station_replay.py" robot_web "robot_web/replays/aubo_is7(FT)"
```

导出会校验每帧逆解残差、关节行程和相邻帧平均关节速度。网页使用原厂黑色和橙色外观材质；当前回放只计算运动学，未执行碰撞、力矩或插拔接触验证。
