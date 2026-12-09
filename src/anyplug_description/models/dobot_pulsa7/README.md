# DOBOT PULSA 7

`pulsa7.urdf` 和 `meshes/` 来自用户提供的 `Pulsa7.stp`。Creo AP214 文件包含七个单独放置的零件 IC7-BASE 和 IC7-LINK1 至 IC7-LINK6。输入文件的 SHA-256 为 `3abe024feb8abd0a06e67267b741120438b6ff776ab3c47b220dfdb0a100f637`。[越疆 STEP 文件详情](https://portal.dobot.cn/downloaddetail?id=2123299327349682177)

`import_step.py /path/to/Pulsa7.stp` 可重新导出。需安装 numpy 和 cadquery-ocp-novtk。网格单位为米，近似弦差参数为 0.25 mm。导出保留装配放置变换，预览以统一材质渲染外表面。

## 运动学约定

各轴由相邻壳体的同轴圆柱面推定。模型 base 的 XYZ 分别对应 CAD 的 ZXY，安装平面取 CAD Y=2.6 mm。以 STEP 的直立装配姿态为零位，各轴在此姿态下为 +Z、+Y、+Y、+Z、+Y、+Z。实测 CAD 中 J2–J3 轴距为 480 mm，J3–J5 轴线间距为 430 mm，J6 轴横向偏移 125 mm。法兰原点取 J6 轴与 CAD 末端面 Y=1367.6 mm 的交点，显示值已按约 0.01 mm 取整。控制器零偏、关节正负和法兰绕轴的角度需要控制器坐标定义或实机姿态来验证。

URDF 采用厂商发布的关节行程和最大角速度。effort=0 为未提供的力矩占位值。模型用于几何和运动学仿真；质量惯量、传动和接触参数未提供。[越疆规格](https://www.dobot-robots.com/products/pulsa/pulsa.html)

## 使用

网页 `index.html` 通过 HTTP 读取同一份 URDF 和七个 STL。下载包 `pulsa7_description.zip` 含可用 colcon 构建的 ROS 2 描述包和全部网格。

在 dynamic_plug_insertion 项目根目录运行 `python3 robot_models/dobot_pulsa7/make_station_replay.py robot_web robot_web/replays/dobot_pulsa7`。它读取工位的 TCP 轨迹，按这台六轴机械臂独立求解法兰姿态并生成回放。仿真沿用工位的 120 mm 工具偏移，未校验实机工装和碰撞。旧版 `pulsa7_approx.urdf` 仅用于兼容早期文件链接。
