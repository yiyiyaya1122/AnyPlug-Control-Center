std_msgs/Header header
sensor_msgs/CompressedImage color       # jpeg；header.stamp 为彩色帧设备时间戳
sensor_msgs/CompressedImage depth       # png，解码为 mono16，单位毫米；header.stamp 为深度帧设备时间戳
sensor_msgs/CameraInfo camera_info      # 彩色内参，像素 (u, v) 与两张图对应
