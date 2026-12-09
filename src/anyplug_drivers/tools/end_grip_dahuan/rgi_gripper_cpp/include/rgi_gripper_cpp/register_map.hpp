#pragma once

#include <cstdint>

namespace rgi_gripper_cpp {

// 写：夹持
inline constexpr int REG_INIT = 0x0100;
inline constexpr int REG_FORCE = 0x0101;
inline constexpr int REG_POS = 0x0103;
inline constexpr int REG_SPEED = 0x0104;

// 写：旋转（绝对角度）
inline constexpr int REG_ROT_ABS_L = 0x0105;
inline constexpr int REG_ROT_ABS_H = 0x0106;
inline constexpr int REG_ROT_SPEED = 0x0107;
inline constexpr int REG_ROT_FORCE = 0x0108;

inline constexpr int REG_ROT_STOP = 0x0502;
inline constexpr int REG_CLEAR_ALARM = 0x0503;  // 0=默认, 1=清除报错

// 读：反馈
inline constexpr int FB_INIT_STATUS = 0x0200;
inline constexpr int FB_GRIP_STATUS = 0x0201;
inline constexpr int FB_POS = 0x0202;
inline constexpr int FB_ERR = 0x0205;
inline constexpr int FB_STABLE_STATUS = 0x0206;  // 工具稳定状态
inline constexpr int FB_ROT_L = 0x0208;
inline constexpr int FB_ROT_H = 0x0209;
inline constexpr int FB_ROT_INIT_STATUS = 0x020A;  // 旋转轴初始化状态
inline constexpr int FB_ROT_STATUS = 0x020B;

// 0x0200 / 0x020A：与官方 dh_gripper_ros S_INIT_STATES 一致
inline constexpr int INIT_NOT = 0;       // 未初始化
inline constexpr int INIT_FINISHED = 1;  // 初始化完成
inline constexpr int INIT_DOING = 2;     // 初始化中

inline constexpr int IGNORE_POS = -1;
inline constexpr int IGNORE_ROT = 10024;
inline constexpr int STOP_ROT = 1024;

}  // namespace rgi_gripper_cpp
