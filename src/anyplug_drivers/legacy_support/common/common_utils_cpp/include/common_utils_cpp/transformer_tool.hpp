#pragma once

#include <array>
#include <cmath>

#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/quaternion.hpp>

namespace common_utils_cpp::transformer_tool
{

using Matrix4 = std::array<double, 16>;

inline geometry_msgs::msg::Quaternion normalize_quaternion(
  const geometry_msgs::msg::Quaternion & q)
{
  const double norm = std::sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);
  geometry_msgs::msg::Quaternion out;
  if (norm < 1e-8) {
    out.w = 1.0;
    return out;
  }
  out.x = q.x / norm;
  out.y = q.y / norm;
  out.z = q.z / norm;
  out.w = q.w / norm;
  return out;
}

inline geometry_msgs::msg::Quaternion quaternion_from_euler(
  double roll, double pitch, double yaw)
{
  const double cy = std::cos(yaw * 0.5);
  const double sy = std::sin(yaw * 0.5);
  const double cp = std::cos(pitch * 0.5);
  const double sp = std::sin(pitch * 0.5);
  const double cr = std::cos(roll * 0.5);
  const double sr = std::sin(roll * 0.5);
  geometry_msgs::msg::Quaternion q;
  q.w = cr * cp * cy + sr * sp * sy;
  q.x = sr * cp * cy - cr * sp * sy;
  q.y = cr * sp * cy + sr * cp * sy;
  q.z = cr * cp * sy - sr * sp * cy;
  return normalize_quaternion(q);
}

inline geometry_msgs::msg::Quaternion quaternion_multiply(
  const geometry_msgs::msg::Quaternion & a,
  const geometry_msgs::msg::Quaternion & b)
{
  geometry_msgs::msg::Quaternion q;
  q.x = a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y;
  q.y = a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x;
  q.z = a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w;
  q.w = a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z;
  return normalize_quaternion(q);
}

inline std::array<double, 9> quaternion_to_rotation_matrix(
  const geometry_msgs::msg::Quaternion & q_in)
{
  const auto q = normalize_quaternion(q_in);
  return {
    1.0 - 2.0 * (q.y * q.y + q.z * q.z), 2.0 * (q.x * q.y - q.w * q.z),
    2.0 * (q.x * q.z + q.w * q.y),
    2.0 * (q.x * q.y + q.w * q.z), 1.0 - 2.0 * (q.x * q.x + q.z * q.z),
    2.0 * (q.y * q.z - q.w * q.x),
    2.0 * (q.x * q.z - q.w * q.y), 2.0 * (q.y * q.z + q.w * q.x),
    1.0 - 2.0 * (q.x * q.x + q.y * q.y)};
}

inline std::array<double, 3> rotate_vector(
  const geometry_msgs::msg::Quaternion & q,
  const std::array<double, 3> & v)
{
  const auto r = quaternion_to_rotation_matrix(q);
  return {
    r[0] * v[0] + r[1] * v[1] + r[2] * v[2],
    r[3] * v[0] + r[4] * v[1] + r[5] * v[2],
    r[6] * v[0] + r[7] * v[1] + r[8] * v[2]};
}

inline geometry_msgs::msg::Quaternion quaternion_from_rotation_matrix(
  const std::array<double, 9> & r)
{
  geometry_msgs::msg::Quaternion q;
  const double trace = r[0] + r[4] + r[8];
  if (trace > 0.0) {
    const double s = 0.5 / std::sqrt(trace + 1.0);
    q.w = 0.25 / s;
    q.x = (r[7] - r[5]) * s;
    q.y = (r[2] - r[6]) * s;
    q.z = (r[3] - r[1]) * s;
  } else if (r[0] > r[4] && r[0] > r[8]) {
    const double s = 2.0 * std::sqrt(1.0 + r[0] - r[4] - r[8]);
    q.w = (r[7] - r[5]) / s;
    q.x = 0.25 * s;
    q.y = (r[1] + r[3]) / s;
    q.z = (r[2] + r[6]) / s;
  } else if (r[4] > r[8]) {
    const double s = 2.0 * std::sqrt(1.0 + r[4] - r[0] - r[8]);
    q.w = (r[2] - r[6]) / s;
    q.x = (r[1] + r[3]) / s;
    q.y = 0.25 * s;
    q.z = (r[5] + r[7]) / s;
  } else {
    const double s = 2.0 * std::sqrt(1.0 + r[8] - r[0] - r[4]);
    q.w = (r[3] - r[1]) / s;
    q.x = (r[2] + r[6]) / s;
    q.y = (r[5] + r[7]) / s;
    q.z = 0.25 * s;
  }
  return normalize_quaternion(q);
}

inline Matrix4 pose_to_matrix4x4(const geometry_msgs::msg::Pose & pose)
{
  const auto r = quaternion_to_rotation_matrix(pose.orientation);
  return {r[0], r[1], r[2], pose.position.x,
    r[3], r[4], r[5], pose.position.y,
    r[6], r[7], r[8], pose.position.z,
    0.0, 0.0, 0.0, 1.0};
}

inline geometry_msgs::msg::Pose matrix4x4_to_pose(const Matrix4 & m)
{
  geometry_msgs::msg::Pose pose;
  pose.position.x = m[3];
  pose.position.y = m[7];
  pose.position.z = m[11];
  pose.orientation = quaternion_from_rotation_matrix({m[0], m[1], m[2], m[4], m[5], m[6], m[8], m[9], m[10]});
  return pose;
}

inline Matrix4 multiply_matrix4x4(const Matrix4 & a, const Matrix4 & b)
{
  Matrix4 out{};
  for (int row = 0; row < 4; ++row) {
    for (int col = 0; col < 4; ++col) {
      double sum = 0.0;
      for (int k = 0; k < 4; ++k) {
        sum += a[row * 4 + k] * b[k * 4 + col];
      }
      out[row * 4 + col] = sum;
    }
  }
  return out;
}

inline Matrix4 invert_matrix4x4(const Matrix4 & m)
{
  Matrix4 out{};
  out[0] = m[0]; out[1] = m[4]; out[2] = m[8];
  out[4] = m[1]; out[5] = m[5]; out[6] = m[9];
  out[8] = m[2]; out[9] = m[6]; out[10] = m[10];
  out[3] = -(out[0] * m[3] + out[1] * m[7] + out[2] * m[11]);
  out[7] = -(out[4] * m[3] + out[5] * m[7] + out[6] * m[11]);
  out[11] = -(out[8] * m[3] + out[9] * m[7] + out[10] * m[11]);
  out[15] = 1.0;
  return out;
}

inline Matrix4 build_transform_from_xyz_rpy(
  double dx, double dy, double dz, double rx, double ry, double rz, bool degrees = false)
{
  if (degrees) {
    constexpr double kDegToRad = M_PI / 180.0;
    rx *= kDegToRad;
    ry *= kDegToRad;
    rz *= kDegToRad;
  }
  const auto q = quaternion_from_euler(rx, ry, rz);
  auto m = pose_to_matrix4x4(geometry_msgs::msg::Pose{});
  const auto r = quaternion_to_rotation_matrix(q);
  m = {r[0], r[1], r[2], dx, r[3], r[4], r[5], dy, r[6], r[7], r[8], dz, 0.0, 0.0, 0.0, 1.0};
  return m;
}

inline geometry_msgs::msg::Pose compose_pose(
  const geometry_msgs::msg::Pose & base_pose,
  const Matrix4 & relative_transform)
{
  return matrix4x4_to_pose(multiply_matrix4x4(pose_to_matrix4x4(base_pose), relative_transform));
}

inline geometry_msgs::msg::Pose solve_parent_pose_from_child_pose(
  const geometry_msgs::msg::Pose & child_pose,
  const Matrix4 & parent_to_child)
{
  return matrix4x4_to_pose(
    multiply_matrix4x4(pose_to_matrix4x4(child_pose), invert_matrix4x4(parent_to_child)));
}

}  // namespace common_utils_cpp::transformer_tool
