#pragma once

#include <cstdint>
#include <mutex>
#include <stdexcept>
#include <string>
#include <vector>

namespace rgi_gripper_cpp {

class ModbusSession
{
public:
  ModbusSession();
  ~ModbusSession();

  ModbusSession(const ModbusSession &) = delete;
  ModbusSession & operator=(const ModbusSession &) = delete;

  /** @return true if TCP/RTU link is up */
  bool connect(const std::string & device, int baud, int slave_id, double timeout_sec);
  void disconnect();
  bool is_connected() const;

  void write_u16(int addr, uint16_t val);
  void write_mul(int addr, const std::vector<uint16_t> & vals);
  std::vector<uint16_t> read_u16s(int addr, int count);

private:
  /** libmodbus context; header 侧不透明，避免与 modbus.h 中 typedef 冲突 */
  void * ctx_{nullptr};
  bool connected_{false};
  mutable std::mutex mutex_;

  void close_unlocked();
  static void check_rc(int rc, const char * what);
};

}  // namespace rgi_gripper_cpp
