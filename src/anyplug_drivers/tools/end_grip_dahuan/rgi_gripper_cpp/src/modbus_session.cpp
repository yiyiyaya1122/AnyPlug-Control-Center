#include "rgi_gripper_cpp/modbus_session.hpp"

#include <cerrno>
#include <modbus/modbus.h>
#include <cstring>

namespace rgi_gripper_cpp {

namespace {

modbus_t * mb_ctx(void * p)
{
  return static_cast<modbus_t *>(p);
}

}  // namespace

ModbusSession::ModbusSession() = default;

ModbusSession::~ModbusSession()
{
  std::lock_guard<std::mutex> lock(mutex_);
  close_unlocked();
}

bool ModbusSession::connect(
  const std::string & device, int baud, int slave_id, double timeout_sec)
{
  std::lock_guard<std::mutex> lock(mutex_);
  close_unlocked();

  ctx_ = modbus_new_rtu(device.c_str(), baud, 'N', 8, 1);
  if (!ctx_) {
    return false;
  }

  if (modbus_set_slave(mb_ctx(ctx_), slave_id) == -1) {
    close_unlocked();
    return false;
  }

  long sec = static_cast<long>(timeout_sec);
  uint32_t usec = static_cast<uint32_t>((timeout_sec - static_cast<double>(sec)) * 1e6 + 0.5);
  modbus_set_response_timeout(mb_ctx(ctx_), sec, usec);

  if (modbus_connect(mb_ctx(ctx_)) == -1) {
    close_unlocked();
    return false;
  }

  connected_ = true;
  return true;
}

void ModbusSession::disconnect()
{
  std::lock_guard<std::mutex> lock(mutex_);
  close_unlocked();
}

bool ModbusSession::is_connected() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return connected_ && ctx_ != nullptr;
}

void ModbusSession::close_unlocked()
{
  connected_ = false;
  if (ctx_) {
    modbus_close(mb_ctx(ctx_));
    modbus_free(mb_ctx(ctx_));
    ctx_ = nullptr;
  }
}

void ModbusSession::check_rc(int rc, const char * what)
{
  if (rc == -1) {
    throw std::runtime_error(std::string(what) + ": " + std::strerror(errno));
  }
}

void ModbusSession::write_u16(int addr, uint16_t val)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (!connected_ || !ctx_) {
    throw std::runtime_error("modbus not connected");
  }
  check_rc(modbus_write_register(mb_ctx(ctx_), addr, val), "write_register");
}

void ModbusSession::write_mul(int addr, const std::vector<uint16_t> & vals)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (!connected_ || !ctx_) {
    throw std::runtime_error("modbus not connected");
  }
  if (vals.empty()) {
    return;
  }
  check_rc(
    modbus_write_registers(
      mb_ctx(ctx_), addr, static_cast<int>(vals.size()), vals.data()),
    "write_registers");
}

std::vector<uint16_t> ModbusSession::read_u16s(int addr, int count)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (!connected_ || !ctx_) {
    throw std::runtime_error("modbus not connected");
  }
  std::vector<uint16_t> out(static_cast<size_t>(count));
  check_rc(modbus_read_registers(mb_ctx(ctx_), addr, count, out.data()), "read_registers");
  return out;
}

}  // namespace rgi_gripper_cpp
