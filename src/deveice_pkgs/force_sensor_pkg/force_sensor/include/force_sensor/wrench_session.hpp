#ifndef FORCE_SENSOR__WRENCH_SESSION_HPP_
#define FORCE_SENSOR__WRENCH_SESSION_HPP_

#include <functional>
#include <memory>
#include <string>
#include <vector>

#include <array>
#include <cstdint>

namespace force_sen
{
struct WrenchSample
{
  std::array<double, 6> values;
};

struct WrenchConfig
{
  std::string port;
  int baudrate{115200};
  int rate{100};
  std::string checksum_mode{"none"};
  double state_timeout_sec{0.5};
  double reconnect_interval_sec{2.0};
  double force_scale{1.0};
  double torque_scale{1.0};
  bool auto_zero{false};
};

class WrenchTransport
{
public:
  static constexpr size_t read_limit = 4096;
  virtual ~WrenchTransport() = default;
  virtual void open() = 0;
  virtual std::string read() = 0;
  virtual size_t write(const std::string & data) = 0;
  virtual void close() = 0;
};

// Owned by one ROS callback group. No background SDK worker or concurrent cleanup.
class WrenchBackend
{
public:
  virtual ~WrenchBackend() = default;
  virtual std::vector<WrenchSample> poll() = 0;
  virtual bool connected() const = 0;
  virtual bool valid() const = 0;
  virtual double age() const = 0;
  virtual const std::string & last_error() const = 0;
  virtual size_t errors() const = 0;
};

}  // namespace force_sen
#endif  // FORCE_SENSOR__WRENCH_SESSION_HPP_
