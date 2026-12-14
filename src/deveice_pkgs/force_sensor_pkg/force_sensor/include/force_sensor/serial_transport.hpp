#ifndef FORCE_SENSOR__SERIAL_TRANSPORT_HPP_
#define FORCE_SENSOR__SERIAL_TRANSPORT_HPP_

#include <serial/serial.h>

#include "force_sensor/wrench_session.hpp"

namespace force_sen
{
class SerialTransport : public WrenchTransport
{
public:
  explicit SerialTransport(const WrenchConfig & config);
  ~SerialTransport() override;
  SerialTransport(const SerialTransport &) = delete;
  SerialTransport & operator=(const SerialTransport &) = delete;
  void open() override;
  std::string read() override;
  size_t write(const std::string & data) override;
  void close() override;
  void set_baudrate(unsigned int baudrate);

private:
  serial::Serial serial_;
  std::string port_;
  int lock_fd_{-1};
};
}  // namespace force_sen

#endif  // FORCE_SENSOR__SERIAL_TRANSPORT_HPP_
