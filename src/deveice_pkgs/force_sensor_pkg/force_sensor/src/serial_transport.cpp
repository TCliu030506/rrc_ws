#include "force_sensor/serial_transport.hpp"

#include <algorithm>
#include <exception>
#include <filesystem>
#include <regex>
#include <stdexcept>

#include <fcntl.h>
#include <sys/file.h>
#include <unistd.h>

namespace force_sen
{
SerialTransport::SerialTransport(const WrenchConfig & config)
: port_(config.port)
{
  serial_.setPort(config.port);
  serial_.setBaudrate(static_cast<uint32_t>(config.baudrate));
  serial::Timeout timeout = serial::Timeout::simpleTimeout(100);
  serial_.setTimeout(timeout);
}

SerialTransport::~SerialTransport()
{
  try {
    close();
  } catch (...) {              /* Session reports cleanup failure. */
  }
}

void SerialTransport::open()
{
  const auto resolved = std::filesystem::canonical(port_).string();
  serial_.setPort(resolved);
  const auto name = std::regex_replace(resolved.substr(1), std::regex("[^A-Za-z0-9_.-]"), "_");
  const auto lock_path = "/tmp/brt_rs485_encoder_port_locks/" + name + ".lock";
  std::filesystem::create_directories("/tmp/brt_rs485_encoder_port_locks");
  lock_fd_ = ::open(lock_path.c_str(), O_CREAT | O_RDWR | O_CLOEXEC, 0600);
  if (lock_fd_ < 0 || flock(lock_fd_, LOCK_EX | LOCK_NB) != 0) {
    if (lock_fd_ >= 0) {::close(lock_fd_);}
    lock_fd_ = -1;
    throw std::runtime_error("Serial port lock unavailable");
  }
  try {
    serial_.open();
  } catch (...) {
    close();
    throw;
  }
}

std::string SerialTransport::read()
{
  return serial_.read(std::min(serial_.available(), read_limit));
}

size_t SerialTransport::write(const std::string & data)
{
  return serial_.write(data);
}

void SerialTransport::set_baudrate(unsigned int baudrate)
{
  serial_.setBaudrate(baudrate);
}

void SerialTransport::close()
{
  std::exception_ptr error;
  try {
    if (serial_.isOpen()) {serial_.close();}
  } catch (...) {
    error = std::current_exception();
  }
  if (lock_fd_ >= 0) {
    flock(lock_fd_, LOCK_UN);
    ::close(lock_fd_);
    lock_fd_ = -1;
  }
  if (error) {
    std::rethrow_exception(error);
  }
}
}  // namespace force_sen
