#include "force_sensor/zkmd_session.hpp"

#include "force_sensor/zkmd_device.hpp"

#include <algorithm>
#include <cmath>
#include <exception>
#include <stdexcept>
#include <utility>

namespace force_sen
{
namespace
{
constexpr size_t frame_size = 29;
constexpr double stop_quiet_sec = 0.01;
bool positive(double value)
{
  return std::isfinite(value) && value > 0;
}
}  // namespace

ZkmdSession::ZkmdSession(
  const WrenchConfig & config, const std::string & byte_order, const std::string & source_units,
  double response_timeout_sec, std::shared_ptr<WrenchTransport> transport,
  std::function<double()> monotonic, const std::string & acquisition_mode)
: config_(config), transport_(std::move(transport)), monotonic_(std::move(monotonic)),
  little_endian_(byte_order == "little"), stream_(acquisition_mode == "stream"),
  scale_(source_units == "kgf" ? 9.80665 : 1.0),
  response_timeout_sec_(response_timeout_sec)
{
  if (config.port.empty() || config.rate <= 0 || config.rate > 1000 || config.baudrate <= 0 ||
    !positive(config.state_timeout_sec) || !positive(config.reconnect_interval_sec) ||
    !positive(response_timeout_sec) || response_timeout_sec > config.state_timeout_sec ||
    config.auto_zero || config.checksum_mode != "none" ||
    config.force_scale != 1.0 || config.torque_scale != 1.0 || !transport_ || !monotonic_)
  {
    throw std::invalid_argument("Invalid Y75-H32 configuration");
  }
  if (acquisition_mode != "poll" && !stream_) {
    throw std::invalid_argument("zkmd_acquisition_mode must be poll or stream");
  }
  if (stream_ && config.baudrate < 290000) {
    throw std::invalid_argument("Y75-H32 stream requires baudrate >= 290000 for 1 kHz at 8N1");
  }
  if ((byte_order != "little" && byte_order != "big") ||
    (source_units != "kgf" && source_units != "si"))
  {
    throw std::invalid_argument(
            "Y75-H32 requires verified zkmd_byte_order (little/big) and zkmd_source_units "
            "(kgf for kgf and kgf*m, si for N and N*m)");
  }
}

ZkmdSession::~ZkmdSession()
{
  try {
    release();
  } catch (...) {
    // The transport also releases its resources on destruction.
  }
}

void ZkmdSession::release()
{
  connected_ = false;
  has_sample_ = false;
  response_deadline_.reset();
  buffer_.clear();
  ack_buffer_.clear();
  start_ack_pending_ = false;
  if (owned_) {
    std::exception_ptr stop_error;
    if (streaming_) {
      streaming_ = false;
      try {
        zkmd_write(*transport_, ZkmdCommand::stop);
      } catch (...) {
        stop_error = std::current_exception();
      }
    }
    transport_->close();
    owned_ = false;
    if (stop_error) {
      std::rethrow_exception(stop_error);
    }
  }
}

bool ZkmdSession::valid() const
{
  return connected_ && has_sample_ && age() <= config_.state_timeout_sec &&
         (!stream_ || (response_deadline_ && monotonic_() < *response_deadline_));
}

double ZkmdSession::age() const
{
  return last_valid_ ? monotonic_() - *last_valid_ : -1.0;
}

std::optional<WrenchSample> ZkmdSession::parse(const std::string & raw)
{
  const char header[] = {'\xAA', '\x55', stream_ ? '\x02' : '\x03', '\0'};
  std::optional<WrenchSample> result;
  for (const char byte : raw) {
    buffer_.push_back(byte);
    while (!buffer_.empty() && buffer_.size() <= sizeof(header) - 1 &&
      buffer_.compare(0, buffer_.size(), header, buffer_.size()) != 0)
    {
      buffer_.erase(0, 1);
    }
    if (buffer_.size() < frame_size) {
      continue;
    }
    if (buffer_.compare(27, 2, "\x0D\x0A") == 0) {
      const auto order = little_endian_ ? ZkmdByteOrder::little : ZkmdByteOrder::big;
      if (auto decoded = zkmd_decode(std::string_view(buffer_).substr(3, 24), order)) {
        WrenchSample sample{};
        std::transform(
          decoded->begin(), decoded->end(), sample.values.begin(),
          [this](double value) {return value * scale_;});
        if (result && !stream_) {
          throw std::runtime_error("Multiple Y75-H32 measurements for a single request");
        }
        result = sample;
        buffer_.clear();
        continue;
      }
    }
    ++errors_;
    last_error_ = "Invalid Y75-H32 measurement frame";
    const auto next = buffer_.find(header, 1);
    if (next != std::string::npos) {
      buffer_.erase(0, next);
    } else {
      // Retain a possible split header at the end of the rejected candidate.
      const size_t keep = buffer_.compare(frame_size - 2, 2, header, 2) == 0 ? 2 :
        (buffer_.back() == header[0] ? 1 : 0);
      buffer_.erase(0, frame_size - keep);
    }
  }
  return result;
}

bool ZkmdSession::prepare(double now)
{
  if (setup_ == Setup::ready) {
    return true;
  }
  if (now >= stop_deadline_) {
    throw std::runtime_error(
            setup_ == Setup::fixed_format ? "Y75-H32 missing B1 fixed-format ACK" :
            "Y75-H32 missing 81 stop ACK or serial line did not quiet");
  }
  const auto raw = transport_->read();
  if (setup_ == Setup::stopping) {
    if (zkmd_take_ack(ack_buffer_, raw, ZkmdCommand::stop)) {
      setup_ = Setup::draining;
      quiet_until_ = monotonic_() + stop_quiet_sec;
    }
  } else if (setup_ == Setup::draining) {
    if (!raw.empty()) {
      quiet_until_ = monotonic_() + stop_quiet_sec;
    } else if (now >= quiet_until_) {
      zkmd_write(*transport_, ZkmdCommand::fixed);
      setup_ = Setup::fixed_format;
      stop_deadline_ = monotonic_() + response_timeout_sec_;
    }
  } else if (zkmd_take_ack(ack_buffer_, raw, ZkmdCommand::fixed)) {
    setup_ = Setup::ready;
    return true;
  }
  return false;
}

std::vector<WrenchSample> ZkmdSession::poll_stream(double now)
{
  if (!streaming_) {
    // Treat even a partial start write as potentially starting the device.
    streaming_ = true;
    start_ack_pending_ = true;
    zkmd_write(*transport_, ZkmdCommand::stream);
    response_deadline_ = monotonic_() + response_timeout_sec_;
    return {};
  }

  if (now >= *response_deadline_) {
    throw std::runtime_error(
            start_ack_pending_ ? "Y75-H32 missing 82 stream-start ACK" :
            "Y75-H32 stream timed out");
  }
  auto raw = transport_->read();
  const double received = monotonic_();
  if (received >= *response_deadline_ || raw.size() >= WrenchTransport::read_limit) {
    throw std::runtime_error("Y75-H32 stream read late or serial buffer backed up");
  }
  if (start_ack_pending_) {
    auto after_ack = zkmd_take_ack(ack_buffer_, raw, ZkmdCommand::stream);
    if (!after_ack) {
      return {};
    }
    start_ack_pending_ = false;
    response_deadline_ = received + response_timeout_sec_;
    raw = std::move(*after_ack);
  }
  if (auto sample = parse(raw)) {
    response_deadline_ = received + response_timeout_sec_;
    last_valid_ = received;
    has_sample_ = true;
    last_error_.clear();
    return {*sample};
  }
  return {};
}

std::vector<WrenchSample> ZkmdSession::poll()
{
  try {
    const double now = monotonic_();
    if (!connected_) {
      if (now < reconnect_at_) {
        return {};
      }
      release();
      owned_ = true;
      transport_->open();
      connected_ = true;
      next_request_ = now;
      zkmd_write(*transport_, ZkmdCommand::stop);
      setup_ = Setup::stopping;
      stop_deadline_ = monotonic_() + std::max(config_.state_timeout_sec, 0.05);
    }
    if (!prepare(monotonic_())) {
      return {};
    }
    if (stream_) {
      return poll_stream(monotonic_());
    }
    if (response_deadline_) {
      if (now >= *response_deadline_) {
        throw std::runtime_error("Y75-H32 response timed out");
      }
      const auto raw = transport_->read();
      if (monotonic_() >= *response_deadline_) {
        throw std::runtime_error("Y75-H32 response timed out");
      }
      if (auto sample = parse(raw)) {
        response_deadline_.reset();
        buffer_.clear();
        last_valid_ = monotonic_();
        has_sample_ = true;
        last_error_.clear();
        return {*sample};
      }
    } else if (!transport_->read().empty()) {
      // Do not start a request in the same poll that discarded unsolicited bytes.
      ++errors_;
      last_error_ = "Discarded unsolicited Y75-H32 serial data";
    } else if (now >= next_request_) {
      zkmd_write(*transport_, ZkmdCommand::once);
      const double sent_at = monotonic_();
      response_deadline_ = sent_at + response_timeout_sec_;
      next_request_ = sent_at + 1.0 / config_.rate;
    }
  } catch (const std::exception & error) {
    ++errors_;
    last_error_ = error.what();
    reconnect_at_ = monotonic_() + config_.reconnect_interval_sec;
    try {
      release();
    } catch (const std::exception & close_error) {
      last_error_ += std::string("; close failed: ") + close_error.what();
    }
  }
  return {};
}
}  // namespace force_sen
