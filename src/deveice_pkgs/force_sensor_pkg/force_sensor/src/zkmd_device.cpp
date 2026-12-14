#include "force_sensor/zkmd_device.hpp"

#include <cmath>
#include <cstring>
#include <limits>
#include <stdexcept>

namespace force_sen
{
namespace
{
constexpr std::string_view tail = "\r\n";
constexpr size_t payload_size = 24;

std::string header(ZkmdCommand command, bool reply = false)
{
  return {'\xaa', '\x55', static_cast<char>(
      static_cast<unsigned char>(command) | (reply ? 0x80 : 0))};
}

}  // namespace

void zkmd_write(WrenchTransport & transport, ZkmdCommand command, std::string_view payload)
{
  auto packet = header(command);
  packet.append(payload).append(tail);
  if (transport.write(packet) != packet.size()) {
    throw std::runtime_error("Short Y75-H32 serial write");
  }
}

std::optional<std::string> zkmd_take_ack(
  std::string & buffer, std::string_view raw, ZkmdCommand command)
{
  const auto expected = header(command, true).append(tail);
  buffer.append(raw);
  const auto found = buffer.find(expected);
  if (found != std::string::npos) {
    auto remaining = buffer.substr(found + expected.size());
    buffer.clear();
    return remaining;
  }
  if (buffer.size() >= expected.size()) {
    buffer.erase(0, buffer.size() - expected.size() + 1);
  }
  return std::nullopt;
}

std::optional<ZkmdValues> zkmd_decode(std::string_view payload, ZkmdByteOrder order)
{
  if (payload.size() != payload_size) {
    return std::nullopt;
  }
  static_assert(sizeof(float) == 4 && std::numeric_limits<float>::is_iec559);
  ZkmdValues values{};
  for (size_t axis = 0; axis < values.size(); ++axis) {
    uint32_t bits = 0;
    for (size_t i = 0; i < 4; ++i) {
      const size_t offset = 4 * axis + (order == ZkmdByteOrder::little ? 3 - i : i);
      bits = (bits << 8) | static_cast<uint8_t>(payload[offset]);
    }
    float value;
    std::memcpy(&value, &bits, sizeof(value));
    if (!std::isfinite(value)) {
      return std::nullopt;
    }
    values[axis] = value;
  }
  return values;
}
}  // namespace force_sen
