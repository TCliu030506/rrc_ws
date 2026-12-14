#ifndef FORCE_SENSOR__ZKMD_DEVICE_HPP_
#define FORCE_SENSOR__ZKMD_DEVICE_HPP_

#include <optional>
#include <string_view>

#include "force_sensor/wrench_session.hpp"

namespace force_sen
{
enum class ZkmdCommand : unsigned char
{
  stop = 0x01, stream = 0x02, once = 0x03, fixed = 0x31
};
enum class ZkmdByteOrder {little, big};
using ZkmdValues = std::array<double, 6>;

void zkmd_write(
  WrenchTransport & transport, ZkmdCommand command, std::string_view payload = {});
std::optional<std::string> zkmd_take_ack(
  std::string & buffer, std::string_view raw, ZkmdCommand command);
std::optional<ZkmdValues> zkmd_decode(std::string_view payload, ZkmdByteOrder order);

}  // namespace force_sen

#endif  // FORCE_SENSOR__ZKMD_DEVICE_HPP_
