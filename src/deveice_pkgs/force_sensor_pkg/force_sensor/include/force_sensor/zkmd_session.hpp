#ifndef FORCE_SENSOR__ZKMD_SESSION_HPP_
#define FORCE_SENSOR__ZKMD_SESSION_HPP_

#include <optional>

#include "force_sensor/wrench_session.hpp"

namespace force_sen
{
class ZkmdSession : public WrenchBackend
{
public:
  ZkmdSession(
    const WrenchConfig & config, const std::string & byte_order, const std::string & source_units,
    double response_timeout_sec, std::shared_ptr<WrenchTransport> transport,
    std::function<double()> monotonic, const std::string & acquisition_mode = "poll");
  ~ZkmdSession() override;
  std::vector<WrenchSample> poll() override;
  bool connected() const override {return connected_;}
  bool valid() const override;
  double age() const override;
  const std::string & last_error() const override {return last_error_;}
  size_t errors() const override {return errors_;}

private:
  std::optional<WrenchSample> parse(const std::string & raw);
  bool prepare(double now);
  std::vector<WrenchSample> poll_stream(double now);
  void release();

  WrenchConfig config_;
  std::shared_ptr<WrenchTransport> transport_;
  std::function<double()> monotonic_;
  bool little_endian_;
  bool stream_;
  double scale_;
  double response_timeout_sec_;
  bool owned_{false};
  bool connected_{false};
  bool streaming_{false};
  enum class Setup {stopping, draining, fixed_format, ready};
  Setup setup_{Setup::stopping};
  bool start_ack_pending_{false};
  std::string ack_buffer_;
  double quiet_until_{0};
  double stop_deadline_{0};
  std::optional<double> response_deadline_;
  std::optional<double> last_valid_;
  bool has_sample_{false};
  double next_request_{0};
  double reconnect_at_{0};
  std::string buffer_;
  std::string last_error_;
  size_t errors_{0};
};
}  // namespace force_sen

#endif  // FORCE_SENSOR__ZKMD_SESSION_HPP_
