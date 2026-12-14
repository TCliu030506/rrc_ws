#include <chrono>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>

#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <geometry_msgs/msg/wrench_stamped.hpp>
#include <rclcpp/rclcpp.hpp>

#include "force_sensor/serial_transport.hpp"
#include "force_sensor/wrench_session.hpp"
#include "force_sensor/zkmd_session.hpp"

namespace force_sen
{
class ForceSensorAxis6Node : public rclcpp::Node
{
public:
  ForceSensorAxis6Node()
  : Node("force_sensor_axis_6")
  {
    backend_ = declare_parameter<std::string>("backend", "zkmd_y75_h32");
    if (backend_ != "zkmd_y75_h32") {
      throw std::invalid_argument("Expected Y75-H32 configuration");
    }
    acquisition_mode_ = declare_parameter<std::string>("zkmd_acquisition_mode", "stream");
    const bool stream = acquisition_mode_ == "stream";
    WrenchConfig config;
    config.port = declare_parameter<std::string>("forcesensorport", "");
    config.rate = declare_parameter<int>("forcesensor_rate", stream ? 200 : 100);
    if (stream && config.rate != 200) {
      throw std::invalid_argument("Y75-H32 stream requires forcesensor_rate=200");
    }
    config.baudrate = declare_parameter<int>("baudrate", 460800);
    config.auto_zero = declare_parameter<bool>("auto_zero", false);
    config.checksum_mode = declare_parameter<std::string>("checksum_mode", "none");
    config.state_timeout_sec = declare_parameter<double>("state_timeout_sec", 0.5);
    config.reconnect_interval_sec = declare_parameter<double>("reconnect_interval_sec", 2.0);
    config.force_scale = declare_parameter<double>("force_scale", 1.0);
    config.torque_scale = declare_parameter<double>("torque_scale", 1.0);
    frame_id_ = declare_parameter<std::string>("frame_id", "");
    auto topic = declare_parameter<std::string>("topic_name", "wrench");
    device_id_ = declare_parameter<std::string>("device_id", "flange_force_sensor");
    config_version_ = declare_parameter<std::string>("config_version", "zkmd-y75-h32");
    checksum_mode_ = "not_provided";
    if (frame_id_.empty() || topic.empty() || device_id_.empty() || config_version_.empty()) {
      throw std::invalid_argument("Frame, topic and device/config identifiers must be nonempty");
    }
    // SerialTransport construction configures the object but does not open a device.
    const auto monotonic = []() {
        return std::chrono::duration<double>(
          std::chrono::steady_clock::now().time_since_epoch()).count();
      };
    auto transport = std::make_shared<SerialTransport>(config);
    const auto order = declare_parameter<std::string>("zkmd_byte_order", "");
    unit_basis_ = declare_parameter<std::string>("zkmd_source_units", "");
    const auto timeout = declare_parameter<double>("zkmd_response_timeout_sec", 0.03);
    session_ = std::make_unique<ZkmdSession>(
      config, order, unit_basis_, timeout, transport, monotonic, acquisition_mode_);
    wrench_pub_ = create_publisher<geometry_msgs::msg::WrenchStamped>(topic, 10);
    diagnostic_pub_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>("/diagnostics", 10);
    timer_ = create_wall_timer(
      std::chrono::duration<double>(0.001), [this]() {poll_once();});
    if (stream) {
      publish_timer_ = create_wall_timer(
        std::chrono::milliseconds(5), [this]() {publish_latest();});
    }
    diagnostic_timer_ = create_wall_timer(
      std::chrono::milliseconds(200), [this]() {publish_diagnostic();});
    RCLCPP_INFO(
      get_logger(), "Six-axis sensor configured: %s, backend=%s, checksum=%s",
      config.port.c_str(), backend_.c_str(), checksum_mode_.c_str());
  }

private:
  void poll_once()
  {
    for (const auto & sample : session_->poll()) {
      geometry_msgs::msg::WrenchStamped msg;
      msg.header.stamp = now();
      msg.header.frame_id = frame_id_;
      msg.wrench.force.x = sample.values[0];
      msg.wrench.force.y = sample.values[1];
      msg.wrench.force.z = sample.values[2];
      msg.wrench.torque.x = sample.values[3];
      msg.wrench.torque.y = sample.values[4];
      msg.wrench.torque.z = sample.values[5];
      if (publish_timer_) {
        latest_sample_ = std::move(msg);
      } else {
        wrench_pub_->publish(msg);
      }
    }
    if (publish_timer_ && !session_->valid()) {
      latest_sample_.reset();
    }
  }

  void publish_latest()
  {
    // All three timers share the node's mutually exclusive callback group.
    if (!latest_sample_) {
      return;
    }
    if (session_->valid()) {
      wrench_pub_->publish(*latest_sample_);
    }
    latest_sample_.reset();
  }

  void publish_diagnostic()
  {
    diagnostic_msgs::msg::DiagnosticArray array;
    array.header.stamp = now();
    diagnostic_msgs::msg::DiagnosticStatus status;
    status.name = "sensors/" + device_id_;
    status.hardware_id = device_id_;
    status.level = diagnostic_msgs::msg::DiagnosticStatus::ERROR;
    status.message = session_->connected() ? "Waiting for fresh measurement" : "Disconnected";
    if (session_->valid()) {
      status.level = diagnostic_msgs::msg::DiagnosticStatus::WARN;
      status.message = "Fresh measurement; protocol provides no checksum";
    }
    const auto add = [&status](const std::string & key, const std::string & value) {
        diagnostic_msgs::msg::KeyValue item;
        item.key = key;
        item.value = value;
        status.values.push_back(item);
      };
    add("device_id", device_id_);
    add("config_version", config_version_);
    add("connected", session_->connected() ? "true" : "false");
    add("valid", session_->valid() ? "true" : "false");
    add("last_valid_age_sec", std::to_string(session_->age()));
    add("error_count", std::to_string(session_->errors()));
    add("last_error", session_->last_error());
    add("checksum_mode", checksum_mode_);
    add("timestamp_source", "host_receive_ros_time");
    add("unit_basis", unit_basis_);
    add("backend", backend_);
    if (!acquisition_mode_.empty()) {
      add("acquisition_mode", acquisition_mode_);
    }
    array.status.push_back(status);
    diagnostic_pub_->publish(array);
  }

  std::string frame_id_;
  std::string device_id_;
  std::string config_version_;
  std::string checksum_mode_;
  std::string backend_;
  std::string acquisition_mode_;
  std::string unit_basis_{"configured_scale_requires_site_confirmation"};
  std::unique_ptr<WrenchBackend> session_;
  std::optional<geometry_msgs::msg::WrenchStamped> latest_sample_;
  rclcpp::Publisher<geometry_msgs::msg::WrenchStamped>::SharedPtr wrench_pub_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diagnostic_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::TimerBase::SharedPtr publish_timer_;
  rclcpp::TimerBase::SharedPtr diagnostic_timer_;
};
}  // namespace force_sen

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  int result = 0;
  try {
    rclcpp::spin(std::make_shared<force_sen::ForceSensorAxis6Node>());
  } catch (const std::exception & error) {
    RCLCPP_ERROR(rclcpp::get_logger("force_sensor_axis_6"), "%s", error.what());
    result = 1;
  }
  rclcpp::shutdown();
  return result;
}
