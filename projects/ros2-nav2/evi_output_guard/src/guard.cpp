#include <chrono>
#include <memory>
#include <string>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>
#include "evi_output_guard/guard.hpp"

using namespace evi;
using Trigger = std_srvs::srv::Trigger;
using State = std_msgs::msg::String;

class OutputGuard final : public rclcpp::Node {
  Guard guard;
  rclcpp::Publisher<Twist>::SharedPtr output;
  rclcpp::Publisher<State>::SharedPtr status;
  rclcpp::Subscription<Twist>::SharedPtr input;
  rclcpp::Service<Trigger>::SharedPtr arm, stop;
  rclcpp::TimerBase::SharedPtr timer;

  static Ns now_ns() {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::steady_clock::now().time_since_epoch()).count();
  }
  template<typename T>
  T param(const char *key, T value) {
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.read_only = true;
    return declare_parameter<T>(key, value, descriptor);
  }
  void emit() {
    output->publish(guard.tick(now_ns()));
    State msg;
    msg.data = guard.state();
    status->publish(msg);
  }

public:
  OutputGuard() : Node("evi_output_guard") {
    const auto timeout = param<Ns>("timeout_ms", 150);
    const auto period = param<Ns>("period_ms", 20);
    if (period < 1 || period >= timeout || timeout > 1000)
      throw std::invalid_argument("Require 1 <= period_ms < timeout_ms <= 1000");
    guard = Guard({timeout*1000000, param("max_linear", .12), param("max_angular", .45)});
    output = create_publisher<Twist>("guard_output", 1);
    status = create_publisher<State>("guard_state", 1);
    input = create_subscription<Twist>("guarded", 1, [this](Twist::ConstSharedPtr v) {
      guard.receive(*v, now_ns());
      if (guard.tick(now_ns()) == Twist{}) emit();
    });
    if (std::string(input->get_topic_name()) == output->get_topic_name())
      throw std::invalid_argument("Output feedback loop");
    arm = create_service<Trigger>("arm", [this](std::shared_ptr<Trigger::Request>,
        std::shared_ptr<Trigger::Response> res) {
      res->success = guard.arm(now_ns());
      emit();
      res->message = guard.state();
    });
    stop = create_service<Trigger>("disarm", [this](std::shared_ptr<Trigger::Request>,
        std::shared_ptr<Trigger::Response> res) {
      guard.stop();
      emit();
      res->success = true;
      res->message = guard.state();
    });
    timer = create_wall_timer(std::chrono::milliseconds(period), [this]() { emit(); });
  }
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<OutputGuard>());
  } catch (const std::exception &e) {
    RCLCPP_ERROR(rclcpp::get_logger("output_guard"), "%s", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
