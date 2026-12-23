#include <chrono>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/float32.hpp>
#include "evi_safety_supervisor/gate.hpp"

using namespace std::chrono_literals;
using namespace evi;
using State = std_msgs::msg::String;

class Supervisor final : public rclcpp::Node {
  static double seconds() {
    return std::chrono::duration<double>(
      std::chrono::steady_clock::now().time_since_epoch()).count();
  }
  double param(const char *name, double value) {
    rcl_interfaces::msg::ParameterDescriptor d;
    d.read_only = true;
    return declare_parameter<double>(name, value, d);
  }
  Gate gate;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr front;
  rclcpp::Publisher<Twist>::SharedPtr output;
  rclcpp::Publisher<State>::SharedPtr state;
  rclcpp::Subscription<Scan>::SharedPtr scans;
  rclcpp::Subscription<Twist>::SharedPtr commands;
  rclcpp::TimerBase::SharedPtr timer;

public:
  Supervisor() : Node("evi_safety_supervisor"), gate(Config{
    param("stop_distance_m", 0.35), param("resume_distance_m", 0.50),
    param("scan_timeout_sec", 0.30), param("command_timeout_sec", 0.50),
    param("front_half_angle_deg", 30.0)}) {
    output = create_publisher<Twist>("cmd_vel", 1);
    state = create_publisher<State>("evi/safety_state", 1);
    front = create_publisher<std_msgs::msg::Float32>("evi/front_distance_m", 1);
    scans = create_subscription<Scan>("scan", rclcpp::SensorDataQoS().keep_last(1),
      [this](Scan::ConstSharedPtr s) {
        const auto &stamp = s->header.stamp;
        double age = -1;
        if (stamp.sec >= 0 && stamp.nanosec < 1000000000u &&
            (stamp.sec != 0 || stamp.nanosec != 0)) {
          age = (now() - rclcpp::Time(stamp, get_clock()->get_clock_type())).seconds();
        }
        gate.scan(*s, seconds(), age);
      });
    commands = create_subscription<Twist>("cmd_vel_raw", 1,
      [this](Twist::ConstSharedPtr v) { gate.command(*v, seconds()); });
    if (std::string(commands->get_topic_name()) == output->get_topic_name())
      throw std::invalid_argument("Velocity feedback loop");
    timer = create_wall_timer(50ms, [this]() {
      const double t = seconds();
      const auto d = gate.tick(t);
      output->publish(d.velocity);
      State msg;
      msg.data = d.state;
      state->publish(msg);
      std_msgs::msg::Float32 range;
      range.data = gate.front_distance(t);
      front->publish(range);
    });
  }
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<Supervisor>());
  } catch (const std::exception &e) {
    RCLCPP_ERROR(rclcpp::get_logger("supervisor"), "%s", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
