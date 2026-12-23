#include <chrono>
#include <memory>
#include <string>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>
#include "evi_velocity_arbiter/selection.hpp"

using namespace evi;
using namespace std::chrono_literals;
using Trigger = std_srvs::srv::Trigger;
using State = std_msgs::msg::String;

class Arbiter final : public rclcpp::Node {
  Selection selection;
  rclcpp::Publisher<Velocity>::SharedPtr out;
  rclcpp::Publisher<State>::SharedPtr state;
  rclcpp::Subscription<Velocity>::SharedPtr nav, manual;
  rclcpp::Service<Trigger>::SharedPtr enable_nav, enable_manual, halt;
  rclcpp::TimerBase::SharedPtr timer;

  static TimeNs ns() {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::steady_clock::now().time_since_epoch()).count();
  }

  void emit() {
    out->publish(selection.tick(ns()));
    State s;
    s.data = selection.state();
    state->publish(s);
  }

  rclcpp::Subscription<Velocity>::SharedPtr input(const char *topic, Source source) {
    return create_subscription<Velocity>(topic, 1, [this, source](Velocity::ConstSharedPtr v) {
      const std::string before = selection.state();
      selection.receive(source, *v, ns());
      if (before != selection.state()) emit();
    });
  }

  rclcpp::Service<Trigger>::SharedPtr control(const char *name, Source target) {
    return create_service<Trigger>(name, [this, target](
      const std::shared_ptr<Trigger::Request>, std::shared_ptr<Trigger::Response> reply) {
        if (target == Source::idle) {
          selection.stop();
          reply->success = true;
        } else {
          reply->success = selection.select(target, ns());
        }
        emit();
        reply->message = selection.state();
      });
  }

public:
  Arbiter() : Node("evi_velocity_arbiter") {
    out = create_publisher<Velocity>("cmd_vel_raw", 1);
    state = create_publisher<State>("evi/control_state", 1);
    nav = input("cmd_vel_nav", Source::nav);
    manual = input("cmd_vel_manual", Source::manual);
    std::string a = nav->get_topic_name(), b = manual->get_topic_name();
    if (a == b || a == out->get_topic_name() || b == out->get_topic_name())
      throw std::invalid_argument("Velocity topics must be distinct");
    enable_nav = control("evi/enable_nav", Source::nav);
    enable_manual = control("evi/enable_manual", Source::manual);
    halt = control("evi/stop", Source::idle);
    timer = create_wall_timer(50ms, [this] { emit(); });
  }
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<Arbiter>());
  } catch (const std::exception &e) {
    RCLCPP_ERROR(rclcpp::get_logger("arbiter"), "%s", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
