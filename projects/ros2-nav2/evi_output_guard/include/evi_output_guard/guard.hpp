#pragma once
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <geometry_msgs/msg/twist.hpp>

namespace evi {
using Twist = geometry_msgs::msg::Twist;
using Ns = std::int64_t;

struct Limits {
  Ns timeout = 150000000;
  double linear = 0.12;
  double angular = 0.45;
};

class Guard {
  Limits limits;
  bool seen = false;
  bool armed = false;
  Ns last = 0;
  Twist cmd;
  const char *reason = "LOCKED";

  bool fresh(Ns now) const {
    return seen && now >= last && now - last < limits.timeout;
  }
  void lock(const char *why) {
    armed = false;
    seen = false;
    cmd = Twist{};
    reason = why;
  }
  void expire(Ns now) {
    if (armed && !fresh(now)) lock("LOST");
  }

public:
  explicit Guard(Limits l = {}) : limits(l) {
    if (l.timeout <= 0 || !(l.linear > 0 && l.linear <= .12) ||
        !(l.angular > 0 && l.angular <= .45))
      throw std::invalid_argument("Invalid guard limits");
  }
  const char *state() const { return reason; }
  void stop() { lock("LOCKED"); }

  void receive(const Twist &v, Ns now) {
    expire(now);  // A late callback must not hide a timeout between ticks.
    if (!(v.linear.y == 0 && v.linear.z == 0 && v.angular.x == 0 &&
          v.angular.y == 0 && v.linear.x >= 0 && v.linear.x <= limits.linear &&
          std::abs(v.angular.z) <= limits.angular &&
          (v.linear.x > 0 || v.angular.z == 0))) {
      lock("INVALID");
      return;
    }
    cmd = v;
    last = now;
    seen = true;
  }
  bool arm(Ns now) {
    expire(now);
    if (armed || !fresh(now) || cmd != Twist{}) return false;
    armed = true;
    reason = "ARMED";
    return true;
  }
  Twist tick(Ns now) {
    expire(now);
    return armed ? cmd : Twist{};
  }
};
}  // namespace evi
