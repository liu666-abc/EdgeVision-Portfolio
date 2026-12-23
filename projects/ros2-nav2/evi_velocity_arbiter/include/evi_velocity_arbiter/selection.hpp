#pragma once
#include <cmath>
#include <cstdint>
#include <geometry_msgs/msg/twist.hpp>

namespace evi {
using Velocity = geometry_msgs::msg::Twist;
using TimeNs = std::int64_t;
enum class Source { idle, nav, manual };

class Selection {
  Source active = Source::idle;
  Velocity cmd{};
  const char *reason = "DISARMED";
  TimeNs last = 0;
  bool waiting = true;

  void expire(TimeNs now) {
    if (active == Source::idle) return;
    const TimeNs limit = active == Source::manual ? 350000000 : 500000000;
    if (now < last || now - last >= limit)
      stop(active == Source::manual ? "MANUAL_TIMEOUT" : "NAV_TIMEOUT");
  }

  static bool supported(const Velocity &v) {
    return std::isfinite(v.linear.x) && std::isfinite(v.angular.z) &&
      v.linear.x >= 0 && v.linear.y == 0 && v.linear.z == 0 &&
      v.angular.x == 0 && v.angular.y == 0 &&
      (v.linear.x > 0 || v.angular.z == 0);
  }

public:
  const char *state() const { return reason; }

  void stop(const char *why = "STOPPED") {
    active = Source::idle;
    cmd = Velocity{};
    waiting = true;
    reason = why;
  }

  bool select(Source target, TimeNs now) {
    expire(now);
    if (target == Source::idle || target == active ||
        (target == Source::nav && active == Source::manual)) return false;
    stop(target == Source::nav ? "WAIT_NAV" : "WAIT_MANUAL");
    active = target;
    last = now;
    return true;
  }

  void receive(Source from, const Velocity &v, TimeNs now) {
    expire(now);  // A late command cannot refresh an already expired selection.
    if (from != active || active == Source::idle) return;
    if (!supported(v)) return stop("INVALID_CMD");
    if (active == Source::manual && v.linear.x == 0) return stop("RELEASED");
    cmd = v;
    waiting = false;
    last = now;
    reason = active == Source::manual ? "MANUAL" : "NAV";
  }

  Velocity tick(TimeNs now) {
    expire(now);
    return waiting ? Velocity{} : cmd;
  }
};
}  // namespace evi
