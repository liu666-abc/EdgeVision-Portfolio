#pragma once
#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <geometry_msgs/msg/twist.hpp>

namespace evi {
using Scan = sensor_msgs::msg::LaserScan;
using Twist = geometry_msgs::msg::Twist;

struct Config {
  double stop = 0.35, resume = 0.50, scan_timeout = 0.30, cmd_timeout = 0.50;
  double half_deg = 30.0;
};

struct Decision {
  Twist velocity;
  const char *state;
};

class Gate {
  Config c;
  bool seen = false, commanded = false, valid = false, blocked = true;  // Require clearance after startup or restart.
  bool stop_pending = false;
  float nearest = std::numeric_limits<float>::quiet_NaN();
  double scan_time = 0, cmd_time = 0;
  Twist cmd{};

  static bool fresh(double age, double limit) {
    return age >= 0 && age < limit;
  }

public:
  explicit Gate(Config cfg = {}) : c(cfg) {
    for (double x : {c.stop, c.resume, c.scan_timeout, c.cmd_timeout, c.half_deg})
      if (!std::isfinite(x) || x <= 0) throw std::invalid_argument("Expected finite positive parameters");
    if (c.stop >= c.resume || c.half_deg > 90)
      throw std::invalid_argument("Require stop < resume and sector half angle <= 90");
  }

  // Times are monotonic seconds. Include sensor age at reception.
  void scan(const Scan &s, double now, double age = 0) {
    seen = true;
    valid = false;
    scan_time = now - age;
    if (!fresh(age, c.scan_timeout) || !std::isfinite(s.angle_min) ||
        !std::isfinite(s.angle_increment) || s.angle_increment == 0 ||
        !std::isfinite(s.range_min) || !std::isfinite(s.range_max) ||
        s.range_min < 0 || s.range_max <= s.range_min) return;
    constexpr double pi = 3.141592653589793;
    nearest = std::numeric_limits<float>::infinity();
    for (size_t i = 0; i < s.ranges.size(); ++i) {
      double a = s.angle_min + double(i) * s.angle_increment;
      if (std::abs(std::remainder(a, 2*pi)) > c.half_deg*pi/180 + 1e-6) continue;
      float r = s.ranges[i];
      if (std::isfinite(r) && r > 0 && r >= s.range_min && r <= s.range_max)
        nearest = std::min(nearest, r);
    }
    valid = std::isfinite(nearest);
    if (!valid) return;  // Loss of data must never reset the obstacle latch.
    if (nearest < static_cast<float>(c.stop)) blocked = stop_pending = true;
    else if (nearest > static_cast<float>(c.resume)) blocked = false;
  }

  float front_distance(double now) const {
    return valid && fresh(now - scan_time, c.scan_timeout)
      ? nearest : std::numeric_limits<float>::quiet_NaN();
  }

  void command(const Twist &v, double now) {
    cmd = v;
    commanded = true;
    cmd_time = now;
  }

  Decision tick(double now) {
    // A near scan followed by an open scan within one period still gets a stop.
    const bool must_stop = blocked || stop_pending;
    stop_pending = false;
    if (!seen) return {Twist{}, "NO_SCAN"};
    if (!fresh(now - scan_time, c.scan_timeout)) return {Twist{}, "SCAN_TIMEOUT"};
    if (!valid) return {Twist{}, "INVALID_SCAN"};
    if (must_stop) return {Twist{}, "OBSTACLE"};
    if (!commanded) return {Twist{}, "NO_CMD"};
    if (!fresh(now - cmd_time, c.cmd_timeout)) return {Twist{}, "CMD_TIMEOUT"};
    if (!std::isfinite(cmd.linear.x) || !std::isfinite(cmd.angular.z) ||
        cmd.linear.y != 0 || cmd.linear.z != 0 || cmd.angular.x != 0 || cmd.angular.y != 0)
      return {Twist{}, "INVALID_CMD"};
    if (cmd.linear.x < 0) return {Twist{}, "REVERSE_UNSUPPORTED"};
    if (cmd.linear.x == 0 && cmd.angular.z != 0) return {Twist{}, "SPIN_UNSUPPORTED"};
    return {cmd, "CLEAR"};
  }
};
}  // namespace evi
