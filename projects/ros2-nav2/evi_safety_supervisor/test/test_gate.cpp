#include <gtest/gtest.h>
#include "evi_safety_supervisor/gate.hpp"
using namespace evi;

class Check : public testing::Test {
protected:
  Gate gate;
  Scan s;
  Twist v;
  void SetUp() override {
    s.angle_increment = 0.01f;
    s.range_min = 0.05f;
    s.range_max = 10;
    v.linear.x = .1;
    v.angular.z = .2;
  }
  void range(float r, double t = 0) {
    s.ranges = {r};
    gate.scan(s,t);
  }
  void stop(const char *reason, double t = 0) {
    auto d = gate.tick(t);
    EXPECT_STREQ(reason, d.state);
    EXPECT_TRUE(d.velocity == Twist{});
  }
};
TEST_F(Check, Startup) {
  stop("NO_SCAN");
  range(1);
  stop("NO_CMD");
}
TEST_F(Check, Forward) {
  range(1);
  gate.command(v,0);
  EXPECT_TRUE(gate.tick(.1).velocity == v);
}
TEST_F(Check, ScanExpiry) {
  range(1);
  gate.command(v,0);
  stop("SCAN_TIMEOUT",.30);
  gate.scan(s,1,.31);
  stop("SCAN_TIMEOUT",1);
  gate.scan(s,1,-.1);
  stop("INVALID_SCAN",1.2);
}
TEST_F(Check, CommandExpiry) {
  range(1,.4);
  gate.command(v,0);
  stop("CMD_TIMEOUT",.50);
}
TEST_F(Check, Invalid) {
  gate.command(v,0);
  s.ranges = {NAN,INFINITY,-INFINITY,.01f,11};
  gate.scan(s,0);
  stop("INVALID_SCAN");
  s.angle_increment = 0;
  range(2);
  stop("INVALID_SCAN");
}
TEST_F(Check, Sector) {
  s.angle_min = -3.14159265f;
  s.angle_increment = 3.14159265f/180;
  s.ranges.assign(360, 1);
  gate.command(v,0);
  s.ranges[149] = .1;
  gate.scan(s,0);
  EXPECT_TRUE(gate.tick(0).velocity == v);
  s.ranges[210] = .2;
  gate.scan(s,0);
  stop("OBSTACLE");
}
TEST_F(Check, StartupRequiresClearance) {
  gate.command(v,0);
  for (float r : {.35f,.38f,.50f}) {
    range(r);
    stop("OBSTACLE");
  }
  range(.51f);
  EXPECT_TRUE(gate.tick(0).velocity == v);
}
TEST_F(Check, Hysteresis) {
  range(.51f);
  gate.command(v,0);
  range(.35f);
  EXPECT_TRUE(gate.tick(0).velocity == v);
  range(.34f);
  stop("OBSTACLE");
  range(NAN);
  stop("INVALID_SCAN");
  for (float r : {.35f,.42f,.50f}) {
    range(r);
    stop("OBSTACLE");
  }
  range(.51f);
  EXPECT_TRUE(gate.tick(0).velocity == v);
}
TEST_F(Check, Unsupported) {
  range(1);
  v.linear.x = -1;
  gate.command(v,0);
  stop("REVERSE_UNSUPPORTED");
  v.linear.x = 0;
  gate.command(v,0);
  stop("SPIN_UNSUPPORTED");
  v.angular.z = NAN;
  gate.command(v,0);
  stop("INVALID_CMD");
}
TEST_F(Check, Parameters) {
  EXPECT_THROW((Gate{Config{.5,.4}}), std::invalid_argument);
  EXPECT_THROW((Gate{Config{NAN}}), std::invalid_argument);
}
TEST_F(Check, TwoScansWithinOnePeriod) {
  gate.command(v,0);
  range(.2f);
  range(.8f,.01);
  stop("OBSTACLE",.05);
  EXPECT_TRUE(gate.tick(.1).velocity == v);
}
