#include <limits>
#include <gtest/gtest.h>
#include "evi_output_guard/guard.hpp"

using namespace evi;
static Twist move() {
  Twist v;
  v.linear.x = .08;
  v.angular.z = -.1;
  return v;
}
static Guard ready() {
  Guard g;
  g.receive(Twist{}, 0);
  EXPECT_TRUE(g.arm(0));
  g.receive(move(), 1);
  return g;
}
TEST(Guard, BootLocked) {
  Guard g;
  EXPECT_FALSE(g.arm(0));
  g.receive(move(), 1);
  EXPECT_FALSE(g.arm(2));
  EXPECT_EQ(g.tick(2), Twist{});
}
TEST(Guard, FreshZeroOnly) {
  Guard g;
  g.receive(Twist{}, 0);
  EXPECT_FALSE(g.arm(150000000));
  g.receive(Twist{}, 150000001);
  EXPECT_TRUE(g.arm(150000002));
}
TEST(Guard, ExactTimeout) {
  auto g = ready();
  EXPECT_EQ(g.tick(150000000), move());
  EXPECT_EQ(g.tick(150000001), Twist{});
  EXPECT_STREQ(g.state(), "LOST");
}
TEST(Guard, LateCommandBetweenTicks) {
  auto g = ready();
  g.receive(move(), 150000002);
  EXPECT_EQ(g.tick(150000003), Twist{});
  EXPECT_STREQ(g.state(), "LOST");
  EXPECT_FALSE(g.arm(150000004));
}
TEST(Guard, ExplicitRecovery) {
  auto g = ready();
  g.tick(160000000);
  g.receive(Twist{}, 170000000);
  g.receive(move(), 180000000);
  EXPECT_EQ(g.tick(190000000), Twist{});
  g.receive(Twist{}, 200000000);
  EXPECT_TRUE(g.arm(200000001));
  g.receive(move(), 200000002);
  EXPECT_EQ(g.tick(200000003), move());
}
TEST(Guard, StopClearsCachedZero) {
  auto g = ready();
  g.receive(Twist{}, 2);
  g.stop();
  EXPECT_FALSE(g.arm(3));
  EXPECT_EQ(g.tick(4), Twist{});
}
TEST(Guard, RejectUnsupported) {
  for (int i = 0; i < 7; ++i) {
    auto g = ready();
    auto v = move();
    switch (i) {
      case 0: v.linear.x = -.01; break;
      case 1: v.linear.x = 0; break;
      case 2: v.linear.x = .121; break;
      case 3: v.angular.z = .451; break;
      case 4: v.linear.y = .01; break;
      case 5: v.angular.z = std::numeric_limits<double>::infinity(); break;
      case 6: v.linear.x = std::numeric_limits<double>::quiet_NaN(); break;
    }
    g.receive(v, 2);
    EXPECT_STREQ(g.state(), "INVALID");
    EXPECT_EQ(g.tick(3), Twist{});
    EXPECT_FALSE(g.arm(4));
  }
}
TEST(Guard, CustomLimits) {
  Guard g({100, .05, .1});
  g.receive(Twist{}, 0);
  EXPECT_TRUE(g.arm(1));
  g.receive(move(), 2);
  EXPECT_STREQ(g.state(), "INVALID");
  EXPECT_THROW(Guard({0, .05, .1}), std::invalid_argument);
  EXPECT_THROW(Guard({100, .15, .1}), std::invalid_argument);
}
