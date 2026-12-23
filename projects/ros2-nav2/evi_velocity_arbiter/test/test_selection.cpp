#include <gtest/gtest.h>
#include "evi_velocity_arbiter/selection.hpp"
using namespace evi;

class TestMux : public testing::Test {
protected:
  Selection s;
  Velocity v;
  Source nav = Source::nav, manual = Source::manual;
  void SetUp() override { v.linear.x = .1; v.angular.z = .2; }
  void zero(TimeNs t, const char *why) {
    EXPECT_TRUE(s.tick(t) == Velocity{});
    EXPECT_STREQ(s.state(), why);
  }
};
TEST_F(TestMux, StartupAndOldInput) {
  s.receive(nav,v,0);
  zero(1,"DISARMED");
  ASSERT_TRUE(s.select(nav,2));
  zero(3,"WAIT_NAV");
  s.receive(nav,v,4);
  EXPECT_TRUE(s.tick(5) == v);
}
TEST_F(TestMux, ManualPriority) {
  s.select(nav,0);
  s.receive(nav,v,1);
  ASSERT_TRUE(s.select(manual,2));
  s.receive(nav,v,3);
  zero(4,"WAIT_MANUAL");
  s.receive(manual,v,5);
  EXPECT_FALSE(s.select(nav,6));
  EXPECT_TRUE(s.tick(7) == v);
}
TEST_F(TestMux, NoFallback) {
  s.select(manual,0);
  s.receive(manual,v,1);
  s.receive(manual,Velocity{},2);
  s.receive(nav,v,3);
  s.receive(manual,v,4);
  zero(5,"RELEASED");
}
TEST_F(TestMux, NavigationZeroIsPause) {
  s.select(nav,0);
  s.receive(nav,Velocity{},1);
  zero(2,"NAV");
  s.receive(nav,v,3);
  EXPECT_TRUE(s.tick(4) == v);
}
TEST_F(TestMux, TimeoutBeforeCallback) {
  s.select(manual,0);
  s.receive(manual,v,0);
  EXPECT_TRUE(s.tick(349999999) == v);
  s.receive(manual,v,350000000);
  zero(350000001,"MANUAL_TIMEOUT");
}
TEST_F(TestMux, RepeatedEnableCannotRefresh) {
  s.select(nav,0);
  EXPECT_FALSE(s.select(nav,499999999));
  zero(500000000,"NAV_TIMEOUT");
}
TEST_F(TestMux, StopAndRearm) {
  s.select(nav,0);
  s.receive(nav,v,1);
  s.stop();
  s.receive(nav,v,2);
  zero(3,"STOPPED");
  s.select(nav,4);
  zero(5,"WAIT_NAV");
}
TEST_F(TestMux, RejectInvalid) {
  s.select(nav,0);
  v.angular.z = NAN;
  s.receive(nav,v,1);
  zero(2,"INVALID_CMD");
  s.select(nav,3);
  v.angular.z = .2;
  v.linear.x = -.1;
  s.receive(nav,v,4);
  zero(5,"INVALID_CMD");
}
TEST_F(TestMux, BackwardsTime) {
  s.select(nav,20);
  s.receive(nav,v,21);
  zero(15,"NAV_TIMEOUT");
}
