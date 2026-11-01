#include <gtest/gtest.h>
#include "uno_nav2_hardware/protocol.hpp"
using namespace uno_nav2_hardware;
TEST(Protocol, RoundTrip) {
  EXPECT_EQ(make_command(7, -120, 255), "V,7,-120,255\n");
  Feedback f; ASSERT_TRUE(parse_feedback("E,7,123,-4,850,99123", f));
  EXPECT_EQ(f.seq, 7u); EXPECT_EQ(f.tl, 123); EXPECT_EQ(f.tr, -4); EXPECT_EQ(f.sonar_mm, 850); EXPECT_EQ(f.ms, 99123u);
  EXPECT_FALSE(parse_feedback("garbage", f));
}
TEST(Protocol, PwmMapping) {
  EXPECT_EQ(velocity_to_pwm(0.0, 15, 60), 0);
  EXPECT_EQ(velocity_to_pwm(15.0, 15, 60), 255);
  EXPECT_EQ(velocity_to_pwm(-15.0, 15, 60), -255);
  EXPECT_EQ(velocity_to_pwm(1e-2, 15, 60), 60);   // tiny command still clears dead-band
  EXPECT_EQ(velocity_to_pwm(100, 15, 60), 255);
}
TEST(Direction, KeepsOldSignWhileCoasting) {
  DirectionEstimator d(0.15, 0.25);
  d.command(1, 0.0); EXPECT_EQ(d.update(0.0, 1), 1);
  for (double t = 0.05; t < 1.0; t += 0.05) d.update(t, 1);   // spinning forward, a tick every 50 ms
  d.command(-1, 1.00);                 // reversal while spinning
  EXPECT_EQ(d.update(1.05, 1), 1);     // still coasting forward: keep +
  EXPECT_EQ(d.update(1.10, 1), 1);
  EXPECT_EQ(d.update(1.16, 1), -1);    // dead-time elapsed -> switch
}
TEST(Direction, SwitchesImmediatelyWhenStopped) {
  DirectionEstimator d(0.15, 0.25);
  d.command(1, 0.0); d.update(0.0, 1);
  d.update(0.5, 0);                    // no ticks for 0.5 s: stopped
  d.command(-1, 0.6); EXPECT_EQ(d.update(0.61, 1), -1);
}
TEST(Direction, ZeroPwmKeepsSign) {
  DirectionEstimator d; d.command(-1, 0); d.update(1.0, 0);
  EXPECT_EQ(d.sign(), -1); d.command(0, 1.1); EXPECT_EQ(d.update(1.2, 1), -1);
}
TEST(LagDirection, ShortReversalKeepsCoastingSign) {
  LagDirectionEstimator d(0.12, 60);
  d.command(200, 0.0);
  for (double t = 0.02; t < 1.0; t += 0.02) { d.command(200, t); EXPECT_EQ(d.update(t, 1), 1); }
  // 0.1 s reverse pulse at minimum PWM (turn overshoot): the wheel never actually reverses
  for (double t = 1.0; t < 1.1; t += 0.02) { d.command(-80, t); EXPECT_EQ(d.update(t, 1), 1); }
}
TEST(LagDirection, SustainedReversalSwitches) {
  LagDirectionEstimator d(0.12, 60);
  for (double t = 0.0; t < 1.0; t += 0.02) { d.command(200, t); d.update(t, 1); }
  int s = 1; for (double t = 1.0; t < 1.6; t += 0.02) { d.command(-200, t); s = d.update(t, 1); }
  EXPECT_EQ(s, -1);
}
TEST(LagDirection, DeadbandHoldsLastSign) {
  LagDirectionEstimator d(0.12, 60);
  for (double t = 0.0; t < 1.0; t += 0.02) { d.command(-200, t); d.update(t, 1); }
  for (double t = 1.0; t < 3.0; t += 0.02) { d.command(0, t); d.update(t, 0); }
  EXPECT_EQ(d.sign(), -1);
}
