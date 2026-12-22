// Copyright (c) Amphibious Robotics.

#include <asr_sdm_planning_manager/trajectory_clock.hpp>

#include <gtest/gtest.h>

#include <cmath>

using amphix::decideSpeed;
using amphix::SpeedCommandState;
using amphix::SpeedDecision;
using amphix::TrajectoryClock;
using Mode = SpeedCommandState::Mode;
using Type = SpeedDecision::Type;

namespace
{

constexpr double kDt = 0.01;
constexpr double kTimeout = 1.0;

SpeedCommandState command(Mode mode, double speed = 0.0)
{
  SpeedCommandState s;
  s.received = true;
  s.mode = mode;
  s.target_speed = speed;
  s.path_matches = true;
  return s;
}

double seconds(const TrajectoryClock & clock) { return 1.0e-9 * clock.nanoseconds(); }

void run(TrajectoryClock & clock, const SpeedDecision & d, double ref_speed, double duration)
{
  for (int i = 0; i < std::lround(duration / kDt); ++i) clock.advance(d, ref_speed, kDt);
}

bool stops(const SpeedDecision & d) { return d.type == Type::Limit && d.speed == 0.0; }

}  // namespace

TEST(DecideSpeed, StopsWithoutAFreshCommand)
{
  EXPECT_TRUE(stops(decideSpeed(SpeedCommandState{}, kTimeout)));
  auto s = command(Mode::Search, 0.3);
  EXPECT_DOUBLE_EQ(decideSpeed(s, kTimeout).speed, 0.3);
  s.age = 1.1;
  EXPECT_TRUE(stops(decideSpeed(s, kTimeout)));
  s.age = std::nan("");
  EXPECT_TRUE(stops(decideSpeed(s, kTimeout)));
}

TEST(DecideSpeed, RejectsAnInvalidSpeed)
{
  EXPECT_TRUE(stops(decideSpeed(command(Mode::Search, std::nan("")), kTimeout)));
  EXPECT_TRUE(stops(decideSpeed(command(Mode::Search, -0.2), kTimeout)));
}

TEST(DecideSpeed, Modes)
{
  EXPECT_EQ(decideSpeed(command(Mode::EmergencyStop), kTimeout).type, Type::HardStop);
  EXPECT_EQ(decideSpeed(command(Mode::Goal), kTimeout).type, Type::Unscaled);
  EXPECT_TRUE(stops(decideSpeed(command(Mode::Stop, 0.4), kTimeout)));
}

TEST(DecideSpeed, CommandAboutThePreviousPath)
{
  auto s = command(Mode::Search, 0.3);
  s.path_matches = false;
  s.mismatch_age = 0.5;
  EXPECT_DOUBLE_EQ(decideSpeed(s, kTimeout).speed, 0.3);
  s.mismatch_age = 1.5;
  EXPECT_TRUE(stops(decideSpeed(s, kTimeout)));

  // The previous goal was reached, not the new one.
  s = command(Mode::Goal);
  s.path_matches = false;
  EXPECT_TRUE(stops(decideSpeed(s, kTimeout)));

  // An agent in the way is there whatever the path.
  s = command(Mode::EmergencyStop);
  s.path_matches = false;
  s.mismatch_age = 5.0;
  EXPECT_EQ(decideSpeed(s, kTimeout).type, Type::HardStop);
}

TEST(TrajectoryClock, UnscaledFollowsWallTimeOnceUpToSpeed)
{
  TrajectoryClock clock;
  run(clock, {Type::Unscaled, 0.0}, 0.4, 3.0);
  ASSERT_DOUBLE_EQ(clock.rate(), 1.0);
  const double before = seconds(clock);
  run(clock, {Type::Unscaled, 0.0}, 0.4, 2.0);
  EXPECT_NEAR(seconds(clock) - before, 2.0, 1e-6);
}

TEST(TrajectoryClock, LimitScalesTheSpeedButNeverAboveTheTrajectory)
{
  TrajectoryClock clock;
  run(clock, {Type::Limit, 0.1}, 0.4, 3.0);
  EXPECT_NEAR(clock.rate(), 0.25, 1e-9);
  run(clock, {Type::Limit, 0.8}, 0.4, 3.0);
  EXPECT_DOUBLE_EQ(clock.rate(), 1.0);
}

TEST(TrajectoryClock, BrakesAndSpeedsUpWithinTheAccelerationLimits)
{
  TrajectoryClock::Params p;
  TrajectoryClock clock(p);
  const double v = 0.4;
  double last = 0.0;
  double travelled = 0.0;
  for (int i = 0; i < 300; ++i) {
    clock.advance({Type::Limit, 0.4}, v, kDt);
    EXPECT_LE((clock.rate() - last) * v / kDt, p.acceleration + 1e-9);
    EXPECT_NEAR(clock.rateDot(), (clock.rate() - last) / kDt, 1e-9);
    last = clock.rate();
  }
  ASSERT_DOUBLE_EQ(last, 1.0);
  const double start = seconds(clock);
  for (int i = 0; i < 300; ++i) {
    clock.advance({Type::Limit, 0.0}, v, kDt);
    EXPECT_GE((clock.rate() - last) * v / kDt, -p.deceleration - 1e-9);
    last = clock.rate();
  }
  travelled = v * (seconds(clock) - start);
  EXPECT_DOUBLE_EQ(last, 0.0);
  EXPECT_NEAR(travelled, v * v / (2.0 * p.deceleration), 1e-3);
}

TEST(TrajectoryClock, StoppedClockDoesNotMove)
{
  TrajectoryClock clock;
  clock.setTime(1'700'000'000'123'456'789);
  run(clock, {Type::Limit, 0.0}, 0.4, 5.0);
  EXPECT_EQ(clock.nanoseconds(), 1'700'000'000'123'456'789);
}

TEST(TrajectoryClock, StartsWhereTheTrajectoryIsAtRest)
{
  TrajectoryClock clock;
  run(clock, {Type::Limit, 0.1}, 0.0, 2.0);
  EXPECT_DOUBLE_EQ(clock.rate(), 1.0);
}

TEST(TrajectoryClock, HardStopHoldsUntilAskedToMove)
{
  TrajectoryClock clock;
  run(clock, {Type::Unscaled, 0.0}, 0.4, 3.0);
  const auto at_stop = clock.nanoseconds();
  clock.advance({Type::HardStop, 0.0}, 0.4, kDt);
  EXPECT_DOUBLE_EQ(clock.rate(), 0.0);
  EXPECT_TRUE(clock.held());
  // Stopped, the robot is no longer "in collision": the search runs again and
  // keeps it at zero speed. That is no reason to let go.
  run(clock, {Type::Limit, 0.0}, 0.4, 1.0);
  EXPECT_TRUE(clock.held());
  EXPECT_EQ(clock.nanoseconds(), at_stop);
  clock.advance({Type::Limit, 0.1}, 0.4, kDt);
  EXPECT_FALSE(clock.held());
  EXPECT_GT(clock.nanoseconds(), at_stop);
}

TEST(TrajectoryClock, KeepsTheSpeedAcrossTrajectories)
{
  TrajectoryClock clock;
  run(clock, {Type::Limit, 0.2}, 0.4, 3.0);
  ASSERT_NEAR(clock.rate(), 0.5, 1e-9);
  const auto t = clock.nanoseconds();
  clock.changeTrajectory(0.4, 0.2);  // half as fast itself
  EXPECT_NEAR(clock.rate(), 1.0, 1e-9);
  clock.changeTrajectory(0.2, 0.4);
  EXPECT_NEAR(clock.rate(), 0.5, 1e-9);
  // Never faster than the trajectory, and nothing to scale one at rest by.
  clock.changeTrajectory(0.4, 0.1);
  EXPECT_DOUBLE_EQ(clock.rate(), 1.0);
  clock.changeTrajectory(0.4, 0.0);
  EXPECT_DOUBLE_EQ(clock.rate(), 1.0);
  EXPECT_EQ(clock.nanoseconds(), t);
}

TEST(TrajectoryClock, IgnoresTimeGoingBackwards)
{
  TrajectoryClock clock;
  run(clock, {Type::Unscaled, 0.0}, 0.4, 3.0);
  const auto t = clock.nanoseconds();
  clock.advance({Type::Unscaled, 0.0}, 0.4, -5.0);
  EXPECT_EQ(clock.nanoseconds(), t);
  EXPECT_DOUBLE_EQ(clock.rateDot(), 0.0);
}
