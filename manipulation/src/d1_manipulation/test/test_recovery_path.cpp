#include <gtest/gtest.h>
#include <limits>
#include "d1_manipulation/recovery_path.hpp"

using d1_manipulation::sampleRecoveryLeg;
using d1_manipulation::compactRecoveryPath;

TEST(RecoveryPath, CompactsDenseSafePathWithBoundedNativeTravel)
{
  std::vector<std::vector<double>> dense;
  for (int n = 1; n <= 146; ++n) dense.push_back({n * 1.4 / 146});
  const auto path = compactRecoveryPath({0}, dense, 0.52,
    [](const auto&, const auto&) {return true;});
  EXPECT_EQ(path.size(), 3u);
  EXPECT_EQ(path.back(), dense.back());
  double previous = 0;
  for (const auto& target : path) {
    EXPECT_LE(target[0] - previous, 0.52);
    previous = target[0];
  }
}

TEST(RecoveryPath, CompactionPreservesNecessaryCollisionDetour)
{
  const std::vector<std::vector<double>> dense{{-1, 1}, {1, 1}, {1, 0}};
  const auto valid = [](const auto& from, const auto& to) {
    for (const auto& p : sampleRecoveryLeg(from, to, 0.01))
      if (std::abs(p[0]) < 0.3 && p[1] < 0.3) return false;
    return true;
  };
  const auto path = compactRecoveryPath({-1, 0}, dense, 3.0, valid);
  EXPECT_GT(path.size(), 1u);
  EXPECT_EQ(path.back(), dense.back());
  std::vector<double> from{-1, 0};
  for (const auto& to : path) {
    EXPECT_TRUE(valid(from, to));
    from = to;
  }
}

TEST(RecoveryPath, FailedValidationNeverFallsBackToUncheckedEndpoint)
{
  EXPECT_THROW(compactRecoveryPath({0}, {{1}}, 2,
    [](const auto&, const auto&) {return false;}), std::runtime_error);
  EXPECT_THROW(compactRecoveryPath({0}, {{1, 2}}, 2,
    [](const auto&, const auto&) {return true;}), std::invalid_argument);
}

TEST(RecoveryPath, BoundsEveryJointIncrementAndIncludesEndpoints)
{
  const std::vector<double> a{0.0, 0.5}, b{0.31, -0.1};
  const auto points = sampleRecoveryLeg(a, b, 0.1);
  EXPECT_EQ(points.front(), a);
  EXPECT_EQ(points.back(), b);
  for (std::size_t n = 1; n < points.size(); ++n)
    for (std::size_t j = 0; j < a.size(); ++j)
      EXPECT_LE(std::abs(points[n][j] - points[n - 1][j]), 0.100000001);
}

TEST(RecoveryPath, DetourAvoidsCollidingEndpointShortcut)
{
  const std::vector<std::vector<double>> path{{-1, 0}, {-1, 1}, {1, 1}, {1, 0}};
  const auto collision = [](const auto& p) {return std::abs(p[0]) < 0.3 && p[1] < 0.3;};
  bool shortcut_collision = false;
  for (const auto& p : sampleRecoveryLeg(path.front(), path.back(), 0.05))
    shortcut_collision |= collision(p);
  EXPECT_TRUE(shortcut_collision);
  for (std::size_t i = 1; i < path.size(); ++i)
    for (const auto& p : sampleRecoveryLeg(path[i - 1], path[i], 0.05))
      EXPECT_FALSE(collision(p));
}

TEST(RecoveryPath, RejectsMalformedAndNonFiniteInput)
{
  EXPECT_THROW(sampleRecoveryLeg({}, {}, 0.1), std::invalid_argument);
  EXPECT_THROW(sampleRecoveryLeg({0}, {0, 1}, 0.1), std::invalid_argument);
  EXPECT_THROW(sampleRecoveryLeg({0}, {1}, 0), std::invalid_argument);
  EXPECT_THROW(sampleRecoveryLeg({0}, {std::numeric_limits<double>::quiet_NaN()}, 0.1),
    std::invalid_argument);
}

TEST(RecoveryPath, RechecksMeasuredStartRatherThanIdealWaypoint)
{
  // An execution error can move the next leg into a collision even though
  // the nominal planned leg was valid; actual-start sampling must catch it.
  const auto nominal = sampleRecoveryLeg({0, 1}, {1, 1}, 0.1);
  const auto actual = sampleRecoveryLeg({0, 0.8}, {1, 1}, 0.1);
  EXPECT_DOUBLE_EQ(nominal.front()[1], 1);
  EXPECT_DOUBLE_EQ(actual.front()[1], 0.8);
}
