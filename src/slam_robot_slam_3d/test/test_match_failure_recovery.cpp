#include <stdexcept>

#include <gtest/gtest.h>

#include "slam_robot_slam_3d/match_failure_recovery.hpp"
#include "slam_robot_slam_3d/localization_state.hpp"

TEST(LocalizationState, BlocksImmediatelyAndRequiresConsecutiveMatches)
{
  using slam_robot_slam_3d::LocalizationState;
  EXPECT_THROW(LocalizationState(1, 3), std::invalid_argument);
  LocalizationState state(2, 3);
  EXPECT_FALSE(state.tracking());
  state.observe(true);
  state.observe(true);
  ASSERT_TRUE(state.tracking());
  state.observe(false);
  EXPECT_FALSE(state.tracking());
  EXPECT_FALSE(state.lost());
  state.observe(false);
  state.observe(false);
  EXPECT_TRUE(state.lost());
  EXPECT_EQ(state.failures(), 3U);
  state.observe(true);
  EXPECT_FALSE(state.tracking());
  state.observe(true);
  EXPECT_TRUE(state.tracking());
  state.reset();
  EXPECT_FALSE(state.tracking());
}

namespace slam_robot_slam_3d
{

TEST(MatchFailureRecovery, TriggersOnlyAtConsecutiveRegistrationFailureLimit)
{
  MatchFailureRecovery recovery(3U);

  EXPECT_FALSE(recovery.observe(ScanToMapStatus::kNotConverged));
  EXPECT_FALSE(recovery.observe(ScanToMapStatus::kFitnessTooHigh));
  EXPECT_TRUE(recovery.observe(ScanToMapStatus::kCorrectionTooLarge));
  EXPECT_EQ(recovery.consecutiveFailures(), 0U);
  EXPECT_EQ(recovery.reinitializationCount(), 1U);
}

TEST(MatchFailureRecovery, SuccessResetsSequenceAndInvalidInputDoesNotPolluteIt)
{
  MatchFailureRecovery recovery(2U);

  EXPECT_FALSE(recovery.observe(ScanToMapStatus::kNotConverged));
  EXPECT_FALSE(recovery.observe(ScanToMapStatus::kSuccess));
  EXPECT_FALSE(recovery.observe(ScanToMapStatus::kInvalidInput));
  EXPECT_FALSE(recovery.observe(ScanToMapStatus::kNotConverged));
  EXPECT_TRUE(recovery.observe(ScanToMapStatus::kInsufficientCorrespondences));
  EXPECT_EQ(recovery.reinitializationCount(), 1U);
}

TEST(MatchFailureRecovery, RejectsZeroLimit)
{
  EXPECT_THROW((void)MatchFailureRecovery{0U}, std::invalid_argument);
}

}  // namespace slam_robot_slam_3d
