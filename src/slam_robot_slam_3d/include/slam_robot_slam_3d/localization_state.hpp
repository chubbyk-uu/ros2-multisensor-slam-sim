#ifndef SLAM_ROBOT_SLAM_3D__LOCALIZATION_STATE_HPP_
#define SLAM_ROBOT_SLAM_3D__LOCALIZATION_STATE_HPP_

#include <cstddef>
#include <stdexcept>

namespace slam_robot_slam_3d
{

// Tracking a read-only map must never reseed it from dead reckoning.
// The first rejected observation blocks motion; the loss threshold
// distinguishes a transient mismatch from a required global search.
class LocalizationState
{
public:
  LocalizationState(int confirmations, int failure_limit)
  : confirmations_(confirmations), failure_limit_(failure_limit)
  {
    if (confirmations < 2 || failure_limit < 1) {
      throw std::invalid_argument("invalid localization confirmation or loss limit");
    }
  }

  void reset()
  {
    successes_ = failures_ = 0U;
  }

  void observe(bool accepted)
  {
    if (accepted) {
      failures_ = 0U;
      if (successes_ < confirmations_) {
        ++successes_;
      }
    } else {
      successes_ = 0U;
      ++failures_;
    }
  }

  bool tracking() const {return successes_ >= confirmations_;}
  bool lost() const {return failures_ >= failure_limit_;}
  std::size_t failures() const {return failures_;}
  const char * label() const
  {
    return tracking() ? "tracking" : lost() ? "lost" : "verifying";
  }

private:
  std::size_t confirmations_;
  std::size_t failure_limit_;
  std::size_t successes_{0U};
  std::size_t failures_{0U};
};

}  // namespace slam_robot_slam_3d

#endif  // SLAM_ROBOT_SLAM_3D__LOCALIZATION_STATE_HPP_
