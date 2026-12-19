#ifndef SLAM_ROBOT_SLAM_3D__GLOBAL_LOCALIZER_HPP_
#define SLAM_ROBOT_SLAM_3D__GLOBAL_LOCALIZER_HPP_

#include <optional>
#include <vector>

#include "slam_robot_slam_3d/scan_context_index.hpp"
#include "slam_robot_slam_3d/scan_to_map_matcher.hpp"

namespace slam_robot_slam_3d
{

struct GlobalSearchParameters
{
  double minimum_overlap{0.65};
  double ambiguity_margin{0.06};
  double minimum_height{0.12};
  double inlier_distance{0.15};
  int verification_candidates{5};
};

struct GlobalSearchResult
{
  std::optional<Eigen::Isometry3d> base_pose;
  Eigen::Vector3d best{Eigen::Vector3d::Zero()};
  Eigen::Vector3d alternate{Eigen::Vector3d::Zero()};
  double best_score{0.0};
  double alternate_score{0.0};
  std::size_t proposals{0U};
  std::size_t verified{0U};
};

// Planar pose search on a 3D prior. No prediction or odometry input.
GlobalSearchResult localizeGlobally(
  const GlobalKeyframe & scan, const ScanContextIndex & index,
  const std::vector<Eigen::Isometry3d> & poses,
  const pcl::PointCloud<pcl::PointXYZI> & map, ScanToMapMatcherParameters matcher,
  const GlobalSearchParameters & parameters);

}  // namespace slam_robot_slam_3d

#endif  // SLAM_ROBOT_SLAM_3D__GLOBAL_LOCALIZER_HPP_
