#include "slam_robot_slam_3d/global_localizer.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>

#include <pcl/search/kdtree.h>

namespace slam_robot_slam_3d
{
namespace
{

using Cloud = pcl::PointCloud<pcl::PointXYZI>;
using Points = std::vector<Eigen::Vector2d>;
constexpr double kPi = 3.141592653589793;
constexpr double kCell = 0.10;

struct Candidate
{
  double x;
  double y;
  double yaw;
  double score{0.0};

  Eigen::Isometry3d pose() const
  {
    Eigen::Isometry3d result = Eigen::Isometry3d::Identity();
    result.translation() = Eigen::Vector3d(x, y, 0);
    result.linear() = Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    return result;
  }
};

bool sameBasin(const Candidate & a, const Candidate & b)
{
  return std::hypot(a.x - b.x, a.y - b.y) < 0.45 &&
         std::abs(std::remainder(a.yaw - b.yaw, 2 * kPi)) < 0.15;
}

void retain(std::vector<Candidate> & list, Candidate candidate, std::size_t limit)
{
  if (list.size() == limit && candidate.score <= list.back().score) {
    return;
  }
  const auto nearby = std::find_if(
    list.begin(), list.end(), [&](const auto & other) {return sameBasin(other, candidate);});
  if (nearby != list.end()) {
    if (candidate.score <= nearby->score) {
      return;
    }
    list.erase(nearby);
  }
  list.insert(std::lower_bound(
      list.begin(), list.end(), candidate,
      [](const auto & a, const auto & b) {return a.score > b.score;}), candidate);
  if (list.size() > limit) {
    list.pop_back();
  }
}

// A likelihood field supplies proposals between historical viewpoints.
// Coarse search uses padded rows so all rotated offsets can be looked up
// without clipping or wrapping. Outside the map contributes zero.
class Field
{
public:
  Field(const Cloud & map, double min_height, double range)
  {
    Eigen::Vector2d lower = Eigen::Vector2d::Constant(1e9);
    Eigen::Vector2d upper = -lower;
    for (const auto & p : map) {
      const Eigen::Vector2d xy(p.x, p.y);
      lower = lower.cwiseMin(xy);
      upper = upper.cwiseMax(xy);
    }
    const Eigen::Vector2d extent = (upper - lower).array() + 2 * range + 2;
    if (!extent.allFinite() || extent.minCoeff() <= 0 || extent.maxCoeff() > 400) {
      throw std::invalid_argument("global search field exceeds bounded workspace");
    }
    padding = static_cast<int>(std::ceil(range / kCell)) + 5;
    origin = lower.array() - padding * kCell;
    width = static_cast<int>(std::ceil(extent.x() / kCell)) + 2;
    height = static_cast<int>(std::ceil(extent.y() / kCell)) + 2;
    grid.resize(width * height);
    for (const auto & p : map) {
      if (p.z < min_height) {
        continue;
      }
      const int center = cell(p.x, p.y);
      for (int dy = -4; dy <= 4; ++dy) {
        for (int dx = -4; dx <= 4; ++dx) {
          auto & value = grid[center + dy * width + dx];
          value = std::max(value, static_cast<float>(std::exp(-0.22 * (dx * dx + dy * dy))));
        }
      }
    }
  }

  int cell(double x, double y) const
  {
    return static_cast<int>(std::round((y - origin.y()) / kCell)) * width +
           static_cast<int>(std::round((x - origin.x()) / kCell));
  }

  std::vector<int> offsets(const Points & points, double yaw) const
  {
    std::vector<int> result;
    const Eigen::Rotation2Dd rotation(yaw);
    for (const auto & p : points) {
      const Eigen::Vector2d xy = rotation * p / kCell;
      result.push_back(
        static_cast<int>(std::round(xy.x())) + width * static_cast<int>(std::round(xy.y())));
    }
    return result;
  }

  double score(int center, const std::vector<int> & offsets) const
  {
    double sum = 0;
    for (const int offset : offsets) {
      sum += grid[center + offset];
    }
    return sum / offsets.size();
  }

  Eigen::Vector2d origin;
  int width;
  int height;
  int padding;
  std::vector<float> grid;
};

Points downsample(const Points & points, std::size_t count)
{
  Points output;
  const auto n = std::min(points.size(), count);
  for (std::size_t i = 0; i < n; ++i) {
    output.push_back(points[i * points.size() / n]);
  }
  return output;
}

std::vector<Candidate> proposals(
  const Field & field, const Points & points, std::vector<Candidate> seeds, std::size_t limit)
{
  const auto sparse = downsample(points, 96);
  const auto dense = downsample(points, 480);
  std::vector<Candidate> coarse;
  // 20 cm / 3 degrees, then refine independent peaks at 10 cm / 0.5 degrees.
  for (int angle = 0; angle < 120; ++angle) {
    const double yaw = angle * kPi / 60;
    const auto offsets = field.offsets(sparse, yaw);
    for (int y = field.padding; y < field.height - field.padding; y += 2) {
      for (int x = field.padding; x < field.width - field.padding; x += 2) {
        const double score = field.score(y * field.width + x, offsets);
        if (score > 0.1) {
          retain(coarse, {field.origin.x() + x * kCell, field.origin.y() + y * kCell,
              yaw, score}, limit * 5);
        }
      }
    }
  }
  seeds.insert(seeds.end(), coarse.begin(), coarse.end());
  std::vector<Candidate> refined;
  for (const auto & seed : seeds) {
    for (int a = -6; a <= 6; ++a) {
      const double yaw = seed.yaw + a * kPi / 360;
      const auto offsets = field.offsets(dense, yaw);
      for (int dy = -3; dy <= 3; ++dy) {
        for (int dx = -3; dx <= 3; ++dx) {
          const double x = seed.x + dx * kCell;
          const double y = seed.y + dy * kCell;
          const int ix = static_cast<int>(std::round((x - field.origin.x()) / kCell));
          const int iy = static_cast<int>(std::round((y - field.origin.y()) / kCell));
          const int border = field.padding - 4;
          if (ix < border || iy < border || ix >= field.width - border ||
            iy >= field.height - border)
          {
            continue;
          }
          retain(refined, {x, y, yaw, field.score(iy * field.width + ix, offsets)}, limit);
        }
      }
    }
  }
  return refined;
}

}  // namespace

GlobalSearchResult localizeGlobally(
  const GlobalKeyframe & scan, const ScanContextIndex & index,
  const std::vector<Eigen::Isometry3d> & poses,
  const Cloud & map, ScanToMapMatcherParameters matcher,
  const GlobalSearchParameters & parameters)
{
  GlobalSearchResult result;
  Points points;
  double range = 0;
  if (!scan.registration_scan || map.empty()) {
    return result;
  }
  for (const auto & p : *scan.registration_scan) {
    const Eigen::Vector3d base = scan.base_to_sensor * Eigen::Vector3d(p.x, p.y, p.z);
    if (base.z() >= parameters.minimum_height && base.allFinite()) {
      points.push_back(base.head<2>());
      range = std::max(range, points.back().norm());
    }
  }
  if (points.size() < matcher.minimum_correspondences) {
    return result;
  }
  std::vector<Candidate> seeds;
  for (const auto & candidate : index.queryMap(scan)) {
    const auto & base = poses.at(candidate.keyframe_id);
    seeds.push_back({base.translation().x(), base.translation().y(),
        std::atan2(base(1, 0), base(0, 0)) + candidate.predicted_yaw});
  }
  const Field field(map, parameters.minimum_height, range);
  const auto candidates = proposals(field, points, seeds, parameters.verification_candidates);
  result.proposals = candidates.size();
  matcher.degeneracy_handling_enabled = false;
  ScanToMapMatcher verifier(matcher);
  pcl::search::KdTree<pcl::PointXYZI> tree;
  tree.setInputCloud(map.makeShared());
  std::vector<int> indices(1);
  std::vector<float> distances(1);
  std::vector<Candidate> accepted;
  for (const auto & seed : candidates) {
    const auto match = verifier.match(
      *scan.registration_scan, map, 1U, seed.pose() * scan.base_to_sensor);
    if (!match.success() || match.degenerate) {
      continue;
    }
    ++result.verified;
    const auto base = match.pose * scan.base_to_sensor.inverse();
    Candidate refined{base.translation().x(), base.translation().y(),
      std::atan2(base(1, 0), base(0, 0))};
    // Verify the actual planar transform that will be used for tracking.
    // Missing surfaces count against a candidate, unlike inlier-only RMSE.
    const auto sensor = refined.pose() * scan.base_to_sensor;
    // Range alone can merge opposite corridor ends into one bin and
    // average away an asymmetric landmark. Separate the four quadrants.
    std::array<double, 40> support{};
    std::array<std::size_t, 40> counts{};
    for (const auto & p : *scan.registration_scan) {
      const Eigen::Vector3d xyz = sensor * Eigen::Vector3d(p.x, p.y, p.z);
      if (xyz.z() < parameters.minimum_height) {
        continue;
      }
      const auto band = (p.x < 0 ? 20U : 0U) + (p.y < 0 ? 10U : 0U) + static_cast<std::size_t>(
        std::min<double>(9.0, std::hypot(p.x, p.y) / 2.0));
      ++counts[band];
      pcl::PointXYZI query;
      query.getVector3fMap() = xyz.cast<float>();
      if (tree.nearestKSearch(query, 1, indices, distances) == 1 &&
        distances[0] <= parameters.inlier_distance * parameters.inlier_distance)
      {
        // A hard inlier count alone saturates in nearly symmetric rooms:
        // a wall 12 cm away used to count just like a wall 1 cm away.
        // Truncated quadratic kernel; unmatched points still score zero.
        support[band] += 1.0 - distances[0] /
          (parameters.inlier_distance * parameters.inlier_distance);
      }
    }
    double weight = 0.0;
    double worst_band = 1.0;
    for (std::size_t i = 0; i < counts.size(); ++i) {
      // A handful of returns must not carry the weight of an entire band.
      const double divisor = static_cast<double>(std::max<std::size_t>(counts[i], 20U));
      refined.score += support[i] / divisor;
      weight += counts[i] / divisor;
      // Apply the same reliability weight to the penalty: a sparse
      // landmark counts proportionally instead of disappearing at 19 hits.
      worst_band = std::min(worst_band, 1.0 - (counts[i] - support[i]) / divisor);
    }
    if (weight == 0.0) {
      continue;
    }
    // Mean evidence alone hides a contradiction at one end of a long
    // corridor. Also consider the weakest well-sampled range band.
    refined.score = 0.75 * refined.score / weight + 0.25 * worst_band;
    retain(accepted, refined, 2U);
  }
  if (!accepted.empty()) {
    result.best = {accepted[0].x, accepted[0].y, accepted[0].yaw};
    if (accepted.size() > 1) {
      result.alternate = {accepted[1].x, accepted[1].y, accepted[1].yaw};
    }
    result.best_score = accepted[0].score;
    result.alternate_score = accepted.size() == 2U ? accepted[1].score : 0.0;
    if (result.best_score >= parameters.minimum_overlap &&
      result.best_score - result.alternate_score >= parameters.ambiguity_margin)
    {
      result.base_pose = accepted[0].pose();
    }
  }
  return result;
}

}  // namespace slam_robot_slam_3d
