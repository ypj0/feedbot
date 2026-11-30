#include "feedbot_docking/dock_icp.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numeric>

namespace feedbot_docking
{
namespace
{

constexpr double kTau = 6.283185307179586;

Eigen::Matrix2d rotation_matrix(double yaw)
{
  const double c = std::cos(yaw);
  const double s = std::sin(yaw);
  Eigen::Matrix2d r;
  r << c, -s, s, c;
  return r;
}

double nearest_distance(const Vec2 & p, const std::vector<Vec2> & points)
{
  double best = std::numeric_limits<double>::infinity();
  for (const auto & q : points) {
    const double d = (p - q).squaredNorm();
    if (d < best) {
      best = d;
    }
  }
  return std::sqrt(best);
}

double norm_angle(double a)
{
  a = std::fmod(std::fmod(a, kTau) + kTau, kTau);
  if (a > M_PI) {
    a -= kTau;
  }
  return a;
}

}  // namespace

std::vector<Vec2> scan_front_points(
  const sensor_msgs::msg::LaserScan & msg,
  double angle_min, double angle_max, double range_min, double range_max, int step)
{
  std::vector<Vec2> points;
  if (step <= 0 || msg.ranges.empty()) {
    return points;
  }
  for (std::size_t i = 0; i < msg.ranges.size(); i += static_cast<std::size_t>(step)) {
    const double angle = msg.angle_min + static_cast<double>(i) * msg.angle_increment;
    if (angle < angle_min || angle > angle_max) {
      continue;
    }
    const double r = msg.ranges[i];
    if (std::isfinite(r) && range_min <= r && r <= range_max) {
      points.emplace_back(r * std::cos(angle), r * std::sin(angle));
    }
  }
  return points;
}

std::optional<double> measure_plate_distance(const std::vector<Vec2> & points)
{
  std::vector<Vec2> frontal;
  frontal.reserve(points.size());
  for (const auto & p : points) {
    if (p.x() > 0.2 && std::abs(p.y()) < 0.35) {
      frontal.push_back(p);
    }
  }
  if (frontal.size() < 5) {
    return std::nullopt;
  }
  std::sort(frontal.begin(), frontal.end(), [](const Vec2 & a, const Vec2 & b) {
    return a.x() < b.x();
  });
  const std::size_t k = std::max<std::size_t>(3, std::min<std::size_t>(12, frontal.size() / 10));
  std::vector<double> nearest;
  nearest.reserve(k);
  for (std::size_t i = 0; i < k; ++i) {
    nearest.push_back(frontal[i].x());
  }
  std::sort(nearest.begin(), nearest.end());
  return nearest[nearest.size() / 2];
}

IcpResult icp_align(
  const std::vector<Vec2> & src, const std::vector<Vec2> & dst,
  int max_iter, double tol, double outlier_dist)
{
  IcpResult result;
  if (src.size() < 4 || dst.size() < 4) {
    result.rms = std::numeric_limits<double>::infinity();
    return result;
  }

  double best_yaw = 0.0;
  double best_score = std::numeric_limits<double>::infinity();
  for (int deg = -30; deg <= 30; deg += 3) {
    const double yaw = deg * M_PI / 180.0;
    const Eigen::Matrix2d rot = rotation_matrix(yaw);
    std::vector<double> distances;
    distances.reserve(src.size());
    for (const auto & p : src) {
      distances.push_back(nearest_distance(rot * p, dst));
    }
    std::sort(distances.begin(), distances.end());
    const std::size_t keep = std::max<std::size_t>(4, distances.size() * 8 / 10);
    const double score = std::accumulate(
      distances.begin(), distances.begin() + static_cast<std::ptrdiff_t>(keep), 0.0) /
      static_cast<double>(keep);
    if (score < best_score) {
      best_score = score;
      best_yaw = yaw;
    }
  }

  Eigen::Matrix2d total_rot = rotation_matrix(best_yaw);
  Eigen::Vector2d total_trans = Eigen::Vector2d::Zero();
  std::vector<Vec2> work;
  work.reserve(src.size());
  for (const auto & p : src) {
    work.push_back(total_rot * p);
  }

  for (int iter = 0; iter < max_iter; ++iter) {
    const double threshold = iter == 0 ? outlier_dist * 3.0 : outlier_dist;
    std::vector<Eigen::Vector2d> source_match;
    std::vector<Eigen::Vector2d> target_match;
    source_match.reserve(work.size());
    target_match.reserve(work.size());

    for (const auto & p : work) {
      std::size_t best_index = 0;
      double best_d2 = std::numeric_limits<double>::infinity();
      for (std::size_t j = 0; j < dst.size(); ++j) {
        const double d2 = (p - dst[j]).squaredNorm();
        if (d2 < best_d2) {
          best_d2 = d2;
          best_index = j;
        }
      }
      if (std::sqrt(best_d2) <= threshold) {
        source_match.push_back(p);
        target_match.push_back(dst[best_index]);
      }
    }

    if (source_match.size() < 4) {
      break;
    }

    Eigen::Vector2d source_center = Eigen::Vector2d::Zero();
    Eigen::Vector2d target_center = Eigen::Vector2d::Zero();
    for (std::size_t i = 0; i < source_match.size(); ++i) {
      source_center += source_match[i];
      target_center += target_match[i];
    }
    source_center /= static_cast<double>(source_match.size());
    target_center /= static_cast<double>(target_match.size());

    Eigen::Matrix2d h = Eigen::Matrix2d::Zero();
    for (std::size_t i = 0; i < source_match.size(); ++i) {
      const Eigen::Vector2d sc = source_match[i] - source_center;
      const Eigen::Vector2d mc = target_match[i] - target_center;
      h += sc * mc.transpose();
    }

    Eigen::JacobiSVD<Eigen::Matrix2d> svd(h, Eigen::ComputeFullU | Eigen::ComputeFullV);
    Eigen::Matrix2d inc_rot = svd.matrixV() * svd.matrixU().transpose();
    if (inc_rot.determinant() < 0.0) {
      Eigen::Matrix2d v = svd.matrixV();
      v.col(1) *= -1.0;
      inc_rot = v * svd.matrixU().transpose();
    }
    const Eigen::Vector2d inc_trans = target_center - inc_rot * source_center;

    std::vector<Vec2> new_work;
    new_work.reserve(work.size());
    double max_delta = 0.0;
    for (std::size_t i = 0; i < work.size(); ++i) {
      const Vec2 next = inc_rot * work[i] + inc_trans;
      new_work.push_back(next);
      max_delta = std::max(max_delta, (next - work[i]).cwiseAbs().maxCoeff());
    }
    work.swap(new_work);
    total_trans = inc_rot * total_trans + inc_trans;
    total_rot = inc_rot * total_rot;
    if (max_delta < tol) {
      break;
    }
  }

  std::vector<double> distances;
  distances.reserve(work.size());
  for (const auto & p : work) {
    distances.push_back(nearest_distance(p, dst));
  }
  const double rms = distances.empty()
    ? std::numeric_limits<double>::infinity()
    : std::accumulate(distances.begin(), distances.end(), 0.0) /
      static_cast<double>(distances.size());
  const std::size_t inlier_count = std::count_if(
    distances.begin(), distances.end(),
    [outlier_dist](double d) { return d <= outlier_dist; });
  const double inlier_ratio = distances.empty()
    ? 0.0 : static_cast<double>(inlier_count) / static_cast<double>(distances.size());

  result.theta = std::atan2(total_rot(1, 0), total_rot(0, 0));
  result.tx = total_trans.x();
  result.ty = total_trans.y();
  result.rms = rms;
  result.inlier_ratio = inlier_ratio;
  return result;
}

Pose3 compose_pose(const Pose3 & base, const Pose3 & rel)
{
  const double c = std::cos(base[2]);
  const double s = std::sin(base[2]);
  Pose3 out;
  out[0] = base[0] + c * rel[0] - s * rel[1];
  out[1] = base[1] + s * rel[0] + c * rel[1];
  out[2] = norm_angle(base[2] + rel[2]);
  return out;
}

Pose3 refine_pose(const Pose3 & template_pose, double theta, double tx, double ty)
{
  const Eigen::Matrix2d rot = rotation_matrix(theta);
  const Eigen::Vector2d rt = rot.transpose() * Eigen::Vector2d(tx, ty);
  Pose3 rel;
  rel[0] = -rt.x();
  rel[1] = -rt.y();
  rel[2] = -theta;
  return compose_pose(template_pose, rel);
}

}  // namespace feedbot_docking
