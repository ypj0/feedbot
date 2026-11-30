#pragma once

#include <Eigen/Dense>

#include <array>
#include <optional>
#include <vector>

#include "sensor_msgs/msg/laser_scan.hpp"

namespace feedbot_docking
{

using Vec2 = Eigen::Vector2d;
using Pose3 = std::array<double, 3>;

struct IcpResult
{
  double theta{0.0};
  double tx{0.0};
  double ty{0.0};
  double rms{0.0};
  double inlier_ratio{0.0};
};

std::vector<Vec2> scan_front_points(
  const sensor_msgs::msg::LaserScan & msg,
  double angle_min = -1.0, double angle_max = 1.0,
  double range_min = 0.15, double range_max = 2.0, int step = 4);

std::optional<double> measure_plate_distance(const std::vector<Vec2> & points);

IcpResult icp_align(
  const std::vector<Vec2> & src, const std::vector<Vec2> & dst,
  int max_iter = 40, double tol = 1e-4, double outlier_dist = 0.06);

Pose3 compose_pose(const Pose3 & base, const Pose3 & rel);
Pose3 refine_pose(const Pose3 & template_pose, double theta, double tx, double ty);

}  // namespace feedbot_docking
