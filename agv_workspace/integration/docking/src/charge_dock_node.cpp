#include "feedbot_docking/dock_icp.hpp"

#include <nlohmann/json.hpp>
#include <rclcpp/rclcpp.hpp>

#include <algorithm>
#include <array>
#include <chrono>
#include <cctype>
#include <cmath>
#include <fstream>
#include <limits>
#include <optional>
#include <string>
#include <vector>

#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "geometry_msgs/msg/quaternion.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "std_srvs/srv/trigger.hpp"

namespace feedbot_docking
{
namespace
{

constexpr double kTau = 6.283185307179586;

double norm_angle(double a)
{
  a = std::fmod(std::fmod(a, kTau) + kTau, kTau);
  if (a > M_PI) {
    a -= kTau;
  }
  return a;
}

double quat_to_yaw(const geometry_msgs::msg::Quaternion & q)
{
  return std::atan2(
    2.0 * (q.w * q.z + q.x * q.y),
    1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}

nlohmann::json pose_to_json(const Pose3 & pose)
{
  return nlohmann::json{{"x", pose[0]}, {"y", pose[1]}, {"yaw", pose[2]}};
}

bool pose_from_json(const nlohmann::json & value, Pose3 & pose)
{
  try {
    if (value.is_array() && value.size() >= 3) {
      pose[0] = value.at(0).get<double>();
      pose[1] = value.at(1).get<double>();
      pose[2] = value.at(2).get<double>();
      return true;
    }
    if (value.is_object() && value.contains("x") && value.contains("y") &&
        value.contains("yaw")) {
      pose[0] = value.at("x").get<double>();
      pose[1] = value.at("y").get<double>();
      pose[2] = value.at("yaw").get<double>();
      return true;
    }
  } catch (const std::exception &) {
    return false;
  }
  return false;
}

}  // namespace

class ChargeDockNode : public rclcpp::Node
{
public:
  ChargeDockNode()
  : Node("feedbot_charge_dock")
  {
    config_path_ = declare_parameter("config", "/opt/feedbot-maps/charge_dock_config.json");
    declare_parameter("dock_x", 0.0);
    declare_parameter("dock_y", 0.0);
    declare_parameter("dock_yaw", 0.0);
    abort_angle_ = declare_parameter("abort_angle", 0.0349);
    max_rotate_speed_ = declare_parameter("max_rotate_speed", 0.3);
    forward_speed_ = declare_parameter("forward_speed", 0.08);
    backward_speed_ = declare_parameter("backward_speed", -0.07);
    chargedis_threshold_ = declare_parameter("chargedis_threshold", 0.4);
    abort_threshold_ = declare_parameter("abort_threshold", 0.07);
    abort_distance_ = declare_parameter("abort_distance", 0.5);
    final_stall_ticks_ = declare_parameter("final_stall_ticks", 120);
    charge_timeout_ = declare_parameter("charge_timeout", 180.0);
    const double controller_frequency = declare_parameter("controller_frequency", 20.0);
    undock_distance_ = declare_parameter("undock_distance", 0.5);
    undock_speed_ = declare_parameter("undock_speed", 0.15);
    undock_max_distance_ = declare_parameter("undock_max_distance", 0.6);
    search_timeout_ = declare_parameter("search_timeout", 30.0);
    search_rotate_speed_ = declare_parameter("search_rotate_speed", 0.3);
    icp_rms_threshold_ = declare_parameter("icp_rms_threshold", 0.05);
    icp_inlier_ratio_ = declare_parameter("icp_inlier_ratio", 0.5);
    reverse_kp_yaw_ = declare_parameter("reverse_kp_yaw", 1.5);
    reverse_kp_lat_ = declare_parameter("reverse_kp_lat", 8.0);
    reverse_lateral_tolerance_ = declare_parameter("reverse_lateral_tolerance", 0.04);
    final_slow_distance_ = declare_parameter("final_slow_distance", 0.25);
    final_slow_speed_ = declare_parameter("final_slow_speed", -0.03);
    reverse_max_omega_ = declare_parameter("reverse_max_omega", 0.5);

    config_path_ = get_parameter("config").as_string();
    abort_angle_ = get_parameter("abort_angle").as_double();
    max_rotate_speed_ = get_parameter("max_rotate_speed").as_double();
    forward_speed_ = get_parameter("forward_speed").as_double();
    backward_speed_ = get_parameter("backward_speed").as_double();
    chargedis_threshold_ = get_parameter("chargedis_threshold").as_double();
    abort_threshold_ = get_parameter("abort_threshold").as_double();
    abort_distance_ = get_parameter("abort_distance").as_double();
    final_stall_ticks_ = static_cast<int>(get_parameter("final_stall_ticks").as_int());
    charge_timeout_ = get_parameter("charge_timeout").as_double();
    undock_distance_ = get_parameter("undock_distance").as_double();
    undock_speed_ = get_parameter("undock_speed").as_double();
    undock_max_distance_ = get_parameter("undock_max_distance").as_double();
    search_timeout_ = get_parameter("search_timeout").as_double();
    search_rotate_speed_ = get_parameter("search_rotate_speed").as_double();
    icp_rms_threshold_ = get_parameter("icp_rms_threshold").as_double();
    icp_inlier_ratio_ = get_parameter("icp_inlier_ratio").as_double();
    reverse_kp_yaw_ = get_parameter("reverse_kp_yaw").as_double();
    reverse_kp_lat_ = get_parameter("reverse_kp_lat").as_double();
    reverse_lateral_tolerance_ = get_parameter("reverse_lateral_tolerance").as_double();
    final_slow_distance_ = get_parameter("final_slow_distance").as_double();
    final_slow_speed_ = get_parameter("final_slow_speed").as_double();
    reverse_max_omega_ = get_parameter("reverse_max_omega").as_double();

    cmd_pub_ = create_publisher<geometry_msgs::msg::TwistStamped>(
      "/wheel/cmd_vel", rclcpp::SensorDataQoS());
    rclcpp::QoS pose_qos(10);
    pose_qos.transient_local();
    pose_sub_ = create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
      "/amcl_pose", pose_qos,
      [this](geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr msg) {
        robot_[0] = msg->pose.pose.position.x;
        robot_[1] = msg->pose.pose.position.y;
        robot_[2] = quat_to_yaw(msg->pose.pose.orientation);
        robot_valid_ = true;
      });
    scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
      "/scan", rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::LaserScan::ConstSharedPtr msg) {
        scan_ = msg;
      });
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      "/odometry/filtered", rclcpp::SensorDataQoS(),
      [this](nav_msgs::msg::Odometry::ConstSharedPtr msg) {
        odom_[0] = msg->pose.pose.position.x;
        odom_[1] = msg->pose.pose.position.y;
        odom_[2] = quat_to_yaw(msg->pose.pose.orientation);
        odom_valid_ = true;
      });
    diag_sub_ = create_subscription<diagnostic_msgs::msg::DiagnosticArray>(
      "/diagnostics", 10,
      [this](diagnostic_msgs::msg::DiagnosticArray::ConstSharedPtr msg) {
        for (const auto & status : msg->status) {
          const std::string name = status.name;
          std::string lower_name = name;
          std::transform(lower_name.begin(), lower_name.end(), lower_name.begin(),
            [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
          if (lower_name.find("chassis") != std::string::npos) {
            for (const auto & kv : status.values) {
              if (kv.key == "charge") {
                try {
                  charge_status_ = static_cast<int>(std::stoi(kv.value));
                } catch (const std::exception &) {
                }
              }
            }
            break;
          }
        }
      });

    start_srv_ = create_service<std_srvs::srv::Trigger>(
      "/charge_dock/start",
      [this](
        const std_srvs::srv::Trigger::Request::SharedPtr,
        std_srvs::srv::Trigger::Response::SharedPtr response) {
        start_cb(response);
      });
    cancel_srv_ = create_service<std_srvs::srv::Trigger>(
      "/charge_dock/cancel",
      [this](
        const std_srvs::srv::Trigger::Request::SharedPtr,
        std_srvs::srv::Trigger::Response::SharedPtr response) {
        cancel_cb(response);
      });
    undock_srv_ = create_service<std_srvs::srv::Trigger>(
      "/charge_dock/undock",
      [this](
        const std_srvs::srv::Trigger::Request::SharedPtr,
        std_srvs::srv::Trigger::Response::SharedPtr response) {
        undock_cb(response);
      });
    calibrate_srv_ = create_service<std_srvs::srv::Trigger>(
      "/charge_dock/calibrate",
      [this](
        const std_srvs::srv::Trigger::Request::SharedPtr,
        std_srvs::srv::Trigger::Response::SharedPtr response) {
        calibrate_cb(response);
      });
    calibrate_docked_srv_ = create_service<std_srvs::srv::Trigger>(
      "/charge_dock/calibrate_docked",
      [this](
        const std_srvs::srv::Trigger::Request::SharedPtr,
        std_srvs::srv::Trigger::Response::SharedPtr response) {
        calibrate_docked_cb(response);
      });
    reload_srv_ = create_service<std_srvs::srv::Trigger>(
      "/charge_dock/reload",
      [this](
        const std_srvs::srv::Trigger::Request::SharedPtr,
        std_srvs::srv::Trigger::Response::SharedPtr response) {
        reload_cb(response);
      });
    get_dock_srv_ = create_service<std_srvs::srv::Trigger>(
      "/charge_dock/get_dock",
      [this](
        const std_srvs::srv::Trigger::Request::SharedPtr,
        std_srvs::srv::Trigger::Response::SharedPtr response) {
        get_dock_cb(response);
      });

    const auto period = std::chrono::duration<double>(1.0 / controller_frequency);
    control_timer_ = create_wall_timer(period, [this]() { control_tick(); });
    map_timer_ = create_wall_timer(std::chrono::seconds(1), [this]() { map_reload_tick(); });

    load_dock();
  }

private:
  using TriggerResponse = std_srvs::srv::Trigger::Response;

  void start_cb(TriggerResponse::SharedPtr response)
  {
    if (!dock_valid_ || !robot_valid_) {
      response->success = false;
      response->message = "dock pose or robot pose not ready";
      return;
    }
    if (active_) {
      response->success = false;
      response->message = "already docking";
      return;
    }
    reset_state();
    active_ = true;
    started_at_ = now();
    response->success = true;
    response->message = "started";
    RCLCPP_INFO(get_logger(), "docking started");
  }

  void cancel_cb(TriggerResponse::SharedPtr response)
  {
    stop_motion();
    active_ = false;
    undocking_ = false;
    failed_ = true;
    failure_reason_ = "cancelled";
    response->success = true;
    response->message = "cancelled";
    RCLCPP_INFO(get_logger(), "docking cancelled");
  }

  void undock_cb(TriggerResponse::SharedPtr response)
  {
    if (active_ || undocking_) {
      response->success = false;
      response->message = "already moving";
      return;
    }
    undocking_ = true;
    undock_start_ = robot_valid_ ? robot_ : std::optional<Pose3>{};
    undock_started_at_ = now();
    undock_lin_ = 0.0;
    response->success = true;
    response->message = "undocking started";
    RCLCPP_INFO(get_logger(), "undocking started");
  }

  void calibrate_cb(TriggerResponse::SharedPtr response)
  {
    if (!robot_valid_) {
      response->success = false;
      response->message = "robot pose not ready";
      return;
    }
    if (!scan_) {
      response->success = false;
      response->message = "scan not ready";
      return;
    }
    const std::vector<Vec2> points = scan_front_points(*scan_);
    if (points.size() < 20) {
      response->success = false;
      response->message = "too few front scan points: " + std::to_string(points.size());
      return;
    }
    const double th = robot_[2];
    const std::optional<double> plate = measure_plate_distance(points);
    const double offset = plate ? (*plate - 0.055) : 0.5;
    Pose3 dock;
    dock[0] = robot_[0] + offset * std::cos(th);
    dock[1] = robot_[1] + offset * std::sin(th);
    dock[2] = th;
    Pose3 pre_dock = robot_;
    dock_ = dock;
    dock_valid_ = true;
    pre_dock_ = pre_dock;
    template_ = points;
    template_pose_ = pre_dock;
    stop_motion();
    active_ = false;
    undocking_ = false;

    nlohmann::json cfg;
    cfg["dock"] = pose_to_json(dock);
    cfg["pre_dock"] = pose_to_json(pre_dock);
    cfg["template"]["pose"] = pose_to_json(pre_dock);
    cfg["template"]["points"] = nlohmann::json::array();
    for (const auto & p : points) {
      cfg["template"]["points"].push_back({p.x(), p.y()});
    }
    response->success = true;
    response->message = cfg.dump();
    RCLCPP_INFO(
      get_logger(), "dock calibrated: plate=%.3f offset=%.3f",
      plate ? *plate : std::numeric_limits<double>::quiet_NaN(), offset);
  }

  void calibrate_docked_cb(TriggerResponse::SharedPtr response)
  {
    if (!robot_valid_) {
      response->success = false;
      response->message = "robot pose not ready";
      return;
    }
    if (!(0 < charge_status_ && charge_status_ < 5)) {
      response->success = false;
      response->message = "未检测到充电状态，请确认已上桩并充电";
      return;
    }
    docked_pose_ = robot_;
    nlohmann::json cfg;
    cfg["docked_pose"] = pose_to_json(*docked_pose_);
    response->success = true;
    response->message = cfg.dump();
    RCLCPP_INFO(get_logger(), "docked pose calibrated: %s", response->message.c_str());
  }

  void reload_cb(TriggerResponse::SharedPtr response)
  {
    const double dx = get_parameter("dock_x").as_double();
    const double dy = get_parameter("dock_y").as_double();
    const double dyaw = get_parameter("dock_yaw").as_double();
    if (dx != 0.0 || dy != 0.0) {
      Pose3 dock{dx, dy, dyaw};
      dock_ = dock;
      pre_dock_[0] = dock[0] - 0.5 * std::cos(dock[2]);
      pre_dock_[1] = dock[1] - 0.5 * std::sin(dock[2]);
      pre_dock_[2] = dock[2];
      dock_valid_ = true;
      RCLCPP_INFO(
        get_logger(), "dock pose from parameters: %.3f %.3f %.3f",
        dock[0], dock[1], dock[2]);
    } else {
      load_dock();
    }
    stop_motion();
    active_ = false;
    response->success = dock_valid_;
    response->message = dock_valid_ ? "dock reloaded" : "dock pose still missing";
  }

  void get_dock_cb(TriggerResponse::SharedPtr response)
  {
    nlohmann::json info;
    info["dock"] = dock_valid_
      ? nlohmann::json{dock_[0], dock_[1], dock_[2]}
      : nlohmann::json(nullptr);
    info["pre_dock"] = dock_valid_
      ? nlohmann::json{pre_dock_[0], pre_dock_[1], pre_dock_[2]}
      : nlohmann::json(nullptr);
    info["active"] = active_;
    info["charging"] = charging_;
    info["failed"] = failed_;
    info["undocking"] = undocking_;
    info["failure_reason"] = failure_reason_;
    response->success = dock_valid_;
    response->message = info.dump();
  }

  void reset_state()
  {
    twist_lin_ = 0.0;
    twist_ang_ = 0.0;
    xy_reached_ = false;
    yaw_reached_ = false;
    notpermit_back_ = false;
    // 回充启动后直接进入最终对齐+倒车闭环，不再执行原 approach 的后退拉开逻辑，
    // 避免车辆在桩前原地后退。
    approach_done_ = true;
    progress_count_ = 0;
    distance_baseline_ = 0.0;
    distance_increase_count_ = 0;
    last_distance_ = 0.0;
    icp_attempted_ = false;
    pose_correction_.reset();
    charging_ = false;
    finished_ = false;
    failed_ = false;
    failure_reason_.clear();
  }

  void stop_motion()
  {
    publish_cmd(0.0, 0.0);
  }

  void publish_cmd(double linear, double angular)
  {
    geometry_msgs::msg::TwistStamped msg;
    msg.header.stamp = now();
    msg.header.frame_id = "base_link";
    msg.twist.linear.x = linear;
    msg.twist.angular.z = angular;
    cmd_pub_->publish(msg);
  }

  void control_tick()
  {
    if (undocking_) {
      undock_tick();
      return;
    }
    if (!active_ || !robot_valid_ || !dock_valid_) {
      return;
    }
    if (0 < charge_status_ && charge_status_ < 5) {
      charging_ = true;
      finished_ = true;
      active_ = false;
      const Pose3 robot = current_robot();
      docked_pose_ = robot;
      stop_motion();
      RCLCPP_INFO(
        get_logger(), "docked pose refined from charging pose: %.3f %.3f %.2f",
        robot[0], robot[1], robot[2]);
      RCLCPP_INFO(get_logger(), "charging detected, docking finished");
      return;
    }
    if (started_at_) {
      const double dt = (now() - *started_at_).seconds();
      if (dt > charge_timeout_) {
        failed_ = true;
        failure_reason_ = "timeout";
        active_ = false;
        stop_motion();
        RCLCPP_INFO(get_logger(), "docking timeout");
        return;
      }
    }
    if (template_.size() >= 4 && !pose_correction_ && !icp_attempted_) {
      try_icp_once();
    }
    const Pose3 robot = current_robot();
    if (!approach_done_) {
      const int r = approach(robot, dock_);
      if (r == 0) {
        approach_done_ = true;
        final_start_pose_ = robot;
        final_start_odom_ = odom_valid_ ? odom_ : std::optional<Pose3>{};
        stop_motion();
        RCLCPP_INFO(
          get_logger(), "final start: pose=(%.3f,%.3f,%.2f) odom=%s",
          robot[0], robot[1], robot[2] * 180.0 / M_PI,
          final_start_odom_ ? "yes" : "no");
        RCLCPP_INFO(get_logger(), "approach done, entering final");
      }
    } else {
      if (!final_step(robot, dock_)) {
        failed_ = true;
        failure_reason_ = "final progress stopped";
        active_ = false;
        stop_motion();
        RCLCPP_INFO(get_logger(), "docking final failed");
      }
    }
  }

  Pose3 current_robot() const
  {
    Pose3 robot = robot_;
    if (pose_correction_) {
      robot[0] += (*pose_correction_)[0];
      robot[1] += (*pose_correction_)[1];
      robot[2] = norm_angle(robot[2] + (*pose_correction_)[2]);
    }
    return robot;
  }

  void try_icp_once()
  {
    icp_attempted_ = true;
    if (!scan_ || !robot_valid_ || template_.size() < 4) {
      return;
    }
    const std::vector<Vec2> current = scan_front_points(*scan_);
    if (current.size() < 20) {
      return;
    }
    const IcpResult result = icp_align(template_, current);
    if (result.rms < icp_rms_threshold_ && result.inlier_ratio > icp_inlier_ratio_) {
      const Pose3 refined = refine_pose(*template_pose_, result.theta, result.tx, result.ty);
      Pose3 correction;
      correction[0] = refined[0] - robot_[0];
      correction[1] = refined[1] - robot_[1];
      correction[2] = norm_angle(refined[2] - robot_[2]);
      pose_correction_ = correction;
      RCLCPP_INFO(
        get_logger(),
        "dock template locked: rms=%.4f inliers=%.2f correction=(%.3f,%.3f,%.2f)",
        result.rms, result.inlier_ratio, correction[0], correction[1], correction[2]);
    } else {
      RCLCPP_INFO(
        get_logger(),
        "dock template ICP not locked (rms=%.4f inliers=%.2f), "
        "fall back to cartographer pose",
        result.rms, result.inlier_ratio);
    }
  }

  void undock_tick()
  {
    if (!robot_valid_) {
      stop_motion();
      return;
    }
    if (undock_started_at_) {
      const double dt = (now() - *undock_started_at_).seconds();
      if (dt > 15.0) {
        undocking_ = false;
        stop_motion();
        RCLCPP_WARN(get_logger(), "undocking timeout, charge still locked");
        return;
      }
    }
    if (!undock_start_) {
      undock_start_ = robot_;
    }
    const double moved = std::hypot(
      robot_[0] - (*undock_start_)[0], robot_[1] - (*undock_start_)[1]);
    if (charge_status_ == 0 && moved >= undock_distance_) {
      undocking_ = false;
      stop_motion();
      RCLCPP_INFO(get_logger(), "undocking done, charge cleared, moved %.3f m", moved);
      return;
    }
    if (moved >= undock_max_distance_) {
      undocking_ = false;
      stop_motion();
      RCLCPP_WARN(
        get_logger(), "undocking stopped at max distance %.3f m, charge=%d",
        moved, charge_status_);
      return;
    }
    undock_lin_ = std::min(undock_lin_ + 0.02, undock_speed_);
    publish_cmd(undock_lin_, 0.0);
  }

  int approach(const Pose3 & r, const Pose3 & d)
  {
    double heading = d[2] + 3.14;
    const double diff = norm_angle(
      heading - std::atan2(r[1] - d[1], r[0] - d[0]));
    const double distance = std::hypot(r[0] - d[0], r[1] - d[1]);
    const double lateral = std::sin(diff) * distance;
    const double along = std::abs(distance * std::cos(diff));
    if (heading < 0.0) {
      heading += 6.28;
    }
    const double cos_h = std::cos(heading);
    const double sin_h = std::sin(heading);
    const double ax = d[0] - along * cos_h;
    const double ay = d[1] - along * sin_h;
    const double bx = d[0] + along * cos_h;
    const double by = d[1] + along * sin_h;
    const double da = std::hypot(ax - r[0], ay - r[1]);
    const double db = std::hypot(bx - r[0], by - r[1]);
    double px = ax;
    double py = ay;
    if (db <= da) {
      px = bx;
      py = by;
    }
    double error = norm_angle(std::atan2(py - r[1], px - r[0]) - r[2]);

    if (std::abs(lateral) < abort_threshold_ || xy_reached_) {
      xy_reached_ = true;
      if (abort_threshold_ < along - abort_distance_) {
        error = norm_angle(std::atan2(d[1] - r[1], d[0] - r[0]) - r[2]);
        approach_slice(error, false);
        return 1;
      }
      publish_cmd(0.0, 0.0);
      return 0;
    }
    if (abort_distance_ <= along || notpermit_back_) {
      approach_slice(error, true);
      return 1;
    }
    twist_lin_ = std::max(twist_lin_ - 0.03, backward_speed_);
    twist_ang_ = 0.0;
    publish_cmd(twist_lin_, twist_ang_);
    return 1;
  }

  void approach_slice(double error, bool second)
  {
    if (second) {
      notpermit_back_ = true;
    }
    const double a = std::abs(error);
    if (a <= abort_angle_) {
      twist_lin_ = std::min(twist_lin_ + 0.03, forward_speed_);
      twist_ang_ = 0.0;
    } else {
      twist_lin_ = 0.0;
      double w = std::abs(twist_ang_);
      if (a > max_rotate_speed_) {
        w = std::min(w + 0.06, max_rotate_speed_);
      } else {
        const double target = a > 0.5 ? 0.6 : 0.15;
        const double step = a > 0.5 ? 0.06 : 0.09;
        w = w > target ? std::max(w - step, target) : std::min(w + 0.06, target);
      }
      twist_ang_ = (error < 0.0 ? -1.0 : 1.0) * w;
    }
    publish_cmd(twist_lin_, twist_ang_);
  }

  bool final_step(const Pose3 & r, const Pose3 & d)
  {
    const auto [yaw_error, lateral] = dock_line_error(r, d);
    const double distance = std::hypot(d[0] - r[0], d[1] - r[1]);
    if (yaw_reached_ && std::abs(yaw_error) > 0.6) {
      yaw_reached_ = false;
    }
    if (!yaw_reached_) {
      distance_increase_count_ = 0;
      distance_baseline_ = distance;
      if (std::abs(yaw_error) <= abort_angle_) {
        yaw_reached_ = true;
      }
    }
    const bool reverse = yaw_reached_;
    RCLCPP_INFO(
      get_logger(),
      "final tick: cur=(%.3f,%.3f,%.2f) target=(%.3f,%.3f,%.2f) "
      "err=%.2f deg lat=%.3f dist=%.3f rev=%s yaw_ok=%s",
      r[0], r[1], r[2] * 180.0 / M_PI,
      d[0], d[1], d[2] * 180.0 / M_PI,
      yaw_error * 180.0 / M_PI, lateral, distance,
      reverse ? "true" : "false", yaw_reached_ ? "true" : "false");
    final_slice(yaw_error, distance, reverse, r, d);
    if (chargedis_threshold_ <= distance) {
      return true;
    }
    if (!reverse) {
      return true;
    }
    if (std::abs(distance_baseline_ - distance) >= 0.025) {
      progress_count_ = 0;
      distance_baseline_ = distance;
      return true;
    }
    ++progress_count_;
    return progress_count_ <= final_stall_ticks_;
  }

  void final_slice(
    double error, double distance, bool reverse, const Pose3 & robot, const Pose3 & target)
  {
    if (reverse) {
      yaw_reached_ = true;
      const double reverse_speed = distance < final_slow_distance_
        ? std::max(backward_speed_, final_slow_speed_)
        : backward_speed_;
      twist_lin_ = std::max(twist_lin_ - 0.01, reverse_speed);
      double omega = 0.0;
      const auto [yaw_error, lateral] = dock_line_error(robot, target);
      omega = reverse_kp_yaw_ * yaw_error + reverse_kp_lat_ * lateral;
      omega = std::max(-reverse_max_omega_, std::min(reverse_max_omega_, omega));
      twist_ang_ = omega;
      if (distance > last_distance_) {
        ++distance_increase_count_;
      }
      last_distance_ = distance;
    } else {
      twist_lin_ = 0.0;
      double omega = reverse_kp_yaw_ * error;
      omega = std::max(-reverse_max_omega_, std::min(reverse_max_omega_, omega));
      twist_ang_ = omega;
    }
    publish_cmd(twist_lin_, twist_ang_);
  }

  std::pair<double, double> dock_line_error(const Pose3 & robot, const Pose3 & target) const
  {
    const double axis = norm_angle(target[2] + M_PI);
    const double ux = std::cos(axis);
    const double uy = std::sin(axis);
    const double vx = robot[0] - target[0];
    const double vy = robot[1] - target[1];
    const double lateral = ux * vy - uy * vx;
    const double yaw_error = norm_angle(axis - robot[2]);
    return {yaw_error, lateral};
  }

  void map_reload_tick()
  {
    const std::optional<std::string> name = current_map_name();
    if (name != loaded_map_name_) {
      RCLCPP_INFO(
        get_logger(), "current map changed: %s -> %s, reloading dock config",
        loaded_map_name_ ? loaded_map_name_->c_str() : "none",
        name ? name->c_str() : "none");
      load_dock();
    }
  }

  std::optional<std::string> current_map_name() const
  {
    std::ifstream input("/opt/feedbot-maps/current_map.txt");
    if (!input.is_open()) {
      return std::nullopt;
    }
    std::string name;
    std::getline(input, name);
    if (!name.empty() && name.back() == '\r') {
      name.pop_back();
    }
    return name.empty() ? std::nullopt : std::optional<std::string>(name);
  }

  std::string dock_config_path() const
  {
    const std::optional<std::string> name = current_map_name();
    if (name) {
      return "/opt/feedbot-maps/" + *name + "/charge_dock_config.json";
    }
    return config_path_;
  }

  void load_dock()
  {
    loaded_map_name_ = current_map_name();
    dock_valid_ = false;
    pre_dock_ = Pose3{};
    template_.clear();
    template_pose_.reset();
    docked_pose_.reset();

    const std::string path = dock_config_path();
    std::ifstream input(path);
    if (!input.is_open()) {
      RCLCPP_WARN(get_logger(), "charge dock config not found: %s", path.c_str());
      return;
    }
    try {
      nlohmann::json cfg;
      input >> cfg;
      Pose3 dock;
      if (pose_from_json(cfg.value("dock", nlohmann::json()), dock)) {
        dock_ = dock;
        pre_dock_[0] = dock[0] - 0.5 * std::cos(dock[2]);
        pre_dock_[1] = dock[1] - 0.5 * std::sin(dock[2]);
        pre_dock_[2] = dock[2];
        dock_valid_ = true;
        RCLCPP_INFO(get_logger(), "dock pose loaded: %.3f %.3f %.3f", dock[0], dock[1], dock[2]);
      } else {
        RCLCPP_WARN(get_logger(), "charge dock config has no dock pose");
      }

      const auto & tmpl = cfg.value("template", nlohmann::json::object());
      const auto & points = tmpl.value("points", nlohmann::json::array());
      Pose3 template_pose;
      if (points.is_array() && pose_from_json(tmpl.value("pose", nlohmann::json()), template_pose)) {
        for (const auto & point : points) {
          if (point.is_array() && point.size() >= 2) {
            template_.emplace_back(point[0].get<double>(), point[1].get<double>());
          }
        }
        template_pose_ = template_pose;
        RCLCPP_INFO(get_logger(), "dock template loaded: %zu points", template_.size());
      } else {
        template_.clear();
        template_pose_.reset();
        RCLCPP_WARN(get_logger(), "charge dock config has no laser template");
      }

      Pose3 docked_pose;
      if (pose_from_json(cfg.value("docked_pose", nlohmann::json()), docked_pose)) {
        docked_pose_ = docked_pose;
        RCLCPP_INFO(
          get_logger(), "docked pose loaded: %.3f %.3f %.3f",
          docked_pose[0], docked_pose[1], docked_pose[2]);
      }
    } catch (const std::exception & e) {
      RCLCPP_ERROR(get_logger(), "load dock config failed: %s", e.what());
    }
  }

  std::string config_path_;
  double abort_angle_{0.0349};
  double max_rotate_speed_{0.3};
  double forward_speed_{0.08};
  double backward_speed_{-0.07};
  double chargedis_threshold_{0.4};
  double abort_threshold_{0.07};
  double abort_distance_{0.5};
  int final_stall_ticks_{120};
  double charge_timeout_{180.0};
  double undock_distance_{0.5};
  double undock_speed_{0.15};
  double undock_max_distance_{0.6};
  double search_timeout_{30.0};
  double search_rotate_speed_{0.3};
  double icp_rms_threshold_{0.05};
  double icp_inlier_ratio_{0.5};
  double reverse_kp_yaw_{1.5};
  double reverse_kp_lat_{8.0};
  double reverse_lateral_tolerance_{0.04};
  double final_slow_distance_{0.25};
  double final_slow_speed_{-0.03};
  double reverse_max_omega_{0.5};

  bool dock_valid_{false};
  bool robot_valid_{false};
  bool odom_valid_{false};
  Pose3 robot_{0.0, 0.0, 0.0};
  Pose3 odom_{0.0, 0.0, 0.0};
  Pose3 dock_{0.0, 0.0, 0.0};
  Pose3 pre_dock_{0.0, 0.0, 0.0};
  std::optional<Pose3> docked_pose_;
  std::vector<Vec2> template_;
  std::optional<Pose3> template_pose_;
  std::optional<std::string> loaded_map_name_;

  int charge_status_{0};
  sensor_msgs::msg::LaserScan::ConstSharedPtr scan_;

  double twist_lin_{0.0};
  double twist_ang_{0.0};
  bool xy_reached_{false};
  bool yaw_reached_{false};
  bool notpermit_back_{false};
  bool approach_done_{false};
  int progress_count_{0};
  double distance_baseline_{0.0};
  int distance_increase_count_{0};
  double last_distance_{0.0};

  bool active_{false};
  bool undocking_{false};
  bool charging_{false};
  bool finished_{false};
  bool failed_{false};
  std::string failure_reason_;
  bool searching_{false};
  int search_count_{0};
  std::optional<rclcpp::Time> search_started_at_;
  bool icp_attempted_{false};
  std::optional<Pose3> pose_correction_;
  std::optional<Pose3> final_start_pose_;
  std::optional<Pose3> final_start_odom_;
  std::optional<rclcpp::Time> started_at_;

  double undock_lin_{0.0};
  std::optional<Pose3> undock_start_;
  std::optional<rclcpp::Time> undock_started_at_;

  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_pub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr pose_sub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diag_sub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr start_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr cancel_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr undock_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr calibrate_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr calibrate_docked_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr reload_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr get_dock_srv_;
  rclcpp::TimerBase::SharedPtr control_timer_;
  rclcpp::TimerBase::SharedPtr map_timer_;
};

}  // namespace feedbot_docking

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<feedbot_docking::ChargeDockNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
