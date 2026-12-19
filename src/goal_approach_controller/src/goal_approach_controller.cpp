// goal_approach_controller.cpp
// Nav2控制器wrapper：在接近目标时限制线速度，防止高速冲过目标点
// 原理：路径畅通时本wrapper沿路径弧长选择前瞻点并做终点制动；检测到路径
//       前方有障碍时交还内部控制器（MPPI）进行绕障，避免覆盖其避障方向。

#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include "nav2_core/controller.hpp"
#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "nav2_util/node_utils.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "pluginlib/class_loader.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2/time.h"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/buffer.h"

namespace goal_approach_controller
{

class GoalApproachController : public nav2_core::Controller
{
public:
  GoalApproachController() = default;
  ~GoalApproachController() override = default;

  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
    std::string name,
    std::shared_ptr<tf2_ros::Buffer> tf,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override
  {
    auto node = parent.lock();
    logger_ = node->get_logger();
    tf_buffer_ = tf;
    costmap_ros_ = costmap_ros;

    // 声明本wrapper的参数
    nav2_util::declare_parameter_if_not_declared(
      node, name + ".inner_plugin",
      rclcpp::ParameterValue("nav2_mppi_controller::MPPIController"));
    nav2_util::declare_parameter_if_not_declared(
      node, name + ".approach_distance",
      rclcpp::ParameterValue(1.5));
    nav2_util::declare_parameter_if_not_declared(
      node, name + ".approach_velocity",
      rclcpp::ParameterValue(0.5));
    nav2_util::declare_parameter_if_not_declared(
      node, name + ".approach_deceleration",
      rclcpp::ParameterValue(0.8));
    nav2_util::declare_parameter_if_not_declared(
      node, name + ".braking_margin",
      rclcpp::ParameterValue(0.0));
    nav2_util::declare_parameter_if_not_declared(
      node, name + ".goal_tolerance",
      rclcpp::ParameterValue(0.10));
    nav2_util::declare_parameter_if_not_declared(
      node, name + ".end_velocity",
      rclcpp::ParameterValue(0.15));
    nav2_util::declare_parameter_if_not_declared(
      node, name + ".path_lookahead_distance",
      rclcpp::ParameterValue(0.8));
    nav2_util::declare_parameter_if_not_declared(
      node, name + ".transform_tolerance",
      rclcpp::ParameterValue(0.5));
    nav2_util::declare_parameter_if_not_declared(
      node, name + ".use_clear_path_speed",
      rclcpp::ParameterValue(false));
    nav2_util::declare_parameter_if_not_declared(
      node, name + ".path_clear_cost_threshold",
      rclcpp::ParameterValue(200));
    nav2_util::declare_parameter_if_not_declared(
      node, name + ".obstacle_lookahead_distance",
      rclcpp::ParameterValue(0.0));

    std::string inner_plugin_type;
    node->get_parameter(name + ".inner_plugin", inner_plugin_type);
    node->get_parameter(name + ".approach_distance", approach_distance_);
    node->get_parameter(name + ".approach_velocity", approach_velocity_);
    node->get_parameter(name + ".approach_deceleration", approach_deceleration_);
    node->get_parameter(name + ".braking_margin", braking_margin_);
    node->get_parameter(name + ".goal_tolerance", goal_tolerance_);
    node->get_parameter(name + ".end_velocity", end_velocity_);
    node->get_parameter(name + ".path_lookahead_distance", path_lookahead_distance_);
    node->get_parameter(name + ".transform_tolerance", transform_tolerance_);
    node->get_parameter(name + ".use_clear_path_speed", use_clear_path_speed_);
    node->get_parameter(
      name + ".path_clear_cost_threshold", path_clear_cost_threshold_);
    node->get_parameter(
      name + ".obstacle_lookahead_distance", obstacle_lookahead_distance_);

    // 通过pluginlib加载内部控制器
    loader_ = std::make_unique<pluginlib::ClassLoader<nav2_core::Controller>>(
      "nav2_core", "nav2_core::Controller");
    inner_controller_ = loader_->createUniqueInstance(inner_plugin_type);
    inner_controller_->configure(parent, name, tf, costmap_ros);

    RCLCPP_INFO(
      logger_,
      "GoalApproachController: 包装 [%s], approach_distance=%.2f m, approach_velocity=%.2f m/s, "
      "approach_deceleration=%.2f m/s^2, braking_margin=%.2f m, goal_tolerance=%.2f m, "
      "end_velocity=%.2f m/s, path_lookahead_distance=%.2f m, "
      "use_clear_path_speed=%s, path_clear_cost_threshold=%d, "
      "obstacle_lookahead_distance=%.2f m",
      inner_plugin_type.c_str(), approach_distance_, approach_velocity_,
      approach_deceleration_, braking_margin_, goal_tolerance_, end_velocity_,
      path_lookahead_distance_, use_clear_path_speed_ ? "true" : "false",
      path_clear_cost_threshold_, obstacle_lookahead_distance_);
  }

  void cleanup() override
  {
    inner_controller_->cleanup();
  }

  void activate() override
  {
    inner_controller_->activate();
  }

  void deactivate() override
  {
    inner_controller_->deactivate();
  }

  void setPlan(const nav_msgs::msg::Path & path) override
  {
    path_ = path;
    if (!path.poses.empty()) {
      goal_ = path.poses.back();
      RCLCPP_INFO(
        logger_, "Received path in %s with %zu poses, goal=(%.3f, %.3f)",
        path_.header.frame_id.c_str(), path_.poses.size(),
        goal_.pose.position.x, goal_.pose.position.y);
    }
    inner_controller_->setPlan(path);
  }

  geometry_msgs::msg::TwistStamped computeVelocityCommands(
    const geometry_msgs::msg::PoseStamped & pose,
    const geometry_msgs::msg::Twist & velocity,
    nav2_core::GoalChecker * goal_checker) override
  {
    auto cmd = inner_controller_->computeVelocityCommands(pose, velocity, goal_checker);

    const std::string path_frame = path_.header.frame_id.empty() ?
      goal_.header.frame_id : path_.header.frame_id;
    if (path_.poses.empty() || path_frame.empty()) {
      return cmd;
    }

    const std::string base_frame = costmap_ros_->getBaseFrameID();
    geometry_msgs::msg::TransformStamped base_in_path;
    try {
      base_in_path = tf_buffer_->lookupTransform(
        path_frame, base_frame, pose.header.stamp,
        tf2::durationFromSec(transform_tolerance_));
    } catch (const tf2::TransformException & ex) {
      RCLCPP_WARN_THROTTLE(
        logger_, *node_clock_, 2000,
        "Robot pose transform failed: %s", ex.what());
      return cmd;
    }

    const double robot_x = base_in_path.transform.translation.x;
    const double robot_y = base_in_path.transform.translation.y;
    const size_t pose_count = path_.poses.size();

    // 先求机器人在路径折线上的投影位置和弧长，再从该位置向前取前瞻点，
    // 避免机器人超过旧路径起点后选中身后的路径点。
    std::vector<double> cumulative_lengths(pose_count, 0.0);
    for (size_t i = 1; i < pose_count; ++i) {
      const auto & previous = path_.poses[i - 1].pose.position;
      const auto & current = path_.poses[i].pose.position;
      cumulative_lengths[i] = cumulative_lengths[i - 1] +
        std::hypot(current.x - previous.x, current.y - previous.y);
    }

    double projected_arc_length = 0.0;
    if (pose_count > 1) {
      double closest_distance_sq = std::numeric_limits<double>::infinity();
      for (size_t i = 0; i + 1 < pose_count; ++i) {
        const auto & start = path_.poses[i].pose.position;
        const auto & end = path_.poses[i + 1].pose.position;
        const double segment_x = end.x - start.x;
        const double segment_y = end.y - start.y;
        const double segment_length_sq =
          segment_x * segment_x + segment_y * segment_y;
        const double segment_length = std::sqrt(segment_length_sq);
        const double projection = segment_length_sq > 1e-12 ?
          std::clamp(
          ((robot_x - start.x) * segment_x +
          (robot_y - start.y) * segment_y) / segment_length_sq,
          0.0, 1.0) : 0.0;
        const double closest_x = start.x + projection * segment_x;
        const double closest_y = start.y + projection * segment_y;
        const double distance_sq =
          (robot_x - closest_x) * (robot_x - closest_x) +
          (robot_y - closest_y) * (robot_y - closest_y);
        if (distance_sq < closest_distance_sq) {
          closest_distance_sq = distance_sq;
          projected_arc_length =
            cumulative_lengths[i] + projection * segment_length;
        }
      }
    }

    const double total_length = cumulative_lengths.back();
    const double lookahead_arc_length = std::min(
      projected_arc_length + std::max(0.0, path_lookahead_distance_),
      total_length);

    const auto pose_on_path = [&](double arc_length) {
        geometry_msgs::msg::PoseStamped pose_in_path;
        if (arc_length >= total_length - 1e-6 || pose_count == 1) {
          pose_in_path = path_.poses.back();
        } else {
          const auto upper = std::upper_bound(
            cumulative_lengths.begin(), cumulative_lengths.end(), arc_length);
          const size_t end_index = static_cast<size_t>(
            std::distance(cumulative_lengths.begin(), upper));
          const size_t start_index = end_index > 0 ? end_index - 1 : 0;
          const double start_length = cumulative_lengths[start_index];
          const double end_length = cumulative_lengths[end_index];
          const double ratio = end_length > start_length ?
            (arc_length - start_length) / (end_length - start_length) : 0.0;

          const auto & start_pose = path_.poses[start_index];
          const auto & end_pose = path_.poses[end_index];
          pose_in_path = start_pose;
          pose_in_path.pose.position.x =
            start_pose.pose.position.x +
            ratio * (end_pose.pose.position.x - start_pose.pose.position.x);
          pose_in_path.pose.position.y =
            start_pose.pose.position.y +
            ratio * (end_pose.pose.position.y - start_pose.pose.position.y);
        }

        pose_in_path.header.frame_id = path_frame;
        pose_in_path.header.stamp = pose.header.stamp;
        pose_in_path.pose.position.z = 0.0;
        return pose_in_path;
      };

    geometry_msgs::msg::PoseStamped lookahead_in_path =
      pose_on_path(lookahead_arc_length);

    const auto pose_at_or_beyond_path = [&](double arc_length) {
        if (arc_length <= total_length + 1e-6) {
          return pose_on_path(std::min(arc_length, total_length));
        }

        geometry_msgs::msg::PoseStamped extended_pose = path_.poses.back();
        double tangent_x = 0.0;
        double tangent_y = 0.0;
        if (pose_count > 1) {
          const auto & previous = path_.poses[pose_count - 2].pose.position;
          const auto & last = path_.poses.back().pose.position;
          tangent_x = last.x - previous.x;
          tangent_y = last.y - previous.y;
        }
        double tangent_length = std::hypot(tangent_x, tangent_y);
        if (tangent_length < 1e-6) {
          tangent_x = path_.poses.back().pose.position.x - robot_x;
          tangent_y = path_.poses.back().pose.position.y - robot_y;
          tangent_length = std::hypot(tangent_x, tangent_y);
        }
        if (tangent_length > 1e-6) {
          const double extension = arc_length - total_length;
          extended_pose.pose.position.x += tangent_x / tangent_length * extension;
          extended_pose.pose.position.y += tangent_y / tangent_length * extension;
        }
        extended_pose.header.frame_id = path_frame;
        extended_pose.header.stamp = pose.header.stamp;
        extended_pose.pose.position.z = 0.0;
        return extended_pose;
      };

    geometry_msgs::msg::PoseStamped goal_candidate = goal_;
    goal_candidate.header.frame_id = path_frame;
    goal_candidate.header.stamp = pose.header.stamp;

    geometry_msgs::msg::PoseStamped lookahead_pose;
    geometry_msgs::msg::PoseStamped goal_in_base;
    try {
      tf_buffer_->transform(
        lookahead_in_path, lookahead_pose, base_frame,
        tf2::durationFromSec(transform_tolerance_));
      tf_buffer_->transform(
        goal_candidate, goal_in_base, base_frame,
        tf2::durationFromSec(transform_tolerance_));
    } catch (const tf2::TransformException & ex) {
      RCLCPP_WARN_THROTTLE(
        logger_, *node_clock_, 2000,
        "Goal or lookahead transform failed: %s", ex.what());
      return cmd;
    }

    lookahead_pose.pose.position.z = 0.0;
    goal_in_base.pose.position.z = 0.0;

    const double goal_distance =
      std::hypot(goal_in_base.pose.position.x, goal_in_base.pose.position.y);
    const double direction_dx = lookahead_pose.pose.position.x;
    const double direction_dy = lookahead_pose.pose.position.y;
    double direction_length = std::hypot(direction_dx, direction_dy);
    double speed = std::hypot(cmd.twist.linear.x, cmd.twist.linear.y);

    bool path_clear = false;
    bool has_obstacle = false;
    double obstacle_clearance = std::numeric_limits<double>::infinity();
    const double scan_distance = std::max(
      use_clear_path_speed_ ? path_lookahead_distance_ : 0.0,
      obstacle_lookahead_distance_);
    if (scan_distance > 1e-3) {
      const std::string costmap_frame = costmap_ros_->getGlobalFrameID();
      geometry_msgs::msg::TransformStamped path_to_costmap;
      bool transform_ok = true;
      try {
        if (path_frame == costmap_frame) {
          path_to_costmap.header.frame_id = costmap_frame;
          path_to_costmap.child_frame_id = path_frame;
          path_to_costmap.transform.rotation.w = 1.0;
        } else {
          path_to_costmap = tf_buffer_->lookupTransform(
            costmap_frame, path_frame, pose.header.stamp,
            tf2::durationFromSec(transform_tolerance_));
        }
      } catch (const tf2::TransformException & ex) {
        transform_ok = false;
        RCLCPP_WARN_THROTTLE(
          logger_, *node_clock_, 2000,
          "Path clearance transform failed: %s", ex.what());
      }

      if (transform_ok) {
        const auto * costmap = costmap_ros_->getCostmap();
        constexpr double kSampleStep = 0.10;
        const int sample_count = std::max(
          1, static_cast<int>(std::ceil(scan_distance / kSampleStep)));
        path_clear = use_clear_path_speed_;
        for (int i = 1; i <= sample_count; ++i) {
          const double distance_ahead = std::min(
            scan_distance, static_cast<double>(i) * kSampleStep);
          const auto sample_in_path =
            pose_at_or_beyond_path(projected_arc_length + distance_ahead);
          geometry_msgs::msg::PointStamped point_in_path;
          geometry_msgs::msg::PointStamped point_in_costmap;
          point_in_path.header = sample_in_path.header;
          point_in_path.point = sample_in_path.pose.position;
          tf2::doTransform(point_in_path, point_in_costmap, path_to_costmap);

          unsigned int map_x = 0;
          unsigned int map_y = 0;
          if (!costmap->worldToMap(
              point_in_costmap.point.x, point_in_costmap.point.y, map_x, map_y) ||
            static_cast<int>(costmap->getCost(map_x, map_y)) >=
            path_clear_cost_threshold_)
          {
            has_obstacle = true;
            obstacle_clearance = distance_ahead;
            if (use_clear_path_speed_ &&
              distance_ahead <= path_lookahead_distance_)
            {
              path_clear = false;
            }
            break;
          }
        }
      }
    }

    // 路径前方一旦检测到障碍，就完整交还MPPI。
    // wrapper沿原路径选择前瞻点，会覆盖MPPI提前选出的绕障方向；如果等到障碍
    // 进入 path_lookahead_distance 才交还，2m/s下只剩约0.6s，避障明显偏晚。
    if (has_obstacle && goal_distance > goal_tolerance_) {
      RCLCPP_INFO_THROTTLE(
        logger_, *node_clock_, 1000,
        "Obstacle %.2f m ahead: handing steering to inner controller for detour",
        obstacle_clearance);
      return cmd;
    }

    double target_speed = speed;
    bool has_speed_target = false;
    if (goal_distance < approach_distance_) {
      has_speed_target = true;
      if (goal_distance <= goal_tolerance_) {
        target_speed = 0.0;
      } else {
        // braking_margin 用于覆盖控制周期、底盘响应和定位更新延迟，提前开始制动
        const double remaining = std::max(
          0.0, goal_distance - goal_tolerance_ - std::max(0.0, braking_margin_));
        const double braking_speed = std::sqrt(
          end_velocity_ * end_velocity_ +
          2.0 * std::max(0.0, approach_deceleration_) * remaining);
        target_speed = std::min(approach_velocity_, braking_speed);
      }
    }
    if (has_obstacle) {
      has_speed_target = true;
      const double obstacle_remaining = std::max(
        0.0, obstacle_clearance - std::max(0.0, braking_margin_));
      const double obstacle_speed = std::max(
        std::max(end_velocity_, 0.2),
        std::sqrt(
          end_velocity_ * end_velocity_ +
          2.0 * std::max(0.0, approach_deceleration_) * obstacle_remaining));
      target_speed = std::min(target_speed, obstacle_speed);
    }
    if (has_speed_target) {
      if (use_clear_path_speed_ && path_clear) {
        // 路径前方无障碍时按连续速度曲线巡航，避免MPPI低速采样把机器人困在底盘死区附近
        speed = target_speed;
      } else {
        speed = std::min(speed, target_speed);
      }
    }

    if (direction_length > 1e-3) {
      const double direct_angle = std::atan2(
        goal_.pose.position.y - robot_y,
        goal_.pose.position.x - robot_x);
      RCLCPP_INFO_THROTTLE(
        logger_, *node_clock_, 1000,
        "%s in %s: pos=(%.3f, %.3f), yaw=%.1f deg; "
        "direct goal angle=%.1f deg",
        base_frame.c_str(), path_frame.c_str(),
        robot_x, robot_y,
        tf2::getYaw(base_in_path.transform.rotation) * 180.0 / M_PI,
        direct_angle * 180.0 / M_PI);
      RCLCPP_INFO_THROTTLE(
        logger_, *node_clock_, 1000,
        "Path direction in %s: goal=(%.3f, %.3f) d=%.3f, "
        "lookahead=(%.3f, %.3f) d=%.3f, angle=%.1f deg, speed=%.3f m/s, "
        "target=%.3f m/s, clear=%s",
        base_frame.c_str(),
        goal_in_base.pose.position.x, goal_in_base.pose.position.y,
        goal_distance,
        lookahead_pose.pose.position.x, lookahead_pose.pose.position.y,
        std::hypot(lookahead_pose.pose.position.x, lookahead_pose.pose.position.y),
        std::atan2(direction_dy, direction_dx) * 180.0 / M_PI,
        speed, target_speed, path_clear ? "true" : "false");

      cmd.twist.linear.x = speed * direction_dx / direction_length;
      cmd.twist.linear.y = speed * direction_dy / direction_length;
      cmd.twist.angular.z = 0.0;
    } else {
      cmd.twist.linear.x = 0.0;
      cmd.twist.linear.y = 0.0;
      cmd.twist.angular.z = 0.0;
    }

    return cmd;
  }

  void setSpeedLimit(const double & speed_limit, const bool & percentage) override
  {
    inner_controller_->setSpeedLimit(speed_limit, percentage);
  }

private:
  pluginlib::UniquePtr<nav2_core::Controller> inner_controller_;
  std::unique_ptr<pluginlib::ClassLoader<nav2_core::Controller>> loader_;
  rclcpp::Logger logger_{rclcpp::get_logger("goal_approach_controller")};
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros_;
  std::shared_ptr<rclcpp::Clock> node_clock_{std::make_shared<rclcpp::Clock>()};
  nav_msgs::msg::Path path_;
  geometry_msgs::msg::PoseStamped goal_;
  double approach_distance_{1.5};
  double approach_velocity_{0.5};
  double approach_deceleration_{0.8};
  double braking_margin_{0.0};
  double goal_tolerance_{0.10};
  double end_velocity_{0.15};
  double path_lookahead_distance_{0.8};
  double transform_tolerance_{0.5};
  bool use_clear_path_speed_{false};
  int path_clear_cost_threshold_{200};
  double obstacle_lookahead_distance_{0.0};
};

}  // namespace goal_approach_controller

PLUGINLIB_EXPORT_CLASS(
  goal_approach_controller::GoalApproachController,
  nav2_core::Controller)
