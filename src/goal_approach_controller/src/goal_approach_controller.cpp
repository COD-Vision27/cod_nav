// goal_approach_controller.cpp
// Nav2控制器wrapper：在接近目标时限制线速度，防止高速冲过目标点
// 原理：透明代理内部控制器（如MPPI），仅在距目标 < approach_distance 时
//       将合速度钳位到 approach_velocity

#include <algorithm>
#include <cmath>
#include <memory>
#include <string>

#include "nav2_core/controller.hpp"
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
      node, name + ".direct_approach_distance",
      rclcpp::ParameterValue(0.5));
    nav2_util::declare_parameter_if_not_declared(
      node, name + ".direct_approach_kp",
      rclcpp::ParameterValue(1.0));
    nav2_util::declare_parameter_if_not_declared(
      node, name + ".path_lookahead_distance",
      rclcpp::ParameterValue(0.8));
    nav2_util::declare_parameter_if_not_declared(
      node, name + ".transform_tolerance",
      rclcpp::ParameterValue(0.5));

    std::string inner_plugin_type;
    node->get_parameter(name + ".inner_plugin", inner_plugin_type);
    node->get_parameter(name + ".approach_distance", approach_distance_);
    node->get_parameter(name + ".approach_velocity", approach_velocity_);
    node->get_parameter(name + ".direct_approach_distance", direct_approach_distance_);
    node->get_parameter(name + ".direct_approach_kp", direct_approach_kp_);
    node->get_parameter(name + ".path_lookahead_distance", path_lookahead_distance_);
    node->get_parameter(name + ".transform_tolerance", transform_tolerance_);

    // 通过pluginlib加载内部控制器
    loader_ = std::make_unique<pluginlib::ClassLoader<nav2_core::Controller>>(
      "nav2_core", "nav2_core::Controller");
    inner_controller_ = loader_->createUniqueInstance(inner_plugin_type);
    inner_controller_->configure(parent, name, tf, costmap_ros);

    RCLCPP_INFO(
      logger_,
      "GoalApproachController: 包装 [%s], approach_distance=%.2f m, approach_velocity=%.2f m/s, "
      "direct_approach_distance=%.2f m, direct_approach_kp=%.2f",
      inner_plugin_type.c_str(), approach_distance_, approach_velocity_,
      direct_approach_distance_, direct_approach_kp_);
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

    if (path_.poses.empty()) {
      return cmd;
    }

    const std::string base_frame = costmap_ros_->getBaseFrameID();
    geometry_msgs::msg::PoseStamped lookahead_pose;
    geometry_msgs::msg::PoseStamped goal_in_base;
    bool found_lookahead = false;

    for (const auto & path_pose : path_.poses) {
      geometry_msgs::msg::PoseStamped candidate = path_pose;
      if (candidate.header.frame_id.empty()) {
        candidate.header.frame_id = path_.header.frame_id;
      }
      candidate.header.stamp = pose.header.stamp;

      geometry_msgs::msg::PoseStamped transformed;
      try {
        tf_buffer_->transform(
          candidate, transformed, base_frame,
          tf2::durationFromSec(transform_tolerance_));
      } catch (const tf2::TransformException & ex) {
        RCLCPP_WARN_THROTTLE(
          logger_, *node_clock_, 2000,
          "Path direction transform failed: %s", ex.what());
        continue;
      }

      transformed.pose.position.z = 0.0;
      goal_in_base = transformed;
      const double path_distance =
        std::hypot(transformed.pose.position.x, transformed.pose.position.y);
      if (!found_lookahead && path_distance >= path_lookahead_distance_) {
        lookahead_pose = transformed;
        found_lookahead = true;
        break;
      }
    }

    if (!found_lookahead) {
      lookahead_pose = goal_in_base;
    }

    const double goal_distance =
      std::hypot(goal_in_base.pose.position.x, goal_in_base.pose.position.y);
    double direction_dx = lookahead_pose.pose.position.x;
    double direction_dy = lookahead_pose.pose.position.y;
    double direction_length = std::hypot(direction_dx, direction_dy);
    double speed = std::hypot(cmd.twist.linear.x, cmd.twist.linear.y);

    if (goal_distance < direct_approach_distance_) {
      direction_dx = goal_in_base.pose.position.x;
      direction_dy = goal_in_base.pose.position.y;
      direction_length = goal_distance;
      speed = std::min(approach_velocity_, goal_distance * direct_approach_kp_);
    } else if (goal_distance < approach_distance_) {
      speed = std::min(speed, approach_velocity_);
    }

    if (direction_length > 1e-3) {
      try {
        const auto base_in_path = tf_buffer_->lookupTransform(
          path_.header.frame_id, "base_link", pose.header.stamp,
          tf2::durationFromSec(transform_tolerance_));
        const auto & base_position = base_in_path.transform.translation;
        const double direct_angle = std::atan2(
          goal_.pose.position.y - base_position.y,
          goal_.pose.position.x - base_position.x);
        RCLCPP_INFO_THROTTLE(
          logger_, *node_clock_, 1000,
          "base_link in %s: pos=(%.3f, %.3f), yaw=%.1f deg; "
          "direct goal angle=%.1f deg",
          path_.header.frame_id.c_str(),
          base_position.x, base_position.y,
          tf2::getYaw(base_in_path.transform.rotation) * 180.0 / M_PI,
          direct_angle * 180.0 / M_PI);
      } catch (const tf2::TransformException & ex) {
        RCLCPP_WARN_THROTTLE(
          logger_, *node_clock_, 2000,
          "Robot pose diagnostics transform failed: %s", ex.what());
      }
      RCLCPP_INFO_THROTTLE(
        logger_, *node_clock_, 1000,
        "Path direction in %s: goal=(%.3f, %.3f) d=%.3f, "
        "lookahead=(%.3f, %.3f) d=%.3f, angle=%.1f deg, speed=%.3f m/s",
        base_frame.c_str(),
        goal_in_base.pose.position.x, goal_in_base.pose.position.y,
        goal_distance,
        lookahead_pose.pose.position.x, lookahead_pose.pose.position.y,
        std::hypot(lookahead_pose.pose.position.x, lookahead_pose.pose.position.y),
        std::atan2(direction_dy, direction_dx) * 180.0 / M_PI,
        speed);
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
  double direct_approach_distance_{0.5};
  double direct_approach_kp_{1.0};
  double path_lookahead_distance_{0.8};
  double transform_tolerance_{0.5};
};

}  // namespace goal_approach_controller

PLUGINLIB_EXPORT_CLASS(
  goal_approach_controller::GoalApproachController,
  nav2_core::Controller)
