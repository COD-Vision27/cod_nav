#include "fake_vel_transform/fake_vel_transform.hpp"

#include <algorithm>
#include <cmath>

#include <tf2/utils.h>

#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

namespace fake_vel_transform
{
FakeVelTransform::FakeVelTransform(const rclcpp::NodeOptions & options)
: Node("fake_vel_transform", options)
{
  RCLCPP_INFO(get_logger(), "Start FakeVelTransform!");

  this->declare_parameter<std::string>("robot_base_frame", "base_link");
  this->declare_parameter<std::string>("fake_robot_base_frame", "base_link_fake");
  this->declare_parameter<std::string>("odom_topic", "Odometry");
  this->declare_parameter<std::string>("input_cmd_vel_topic", "cmd_vel");
  this->declare_parameter<std::string>("output_cmd_vel_topic", "aft_cmd_vel");
  this->declare_parameter<float>("spin_speed", 0.0);
  this->declare_parameter<double>("min_linear_speed", 0.015);
  this->declare_parameter<double>("max_steer_rate", 3.141592653589793);
  this->declare_parameter<double>("linear_speed_filter_alpha", 0.35);
  this->declare_parameter<double>("zero_command_hold_duration", 0.15);
  this->declare_parameter<double>("nav_heading_offset", 0.0);

  this->get_parameter("robot_base_frame", robot_base_frame_);
  this->get_parameter("odom_topic", odom_topic_);
  this->get_parameter("fake_robot_base_frame", fake_robot_base_frame_);
  this->get_parameter("input_cmd_vel_topic", input_cmd_vel_topic_);
  this->get_parameter("output_cmd_vel_topic", output_cmd_vel_topic_);
  this->get_parameter("spin_speed", spin_speed_);
  this->get_parameter("min_linear_speed", min_linear_speed_);
  this->get_parameter("max_steer_rate", max_steer_rate_);
  this->get_parameter("linear_speed_filter_alpha", linear_speed_filter_alpha_);
  this->get_parameter("zero_command_hold_duration", zero_command_hold_duration_);
  this->get_parameter("nav_heading_offset", nav_heading_offset_);

  tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

  cmd_vel_chassis_pub_ =
    this->create_publisher<geometry_msgs::msg::Twist>(output_cmd_vel_topic_, 1);

  cmd_vel_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
    input_cmd_vel_topic_, 1,
    std::bind(&FakeVelTransform::cmdVelCallback, this, std::placeholders::_1));
  odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
    odom_topic_, 10, std::bind(&FakeVelTransform::odomCallback, this, std::placeholders::_1));
}

void FakeVelTransform::odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg)
{
  current_robot_base_angle_ = tf2::getYaw(msg->pose.pose.orientation);

  geometry_msgs::msg::TransformStamped t;
  t.header.stamp = msg->header.stamp;
  t.header.frame_id = robot_base_frame_;
  t.child_frame_id = fake_robot_base_frame_;
  tf2::Quaternion q;
  q.setRPY(0, 0, -current_robot_base_angle_);
  t.transform.rotation = tf2::toMsg(q);
  tf_broadcaster_->sendTransform(t);
}

// Transform the velocity from `robot_base_frame` to `fake_robot_base_frame`
void FakeVelTransform::cmdVelCallback(const geometry_msgs::msg::Twist::SharedPtr msg)
{
  float angle_diff = current_robot_base_angle_;

  geometry_msgs::msg::Twist aft_tf_vel;
  aft_tf_vel.angular.z = spin_speed_;
  const double vx_body =
    msg->linear.x * cos(angle_diff) + msg->linear.y * sin(angle_diff);
  const double vy_body =
    -msg->linear.x * sin(angle_diff) + msg->linear.y * cos(angle_diff);
  const double target_speed = std::hypot(vx_body, vy_body);
  const double target_angle =
    std::atan2(vy_body, vx_body) + nav_heading_offset_;

  const auto now = std::chrono::steady_clock::now();
  double dt = 0.033;
  if (has_controlled_direction_) {
    dt = std::chrono::duration<double>(now - last_cmd_time_).count();
    dt = std::clamp(dt, 0.005, 0.1);
  }

  if (target_speed < min_linear_speed_) {
    const double time_since_motion =
      std::chrono::duration<double>(now - last_motion_cmd_time_).count();
    if (!has_controlled_direction_ ||
      time_since_motion >= zero_command_hold_duration_)
    {
      controlled_speed_ = 0.0;
      has_controlled_direction_ = false;
    }
  } else {
    last_motion_cmd_time_ = now;
    if (!has_controlled_direction_) {
      controlled_angle_ = target_angle;
      controlled_speed_ = target_speed;
      has_controlled_direction_ = true;
    } else {
      const double angle_error =
        std::atan2(std::sin(target_angle - controlled_angle_),
                   std::cos(target_angle - controlled_angle_));
      const double max_angle_step = max_steer_rate_ * dt;
      controlled_angle_ += std::clamp(angle_error, -max_angle_step, max_angle_step);

      const double alpha = std::clamp(linear_speed_filter_alpha_, 0.0, 1.0);
      controlled_speed_ += alpha * (target_speed - controlled_speed_);
    }
  }

  aft_tf_vel.linear.x = controlled_speed_ * std::cos(controlled_angle_);
  aft_tf_vel.linear.y = controlled_speed_ * std::sin(controlled_angle_);
  last_cmd_time_ = now;

  if (target_speed >= min_linear_speed_) {
    RCLCPP_INFO_THROTTLE(
      get_logger(), *get_clock(), 1000,
      "Velocity transform: fake_cmd=(%.3f, %.3f) angle=%.1f deg, "
      "odom_yaw=%.1f deg, body_target=(%.3f, %.3f) angle=%.1f deg, "
      "output=(%.3f, %.3f) angle=%.1f deg",
      msg->linear.x, msg->linear.y,
      std::atan2(msg->linear.y, msg->linear.x) * 180.0 / M_PI,
      angle_diff * 180.0 / M_PI,
      vx_body, vy_body, target_angle * 180.0 / M_PI,
      aft_tf_vel.linear.x, aft_tf_vel.linear.y,
      controlled_angle_ * 180.0 / M_PI);
  }

  cmd_vel_chassis_pub_->publish(aft_tf_vel);
}

}  // namespace fake_vel_transform

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(fake_vel_transform::FakeVelTransform)
