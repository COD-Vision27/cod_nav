/**
 * This file is part of Small Point-LIO, an advanced Point-LIO algorithm implementation.
 * Copyright (C) 2025  Yingjie Huang
 * Licensed under the MIT License. See License.txt in the project root for license information.
 */

#include "small_point_lio_node.hpp"
#include "io/pcd_io.h"
#include "lidar_adapter/custom_mid360_driver.h"
#include "lidar_adapter/livox_custom_msg.h"
#include "lidar_adapter/livox_pointcloud2.h"
#include "lidar_adapter/unitree_lidar.h"
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

namespace small_point_lio {

    SmallPointLioNode::SmallPointLioNode(const rclcpp::NodeOptions &options)
        : Node("small_point_lio", options) {
        std::string lidar_topic = declare_parameter<std::string>("lidar_topic");
        std::string imu_topic = declare_parameter<std::string>("imu_topic");
        std::string lidar_type = declare_parameter<std::string>("lidar_type");
        std::string lidar_frame = declare_parameter<std::string>("lidar_frame");
        std::string base_frame = declare_parameter<std::string>("base_frame", "base_link");
        bool save_pcd = declare_parameter<bool>("save_pcd");
        // 仿真里 odom->baselink 由 rmu_gazebo_simulator/odom_to_tf.py 统一发布（带 zero_on_start
        // 和 /initialpose 对齐），本节点再发一份会和它抢同一条 TF 边，两个值相差一个常量
        // 安装俯仰角，tf2 在两者之间插值 -> odom 系反复倾斜 15°，地面点被抬到
        // min_obstacle_height 之上，表现为“一动就把地面扫成障碍物”。仿真侧置 false。
        bool publish_tf = declare_parameter<bool>("publish_tf", true);
        small_point_lio = std::make_unique<small_point_lio::SmallPointLio>(*this);
        odometry_publisher = create_publisher<nav_msgs::msg::Odometry>("/Odometry", 1000);
        pointcloud_publisher = create_publisher<sensor_msgs::msg::PointCloud2>("/cloud_registered", 1000);
        tf_broadcaster = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
        tf_buffer = std::make_unique<tf2_ros::Buffer>(get_clock());
        tf_listener = std::make_shared<tf2_ros::TransformListener>(*tf_buffer);
        if (save_pcd) {
            pointcloud_mapping = std::make_unique<util::PointcloudMapping>(0.02);
        }
        map_save_trigger = create_service<std_srvs::srv::Trigger>(
                "map_save",
                [this, save_pcd, lidar_frame](const std_srvs::srv::Trigger::Request::SharedPtr req, std_srvs::srv::Trigger::Response::SharedPtr res) {
                    if (!save_pcd) {
                        res->success = false;
                        res->message = "pcd save is disabled";
                        RCLCPP_ERROR(rclcpp::get_logger("small_point_lio"), "pcd save is disabled");
                        return;
                    }
                    res->success = true;
                    RCLCPP_INFO(rclcpp::get_logger("small_point_lio"), "waiting for pcd saving ...");
                    auto pointcloud_to_save = std::make_shared<std::vector<Eigen::Vector3f>>();
                    *pointcloud_to_save = pointcloud_mapping->get_points();
                    std::thread([pointcloud_to_save, lidar_frame]() {
                        io::pcd::write_pcd(ROOT_DIR + "/pcd/scan.pcd", *pointcloud_to_save);
                        RCLCPP_INFO(rclcpp::get_logger("small_point_lio"), "save pcd success");
                    }).detach();
                });
        auto odom_alignment = std::make_shared<tf2::Transform>(tf2::Transform::getIdentity());
        auto odom_alignment_ready = std::make_shared<bool>(false);
        small_point_lio->set_odometry_callback([this, lidar_frame, base_frame, publish_tf, odom_alignment, odom_alignment_ready](const common::Odometry &odometry) {
            last_odometry = odometry;

            builtin_interfaces::msg::Time time_msg;
            time_msg.sec = std::floor(odometry.timestamp);
            time_msg.nanosec = static_cast<uint32_t>((odometry.timestamp - time_msg.sec) * 1e9);

            geometry_msgs::msg::TransformStamped transform_stamped;
            transform_stamped.header.stamp = time_msg;
            transform_stamped.header.frame_id = "odom";
            transform_stamped.child_frame_id = base_frame;
            geometry_msgs::msg::TransformStamped base_link_to_lidar_frame_transform;
            try {
                base_link_to_lidar_frame_transform = tf_buffer->lookupTransform(lidar_frame, base_frame, time_msg);
            } catch (tf2::TransformException &ex) {
                RCLCPP_ERROR(rclcpp::get_logger("small_point_lio"), "Failed to lookup transform from %s to %s: %s", base_frame.c_str(), lidar_frame.c_str(), ex.what());
                return;
            }
            tf2::Transform tf_lidar_odom_to_lidar_frame;
            tf_lidar_odom_to_lidar_frame.setOrigin(tf2::Vector3(odometry.position.x(), odometry.position.y(), odometry.position.z()));
            tf_lidar_odom_to_lidar_frame.setRotation(tf2::Quaternion(odometry.orientation.x(), odometry.orientation.y(), odometry.orientation.z(), odometry.orientation.w()));
            tf2::Transform tf_base_link_to_lidar_frame;
            tf2::fromMsg(base_link_to_lidar_frame_transform.transform, tf_base_link_to_lidar_frame);
            // lookupTransform(lidar, base) 得到的是 T_{lidar<-baselink}，
            // LIO 输出的 odometry 是 T_{odom<-lidar}，所以正确合成是
            //   T_{odom<-baselink} = T_{odom<-lidar} * T_{lidar<-baselink}
            tf2::Transform tf_odom_to_base_link = tf_lidar_odom_to_lidar_frame * tf_base_link_to_lidar_frame;

            // LIO 的 odom 轴跟随上电时的雷达姿态；Mid-360 倾斜安装时整个 odom
            // 会跟着倾斜，二维 local_costmap 的 XY 平面也就和地面有一个安装角。
            // 第一次拿到有效里程计时，把世界系绕原点转到“底盘水平、保持当前 yaw”的
            // 方向，后续里程计、TF 和点云都用这个同一修正，避免各话题互相错位。
            if (!*odom_alignment_ready) {
                double roll = 0.0, pitch = 0.0, yaw = 0.0;
                const tf2::Matrix3x3 raw_basis = tf_odom_to_base_link.getBasis();
                raw_basis.getRPY(roll, pitch, yaw);
                tf2::Quaternion level_yaw;
                level_yaw.setRPY(0.0, 0.0, yaw);
                odom_alignment->setBasis(tf2::Matrix3x3(level_yaw) * raw_basis.transpose());
                odom_alignment->setOrigin(tf2::Vector3(0.0, 0.0, 0.0));
                *odom_alignment_ready = true;
            }
            tf_odom_to_base_link = (*odom_alignment) * tf_odom_to_base_link;
            transform_stamped.transform = tf2::toMsg(tf_odom_to_base_link);

            nav_msgs::msg::Odometry odometry_msg;
            odometry_msg.header.stamp = time_msg;
            odometry_msg.header.frame_id = "odom";
            odometry_msg.child_frame_id = base_frame;
            odometry_msg.pose.pose.position.x = transform_stamped.transform.translation.x;
            odometry_msg.pose.pose.position.y = transform_stamped.transform.translation.y;
            odometry_msg.pose.pose.position.z = transform_stamped.transform.translation.z;
            odometry_msg.pose.pose.orientation.x = transform_stamped.transform.rotation.x;
            odometry_msg.pose.pose.orientation.y = transform_stamped.transform.rotation.y;
            odometry_msg.pose.pose.orientation.z = transform_stamped.transform.rotation.z;
            odometry_msg.pose.pose.orientation.w = transform_stamped.transform.rotation.w;

            // twist 必须填：MPPI 用 /Odometry 的 twist 作为当前车速（setSpeed / ConstraintCritic），
            // 全 0 会让控制器每个周期都以为车是静止的，高速下直接冲过目标点。
            // ESKF 的 velocity 在 world(odom) 系、omg 在雷达/IMU 系，都要转到 baselink 系，
            // 因为 nav_msgs/Odometry 的 twist 定义在 child_frame_id(=baselink) 下。
            const tf2::Vector3 v_odom = odom_alignment->getBasis() *
                                        tf2::Vector3(odometry.velocity.x(), odometry.velocity.y(), odometry.velocity.z());
            const tf2::Vector3 v_base = tf_odom_to_base_link.getBasis().transpose() * v_odom;
            // tf_base_link_to_lidar_frame 实际是 T_{lidar<-baselink}，取其逆转回 baselink
            const tf2::Vector3 w_base = tf_base_link_to_lidar_frame.getBasis().transpose() *
                                        tf2::Vector3(odometry.angular_velocity.x(), odometry.angular_velocity.y(),
                                                     odometry.angular_velocity.z());
            odometry_msg.twist.twist.linear.x = v_base.x();
            odometry_msg.twist.twist.linear.y = v_base.y();
            odometry_msg.twist.twist.linear.z = v_base.z();
            odometry_msg.twist.twist.angular.x = w_base.x();
            odometry_msg.twist.twist.angular.y = w_base.y();
            odometry_msg.twist.twist.angular.z = w_base.z();

            if (publish_tf) {
                tf_broadcaster->sendTransform(transform_stamped);
            }
            odometry_publisher->publish(odometry_msg);
        });
        small_point_lio->set_pointcloud_callback([this, save_pcd, lidar_frame, base_frame, odom_alignment](const std::vector<Eigen::Vector3f> &pointcloud) {
            if (pointcloud_publisher->get_subscription_count() > 0) {
                builtin_interfaces::msg::Time time_msg;
                time_msg.sec = std::floor(last_odometry.timestamp);
                time_msg.nanosec = static_cast<uint32_t>((last_odometry.timestamp - time_msg.sec) * 1e9);

                // 回调传进来的点云已经是 world(odom) 系（small_point_lio.cpp 里
                // R * p_imu + t），不能再乘一次 baselink<-lidar 外参：
                // 原来那一乘等于把整张配准地图在 odom 里又转了 15° 安装俯仰角，
                // GICP 拿它去配 rmul2027_walls.pcd，map->odom 就带着这 15° 俯仰，
                // RViz 里场地是歪的、静态图层也跟着歪。
                sensor_msgs::msg::PointCloud2 msg;
                msg.header.stamp = time_msg;
                msg.header.frame_id = "odom";
                msg.width = pointcloud.size();
                msg.height = 1;
                msg.fields.reserve(4);
                sensor_msgs::msg::PointField field;
                field.name = "x";
                field.offset = 0;
                field.datatype = sensor_msgs::msg::PointField::FLOAT32;
                field.count = 1;
                msg.fields.push_back(field);
                field.name = "y";
                field.offset = 4;
                field.datatype = sensor_msgs::msg::PointField::FLOAT32;
                field.count = 1;
                msg.fields.push_back(field);
                field.name = "z";
                field.offset = 8;
                field.datatype = sensor_msgs::msg::PointField::FLOAT32;
                field.count = 1;
                msg.fields.push_back(field);
                field.name = "intensity";
                field.offset = 12;
                field.datatype = sensor_msgs::msg::PointField::FLOAT32;
                field.count = 1;
                msg.fields.push_back(field);
                msg.is_bigendian = false;
                msg.point_step = 16;
                msg.row_step = msg.width * msg.point_step;
                msg.data.resize(msg.row_step * msg.height);
                auto pointer = reinterpret_cast<float *>(msg.data.data());
                for (const auto &point: pointcloud) {
                    const tf2::Vector3 p_odom = (*odom_alignment) *
                                                tf2::Vector3(point.x(), point.y(), point.z());
                    *pointer = static_cast<float>(p_odom.x());
                    ++pointer;
                    *pointer = static_cast<float>(p_odom.y());
                    ++pointer;
                    *pointer = static_cast<float>(p_odom.z());
                    ++pointer;
                    *pointer = 0;
                    ++pointer;
                }
                msg.is_dense = false;
                pointcloud_publisher->publish(msg);
            }
            if (save_pcd) {
                for (const auto &point: pointcloud) {
                    pointcloud_mapping->add_point(point);
                }
            }
        });
        if (lidar_type == "livox_custom_msg") {
#ifdef HAVE_LIVOX_DRIVER
            lidar_adapter = std::make_unique<LivoxCustomMsgAdapter>();
#else
            RCLCPP_ERROR(rclcpp::get_logger("small_point_lio"), "livox_custom_msg requested but not available!");
            rclcpp::shutdown();
            return;
#endif
        } else if (lidar_type == "livox_pointcloud2") {
            lidar_adapter = std::make_unique<LivoxPointCloud2Adapter>();
        } else if (lidar_type == "custom_mid360_driver") {
            lidar_adapter = std::make_unique<CustomMid360DriverAdapter>();
        } else if (lidar_type == "unilidar") {
            lidar_adapter = std::make_unique<UnilidarAdapter>();
        } else {
            RCLCPP_ERROR(rclcpp::get_logger("small_point_lio"), "unknwon lidar type");
            rclcpp::shutdown();
            return;
        }
        lidar_adapter->setup_subscription(this, lidar_topic, [this](const std::vector<common::Point> &pointcloud) {
            small_point_lio->on_point_cloud_callback(pointcloud);
            small_point_lio->handle_once();
        });
        imu_subsciber = create_subscription<sensor_msgs::msg::Imu>(
                imu_topic,
                rclcpp::SensorDataQoS(),
                [this](const sensor_msgs::msg::Imu &msg) {
                    common::ImuMsg imu_msg;
                    imu_msg.angular_velocity = Eigen::Vector3d(msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z);
                    imu_msg.linear_acceleration = Eigen::Vector3d(msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z);
                    imu_msg.timestamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9;
                    small_point_lio->on_imu_callback(imu_msg);
                    small_point_lio->handle_once();
                });
    }

}// namespace small_point_lio

#include "rclcpp_components/register_node_macro.hpp"

// Register the component with class_loader.
// This acts as a sort of entry point, allowing the component to be discoverable when its library
// is being loaded into a running process.
RCLCPP_COMPONENTS_REGISTER_NODE(small_point_lio::SmallPointLioNode)
