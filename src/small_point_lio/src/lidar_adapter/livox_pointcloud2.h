/**
 * This file is part of Small Point-LIO, an advanced Point-LIO algorithm implementation.
 * Copyright (C) 2025  Yingjie Huang
 * Licensed under the MIT License. See License.txt in the project root for license information.
 */

#pragma once

#include "base_lidar.h"
#include <algorithm>
#include <memory>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>

namespace small_point_lio {

    class LivoxPointCloud2Adapter : public LidarAdapterBase {
    private:
        rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr subscription;

    public:
        inline void setup_subscription(rclcpp::Node *node, const std::string &topic, std::function<void(const std::vector<common::Point> &)> callback) override {
            subscription = node->create_subscription<sensor_msgs::msg::PointCloud2>(
                    topic,
                    rclcpp::SensorDataQoS(),
                    [callback](const sensor_msgs::msg::PointCloud2 &msg) {
                        sensor_msgs::PointCloud2ConstIterator<float> out_x(msg, "x");
                        sensor_msgs::PointCloud2ConstIterator<float> out_y(msg, "y");
                        sensor_msgs::PointCloud2ConstIterator<float> out_z(msg, "z");
                        auto has_field = [&msg](const std::string &name) {
                            return std::find_if(
                                       msg.fields.begin(), msg.fields.end(),
                                       [&name](const sensor_msgs::msg::PointField &field) {
                                           return field.name == name;
                                       }) != msg.fields.end();
                        };
                        const bool has_tag = has_field("tag");
                        const bool has_timestamp = has_field("timestamp");
                        std::unique_ptr<sensor_msgs::PointCloud2ConstIterator<uint8_t>> out_tag;
                        std::unique_ptr<sensor_msgs::PointCloud2ConstIterator<double>> out_timestamp;
                        if (has_tag) {
                            out_tag = std::make_unique<sensor_msgs::PointCloud2ConstIterator<uint8_t>>(msg, "tag");
                        }
                        if (has_timestamp) {
                            out_timestamp = std::make_unique<sensor_msgs::PointCloud2ConstIterator<double>>(msg, "timestamp");
                        }
                        const double stamp_seconds =
                            static_cast<double>(msg.header.stamp.sec) +
                            static_cast<double>(msg.header.stamp.nanosec) * 1e-9;
                        size_t size = msg.width * msg.height;
                        std::vector<common::Point> pointcloud;
                        pointcloud.reserve(size);
                        for (size_t i = 0; i < size; ++i) {
                            if (has_tag && ((*(*out_tag) & 0b00111111) != 0b00000000)) {
                                ++out_x;
                                ++out_y;
                                ++out_z;
                                if (out_tag) {
                                    ++(*out_tag);
                                }
                                if (out_timestamp) {
                                    ++(*out_timestamp);
                                }
                                continue;
                            }
                            common::Point new_point;
                            new_point.position << *out_x, *out_y, *out_z;
                            if (out_timestamp) {
                                new_point.timestamp = has_tag ? *(*out_timestamp) * 1e-9 : *(*out_timestamp);
                            } else {
                                new_point.timestamp = stamp_seconds;
                            }
                            pointcloud.push_back(new_point);
                            ++out_x;
                            ++out_y;
                            ++out_z;
                            if (out_tag) {
                                ++(*out_tag);
                            }
                            if (out_timestamp) {
                                ++(*out_timestamp);
                            }
                        }
                        callback(pointcloud);
                    });
        }
    };

}// namespace small_point_lio
