/**
 * This file is part of Small Point-LIO, an advanced Point-LIO algorithm implementation.
 * Copyright (C) 2025  Yingjie Huang
 * Licensed under the MIT License. See License.txt in the project root for license information.
 */

#include "preprocess.h"
#include "parameters.h"

namespace small_point_lio {

    void Preprocess::reset() {
        imu_deque.clear();
        point_deque.clear();
        dense_point_deque.clear();
        last_timestamp_lidar = -1;
        last_timestamp_imu = -1;
        last_timestamp_dense_point = -1;
        last_frame_stats = FrameStats{};
    }

    void Preprocess::on_point_cloud_callback(const std::vector<common::Point> &pointcloud) {
        dense_points.clear();
        dense_points.reserve(pointcloud.size());
        filtered_points.clear();
        filtered_points.reserve(pointcloud.size());
        last_frame_stats = FrameStats{};
        last_frame_stats.raw = pointcloud.size();
        for (size_t i = 0; i < pointcloud.size(); i++) {
            const auto &point = pointcloud[i];
            // gz 的 gpu_lidar 对无回波射线写 inf/NaN。inf 会被下面的 max_distance_squared
            // 挡掉，但 NaN 的 `dist < min²` 和 `dist > max²` 两个比较都是 false，会直接漏过去：
            //   - 进 filtered_points 后被 voxelgrid_sampling 的 21bit 坐标范围检查静默丢弃；
            //   - 进 dense_points 后没有任何过滤，原样变成 /cloud_registered 里的 NaN 点，
            //     下游 rviz / slam_toolbox 拿到脏点云。
            // 统一在最前面拦掉，并计数，方便确认无回波射线到底占多少。
            if (!point.position.allFinite()) {
                last_frame_stats.nonfinite++;
                continue;
            }
            if (point.timestamp >= last_timestamp_dense_point) {
                dense_points.push_back(point);
            }
            if (i % parameters->point_filter_num != 0) {
                continue;
            }
            if (point.timestamp < last_timestamp_lidar) {
                continue;
            }
            float dist = point.position.squaredNorm();
            if (dist < parameters->min_distance_squared || dist > parameters->max_distance_squared) {
                last_frame_stats.out_of_range++;
                continue;
            }
            filtered_points.push_back(point);
        }
        if (parameters->space_downsample) {
            downsampler.voxelgrid_sampling(filtered_points, processed_pointcloud, parameters->space_downsample_leaf_size);
        } else {
            processed_pointcloud = std::move(filtered_points);
        }
        last_frame_stats.downsampled = processed_pointcloud.size();
        sort(dense_points.begin(), dense_points.end(),
             [](const auto &x, const auto &y) {
                 return x.timestamp < y.timestamp;
             });
        sort(processed_pointcloud.begin(), processed_pointcloud.end(),
             [](const auto &x, const auto &y) {
                 return x.timestamp < y.timestamp;
             });
        if (!dense_points.empty()) {
            last_timestamp_dense_point = dense_points.back().timestamp;
            dense_point_deque.insert(dense_point_deque.end(), dense_points.begin(), dense_points.end());
        }
        if (!processed_pointcloud.empty()) {
            last_timestamp_lidar = processed_pointcloud.back().timestamp;
            point_deque.insert(point_deque.end(), processed_pointcloud.begin(), processed_pointcloud.end());
        }
    }

    void Preprocess::on_imu_callback(const common::ImuMsg &imu_msg) {
        if (imu_msg.timestamp < last_timestamp_imu) {
            RCLCPP_ERROR(rclcpp::get_logger("small_point_lio"), "imu loop back");
            return;
        }
        imu_deque.emplace_back(imu_msg);
        last_timestamp_imu = imu_msg.timestamp;
    }

}// namespace small_point_lio
