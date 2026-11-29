/**
 * This file is part of Small Point-LIO, an advanced Point-LIO algorithm implementation.
 * Copyright (C) 2025  Yingjie Huang
 * Licensed under the MIT License. See License.txt in the project root for license information.
 */

#pragma once

#include "common/common.h"
#include "parameters.h"
#include "util/voxelgrid_sampling.h"

namespace small_point_lio {

    class Preprocess {
    public:
        Parameters *parameters = nullptr;
        std::deque<common::Point> point_deque;
        std::deque<common::Point> dense_point_deque;
        std::deque<common::ImuMsg> imu_deque;

        // 诊断：点云流水线各级计数（每帧刷新一次），用来回答
        // 「为什么最后只有这么少的点进 ivox」。由 small_point_lio.cpp 的诊断输出读取。
        struct FrameStats {
            size_t raw = 0;          // 适配器交过来的原始点数（含无回波射线）
            size_t nonfinite = 0;    // x/y/z 含 NaN 或 inf
            size_t out_of_range = 0; // 有限，但被 min/max_distance 挡掉
            size_t downsampled = 0;  // 降采样后真正参与 point update / 进 ivox 的点数
        };
        FrameStats last_frame_stats;

    private:
        double last_timestamp_lidar = -1;
        double last_timestamp_dense_point = -1;
        double last_timestamp_imu = -1;
        util::VoxelgridSampling downsampler;
        std::vector<common::Point> filtered_points;
        std::vector<common::Point> dense_points;
        std::vector<common::Point> processed_pointcloud;

    public:
        Preprocess() = default;

        void reset();
        void on_point_cloud_callback(const std::vector<common::Point> &pointcloud);
        void on_imu_callback(const common::ImuMsg &imu_msg);
    };

}// namespace small_point_lio
