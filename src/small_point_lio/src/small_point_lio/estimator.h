/**
 * This file is part of Small Point-LIO, an advanced Point-LIO algorithm implementation.
 * Copyright (C) 2025  Yingjie Huang
 * Licensed under the MIT License. See License.txt in the project root for license information.
 */

#pragma once

#include "eskf.h"
#include "parameters.h"
#include "small_ivox.h"
#include <pch.h>

namespace small_point_lio {

    class Estimator {
    public:
        // for common
        Parameters *parameters = nullptr;
        eskf kf;
        // for h_point
        std::shared_ptr<SmallIVox> ivox;
        Eigen::Matrix<state::value_type, 3, 1> Lidar_T_wrt_IMU;
        Eigen::Matrix<state::value_type, 3, 3> Lidar_R_wrt_IMU;
        Eigen::Vector3f point_lidar_frame;
        Eigen::Vector3f point_odom_frame;
        std::vector<Eigen::Vector3f> nearest_points;
        // for h_imu
        Eigen::Matrix<state::value_type, 3, 1> angular_velocity;
        Eigen::Matrix<state::value_type, 3, 1> linear_acceleration;
        double imu_acceleration_scale;

        // 诊断：h_point 每个 return 分支的计数。激光量测被判废时 ESKF 就退化成纯 IMU
        // 推算，P 会无界增长，所以必须能直接看出是哪一道门槛把点挡掉的。
        struct RejectStats {
            long accepted = 0;     // 找到 5 个共面近邻，量测有效
            long no_neighbours = 0;// ivox 近邻不足 NUM_MATCH_POINTS（地图太稀）
            long not_planar = 0;   // 5 个近邻不共面（超出 plane_threshold）
            long degenerate = 0;   // 残差相对距离太小，被 match_sqaured 判据挡掉
            void reset() { *this = RejectStats{}; }
        };
        RejectStats reject_stats;

        Estimator();

        void reset();

        [[nodiscard]] Eigen::Matrix<state::value_type, state::DIM, state::DIM> process_noise_cov() const;

        void h_point(const state &s, point_measurement_result &measurement_result);

        void h_imu(const state &s, imu_measurement_result &measurement_result);
    };

}// namespace small_point_lio
