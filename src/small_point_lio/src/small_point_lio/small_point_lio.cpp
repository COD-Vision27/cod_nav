/**
 * This file is part of Small Point-LIO, an advanced Point-LIO algorithm implementation.
 * Copyright (C) 2025  Yingjie Huang
 * Licensed under the MIT License. See License.txt in the project root for license information.
 */

#include "small_point_lio.h"

#include <cstdio>  // 临时诊断用（fopen/fprintf），定位完随诊断代码一起删

namespace small_point_lio {

    SmallPointLio::SmallPointLio(rclcpp::Node &node) {
        // init param
        parameters.read_parameters(node);
        preprocess.parameters = &parameters;
        estimator.parameters = &parameters;
        estimator.Lidar_T_wrt_IMU = parameters.extrinsic_T.cast<state::value_type>();
        estimator.Lidar_R_wrt_IMU = parameters.extrinsic_R.cast<state::value_type>();
        if (parameters.extrinsic_est_en) {
            estimator.kf.x.offset_T_L_I = parameters.extrinsic_T.cast<state::value_type>();
            estimator.kf.x.offset_R_L_I = parameters.extrinsic_R.cast<state::value_type>();
        }
        Q = estimator.process_noise_cov();
        estimator.imu_acceleration_scale = parameters.gravity.norm() / parameters.acc_norm;

        // init data
        reset();
    }

    void SmallPointLio::reset() {
        preprocess.reset();
        estimator.reset();
        is_init = false;
    }

    void SmallPointLio::on_point_cloud_callback(const std::vector<common::Point> &pointcloud) {
        preprocess.on_point_cloud_callback(pointcloud);
    }

    void SmallPointLio::on_imu_callback(const common::ImuMsg &imu_msg) {
        preprocess.on_imu_callback(imu_msg);
    }

    void SmallPointLio::handle_once() {
        // 诊断时钟：跟 use_sim_time 无关，保证日志一定能按墙钟节流输出
        static rclcpp::Clock diagnostics_clock(RCL_STEADY_TIME);
        // we need to init small point lio
        if (!is_init) {
            // 重力方向只能用「机器人已经静止」的那段 IMU 来估。gz 仿真刚启动时
            // 物理引擎要先热身（仿真时间 1~3 s），这期间 IMU 的 |a| 会在 9.7~16.1 m/s²
            // 之间跳、方向相对真实重力乱摆 ±50°，拿它求平均会带来几度的重力误差；
            // 而重力状态在滤波器里几乎冻结（P=1e-4、无过程噪声），误差再也修不回来，
            // 于是滤波器把重力当成恒定加速度一路匀加速漂走：实测原地不动、3 s 仿真
            // 时间就漂了 3.8 m，nav 里机器人直接跑到地图外面。
            //
            // 但「最近 200 个样本全部静止」这个判据太严：即使过了热身期，gz 大约每 1~2 s
            // 还会给出一小段接触冲量（|a| 从 9.78 跳到 11.38 或 8.15，持续几十 ms），
            // 严格判据实测永远等不到，只能靠 3000 样本兜底 = 15 s 仿真（墙钟好几分钟）。
            // 所以改成「窗口内至少 80% 静止」，重力用窗口内的逐分量中位数估，
            // 冲量样本污染不了中位数（用录下来的数据验算，误差 0.004°）。
            constexpr size_t kGravityWindow = 200;
            constexpr double kStillAccTol = 0.5;    // m/s²
            constexpr double kStillOmgTol = 0.1;    // rad/s
            constexpr double kStillFraction = 0.8;
            const double acc_scale = parameters.gravity.norm() / parameters.acc_norm;
            const size_t window_begin = preprocess.imu_deque.size() > kGravityWindow
                                                 ? preprocess.imu_deque.size() - kGravityWindow
                                                 : 0;
            size_t still_count = 0;
            for (size_t i = window_begin; i < preprocess.imu_deque.size(); i++) {
                const auto &imu_msg = preprocess.imu_deque[i];
                const double acceleration_mps2 =
                        imu_msg.linear_acceleration.norm() * acc_scale;
                if (std::abs(acceleration_mps2 - parameters.gravity.norm()) <= kStillAccTol &&
                    imu_msg.angular_velocity.norm() <= kStillOmgTol) {
                    still_count++;
                }
            }
            const bool imu_settled = preprocess.imu_deque.size() >= kGravityWindow &&
                                     static_cast<double>(still_count) >= kStillFraction * kGravityWindow;
            // 兜底：IMU 一直不稳定也不能永远不启动（200 Hz 下 3000 个样本 = 15 s）
            const bool imu_ready = imu_settled || preprocess.imu_deque.size() >= 3000;
            RCLCPP_INFO_THROTTLE(
                    rclcpp::get_logger("small_point_lio"), diagnostics_clock, 2000,
                    "waiting for LIO init: points=%zu/%zu imu=%zu/%zu still=%zu/%zu (imu 不够会一直卡住，不会发布 /Odometry 和 /cloud_registered)",
                    preprocess.point_deque.size(), parameters.init_map_size, preprocess.imu_deque.size(),
                    kGravityWindow, still_count, preprocess.imu_deque.size() - window_begin);
            if ((!preprocess.point_deque.empty() || !preprocess.imu_deque.empty()) &&
                preprocess.point_deque.size() >= parameters.init_map_size &&
                (!parameters.fix_gravity_direction || imu_ready)) {
                // fix gravity direction
                // world(odom) 系的初始姿态。原实现把 rotation 留成单位阵、同时把 IMU 静止时
                // 测到的重力直接塞进 x.gravity，等于把 world 系定义在「IMU 上电姿态」上。
                // mid360 在 SDF 里有 -0.261799 rad(-15°) 安装俯仰，IMU 与它同 link，
                // 于是 world/odom 系整体歪 15°：/cloud_registered 里的地面是斜的，
                // GICP 把它配到水平的 rmul2027_walls.pcd 上，map->odom 就吃掉这 15° 俯仰，
                // 而局部代价地图的栅格平面垂直于 odom 的 Z 轴 -> 和地面成 15° 夹角，
                // 同时地面点在 odom 里每米抬高 sin(15°)≈0.26 m，越过 min_obstacle_height
                // 被当成障碍物。这里按测到的重力方向把 world 系 Z 轴掰回真实铅垂方向。
                Eigen::Matrix<state::value_type, 3, 3> R_init =
                        Eigen::Matrix<state::value_type, 3, 3>::Identity();
                if (parameters.fix_gravity_direction) {
                    // 只取最近 kGravityWindow 个样本（队首那部分可能是启动热身噪声），
                    // 且用逐分量中位数而不是均值：窗口里混着 gz 的接触冲量样本，
                    // 均值会被它们带偏几度，中位数不会。
                    Eigen::Matrix<state::value_type, 3, 1> gravity_window;
                    for (int axis = 0; axis < 3; axis++) {
                        std::vector<double> values;
                        values.reserve(preprocess.imu_deque.size() - window_begin);
                        for (size_t i = window_begin; i < preprocess.imu_deque.size(); i++) {
                            values.push_back(preprocess.imu_deque[i].linear_acceleration[axis]);
                        }
                        std::sort(values.begin(), values.end());
                        gravity_window[axis] = static_cast<state::value_type>(values[values.size() / 2]);
                    }
                    // gravity_window 是静止时的比力（朝上），取反并归一化 = IMU 系下的重力单位向量。
                    const Eigen::Vector3d g_body = -gravity_window.normalized().template cast<double>();
                    const Eigen::Vector3d g_world(0.0, 0.0, -1.0);
                    // 最小旋转：只纠正 roll/pitch，不引入额外 yaw；IMU 水平时 R_init 退化为单位阵，
                    // 与原实现完全一致，所以实车（安装角≈0）不受影响。
                    R_init = Eigen::Quaterniond::FromTwoVectors(g_body, g_world)
                                     .toRotationMatrix()
                                             .cast<state::value_type>();
                    estimator.kf.x.rotation = R_init;
                    // 重力状态此后按 world 系存放（h/predict 里用的是 R*acc + gravity）。
                    estimator.kf.x.gravity = parameters.gravity.cast<state::value_type>();
                } else {
                    estimator.kf.x.gravity = parameters.gravity.cast<state::value_type>();
                }
                // x.acceleration 是 IMU 系的比力状态，world 系重力要先转回 IMU 系再取反。
                // 它每帧都被 update_imu 直接观测，这里只是给个自洽初值。
                estimator.kf.x.acceleration = -R_init.transpose() * estimator.kf.x.gravity;
                // init map：ivox 里存的是 world(odom) 系点，初始姿态非单位阵时要一起转过去。
                for (const auto &point : preprocess.point_deque) {
                    Eigen::Matrix<state::value_type, 3, 1> point_imu;
                    if (parameters.extrinsic_est_en) {
                        point_imu =
                            estimator.kf.x.offset_R_L_I *
                            point.position.cast<state::value_type>() +
                            estimator.kf.x.offset_T_L_I;
                    } else {
                        point_imu =
                            estimator.Lidar_R_wrt_IMU *
                            point.position.cast<state::value_type>() +
                            estimator.Lidar_T_wrt_IMU;
                    }
                    estimator.ivox->add_point(
                        (R_init * point_imu).cast<float>());
                }
                // init time
                if (preprocess.point_deque.empty()) {
                    time_current = preprocess.imu_deque.back().timestamp;
                } else if (preprocess.imu_deque.empty()) {
                    time_current = preprocess.point_deque.back().timestamp;
                } else {
                    time_current = std::max(preprocess.point_deque.back().timestamp, preprocess.imu_deque.back().timestamp);
                }
                estimator.kf.init_timestamp(time_current);
                // clear data
                preprocess.point_deque.clear();
                preprocess.dense_point_deque.clear();
                preprocess.imu_deque.clear();
                is_init = true;
            }
            return;
        }

        // 临时诊断计数（定位完删除）
        static long diag_n_imu = 0;
        static long diag_n_point = 0;
        static double diag_dacc_max = 0.0;
        static double diag_dpos_max = 0.0;

        // judge we should do point update or imu update
        bool is_publish_odometry = !preprocess.imu_deque.empty() && !preprocess.dense_point_deque.empty() && !preprocess.point_deque.empty() &&
                                   preprocess.imu_deque.front().timestamp < preprocess.point_deque.back().timestamp;
        while (!preprocess.imu_deque.empty() && !preprocess.dense_point_deque.empty() && !preprocess.point_deque.empty()) {
            const common::Point &point_lidar_frame = preprocess.point_deque.front();
            const common::Point &dense_point_lidar_frame = preprocess.dense_point_deque.front();
            const common::ImuMsg &imu_msg = preprocess.imu_deque.front();
            if (dense_point_lidar_frame.timestamp < point_lidar_frame.timestamp && dense_point_lidar_frame.timestamp < imu_msg.timestamp) {
                // collect odom frame pointcloud
                Eigen::Matrix<state::value_type, 3, 1> dense_point_imu_frame;
                if (parameters.extrinsic_est_en) {
                    dense_point_imu_frame = estimator.kf.x.offset_R_L_I * dense_point_lidar_frame.position.cast<state::value_type>() + estimator.kf.x.offset_T_L_I;
                } else {
                    dense_point_imu_frame = estimator.Lidar_R_wrt_IMU * dense_point_lidar_frame.position.cast<state::value_type>() + estimator.Lidar_T_wrt_IMU;
                }
                pointcloud_odom_frame.emplace_back((estimator.kf.x.rotation * dense_point_imu_frame + estimator.kf.x.position).cast<float>());

                preprocess.dense_point_deque.pop_front();
            } else if (point_lidar_frame.timestamp < imu_msg.timestamp) {
                // point update
                if (point_lidar_frame.timestamp < time_current) {
                    preprocess.point_deque.pop_front();
                    continue;
                }
                time_current = point_lidar_frame.timestamp;

                // predict
                estimator.kf.predict_state(time_current);

                // update
                estimator.point_lidar_frame = point_lidar_frame.position;
                const Eigen::Matrix<double, 3, 1> diag_acc_before = estimator.kf.x.acceleration;
                const Eigen::Matrix<double, 3, 1> diag_pos_before = estimator.kf.x.position;
                estimator.kf.update_point();
                diag_n_point++;
                diag_dacc_max = std::max(diag_dacc_max, (estimator.kf.x.acceleration - diag_acc_before).norm());
                diag_dpos_max = std::max(diag_dpos_max, (estimator.kf.x.position - diag_pos_before).norm());

                // publish odometry
                if (parameters.publish_odometry_without_downsample) {
                    publish_odometry(time_current);
                }

                // map incremental
                estimator.ivox->add_point(estimator.point_odom_frame);

                preprocess.point_deque.pop_front();
            } else {
                // imu update
                if (imu_msg.timestamp < time_current) {
                    preprocess.imu_deque.pop_front();
                    continue;
                }
                time_current = imu_msg.timestamp;

                // predict
                estimator.kf.predict_state(time_current);
                estimator.kf.predict_cov(time_current, Q);

                // update
                estimator.angular_velocity = imu_msg.angular_velocity.cast<state::value_type>();
                estimator.linear_acceleration = imu_msg.linear_acceleration.cast<state::value_type>();
                estimator.kf.update_imu();
                diag_n_imu++;

                preprocess.imu_deque.pop_front();
            }
        }

        if (is_publish_odometry) {
            // ==== 临时诊断（定位原地漂移的根因用，问题解决后删除）====
            // /Odometry 里 twist 是空的，看不到速度；launch 的节点日志事后又不好回看，
            // 所以把滤波器内部状态按墙钟 1 s 一行写到 /tmp/lio_diag.log。
            // 关键看 world_acc = R*acceleration + gravity：若它≈0 而位置还在跑，
            // 说明位移是点云 update_point 的修正顶出来的；若它明显非零，则是惯性项在推。
            {
                static FILE *diag_file = nullptr;
                static bool diag_opened = false;
                static double diag_last_wall = -1e9;
                static rclcpp::Clock diag_wall_clock(RCL_STEADY_TIME);
                if (!diag_opened) {
                    // 允许用环境变量换路径，方便离线回放时和现场的节点同时记录
                    const char *diag_path = std::getenv("LIO_DIAG_FILE");
                    diag_file = std::fopen(diag_path != nullptr ? diag_path : "/tmp/lio_diag.log", "w");
                    diag_opened = true;
                }
                const double wall_now = diag_wall_clock.now().seconds();
                if (diag_file != nullptr && wall_now - diag_last_wall >= 0.5) {
                    diag_last_wall = wall_now;
                    const auto &x = estimator.kf.x;
                    const Eigen::Matrix<double, 3, 1> world_acc = x.rotation * x.acceleration + x.gravity;
                    const double pitch = std::asin(std::clamp(-x.rotation(2, 0), -1.0, 1.0));
                    const double roll = std::atan2(x.rotation(2, 1), x.rotation(2, 2));
                    const double yaw = std::atan2(x.rotation(1, 0), x.rotation(0, 0));
                    std::fprintf(
                            diag_file,
                            "t=%.3f pos=(%+.3f,%+.3f,%+.3f) vel=(%+.3f,%+.3f,%+.3f) acc=(%+.3f,%+.3f,%+.3f) "
                            "grav=(%+.3f,%+.3f,%+.3f) world_acc=(%+.3f,%+.3f,%+.3f) ba=(%+.3f,%+.3f,%+.3f) "
                            "rpy=(%+.1f,%+.1f,%+.1f)deg Pp=%.5f Pv=%.5f Pg=%.7f Pa=%.5f "
                            "tc=%.3f npt=%ld nimu=%ld dacc=%.3f dpos=%.4f qpoint=%zu qimu=%zu qdense=%zu cloud=%zu "
                            // h_point 四道结局：ok / 近邻不足 / 不共面 / 退化判据。
                            // ok 长期为 0 就说明激光通道没在约束滤波器，P 会一路涨到发散。
                            "hp=%ld/%ld/%ld/%ld "
                            // 点云流水线：原始 / 非有限(inf,NaN) / 被 min-max 距离挡掉 / 降采样后进 ivox。
                            "raw=%zu nonfin=%zu oor=%zu ds=%zu\n",
                            time_current,
                            x.position.x(), x.position.y(), x.position.z(),
                            x.velocity.x(), x.velocity.y(), x.velocity.z(),
                            x.acceleration.x(), x.acceleration.y(), x.acceleration.z(),
                            x.gravity.x(), x.gravity.y(), x.gravity.z(),
                            world_acc.x(), world_acc.y(), world_acc.z(),
                            x.ba.x(), x.ba.y(), x.ba.z(),
                            roll * 180.0 / M_PI, pitch * 180.0 / M_PI, yaw * 180.0 / M_PI,
                            static_cast<double>(estimator.kf.P.block<3, 3>(state::position_index, state::position_index).diagonal().mean()),
                            static_cast<double>(estimator.kf.P.block<3, 3>(state::velocity_index, state::velocity_index).diagonal().mean()),
                            static_cast<double>(estimator.kf.P.block<3, 3>(state::gravity_index, state::gravity_index).diagonal().mean()),
                            static_cast<double>(estimator.kf.P.block<3, 3>(state::acceleration_index, state::acceleration_index).diagonal().mean()),
                            time_current,
                            diag_n_point, diag_n_imu, diag_dacc_max, diag_dpos_max,
                            preprocess.point_deque.size(), preprocess.imu_deque.size(), preprocess.dense_point_deque.size(),
                            pointcloud_odom_frame.size(),
                            estimator.reject_stats.accepted, estimator.reject_stats.no_neighbours,
                            estimator.reject_stats.not_planar, estimator.reject_stats.degenerate,
                            preprocess.last_frame_stats.raw, preprocess.last_frame_stats.nonfinite,
                            preprocess.last_frame_stats.out_of_range, preprocess.last_frame_stats.downsampled);
                    diag_n_point = 0;
                    diag_n_imu = 0;
                    diag_dacc_max = 0.0;
                    diag_dpos_max = 0.0;
                    estimator.reject_stats.reset();
                    std::fflush(diag_file);
                }
            }
            RCLCPP_INFO_THROTTLE(
                    rclcpp::get_logger("small_point_lio"), diagnostics_clock, 2000,
                    "LIO running: pos=(%.2f, %.2f, %.2f) cloud_points=%zu",
                    static_cast<double>(estimator.kf.x.position.x()),
                    static_cast<double>(estimator.kf.x.position.y()),
                    static_cast<double>(estimator.kf.x.position.z()),
                    pointcloud_odom_frame.size());
            if (!parameters.publish_odometry_without_downsample) {
                publish_odometry(time_current);
            }
            if (!pointcloud_odom_frame.empty()) {
                if (pointcloud_callback) {
                    pointcloud_callback(pointcloud_odom_frame);
                }
                pointcloud_odom_frame.clear();
            }
        }
    }

    void SmallPointLio::set_pointcloud_callback(const std::function<void(const std::vector<Eigen::Vector3f> &pointcloud)> &pointcloud_callback) {
        this->pointcloud_callback = pointcloud_callback;
    }

    void SmallPointLio::set_odometry_callback(const std::function<void(const common::Odometry &odometry)> &odometry_callback) {
        this->odometry_callback = odometry_callback;
    }

    void SmallPointLio::publish_odometry(double timestamp) {
        if (odometry_callback) {
            common::Odometry odometry;
            odometry.timestamp = timestamp;
            odometry.position = estimator.kf.x.position.cast<double>();
            odometry.velocity = estimator.kf.x.velocity.cast<double>();
            odometry.orientation = estimator.kf.x.rotation.cast<double>();
            odometry.angular_velocity = estimator.kf.x.omg.cast<double>();
            odometry_callback(odometry);
        }
    }

}// namespace small_point_lio
