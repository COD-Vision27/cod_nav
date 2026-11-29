/**
 * This file is part of Small Point-LIO, an advanced Point-LIO algorithm implementation.
 * Copyright (C) 2025  Yingjie Huang
 * Licensed under the MIT License. See License.txt in the project root for license information.
 */

#pragma once

#include <pch.h>

namespace small_point_lio {

    inline uint64_t hash_position_index(const Eigen::Matrix<int16_t, 3, 1> &v);

    class PointWithDistance {
    public:
        Eigen::Vector3f point;
        float distance = 0;

        PointWithDistance(Eigen::Vector3f point, float distance);

        bool operator()(const PointWithDistance &p1, const PointWithDistance &p2) const;

        bool operator<(const PointWithDistance &rhs) const;
    };

    class SmallIVox {
    private:
        ankerl::unordered_dense::map<uint64_t, std::list<Eigen::Vector3f>::iterator> grids_map;
        float inv_resolution;
        size_t capacity;
        std::list<Eigen::Vector3f> grids_cache_;
        std::vector<PointWithDistance> candidates;

    public:
        explicit SmallIVox(float resolution, size_t capacity);

        bool add_point(const Eigen::Vector3f &point_to_add);

        void get_closest_point(const Eigen::Vector3f &pt, std::vector<Eigen::Vector3f> &closest_pt, size_t max_num = 5);

        [[nodiscard]] Eigen::Matrix<uint16_t, 3, 1> get_position_index(const Eigen::Vector3f &pt) const;
    };

    inline __attribute__((always_inline)) uint64_t hash_position_index(const Eigen::Matrix<uint16_t, 3, 1> &v) {
        return (static_cast<uint64_t>(v[0]) << 32) |
               (static_cast<uint64_t>(v[1]) << 16) |
               static_cast<uint64_t>(v[2]);
    }

    inline __attribute__((always_inline)) PointWithDistance::PointWithDistance(Eigen::Vector3f point, float distance)
        : point(std::move(point)),
          distance(distance) {}

    inline __attribute__((always_inline)) bool PointWithDistance::operator()(const PointWithDistance &p1, const PointWithDistance &p2) const {
        return p1.distance < p2.distance;
    }

    inline __attribute__((always_inline)) bool PointWithDistance::operator<(const PointWithDistance &rhs) const {
        return distance < rhs.distance;
    }

    inline __attribute__((always_inline)) SmallIVox::SmallIVox(float resolution, size_t capacity)
        : inv_resolution(1 / resolution),
          capacity(capacity) {}

    inline __attribute__((always_inline)) void SmallIVox::get_closest_point(const Eigen::Vector3f &pt, std::vector<Eigen::Vector3f> &closest_pt, size_t max_num) {
        closest_pt.clear();
        Eigen::Matrix<uint16_t, 3, 1> key = get_position_index(pt);
        // 原实现只查「中心 + 6 个面邻居」共 7 个体素，而 add_point 每个体素只保留
        // 一个点，所以候选近邻上限就是 7；h_point 又要求 nearest_points.size()
        // 恰好等于 NUM_MATCH_POINTS(5) 才算有效量测 —— 7 个里必须有 5 个被占据。
        // 点在平面上时这 7 个格子最多只有「中心 + 4 个同面邻居」被占据，正好卡在
        // 门槛上，地图稍微稀一点就整条量测判废。
        // 实测（/tmp/lio_diag.log）：gz 里 11894 次点更新有 10831 次(91%) 因为
        // 「近邻不足」被丢弃，accepted 只有 956 次。激光通道几乎不约束滤波器，
        // 而 h_imu 只观测 acceleration 状态、从不观测 rotation，姿态就只剩陀螺积分
        // （gz 的 IMU 角速度恒为 0）——roll/pitch 变成无恢复力的随机游走，
        // 几度的姿态误差就把重力漏成 g*sin(theta) 的水平加速度
        // （实测 roll 漂 6.7° -> world_acc_y = 1.08 ≈ 9.8*sin(6.7°)），速度积分到 30 m/s。
        //
        // 改成完整的 3x3x3 = 27 邻域，候选上限从 7 提到 27，后面仍然按距离取最近的
        // max_num 个，语义不变，只是不再动不动就凑不够 5 个近邻。
        // uint16_t 的加减天然按 65536 取模，和原来的位运算包装行为一致。
        for (int dz = -1; dz <= 1; dz++) {
            for (int dy = -1; dy <= 1; dy++) {
                for (int dx = -1; dx <= 1; dx++) {
                    const Eigen::Matrix<uint16_t, 3, 1> neighbour(
                            static_cast<uint16_t>(key[0] + dx),
                            static_cast<uint16_t>(key[1] + dy),
                            static_cast<uint16_t>(key[2] + dz));
                    const auto iter = grids_map.find(hash_position_index(neighbour));
                    if (iter != grids_map.end()) {
                        closest_pt.push_back(*iter->second);
                    }
                }
            }
        }
        if (closest_pt.size() > max_num) [[likely]] {
            candidates.clear();
            for (auto &point: closest_pt) {
                candidates.emplace_back(point, (point - pt).squaredNorm());
            }
            std::nth_element(candidates.begin(), candidates.begin() + static_cast<std::ptrdiff_t>(max_num) - 1, candidates.end());
            closest_pt.clear();
            for (size_t i = 0; i < max_num; ++i) {
                closest_pt.push_back(candidates[i].point);
            }
        }
    }

    inline __attribute__((always_inline)) bool SmallIVox::add_point(const Eigen::Vector3f &point) {
        Eigen::Matrix<uint16_t, 3, 1> key = get_position_index(point);
        auto hash_key = hash_position_index(key);
        auto iter = grids_map.find(hash_key);
        if (iter != grids_map.end()) {
            grids_cache_.splice(grids_cache_.begin(), grids_cache_, iter->second);
            grids_map[hash_key] = grids_cache_.begin();
            return false;
        } else {
            grids_cache_.push_front(point);
            grids_map.emplace(hash_key, grids_cache_.begin());
            if (grids_map.size() >= capacity) {
                grids_map.erase(hash_position_index(get_position_index(grids_cache_.back())));
                grids_cache_.pop_back();
            }
            return true;
        }
    }

    [[nodiscard]] inline __attribute__((always_inline)) Eigen::Matrix<uint16_t, 3, 1> SmallIVox::get_position_index(const Eigen::Vector3f &pt) const {
        return (pt * inv_resolution).array().floor().cast<uint16_t>();
    }

}// namespace small_point_lio
