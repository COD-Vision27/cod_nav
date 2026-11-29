#!/usr/bin/env python3
"""定位「局部代价地图和地面成 15° 夹角」到底出在哪一段。

用法（导航栈跑起来之后，另开一个终端）：
    source /opt/ros/jazzy/setup.bash
    source ~/cod_sim/install/setup.bash
    source ~/cod_nav/install/setup.bash
    python3 ~/cod_nav/src/cod_bringup/scripts/check_frame_tilt.py

它会打印两类信息：
  1) TF 链每一段的 rpy —— 看 15° 俯仰是被谁带进来的；
  2) 两路点云的地面法向倾角 —— 看点云本身在哪个坐标系里是斜的。
把输出整段贴回来即可定位。
"""

import math
import sys

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from tf2_ros import Buffer, TransformListener
import tf2_geometry_msgs  # noqa: F401  (注册 tf2 类型转换)
from geometry_msgs.msg import TransformStamped


def rpy_from_quat(q):
    """(x, y, z, w) -> (roll, pitch, yaw)，单位：度。"""
    x, y, z, w = q
    roll = math.atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y))
    sinp = max(-1.0, min(1.0, 2.0 * (w * y - z * x)))
    pitch = math.asin(sinp)
    yaw = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
    return tuple(math.degrees(a) for a in (roll, pitch, yaw))


def fmt_tf(t):
    tr = t.transform.translation
    q = t.transform.rotation
    r, p, y = rpy_from_quat((q.x, q.y, q.z, q.w))
    return ("xyz=(%+.3f, %+.3f, %+.3f) rpy=(%+.2f, %+.2f, %+.2f) deg"
            % (tr.x, tr.y, tr.z, r, p, y))


def read_xyz(msg):
    """把 PointCloud2 读成 (N,3) float64，剔除 NaN/Inf。"""
    try:
        pts = point_cloud2.read_points_numpy(
            msg, field_names=("x", "y", "z"), organize_by_field=False)
    except (AttributeError, TypeError):
        pts = np.array(
            [[p[0], p[1], p[2]] for p in
             point_cloud2.read_points(msg, field_names=("x", "y", "z"))],
            dtype=np.float64)
    pts = np.asarray(pts, dtype=np.float64).reshape(-1, 3)
    if pts.size == 0:
        return pts
    return pts[np.isfinite(pts).all(axis=1)]


def ground_tilt_deg(pts, low_fraction=0.30, min_points=200):
    """用最靠近地面的那部分点做 PCA，返回地面法向与 +Z 的夹角（度）。

    返回 None 表示点数不够、算不出来。
    """
    if pts.shape[0] < min_points:
        return None
    z = pts[:, 2]
    cut = np.quantile(z, low_fraction)
    ground = pts[z <= cut]
    if ground.shape[0] < min_points:
        return None
    centered = ground - ground.mean(axis=0)
    # 最小特征值对应的特征向量就是平面法向
    _, vecs = np.linalg.eigh(centered.T @ centered)
    normal = vecs[:, 0]
    if normal[2] < 0:
        normal = -normal
    cos_ang = max(-1.0, min(1.0, float(normal @ np.array([0.0, 0.0, 1.0]))))
    return math.degrees(math.acos(cos_ang)), ground.shape[0]


class TiltChecker(Node):
    def __init__(self):
        super().__init__("check_frame_tilt")
        self.declare_parameter("use_sim_time", True)
        self.declare_parameter("registered_topic", "/cloud_registered")
        self.declare_parameter("filtered_topic", "/livox/lidar_filtered")
        self.declare_parameter("odom_frame", "odom")
        self.declare_parameter("base_frame", "baselink")
        self.declare_parameter("lidar_frame", "mid360")
        self.declare_parameter("map_frame", "map")

        p = lambda k: self.get_parameter(k).get_parameter_value().string_value
        self.registered_topic = p("registered_topic")
        self.filtered_topic = p("filtered_topic")
        self.odom_frame = p("odom_frame")
        self.base_frame = p("base_frame")
        self.lidar_frame = p("lidar_frame")
        self.map_frame = p("map_frame")

        self.buffer = Buffer(node=self)
        self.listener = TransformListener(self.buffer, self)

        qos = QoSProfile(depth=5, history=HistoryPolicy.KEEP_LAST,
                         reliability=ReliabilityPolicy.RELIABLE)
        self._latest = {}
        self.create_subscription(PointCloud2, self.registered_topic,
                                 lambda m: self._cb("registered", m), qos)
        self.create_subscription(PointCloud2, self.filtered_topic,
                                 lambda m: self._cb("filtered", m), qos)

        self.create_timer(2.0, self._report)
        self.get_logger().info(
            "check_frame_tilt started; 每 2 s 打印一次，Ctrl-C 退出")

    def _cb(self, key, msg):
        self._latest[key] = msg

    def _lookup(self, target, source):
        try:
            return self.buffer.lookup_transform(target, source, rclpy.time.Time())
        except Exception as ex:  # tf2 各种异常都归到这里
            return str(ex)

    def _to_frame(self, msg, target):
        """把点云搬到 target 系；搬不动就返回 (None, 原因)。"""
        if msg.header.frame_id == target:
            return read_xyz(msg), None
        try:
            t = self.buffer.lookup_transform(
                target, msg.header.frame_id, rclpy.time.Time())
        except Exception as ex:
            return None, "TF %s->%s 失败: %s" % (msg.header.frame_id, target, ex)
        q = t.transform.rotation
        tr = t.transform.translation
        pts = read_xyz(msg)
        if pts.size == 0:
            return pts, None
        # 手写四元数旋转，避免再依赖 tf2 的点云转换绑定
        x, y, z, w = q.x, q.y, q.z, q.w
        r = np.array([
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ])
        return pts @ r.T + np.array([tr.x, tr.y, tr.z]), None

    def _report(self):
        out = []
        out.append("=" * 74)
        out.append("[TF] 每一段的 rpy（度）——15° 俯仰应该只出现在 baselink->mid360")
        for label, tgt, src in (
                ("map->odom     ", self.map_frame, self.odom_frame),
                ("odom->baselink", self.odom_frame, self.base_frame),
                ("baselink->mid360", self.base_frame, self.lidar_frame)):
            res = self._lookup(tgt, src)
            if isinstance(res, TransformStamped):
                out.append("  %-14s %s" % (label.strip(), fmt_tf(res)))
            else:
                out.append("  %-14s 查不到: %s" % (label.strip(), res))

        out.append("[地面法向倾角] 0 度 = 地面和该坐标系的 XY 平面平行")
        for key, topic in (("registered", self.registered_topic),
                           ("filtered", self.filtered_topic)):
            msg = self._latest.get(key)
            if msg is None:
                out.append("  %-22s 还没收到数据（话题 %s）" % (topic, topic))
                continue
            out.append("  %s  (frame_id=%s, %d 点)"
                       % (topic, msg.header.frame_id or "<空>",
                          msg.width * msg.height))
            # 在它自己的坐标系里
            own = read_xyz(msg)
            res = ground_tilt_deg(own)
            out.append("    在自身 %-9s: %s" % (
                msg.header.frame_id or "?",
                "算不出（点太少）" if res is None
                else "倾角 %.2f 度（用 %d 个地面点）" % res))
            # 搬到 odom 里 —— 局部代价地图就是在 odom 里切的
            pts, err = self._to_frame(msg, self.odom_frame)
            if err:
                out.append("    在 odom      : %s" % err)
            else:
                res = ground_tilt_deg(pts)
                out.append("    在 odom      : %s" % (
                    "算不出（点太少）" if res is None
                    else "倾角 %.2f 度（用 %d 个地面点）" % res))
        out.append("=" * 74)
        sys.stdout.write("\n".join(out) + "\n")
        sys.stdout.flush()


def main():
    rclpy.init()
    try:
        rclpy.spin(TiltChecker())
    except KeyboardInterrupt:
        pass
    finally:
        rclpy.shutdown()


if __name__ == "__main__":
    main()
