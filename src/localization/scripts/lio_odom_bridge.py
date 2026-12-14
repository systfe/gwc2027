#!/usr/bin/env python3
"""FAST-LIMO 里程计坐标系与协方差规整桥（供 robot_localization EKF 融合消费）。

为何需要本节点（在不修改 src/third_party/fast_LIMO 上游源码前提下解决三处上游缺陷）：
  1. LimoWrapper.cpp:351 将输出 Odometry 的 header.frame_id 硬编码为 "map" 且 child_frame_id 为空；
     若直接喂给在 odom 系运行的 ekf_node，会触发 map->odom 变换叠加发车点偏移；
  2. Localizer.cpp:210 在 3 秒静止校准完成前输出全零 36 维协方差，直接输入 EKF 会导致奇异更新；
  3. Localizer.cpp:215-218 将位置与姿态协方差块对调，改用稳定正定对角阵避免滤波器数值病态。
"""

from __future__ import annotations

import math

from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

DEFAULT_POSE_COV_DIAG = (0.0025, 0.0025, 0.01, 0.005, 0.005, 0.001)
DEFAULT_TWIST_COV_DIAG = (0.01, 0.01, 0.02, 0.01, 0.01, 0.005)


def is_lio_calibrated(msg: Odometry) -> bool:
    """判定 FAST-LIMO 是否已完成上电静止校准（校准前 Localizer 输出全零协方差）。"""
    return any(math.isfinite(val) and abs(val) > 0.0 for val in msg.pose.covariance)


def _diagonal_covariance(diag: tuple[float, float, float, float, float, float]) -> list[float]:
    matrix = [0.0] * 36
    for idx, val in enumerate(diag):
        matrix[idx * 7] = float(val)
    return matrix


def normalize_lio_odometry(
    msg: Odometry,
    *,
    odom_frame: str = "odom",
    base_frame: str = "base_link",
    pose_cov_diag: tuple[float, float, float, float, float, float] = DEFAULT_POSE_COV_DIAG,
    twist_cov_diag: tuple[float, float, float, float, float, float] = DEFAULT_TWIST_COV_DIAG,
) -> Odometry | None:
    """将 /fast_limo/body 规整为 REP-105 odom->base_link 里程计；未校准或含非有限值返回 None。"""
    if not is_lio_calibrated(msg):
        return None

    pos = msg.pose.pose.position
    ori = msg.pose.pose.orientation
    lin = msg.twist.twist.linear
    ang = msg.twist.twist.angular
    values = (
        pos.x, pos.y, pos.z,
        ori.x, ori.y, ori.z, ori.w,
        lin.x, lin.y, lin.z,
        ang.x, ang.y, ang.z,
    )
    if not all(math.isfinite(v) for v in values):
        return None

    out = Odometry()
    out.header.stamp = msg.header.stamp
    out.header.frame_id = odom_frame
    out.child_frame_id = base_frame
    out.pose.pose = msg.pose.pose
    out.twist.twist = msg.twist.twist
    out.pose.covariance = _diagonal_covariance(pose_cov_diag)
    out.twist.covariance = _diagonal_covariance(twist_cov_diag)
    return out


class LioOdomBridgeNode(Node):
    """订阅 /localization/lio_body 并发布规整后的 /localization/lio_odom。"""

    def __init__(self) -> None:
        super().__init__("lio_odom_bridge")
        self.declare_parameter("input_topic", "/localization/lio_body")
        self.declare_parameter("output_topic", "/localization/lio_odom")
        self.declare_parameter("odom_frame", "odom")
        self.declare_parameter("base_frame", "base_link")

        self._input_topic = str(self.get_parameter("input_topic").value).strip()
        self._output_topic = str(self.get_parameter("output_topic").value).strip()
        self._odom_frame = str(self.get_parameter("odom_frame").value).strip()
        self._base_frame = str(self.get_parameter("base_frame").value).strip()

        self._calibrated_logged = False
        self._pub = self.create_publisher(Odometry, self._output_topic, 10)
        self.create_subscription(Odometry, self._input_topic, self._on_odom, 10)
        self.get_logger().info(
            f"[阶段: LIO 里程计规整桥就绪] {self._input_topic} -> {self._output_topic} "
            f"({self._odom_frame} -> {self._base_frame})"
        )

    def _on_odom(self, msg: Odometry) -> None:
        normalized = normalize_lio_odometry(
            msg, odom_frame=self._odom_frame, base_frame=self._base_frame
        )
        if normalized is None:
            return
        if not self._calibrated_logged:
            self._calibrated_logged = True
            self.get_logger().info("[阶段: FAST-LIMO 校准完成] 开始向 EKF 输送规整 LIO 位姿。")
        self._pub.publish(normalized)


def main() -> None:
    rclpy.init()
    node = LioOdomBridgeNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
