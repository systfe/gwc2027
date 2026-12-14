"""gwc2027 STM32 v2 UDP IMU ROS 2 驱动节点。

职责边界：
  - 从唯一运行配置 src/config/robot.yaml 加载端口（默认 55155）、话题、frame_id 与时间戳策略；
  - 解析 STM32 v2 IMU 报文（0x82 / TLV 0x1101），向 /imu 发布 sensor_msgs/Imu
    （RELIABLE + VOLATILE 浅队列，同时兼容 fast_LIMO 与 BEST_EFFORT 订阅者）；
  - 当 timestamp_source 为 ptp 时严格校验 ptp_locked，未锁定直接报错丢帧，严禁静默切回宿主机时间；
  - 在发布边界严格校验时间戳单调递增并统计序列号丢帧，防止乱序/重复包向定位注入非正 dt；
  - 遇到固件 0x1102 UART 原始诊断帧时跳过发布并限频提示。
"""

from __future__ import annotations

import collections
from pathlib import Path
import socket
import statistics
import time

from builtin_interfaces.msg import Time
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Imu

from driver_control.config_loader import load_robot_config
from driver_control.imu_protocol import (
    DecodedImuSample,
    ImuStreamGuard,
    NANOSECONDS_PER_SECOND,
    PtpNotLockedError,
    VALID_TIMESTAMP_SOURCES,
    decode_imu_frame,
    resolve_imu_timestamp,
)

UDP_RECEIVE_BUFFER_SIZE = 2048
UDP_POLL_TIMEOUT = 0.2      # 单位：秒；确保无数据包时也能及时响应退出与 ROS 图查询
ROS_SPIN_INTERVAL = 0.05    # 单位：秒；200 Hz 收包下按固定节拍轮询 ROS 回调，降低主循环抖动
IMU_QOS_DEPTH = 50          # 浅队列深度：200 Hz 下提供 250 ms 抖动余量，兼顾防丢帧与低延迟
PTP_DELTA_WINDOW_SIZE = 500

# 基于 Epson M-G354 200 Hz 静置实测方差保守设定的对角协方差（供无雷达模式 EKF 融合角速度，避免零协方差奇异）
IMU_GYRO_COVARIANCE = (
    1e-5, 0.0, 0.0,
    0.0, 1e-5, 0.0,
    0.0, 0.0, 1e-5,
)
IMU_ACCEL_COVARIANCE = (
    1e-3, 0.0, 0.0,
    0.0, 1e-3, 0.0,
    0.0, 0.0, 1e-3,
)


class Stm32ImuNode(Node):
    """接收 STM32 v2 IMU UDP 报文并发布标准 /imu 话题。"""

    def __init__(self) -> None:
        super().__init__("stm32_imu_node")

        self.declare_parameter("config_path", "")
        raw_config_path = str(self.get_parameter("config_path").value).strip()
        config_path = Path(raw_config_path).expanduser().resolve() if raw_config_path else None

        robot_cfg = load_robot_config(config_path)
        imu_cfg = robot_cfg.get("imu")
        if not isinstance(imu_cfg, dict):
            raise ValueError("src/config/robot.yaml 缺少 imu 配置段。")

        self._bind_address = str(imu_cfg["bind_address"])
        self._port = int(imu_cfg["port"])
        self._topic = str(imu_cfg["topic"])
        self._frame_id = str(imu_cfg["frame_id"])
        self._timestamp_source = str(imu_cfg["timestamp_source"])
        self._stamp_offset = float(imu_cfg["stamp_offset"])
        self._gyro_scale = float(imu_cfg["gyro_scale"])
        self._accel_scale = float(imu_cfg["accel_scale"])
        self._log_interval = float(imu_cfg["log_interval"])

        if self._timestamp_source not in VALID_TIMESTAMP_SOURCES:
            raise ValueError(
                f"imu.timestamp_source 配置非法：'{self._timestamp_source}'，"
                f"仅允许 {VALID_TIMESTAMP_SOURCES}"
            )

        # 使用 RELIABLE + VOLATILE（浅队列，与 rslidar_sdk 一致）：
        # 既兼容不改上游源码的 fast_LIMO（RELIABLE 订阅），又向下兼容 BEST_EFFORT 订阅者（见 ADR-0005）
        imu_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=IMU_QOS_DEPTH,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )
        self._publisher = self.create_publisher(Imu, self._topic, imu_qos)

        self._socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._socket.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self._socket.bind((self._bind_address, self._port))
        self._socket.settimeout(UDP_POLL_TIMEOUT)

        self._stream_guard = ImuStreamGuard()
        self._published_count = 0
        self._protocol_drop_count = 0
        self._ptp_drop_count = 0
        self._raw_diag_count = 0
        self._last_ptp_error_log = 0.0
        self._last_protocol_error_log = 0.0
        self._last_non_monotonic_log = 0.0
        self._last_raw_diag_log = 0.0
        self._last_delta_log = time.monotonic()
        self._window_published_start = 0
        self._last_spin = time.monotonic()
        self._ptp_deltas: collections.deque[float] = collections.deque(maxlen=PTP_DELTA_WINDOW_SIZE)

        self.get_logger().info(
            f"[阶段: IMU 节点就绪] 监听 v2 UDP {self._bind_address}:{self._port} -> "
            f"话题 {self._topic} (frame_id={self._frame_id}, "
            f"timestamp_source={self._timestamp_source}, qos=RELIABLE；"
            "注意固件 IMU 目的地固定为 192.168.101.102)"
        )
        if self._timestamp_source == "host_receive":
            self.get_logger().warn(
                "当前 imu.timestamp_source=host_receive（仅限无 PTP 桌面测试），"
                "实车运行请务必改回 ptp。"
            )

    def spin_udp_loop(self) -> None:
        """单线程阻塞收包循环：低抖动解包发布并周期性处理 ROS 回调。"""
        while rclpy.ok():
            try:
                packet, _sender = self._socket.recvfrom(UDP_RECEIVE_BUFFER_SIZE)
                receive_epoch = time.time_ns()
            except socket.timeout:
                self._spin_ros_if_due(force=True)
                continue
            except OSError as exc:
                self.get_logger().error(f"IMU UDP 接收失败：{exc}")
                raise

            try:
                sample = decode_imu_frame(
                    packet,
                    gyro_scale=self._gyro_scale,
                    accel_scale=self._accel_scale,
                )
            except ValueError as exc:
                self._protocol_drop_count += 1
                self._log_protocol_error_throttled(f"STM32 v2 IMU 报文解析失败：{exc}")
                self._spin_ros_if_due()
                continue

            if sample is None:
                self._raw_diag_count += 1
                self._log_raw_diag_throttled()
                self._spin_ros_if_due()
                continue

            self._publish_sample(sample, receive_epoch)
            self._spin_ros_if_due()

    def _spin_ros_if_due(self, *, force: bool = False) -> None:
        """按固定周期触发 ROS 回调，避免 200 Hz 下逐帧进入 rclpy executor 增加抖动。"""
        now = time.monotonic()
        if force or (now - self._last_spin) >= ROS_SPIN_INTERVAL:
            self._last_spin = now
            rclpy.spin_once(self, timeout_sec=0.0)

    def close(self) -> None:
        """释放 UDP 套接字资源。"""
        self._socket.close()

    def _publish_sample(self, sample: DecodedImuSample, receive_epoch: int) -> None:
        try:
            sec, nanosec, stamp_epoch = resolve_imu_timestamp(
                sample=sample,
                receive_epoch=receive_epoch,
                timestamp_source=self._timestamp_source,
                stamp_offset=self._stamp_offset,
            )
        except PtpNotLockedError as exc:
            self._ptp_drop_count += 1
            self._log_ptp_error_throttled(str(exc))
            return
        except ValueError as exc:
            self._protocol_drop_count += 1
            self._log_protocol_error_throttled(f"IMU 时间戳异常：{exc}")
            return

        prev_stamp = self._stream_guard.last_stamp_epoch
        if not self._stream_guard.accept(sample.sequence, stamp_epoch):
            self._log_non_monotonic_throttled(sample.sequence, stamp_epoch, prev_stamp)
            return

        msg = Imu()
        msg.header.frame_id = self._frame_id
        msg.header.stamp = Time(sec=sec, nanosec=nanosec)

        # 按 sensor_msgs/Imu 规范，首元素置 -1.0 表示本驱动不提供融合姿态四元数
        msg.orientation_covariance[0] = -1.0
        msg.angular_velocity.x = sample.angular_velocity[0]
        msg.angular_velocity.y = sample.angular_velocity[1]
        msg.angular_velocity.z = sample.angular_velocity[2]
        msg.angular_velocity_covariance = IMU_GYRO_COVARIANCE
        msg.linear_acceleration.x = sample.linear_acceleration[0]
        msg.linear_acceleration.y = sample.linear_acceleration[1]
        msg.linear_acceleration.z = sample.linear_acceleration[2]
        msg.linear_acceleration_covariance = IMU_ACCEL_COVARIANCE

        self._publisher.publish(msg)
        self._published_count += 1

        if self._timestamp_source == "ptp":
            self._record_ptp_delta(sample, stamp_epoch)

    def _log_ptp_error_throttled(self, message: str) -> None:
        now = time.monotonic()
        if (now - self._last_ptp_error_log) < self._log_interval:
            return
        self._last_ptp_error_log = now
        self.get_logger().error(
            f"[时间同步告警] {message}（累计因 PTP 失锁丢弃={self._ptp_drop_count}；"
            "请核查 ptp4l 与有线网连接）"
        )

    def _log_protocol_error_throttled(self, message: str) -> None:
        now = time.monotonic()
        if (now - self._last_protocol_error_log) < self._log_interval:
            return
        self._last_protocol_error_log = now
        self.get_logger().error(
            f"[协议校验告警] {message}（累计协议丢弃={self._protocol_drop_count}）"
        )

    def _log_non_monotonic_throttled(
        self, sequence: int, stamp_epoch: int, prev_stamp_epoch: int | None
    ) -> None:
        now = time.monotonic()
        if (now - self._last_non_monotonic_log) < self._log_interval:
            return
        self._last_non_monotonic_log = now
        self.get_logger().warn(
            "[时间单调性告警] 丢弃非递增时间戳 IMU 帧："
            f"seq={sequence} stamp={stamp_epoch} prev={prev_stamp_epoch} "
            f"（累计拦截={self._stream_guard.non_monotonic_drops}）"
        )

    def _log_raw_diag_throttled(self) -> None:
        now = time.monotonic()
        if (now - self._last_raw_diag_log) < self._log_interval:
            return
        self._last_raw_diag_log = now
        self.get_logger().warn(
            f"[IMU 诊断帧] 收到固件 UART 原始字节块 0x1102，已跳过发布（累计={self._raw_diag_count}）"
        )

    def _record_ptp_delta(self, sample: DecodedImuSample, stamp_epoch: int) -> None:
        delta = (time.time_ns() - stamp_epoch) / NANOSECONDS_PER_SECOND
        self._ptp_deltas.append(delta)

        now = time.monotonic()
        elapsed = now - self._last_delta_log
        if elapsed < self._log_interval:
            return
        self._last_delta_log = now
        window_count = self._published_count - self._window_published_start
        self._window_published_start = self._published_count
        measured_rate = window_count / elapsed if elapsed > 0.0 else 0.0

        samples = list(self._ptp_deltas)
        avg_val = sum(samples) / len(samples)
        std_val = statistics.pstdev(samples) if len(samples) > 1 else 0.0
        self.get_logger().info(
            "PTP 延迟统计 (host_now - imu_ptp, 秒): "
            f"cur={delta:.6f} avg={avg_val:.6f} min={min(samples):.6f} "
            f"max={max(samples):.6f} std={std_val:.6f} | "
            f"rate={measured_rate:.1f}Hz drop={self._stream_guard.sequence_drops} "
            f"non_mono={self._stream_guard.non_monotonic_drops} "
            f"timing={sample.timing_mode} pub={self._published_count} seq={sample.sequence}"
        )


def main() -> None:
    rclpy.init()
    node = Stm32ImuNode()
    try:
        node.spin_udp_loop()
    except KeyboardInterrupt:
        pass
    finally:
        node.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
