"""gwc2027 STM32 UDP IMU ROS 2 驱动节点。

职责边界：
  - 从唯一运行配置 src/config/robot.yaml 加载端口、话题、frame_id 与时间戳策略；
  - 向规范话题 /imu 发布 sensor_msgs/Imu（RELIABLE + VOLATILE，同时兼容 fast_LIMO 与 BEST_EFFORT 订阅者）；
  - 当 timestamp_source 为 ptp 时严格校验 PTP 锁定状态，未锁定直接报错丢帧，严禁静默切回宿主机时间。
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
    ImuPacketFrame,
    NANOSECONDS_PER_SECOND,
    PtpNotLockedError,
    VALID_TIMESTAMP_SOURCES,
    decode_g354_burst,
    parse_imu5_packet,
    resolve_imu_timestamp,
)

UDP_RECEIVE_BUFFER_SIZE = 2048
UDP_POLL_TIMEOUT = 0.2      # 单位：秒；确保无数据包时也能及时响应退出与 ROS 图查询
PTP_DELTA_WINDOW_SIZE = 500


class Stm32ImuNode(Node):
    """接收 STM32 IMU5 UDP 报文并发布标准传感器 QoS 的 /imu 话题。"""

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
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )
        self._publisher = self.create_publisher(Imu, self._topic, imu_qos)

        self._socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._socket.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self._socket.bind((self._bind_address, self._port))
        self._socket.settimeout(UDP_POLL_TIMEOUT)

        self._published_count = 0
        self._protocol_drop_count = 0
        self._ptp_drop_count = 0
        self._last_ptp_error_log = 0.0
        self._last_protocol_error_log = 0.0
        self._last_delta_log = 0.0
        self._ptp_deltas: collections.deque[float] = collections.deque(maxlen=PTP_DELTA_WINDOW_SIZE)

        self.get_logger().info(
            f"[阶段: IMU 节点就绪] 监听 UDP {self._bind_address}:{self._port} -> "
            f"话题 {self._topic} (frame_id={self._frame_id}, "
            f"timestamp_source={self._timestamp_source}, qos=RELIABLE)"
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
                rclpy.spin_once(self, timeout_sec=0.0)
                continue
            except OSError as exc:
                self.get_logger().error(f"IMU UDP 接收失败：{exc}")
                raise

            try:
                frames = parse_imu5_packet(packet)
            except ValueError as exc:
                self._protocol_drop_count += 1
                self._log_protocol_error_throttled(f"IMU5 报文解析失败：{exc}")
                rclpy.spin_once(self, timeout_sec=0.0)
                continue

            # 同组多帧按 PTP 时间单调序发布，防止乱序帧触发 LIO 滤波器回退
            frames.sort(key=lambda item: item.ptp_epoch)
            for frame in frames:
                self._handle_frame(frame, receive_epoch)

            rclpy.spin_once(self, timeout_sec=0.0)

    def close(self) -> None:
        """释放 UDP 套接字资源。"""
        self._socket.close()

    def _handle_frame(self, frame: ImuPacketFrame, receive_epoch: int) -> None:
        try:
            sample = decode_g354_burst(
                frame.payload,
                gyro_scale=self._gyro_scale,
                accel_scale=self._accel_scale,
            )
            sec, nanosec, stamp_epoch = resolve_imu_timestamp(
                frame=frame,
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
            self._log_protocol_error_throttled(f"IMU 帧解码或时间戳异常：{exc}")
            return

        msg = Imu()
        msg.header.frame_id = self._frame_id
        msg.header.stamp = Time(sec=sec, nanosec=nanosec)

        # 按 sensor_msgs/Imu 规范，首元素置 -1.0 表示本驱动不提供融合姿态四元数
        msg.orientation_covariance[0] = -1.0
        msg.angular_velocity.x = sample.angular_velocity[0]
        msg.angular_velocity.y = sample.angular_velocity[1]
        msg.angular_velocity.z = sample.angular_velocity[2]
        msg.linear_acceleration.x = sample.linear_acceleration[0]
        msg.linear_acceleration.y = sample.linear_acceleration[1]
        msg.linear_acceleration.z = sample.linear_acceleration[2]

        self._publisher.publish(msg)
        self._published_count += 1

        if self._timestamp_source == "ptp":
            self._record_ptp_delta(frame, stamp_epoch)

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

    def _record_ptp_delta(self, frame: ImuPacketFrame, stamp_epoch: int) -> None:
        delta = (time.time_ns() - stamp_epoch) / NANOSECONDS_PER_SECOND
        self._ptp_deltas.append(delta)

        now = time.monotonic()
        if (now - self._last_delta_log) < self._log_interval:
            return
        self._last_delta_log = now

        samples = list(self._ptp_deltas)
        avg_val = sum(samples) / len(samples)
        std_val = statistics.pstdev(samples) if len(samples) > 1 else 0.0
        self.get_logger().info(
            "PTP 延迟统计 (host_now - imu_ptp, 秒): "
            f"cur={delta:.6f} avg={avg_val:.6f} min={min(samples):.6f} "
            f"max={max(samples):.6f} std={std_val:.6f} "
            f"pub={self._published_count} seq={frame.sequence}"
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
