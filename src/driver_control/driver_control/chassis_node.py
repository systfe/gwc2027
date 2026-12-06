"""gwc2027 STM32 底盘速度与通用执行器 UDP 驱动节点。

职责边界：
  - 从唯一运行配置 src/config/robot.yaml 加载断联超时、目标地址、周期与话题名；
  - 订阅 /cmd_vel（geometry_msgs/Twist）与 /actuator_cmd（std_msgs/Int32MultiArray），
    以固定周期向 STM32 发送 106 字节合帧 UDP 报文；
  - 严格执行断联超时急停门控：超过 chassis_cmd_timeout 未收到有效 /cmd_vel 即强制下发零速；
  - 遵循薄通道红线：对执行器只做通用槽位原语校验与重发透传，不绑定任何舵机编号或业务动作。
"""

from __future__ import annotations

import math
from pathlib import Path
import socket
import time

from geometry_msgs.msg import Twist
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Int32MultiArray

from driver_control.chassis_protocol import (
    ACTION_ID_IDLE,
    ACTION_ID_TABLE,
    ActuatorSlot,
    UINT8_MAX,
    UINT8_MIN,
    ZERO_VELOCITY,
    encode_command_frame,
    parse_actuator_array,
    resolve_active_velocity,
    validate_velocity,
)
from driver_control.config_loader import load_robot_config

TOPIC_QUEUE_DEPTH = 10
PORT_MAX = 65535


def _require_positive_float(name: str, value: object) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f"{name} 必须为数值，实际={value!r}")
    numeric = float(value)
    if not math.isfinite(numeric) or numeric <= 0.0:
        raise ValueError(f"{name} 必须为正有限数值，实际={numeric}")
    return numeric


def _require_int_bounds(name: str, value: object, lower: int, upper: int) -> int:
    if isinstance(value, bool) or not isinstance(value, int):
        raise ValueError(f"{name} 必须为整数，实际={value!r}")
    if value < lower or value > upper:
        raise ValueError(f"{name} 超出范围 [{lower}, {upper}]，实际={value}")
    return value


class Stm32ChassisNode(Node):
    """订阅 /cmd_vel 与通用执行器通道并按固定周期向 STM32 下发 UDP 控制帧。"""

    def __init__(self) -> None:
        super().__init__("stm32_chassis_node")

        self.declare_parameter("config_path", "")
        raw_config_path = str(self.get_parameter("config_path").value).strip()
        config_path = Path(raw_config_path).expanduser().resolve() if raw_config_path else None

        robot_cfg = load_robot_config(config_path)
        self._cmd_timeout = _require_positive_float(
            "chassis_cmd_timeout", robot_cfg.get("chassis_cmd_timeout")
        )

        chassis_cfg = robot_cfg.get("chassis")
        if not isinstance(chassis_cfg, dict):
            raise ValueError("src/config/robot.yaml 缺少 chassis 配置段。")

        self._bind_address = str(chassis_cfg["bind_address"]).strip()
        self._host_port = _require_int_bounds(
            "chassis.host_port", chassis_cfg["host_port"], 0, PORT_MAX
        )
        self._mcu_address = str(chassis_cfg["mcu_address"]).strip()
        if not self._mcu_address:
            raise ValueError("chassis.mcu_address 不能为空。")
        self._mcu_port = _require_int_bounds(
            "chassis.mcu_port", chassis_cfg["mcu_port"], 1, PORT_MAX
        )
        self._tx_interval = _require_positive_float(
            "chassis.tx_interval", chassis_cfg["tx_interval"]
        )
        self._cmd_vel_topic = str(chassis_cfg["cmd_vel_topic"]).strip()
        self._actuator_topic = str(chassis_cfg["actuator_topic"]).strip()
        self._action_repeat_frames = _require_int_bounds(
            "chassis.action_repeat_frames", chassis_cfg["action_repeat_frames"], 1, 10_000
        )
        self._flags = _require_int_bounds(
            "chassis.flags", chassis_cfg["flags"], UINT8_MIN, UINT8_MAX
        )
        self._ctrl_mode = _require_int_bounds(
            "chassis.ctrl_mode", chassis_cfg["ctrl_mode"], UINT8_MIN, UINT8_MAX
        )
        self._log_interval = _require_positive_float(
            "chassis.log_interval", chassis_cfg["log_interval"]
        )

        self._socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._socket.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self._socket.bind((self._bind_address, self._host_port))

        self._start_time = time.monotonic()
        self._sequence = 0
        self._target_velocity = ZERO_VELOCITY
        self._last_cmd_vel_update: float | None = None
        self._cmd_vel_timed_out = False
        self._pending_slots: tuple[ActuatorSlot, ...] = ()
        self._pending_action_frames = 0
        self._last_send_error_log = 0.0
        self._send_error_count = 0

        self.create_subscription(
            Twist, self._cmd_vel_topic, self._on_cmd_vel, TOPIC_QUEUE_DEPTH
        )
        self.create_subscription(
            Int32MultiArray, self._actuator_topic, self._on_actuator_cmd, TOPIC_QUEUE_DEPTH
        )
        self._tx_timer = self.create_timer(self._tx_interval, self._on_tx_timer)

        self.get_logger().info(
            f"[阶段: 底盘驱动就绪] UDP {self._bind_address}:{self._host_port} -> "
            f"{self._mcu_address}:{self._mcu_port} | 话题={self._cmd_vel_topic}, "
            f"{self._actuator_topic} | 周期={self._tx_interval:.3f}s | "
            f"断联急停超时={self._cmd_timeout:.3f}s | 动作重发={self._action_repeat_frames}帧"
        )

    def _on_cmd_vel(self, msg: Twist) -> None:
        try:
            velocity = validate_velocity(msg.linear.x, msg.linear.y, msg.angular.z)
        except ValueError as exc:
            # 非法速度不刷新时间戳，确保故障发布者仍会被超时门控拦截停车
            self.get_logger().error(f"[指令拒收] /cmd_vel 非法：{exc}")
            return

        self._target_velocity = velocity
        self._last_cmd_vel_update = time.monotonic()
        self._cmd_vel_timed_out = False

    def _on_actuator_cmd(self, msg: Int32MultiArray) -> None:
        try:
            slots = parse_actuator_array(msg.data)
        except ValueError as exc:
            self.get_logger().error(f"[指令拒收] {self._actuator_topic} 非法：{exc}")
            return

        # 重发多帧用于对抗无 ACK 的 UDP 丢包，计数归零后自动恢复 action_id=0 空闲帧
        self._pending_slots = slots
        self._pending_action_frames = self._action_repeat_frames
        first = slots[0]
        self.get_logger().info(
            f"[阶段: 执行器透传] 接收 {len(slots)} 槽指令，重发 {self._action_repeat_frames} 帧，"
            f"首槽=(type={first.type_id}, motor={first.motor}, "
            f"p1={first.param1}, p2={first.param2}, p3={first.param3})"
        )

    def _on_tx_timer(self) -> None:
        now = time.monotonic()
        velocity, timed_out = resolve_active_velocity(
            command=self._target_velocity,
            last_update=self._last_cmd_vel_update,
            now=now,
            timeout=self._cmd_timeout,
        )
        if timed_out and not self._cmd_vel_timed_out:
            self._cmd_vel_timed_out = True
            if self._target_velocity != ZERO_VELOCITY:
                self.get_logger().warn(
                    f"[安全门控] {self._cmd_vel_topic} 超过 {self._cmd_timeout:.3f}s "
                    "未更新，强制下发零速急停。"
                )

        if self._pending_action_frames > 0:
            action_id = ACTION_ID_TABLE
            slots = self._pending_slots
            self._pending_action_frames -= 1
        else:
            action_id = ACTION_ID_IDLE
            slots = ()

        frame = encode_command_frame(
            sequence=self._sequence,
            uptime=now - self._start_time,
            velocity=velocity,
            slots=slots,
            action_id=action_id,
            flags=self._flags,
            ctrl_mode=self._ctrl_mode,
        )
        self._send_frame(frame, now)

    def _send_frame(self, frame: bytes, now: float) -> None:
        try:
            self._socket.sendto(frame, (self._mcu_address, self._mcu_port))
            self._sequence = (self._sequence + 1) & 0xFFFF
        except OSError as exc:
            self._send_error_count += 1
            if (now - self._last_send_error_log) >= self._log_interval:
                self._last_send_error_log = now
                self.get_logger().error(
                    f"[通信告警] 底盘 UDP 发送失败 ({self._mcu_address}:{self._mcu_port})："
                    f"{exc}（累计失败={self._send_error_count}）"
                )

    def close(self) -> None:
        """节点退出前补发一帧零速空闲帧再关闭套接字，避免底盘锁存在退出前速度。"""
        try:
            stop_frame = encode_command_frame(
                sequence=self._sequence,
                uptime=time.monotonic() - self._start_time,
                velocity=ZERO_VELOCITY,
                slots=(),
                action_id=ACTION_ID_IDLE,
                flags=self._flags,
                ctrl_mode=self._ctrl_mode,
            )
            self._socket.sendto(stop_frame, (self._mcu_address, self._mcu_port))
        except OSError as exc:
            self.get_logger().warn(f"退出时发送零速保护帧失败：{exc}")
        finally:
            self._socket.close()


def main() -> None:
    """底盘与通用执行器驱动节点入口。"""
    rclpy.init()
    node = Stm32ChassisNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
