"""gwc2027 STM32 v2 底盘双舵轮闭环、通用执行器透传与轮速里程计驱动节点。

职责边界：
  - 单源读取 src/config/robot.yaml 的底盘端口、断联急停超时与双舵轮几何/ID 参数；
  - 双向通信 STM32 v2 TLV 协议：50 Hz 下发 0x01 控制帧，非阻塞排空 200 Hz 的 0x81 反馈帧；
  - 上位机承接双对角舵轮（FR + BL）逆运动学（CMD 14 + CMD 51）、正运动学轮速里程计
    （/wheel_odom）与非阻塞 AK60 碰限位找零状态机（/chassis/home_swerve）；
  - 自动在任一舵轮 AK60 离线时周期补发 CMD 18 探测，严格遵守固件 CMD 60/61 独占帧约束，
    并对外发布轻量 JSON 快照 /chassis/state（含 ESTOP 与光电 IO）；
  - 遵循 ADR-0002 薄通道红线：/actuator_cmd 原样透传通用动作槽，不绑定任何上装业务动作。
"""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass
import json
import math
from pathlib import Path
import socket
import time

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Int32MultiArray, String
from std_srvs.srv import Trigger

from driver_control.chassis_protocol import (
    ACTION_AK60_DISABLE,
    ACTION_AK60_POSITION,
    ACTION_EMERGENCY_RESET,
    ACTION_EMERGENCY_STOP,
    ACTION_M0601_SPEED,
    ACTION_SLOT_COUNT,
    ActuatorSlot,
    FeedbackFrame,
    SYSTEM_STATE_ESTOP,
    UINT8_MAX,
    UINT8_MIN,
    ZERO_VELOCITY,
    decode_feedback_frame,
    encode_command_frame,
    parse_actuator_array,
    resolve_active_velocity,
    validate_velocity,
)
from driver_control.config_loader import load_robot_config
from driver_control.swerve_kinematics import (
    SwerveConfig,
    SwerveHomingMachine,
    SwerveInverseSolver,
    WheelOdometryIntegrator,
    build_ak60_wakeup_slots,
    is_steering_in_physical_range,
    raw_to_heading,
    solve_forward_kinematics,
)

TOPIC_QUEUE_DEPTH = 10
PORT_MAX = 65535
UDP_RX_BUFFER_SIZE = 2048
EMERGENCY_STOP_REPEAT_FRAMES = 3
EMERGENCY_RESET_TIMEOUT = 1.5
STATE_PUBLISH_INTERVAL = 0.1
ACTUATOR_QUEUE_LIMIT = 32

# /wheel_odom 对角协方差初值（供 robot_localization EKF 融合速度使用；实车标定后可微调）
WHEEL_POSE_COVARIANCE = [
    0.05, 0.0, 0.0, 0.0, 0.0, 0.0,
    0.0, 0.05, 0.0, 0.0, 0.0, 0.0,
    0.0, 0.0, 1e6, 0.0, 0.0, 0.0,
    0.0, 0.0, 0.0, 1e6, 0.0, 0.0,
    0.0, 0.0, 0.0, 0.0, 1e6, 0.0,
    0.0, 0.0, 0.0, 0.0, 0.0, 0.05,
]
WHEEL_TWIST_COVARIANCE = [
    0.02, 0.0, 0.0, 0.0, 0.0, 0.0,
    0.0, 0.02, 0.0, 0.0, 0.0, 0.0,
    0.0, 0.0, 1e6, 0.0, 0.0, 0.0,
    0.0, 0.0, 0.0, 1e6, 0.0, 0.0,
    0.0, 0.0, 0.0, 0.0, 1e6, 0.0,
    0.0, 0.0, 0.0, 0.0, 0.0, 0.05,
]


@dataclass
class _QueuedUserAction:
    slots: tuple[ActuatorSlot, ...]
    remaining: int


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


def _load_swerve_config(chassis_cfg: dict) -> SwerveConfig:
    raw = chassis_cfg.get("swerve")
    if not isinstance(raw, dict):
        raise ValueError("src/config/robot.yaml 缺少 chassis.swerve 配置段。")
    drive_direction = raw["drive_direction"]
    if isinstance(drive_direction, bool) or drive_direction not in (-1, 1):
        raise ValueError(f"chassis.swerve.drive_direction 仅支持 1 或 -1，实际={drive_direction!r}")
    return SwerveConfig(
        fr_ak60_id=_require_int_bounds("chassis.swerve.fr_ak60_id", raw["fr_ak60_id"], 1, 8),
        fr_m0601_id=_require_int_bounds("chassis.swerve.fr_m0601_id", raw["fr_m0601_id"], 1, 8),
        bl_ak60_id=_require_int_bounds("chassis.swerve.bl_ak60_id", raw["bl_ak60_id"], 1, 8),
        bl_m0601_id=_require_int_bounds("chassis.swerve.bl_m0601_id", raw["bl_m0601_id"], 1, 8),
        fr_zero_raw=_require_int_bounds("chassis.swerve.fr_zero_raw", raw["fr_zero_raw"], 0, 65535),
        fr_min_raw=_require_int_bounds("chassis.swerve.fr_min_raw", raw["fr_min_raw"], 0, 65535),
        fr_max_raw=_require_int_bounds("chassis.swerve.fr_max_raw", raw["fr_max_raw"], 0, 65535),
        bl_zero_raw=_require_int_bounds("chassis.swerve.bl_zero_raw", raw["bl_zero_raw"], 0, 65535),
        bl_min_raw=_require_int_bounds("chassis.swerve.bl_min_raw", raw["bl_min_raw"], 0, 65535),
        bl_max_raw=_require_int_bounds("chassis.swerve.bl_max_raw", raw["bl_max_raw"], 0, 65535),
        drive_direction=drive_direction,
        wheel_diameter=_require_positive_float("chassis.swerve.wheel_diameter", raw["wheel_diameter"]),
        wheelbase_x=_require_positive_float("chassis.swerve.wheelbase_x", raw["wheelbase_x"]),
        track_y=_require_positive_float("chassis.swerve.track_y", raw["track_y"]),
        max_wheel_speed=_require_positive_float("chassis.swerve.max_wheel_speed", raw["max_wheel_speed"]),
        speed_limit_ratio=_require_positive_float(
            "chassis.swerve.speed_limit_ratio", raw["speed_limit_ratio"]
        ),
        ak60_counts=_require_positive_float("chassis.swerve.ak60_counts", raw["ak60_counts"]),
        heading_tolerance=_require_positive_float(
            "chassis.swerve.heading_tolerance", raw["heading_tolerance"]
        ),
        kp=_require_int_bounds("chassis.swerve.kp", raw["kp"], 0, 4095),
        kd=_require_int_bounds("chassis.swerve.kd", raw["kd"], 0, 4095),
        homing_mode=str(raw["homing_mode"]).strip(),
        require_homing=bool(raw["require_homing"]),
        auto_home_on_start=bool(raw["auto_home_on_start"]),
        homing_current_threshold=_require_int_bounds(
            "chassis.swerve.homing_current_threshold", raw["homing_current_threshold"], 0, 4095
        ),
        homing_stall_hits=_require_int_bounds(
            "chassis.swerve.homing_stall_hits", raw["homing_stall_hits"], 1, 50
        ),
        homing_timeout=_require_positive_float("chassis.swerve.homing_timeout", raw["homing_timeout"]),
    )


class Stm32ChassisNode(Node):
    """订阅 /cmd_vel 与 /actuator_cmd，按 STM32 v2 双向协议驱动双舵轮并发布 /wheel_odom。"""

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
        self._host_port = _require_int_bounds("chassis.host_port", chassis_cfg["host_port"], 0, PORT_MAX)
        self._mcu_address = str(chassis_cfg["mcu_address"]).strip()
        if not self._mcu_address:
            raise ValueError("chassis.mcu_address 不能为空。")
        self._mcu_port = _require_int_bounds("chassis.mcu_port", chassis_cfg["mcu_port"], 1, PORT_MAX)
        self._feedback_port = _require_int_bounds(
            "chassis.feedback_port", chassis_cfg["feedback_port"], 0, PORT_MAX
        )
        self._tx_interval = _require_positive_float("chassis.tx_interval", chassis_cfg["tx_interval"])
        self._cmd_vel_topic = str(chassis_cfg["cmd_vel_topic"]).strip()
        self._actuator_topic = str(chassis_cfg["actuator_topic"]).strip()
        self._wheel_odom_topic = str(chassis_cfg["wheel_odom_topic"]).strip()
        self._state_topic = str(chassis_cfg["state_topic"]).strip()
        self._action_repeat_frames = _require_int_bounds(
            "chassis.action_repeat_frames", chassis_cfg["action_repeat_frames"], 1, 10
        )
        self._feedback_timeout = _require_positive_float(
            "chassis.feedback_timeout", chassis_cfg["feedback_timeout"]
        )
        self._ak60_probe_interval = _require_positive_float(
            "chassis.ak60_probe_interval", chassis_cfg["ak60_probe_interval"]
        )
        self._flags = _require_int_bounds("chassis.flags", chassis_cfg["flags"], UINT8_MIN, UINT8_MAX)
        self._ctrl_mode = _require_int_bounds(
            "chassis.ctrl_mode", chassis_cfg["ctrl_mode"], UINT8_MIN, UINT8_MAX
        )
        self._log_interval = _require_positive_float(
            "chassis.log_interval", chassis_cfg["log_interval"]
        )
        self._swerve_cfg = _load_swerve_config(chassis_cfg)

        self._socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._socket.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self._socket.bind((self._bind_address, self._host_port))
        self._socket.setblocking(False)

        self._start_time = time.monotonic()
        self._sequence = 1
        self._target_velocity = ZERO_VELOCITY
        self._last_cmd_vel_update: float | None = None
        self._cmd_vel_timed_out = False

        self._solver = SwerveInverseSolver(self._swerve_cfg)
        self._odometry = WheelOdometryIntegrator()
        self._homing = SwerveHomingMachine(self._swerve_cfg)
        self._auto_home_triggered = False
        # 启动或经历 ESTOP/板端回零后，首次收到新鲜反馈时用实测编码器同步航向记忆，防无速度指令时猛甩
        self._headings_initialized = False

        self._user_action_queue: deque[_QueuedUserAction] = deque()
        self._estop_send_frames = 0
        self._reset_deadline: float | None = None

        self._latest_feedback: FeedbackFrame | None = None
        self._last_feedback_time: float | None = None
        self._last_odom_fb_seq: int | None = None
        self._last_ak60_probe_time = 0.0
        self._last_state_pub_time = 0.0
        self._last_send_error_log = 0.0
        self._last_rx_error_log = 0.0
        self._last_gate_warn_log = 0.0
        self._send_error_count = 0
        self._rx_invalid_count = 0
        self._last_fr_cmd_raw: int | None = None
        self._last_bl_cmd_raw: int | None = None
        self._last_fr_cmd_rpm: int | None = None
        self._last_bl_cmd_rpm: int | None = None

        self.create_subscription(
            Twist, self._cmd_vel_topic, self._on_cmd_vel, TOPIC_QUEUE_DEPTH
        )
        self.create_subscription(
            Int32MultiArray, self._actuator_topic, self._on_actuator_cmd, TOPIC_QUEUE_DEPTH
        )
        self._wheel_odom_pub = self.create_publisher(
            Odometry, self._wheel_odom_topic, TOPIC_QUEUE_DEPTH
        )
        self._state_pub = self.create_publisher(String, self._state_topic, TOPIC_QUEUE_DEPTH)

        self.create_service(Trigger, "/chassis/home_swerve", self._srv_home_swerve)
        self.create_service(Trigger, "/chassis/emergency_stop", self._srv_emergency_stop)
        self.create_service(Trigger, "/chassis/emergency_reset", self._srv_emergency_reset)

        self._tx_timer = self.create_timer(self._tx_interval, self._on_tx_timer)

        self.get_logger().info(
            f"[阶段: 底盘驱动就绪] STM32 v2 UDP {self._bind_address}:{self._host_port} -> "
            f"{self._mcu_address}:{self._mcu_port} (反馈源端口={self._feedback_port}) | "
            f"周期={self._tx_interval:.3f}s | 超时急停={self._cmd_timeout:.3f}s | "
            f"舵轮 FR(AK#{self._swerve_cfg.fr_ak60_id}/M#{self._swerve_cfg.fr_m0601_id}) "
            f"BL(AK#{self._swerve_cfg.bl_ak60_id}/M#{self._swerve_cfg.bl_m0601_id}) | "
            f"homing_mode={self._swerve_cfg.homing_mode} require_homing={self._swerve_cfg.require_homing} "
            f"drive_direction={self._swerve_cfg.drive_direction}"
        )

    def _on_cmd_vel(self, msg: Twist) -> None:
        try:
            velocity = validate_velocity(msg.linear.x, msg.linear.y, msg.angular.z)
        except ValueError as exc:
            # 非法速度不刷新时间戳，确保故障发布者仍会被超时门控拦截停车
            self.get_logger().error(f"[指令拒收] {self._cmd_vel_topic} 非法：{exc}")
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

        # 急停(60)与复位(61)按固件独占帧约束转入专用高优状态，禁止与普通动作槽混发
        if any(slot.type_id == ACTION_EMERGENCY_STOP for slot in slots):
            self._trigger_emergency_stop("收到 /actuator_cmd 急停槽 60")
            return
        if any(slot.type_id == ACTION_EMERGENCY_RESET for slot in slots):
            if len(slots) != 1:
                self.get_logger().error("[指令拒收] 固件要求急停复位 61 必须独占单槽，已拒收混发帧。")
                return
            self._trigger_emergency_reset(time.monotonic())
            return

        if len(self._user_action_queue) >= ACTUATOR_QUEUE_LIMIT:
            self.get_logger().error("[指令拒收] 上层执行器发送队列已满，已丢弃新指令。")
            return

        self._user_action_queue.append(
            _QueuedUserAction(slots=slots, remaining=self._action_repeat_frames)
        )
        first = slots[0]
        self.get_logger().info(
            f"[阶段: 执行器透传] 入队 {len(slots)} 槽（重发 {self._action_repeat_frames} 帧），"
            f"首槽=(type={first.type_id}, motor={first.motor}, "
            f"p1={first.param1}, p2={first.param2}, p3={first.param3})"
        )

    def _trigger_emergency_stop(self, reason: str) -> None:
        self._target_velocity = ZERO_VELOCITY
        self._user_action_queue.clear()
        self._reset_deadline = None
        self._homing.abort(f"急停中止：{reason}")
        self._homing.invalidate("急停后须重新找零")
        self._headings_initialized = False
        self._estop_send_frames = EMERGENCY_STOP_REPEAT_FRAMES
        self.get_logger().warn(f"[安全急停] {reason}，立即独占下发 CMD 60。")

    def _trigger_emergency_reset(self, now: float) -> None:
        self._target_velocity = ZERO_VELOCITY
        self._user_action_queue.clear()
        self._estop_send_frames = 0
        self._reset_deadline = now + EMERGENCY_RESET_TIMEOUT
        self.get_logger().info("[安全复位] 开始独占下发 CMD 61，等待主板退出 ESTOP。")

    def _srv_home_swerve(self, _request: Trigger.Request, response: Trigger.Response) -> Trigger.Response:
        now = time.monotonic()
        self._drain_feedback(now)
        if not self._is_feedback_fresh(now):
            response.success = False
            response.message = "未收到控制板新鲜反馈，拒绝启动找零。"
            return response
        assert self._latest_feedback is not None
        if self._latest_feedback.system_state == SYSTEM_STATE_ESTOP:
            response.success = False
            response.message = "控制板处于 ESTOP 锁存，请先调用 /chassis/emergency_reset。"
            return response
        if self._latest_feedback.firmware_homing_busy:
            response.success = False
            response.message = "STM32 固件正在执行板端找零，请稍候。"
            return response
        if not self._are_swerve_motors_online(self._latest_feedback):
            response.success = False
            response.message = "4 台舵轮电机尚未全部在线，请确认总线供电与接线。"
            return response
        fr_ak = self._latest_feedback.ak60_by_id(self._swerve_cfg.fr_ak60_id)
        bl_ak = self._latest_feedback.ak60_by_id(self._swerve_cfg.bl_ak60_id)
        assert fr_ak is not None and bl_ak is not None
        if self._swerve_cfg.homing_mode == "stall_current":
            if (
                fr_ak.compact_feedback
                or bl_ak.compact_feedback
                or fr_ak.current_raw is None
                or bl_ak.current_raw is None
            ):
                response.success = False
                response.message = (
                    "检测到 AK60 仅上报 5 字节精简反馈（无电流采样），"
                    "禁止堵转找零，请将 homing_mode 设为 calibrated_align。"
                )
                return response
        else:
            if fr_ak.error != 0 or bl_ak.error != 0:
                response.success = False
                response.message = (
                    f"AK60 存在硬件故障码（FR=0x{fr_ak.error:02X}, BL=0x{bl_ak.error:02X}），拒绝回正。"
                )
                return response
            if not is_steering_in_physical_range(
                self._swerve_cfg, fr_ak.position_raw, bl_ak.position_raw
            ):
                response.success = False
                response.message = (
                    f"AK60 当前位置越出标定安全行程（FR={fr_ak.position_raw}, BL={bl_ak.position_raw}），"
                    "请人工复位车轮后再试。"
                )
                return response
        if self._homing.is_running:
            response.success = False
            response.message = "双舵轮回正/找零正在进行中。"
            return response

        self._target_velocity = ZERO_VELOCITY
        self._homing.start(now)
        self.get_logger().info(
            f"[阶段: 航向回正] 已启动双舵轮回正/找零（mode={self._swerve_cfg.homing_mode}）。"
        )
        response.success = True
        response.message = (
            f"已启动双舵轮回正/找零（{self._swerve_cfg.homing_mode}），请通过 /chassis/state 观察完成状态。"
        )
        return response

    def _srv_emergency_stop(self, _request: Trigger.Request, response: Trigger.Response) -> Trigger.Response:
        self._trigger_emergency_stop("收到 /chassis/emergency_stop 服务请求")
        response.success = True
        response.message = "已触发急停 CMD 60，底盘速度已清零。"
        return response

    def _srv_emergency_reset(self, _request: Trigger.Request, response: Trigger.Response) -> Trigger.Response:
        self._trigger_emergency_reset(time.monotonic())
        response.success = True
        response.message = "已发起急停复位 CMD 61，等待控制板退出 ESTOP。"
        return response

    def _is_feedback_fresh(self, now: float) -> bool:
        return (
            self._last_feedback_time is not None
            and self._latest_feedback is not None
            and (now - self._last_feedback_time) <= self._feedback_timeout
        )

    def _are_swerve_motors_online(self, feedback: FeedbackFrame | None) -> bool:
        if feedback is None:
            return False
        fr_ak = feedback.ak60_by_id(self._swerve_cfg.fr_ak60_id)
        bl_ak = feedback.ak60_by_id(self._swerve_cfg.bl_ak60_id)
        fr_m1 = feedback.m0601_by_id(self._swerve_cfg.fr_m0601_id)
        bl_m1 = feedback.m0601_by_id(self._swerve_cfg.bl_m0601_id)
        return bool(
            fr_ak and fr_ak.online
            and bl_ak and bl_ak.online
            and fr_m1 and fr_m1.online
            and bl_m1 and bl_m1.online
        )

    def _drain_feedback(self, now: float) -> None:
        """非阻塞排空 200 Hz 反馈接收缓冲，只保留最新合法帧以防 OS 队列积压延迟。"""
        while True:
            try:
                data, addr = self._socket.recvfrom(UDP_RX_BUFFER_SIZE)
            except BlockingIOError:
                break
            except OSError as exc:
                self._rx_invalid_count += 1
                if (now - self._last_rx_error_log) >= self._log_interval:
                    self._last_rx_error_log = now
                    self.get_logger().error(f"[通信告警] 底盘反馈 UDP 接收异常：{exc}")
                break

            if addr[0] != self._mcu_address or (
                self._feedback_port > 0 and addr[1] != self._feedback_port
            ):
                self._rx_invalid_count += 1
                continue

            try:
                fb = decode_feedback_frame(data)
            except ValueError as exc:
                self._rx_invalid_count += 1
                if (now - self._last_rx_error_log) >= self._log_interval:
                    self._last_rx_error_log = now
                    self.get_logger().warn(
                        f"[协议告警] 丢弃非法 0x81 反馈帧：{exc}（累计无效={self._rx_invalid_count}）"
                    )
                continue

            self._latest_feedback = fb
            self._last_feedback_time = now
            if fb.system_state == SYSTEM_STATE_ESTOP and self._homing.is_completed:
                self._homing.invalidate("检测到控制板进入 ESTOP，须复位并重新找零")

    def _publish_wheel_odom(self, now: float) -> None:
        if not self._is_feedback_fresh(now) or self._latest_feedback is None:
            return
        fb = self._latest_feedback
        if fb.sequence == self._last_odom_fb_seq:
            return
        if not self._are_swerve_motors_online(fb):
            return

        self._last_odom_fb_seq = fb.sequence
        fr_ak = fb.ak60_by_id(self._swerve_cfg.fr_ak60_id)
        bl_ak = fb.ak60_by_id(self._swerve_cfg.bl_ak60_id)
        fr_m1 = fb.m0601_by_id(self._swerve_cfg.fr_m0601_id)
        bl_m1 = fb.m0601_by_id(self._swerve_cfg.bl_m0601_id)
        assert fr_ak and bl_ak and fr_m1 and bl_m1

        vel = solve_forward_kinematics(
            self._swerve_cfg,
            fr_pos_raw=fr_ak.position_raw,
            bl_pos_raw=bl_ak.position_raw,
            fr_fb_speed=fr_m1.speed,
            bl_fb_speed=bl_m1.speed,
        )
        pose = self._odometry.update(vel, now)

        msg = Odometry()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "odom"
        msg.child_frame_id = "base_link"
        msg.pose.pose.position.x = pose.x
        msg.pose.pose.position.y = pose.y
        msg.pose.pose.position.z = 0.0
        msg.pose.pose.orientation.z = math.sin(pose.yaw / 2.0)
        msg.pose.pose.orientation.w = math.cos(pose.yaw / 2.0)
        msg.pose.covariance = WHEEL_POSE_COVARIANCE
        msg.twist.twist.linear.x = vel.linear_x
        msg.twist.twist.linear.y = vel.linear_y
        msg.twist.twist.angular.z = vel.angular_z
        msg.twist.covariance = WHEEL_TWIST_COVARIANCE
        self._wheel_odom_pub.publish(msg)

    def _pop_user_slots(self, capacity: int) -> list[ActuatorSlot]:
        """从上层薄通道队列按序取出不超出当前帧剩余槽位容量的动作槽。"""
        out: list[ActuatorSlot] = []
        while self._user_action_queue and capacity > 0:
            head = self._user_action_queue[0]
            if len(head.slots) > capacity:
                break
            out.extend(head.slots)
            capacity -= len(head.slots)
            head.remaining -= 1
            if head.remaining <= 0:
                self._user_action_queue.popleft()
            else:
                # 单次指令的重发跨周期分散发送，避免同帧塞入重复槽位
                break
        return out

    def _publish_state(self, now: float, *, force: bool = False) -> None:
        if not force and (now - self._last_state_pub_time) < STATE_PUBLISH_INTERVAL:
            return
        self._last_state_pub_time = now
        fresh = self._is_feedback_fresh(now)
        fb = self._latest_feedback if fresh else None
        swerve_online = self._are_swerve_motors_online(fb)
        homed = (not self._swerve_cfg.require_homing) or self._homing.is_completed
        fr_ak = fb.ak60_by_id(self._swerve_cfg.fr_ak60_id) if fb else None
        bl_ak = fb.ak60_by_id(self._swerve_cfg.bl_ak60_id) if fb else None
        fr_m1 = fb.m0601_by_id(self._swerve_cfg.fr_m0601_id) if fb else None
        bl_m1 = fb.m0601_by_id(self._swerve_cfg.bl_m0601_id) if fb else None
        payload = {
            "feedback_fresh": fresh,
            "system_state": fb.system_state_name if fb else "OFFLINE",
            "estop_latched": bool(fb and fb.system_state == SYSTEM_STATE_ESTOP),
            "firmware_homing_busy": bool(fb and fb.firmware_homing_busy),
            "swerve_online": swerve_online,
            "steering_in_range": self._solver.last_in_range,
            "homed": homed,
            "homing_mode": self._swerve_cfg.homing_mode,
            "homing_state": self._homing.state,
            "homing_message": self._homing.message,
            "fr_pos_raw": fr_ak.position_raw if (fr_ak and fr_ak.online) else None,
            "bl_pos_raw": bl_ak.position_raw if (bl_ak and bl_ak.online) else None,
            "fr_cmd_raw": self._last_fr_cmd_raw,
            "bl_cmd_raw": self._last_bl_cmd_raw,
            "fr_rpm": fr_m1.speed if (fr_m1 and fr_m1.online) else None,
            "bl_rpm": bl_m1.speed if (bl_m1 and bl_m1.online) else None,
            "fr_cmd_rpm": self._last_fr_cmd_rpm,
            "bl_cmd_rpm": self._last_bl_cmd_rpm,
            "pc3": fb.pc3_level if fb else None,
            "pd13": fb.pd13_level if fb else None,
            "pe4": fb.pe4_level if fb else None,
            "ak60_online_ids": [m.motor_id for m in fb.ak60_motors if m.online] if fb else [],
            "ak60_armed_ids": [m.motor_id for m in fb.ak60_motors if m.armed] if fb else [],
            "ak60_compact_ids": [
                m.motor_id for m in fb.ak60_motors if m.online and m.compact_feedback
            ] if fb else [],
            "m0601_online_ids": [m.motor_id for m in fb.m0601_motors if m.online] if fb else [],
            "m0601_unmapped_id": fb.m0601_unmapped_id if fb else 0,
            "fault": f"{fb.fault_model}/{fb.fault_reason}" if fb else "OFFLINE",
            "firmware_version": fb.firmware_version if fb else "",
            "action_queue_depth": fb.action_queue_depth if fb else None,
        }
        self._state_pub.publish(String(data=json.dumps(payload, ensure_ascii=False)))

    def _on_tx_timer(self) -> None:
        now = time.monotonic()
        self._drain_feedback(now)
        self._publish_wheel_odom(now)

        fresh = self._is_feedback_fresh(now)
        fb = self._latest_feedback if fresh else None
        swerve_online = self._are_swerve_motors_online(fb)

        # 按配置在首次全部在线时自动执行一次回正/找零（默认关闭以防靠架误转）
        if (
            self._swerve_cfg.auto_home_on_start
            and not self._auto_home_triggered
            and swerve_online
            and fb is not None
            and fb.system_state != SYSTEM_STATE_ESTOP
            and not fb.firmware_homing_busy
            and self._homing.state == "idle"
        ):
            self._auto_home_triggered = True
            self._homing.start(now)
            self.get_logger().info(
                f"[阶段: 自动航向回正] 4 台舵轮已全部在线，开始回正（mode={self._swerve_cfg.homing_mode}）。"
            )

        velocity = ZERO_VELOCITY
        slots: tuple[ActuatorSlot, ...] = ()

        # 优先级 1：急停 CMD 60 独占下发
        if self._estop_send_frames > 0:
            self._estop_send_frames -= 1
            slots = (ActuatorSlot(ACTION_EMERGENCY_STOP, 0, 0, 0, 0),)

        # 优先级 2：急停复位 CMD 61 独占下发（固件要求单槽且零速）
        elif self._reset_deadline is not None:
            if fb is not None and fb.system_state != SYSTEM_STATE_ESTOP:
                self._reset_deadline = None
                self.get_logger().info("[安全复位] 主板已退出 ESTOP 锁存。")
            elif now >= self._reset_deadline:
                self._reset_deadline = None
                self.get_logger().warn("[安全复位] CMD 61 超时，主板仍未退出 ESTOP。")
            else:
                slots = (ActuatorSlot(ACTION_EMERGENCY_RESET, 0, 0, 0, 0),)

        # 优先级 3：主板 ESTOP 锁存态下仅发零速保活帧，防止动作帧被固件连续拒收
        elif fb is not None and fb.system_state == SYSTEM_STATE_ESTOP:
            self._headings_initialized = False
            if (now - self._last_gate_warn_log) >= self._log_interval:
                self._last_gate_warn_log = now
                self.get_logger().warn(
                    "[安全门控] 主板处于 ESTOP 锁存，已暂停底盘与动作下发（请调用 /chassis/emergency_reset）。"
                )

        # 优先级 3.5：若固件开启了板端上电回零（ETHCTL_CART_STEERING_HOME），上位机仅发零速保活不抢控
        elif fb is not None and fb.firmware_homing_busy:
            self._headings_initialized = False
            if (now - self._last_gate_warn_log) >= self._log_interval:
                self._last_gate_warn_log = now
                self.get_logger().info(
                    "[安全门控] STM32 固件正在执行板端上电找零，上位机暂停下发底盘指令。"
                )

        # 优先级 4：AK60 航向回正/找零状态机独占周期
        elif self._homing.is_running:
            was_running = True
            slots = self._homing.step(now, fb, fresh)
            if was_running and not self._homing.is_running:
                if self._homing.is_completed:
                    self._solver.reset_headings(0.0, 0.0)
                    self._headings_initialized = True
                    self.get_logger().info(f"[阶段: 航向回正完成] {self._homing.message}")
                else:
                    self._headings_initialized = False
                    self.get_logger().error(f"[航向回正失败] {self._homing.message}")
                self._publish_state(now, force=True)

        # 优先级 5：常规双舵轮闭环 + 自动 AK60 探测 + 上层执行器薄通道合帧
        else:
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

            frame_slots: list[ActuatorSlot] = []
            fr_ak = fb.ak60_by_id(self._swerve_cfg.fr_ak60_id) if fb else None
            bl_ak = fb.ak60_by_id(self._swerve_cfg.bl_ak60_id) if fb else None
            ak60_missing = (
                (not fresh)
                or (fr_ak is None)
                or (not fr_ak.online)
                or (bl_ak is None)
                or (not bl_ak.online)
            )

            # 未使能离线轴用 CMD 18 探测；残留 armed=True 但在线超时的轴发零力矩 CMD 13 破除固件探测死锁
            if ak60_missing and (now - self._last_ak60_probe_time) >= self._ak60_probe_interval:
                self._last_ak60_probe_time = now
                frame_slots.extend(build_ak60_wakeup_slots(self._swerve_cfg, fb))

            if swerve_online and fr_ak is not None and bl_ak is not None:
                allow_drive = (not self._swerve_cfg.require_homing) or self._homing.is_completed
                if not allow_drive:
                    # 未完成找零前严禁对未找零 AK60 发送 CMD 13/14，防止突然甩轮撞架
                    if velocity != ZERO_VELOCITY and (now - self._last_gate_warn_log) >= self._log_interval:
                        self._last_gate_warn_log = now
                        self.get_logger().warn(
                            "[安全门控] 舵轮尚未完成航向找零，已锁止底盘输出（请调用 /chassis/home_swerve）。"
                        )
                    fr_cur = raw_to_heading(
                        fr_ak.position_raw, self._swerve_cfg.fr_zero_raw, self._swerve_cfg.ak60_counts
                    )
                    bl_cur = raw_to_heading(
                        bl_ak.position_raw, self._swerve_cfg.bl_zero_raw, self._swerve_cfg.ak60_counts
                    )
                    self._solver.reset_headings(fr_cur, bl_cur)
                    frame_slots.extend(
                        [
                            ActuatorSlot(ACTION_M0601_SPEED, self._swerve_cfg.fr_m0601_id, 0, 0, 0),
                            ActuatorSlot(ACTION_M0601_SPEED, self._swerve_cfg.bl_m0601_id, 0, 0, 0),
                        ]
                    )
                else:
                    if not self._headings_initialized:
                        # 免手动回正启动时先对齐实测编码器角，保证零速空载上电不突然甩轮
                        fr_cur = raw_to_heading(
                            fr_ak.position_raw,
                            self._swerve_cfg.fr_zero_raw,
                            self._swerve_cfg.ak60_counts,
                        )
                        bl_cur = raw_to_heading(
                            bl_ak.position_raw,
                            self._swerve_cfg.bl_zero_raw,
                            self._swerve_cfg.ak60_counts,
                        )
                        self._solver.reset_headings(fr_cur, bl_cur)
                        self._headings_initialized = True
                    target = self._solver.solve(velocity, dt=self._tx_interval)
                    swerve_slots = self._solver.build_control_slots(
                        target,
                        fr_actual_raw=fr_ak.position_raw,
                        bl_actual_raw=bl_ak.position_raw,
                        allow_drive=True,
                        fr_armed=fr_ak.armed,
                        bl_armed=bl_ak.armed,
                    )
                    if not self._solver.last_in_range and (
                        now - self._last_gate_warn_log
                    ) >= self._log_interval:
                        self._last_gate_warn_log = now
                        self.get_logger().error(
                            f"[安全门控] 舵轮编码器越出标定安全行程（FR={fr_ak.position_raw}, "
                            f"BL={bl_ak.position_raw}），已锁止驱动轮并暂停下发 CMD 14。"
                        )
                    frame_slots.extend(swerve_slots)

            remaining_cap = ACTION_SLOT_COUNT - len(frame_slots)
            if remaining_cap > 0:
                frame_slots.extend(self._pop_user_slots(remaining_cap))

            slots = tuple(frame_slots)

        for slot in slots:
            if slot.type_id == ACTION_AK60_POSITION:
                if slot.motor == self._swerve_cfg.fr_ak60_id:
                    self._last_fr_cmd_raw = int(slot.param1) & 0xFFFF
                elif slot.motor == self._swerve_cfg.bl_ak60_id:
                    self._last_bl_cmd_raw = int(slot.param1) & 0xFFFF
            elif slot.type_id == ACTION_M0601_SPEED:
                if slot.motor == 0:
                    self._last_fr_cmd_rpm = int(slot.param1)
                    self._last_bl_cmd_rpm = int(slot.param1)
                elif slot.motor == self._swerve_cfg.fr_m0601_id:
                    self._last_fr_cmd_rpm = int(slot.param1)
                elif slot.motor == self._swerve_cfg.bl_m0601_id:
                    self._last_bl_cmd_rpm = int(slot.param1)

        frame = encode_command_frame(
            sequence=self._sequence,
            uptime=now - self._start_time,
            velocity=velocity,
            slots=slots,
            flags=self._flags,
            ctrl_mode=self._ctrl_mode,
        )
        self._send_frame(frame, now)
        self._publish_state(now)

    def _send_frame(self, frame: bytes, now: float) -> None:
        try:
            self._socket.sendto(frame, (self._mcu_address, self._mcu_port))
            self._sequence = (self._sequence + 1) & 0xFFFF
            if self._sequence == 0:
                self._sequence = 1
        except OSError as exc:
            self._send_error_count += 1
            if (now - self._last_send_error_log) >= self._log_interval:
                self._last_send_error_log = now
                self.get_logger().error(
                    f"[通信告警] 底盘 UDP 发送失败 ({self._mcu_address}:{self._mcu_port})："
                    f"{exc}（累计失败={self._send_error_count}）"
                )

    def close(self) -> None:
        """节点退出前停转驱动轮并退出舵轮 AK60 MIT 模式，使固件恢复 300ms 空闲保活不残留死锁。"""
        try:
            stop_frame = encode_command_frame(
                sequence=self._sequence,
                uptime=time.monotonic() - self._start_time,
                velocity=ZERO_VELOCITY,
                slots=(
                    ActuatorSlot(ACTION_M0601_SPEED, 0, 0, 0, 0),
                    ActuatorSlot(ACTION_AK60_DISABLE, self._swerve_cfg.fr_ak60_id, 0, 0, 0),
                    ActuatorSlot(ACTION_AK60_DISABLE, self._swerve_cfg.bl_ak60_id, 0, 0, 0),
                ),
                flags=self._flags,
                ctrl_mode=self._ctrl_mode,
            )
            self._socket.sendto(stop_frame, (self._mcu_address, self._mcu_port))
        except OSError as exc:
            self.get_logger().warn(f"退出时发送停机保护帧失败：{exc}")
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
