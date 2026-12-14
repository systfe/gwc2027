"""双舵轮（FR + BL）逆/正运动学解算、软限位保护、轮速里程计积分与航向回正/找零状态机。

设计约束（零 ROS 依赖，便于纯 Python 单元测试）：
  - 严格对齐 F407 ethctl v0.4.9 固件（ak60_6.c / motor_business.c）与调试网页
    （udp_motor_web_test.py）的双对角舵轮运动学符号、软限位翻转与绝对编码器柔顺回正律；
  - 内部量纲统一为 REP-103（米、弧度、米/秒、弧度/秒、秒），仅在生成 CMD 14/51 槽位与
    读取 AK60/M0601C 遥测的协议边界处完成原始刻度与 RPM 换算；
  - 正运动学（轮速里程计）为逆运动学的精确最小二乘逆，天然对 ±π 翻转与非 32768 标定零位不变；
  - 5 字节精简反馈 AK60（无电流/温度）严禁执行堵转找零与 CMD 17 覆写零点，默认使用
    calibrated_align 模式沿绝对编码器柔顺回正至标定朝前位。
"""

from __future__ import annotations

from dataclasses import dataclass
import math

from driver_control.chassis_protocol import (
    ACTION_AK60_DISABLE,
    ACTION_AK60_ENABLE,
    ACTION_AK60_POSITION,
    ACTION_AK60_PROBE,
    ACTION_AK60_SET_ZERO,
    ACTION_AK60_VELOCITY,
    ACTION_M0601_SPEED,
    ActuatorSlot,
    Ak60Telemetry,
    FeedbackFrame,
    SYSTEM_STATE_ESTOP,
    VelocityCommand,
)

AK60_POS_MIN = 0
AK60_POS_MAX = 65535
AK60_HOMING_VEL_DRIVE = 2248
AK60_HOMING_VEL_STOP = 2048
AK60_HOMING_KD_DRIVE = 800
AK60_HOMING_KD_STOP = 200

# 对齐 ethctl v0.4.9 App/Src/motor_business.c:426-430 的绝对编码器柔顺回正参数
ALIGN_PHYSICAL_MARGIN = 260    # 物理限位到软限位余量 200 + 读数容差 60
ALIGN_TOLERANCE = 60           # 到位判定容差（原始刻度，约 1.3 度）
ALIGN_SETTLE_HITS = 3          # 连续命中到位容差的新反馈帧数
ALIGN_STEP = 560               # 中段每 20ms 最大位置超前步长
ALIGN_APPROACH_STEP = 120      # 末端减速段每 20ms 最大步长
ALIGN_APPROACH_DISTANCE = 600  # 切入末端减速段的剩余刻度距离
ALIGN_TRAVEL_KP = 240          # 中段回正刚度
ALIGN_APPROACH_KP = 140        # 末端减速段刚度
ALIGN_PROGRESS_COUNTS = 24     # 判定有效推进的最小距离缩小量
ALIGN_STALL_TIMEOUT = 1.0      # 单轴无推进卡滞保护超时（单位：秒）
ALIGN_ENABLE_TIMEOUT = 1.5     # 等待双 AK60 进入 MIT 使能超时（单位：秒）

VALID_HOMING_MODES = ("calibrated_align", "stall_current")

VELOCITY_DEADBAND = 0.01  # 线/角速度低于此阈值时保持航向并令轮速归零
MAX_INTEGRATION_DT = 0.5  # 超过该间隔视为反馈中断，跳过单步位姿积分防止跳变
COUNTER_ROTATE_TIE_MARGIN = 200  # 双轮等距转向（如 ±90°）时优先反向旋转抵消搓胎扭矩的容差刻度
STEER_MAX_STEP = 900             # 常规驱动单周期最大位置超前步长（防大角度换向一步满力矩过冲撞软限位）
STEER_TRIM_ZONE = 400            # 仅在进入目标 ±400 刻度（~8.8°）内启用积分消静差，防大角换向积分饱和
STEER_TRIM_GAIN = 0.15           # 50 Hz 周期积分增益（约 0.25 s 消除线束回弹与地面静摩擦造成的 MIT 静态垂头）
STEER_TRIM_LIMIT = 120           # 积分偏置硬限幅（约 ±2.6°，绝不突破软限位）

HOMING_DISABLE_DURATION = 0.06
HOMING_ENABLE_DURATION = 0.12
HOMING_BRAKE_DURATION = 0.12
HOMING_SET_ZERO_TICKS = 3
HOMING_POST_ARM_TICKS = 2


@dataclass(frozen=True)
class SwerveConfig:
    """双舵轮几何、电机 ID、标定软限位与回正参数（单源加载自 src/config/robot.yaml）。"""

    fr_ak60_id: int = 3
    fr_m0601_id: int = 3
    bl_ak60_id: int = 2
    bl_m0601_id: int = 2
    fr_zero_raw: int = 33262
    fr_min_raw: int = 25528
    fr_max_raw: int = 40573
    bl_zero_raw: int = 33933
    bl_min_raw: int = 26522
    bl_max_raw: int = 41547
    drive_direction: int = 1
    wheel_diameter: float = 0.082
    wheelbase_x: float = 0.33
    track_y: float = 0.24
    max_wheel_speed: float = 200.0
    speed_limit_ratio: float = 0.8
    ak60_counts: float = 16384.0
    heading_tolerance: float = 0.61
    kp: int = 100
    kd: int = 500
    homing_mode: str = "calibrated_align"
    require_homing: bool = False
    auto_home_on_start: bool = False
    homing_current_threshold: int = 2300
    homing_stall_hits: int = 3
    homing_timeout: float = 14.0

    def __post_init__(self) -> None:
        for name, motor_id in (
            ("fr_ak60_id", self.fr_ak60_id),
            ("fr_m0601_id", self.fr_m0601_id),
            ("bl_ak60_id", self.bl_ak60_id),
            ("bl_m0601_id", self.bl_m0601_id),
        ):
            if not (1 <= motor_id <= 8):
                raise ValueError(f"{name} 必须在 [1, 8] 范围内，实际={motor_id}")
        if self.fr_ak60_id == self.bl_ak60_id:
            raise ValueError("FR 与 BL 的 AK60 ID 不能重复。")
        if self.fr_m0601_id == self.bl_m0601_id:
            raise ValueError("FR 与 BL 的 M0601C ID 不能重复。")
        for axis_name, low, zero, high in (
            ("FR", self.fr_min_raw, self.fr_zero_raw, self.fr_max_raw),
            ("BL", self.bl_min_raw, self.bl_zero_raw, self.bl_max_raw),
        ):
            if not (AK60_POS_MIN <= low <= zero <= high <= AK60_POS_MAX) or low >= high:
                raise ValueError(
                    f"{axis_name} AK60 刻度配置必须满足 0 <= min <= zero <= max <= 65535 且 min < max："
                    f"min={low}, zero={zero}, max={high}"
                )
        if isinstance(self.drive_direction, bool) or self.drive_direction not in (-1, 1):
            raise ValueError(f"drive_direction 仅支持 1 或 -1，实际={self.drive_direction!r}")
        if self.wheel_diameter <= 0.0 or self.wheelbase_x <= 0.0 or self.track_y <= 0.0:
            raise ValueError("轮径、轴距与轮距必须为正数。")
        if self.max_wheel_speed <= 0.0 or not (0.0 < self.speed_limit_ratio <= 1.0):
            raise ValueError("max_wheel_speed 必须 > 0 且 speed_limit_ratio 须在 (0, 1]。")
        if self.ak60_counts <= 0.0 or self.heading_tolerance <= 0.0:
            raise ValueError("ak60_counts 与 heading_tolerance 必须为正数。")
        if not (0 <= self.kp <= 4095) or not (0 <= self.kd <= 4095):
            raise ValueError("AK60 kp/kd 必须在 [0, 4095] 范围内。")
        if self.homing_mode not in VALID_HOMING_MODES:
            raise ValueError(
                f"homing_mode 仅支持 {VALID_HOMING_MODES}，实际={self.homing_mode!r}"
            )
        if self.homing_stall_hits < 1 or self.homing_timeout <= 0.0:
            raise ValueError("homing_stall_hits 必须 >= 1 且 homing_timeout 必须 > 0。")

    @property
    def wheel_circumference(self) -> float:
        return math.pi * self.wheel_diameter

    @property
    def diagonal_span(self) -> float:
        return math.hypot(self.wheelbase_x, self.track_y)

    @property
    def max_allowed_wheel_speed(self) -> float:
        return self.max_wheel_speed * self.speed_limit_ratio


@dataclass(frozen=True)
class SwerveTarget:
    """双舵轮逆运动学解算结果（角度单位：弧度；轮速单位：转/分，未乘 drive_direction 硬件极性）。"""

    fr_heading: float
    bl_heading: float
    fr_wheel_speed: float
    bl_wheel_speed: float
    fr_reversed: bool
    bl_reversed: bool


@dataclass(frozen=True)
class WheelPose:
    """轮速里程计在 odom 坐标系下的平面积分位姿（单位：米、弧度）。"""

    x: float = 0.0
    y: float = 0.0
    yaw: float = 0.0


def u16_to_i16(value: int) -> int:
    """将无符号 16 位位置刻度映射为带符号 int16，供大端槽位透传给固件 (uint16_t)p1 还原。"""
    masked = int(value) & 0xFFFF
    return masked - 65536 if masked >= 32768 else masked


def heading_to_raw(heading: float, zero_raw: int, counts: float) -> int:
    """将航向角（弧度）换算为 AK60 MIT 16-bit 原始位置刻度并限幅至 [0, 65535]。"""
    raw = round(zero_raw + heading * counts / (2.0 * math.pi))
    return max(AK60_POS_MIN, min(AK60_POS_MAX, int(raw)))


def raw_to_heading(position_raw: int, zero_raw: int, counts: float) -> float:
    """将 AK60 原始位置刻度换算为航向角（弧度），与固件 ak60_6.c:116 一致。"""
    return (int(position_raw) - int(zero_raw)) * (2.0 * math.pi / counts)


def wrap_angle(angle: float) -> float:
    """将角度归一化至 (-pi, pi]。"""
    return math.atan2(math.sin(angle), math.cos(angle))


def is_raw_in_physical_range(actual_raw: int, min_raw: int, max_raw: int) -> bool:
    """检查实测编码器刻度是否处于标定物理行程内（含两端 260 刻度余量与容差）。"""
    lower = max(AK60_POS_MIN, min_raw - ALIGN_PHYSICAL_MARGIN)
    upper = min(AK60_POS_MAX, max_raw + ALIGN_PHYSICAL_MARGIN)
    return lower <= int(actual_raw) <= upper


def is_steering_in_physical_range(
    config: SwerveConfig, fr_actual_raw: int, bl_actual_raw: int
) -> bool:
    """检查 FR 与 BL 双舵轮实测编码器均处于安全标定物理行程内。"""
    return is_raw_in_physical_range(
        fr_actual_raw, config.fr_min_raw, config.fr_max_raw
    ) and is_raw_in_physical_range(bl_actual_raw, config.bl_min_raw, config.bl_max_raw)


def build_ak60_wakeup_slots(
    config: SwerveConfig, feedback: FeedbackFrame | None
) -> tuple[ActuatorSlot, ...]:
    """为离线舵轮 AK60 构造唤醒槽位，消除固件 motion_armed=1 忽略 CMD 18 的死锁。

    固件 motor_business.c:501/519 仅在 motion_armed==0 时响应 CMD 18 与 300ms 保活；
    若上次节点退出或异常重启残留 motion_armed==1 但在线超时，须发零力矩 CMD 13（进入 MIT 模式）
    触发电机回包恢复在线，未使能轴则继续发安全非励磁 CMD 18 探测。
    """
    if feedback is None:
        return (ActuatorSlot(ACTION_AK60_PROBE, 0, 0, 0, 0),)

    slots: list[ActuatorSlot] = []
    need_probe = False
    for motor_id in (config.fr_ak60_id, config.bl_ak60_id):
        ak = feedback.ak60_by_id(motor_id)
        if ak is not None and ak.online:
            continue
        if ak is not None and ak.armed:
            slots.append(ActuatorSlot(ACTION_AK60_ENABLE, motor_id, 0, 0, 0))
        else:
            need_probe = True
    if need_probe:
        slots.append(ActuatorSlot(ACTION_AK60_PROBE, 0, 0, 0, 0))
    return tuple(slots)


def _legal_steering_candidates(
    zero_raw: int,
    heading: float,
    wheel_speed: float,
    min_raw: int,
    max_raw: int,
    counts: float,
) -> list[tuple[int, float]]:
    """在 [min_raw, max_raw] 软限位内枚举 {0, +pi, -pi} 三个等价航向的合法候选。"""
    base_pos = round(zero_raw + wrap_angle(heading) * counts / (2.0 * math.pi))
    half_turn = round(counts / 2.0)
    candidates = (
        (base_pos, wheel_speed),
        (base_pos + half_turn, -wheel_speed),
        (base_pos - half_turn, -wheel_speed),
    )
    return [cand for cand in candidates if min_raw <= cand[0] <= max_raw]


def select_steering_target(
    zero_raw: int,
    heading: float,
    wheel_speed: float,
    actual_raw: int,
    min_raw: int,
    max_raw: int,
    counts: float,
) -> tuple[int, float] | None:
    """在 [min_raw, max_raw] 软限位内从 {0, +pi, -pi} 三个等价航向中选距实测最近的合法目标。

    对齐 udp_motor_web_test.py:swPositionTarget：当主航向靠近物理机械限位时自动翻转
    半圈（±counts/2）并将对应驱动轮速取反，避免撞击机械限位。
    """
    in_bounds = _legal_steering_candidates(
        zero_raw, heading, wheel_speed, min_raw, max_raw, counts
    )
    if not in_bounds:
        return None
    return min(in_bounds, key=lambda cand: abs(cand[0] - actual_raw))


def _select_steering_pair(
    fr_candidates: list[tuple[int, float]],
    bl_candidates: list[tuple[int, float]],
    fr_actual_raw: int,
    bl_actual_raw: int,
) -> tuple[tuple[int, float], tuple[int, float]]:
    """联合择优 FR/BL 软限位内目标：最短总行程优先，近等距转向（如 ±90°）优先反向旋转抵消搓胎扭矩。"""
    pairs = [
        (fr_c, bl_c, fr_c[0] - fr_actual_raw, bl_c[0] - bl_actual_raw)
        for fr_c in fr_candidates
        for bl_c in bl_candidates
    ]
    min_cost = min(abs(d_fr) + abs(d_bl) for _, _, d_fr, d_bl in pairs)
    near_best = [p for p in pairs if (abs(p[2]) + abs(p[3])) <= (min_cost + COUNTER_ROTATE_TIE_MARGIN)]
    # 反向旋转（d_fr * d_bl < 0）优先，其次按总转向行程最短
    chosen = min(near_best, key=lambda p: (0 if (p[2] * p[3]) < 0 else 1, abs(p[2]) + abs(p[3])))
    return chosen[0], chosen[1]


def discretize_velocity(velocity: VelocityCommand, dt: float) -> VelocityCommand:
    """SE(2) 二阶离散化速度补偿（Skew Compensation），抑制离散周期内边平移边自转的轨迹画弧畸变。"""
    if dt <= 0.0:
        return velocity
    half_angle = 0.5 * velocity.angular_z * dt
    if abs(half_angle) < 1e-6:
        return velocity
    cos_factor = half_angle / math.tan(half_angle)
    vx_comp = cos_factor * velocity.linear_x + half_angle * velocity.linear_y
    vy_comp = -half_angle * velocity.linear_x + cos_factor * velocity.linear_y
    return VelocityCommand(linear_x=vx_comp, linear_y=vy_comp, angular_z=velocity.angular_z)


def _shortest_turn(heading: float, speed: float, prev_heading: float) -> tuple[float, float, bool]:
    """舵轮最短路径转向优化：转角大于 90 度时翻转航向 pi 并反向驱动轮速。"""
    diff = wrap_angle(heading - prev_heading)
    if abs(diff) > (math.pi / 2.0):
        flipped = heading - math.pi if heading > 0.0 else heading + math.pi
        return flipped, -speed, True
    return heading, speed, False


class SwerveInverseSolver:
    """双对角舵轮（FR + BL）有状态逆运动学解算器（含软限位等价翻转保护）。"""

    def __init__(self, config: SwerveConfig) -> None:
        self._cfg = config
        self._prev_fr_heading = 0.0
        self._prev_bl_heading = 0.0
        self._last_in_range = True
        self._fr_steer_trim = 0.0
        self._bl_steer_trim = 0.0
        self._last_fr_target_raw: int | None = None
        self._last_bl_target_raw: int | None = None

    @property
    def last_in_range(self) -> bool:
        """最近一次 build_control_slots 是否处于合法软限位与物理行程内。"""
        return self._last_in_range

    def reset_headings(self, fr_heading: float = 0.0, bl_heading: float = 0.0) -> None:
        """在回正/找零完成或重启闭环时同步内部航向记忆并清零舵角积分偏置。"""
        self._prev_fr_heading = wrap_angle(fr_heading)
        self._prev_bl_heading = wrap_angle(bl_heading)
        self._fr_steer_trim = 0.0
        self._bl_steer_trim = 0.0
        self._last_fr_target_raw = None
        self._last_bl_target_raw = None

    def solve(self, velocity: VelocityCommand, dt: float = 0.0) -> SwerveTarget:
        """将 REP-103 车体速度 (vx, vy, wz) 解算为双舵轮目标航向与轮速（dt > 0 时启用 SE(2) 二阶补偿）。"""
        if dt > 0.0:
            velocity = discretize_velocity(velocity, dt)
        vx, vy, wz = velocity.linear_x, velocity.linear_y, velocity.angular_z
        if (
            abs(vx) < VELOCITY_DEADBAND
            and abs(vy) < VELOCITY_DEADBAND
            and abs(wz) < VELOCITY_DEADBAND
        ):
            return SwerveTarget(
                fr_heading=self._prev_fr_heading,
                bl_heading=self._prev_bl_heading,
                fr_wheel_speed=0.0,
                bl_wheel_speed=0.0,
                fr_reversed=False,
                bl_reversed=False,
            )

        span = self._cfg.diagonal_span
        circ = self._cfg.wheel_circumference
        tan_vel = wz * (span / 2.0)

        x_speed = (vx * 60.0) / circ
        y_speed = (-vy * 60.0) / circ
        tan_speed = (tan_vel * 60.0) / circ

        ux = self._cfg.track_y / span
        uy = self._cfg.wheelbase_x / span

        req_a = x_speed - tan_speed * ux  # BL x 分量
        req_b = x_speed + tan_speed * ux  # FR x 分量
        req_c = y_speed - tan_speed * uy  # FR y 分量
        req_d = y_speed + tan_speed * uy  # BL y 分量

        fr_speed = math.hypot(req_b, req_c)
        bl_speed = math.hypot(req_a, req_d)
        peak = max(fr_speed, bl_speed)
        if peak > self._cfg.max_allowed_wheel_speed:
            scale = self._cfg.max_allowed_wheel_speed / peak
            fr_speed *= scale
            bl_speed *= scale

        raw_fr = math.atan2(req_c, req_b)
        raw_bl = math.atan2(req_d, req_a)

        fr_heading, fr_speed, fr_rev = _shortest_turn(raw_fr, fr_speed, self._prev_fr_heading)
        bl_heading, bl_speed, bl_rev = _shortest_turn(raw_bl, bl_speed, self._prev_bl_heading)
        self._prev_fr_heading = fr_heading
        self._prev_bl_heading = bl_heading

        return SwerveTarget(
            fr_heading=fr_heading,
            bl_heading=bl_heading,
            fr_wheel_speed=fr_speed,
            bl_wheel_speed=bl_speed,
            fr_reversed=fr_rev,
            bl_reversed=bl_rev,
        )

    def build_control_slots(
        self,
        target: SwerveTarget,
        fr_actual_raw: int,
        bl_actual_raw: int,
        *,
        allow_drive: bool,
        fr_armed: bool = True,
        bl_armed: bool = True,
    ) -> tuple[ActuatorSlot, ...]:
        """根据目标与当前实测航向生成单帧原子动作槽（含软限位翻转、到位门控与驱动极性映射）。"""
        cfg = self._cfg
        physical_ok = is_steering_in_physical_range(cfg, fr_actual_raw, bl_actual_raw)
        fr_candidates = _legal_steering_candidates(
            cfg.fr_zero_raw,
            target.fr_heading,
            target.fr_wheel_speed,
            cfg.fr_min_raw,
            cfg.fr_max_raw,
            cfg.ak60_counts,
        )
        bl_candidates = _legal_steering_candidates(
            cfg.bl_zero_raw,
            target.bl_heading,
            target.bl_wheel_speed,
            cfg.bl_min_raw,
            cfg.bl_max_raw,
            cfg.ak60_counts,
        )
        if (not physical_ok) or (not fr_candidates) or (not bl_candidates):
            # 编码器越出物理标定行程或目标无合法候选时，严禁下发 CMD 13/14 并立即锁零驱动轮
            self._last_in_range = False
            return (
                ActuatorSlot(ACTION_M0601_SPEED, cfg.fr_m0601_id, 0, 0, 0),
                ActuatorSlot(ACTION_M0601_SPEED, cfg.bl_m0601_id, 0, 0, 0),
            )

        self._last_in_range = True
        (pos_fr, eff_fr_speed), (pos_bl, eff_bl_speed) = _select_steering_pair(
            fr_candidates, bl_candidates, fr_actual_raw, bl_actual_raw
        )

        # 同步记忆至软限位内的真实选中侧，防止零速保持或下一周期回弹撞限位
        self._prev_fr_heading = wrap_angle(raw_to_heading(pos_fr, cfg.fr_zero_raw, cfg.ak60_counts))
        self._prev_bl_heading = wrap_angle(raw_to_heading(pos_bl, cfg.bl_zero_raw, cfg.ak60_counts))

        # 直接以真实物理编码器差值评估到位误差，并在门限内施加双轮同比例余弦速度缩放防止转舵滞后侧滑
        err_fr = abs(fr_actual_raw - pos_fr) * (2.0 * math.pi / cfg.ak60_counts)
        err_bl = abs(bl_actual_raw - pos_bl) * (2.0 * math.pi / cfg.ak60_counts)
        heading_ready = (err_fr <= cfg.heading_tolerance) and (err_bl <= cfg.heading_tolerance)

        if allow_drive and heading_ready:
            cosine_scale = max(0.0, min(math.cos(err_fr), math.cos(err_bl)))
            # 按实车标定零位对应的轮毂朝向映射 M0601C 转速极性（1 或 -1）
            cmd_fr_rpm = int(round(cfg.drive_direction * eff_fr_speed * cosine_scale))
            cmd_bl_rpm = int(round(cfg.drive_direction * eff_bl_speed * cosine_scale))
        else:
            cmd_fr_rpm = 0
            cmd_bl_rpm = 0

        slots: list[ActuatorSlot] = []
        # 首次上线或急停复位后自动补发 CMD 13 进入 MIT 模式，确保后续 CMD 14 立即生效
        if not fr_armed:
            slots.append(ActuatorSlot(ACTION_AK60_ENABLE, cfg.fr_ak60_id, 0, 0, 0))
        if not bl_armed:
            slots.append(ActuatorSlot(ACTION_AK60_ENABLE, cfg.bl_ak60_id, 0, 0, 0))

        # 小范围抗饱和积分偏置：抵消大转角线束弹性回弹与地面摩擦导致的 MIT 稳态垂头，换向自动清零
        if self._last_fr_target_raw is None or abs(pos_fr - self._last_fr_target_raw) > STEER_TRIM_ZONE:
            self._fr_steer_trim = 0.0
        if self._last_bl_target_raw is None or abs(pos_bl - self._last_bl_target_raw) > STEER_TRIM_ZONE:
            self._bl_steer_trim = 0.0
        self._last_fr_target_raw = pos_fr
        self._last_bl_target_raw = pos_bl

        fr_diff = pos_fr - fr_actual_raw
        bl_diff = pos_bl - bl_actual_raw
        if abs(fr_diff) <= STEER_TRIM_ZONE:
            self._fr_steer_trim = max(
                -STEER_TRIM_LIMIT, min(STEER_TRIM_LIMIT, self._fr_steer_trim + STEER_TRIM_GAIN * fr_diff)
            )
        else:
            self._fr_steer_trim = 0.0
        if abs(bl_diff) <= STEER_TRIM_ZONE:
            self._bl_steer_trim = max(
                -STEER_TRIM_LIMIT, min(STEER_TRIM_LIMIT, self._bl_steer_trim + STEER_TRIM_GAIN * bl_diff)
            )
        else:
            self._bl_steer_trim = 0.0

        fr_desired = pos_fr + round(self._fr_steer_trim)
        bl_desired = pos_bl + round(self._bl_steer_trim)
        # 单周期限步超前下发，抑制 90°~175° 换向大阶跃引起的高刚度过冲撞出软限位；到位判定仍按最终目标评估
        fr_step = max(-STEER_MAX_STEP, min(STEER_MAX_STEP, fr_desired - fr_actual_raw))
        bl_step = max(-STEER_MAX_STEP, min(STEER_MAX_STEP, bl_desired - bl_actual_raw))
        cmd_fr_pos = max(cfg.fr_min_raw, min(cfg.fr_max_raw, fr_actual_raw + fr_step))
        cmd_bl_pos = max(cfg.bl_min_raw, min(cfg.bl_max_raw, bl_actual_raw + bl_step))

        slots.extend(
            [
                ActuatorSlot(
                    ACTION_AK60_POSITION, cfg.fr_ak60_id, u16_to_i16(cmd_fr_pos), cfg.kp, cfg.kd
                ),
                ActuatorSlot(
                    ACTION_AK60_POSITION, cfg.bl_ak60_id, u16_to_i16(cmd_bl_pos), cfg.kp, cfg.kd
                ),
                ActuatorSlot(ACTION_M0601_SPEED, cfg.fr_m0601_id, cmd_fr_rpm, 0, 0),
                ActuatorSlot(ACTION_M0601_SPEED, cfg.bl_m0601_id, cmd_bl_rpm, 0, 0),
            ]
        )
        return tuple(slots)


def solve_forward_kinematics(
    config: SwerveConfig,
    fr_pos_raw: int,
    bl_pos_raw: int,
    fr_fb_speed: int,
    bl_fb_speed: int,
) -> VelocityCommand:
    """由 FR/BL 实测航向与驱动轮转速反推车体系速度 (vx, vy, wz)（单位：米/秒、弧度/秒）。

    对逆运动学 4 方程（req_a/b/c/d）求闭式最小二乘逆，天然对 ±pi 翻转与标定零位偏移不变。
    """
    h_fr = raw_to_heading(fr_pos_raw, config.fr_zero_raw, config.ak60_counts)
    h_bl = raw_to_heading(bl_pos_raw, config.bl_zero_raw, config.ak60_counts)

    # 乘以同一 drive_direction 抵消下发极性，还原运动学轮速坐标系
    r_fr = float(config.drive_direction * fr_fb_speed)
    r_bl = float(config.drive_direction * bl_fb_speed)

    b_meas = r_fr * math.cos(h_fr)
    c_meas = r_fr * math.sin(h_fr)
    a_meas = r_bl * math.cos(h_bl)
    d_meas = r_bl * math.sin(h_bl)

    span = config.diagonal_span
    ux = config.track_y / span
    uy = config.wheelbase_x / span

    x_speed = 0.5 * (b_meas + a_meas)
    y_speed = 0.5 * (c_meas + d_meas)
    tan_speed = 0.5 * ((b_meas - a_meas) * ux + (d_meas - c_meas) * uy)

    circ = config.wheel_circumference
    vx = x_speed * circ / 60.0
    vy = -y_speed * circ / 60.0
    tan_vel = tan_speed * circ / 60.0
    wz = (2.0 * tan_vel) / span

    return VelocityCommand(linear_x=vx, linear_y=vy, angular_z=wz)


class WheelOdometryIntegrator:
    """基于中点法（RK2）将车体系实测速度积分到 odom 平面位姿。"""

    def __init__(self) -> None:
        self._pose = WheelPose()
        self._last_stamp: float | None = None

    @property
    def pose(self) -> WheelPose:
        return self._pose

    def reset(self) -> None:
        self._pose = WheelPose()
        self._last_stamp = None

    def update(self, velocity: VelocityCommand, now: float) -> WheelPose:
        if self._last_stamp is None:
            self._last_stamp = now
            return self._pose

        dt = now - self._last_stamp
        self._last_stamp = now
        if dt <= 0.0 or dt > MAX_INTEGRATION_DT:
            return self._pose

        yaw_mid = self._pose.yaw + 0.5 * velocity.angular_z * dt
        cos_y = math.cos(yaw_mid)
        sin_y = math.sin(yaw_mid)
        next_x = self._pose.x + (cos_y * velocity.linear_x - sin_y * velocity.linear_y) * dt
        next_y = self._pose.y + (sin_y * velocity.linear_x + cos_y * velocity.linear_y) * dt
        next_yaw = wrap_angle(self._pose.yaw + velocity.angular_z * dt)
        self._pose = WheelPose(x=next_x, y=next_y, yaw=next_yaw)
        return self._pose


class SwerveHomingMachine:
    """非阻塞 50 Hz 节拍驱动的双 AK60 航向回正/找零状态机。

    支持两种模式（由 robot.yaml 的 chassis.swerve.homing_mode 指定）：
      - calibrated_align（默认，适配 F407 v0.4.9 实车绝对编码器 + 5 字节精简反馈）：
        核验双轴无故障且处于物理行程内 → 使能双轴 MIT(CMD 13) → 沿固件 motor_business.c 同款
        阶梯限步位置控制（CMD 14，中段 560/步、末端 120/步 + 1.0s 卡滞监控）柔顺回正至标定
        朝前位（fr_zero_raw / bl_zero_raw），全程不碰限位、不发 CMD 17 覆盖标定零点；
      - stall_current（仅限 8 字节完整电流反馈的未标定台架电机）：
        按 BL → FR 顺序执行退模式 → 使能 → 慢速顶限位监测电流 → 阻尼刹停 → CMD 17 写零；
        若检测到 5 字节精简反馈（无电流采样）立即拒绝中止，杜绝撞击限位。
    """

    def __init__(self, config: SwerveConfig) -> None:
        self._cfg = config
        self._state = "idle"  # idle | running | completed | failed
        self._message = "尚未回正" if config.homing_mode == "calibrated_align" else "尚未找零"
        self._axis_order = (config.bl_ak60_id, config.fr_ak60_id)
        self._axis_index = 0
        self._phase = "idle"
        self._phase_start = 0.0
        self._phase_ticks = 0
        self._stall_hits = 0
        self._last_fb_seq: int | None = None
        # calibrated_align 专用双轴进度跟踪（索引 0=BL，1=FR）
        self._align_best_dist = [65536, 65536]
        self._align_last_progress = [0.0, 0.0]
        self._align_settled = [0, 0]

    @property
    def state(self) -> str:
        return self._state

    @property
    def is_running(self) -> bool:
        return self._state == "running"

    @property
    def is_completed(self) -> bool:
        return self._state == "completed"

    @property
    def message(self) -> str:
        return self._message

    def start(self, now: float) -> None:
        """启动一轮航向回正/找零流程。"""
        self._state = "running"
        self._axis_index = 0
        self._last_fb_seq = None
        if self._cfg.homing_mode == "calibrated_align":
            self._enter_phase("align_enable", now)
            self._reset_align_trackers(now)
            self._message = "开始标定零位回正：等待双 AK60 进入 MIT 使能"
        else:
            self._enter_phase("disable", now)
            self._message = f"开始找零：AK60 #{self._current_motor_id()} 退模式"

    def abort(self, reason: str) -> None:
        """中止回正/找零（不写零点）并记录失败原因。"""
        if self._state == "running":
            self._state = "failed"
            self._phase = "idle"
            self._message = reason

    def invalidate(self, reason: str) -> None:
        """在 ESTOP 或电机掉线后作废已回正状态，强制下次运动前重新确认。"""
        self._state = "idle"
        self._phase = "idle"
        self._message = reason

    def _current_motor_id(self) -> int:
        return self._axis_order[self._axis_index]

    def _enter_phase(self, phase: str, now: float) -> None:
        self._phase = phase
        self._phase_start = now
        self._phase_ticks = 0
        self._stall_hits = 0

    def _reset_align_trackers(self, now: float) -> None:
        self._align_best_dist = [65536, 65536]
        self._align_last_progress = [now, now]
        self._align_settled = [0, 0]

    def _stop_drive_slots(self) -> list[ActuatorSlot]:
        """回正/找零全过程强制双驱动轮转速归零。"""
        return [
            ActuatorSlot(ACTION_M0601_SPEED, self._cfg.fr_m0601_id, 0, 0, 0),
            ActuatorSlot(ACTION_M0601_SPEED, self._cfg.bl_m0601_id, 0, 0, 0),
        ]

    def _abort_with_brake(
        self, motor_ids: tuple[int, ...], reason: str
    ) -> tuple[ActuatorSlot, ...]:
        self._state = "failed"
        self._phase = "idle"
        self._message = reason
        slots = [
            ActuatorSlot(
                ACTION_AK60_VELOCITY,
                motor_id,
                AK60_HOMING_VEL_STOP,
                0,
                AK60_HOMING_KD_STOP,
            )
            for motor_id in motor_ids
        ]
        slots.extend(self._stop_drive_slots())
        return tuple(slots)

    def _abort_drive_only(self, reason: str) -> tuple[ActuatorSlot, ...]:
        """未使能或编码器越界时安全中止，不下发任何 AK60 运动槽，仅锁零驱动轮。"""
        self._state = "failed"
        self._phase = "idle"
        self._message = reason
        return tuple(self._stop_drive_slots())

    def _step_calibrated_align(
        self,
        now: float,
        feedback: FeedbackFrame,
    ) -> tuple[ActuatorSlot, ...]:
        cfg = self._cfg
        axes: tuple[tuple[int, int, int, int], ...] = (
            (cfg.bl_ak60_id, cfg.bl_zero_raw, cfg.bl_min_raw, cfg.bl_max_raw),
            (cfg.fr_ak60_id, cfg.fr_zero_raw, cfg.fr_min_raw, cfg.fr_max_raw),
        )
        motors: list[Ak60Telemetry] = []
        for motor_id, _zero, low, high in axes:
            motor_fb = feedback.ak60_by_id(motor_id)
            if motor_fb is None or not motor_fb.online:
                return self._abort_drive_only(f"回正中止：AK60 #{motor_id} 反馈掉线")
            if motor_fb.error != 0:
                return self._abort_drive_only(
                    f"回正中止：AK60 #{motor_id} 报故障码 0x{motor_fb.error:02X}"
                )
            if not is_raw_in_physical_range(motor_fb.position_raw, low, high):
                return self._abort_drive_only(
                    f"回正中止：AK60 #{motor_id} 位置 {motor_fb.position_raw} 越出标定安全行程"
                )
            motors.append(motor_fb)

        elapsed = now - self._phase_start
        self._phase_ticks += 1

        if self._phase == "align_enable":
            if all(m.armed for m in motors):
                self._enter_phase("align_move", now)
                self._reset_align_trackers(now)
                self._last_fb_seq = None
                self._message = "双 AK60 已使能，正在柔顺回正至标定朝前位"
            elif elapsed >= ALIGN_ENABLE_TIMEOUT:
                return self._abort_drive_only("回正中止：AK60 未能在 1.5s 内进入 MIT 使能状态")
            else:
                enable_slots = [
                    ActuatorSlot(ACTION_AK60_ENABLE, m.motor_id, 0, 0, 0)
                    for m in motors
                    if not m.armed
                ]
                enable_slots.extend(self._stop_drive_slots())
                return tuple(enable_slots)

        if self._phase == "align_move":
            if not all(m.armed for m in motors):
                return self._abort_drive_only("回正中止：AK60 意外退出 MIT 使能")
            if (now - self._phase_start) >= cfg.homing_timeout:
                return self._abort_with_brake(
                    self._axis_order,
                    f"回正超时：超过 {cfg.homing_timeout:.1f}s 未完成标定朝前位对正",
                )

            is_new_sample = self._last_fb_seq != feedback.sequence
            if is_new_sample:
                self._last_fb_seq = feedback.sequence

            cmd_slots: list[ActuatorSlot] = []
            all_settled = True
            for idx, (motor_id, zero_raw, low, high) in enumerate(axes):
                actual = motors[idx].position_raw
                error = zero_raw - actual
                distance = abs(error)

                if is_new_sample:
                    if distance <= ALIGN_TOLERANCE:
                        self._align_settled[idx] += 1
                    else:
                        self._align_settled[idx] = 0
                    if (
                        distance <= ALIGN_TOLERANCE
                        or (distance + ALIGN_PROGRESS_COUNTS) <= self._align_best_dist[idx]
                    ):
                        self._align_best_dist[idx] = distance
                        self._align_last_progress[idx] = now

                if distance > ALIGN_TOLERANCE and (
                    now - self._align_last_progress[idx]
                ) >= ALIGN_STALL_TIMEOUT:
                    return self._abort_with_brake(
                        self._axis_order,
                        f"回正卡滞：AK60 #{motor_id} 超过 {ALIGN_STALL_TIMEOUT:.1f}s 无位置进展",
                    )

                if distance > ALIGN_APPROACH_DISTANCE:
                    max_step = min(
                        ALIGN_STEP,
                        ALIGN_APPROACH_STEP + (distance - ALIGN_APPROACH_DISTANCE) // 2,
                    )
                    kp = ALIGN_TRAVEL_KP
                else:
                    max_step = ALIGN_APPROACH_STEP
                    kp = ALIGN_APPROACH_KP

                step = max(-max_step, min(max_step, error))
                cmd_pos = max(low, min(high, actual + step))
                cmd_slots.append(
                    ActuatorSlot(
                        ACTION_AK60_POSITION,
                        motor_id,
                        u16_to_i16(cmd_pos),
                        kp,
                        cfg.kd,
                    )
                )
                all_settled = all_settled and (self._align_settled[idx] >= ALIGN_SETTLE_HITS)

            cmd_slots.extend(self._stop_drive_slots())
            if all_settled:
                self._state = "completed"
                self._phase = "idle"
                self._message = "双舵轮标定零位回正完成"
            return tuple(cmd_slots)

        return ()

    def step(
        self,
        now: float,
        feedback: FeedbackFrame | None,
        feedback_fresh: bool,
    ) -> tuple[ActuatorSlot, ...]:
        """推进一步回正/找零状态机，返回本周期应下发的动作槽元组。"""
        if self._state != "running":
            return ()

        if not feedback_fresh or feedback is None:
            return self._abort_with_brake(
                self._axis_order, "航向回正/找零中止：主板反馈超时或未连接"
            )
        if feedback.system_state == SYSTEM_STATE_ESTOP:
            return self._abort_with_brake(
                self._axis_order, "航向回正/找零中止：主板处于 ESTOP 锁存"
            )
        if feedback.firmware_homing_busy:
            return self._abort_drive_only("航向回正/找零中止：STM32 固件正在执行板端找零")

        if self._cfg.homing_mode == "calibrated_align":
            return self._step_calibrated_align(now, feedback)

        if self._phase == "post_arm":
            self._phase_ticks += 1
            slots = (
                ActuatorSlot(ACTION_AK60_ENABLE, self._cfg.bl_ak60_id, 0, 0, 0),
                ActuatorSlot(ACTION_AK60_ENABLE, self._cfg.fr_ak60_id, 0, 0, 0),
                *self._stop_drive_slots(),
            )
            if self._phase_ticks >= HOMING_POST_ARM_TICKS:
                self._state = "completed"
                self._phase = "idle"
                self._message = "双舵轮碰限位找零完成"
            return slots

        motor_id = self._current_motor_id()
        motor_fb = feedback.ak60_by_id(motor_id)
        if motor_fb is None or not motor_fb.online:
            return self._abort_with_brake((motor_id,), f"找零中止：AK60 #{motor_id} 反馈掉线")
        # 对齐固件 ak60_6.c:301：5 字节精简反馈无电流字段，严禁执行堵转电流找零
        if motor_fb.compact_feedback or motor_fb.current_raw is None:
            return self._abort_with_brake(
                (motor_id,),
                f"找零中止：AK60 #{motor_id} 仅上报 5 字节精简反馈（无电流），禁止碰限位堵转找零",
            )

        elapsed = now - self._phase_start
        self._phase_ticks += 1

        if self._phase == "disable":
            slots = [ActuatorSlot(ACTION_AK60_DISABLE, motor_id, 0, 0, 0), *self._stop_drive_slots()]
            if elapsed >= HOMING_DISABLE_DURATION:
                self._enter_phase("enable", now)
                self._message = f"AK60 #{motor_id} 进入 MIT 模式"
            return tuple(slots)

        if self._phase == "enable":
            slots = [ActuatorSlot(ACTION_AK60_ENABLE, motor_id, 0, 0, 0), *self._stop_drive_slots()]
            if elapsed >= HOMING_ENABLE_DURATION:
                self._enter_phase("drive", now)
                self._last_fb_seq = None
                self._message = f"AK60 #{motor_id} 慢速顶限位监测堵转电流"
            return tuple(slots)

        if self._phase == "drive":
            if elapsed >= self._cfg.homing_timeout:
                return self._abort_with_brake(
                    (motor_id,),
                    f"找零超时：AK60 #{motor_id} 超过 {self._cfg.homing_timeout:.1f}s 未触及限位",
                )
            # 仅按新到达的反馈序号计数，避免同帧反馈重复累加导致误判堵转
            if self._last_fb_seq != feedback.sequence:
                self._last_fb_seq = feedback.sequence
                if motor_fb.current_raw > self._cfg.homing_current_threshold:
                    self._stall_hits += 1
                else:
                    self._stall_hits = 0
                if self._stall_hits >= self._cfg.homing_stall_hits:
                    self._enter_phase("brake", now)
                    self._message = (
                        f"AK60 #{motor_id} 命中限位（电流={motor_fb.current_raw}），阻尼刹停"
                    )
                    return tuple(
                        [
                            ActuatorSlot(
                                ACTION_AK60_VELOCITY,
                                motor_id,
                                AK60_HOMING_VEL_STOP,
                                0,
                                AK60_HOMING_KD_STOP,
                            ),
                            *self._stop_drive_slots(),
                        ]
                    )

            return tuple(
                [
                    ActuatorSlot(
                        ACTION_AK60_VELOCITY,
                        motor_id,
                        AK60_HOMING_VEL_DRIVE,
                        0,
                        AK60_HOMING_KD_DRIVE,
                    ),
                    *self._stop_drive_slots(),
                ]
            )

        if self._phase == "brake":
            slots = [
                ActuatorSlot(
                    ACTION_AK60_VELOCITY,
                    motor_id,
                    AK60_HOMING_VEL_STOP,
                    0,
                    AK60_HOMING_KD_STOP,
                ),
                *self._stop_drive_slots(),
            ]
            if elapsed >= HOMING_BRAKE_DURATION:
                self._enter_phase("set_zero", now)
                self._message = f"AK60 #{motor_id} 写入机械零点 (CMD 17)"
            return tuple(slots)

        if self._phase == "set_zero":
            slots = [ActuatorSlot(ACTION_AK60_SET_ZERO, motor_id, 0, 0, 0), *self._stop_drive_slots()]
            if self._phase_ticks >= HOMING_SET_ZERO_TICKS:
                if self._axis_index + 1 < len(self._axis_order):
                    self._axis_index += 1
                    self._enter_phase("disable", now)
                    self._message = f"切换下一轴：AK60 #{self._current_motor_id()} 退模式"
                else:
                    self._enter_phase("post_arm", now)
                    self._message = "双轴零点写入完成，重新使能 AK60"
            return tuple(slots)

        return ()
