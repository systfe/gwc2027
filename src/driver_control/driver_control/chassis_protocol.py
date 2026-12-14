"""STM32 v2 TLV 底盘与执行器双向 UDP 协议纯编解码模块（零 ROS 依赖，便于单元测试）。

线协议边界约定（严格对齐 ethctl 固件 App/Inc/udp_control_protocol.h）：
  - 公共帧头 16 B（小端 <HBBHHIBBH）：magic=0x4355, version=2, type, seq, payload_len,
    ts_ticks（微秒计数 mod 2^32）, flags, ctrl_mode, options=0x0001；
  - 载荷由若干 TLV（小端 <HH 类型+长度 + 载荷）拼装；
  - 命令帧 type=0x01：
    * TLV 0x0001（必选，6 B <hhh）：vx/vy（毫米/秒）、wz（毫弧度/秒）；
    * TLV 0x0002（有槽位时附带，82 B <BB80s）：action_seq(seq&0xFF)、slot_count(1..10)、
      10 槽动作表（每槽大端 >BBhhh；slot_count*8 之后尾部字节必须全 0，否则固件整帧拒收）；
  - 反馈帧 type=0x81（MCU 55153 -> 主机 55151，最高 200 Hz）：含系统状态、光电 IO、
    M0601C 在线扫描（0x1011）、AK60 在线扫描（0x1012）、运行指标、故障与动作队列统计；
  - 帧尾 2 B（小端 <H）：覆盖帧头与载荷的 CRC16-Modbus 校验码。

跨越本模块边界对外统一采用 REP-103 量纲：线速度米/秒，角速度弧度/秒，时间秒。
"""

from __future__ import annotations

from collections.abc import Sequence
from dataclasses import dataclass
import math
import struct

PROTO_MAGIC = 0x4355
PROTO_VERSION = 0x02
PROTO_OPTION_TLV = 0x0001

PROTO_TYPE_CMD = 0x01
PROTO_TYPE_FEEDBACK = 0x81
PROTO_TYPE_IMU = 0x82

TLV_COMMAND_MOTION = 0x0001
TLV_COMMAND_ACTIONS = 0x0002

TLV_FEEDBACK_MOTION = 0x1001
TLV_FEEDBACK_ACTUATORS = 0x1002
TLV_FEEDBACK_AK60_POSITION = 0x1003
TLV_FEEDBACK_COMM_DIAG = 0x1004
TLV_FEEDBACK_SYSTEM_STATUS = 0x1005
TLV_FEEDBACK_RUNTIME_METRICS = 0x1006
TLV_FEEDBACK_HEALTH_DIAG = 0x1007
TLV_FEEDBACK_FIRMWARE_INFO = 0x1008
TLV_FEEDBACK_ACTION_STATUS = 0x100A
TLV_FEEDBACK_PE4_INPUT = 0x1010
TLV_FEEDBACK_M0601_SCAN = 0x1011
TLV_FEEDBACK_AK60_SCAN = 0x1012
TLV_FEEDBACK_BUS_HEALTH = 0x1013
TLV_FEEDBACK_AK60_CAN = 0x1014
TLV_FEEDBACK_M0601_BUS = 0x1015
TLV_FEEDBACK_M0601_UART = 0x1016

HEADER_STRUCT = struct.Struct("<HBBHHIBBH")
TLV_HEADER_STRUCT = struct.Struct("<HH")
CRC_STRUCT = struct.Struct("<H")

MOTION_TLV_STRUCT = struct.Struct("<hhh")
ACTIONS_TLV_STRUCT = struct.Struct("<BB80s")
SLOT_STRUCT = struct.Struct(">BBhhh")

SYSTEM_STATUS_STRUCT = struct.Struct("<BBBB")
RUNTIME_METRICS_STRUCT = struct.Struct("<HHHHII")
HEALTH_DIAG_STRUCT = struct.Struct("<IIIIHH")
FIRMWARE_INFO_STRUCT = struct.Struct("<HHHHII")
ACTION_STATUS_STRUCT = struct.Struct("<IIIHHHH")
M0601_SCAN_STRUCT = struct.Struct("<BB8h8h8h8B8B")
AK60_SCAN_STRUCT = struct.Struct("<BB8H8H8B8b8B")
AK60_CAN_STRUCT = struct.Struct("<7IBB8sBx")
M0601_BUS_STRUCT = struct.Struct("<5IBBBx")
M0601_UART_STRUCT = struct.Struct("<4I")

ACTION_SLOT_COUNT = 10
ACTION_SLOT_FIELDS = 5
SERVO_RAW_SIZE = ACTION_SLOT_COUNT * SLOT_STRUCT.size
MAX_CONTROL_FRAME_SIZE = 512

# 新固件动作族编码（对齐 ethctl/App/Inc/motor_business_internal.h）
ACTION_AK60_ENABLE = 13
ACTION_AK60_POSITION = 14
ACTION_AK60_VELOCITY = 15
ACTION_AK60_DISABLE = 16
ACTION_AK60_SET_ZERO = 17
ACTION_AK60_PROBE = 18
ACTION_M0601_SPEED = 51
ACTION_M0601_ACCEL = 52
ACTION_EMERGENCY_STOP = 60
ACTION_EMERGENCY_RESET = 61
ACTION_CLEAR_BUS_ERRORS = 62

SYSTEM_STATE_BOOT = 0
SYSTEM_STATE_NETWORK_READY = 1
SYSTEM_STATE_DEVICE_CHECK = 2
SYSTEM_STATE_READY = 3
SYSTEM_STATE_ACTIVE = 4
SYSTEM_STATE_FAULT = 5
SYSTEM_STATE_ESTOP = 6
SYSTEM_STATE_UPDATE = 7

SYSTEM_STATE_NAMES: dict[int, str] = {
    SYSTEM_STATE_BOOT: "BOOT",
    SYSTEM_STATE_NETWORK_READY: "NETWORK_READY",
    SYSTEM_STATE_DEVICE_CHECK: "DEVICE_CHECK",
    SYSTEM_STATE_READY: "READY",
    SYSTEM_STATE_ACTIVE: "ACTIVE",
    SYSTEM_STATE_FAULT: "FAULT",
    SYSTEM_STATE_ESTOP: "ESTOP",
    SYSTEM_STATE_UPDATE: "UPDATE",
}

FAULT_MODEL_NAMES: dict[int, str] = {
    0: "NONE",
    1: "AX12A",
    2: "AK60",
    3: "M0601C",
    4: "M0603A",
}

FAULT_REASON_NAMES: dict[int, str] = {
    0: "NONE",
    1: "TIMEOUT",
    2: "TX_FAIL",
    3: "AX12A_OVERLOAD",
}

RUNTIME_FLAG_RATE_VALID = 0x0001
ACTION_FLAG_HOMING_BUSY = 0x0002

UINT8_MIN = 0
UINT8_MAX = 255
INT16_MIN = -32768
INT16_MAX = 32767
VELOCITY_WIRE_SCALE = 1000.0
MICROSECONDS_PER_SECOND = 1_000_000


@dataclass(frozen=True)
class VelocityCommand:
    """车体系速度指令（统一 REP-103 量纲：米/秒、弧度/秒）。"""

    linear_x: float = 0.0
    linear_y: float = 0.0
    angular_z: float = 0.0


ZERO_VELOCITY = VelocityCommand()


@dataclass(frozen=True)
class ActuatorSlot:
    """单个通用执行器原始槽位，不绑定具体业务语义。"""

    type_id: int = 0
    motor: int = 0
    param1: int = 0
    param2: int = 0
    param3: int = 0


@dataclass(frozen=True)
class DecodedCommandFrame:
    """解码后的完整 STM32 v2 控制命令帧，用于单元测试与回环核对。"""

    sequence: int
    timestamp_ticks: int
    flags: int
    ctrl_mode: int
    velocity: VelocityCommand
    action_sequence: int
    slot_count: int
    slots: tuple[ActuatorSlot, ...]


@dataclass(frozen=True)
class M0601Telemetry:
    """单台 M0601C 驱动电机实时遥测（speed 与 target_speed 单位为转/分）。"""

    motor_id: int
    online: bool
    speed: int
    target_speed: int
    current_raw: int
    fault: int
    rate: int


@dataclass(frozen=True)
class Ak60Telemetry:
    """单台 AK60 航向电机实时遥测（5 字节精简反馈模式下 current_raw 与 temperature 为 None）。"""

    motor_id: int
    online: bool
    armed: bool
    position_raw: int
    current_raw: int | None
    error: int
    temperature: int | None
    rate: int
    compact_feedback: bool = False


@dataclass(frozen=True)
class FeedbackFrame:
    """解码后的 STM32 v2 反馈帧（type=0x81）。"""

    sequence: int
    timestamp_ticks: int
    system_state: int
    system_state_name: str
    pc3_level: int
    pd13_level: int
    pe4_level: int | None
    firmware_version: str
    board_id: int
    uptime: float
    control_rate: float
    feedback_rate: float
    rate_valid: bool
    control_reject_count: int
    command_age: float
    source_lease_remaining: float
    fault_model: str
    fault_id: int
    fault_reason: str
    action_accepted: int | None
    action_dispatched: int | None
    action_rejected: int | None
    action_queue_depth: int | None
    m0601_motors: tuple[M0601Telemetry, ...]
    ak60_motors: tuple[Ak60Telemetry, ...]
    firmware_homing_busy: bool = False
    ak60_compact_mask: int = 0
    m0601_unmapped_id: int = 0

    def m0601_by_id(self, motor_id: int) -> M0601Telemetry | None:
        if 1 <= motor_id <= len(self.m0601_motors):
            return self.m0601_motors[motor_id - 1]
        return None

    def ak60_by_id(self, motor_id: int) -> Ak60Telemetry | None:
        if 1 <= motor_id <= len(self.ak60_motors):
            return self.ak60_motors[motor_id - 1]
        return None


def crc16_modbus(data: bytes) -> int:
    """计算 Modbus CRC-16 校验码（初值 0xFFFF，反向多项式 0xA001）。"""
    crc = 0xFFFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            if crc & 0x0001:
                crc = (crc >> 1) ^ 0xA001
            else:
                crc >>= 1
    return crc & 0xFFFF


def pack_tlv(field_type: int, value: bytes) -> bytes:
    """封装单个小端 TLV 字段（<HH + payload）。"""
    return TLV_HEADER_STRUCT.pack(field_type & 0xFFFF, len(value)) + value


def unpack_tlvs(payload: bytes) -> dict[int, bytes]:
    """解析 TLV 字节流为 {type: value} 映射，截断或重复键直接抛 ValueError。"""
    fields: dict[int, bytes] = {}
    offset = 0
    total = len(payload)
    while offset < total:
        if total - offset < TLV_HEADER_STRUCT.size:
            raise ValueError(f"TLV 帧头截断：remaining={total - offset}")
        field_type, field_length = TLV_HEADER_STRUCT.unpack_from(payload, offset)
        offset += TLV_HEADER_STRUCT.size
        end = offset + field_length
        if end > total:
            raise ValueError(
                f"TLV 0x{field_type:04X} 载荷截断：need={field_length}，remaining={total - offset}"
            )
        if field_type in fields:
            raise ValueError(f"TLV 0x{field_type:04X} 在单帧中重复出现")
        fields[field_type] = payload[offset:end]
        offset = end
    return fields


def pack_v2_frame(
    frame_type: int,
    sequence: int,
    timestamp_ticks: int,
    payload: bytes,
    flags: int = 0,
    ctrl_mode: int = 0,
) -> bytes:
    """封装带 16 B 帧头、options=0x0001 与 CRC16-Modbus 帧尾的 STM32 v2 帧。"""
    header = HEADER_STRUCT.pack(
        PROTO_MAGIC,
        PROTO_VERSION,
        _require_int_in_range("frame_type", frame_type, UINT8_MIN, UINT8_MAX),
        sequence & 0xFFFF,
        len(payload),
        timestamp_ticks & 0xFFFFFFFF,
        _require_int_in_range("flags", flags, UINT8_MIN, UINT8_MAX),
        _require_int_in_range("ctrl_mode", ctrl_mode, UINT8_MIN, UINT8_MAX),
        PROTO_OPTION_TLV,
    )
    body = header + payload
    return body + CRC_STRUCT.pack(crc16_modbus(body))


def unpack_v2_frame(
    frame: bytes,
    expected_type: int,
) -> tuple[int, int, int, int, dict[int, bytes]]:
    """校验 STM32 v2 帧头、总长与 CRC16，返回 (seq, ts_ticks, flags, ctrl_mode, tlvs)。"""
    min_size = HEADER_STRUCT.size + CRC_STRUCT.size
    if len(frame) < min_size:
        raise ValueError(f"STM32 v2 帧长度不足：got={len(frame)}，min={min_size}")

    body = frame[:-CRC_STRUCT.size]
    (
        magic,
        version,
        frame_type,
        sequence,
        payload_length,
        timestamp_ticks,
        flags,
        ctrl_mode,
        options,
    ) = HEADER_STRUCT.unpack_from(body, 0)
    if magic != PROTO_MAGIC:
        raise ValueError(f"帧头魔数错误：got=0x{magic:04X}，expected=0x{PROTO_MAGIC:04X}")
    if version != PROTO_VERSION:
        raise ValueError(f"协议版本不支持：got={version}，expected={PROTO_VERSION}")
    if frame_type != expected_type:
        raise ValueError(
            f"帧类型不匹配：got=0x{frame_type:02X}，expected=0x{expected_type:02X}"
        )
    if (options & PROTO_OPTION_TLV) == 0:
        raise ValueError(f"缺少 TLV 扩展标志位：options=0x{options:04X}")

    expected_len = HEADER_STRUCT.size + payload_length + CRC_STRUCT.size
    if len(frame) != expected_len:
        raise ValueError(f"帧总长不匹配：got={len(frame)}，expected={expected_len}")

    (packet_crc,) = CRC_STRUCT.unpack_from(frame, len(body))
    computed_crc = crc16_modbus(body)
    if packet_crc != computed_crc:
        raise ValueError(
            f"CRC16 校验失败：computed=0x{computed_crc:04X}，packet=0x{packet_crc:04X}"
        )

    tlvs = unpack_tlvs(body[HEADER_STRUCT.size:])
    return sequence, timestamp_ticks, flags, ctrl_mode, tlvs


def _require_int_in_range(name: str, value: int, lower: int, upper: int) -> int:
    """校验整数字段类型与协议边界，拒绝布尔值与越界值静默截断。"""
    if isinstance(value, bool) or not isinstance(value, int):
        raise ValueError(f"{name} 必须为整数，实际类型={type(value).__name__}")
    if value < lower or value > upper:
        raise ValueError(f"{name} 超出范围 [{lower}, {upper}]，实际={value}")
    return value


def _scale_velocity_axis(name: str, value: float) -> int:
    """将单轴 REP-103 速度转换为 STM32 int16 线协议整数（毫米/秒或毫弧度/秒）。"""
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f"{name} 必须为数值，实际类型={type(value).__name__}")
    if not math.isfinite(value):
        raise ValueError(f"{name} 必须为有限数值，实际={value}")
    scaled = round(value * VELOCITY_WIRE_SCALE)
    if scaled < INT16_MIN or scaled > INT16_MAX:
        raise ValueError(
            f"{name} 换算后超出 int16 协议边界 [{INT16_MIN}, {INT16_MAX}]：raw={value}"
        )
    return int(scaled)


def validate_velocity(linear_x: float, linear_y: float, angular_z: float) -> VelocityCommand:
    """在订阅入口核验速度指令有限性与协议边界，防止 NaN/Inf 或溢出写入控制状态。"""
    _scale_velocity_axis("linear_x", linear_x)
    _scale_velocity_axis("linear_y", linear_y)
    _scale_velocity_axis("angular_z", angular_z)
    return VelocityCommand(
        linear_x=float(linear_x),
        linear_y=float(linear_y),
        angular_z=float(angular_z),
    )


def parse_actuator_array(values: Sequence[int]) -> tuple[ActuatorSlot, ...]:
    """将 Int32MultiArray 整数序列解析为通用动作槽元组（每 5 整数一槽，越界整帧拒收）。"""
    total = len(values)
    if total == 0:
        raise ValueError("执行器指令数组不能为空，至少需要 1 组 5 整数槽位。")
    if (total % ACTION_SLOT_FIELDS) != 0:
        raise ValueError(
            f"执行器指令数组长度必须为 {ACTION_SLOT_FIELDS} 的整数倍，实际={total}"
        )

    slot_count = total // ACTION_SLOT_FIELDS
    if slot_count > ACTION_SLOT_COUNT:
        raise ValueError(
            f"执行器槽位数量超出协议上限 {ACTION_SLOT_COUNT}，实际={slot_count}"
        )

    slots: list[ActuatorSlot] = []
    for index in range(slot_count):
        base = index * ACTION_SLOT_FIELDS
        prefix = f"slot[{index}]"
        slots.append(
            ActuatorSlot(
                type_id=_require_int_in_range(
                    f"{prefix}.type_id", values[base], UINT8_MIN, UINT8_MAX
                ),
                motor=_require_int_in_range(
                    f"{prefix}.motor", values[base + 1], UINT8_MIN, UINT8_MAX
                ),
                param1=_require_int_in_range(
                    f"{prefix}.param1", values[base + 2], INT16_MIN, INT16_MAX
                ),
                param2=_require_int_in_range(
                    f"{prefix}.param2", values[base + 3], INT16_MIN, INT16_MAX
                ),
                param3=_require_int_in_range(
                    f"{prefix}.param3", values[base + 4], INT16_MIN, INT16_MAX
                ),
            )
        )
    return tuple(slots)


def resolve_active_velocity(
    command: VelocityCommand,
    last_update: float | None,
    now: float,
    timeout: float,
) -> tuple[VelocityCommand, bool]:
    """根据断联急停超时门控判定当前有效下发速度，返回 (有效速度, 是否已超时)。"""
    if isinstance(timeout, bool) or not math.isfinite(timeout) or timeout <= 0.0:
        raise ValueError(f"断联急停超时必须为正数，实际={timeout}")
    if last_update is None:
        return ZERO_VELOCITY, False
    if (now - last_update) >= timeout:
        return ZERO_VELOCITY, True
    return command, False


def _pack_slot(slot: ActuatorSlot, index: int) -> bytes:
    """将单个槽位按 STM32 约定的大端字节序打包为 8 字节。"""
    prefix = f"slot[{index}]"
    return SLOT_STRUCT.pack(
        _require_int_in_range(f"{prefix}.type_id", slot.type_id, UINT8_MIN, UINT8_MAX),
        _require_int_in_range(f"{prefix}.motor", slot.motor, UINT8_MIN, UINT8_MAX),
        _require_int_in_range(f"{prefix}.param1", slot.param1, INT16_MIN, INT16_MAX),
        _require_int_in_range(f"{prefix}.param2", slot.param2, INT16_MIN, INT16_MAX),
        _require_int_in_range(f"{prefix}.param3", slot.param3, INT16_MIN, INT16_MAX),
    )


def encode_command_frame(
    sequence: int,
    uptime: float,
    velocity: VelocityCommand,
    slots: Sequence[ActuatorSlot] = (),
    flags: int = 0,
    ctrl_mode: int = 0,
) -> bytes:
    """组装 STM32 v2 控制命令帧（必含 TLV 0x0001；有动作槽时附加 TLV 0x0002）。"""
    if isinstance(sequence, bool) or not isinstance(sequence, int) or sequence < 0:
        raise ValueError(f"帧序号必须为非负整数，实际={sequence}")
    if isinstance(uptime, bool) or not math.isfinite(uptime) or uptime < 0.0:
        raise ValueError(f"运行时长必须为非负有限数，实际={uptime}")
    if len(slots) > ACTION_SLOT_COUNT:
        raise ValueError(f"执行器槽位超过上限 {ACTION_SLOT_COUNT}，实际={len(slots)}")

    vx_wire = _scale_velocity_axis("linear_x", velocity.linear_x)
    vy_wire = _scale_velocity_axis("linear_y", velocity.linear_y)
    wz_wire = _scale_velocity_axis("angular_z", velocity.angular_z)
    timestamp_ticks = int(uptime * MICROSECONDS_PER_SECOND) & 0xFFFFFFFF

    # 固件 ParseCommandFrame 强制要求每帧携带 TLV 0x0001（即使底盘已改为上位机舵轮解算）
    payload = pack_tlv(TLV_COMMAND_MOTION, MOTION_TLV_STRUCT.pack(vx_wire, vy_wire, wz_wire))

    if slots:
        packed_slots = [_pack_slot(slot, idx) for idx, slot in enumerate(slots)]
        pad_count = ACTION_SLOT_COUNT - len(packed_slots)
        if pad_count > 0:
            # 固件严查 slot_count*8..80 必须全 0，否则整帧丢弃
            packed_slots.append(bytes(pad_count * SLOT_STRUCT.size))
        action_bytes = b"".join(packed_slots)
        payload += pack_tlv(
            TLV_COMMAND_ACTIONS,
            ACTIONS_TLV_STRUCT.pack(sequence & 0xFF, len(slots), action_bytes),
        )

    return pack_v2_frame(
        frame_type=PROTO_TYPE_CMD,
        sequence=sequence,
        timestamp_ticks=timestamp_ticks,
        payload=payload,
        flags=flags,
        ctrl_mode=ctrl_mode,
    )


def decode_command_frame(frame: bytes) -> DecodedCommandFrame:
    """按固件 ParseCommandFrame 同等规则校验并解码 STM32 v2 命令帧。"""
    if len(frame) > MAX_CONTROL_FRAME_SIZE:
        raise ValueError(f"命令帧长度超出上限 {MAX_CONTROL_FRAME_SIZE}：got={len(frame)}")

    sequence, timestamp_ticks, flags, ctrl_mode, tlvs = unpack_v2_frame(
        frame, expected_type=PROTO_TYPE_CMD
    )

    motion_raw = tlvs.get(TLV_COMMAND_MOTION)
    if motion_raw is None or len(motion_raw) != MOTION_TLV_STRUCT.size:
        raise ValueError("命令帧缺少合法的 TLV 0x0001 速度载荷。")
    vx_wire, vy_wire, wz_wire = MOTION_TLV_STRUCT.unpack(motion_raw)

    action_sequence = 0
    slot_count = 0
    slots: tuple[ActuatorSlot, ...] = ()
    actions_raw = tlvs.get(TLV_COMMAND_ACTIONS)
    if actions_raw is not None:
        if len(actions_raw) != ACTIONS_TLV_STRUCT.size:
            raise ValueError(
                f"TLV 0x0002 长度错误：got={len(actions_raw)}，expected={ACTIONS_TLV_STRUCT.size}"
            )
        action_sequence, slot_count, servo_raw = ACTIONS_TLV_STRUCT.unpack(actions_raw)
        if slot_count > ACTION_SLOT_COUNT:
            raise ValueError(f"TLV 0x0002 slot_count 越界：{slot_count}")
        used_bytes = slot_count * SLOT_STRUCT.size
        if any(byte != 0 for byte in servo_raw[used_bytes:]):
            raise ValueError("TLV 0x0002 有效槽位尾部填充存在非零字节。")
        slots = tuple(
            ActuatorSlot(*SLOT_STRUCT.unpack_from(servo_raw, idx * SLOT_STRUCT.size))
            for idx in range(slot_count)
        )

    return DecodedCommandFrame(
        sequence=sequence,
        timestamp_ticks=timestamp_ticks,
        flags=flags,
        ctrl_mode=ctrl_mode,
        velocity=VelocityCommand(
            linear_x=vx_wire / VELOCITY_WIRE_SCALE,
            linear_y=vy_wire / VELOCITY_WIRE_SCALE,
            angular_z=wz_wire / VELOCITY_WIRE_SCALE,
        ),
        action_sequence=action_sequence,
        slot_count=slot_count,
        slots=slots,
    )


def decode_feedback_frame(frame: bytes) -> FeedbackFrame:
    """校验并解码 STM32 v2 反馈帧（type=0x81），提取状态、光电、扫描与健康指标。"""
    sequence, timestamp_ticks, _flags, _ctrl_mode, tlvs = unpack_v2_frame(
        frame, expected_type=PROTO_TYPE_FEEDBACK
    )

    sys_raw = tlvs.get(TLV_FEEDBACK_SYSTEM_STATUS)
    if sys_raw is None or len(sys_raw) != SYSTEM_STATUS_STRUCT.size:
        raise ValueError("反馈帧缺少合法的 TLV 0x1005 系统状态载荷。")
    system_state, pc3_level, pd13_level, _reserved = SYSTEM_STATUS_STRUCT.unpack(sys_raw)

    pe4_raw = tlvs.get(TLV_FEEDBACK_PE4_INPUT)
    pe4_level: int | None = None
    if pe4_raw is not None:
        if pe4_raw not in (b"\x00", b"\x01"):
            raise ValueError(f"TLV 0x1010 PE4 输入载荷非法：{pe4_raw!r}")
        pe4_level = pe4_raw[0]

    rt_raw = tlvs.get(TLV_FEEDBACK_RUNTIME_METRICS)
    if rt_raw is None or len(rt_raw) != RUNTIME_METRICS_STRUCT.size:
        raise ValueError("反馈帧缺少合法的 TLV 0x1006 运行指标载荷。")
    _target_hz, ctrl_hz_x10, fb_hz_x10, rt_flags, _cycle_cnt, uptime_ticks = (
        RUNTIME_METRICS_STRUCT.unpack(rt_raw)
    )

    health_raw = tlvs.get(TLV_FEEDBACK_HEALTH_DIAG)
    if health_raw is None or len(health_raw) != HEALTH_DIAG_STRUCT.size:
        raise ValueError("反馈帧缺少合法的 TLV 0x1007 健康诊断载荷。")
    reject_count, _stale_mask, cmd_age_ticks, _reset_reason, lease_ticks, _min_heap = (
        HEALTH_DIAG_STRUCT.unpack(health_raw)
    )

    fw_raw = tlvs.get(TLV_FEEDBACK_FIRMWARE_INFO)
    if fw_raw is None or len(fw_raw) != FIRMWARE_INFO_STRUCT.size:
        raise ValueError("反馈帧缺少合法的 TLV 0x1008 固件版本载荷。")
    fw_major, fw_minor, fw_patch, _fw_proto, fw_build, board_id = (
        FIRMWARE_INFO_STRUCT.unpack(fw_raw)
    )

    diag_raw = tlvs.get(TLV_FEEDBACK_COMM_DIAG)
    if diag_raw is None or len(diag_raw) != 26:
        raise ValueError("反馈帧缺少合法的 TLV 0x1004 通信诊断载荷。")
    fault_model_code = diag_raw[22]
    fault_id = diag_raw[23]
    fault_reason_code = diag_raw[24]

    action_accepted: int | None = None
    action_dispatched: int | None = None
    action_rejected: int | None = None
    action_queue_depth: int | None = None
    firmware_homing_busy = False
    act_status_raw = tlvs.get(TLV_FEEDBACK_ACTION_STATUS)
    if act_status_raw is not None:
        if len(act_status_raw) != ACTION_STATUS_STRUCT.size:
            raise ValueError("TLV 0x100A 动作队列统计长度错误。")
        (
            action_accepted,
            action_dispatched,
            action_rejected,
            _last_acc_seq,
            _last_disp_seq,
            action_queue_depth,
            act_flags,
        ) = ACTION_STATUS_STRUCT.unpack(act_status_raw)
        firmware_homing_busy = bool(act_flags & ACTION_FLAG_HOMING_BUSY)

    ak60_compact_mask = 0
    ak60_can_raw = tlvs.get(TLV_FEEDBACK_AK60_CAN)
    if ak60_can_raw is not None:
        if len(ak60_can_raw) != AK60_CAN_STRUCT.size:
            raise ValueError("TLV 0x1014 AK60 CAN2 诊断载荷长度错误。")
        ak60_compact_mask = int(AK60_CAN_STRUCT.unpack(ak60_can_raw)[-1])

    m0601_unmapped_id = 0
    m0601_bus_raw = tlvs.get(TLV_FEEDBACK_M0601_BUS)
    if m0601_bus_raw is not None:
        if len(m0601_bus_raw) != M0601_BUS_STRUCT.size:
            raise ValueError("TLV 0x1015 M0601C 总线诊断载荷长度错误。")
        m0601_unmapped_id = int(M0601_BUS_STRUCT.unpack(m0601_bus_raw)[-1])

    m0601_uart_raw = tlvs.get(TLV_FEEDBACK_M0601_UART)
    if m0601_uart_raw is not None and len(m0601_uart_raw) != M0601_UART_STRUCT.size:
        raise ValueError("TLV 0x1016 M0601C 串口诊断载荷长度错误。")

    m0601_motors: tuple[M0601Telemetry, ...] = ()
    m0601_raw = tlvs.get(TLV_FEEDBACK_M0601_SCAN)
    if m0601_raw is not None:
        if len(m0601_raw) != M0601_SCAN_STRUCT.size:
            raise ValueError("TLV 0x1011 M0601C 扫描载荷长度错误。")
        vals = M0601_SCAN_STRUCT.unpack(m0601_raw)
        online_mask = vals[0]
        speeds = vals[2:10]
        targets = vals[10:18]
        currents = vals[18:26]
        faults = vals[26:34]
        rates = vals[34:42]
        m0601_motors = tuple(
            M0601Telemetry(
                motor_id=idx + 1,
                online=bool(online_mask & (1 << idx)),
                speed=int(speeds[idx]),
                target_speed=int(targets[idx]),
                current_raw=int(currents[idx]),
                fault=int(faults[idx]),
                rate=int(rates[idx]),
            )
            for idx in range(8)
        )

    ak60_motors: tuple[Ak60Telemetry, ...] = ()
    ak60_raw = tlvs.get(TLV_FEEDBACK_AK60_SCAN)
    if ak60_raw is not None:
        if len(ak60_raw) != AK60_SCAN_STRUCT.size:
            raise ValueError("TLV 0x1012 AK60 扫描载荷长度错误。")
        vals = AK60_SCAN_STRUCT.unpack(ak60_raw)
        online_mask = vals[0]
        armed_mask = vals[1]
        pos_raws = vals[2:10]
        cur_raws = vals[10:18]
        errors = vals[18:26]
        temps = vals[26:34]
        rates = vals[34:42]
        ak60_motors = tuple(
            Ak60Telemetry(
                motor_id=idx + 1,
                online=bool(online_mask & (1 << idx)),
                armed=bool(armed_mask & (1 << idx)),
                position_raw=int(pos_raws[idx]),
                current_raw=None if (ak60_compact_mask & (1 << idx)) else int(cur_raws[idx]),
                error=int(errors[idx]),
                temperature=None if (ak60_compact_mask & (1 << idx)) else int(temps[idx]),
                rate=int(rates[idx]),
                compact_feedback=bool(ak60_compact_mask & (1 << idx)),
            )
            for idx in range(8)
        )

    return FeedbackFrame(
        sequence=sequence,
        timestamp_ticks=timestamp_ticks,
        system_state=system_state,
        system_state_name=SYSTEM_STATE_NAMES.get(system_state, f"UNKNOWN({system_state})"),
        pc3_level=pc3_level,
        pd13_level=pd13_level,
        pe4_level=pe4_level,
        firmware_version=f"{fw_major}.{fw_minor}.{fw_patch}+{fw_build}",
        board_id=board_id,
        uptime=uptime_ticks / 1000.0,
        control_rate=ctrl_hz_x10 / 10.0,
        feedback_rate=fb_hz_x10 / 10.0,
        rate_valid=bool(rt_flags & RUNTIME_FLAG_RATE_VALID),
        control_reject_count=reject_count,
        command_age=cmd_age_ticks / 1000.0,
        source_lease_remaining=lease_ticks / 1000.0,
        fault_model=FAULT_MODEL_NAMES.get(fault_model_code, str(fault_model_code)),
        fault_id=fault_id,
        fault_reason=FAULT_REASON_NAMES.get(fault_reason_code, str(fault_reason_code)),
        action_accepted=action_accepted,
        action_dispatched=action_dispatched,
        action_rejected=action_rejected,
        action_queue_depth=action_queue_depth,
        m0601_motors=m0601_motors,
        ak60_motors=ak60_motors,
        firmware_homing_busy=firmware_homing_busy,
        ak60_compact_mask=ak60_compact_mask,
        m0601_unmapped_id=m0601_unmapped_id,
    )


def encode_feedback_frame(
    *,
    sequence: int = 1,
    system_state: int = SYSTEM_STATE_ACTIVE,
    pc3_level: int = 0,
    pd13_level: int = 1,
    pe4_level: int | None = 1,
    ak60_online: dict[int, tuple[int, int]] | None = None,
    ak60_armed_ids: Sequence[int] | None = None,
    ak60_compact_ids: Sequence[int] = (),
    ak60_errors: dict[int, int] | None = None,
    m0601_online: dict[int, int] | None = None,
    m0601_unmapped_id: int = 0,
    firmware_homing_busy: bool = False,
    uptime: float = 1.0,
) -> bytes:
    """构造合规的 STM32 v2 反馈帧（0x81，对齐 F407 v0.4.9 TLV），用于单元测试与回环验收。

    ak60_online: {motor_id: (position_raw, current_raw)}
    m0601_online: {motor_id: speed_rpm}
    """
    ak60_map = ak60_online or {}
    m0601_map = m0601_online or {}
    ak60_err_map = ak60_errors or {}
    armed_set = set(ak60_map.keys()) if ak60_armed_ids is None else set(ak60_armed_ids)
    compact_mask = 0
    for motor_id in ak60_compact_ids:
        compact_mask |= 1 << (motor_id - 1)

    ak_mask = 0
    ak_armed = 0
    for motor_id in armed_set:
        ak_armed |= 1 << (motor_id - 1)
    ak_pos = [32768] * 8
    ak_cur = [2048] * 8
    ak_err = [0] * 8
    ak_temp = [25] * 8
    ak_hz = [0] * 8
    for motor_id, (pos_raw, cur_raw) in ak60_map.items():
        idx = motor_id - 1
        ak_mask |= 1 << idx
        ak_pos[idx] = pos_raw & 0xFFFF
        ak_cur[idx] = 0 if (compact_mask & (1 << idx)) else (cur_raw & 0xFFFF)
        ak_err[idx] = ak60_err_map.get(motor_id, 0) & 0xFF
        ak_temp[idx] = 0 if (compact_mask & (1 << idx)) else 25
        ak_hz[idx] = 50

    m1_mask = 0
    m1_speed = [0] * 8
    m1_target = [0] * 8
    m1_cur = [0] * 8
    m1_fault = [0] * 8
    m1_hz = [0] * 8
    for motor_id, rpm in m0601_map.items():
        idx = motor_id - 1
        m1_mask |= 1 << idx
        m1_speed[idx] = int(rpm)
        m1_target[idx] = int(rpm)
        m1_hz[idx] = 50

    action_flags = 1 | (ACTION_FLAG_HOMING_BUSY if firmware_homing_busy else 0)
    payload = b"".join(
        [
            pack_tlv(TLV_FEEDBACK_MOTION, MOTION_TLV_STRUCT.pack(0, 0, 0)),
            pack_tlv(TLV_FEEDBACK_ACTUATORS, bytes(28)),
            pack_tlv(TLV_FEEDBACK_AK60_POSITION, bytes(6)),
            pack_tlv(TLV_FEEDBACK_COMM_DIAG, bytes(26)),
            pack_tlv(
                TLV_FEEDBACK_SYSTEM_STATUS,
                SYSTEM_STATUS_STRUCT.pack(system_state, pc3_level, pd13_level, 0),
            ),
            pack_tlv(
                TLV_FEEDBACK_RUNTIME_METRICS,
                RUNTIME_METRICS_STRUCT.pack(
                    200, 2000, 2000, RUNTIME_FLAG_RATE_VALID, 100, int(uptime * 1000)
                ),
            ),
            pack_tlv(
                TLV_FEEDBACK_HEALTH_DIAG,
                HEALTH_DIAG_STRUCT.pack(0, 0, 10, 0x08, 290, 1024),
            ),
            pack_tlv(
                TLV_FEEDBACK_FIRMWARE_INFO,
                FIRMWARE_INFO_STRUCT.pack(0, 4, 9, 2, 20261211, 0x46343037),
            ),
            pack_tlv(
                TLV_FEEDBACK_ACTION_STATUS,
                ACTION_STATUS_STRUCT.pack(1, 1, 0, sequence & 0xFFFF, sequence & 0xFFFF, 0, action_flags),
            ),
            pack_tlv(
                TLV_FEEDBACK_M0601_SCAN,
                M0601_SCAN_STRUCT.pack(
                    m1_mask, 0, *m1_speed, *m1_target, *m1_cur, *m1_fault, *m1_hz
                ),
            ),
            pack_tlv(
                TLV_FEEDBACK_AK60_SCAN,
                AK60_SCAN_STRUCT.pack(
                    ak_mask, ak_armed, *ak_pos, *ak_cur, *ak_err, *ak_temp, *ak_hz
                ),
            ),
            pack_tlv(
                TLV_FEEDBACK_AK60_CAN,
                AK60_CAN_STRUCT.pack(
                    1, 0, 10, 10, 0, 0, 0, 5 if compact_mask else 8, 0, bytes(8), compact_mask
                ),
            ),
            pack_tlv(
                TLV_FEEDBACK_M0601_BUS,
                M0601_BUS_STRUCT.pack(10, 0, 100, 10, 0, 3, 3, m0601_unmapped_id & 0xFF),
            ),
            pack_tlv(TLV_FEEDBACK_M0601_UART, M0601_UART_STRUCT.pack(0, 0, 0, 0)),
        ]
    )
    if pe4_level is not None:
        payload += pack_tlv(TLV_FEEDBACK_PE4_INPUT, bytes([1 if pe4_level else 0]))

    return pack_v2_frame(
        frame_type=PROTO_TYPE_FEEDBACK,
        sequence=sequence,
        timestamp_ticks=int(uptime * MICROSECONDS_PER_SECOND) & 0xFFFFFFFF,
        payload=payload,
    )
