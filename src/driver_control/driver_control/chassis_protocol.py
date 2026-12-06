"""STM32 底盘与通用执行器合帧 UDP 协议纯编解码模块（零 ROS 依赖，便于单元测试）。

线协议边界约定（106 字节定长帧）：
  - 帧头 16 B（小端 <HBBHHIBBH）：magic=0x4355, version=1, type=1, seq, payload_len=88,
    ts_ticks（微秒计数 mod 2^32）, flags, ctrl_mode, reserved=0；
  - 载荷 88 B（小端 <hhh80sBB）：vx/vy（毫米/秒）、wz（毫弧度/秒）、10 槽动作表、
    action_id（有效=12 / 空闲=0）、reserved=0；
  - 单个动作槽 8 B（大端 >BBhhh）：type_id(u8), motor(u8), param1(i16), param2(i16), param3(i16)；
  - 帧尾 2 B（小端 <H）：覆盖帧头与载荷的 CRC16-Modbus 校验码。

跨越本模块边界对外统一采用 REP-103 量纲：线速度为米/秒，角速度为弧度/秒，时间为秒。
"""

from __future__ import annotations

from collections.abc import Sequence
from dataclasses import dataclass
import math
import struct

PROTO_MAGIC = 0x4355
PROTO_VERSION = 0x01
PROTO_TYPE_CMD = 0x01

HEADER_STRUCT = struct.Struct("<HBBHHIBBH")
PAYLOAD_STRUCT = struct.Struct("<hhh80sBB")
SLOT_STRUCT = struct.Struct(">BBhhh")
CRC_STRUCT = struct.Struct("<H")
FRAME_SIZE = HEADER_STRUCT.size + PAYLOAD_STRUCT.size + CRC_STRUCT.size

ACTION_SLOT_COUNT = 10
ACTION_SLOT_FIELDS = 5
ACTION_ID_IDLE = 0
ACTION_ID_TABLE = 12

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
    """单个通用执行器原始槽位，不绑定具体舵机编号或业务语义。"""

    type_id: int = 0
    motor: int = 0
    param1: int = 0
    param2: int = 0
    param3: int = 0


@dataclass(frozen=True)
class DecodedCommandFrame:
    """解码后的完整 STM32 指令帧，用于回环验收与单元测试核对。"""

    sequence: int
    timestamp_ticks: int
    flags: int
    ctrl_mode: int
    velocity: VelocityCommand
    action_id: int
    slots: tuple[ActuatorSlot, ...]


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
    action_id: int = ACTION_ID_IDLE,
    flags: int = 0,
    ctrl_mode: int = 0,
) -> bytes:
    """组装完整的 106 字节 STM32 底盘与执行器控制 UDP 帧。"""
    if isinstance(sequence, bool) or not isinstance(sequence, int) or sequence < 0:
        raise ValueError(f"帧序号必须为非负整数，实际={sequence}")
    if isinstance(uptime, bool) or not math.isfinite(uptime) or uptime < 0.0:
        raise ValueError(f"运行时长必须为非负有限数，实际={uptime}")
    if len(slots) > ACTION_SLOT_COUNT:
        raise ValueError(f"执行器槽位超过上限 {ACTION_SLOT_COUNT}，实际={len(slots)}")

    checked_flags = _require_int_in_range("flags", flags, UINT8_MIN, UINT8_MAX)
    checked_mode = _require_int_in_range("ctrl_mode", ctrl_mode, UINT8_MIN, UINT8_MAX)
    checked_action_id = _require_int_in_range("action_id", action_id, UINT8_MIN, UINT8_MAX)

    vx_wire = _scale_velocity_axis("linear_x", velocity.linear_x)
    vy_wire = _scale_velocity_axis("linear_y", velocity.linear_y)
    wz_wire = _scale_velocity_axis("angular_z", velocity.angular_z)
    timestamp_ticks = int(uptime * MICROSECONDS_PER_SECOND) & 0xFFFFFFFF

    packed_slots = [_pack_slot(slot, idx) for idx, slot in enumerate(slots)]
    pad_count = ACTION_SLOT_COUNT - len(packed_slots)
    if pad_count > 0:
        packed_slots.append(bytes(pad_count * SLOT_STRUCT.size))
    action_bytes = b"".join(packed_slots)

    header = HEADER_STRUCT.pack(
        PROTO_MAGIC,
        PROTO_VERSION,
        PROTO_TYPE_CMD,
        sequence & 0xFFFF,
        PAYLOAD_STRUCT.size,
        timestamp_ticks,
        checked_flags,
        checked_mode,
        0,
    )
    payload = PAYLOAD_STRUCT.pack(
        vx_wire,
        vy_wire,
        wz_wire,
        action_bytes,
        checked_action_id,
        0,
    )
    body = header + payload
    return body + CRC_STRUCT.pack(crc16_modbus(body))


def decode_command_frame(frame: bytes) -> DecodedCommandFrame:
    """校验并解码 106 字节 STM32 控制帧，用于测试与本地回环抓包核对。"""
    if len(frame) != FRAME_SIZE:
        raise ValueError(f"帧长度错误：got={len(frame)}，expected={FRAME_SIZE}")

    body = frame[:-CRC_STRUCT.size]
    (packet_crc,) = CRC_STRUCT.unpack_from(frame, len(body))
    computed_crc = crc16_modbus(body)
    if packet_crc != computed_crc:
        raise ValueError(
            f"CRC16 校验失败：computed=0x{computed_crc:04X}，packet=0x{packet_crc:04X}"
        )

    (
        magic,
        version,
        frame_type,
        sequence,
        payload_length,
        timestamp_ticks,
        flags,
        ctrl_mode,
        _header_reserved,
    ) = HEADER_STRUCT.unpack_from(body, 0)
    if magic != PROTO_MAGIC:
        raise ValueError(f"帧头魔数错误：got=0x{magic:04X}，expected=0x{PROTO_MAGIC:04X}")
    if version != PROTO_VERSION:
        raise ValueError(f"协议版本不支持：got={version}，expected={PROTO_VERSION}")
    if frame_type != PROTO_TYPE_CMD:
        raise ValueError(f"帧类型不支持：got={frame_type}，expected={PROTO_TYPE_CMD}")
    if payload_length != PAYLOAD_STRUCT.size:
        raise ValueError(
            f"载荷长度不匹配：got={payload_length}，expected={PAYLOAD_STRUCT.size}"
        )

    vx_wire, vy_wire, wz_wire, action_raw, action_id, _payload_reserved = (
        PAYLOAD_STRUCT.unpack_from(body, HEADER_STRUCT.size)
    )
    slots = tuple(
        ActuatorSlot(*SLOT_STRUCT.unpack_from(action_raw, idx * SLOT_STRUCT.size))
        for idx in range(ACTION_SLOT_COUNT)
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
        action_id=action_id,
        slots=slots,
    )
