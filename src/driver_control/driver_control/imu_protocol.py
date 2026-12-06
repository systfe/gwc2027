"""STM32 IMU5 UDP 协议与 Epson M-G354 载荷纯解码模块（零 ROS 依赖，便于单元测试）。

协议边界量纲换算约定：
  - STM32 报文内部时间戳为微秒、运行计数为毫秒；
  - Epson M-G354 内部为 32-bit 大端定点原码；
  - 跨越本模块边界对外一律输出 REP-103 统一标准量纲：
    角速度为弧度/秒，线加速度为米/秒²，纪元时间戳为整数纳秒计数（防止浮点精度损失）。
"""

from __future__ import annotations

from dataclasses import dataclass
import math
import struct

IMU5_MAGIC = b"IMU5"
IMU5_SUPPORTED_VERSION = 1
IMU5_HEADER_STRUCT = struct.Struct("<4sHHI")
IMU5_FRAME_STRUCT = struct.Struct("<IIQB3x36s")

G354_PAYLOAD_SIZE = 36
G354_BURST_ADDRESS = 0x80
G354_DELIMITER = 0x0D

STANDARD_GRAVITY = 9.80665
RAW32_FIXED_SCALE = 65536.0
NANOSECONDS_PER_SECOND = 1_000_000_000
NANOSECONDS_PER_MICROSECOND = 1_000
PTP_STATUS_UNLOCKED = 0
ROS2_TIME_SEC_MIN = -(2**31)
ROS2_TIME_SEC_MAX = (2**31) - 1

VALID_TIMESTAMP_SOURCES = ("ptp", "host_receive")


class PtpNotLockedError(RuntimeError):
    """在强制 PTP 模式下收到未锁定 PTP 帧时抛出，严禁静默回退到宿主机时间。"""


@dataclass(frozen=True)
class ImuPacketFrame:
    """单帧 STM32 IMU5 UDP 载荷及其时间元数据。"""

    sequence: int
    device_uptime: float  # 单位：秒
    ptp_epoch: int        # 自 Unix 纪元起的整数纳秒计数
    ptp_locked: bool
    ptp_status: int
    payload: bytes


@dataclass(frozen=True)
class DecodedImuSample:
    """解码后的单次 IMU 采样（全 REP-103 标准量纲）。"""

    nd_flags: int
    ea_flags: int
    temperature_raw: int
    angular_velocity: tuple[float, float, float]     # 单位：弧度/秒
    linear_acceleration: tuple[float, float, float]  # 单位：米/秒²
    sample_counter: int


def _unpack_be_i32(data: bytes, offset: int) -> int:
    return struct.unpack_from(">i", data, offset)[0]


def _unpack_be_u16(data: bytes, offset: int) -> int:
    return struct.unpack_from(">H", data, offset)[0]


def _compute_checksum_be_words(data: bytes) -> int:
    if (len(data) % 2) != 0:
        raise ValueError(f"校验和输入字节数必须为偶数，实际={len(data)}")
    total = 0
    for offset in range(0, len(data), 2):
        total = (total + ((data[offset] << 8) | data[offset + 1])) & 0xFFFF
    return total


def parse_imu5_packet(packet: bytes) -> list[ImuPacketFrame]:
    """解析 STM32 IMU5 分组 UDP 报文，按原始帧序列返回。"""
    if len(packet) < IMU5_HEADER_STRUCT.size:
        raise ValueError(
            f"UDP 报文长度不足 IMU5 包头：got={len(packet)}，need>={IMU5_HEADER_STRUCT.size}"
        )

    magic, version, frame_count, _group_seq = IMU5_HEADER_STRUCT.unpack_from(packet, 0)
    if magic != IMU5_MAGIC:
        raise ValueError(f"报文魔数不匹配，期望 {IMU5_MAGIC!r}，实际 {magic!r}")
    if version != IMU5_SUPPORTED_VERSION:
        raise ValueError(f"不支持的 IMU5 协议版本：{version}")
    if frame_count == 0:
        raise ValueError("IMU5 报文的 frame_count 为 0")

    expected_size = IMU5_HEADER_STRUCT.size + frame_count * IMU5_FRAME_STRUCT.size
    if len(packet) < expected_size:
        raise ValueError(
            f"IMU5 报文截断：got={len(packet)}，frame_count={frame_count} 至少需要 {expected_size}"
        )

    frames: list[ImuPacketFrame] = []
    for index in range(frame_count):
        offset = IMU5_HEADER_STRUCT.size + index * IMU5_FRAME_STRUCT.size
        sequence, raw_mono, raw_ptp_epoch, ptp_status, payload = IMU5_FRAME_STRUCT.unpack_from(
            packet, offset
        )
        frames.append(
            ImuPacketFrame(
                sequence=sequence,
                device_uptime=raw_mono / 1000.0,
                ptp_epoch=raw_ptp_epoch * NANOSECONDS_PER_MICROSECOND,
                ptp_locked=(ptp_status != PTP_STATUS_UNLOCKED),
                ptp_status=ptp_status,
                payload=payload,
            )
        )
    return frames


def decode_g354_burst(
    payload: bytes,
    gyro_scale: float,
    accel_scale: float,
) -> DecodedImuSample:
    """解码 Epson M-G354 32-bit 无 GPIO burst 载荷，校验失败直接抛异常。"""
    if len(payload) != G354_PAYLOAD_SIZE:
        raise ValueError(f"G354 载荷长度错误：got={len(payload)}，expected={G354_PAYLOAD_SIZE}")
    if payload[0] != G354_BURST_ADDRESS:
        raise ValueError(f"G354 帧头字节异常：0x{payload[0]:02X}")
    if payload[35] != G354_DELIMITER:
        raise ValueError(f"G354 结束符校验失败：0x{payload[35]:02X}")

    expected_checksum = _unpack_be_u16(payload, 33)
    actual_checksum = _compute_checksum_be_words(payload[1:33])
    if actual_checksum != expected_checksum:
        raise ValueError(
            f"G354 校验和错误：computed=0x{actual_checksum:04X}，packet=0x{expected_checksum:04X}"
        )

    nd_flags = payload[1]
    ea_flags = payload[2]
    temperature_raw = _unpack_be_i32(payload, 3)

    gyro_raw = (
        _unpack_be_i32(payload, 7),
        _unpack_be_i32(payload, 11),
        _unpack_be_i32(payload, 15),
    )
    accel_raw = (
        _unpack_be_i32(payload, 19),
        _unpack_be_i32(payload, 23),
        _unpack_be_i32(payload, 27),
    )
    sample_counter = _unpack_be_u16(payload, 31)

    # 在解码边界内完成向 REP-103（rad/s、m/s²）的统一换算
    angular_velocity = (
        math.radians(gyro_raw[0] * gyro_scale / RAW32_FIXED_SCALE),
        math.radians(gyro_raw[1] * gyro_scale / RAW32_FIXED_SCALE),
        math.radians(gyro_raw[2] * gyro_scale / RAW32_FIXED_SCALE),
    )
    accel_factor = accel_scale * STANDARD_GRAVITY / (1000.0 * RAW32_FIXED_SCALE)
    linear_acceleration = (
        accel_raw[0] * accel_factor,
        accel_raw[1] * accel_factor,
        accel_raw[2] * accel_factor,
    )

    return DecodedImuSample(
        nd_flags=nd_flags,
        ea_flags=ea_flags,
        temperature_raw=temperature_raw,
        angular_velocity=angular_velocity,
        linear_acceleration=linear_acceleration,
        sample_counter=sample_counter,
    )


def resolve_imu_timestamp(
    frame: ImuPacketFrame,
    receive_epoch: int,
    timestamp_source: str,
    stamp_offset: float,
) -> tuple[int, int, int]:
    """根据显式配置的时间戳来源计算 ROS2 时间戳，严禁静默回退时间源。

    返回 (sec, nanosec, stamp_epoch)，其中 stamp_epoch 为整数纳秒纪元时间。
    """
    if timestamp_source not in VALID_TIMESTAMP_SOURCES:
        raise ValueError(
            f"不支持的 timestamp_source='{timestamp_source}'，允许值：{VALID_TIMESTAMP_SOURCES}"
        )

    offset_ticks = round(stamp_offset * NANOSECONDS_PER_SECOND)
    if timestamp_source == "ptp":
        if not frame.ptp_locked:
            raise PtpNotLockedError(
                f"PTP 未锁定（seq={frame.sequence}，ptp_status={frame.ptp_status}），"
                "已拒绝静默回退至宿主机接收时间。"
            )
        stamp_epoch = frame.ptp_epoch + offset_ticks
    else:
        stamp_epoch = receive_epoch + offset_ticks

    if stamp_epoch < 0:
        raise ValueError(f"应用偏移后时间戳为负值：{stamp_epoch}")

    sec = stamp_epoch // NANOSECONDS_PER_SECOND
    nanosec = stamp_epoch % NANOSECONDS_PER_SECOND
    if sec < ROS2_TIME_SEC_MIN or sec > ROS2_TIME_SEC_MAX:
        raise ValueError(
            f"时间戳超出 ROS2 Time 表示范围：seq={frame.sequence}，sec={sec}"
        )
    return int(sec), int(nanosec), int(stamp_epoch)
