"""STM32 v2 IMU UDP 协议（0x82 / TLV 0x1101）纯解码模块（零 ROS 依赖，便于单元测试）。

协议边界约定（严格对齐 ethctl 固件 App/Src/imu_g354.c 与 ethctl_runtime.c）：
  - 外层为 STM32 v2 TLV 帧（magic=0x4355, version=2, type=0x82, options=0x0001, CRC16-Modbus）；
  - 样本 TLV 0x1101（26 B 小端 <IQ3h3hBB）：sample_seq(u32), ptp_time_ns(u64),
    gyro[3](i16, G354 32-bit 高 16 位), accel[3](i16, 高 16 位), status(u8), ptp_locked(u8)；
  - 调试 TLV 0x1102 为串口原始字节流诊断块，解码函数返回 None 供节点跳过并限频提示；
  - 跨越本模块边界对外统一输出 REP-103 量纲：角速度弧度/秒、线加速度米/秒²、时间整数纳秒。
"""

from __future__ import annotations

from dataclasses import dataclass
import math
import struct

from driver_control.chassis_protocol import (
    PROTO_TYPE_IMU,
    pack_tlv,
    pack_v2_frame,
    unpack_v2_frame,
)

TLV_IMU_G354_SAMPLE = 0x1101
TLV_IMU_UART_RAW = 0x1102

IMU_SAMPLE_STRUCT = struct.Struct("<IQ3h3hBB")

IMU_STATUS_CHECKSUM = 0x01
IMU_STATUS_DRDY_TIME = 0x02
IMU_STATUS_PPS_TIME = 0x04

STANDARD_GRAVITY = 9.80665
NANOSECONDS_PER_SECOND = 1_000_000_000
ROS2_TIME_SEC_MIN = -(2**31)
ROS2_TIME_SEC_MAX = (2**31) - 1
UINT32_MASK = 0xFFFFFFFF
UINT32_HALF_RANGE = 1 << 31

VALID_TIMESTAMP_SOURCES = ("ptp", "host_receive")


class PtpNotLockedError(RuntimeError):
    """在强制 PTP 模式下收到未锁定 PTP 帧时抛出，严禁静默回退到宿主机时间。"""


class ImuStreamGuard:
    """200 Hz IMU 数据流边界守卫：拦截非单调时间戳并统计 uint32 序列号丢帧。

    上游 FAST-LIMO 在计算 IMU 步长 dt 时不拦截 dt < 0 的乱序包；
    在驱动发布边界严格要求 stamp_epoch 严格递增，防止乱序/重复包毒化 iKFoM 传播。
    """

    def __init__(self) -> None:
        self._last_stamp_epoch: int | None = None
        self._last_sequence: int | None = None
        self._non_monotonic_drops = 0
        self._sequence_drops = 0

    @property
    def last_stamp_epoch(self) -> int | None:
        return self._last_stamp_epoch

    @property
    def non_monotonic_drops(self) -> int:
        return self._non_monotonic_drops

    @property
    def sequence_drops(self) -> int:
        return self._sequence_drops

    def accept(self, sequence: int, stamp_epoch: int) -> bool:
        """校验单调性并更新丢帧统计；返回 True 表示允许发布，False 表示应丢弃。"""
        if self._last_stamp_epoch is not None and stamp_epoch <= self._last_stamp_epoch:
            self._non_monotonic_drops += 1
            return False

        masked_seq = sequence & UINT32_MASK
        if self._last_sequence is not None:
            seq_delta = (masked_seq - self._last_sequence) & UINT32_MASK
            # 仅在正向半空间内累加丢帧，避免 MCU 重启清零序号时误算溢出
            if 1 < seq_delta < UINT32_HALF_RANGE:
                self._sequence_drops += seq_delta - 1

        self._last_stamp_epoch = stamp_epoch
        self._last_sequence = masked_seq
        return True


@dataclass(frozen=True)
class DecodedImuSample:
    """解码后的单次 STM32 v2 G354 IMU 采样（全 REP-103 标准量纲）。"""

    sequence: int
    ptp_epoch: int                                   # 自 Unix 纪元起的整数纳秒计数
    ptp_locked: bool
    status: int
    timing_mode: str                                 # pps_counter | drdy_capture | packet_fallback
    angular_velocity: tuple[float, float, float]     # 单位：弧度/秒
    linear_acceleration: tuple[float, float, float]  # 单位：米/秒²


def _classify_timing_mode(status: int) -> str:
    """将固件 status 掩码映射为可读时间戳来源档位（对齐 docs/g354_ptp_wiring.md）。"""
    if status & IMU_STATUS_PPS_TIME:
        return "pps_counter"
    if status & IMU_STATUS_DRDY_TIME:
        return "drdy_capture"
    return "packet_fallback"


def decode_imu_frame(
    packet: bytes,
    gyro_scale: float,
    accel_scale: float,
) -> DecodedImuSample | None:
    """校验并解码 STM32 v2 IMU 报文（0x82）。

    遇到 0x1102 串口诊断块时返回 None；校验或结构异常直接抛 ValueError。
    """
    _seq, _ts_ticks, _flags, _ctrl_mode, tlvs = unpack_v2_frame(
        packet, expected_type=PROTO_TYPE_IMU
    )

    sample_raw = tlvs.get(TLV_IMU_G354_SAMPLE)
    if sample_raw is not None:
        if len(sample_raw) != IMU_SAMPLE_STRUCT.size:
            raise ValueError(
                f"TLV 0x1101 IMU 样本长度错误：got={len(sample_raw)}，"
                f"expected={IMU_SAMPLE_STRUCT.size}"
            )
        sample_seq, ptp_epoch, gx, gy, gz, ax, ay, az, status, ptp_locked = (
            IMU_SAMPLE_STRUCT.unpack(sample_raw)
        )
        # 固件已截取 G354 32-bit 定点高 16 位：gyro_scale=0.016 deg/s/LSB，accel_scale=0.2 mg/LSB
        angular_velocity = (
            math.radians(gx * gyro_scale),
            math.radians(gy * gyro_scale),
            math.radians(gz * gyro_scale),
        )
        accel_factor = accel_scale * STANDARD_GRAVITY / 1000.0
        linear_acceleration = (
            ax * accel_factor,
            ay * accel_factor,
            az * accel_factor,
        )
        return DecodedImuSample(
            sequence=sample_seq,
            ptp_epoch=ptp_epoch,
            ptp_locked=bool(ptp_locked),
            status=status,
            timing_mode=_classify_timing_mode(status),
            angular_velocity=angular_velocity,
            linear_acceleration=linear_acceleration,
        )

    if TLV_IMU_UART_RAW in tlvs:
        return None

    raise ValueError("STM32 v2 IMU 报文既不含 0x1101 样本也不含 0x1102 诊断载荷。")


def encode_imu_sample_frame(
    *,
    sequence: int,
    ptp_epoch: int,
    gyro_raw: tuple[int, int, int],
    accel_raw: tuple[int, int, int],
    status: int = IMU_STATUS_CHECKSUM | IMU_STATUS_PPS_TIME,
    ptp_locked: bool = True,
) -> bytes:
    """构造与固件 BuildImuSampleFrame 逐字节一致的 v2 IMU 帧，供测试与回环使用。"""
    sample_bytes = IMU_SAMPLE_STRUCT.pack(
        sequence & 0xFFFFFFFF,
        ptp_epoch,
        gyro_raw[0],
        gyro_raw[1],
        gyro_raw[2],
        accel_raw[0],
        accel_raw[1],
        accel_raw[2],
        status & 0xFF,
        1 if ptp_locked else 0,
    )
    payload = pack_tlv(TLV_IMU_G354_SAMPLE, sample_bytes)
    return pack_v2_frame(
        frame_type=PROTO_TYPE_IMU,
        sequence=sequence & 0xFFFF,
        timestamp_ticks=(ptp_epoch // 1000) & 0xFFFFFFFF,
        payload=payload,
        flags=1 if ptp_locked else 0,
    )


def resolve_imu_timestamp(
    sample: DecodedImuSample,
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
        if not sample.ptp_locked:
            raise PtpNotLockedError(
                f"PTP 未锁定（seq={sample.sequence}，status=0x{sample.status:02X}），"
                "已拒绝静默回退至宿主机接收时间。"
            )
        stamp_epoch = sample.ptp_epoch + offset_ticks
    else:
        stamp_epoch = receive_epoch + offset_ticks

    if stamp_epoch < 0:
        raise ValueError(f"应用偏移后时间戳为负值：{stamp_epoch}")

    sec = stamp_epoch // NANOSECONDS_PER_SECOND
    nanosec = stamp_epoch % NANOSECONDS_PER_SECOND
    if sec < ROS2_TIME_SEC_MIN or sec > ROS2_TIME_SEC_MAX:
        raise ValueError(
            f"时间戳超出 ROS2 Time 表示范围：seq={sample.sequence}，sec={sec}"
        )
    return int(sec), int(nanosec), int(stamp_epoch)
