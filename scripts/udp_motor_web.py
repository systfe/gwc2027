#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Browser-based STM32 UDP motor test tool.

Run:
    python3 udp_motor_web_test.py

It opens a local browser page. The Python process sends/receives UDP frames.
No third-party packages are required.
"""

from __future__ import annotations

import json
import math
import ipaddress
import select
import secrets
import socket
import struct
import subprocess
import sys
import threading
import time
import webbrowser
import zlib
from collections import deque
from dataclasses import dataclass
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from typing import Any
from urllib.parse import unquote

import udp_firmware_update as fwup


PROTO_MAGIC = 0x4355
PROTO_VERSION = 0x02
PROTO_TYPE_CMD = 0x01
PROTO_TYPE_XIAOMI = 0x02
TLV_COMMAND_XIAOMI = 0x0003
TLV_FEEDBACK_XIAOMI = 0x100E
TLV_FEEDBACK_XIAOMI_LIMITS = 0x100F
XI_LIMITS = struct.Struct("<BBHiiiIIIHH")
XI_LIMITS_READ, XI_LIMITS_WRITE = 9, 10
XI_LIMITS_STATUS = {0: "尚未读取", 1: "正在读取电机配置", 2: "电机配置已读取", 3: "正在写入电机 Flash", 4: "已收到写入 ACK，正在回读", 5: "写入后回读验证通过", 6: "操作未确认或失败"}
XI_LIMITS_ERRORS = {0: "无", 1: "电机配置响应超时", 2: "长度或签名不匹配", 3: "参数无效", 4: "极对数或减速比与主控配置不一致", 5: "写入未确认", 6: "回读限值不一致", 7: "操作已取消"}
XI_CONFIG, XI_SPEED, XI_TRAJECTORY, XI_ALIVE, XI_STOP, XI_RELATIVE, XI_ZERO, XI_DISABLE = range(1, 9)
XI_COMMAND = struct.Struct("<BBHiiiIHH")
XI_FEEDBACK = struct.Struct("<4B2H4iHhhH6I2HI")
XI_STATE_TEXT = {0: "AK60 / 小米 MIT", 1: "小米 VESC 已选择 / 待命", 2: "速度控制", 3: "多圈轨迹", 4: "正在停止", 5: "保护停止"}
XI_ERROR_TEXT = {0: "无", 1: "配置无效", 2: "忙，请先停止", 3: "反馈或坐标失效", 4: "目标越界", 5: "命令编号失效", 6: "客户端保活超时", 7: "CAN 发送失败", 8: "电机故障", 9: "主控未就绪或急停"}
XI_BROWSER_LEASE_S = 1.2
MOTION_BROWSER_LEASE_S = XI_BROWSER_LEASE_S
BOARD_FEEDBACK_TIMEOUT_S = 0.5
BOARD_MOTION_FEEDBACK_TIMEOUT_S = 0.3
# Keep at least one full motion timeout at two datagrams per 1 ms control tick.
CONTROL_SEND_HISTORY_SIZE = 1024
PROTO_TYPE_FB = 0x81
PROTO_TYPE_IMU = 0x82
PROTO_TYPE_CFG_GET_REQ = 0x10
PROTO_TYPE_CFG_SET_REQ = 0x11
PROTO_TYPE_CFG_SAVE_REQ = 0x12
PROTO_TYPE_CFG_LOAD_REQ = 0x13
PROTO_TYPE_BOOT_REQ = 0x14
PROTO_TYPE_CFG_GET_RESP = 0x90
PROTO_TYPE_CFG_SET_RESP = 0x91
PROTO_TYPE_CFG_SAVE_RESP = 0x92
PROTO_TYPE_CFG_LOAD_RESP = 0x93
PROTO_TYPE_BOOT_RESP = 0x94
PROTO_HEAD_LEN = 16
PROTO_CRC_LEN = 2
PROTO_OPTION_TLV_EXTENSIONS = 0x0001
PROTO_HEADER = struct.Struct("<HBBHHIBBH")
TLV_HEADER = struct.Struct("<HH")
TLV_COMMAND_MOTION = 0x0001
TLV_COMMAND_ACTIONS = 0x0002
TLV_FEEDBACK_MOTION = 0x1001
TLV_FEEDBACK_ACTUATORS = 0x1002
TLV_FEEDBACK_AK60_POSITION = 0x1003
TLV_FEEDBACK_COMM_DIAG = 0x1004
TLV_FEEDBACK_SYSTEM_STATUS = 0x1005
TLV_FEEDBACK_PE4_INPUT = 0x1010
TLV_FEEDBACK_RUNTIME_METRICS = 0x1006
TLV_FEEDBACK_HEALTH_DIAG = 0x1007
TLV_FEEDBACK_FIRMWARE_INFO = 0x1008
TLV_FEEDBACK_M0603_DETAIL = 0x1009
TLV_FEEDBACK_ACTION_STATUS = 0x100A
TLV_FEEDBACK_CONTROL_DIAG = 0x100B
TLV_FEEDBACK_BUILD_IDENTITY = 0x100C
TLV_FEEDBACK_TASK_STACK = 0x100D
TLV_FEEDBACK_M0601_SCAN = 0x1011
M0601_SCAN = struct.Struct("<BB8h8h8h8B8B")
TLV_FEEDBACK_AK60_SCAN = 0x1012
AK60_SCAN = struct.Struct("<BB8H8H8B8b8B")
TLV_FEEDBACK_BUS_HEALTH = 0x1013
BUS_HEALTH = struct.Struct("<HHIIHHHHHBBBB")
TLV_IMU_G354_SAMPLE = 0x1101
TLV_IMU_UART_RAW = 0x1102
TLV_CONFIG_WRITE_REQUEST = 0x2001
TLV_CONFIG_RESPONSE_STATUS = 0x2101
TLV_CONFIG_SNAPSHOT = 0x2102
RUNTIME_FLAG_RATE_VALID = 0x0001
CFG_SNAPSHOT_LEN = 66
ACTION_SLOT_COUNT = 10
ACTION_SLOT_SIZE = 8
SERVO_RAW_LEN = 80
ROBOT_CONFIG_UNLOCK_KEY = 0x52434647
ROBOT_CONFIG_FIELD_LOOP_ENABLE_MASK = 1 << 0

LOOP_BITS = {
    "action": 1 << 1,
    "drive": 1 << 3,
    "m0603_speed": 1 << 5,
    "m0603_poll": 1 << 6,
}
ALL_LOOP_MASK = 0
for _bit in LOOP_BITS.values():
    ALL_LOOP_MASK |= _bit

COMM_STATE_TEXT = {0: "正常", 1: "反馈超时", 2: "发送失败", 4: "未启用"}
FAULT_MODEL_TEXT = {0: "无", 1: "AX12A", 2: "AK60", 3: "M0601C", 4: "M0603A"}
FAULT_REASON_TEXT = {0: "无", 1: "反馈超时", 2: "发送失败", 3: "AX12A过载"}
CFG_STATUS_TEXT = {0: "OK", 1: "BAD_KEY", 2: "BAD_FIELD", 3: "RANGE", 4: "UNSUPPORTED", 5: "BAD_LENGTH", 6: "FLASH_ERROR", 7: "REBOOTING"}
IMU_UDP_PORT = 55155
MCU_FEEDBACK_PORT = 55153
ACTION_QUEUE_LIMIT = 64
ACTION_REPEAT_MAX = 10
ACTION_M0603_SPEED = 41
ACTION_M0601_SPEED = 51
ACTION_M0601_SET_ACC = 52
ACTION_AK60_SET_ZERO = 17
ACTION_AK60_PROBE = 18
ACTION_AX12_PING = 26
ACTION_CLEAR_BUS_ERRORS = 62
M0603_DEFAULT_ID = 1
M0603_MOTOR_IDS = set(range(1, 9))
M0601_MOTOR_IDS = set(range(1, 9))
AK60_MOTOR_IDS = set(range(1, 9))
ACTION_EMERGENCY_STOP = 60
ACTION_EMERGENCY_RESET = 61
NON_MOTION_ACTION_TYPES = {
    0, 16, ACTION_AK60_SET_ZERO, ACTION_AK60_PROBE,
    21, 22, 23, 24, ACTION_AX12_PING, 32, 42,
    ACTION_M0601_SET_ACC, ACTION_EMERGENCY_STOP, ACTION_EMERGENCY_RESET,
    ACTION_CLEAR_BUS_ERRORS,
}
RELEASED_PAGES_LIMIT = 1024
XIAOMI_PLOT_HISTORY_LIMIT = 250
MAX_JSON_BODY_SIZE = 64 * 1024
SESSION_TOKEN = secrets.token_urlsafe(24)

MODE_IDLE = "idle"
MODE_STARTING = "starting"
MODE_RUNNING = "running"
MODE_UPDATING = "updating"
MODE_ERROR = "error"


@dataclass
class ActionSlot:
    type_id: int = 0
    motor: int = 0
    p1: int = 0
    p2: int = 0
    p3: int = 0

    def to_bytes(self) -> bytes:
        return struct.pack(
            ">BBhhh",
            clamp_u8(self.type_id),
            clamp_u8(self.motor),
            clamp_i16(self.p1),
            clamp_i16(self.p2),
            clamp_i16(self.p3),
        )

    def text(self) -> str:
        return f"type={self.type_id}, motor={self.motor}, p1={self.p1}, p2={self.p2}, p3={self.p3}"


@dataclass
class QueuedAction:
    slot: ActionSlot
    remaining: int


def slot_activates_motion(slot: ActionSlot) -> bool:
    if slot.type_id in NON_MOTION_ACTION_TYPES:
        return False
    if slot.type_id in {25, ACTION_M0603_SPEED, ACTION_M0601_SPEED} and slot.p1 == 0:
        return False
    return True


def clamp_i16(value: Any) -> int:
    return max(-32768, min(32767, int(float(value))))


def clamp_u8(value: Any) -> int:
    return max(0, min(255, int(float(value))))


def require_int(value: Any, name: str, minimum: int, maximum: int) -> int:
    """Parse an integer without silently truncating unsafe user input."""
    if isinstance(value, bool):
        raise ValueError(f"{name} 必须是整数")
    try:
        number = int(str(value).strip())
    except (TypeError, ValueError) as exc:
        raise ValueError(f"{name} 必须是整数") from exc
    if not minimum <= number <= maximum:
        raise ValueError(f"{name} 必须在 {minimum}～{maximum} 之间")
    return number


def require_ipv4(value: Any, name: str, *, allow_unspecified: bool = False) -> str:
    try:
        address = ipaddress.ip_address(str(value).strip())
    except ValueError as exc:
        raise ValueError(f"{name} 不是有效的 IPv4 地址") from exc
    if address.version != 4 or (address.is_unspecified and not allow_unspecified):
        raise ValueError(f"{name} 不是有效的 IPv4 地址")
    return str(address)


_INTERFACE_CACHE_LOCK = threading.Lock()
_INTERFACE_BY_IP: dict[str, str] = {}


def _refresh_interface_ip_map() -> dict[str, str]:
    mapping: dict[str, str] = {}
    try:
        output = subprocess.check_output(
            ["ifconfig"],
            text=True,
            stderr=subprocess.DEVNULL,
            timeout=1.0,
        )
    except (OSError, subprocess.SubprocessError):
        return mapping
    current_iface: str | None = None
    for line in output.splitlines():
        if line and not line[0].isspace() and ":" in line:
            current_iface = line.split(":", 1)[0]
        elif current_iface:
            parts = line.strip().split()
            if len(parts) >= 2 and parts[0] == "inet":
                mapping.setdefault(parts[1], current_iface)
    return mapping


def find_interface_for_ip(ip: str) -> str | None:
    if not ip or ip == "0.0.0.0":
        return None
    with _INTERFACE_CACHE_LOCK:
        cached = _INTERFACE_BY_IP.get(ip)
        if cached is not None:
            return cached
        refreshed = _refresh_interface_ip_map()
        _INTERFACE_BY_IP.clear()
        _INTERFACE_BY_IP.update(refreshed)
        return _INTERFACE_BY_IP.get(ip)


def bind_socket_to_interface_for_ip(sock: socket.socket, ip: str) -> str | None:
    if sys.platform != "darwin":
        return None
    interface = find_interface_for_ip(ip)
    if interface is None:
        return None
    # macOS IP_BOUND_IF is not exposed by Python's socket module.
    sock.setsockopt(socket.IPPROTO_IP, 25, struct.pack("I", socket.if_nametoindex(interface)))
    return interface


crc16_modbus = fwup.crc16


def pack_tlv(field_type: int, value: bytes) -> bytes:
    return TLV_HEADER.pack(field_type & 0xFFFF, len(value)) + value


def unpack_tlvs(payload: bytes) -> list[tuple[int, bytes]] | None:
    fields: list[tuple[int, bytes]] = []
    offset = 0
    while offset < len(payload):
        if len(payload) - offset < TLV_HEADER.size:
            return None
        field_type, field_len = TLV_HEADER.unpack_from(payload, offset)
        offset += TLV_HEADER.size
        end = offset + field_len
        if end > len(payload):
            return None
        fields.append((field_type, payload[offset:end]))
        offset = end
    return fields


def build_protocol_frame(frame_type: int, seq: int, payload: bytes = b"", *, ts_us: int | None = None) -> bytes:
    if ts_us is None:
        ts_us = int(time.monotonic() * 1_000_000)
    header = PROTO_HEADER.pack(
        PROTO_MAGIC, PROTO_VERSION, frame_type, seq & 0xFFFF, len(payload),
        ts_us & 0xFFFFFFFF, 0, 0, PROTO_OPTION_TLV_EXTENSIONS,
    )
    frame = header + payload
    return frame + struct.pack("<H", crc16_modbus(frame))


def build_command_frame(seq: int, ts_us: int, vx: int, vy: int, wz: int, slots: list[ActionSlot]) -> bytes:
    raw = bytearray(SERVO_RAW_LEN)
    for index, slot in enumerate(slots[:ACTION_SLOT_COUNT]):
        start = index * ACTION_SLOT_SIZE
        raw[start : start + ACTION_SLOT_SIZE] = slot.to_bytes()
    payload = pack_tlv(TLV_COMMAND_MOTION, struct.pack("<hhh", clamp_i16(vx), clamp_i16(vy), clamp_i16(wz)))
    if slots:
        payload += pack_tlv(TLV_COMMAND_ACTIONS, struct.pack("<BB80s", seq & 0xFF, min(len(slots), ACTION_SLOT_COUNT), bytes(raw)))
    return build_protocol_frame(PROTO_TYPE_CMD, seq, payload, ts_us=ts_us)


def xiaomi_fixed(value: Any, name: str, minimum: float, maximum: float) -> int:
    if isinstance(value, bool):
        raise ValueError(f"{name}必须是数值")
    try:
        number = float(value)
    except (TypeError, ValueError) as exc:
        raise ValueError(f"{name}必须是数值") from exc
    if not math.isfinite(number) or not minimum <= number <= maximum:
        raise ValueError(f"{name}应在 {minimum} 至 {maximum} 之间")
    return round(number * 1000)


def build_xiaomi_frame(seq: int, values: tuple[int, ...]) -> bytes:
    return build_protocol_frame(PROTO_TYPE_XIAOMI, seq,
                                pack_tlv(TLV_COMMAND_XIAOMI, XI_COMMAND.pack(*values)))


def decode_xiaomi_feedback(raw: bytes) -> dict[str, Any] | None:
    if len(raw) != XI_FEEDBACK.size:
        return None
    names = ("node", "state", "valid_flags", "fault", "command_id", "error",
             "position_mrad", "speed_mrad_s", "target_mrad", "current_ma", "voltage_mv",
             "fet_deci_c", "motor_deci_c", "motor_timeout_ms", "speed_age_ms", "position_age_ms",
             "fault_age_ms", "tx_count", "tx_failures", "rx_count", "pole_pairs", "reserved", "gear_ratio_milli")
    result = dict(zip(names, XI_FEEDBACK.unpack(raw)))
    result.update(position_rad=result["position_mrad"] / 1000,
                  speed_rad_s=result["speed_mrad_s"] / 1000,
                  target=result["target_mrad"] / 1000,
                  current_a=result["current_ma"] / 1000,
                  voltage_v=result["voltage_mv"] / 1000,
                  fet_c=result["fet_deci_c"] / 10, motor_c=result["motor_deci_c"] / 10,
                  state_text=XI_STATE_TEXT.get(result["state"], "未知"),
                  error_text=XI_ERROR_TEXT.get(result["error"], "未知"))
    return result


def build_config_frame(frame_type: int, seq: int, payload: bytes = b"") -> bytes:
    tlvs = pack_tlv(TLV_CONFIG_WRITE_REQUEST, payload) if payload else b""
    return build_protocol_frame(frame_type, seq, tlvs)


def build_config_write_payload(loop_mask: int = 0, write_mask: int = 0) -> bytes:
    return struct.pack("<IIIH2s", ROBOT_CONFIG_UNLOCK_KEY, write_mask, loop_mask & 0xFFFFFFFF, 0, b"\x00\x00")


def decode_config_response(data: bytes) -> dict[str, Any] | None:
    if len(data) < PROTO_HEAD_LEN + TLV_HEADER.size + PROTO_CRC_LEN:
        return None
    magic, version, frame_type, seq, payload_len, _ts, _flags, _ctrl, options = PROTO_HEADER.unpack_from(data)
    if magic != PROTO_MAGIC or version != PROTO_VERSION or frame_type not in {
        PROTO_TYPE_CFG_GET_RESP, PROTO_TYPE_CFG_SET_RESP, PROTO_TYPE_CFG_SAVE_RESP,
        PROTO_TYPE_CFG_LOAD_RESP, PROTO_TYPE_BOOT_RESP,
    } or not options & PROTO_OPTION_TLV_EXTENSIONS:
        return None
    expected = PROTO_HEAD_LEN + payload_len + PROTO_CRC_LEN
    if expected != len(data) or crc16_modbus(data[:-2]) != struct.unpack_from("<H", data, len(data) - 2)[0]:
        return None
    fields = unpack_tlvs(data[PROTO_HEAD_LEN:-PROTO_CRC_LEN])
    if fields is None:
        return None
    status_value = next((value for kind, value in fields if kind == TLV_CONFIG_RESPONSE_STATUS), None)
    snapshot_value = next((value for kind, value in fields if kind == TLV_CONFIG_SNAPSHOT), None)
    if status_value is None or len(status_value) != 4 or snapshot_value is None or len(snapshot_value) != CFG_SNAPSHOT_LEN:
        return None
    status, request_type, _reserved = struct.unpack("<BBH", status_value)
    f = struct.unpack("<HHHIHHIIIIHHHHHHIBB18s", snapshot_value)
    return {
        "seq": seq,
        "status": status,
        "status_text": CFG_STATUS_TEXT.get(status, "UNKNOWN"),
        "request_type": request_type,
        "fw_version": f"{f[0]}.{f[1]}.{f[2]}+{f[3]}",
        "loop_enable_mask": f[8],
        "loop_default_mask": f[9],
        "control_tick_hz": f[10],
        "cmd_timeout_ms": f[11],
        "config_revision": f[16],
    }


def decode_feedback_frame(data: bytes) -> dict[str, Any] | None:
    if len(data) < PROTO_HEAD_LEN + TLV_HEADER.size + PROTO_CRC_LEN:
        return None
    magic, version, frame_type, seq, payload_len, ts_us, flags, ctrl_mode, options = PROTO_HEADER.unpack_from(data)
    if magic != PROTO_MAGIC or version != PROTO_VERSION or frame_type != PROTO_TYPE_FB or not options & PROTO_OPTION_TLV_EXTENSIONS:
        return None
    expected = PROTO_HEAD_LEN + payload_len + PROTO_CRC_LEN
    if expected != len(data) or crc16_modbus(data[:-2]) != struct.unpack_from("<H", data, len(data) - 2)[0]:
        return None
    fields = unpack_tlvs(data[PROTO_HEAD_LEN:-PROTO_CRC_LEN])
    if fields is None:
        return None
    decoded = {kind: value for kind, value in fields}
    required = {
        TLV_FEEDBACK_MOTION: 6, TLV_FEEDBACK_ACTUATORS: 28,
        TLV_FEEDBACK_AK60_POSITION: 6, TLV_FEEDBACK_COMM_DIAG: 26,
        TLV_FEEDBACK_SYSTEM_STATUS: 4, TLV_FEEDBACK_RUNTIME_METRICS: 16,
        TLV_FEEDBACK_HEALTH_DIAG: 20, TLV_FEEDBACK_FIRMWARE_INFO: 16,
    }
    if any(len(decoded.get(kind, b"")) != size for kind, size in required.items()):
        return None
    optional_sizes = {TLV_FEEDBACK_M0603_DETAIL: 36, TLV_FEEDBACK_ACTION_STATUS: 20,
                      TLV_FEEDBACK_CONTROL_DIAG: 12, TLV_FEEDBACK_BUILD_IDENTITY: 20,
                      TLV_FEEDBACK_TASK_STACK: 12, TLV_FEEDBACK_XIAOMI: XI_FEEDBACK.size,
                      TLV_FEEDBACK_XIAOMI_LIMITS: XI_LIMITS.size,
                      TLV_FEEDBACK_M0601_SCAN: M0601_SCAN.size,
                      TLV_FEEDBACK_AK60_SCAN: AK60_SCAN.size,
                      TLV_FEEDBACK_BUS_HEALTH: BUS_HEALTH.size}
    if any(kind in decoded and len(decoded[kind]) != size for kind, size in optional_sizes.items()):
        return None
    pe4 = decoded.get(TLV_FEEDBACK_PE4_INPUT)
    if pe4 is not None and pe4 not in (b"\x00", b"\x01"):
        return None
    extensions = {}
    if TLV_FEEDBACK_XIAOMI_LIMITS in decoded:
        names = ("status", "valid", "command_id", "current_ma", "max_speed_mrad_s", "min_speed_mrad_s", "pole_pairs", "gear_ratio_milli", "age_ms", "error", "reserved")
        limits = dict(zip(names, XI_LIMITS.unpack(decoded[TLV_FEEDBACK_XIAOMI_LIMITS])))
        limits.update(status_text=XI_LIMITS_STATUS.get(limits["status"], "未知"), error_text=XI_LIMITS_ERRORS.get(limits["error"], "未知"))
        extensions["xiaomi_limits"] = limits
    if TLV_FEEDBACK_XIAOMI in decoded:
        extensions["xiaomi_vesc"] = decode_xiaomi_feedback(decoded[TLV_FEEDBACK_XIAOMI])
    if TLV_FEEDBACK_M0603_DETAIL in decoded:
        values = struct.unpack("<BBhhbBBBHiHHIIII", decoded[TLV_FEEDBACK_M0603_DETAIL])
        names = ("id", "valid_flags", "speed_raw", "current_raw", "temperature_c", "fault", "mode", "accel_time", "feedback_hz", "turns", "position_raw", "reserved", "last_rx_age_ms", "drive_age_ms", "other_age_ms", "mode_age_ms")
        detail = dict(zip(names, values))
        detail["speed_rpm"] = detail["speed_raw"] / 10.0
        detail["drive_fresh"] = bool(detail["valid_flags"] & 1) and detail["drive_age_ms"] <= 300
        extensions["m0603_detail"] = detail
    if TLV_FEEDBACK_ACTION_STATUS in decoded:
        extensions["action_status"] = dict(zip(
            ("accepted", "dispatched", "rejected", "last_accepted_seq", "last_dispatched_seq", "queue_depth", "flags"),
            struct.unpack("<IIIHHHH", decoded[TLV_FEEDBACK_ACTION_STATUS])))
    if TLV_FEEDBACK_CONTROL_DIAG in decoded:
        extensions["control_diag"] = dict(zip(("max_control_us", "control_overruns", "feedback_drops"), struct.unpack("<III", decoded[TLV_FEEDBACK_CONTROL_DIAG])))
    if TLV_FEEDBACK_BUILD_IDENTITY in decoded:
        values = struct.unpack("<IIIHHBBH", decoded[TLV_FEEDBACK_BUILD_IDENTITY])
        extensions["build_identity"] = dict(zip(
            ("git_hash", "build_epoch", "board_id", "bootloader_version", "config_schema_version", "build_debug", "git_dirty", "reserved"), values))
    if TLV_FEEDBACK_TASK_STACK in decoded:
        extensions["task_stack"] = dict(zip(
            ("task_count", "min_stack_words", "min_stack_task_hash", "sampled_ms"),
            struct.unpack("<HHII", decoded[TLV_FEEDBACK_TASK_STACK])))
    if TLV_FEEDBACK_M0601_SCAN in decoded:
        vals = M0601_SCAN.unpack(decoded[TLV_FEEDBACK_M0601_SCAN])
        online_mask, active_id = vals[0], vals[1]
        speeds, targets, currents = vals[2:10], vals[10:18], vals[18:26]
        faults, hzs = vals[26:34], vals[34:42]
        motors = [
            {
                "id": idx + 1,
                "online": bool(online_mask & (1 << idx)),
                "speed_rpm": speeds[idx],
                "target_rpm": targets[idx],
                "current_raw": currents[idx],
                "fault": faults[idx],
                "hz": hzs[idx],
            }
            for idx in range(8)
        ]
        extensions["m0601_scan"] = {
            "online_mask": online_mask,
            "online_ids": [m["id"] for m in motors if m["online"]],
            "active_id": active_id,
            "motors": motors,
        }
    if TLV_FEEDBACK_AK60_SCAN in decoded:
        vals = AK60_SCAN.unpack(decoded[TLV_FEEDBACK_AK60_SCAN])
        online_mask, armed_mask = vals[0], vals[1]
        pos_raws, cur_raws = vals[2:10], vals[10:18]
        errs, temps, hzs = vals[18:26], vals[26:34], vals[34:42]
        motors = [
            {
                "id": idx + 1,
                "online": bool(online_mask & (1 << idx)),
                "armed": bool(armed_mask & (1 << idx)),
                "pos_raw": pos_raws[idx],
                "current_raw": cur_raws[idx],
                "error": errs[idx],
                "temp_c": temps[idx],
                "hz": hzs[idx],
            }
            for idx in range(8)
        ]
        extensions["ak60_scan"] = {
            "online_mask": online_mask,
            "armed_mask": armed_mask,
            "online_ids": [m["id"] for m in motors if m["online"]],
            "motors": motors,
        }
    if TLV_FEEDBACK_BUS_HEALTH in decoded:
        bh = BUS_HEALTH.unpack(decoded[TLV_FEEDBACK_BUS_HEALTH])
        m0603_mask, ubt_mask, ax12_mask, ax12_err = bh[9], bh[10], bh[11], bh[12]
        extensions["bus_health"] = {
            "can1_tx_fail": bh[0],
            "can2_tx_fail": bh[1],
            "can1_esr": bh[2],
            "can2_esr": bh[3],
            "uart3_err": bh[4],
            "uart3_crc_err": bh[5],
            "uart4_err": bh[6],
            "uart4_crc_err": bh[7],
            "uart6_err": bh[8],
            "m0603_online_mask": m0603_mask,
            "m0603_online_ids": [i + 1 for i in range(8) if m0603_mask & (1 << i)],
            "ubt_online_mask": ubt_mask,
            "ubt_online_ids": [i + 1 for i in range(8) if ubt_mask & (1 << i)],
            "ax12_online_mask": ax12_mask,
            "ax12_online_ids": [i + 1 for i in range(8) if ax12_mask & (1 << i)],
            "ax12_error_mask": ax12_err,
        }
    vx, vy, wz = struct.unpack("<hhh", decoded[TLV_FEEDBACK_MOTION])
    actuators = struct.unpack("<10hiHBB", decoded[TLV_FEEDBACK_ACTUATORS])
    ak60_position_raw = struct.unpack("<3H", decoded[TLV_FEEDBACK_AK60_POSITION])
    diag = decoded[TLV_FEEDBACK_COMM_DIAG]
    status, pc3, pd13, _reserved = struct.unpack("<BBBB", decoded[TLV_FEEDBACK_SYSTEM_STATUS])
    target_hz, control_hz_x10, feedback_hz_x10, runtime_flags, cycle_count, uptime_ms = struct.unpack(
        "<HHHHII", decoded[TLV_FEEDBACK_RUNTIME_METRICS]
    )
    reject_count, stale_mask, command_age_ms, reset_reason, lease_ms, min_heap_div16 = struct.unpack(
        "<IIIIHH", decoded[TLV_FEEDBACK_HEALTH_DIAG]
    )
    fw_major, fw_minor, fw_patch, fw_protocol, fw_build, board_id = struct.unpack(
        "<HHHHII", decoded[TLV_FEEDBACK_FIRMWARE_INFO]
    )
    ak60_ids = list(diag[0:3])
    ak60_hz = list(struct.unpack_from("<3H", diag, 3))
    ak60_state = list(diag[9:12])
    m0601_ids = list(diag[12:14])
    m0601_hz = list(struct.unpack_from("<2H", diag, 14))
    m0601_state = list(diag[18:20])
    m0603_ids = list(diag[20:21])
    m0603_state = list(diag[21:22])
    fault_model = diag[22]
    fault_reason = diag[24]
    return {
        **extensions,
        "seq": seq,
        "ts_us": ts_us,
        "flags": flags,
        "ctrl_mode": ctrl_mode,
        "status": status,
        "protocol_version": version,
        "payload_len": payload_len,
        "tlv_count": len(fields),
        "pd13": pd13,
        "pe4": pe4[0] if pe4 is not None else None,
        "pc3": pc3,
        "vx": vx,
        "vy": vy,
        "wz": wz,
        "joint0": actuators[0],
        "joint1": actuators[1],
        "joint2": actuators[2],
        "heading1_mrad": actuators[3],
        "heading4_mrad": actuators[4],
        "lift_height_mm": actuators[5],
        "drive1_rpm_fb": actuators[6],
        "drive4_rpm_fb": actuators[7],
        "drive1_rpm_target": actuators[8],
        "drive4_rpm_target": actuators[9],
        "m0603_turns": actuators[10],
        "m0603_position_raw": actuators[11],
        "m0603_fault": actuators[12],
        "target_control_hz": target_hz,
        "control_hz": round(control_hz_x10 / 10.0, 1),
        "feedback_hz": round(feedback_hz_x10 / 10.0, 1),
        "rate_valid": bool(runtime_flags & RUNTIME_FLAG_RATE_VALID),
        "control_cycle_count": cycle_count,
        "uptime_ms": uptime_ms,
        "control_reject_count": reject_count,
        "stale_task_mask": stale_mask,
        "command_age_ms": command_age_ms,
        "reset_reason": reset_reason,
        "source_lease_remaining_ms": lease_ms,
        "min_free_heap_bytes": min_heap_div16 * 16,
        "firmware_version": f"{fw_major}.{fw_minor}.{fw_patch}+{fw_build}",
        "firmware_protocol_version": fw_protocol,
        "firmware_board_id": f"0x{board_id:08X}",
        "ak60": [
            {"id": i, "hz": h, "state": COMM_STATE_TEXT.get(s, str(s)), "position_raw": p}
            for i, h, s, p in zip(ak60_ids, ak60_hz, ak60_state, ak60_position_raw)
        ],
        "m0601": [{"id": i, "hz": h, "state": COMM_STATE_TEXT.get(s, str(s))} for i, h, s in zip(m0601_ids, m0601_hz, m0601_state)],
        "m0603": [{"id": i, "state": COMM_STATE_TEXT.get(s, str(s))} for i, s in zip(m0603_ids, m0603_state)],
        "fault": f"{FAULT_MODEL_TEXT.get(fault_model, fault_model)} / {FAULT_REASON_TEXT.get(fault_reason, fault_reason)}",
    }


def decode_imu_frame(data: bytes) -> dict[str, Any] | None:
    """Decode either a parsed G354 sample or a format-independent UART byte chunk."""
    if len(data) < PROTO_HEAD_LEN + TLV_HEADER.size + PROTO_CRC_LEN:
        return None
    magic, version, frame_type, _seq, payload_len, _ts, _flags, _ctrl, options = PROTO_HEADER.unpack_from(data)
    if (magic != PROTO_MAGIC or version != PROTO_VERSION or frame_type != PROTO_TYPE_IMU
            or not options & PROTO_OPTION_TLV_EXTENSIONS
            or PROTO_HEAD_LEN + payload_len + PROTO_CRC_LEN != len(data)
            or crc16_modbus(data[:-2]) != struct.unpack_from("<H", data, len(data) - 2)[0]):
        return None
    fields = unpack_tlvs(data[PROTO_HEAD_LEN:-PROTO_CRC_LEN])
    sample = next((value for kind, value in (fields or []) if kind == TLV_IMU_G354_SAMPLE), None)
    if sample is not None and len(sample) == 26:
        sample_seq, ptp_time_ns, gx, gy, gz, ax, ay, az, status, ptp_locked = struct.unpack("<IQ3h3hBB", sample)
        gyro = (gx, gy, gz)
        accel = (ax, ay, az)
        return {
            "kind": "sample",
            "seq": sample_seq,
            "ptp_time_ns": ptp_time_ns,
            "ptp_locked": bool(ptp_locked),
            "status": status,
            "timestamp_source": (
                "PTP PPS + G354 counter" if status & 0x04 else
                "DRDY hardware capture" if status & 0x02 else
                "packet processing fallback"
            ),
            "gyro_raw": gyro,
            "accel_raw": accel,
            "gyro_dps": [round(value / 62.5, 5) for value in gyro],
            "accel_mg": [round(value / 5.0, 3) for value in accel],
        }

    raw = next((value for kind, value in (fields or []) if kind == TLV_IMU_UART_RAW), None)
    if raw is None or len(raw) < 20:
        return None
    chunk_seq, rx_total, rx_dropped, uart_errors, data_len, diag_version = struct.unpack_from("<IIIIHH", raw)
    meta_len = 20
    diagnostics = {}
    if diag_version >= 1:
        meta_len = 56
        if len(raw) < meta_len:
            return None
        (init_status, rx_arm_failures, irq_count, irq_last_sr,
         usart_sr, usart_cr1, usart_brr, hal_error_code,
         hal_rx_state, hal_g_state, pa10_level, _reserved) = struct.unpack_from("<8I4B", raw, 20)
        diagnostics = {
            "diag_version": diag_version,
            "init_status": init_status,
            "rx_arm_failures": rx_arm_failures,
            "irq_count": irq_count,
            "irq_last_sr": irq_last_sr,
            "usart_sr": usart_sr,
            "usart_cr1": usart_cr1,
            "usart_brr": usart_brr,
            "hal_error_code": hal_error_code,
            "hal_rx_state": hal_rx_state,
            "hal_g_state": hal_g_state,
            "pa10_level": pa10_level,
        }
    if len(raw) != meta_len + data_len:
        return None
    raw_bytes = list(raw[meta_len:])
    return {
        "kind": "raw",
        "seq": chunk_seq,
        "rx_total": rx_total,
        "rx_dropped": rx_dropped,
        "uart_errors": uart_errors,
        "chunk_len": data_len,
        "raw_bytes": raw_bytes,
        "chunk_hex": " ".join(f"{value:02X}" for value in raw_bytes),
        **diagnostics,
    }


class MotorController:
    def __init__(self) -> None:
        self.lock = threading.RLock()
        self.config_lock = threading.Lock()
        self.start_lock = threading.Lock()
        self.stop_event = threading.Event()
        self.thread: threading.Thread | None = None
        self.sock: socket.socket | None = None
        self.imu_sock: socket.socket | None = None
        self.mcu_ip = "192.168.101.188"
        self.bind_ip = "192.168.101.102"
        self.host_port = 55151
        self.mcu_port = 55152
        self.config_port = 55154
        self.imu_port = IMU_UDP_PORT
        self.interval = 0.02
        self.vx = 0
        self.vy = 0
        self.wz = 0
        self.action_queue: deque[QueuedAction] = deque()
        self.seq = 0
        self.control_send_times: list[tuple[int, float] | None] = [None] * CONTROL_SEND_HISTORY_SIZE
        self.command_reply_revision = 0
        self.motion_command_id = secrets.randbelow(65536)
        self.chassis_active = False
        self.action_active = False
        self.active_m0603_motors: set[int] = set()
        self.active_m0601_motors: set[int] = set()
        self.active_ax12_wheels: set[int] = set()
        self.other_action_active = False
        self.motion_active = False
        self.motion_browser_tick = 0.0
        self.motion_owner = ""
        self.motion_link_started_at: float | None = None
        self.motion_link_acknowledged = False
        self.released_pages: set[str] = set()
        self.released_pages_order: deque[str] = deque()
        self.xiaomi_command_id = secrets.randbelow(65536)
        self.xiaomi_pending: tuple[int, ...] | None = None
        self.xiaomi_pending_until = 0.0
        self.xiaomi_active = False
        self.xiaomi_browser_tick = 0.0
        self.xiaomi_owner = ""
        self.xiaomi_delivery = "尚未提交"
        self.xiaomi_only = False
        self.xiaomi_node = 1
        self.xiaomi_history: deque[dict[str, Any]] = deque(maxlen=1200)
        self.started_at = time.monotonic()
        self.tx_total = 0
        self.rx_valid = 0
        self.rx_invalid = 0
        self.last_rx_time = 0.0
        self.feedback: dict[str, Any] | None = None
        self.imu: dict[str, Any] | None = None
        self.imu_raw_recent: deque[int] = deque(maxlen=256)
        self.imu_rx_valid = 0
        self.imu_rx_invalid = 0
        self.last_imu_rx_time = 0.0
        self.config: dict[str, Any] | None = None
        self.firmware_thread: threading.Thread | None = None
        self.firmware = {
            "running": False,
            "stage": "idle",
            "progress": 0,
            "message": "尚未开始升级",
            "filename": "",
            "size": 0,
            "crc32": "",
        }
        self.logs: list[str] = []
        self.running = False
        self.mode = MODE_IDLE
        self.log("网页版工具已启动。")

    def log(self, text: str) -> None:
        line = f"[{time.strftime('%H:%M:%S')}] {text}"
        with self.lock:
            self.logs.append(line)
            self.logs = self.logs[-160:]

    def state(self) -> dict[str, Any]:
        with self.lock:
            age = time.monotonic() - self.last_rx_time if self.last_rx_time else None
            return {
                "running": self.running,
                "controller_mode": self.mode,
                "action_queue_depth": len(self.action_queue),
                "motion_active": self.motion_active,
                "motion_command_id": self.motion_command_id,
                "xiaomi_active": self.xiaomi_active,
                "xiaomi_command_id": self.xiaomi_command_id,
                "xiaomi_pending": self.xiaomi_pending is not None,
                "xiaomi_only": self.xiaomi_only,
                "xiaomi_delivery": self.xiaomi_delivery,
                "xiaomi_history": list(self.xiaomi_history)[-XIAOMI_PLOT_HISTORY_LIMIT:],
                "mcu_ip": self.mcu_ip,
                "bind_ip": self.bind_ip,
                "host_port": self.host_port,
                "mcu_port": self.mcu_port,
                "config_port": self.config_port,
                "imu_port": self.imu_port,
                "interval_ms": int(self.interval * 1000),
                "velocity": {"vx": self.vx, "vy": self.vy, "wz": self.wz},
                "tx_total": self.tx_total,
                "rx_valid": self.rx_valid,
                "rx_invalid": self.rx_invalid,
                "rx_age": age,
                "feedback_fresh": age is not None and age <= BOARD_FEEDBACK_TIMEOUT_S,
                "feedback": self.feedback,
                "imu": self.imu,
                "imu_rx_valid": self.imu_rx_valid,
                "imu_rx_invalid": self.imu_rx_invalid,
                "imu_rx_age": time.monotonic() - self.last_imu_rx_time if self.last_imu_rx_time else None,
                "config": self.config,
                "firmware": dict(self.firmware),
                "logs": list(self.logs),
            }

    def xiaomi_full_history(self) -> list[dict[str, Any]]:
        with self.lock:
            return list(self.xiaomi_history)

    def _set_firmware_state(self, **values: Any) -> None:
        with self.lock:
            self.firmware.update(values)

    def start_firmware_update(self, image: bytes, filename: str) -> None:
        profile = fwup.validate_image(image)
        image_crc = zlib.crc32(image) & 0xFFFFFFFF
        with self.config_lock:
            with self.lock:
                if self.mode == MODE_UPDATING or (self.firmware_thread and self.firmware_thread.is_alive()):
                    raise RuntimeError("已有一个固件升级正在进行")
                self.mode = MODE_UPDATING
                self.firmware.update(
                    running=True, stage="queued", progress=0,
                    message="正在准备网络升级", filename=filename,
                    size=len(image), crc32=f"0x{image_crc:08X}",
                )
                worker = threading.Thread(
                    target=self._firmware_update_worker,
                    args=(bytes(image), image_crc, profile), daemon=True,
                )
                self.firmware_thread = worker
        try:
            worker.start()
        except Exception:
            with self.lock:
                self.mode = MODE_ERROR
                self.firmware.update(running=False, stage="error", message="固件升级线程启动失败")
            raise

    def _firmware_update_worker(self, image: bytes, image_crc: int,
                                profile: dict[str, int | str]) -> None:
        def on_progress(*, stage: str | None = None, progress: int | None = None,
                        message: str | None = None) -> None:
            updates: dict[str, Any] = {}
            if stage is not None:
                updates["stage"] = stage
            if progress is not None:
                updates["progress"] = progress
            if message is not None:
                updates["message"] = message
            if updates:
                self._set_firmware_state(**updates)

        try:
            with self.lock:
                bind_ip = self.bind_ip
                mcu_ip = self.mcu_ip
                config_port = self.config_port

            self._set_firmware_state(stage="prepare", progress=1, message="正在停止电机并请求进入Bootloader")
            self.emergency_stop()
            if self.running:
                time.sleep(0.15)
            if not self.stop():
                raise RuntimeError("控制线程未能停止，已取消固件升级")
            fwup.perform_update(
                image,
                image_crc,
                profile,
                mcu_ip=mcu_ip,
                bind_ip=bind_ip,
                config_port=config_port,
                bind_fn=bind_socket_to_interface_for_ip,
                on_progress=on_progress,
            )
            self.log(f"网络固件升级成功：{len(image)} bytes，CRC32=0x{image_crc:08X}")
        except Exception as exc:
            self._set_firmware_state(stage="error", message=str(exc))
            self.log(f"网络固件升级失败：{exc}")
        finally:
            with self.lock:
                self.firmware["running"] = False
                self.mode = MODE_IDLE if self.firmware.get("stage") == "done" else MODE_ERROR

    def start(self, settings: dict[str, Any]) -> None:
        with self.start_lock:
            self._start_control(settings)

    def _start_control(self, settings: dict[str, Any]) -> None:
        mcu_ip = require_ipv4(settings.get("mcu_ip", self.mcu_ip), "单片机 IP")
        bind_ip = require_ipv4(settings.get("bind_ip", self.bind_ip), "本机绑定 IP", allow_unspecified=True)
        host_port = require_int(settings.get("host_port", self.host_port), "本机端口", 1, 65535)
        mcu_port = require_int(settings.get("mcu_port", self.mcu_port), "命令端口", 1, 65535)
        config_port = require_int(settings.get("config_port", self.config_port), "配置端口", 1, 65535)
        imu_port = require_int(settings.get("imu_port", self.imu_port), "IMU 端口", 1, 65535)
        interval_ms = require_int(settings.get("interval_ms", 20), "发送周期", 1, 1000)
        with self.lock:
            if self.mode == MODE_UPDATING:
                raise RuntimeError("固件升级期间不能启动控制连接")
        if not self.stop():
            raise RuntimeError("旧控制线程尚未退出，请稍后重试")
        stop_event = threading.Event()
        with self.lock:
            if self.mode == MODE_UPDATING:
                raise RuntimeError("固件升级期间不能启动控制连接")
            self.mcu_ip = mcu_ip
            self.bind_ip = bind_ip
            self.host_port = host_port
            self.mcu_port = mcu_port
            self.config_port = config_port
            self.imu_port = imu_port
            self.interval = interval_ms / 1000.0
            self.feedback = self.imu = self.config = None
            self.last_rx_time = self.last_imu_rx_time = 0.0
            self.control_send_times = [None] * CONTROL_SEND_HISTORY_SIZE
            self.imu_raw_recent.clear()
            self.xiaomi_history.clear()
            self.xiaomi_delivery = "尚未提交"
            self.started_at = time.monotonic()
            self.stop_event = stop_event
            self.mode = MODE_STARTING
            worker = threading.Thread(target=self._loop, args=(stop_event,), daemon=True)
            self.thread = worker
        try:
            worker.start()
        except Exception:
            with self.lock:
                if self.thread is worker:
                    self.thread = None
                self.mode = MODE_ERROR
            raise

    def stop(self) -> bool:
        with self.lock:
            stop_event = self.stop_event
            worker = self.thread
            sock = self.sock
            imu_sock = self.imu_sock
            stop_event.set()
        if sock:
            try:
                sock.close()
            except OSError:
                pass
        if imu_sock:
            try:
                imu_sock.close()
            except OSError:
                pass
        if worker and worker is not threading.current_thread() and worker.is_alive():
            worker.join(timeout=1.0)
        alive = bool(worker and worker.is_alive())
        with self.lock:
            self.running = False
            self._clear_motion_state_locked()
            self.xiaomi_only = False
            if self.sock is sock:
                self.sock = None
            if self.imu_sock is imu_sock:
                self.imu_sock = None
            if self.thread is worker and not alive:
                self.thread = None
            if self.mode in {MODE_STARTING, MODE_RUNNING}:
                self.mode = MODE_IDLE
        return not alive

    def _require_control_available(self) -> None:
        if self.mode == MODE_UPDATING:
            raise RuntimeError("固件升级期间禁止发送控制指令")
        if self.mode not in {MODE_STARTING, MODE_RUNNING}:
            raise RuntimeError("请先建立 UDP 控制连接")

    def _command_reply_locked(self, command_id: int, active_key: str, active: bool) -> dict[str, Any]:
        self.command_reply_revision += 1
        return {
            "ok": True,
            "command_id": command_id,
            "command_revision": self.command_reply_revision,
            active_key: active,
        }

    def _board_motion_timeout_locked(self) -> float:
        configured_ms = (self.config or {}).get("cmd_timeout_ms")
        if configured_ms:
            return min(BOARD_MOTION_FEEDBACK_TIMEOUT_S, configured_ms / 1000)
        return BOARD_MOTION_FEEDBACK_TIMEOUT_S

    def _board_feedback_fresh_locked(self, now: float) -> bool:
        return bool(self.last_rx_time and now - self.last_rx_time <= self._board_motion_timeout_locked())

    def _board_command_echo_fresh_locked(self, now: float) -> bool:
        if not (self.motion_active or self.xiaomi_active):
            self.motion_link_started_at = None
            return True
        if self.motion_link_started_at is None:
            self.motion_link_started_at = now
            self.motion_link_acknowledged = False
            return True
        feedback = self.feedback or {}
        echoed_seq = feedback.get("seq")
        if echoed_seq is None:
            return True
        # Telemetry can continue even if commands stop reaching the board.
        # Measure acknowledgement age from the original send, not receipt.
        sent = self.control_send_times[echoed_seq % CONTROL_SEND_HISTORY_SIZE]
        remaining_ms = feedback.get("source_lease_remaining_ms")
        lease_live = remaining_ms is None or now - self.last_rx_time < remaining_ms / 1000
        timeout = self._board_motion_timeout_locked()
        if (sent is not None and sent[0] == echoed_seq and
                self.motion_link_started_at <= sent[1] <= self.last_rx_time and lease_live):
            self.motion_link_acknowledged = True
            return now - sent[1] < timeout
        return not self.motion_link_acknowledged and now - self.motion_link_started_at < timeout

    def _require_fresh_board_feedback_locked(self) -> None:
        if not self._board_feedback_fresh_locked(time.monotonic()):
            raise RuntimeError("请等待控制板的新鲜反馈后再发送运动指令")

    def _revoke_motion_on_board_loss_locked(self) -> None:
        if self.motion_active or self.xiaomi_active:
            self._enqueue_emergency_locked(ACTION_EMERGENCY_STOP)
            self.log("控制板通信中断或重启：已清除运动目标，请核对连接并重新下达指令。")

    def set_velocity(self, vx: Any, vy: Any, wz: Any, owner: str = "") -> int:
        vx_value = require_int(vx, "vx", -32768, 32767)
        vy_value = require_int(vy, "vy", -32768, 32767)
        wz_value = require_int(wz, "wz", -32768, 32767)
        with self.lock:
            self._require_control_available()
            self._require_motion_owner_locked(owner)
            if (vx_value, vy_value, wz_value) != (0, 0, 0):
                self._require_fresh_board_feedback_locked()
            self.vx, self.vy, self.wz = vx_value, vy_value, wz_value
            if (vx_value, vy_value, wz_value) != (0, 0, 0):
                self.chassis_active = True
                self._claim_motion_lease_locked(owner)
            else:
                self.xiaomi_only = False
                self.chassis_active = False
                self._sync_motion_lease_locked()
            command_id = self.motion_command_id
        self.log(f"速度设置: vx={self.vx}, vy={self.vy}, wz={self.wz}")
        return command_id

    def _clear_motion_state_locked(self) -> None:
        self.vx = self.vy = self.wz = 0
        self.chassis_active = False
        self.action_active = False
        self.active_m0603_motors.clear()
        self.active_m0601_motors.clear()
        self.active_ax12_wheels.clear()
        self.other_action_active = False
        self.motion_active = False
        self.motion_owner = ""
        self.motion_link_started_at = None
        self.xiaomi_active = False
        self.xiaomi_owner = ""
        self.xiaomi_pending = None
        self.action_queue.clear()

    def _claim_motion_lease_locked(self, owner: str) -> None:
        self.xiaomi_only = False
        self.motion_command_id = (self.motion_command_id + 1) & 0xFFFF
        self.motion_browser_tick = time.monotonic()
        self.motion_owner = owner
        self._sync_motion_lease_locked()

    def _require_motion_owner_locked(self, owner: str) -> None:
        self._require_page_active_locked(owner)
        if ((self.motion_active and self.motion_owner != owner) or
                (self.xiaomi_active and self.xiaomi_owner != owner)):
            raise RuntimeError("另一页面正在控制运动，请先停止其运动")

    def _require_page_active_locked(self, owner: str) -> None:
        if owner and owner in self.released_pages:
            raise RuntimeError("页面控制会话已结束，请返回可见页面后重新下达指令")

    def _require_emergency_reset_locked(self) -> None:
        self._require_control_available()
        if not self.running:
            raise RuntimeError("请先开始连接，再复位急停锁存")
        if self.action_queue and self.action_queue[0].slot.type_id == ACTION_EMERGENCY_STOP:
            raise RuntimeError("急停帧尚未发送完成，请稍后再复位")

    def _sync_motion_lease_locked(self) -> None:
        self.motion_active = self.chassis_active or self.action_active
        if not self.motion_active:
            self.motion_owner = ""

    def _refresh_action_active_locked(self) -> None:
        self.action_active = bool(
            self.active_m0603_motors
            or self.active_m0601_motors
            or self.active_ax12_wheels
            or self.other_action_active
            or any(slot_activates_motion(item.slot) for item in self.action_queue)
        )
        self._sync_motion_lease_locked()

    def _enqueue_emergency_locked(self, type_id: int, repeat: int = 3, clear_xiaomi_only: bool = False) -> None:
        self._clear_motion_state_locked()
        if clear_xiaomi_only:
            self.xiaomi_only = False
        if type_id != ACTION_EMERGENCY_STOP or self.running or self.mode in {MODE_STARTING, MODE_RUNNING}:
            self.action_queue.appendleft(QueuedAction(ActionSlot(type_id, 0, 0, 0, 0), repeat))

    def _queue_m0603_stop_locked(self, slot: ActionSlot, repeat: int) -> None:
        motor = slot.motor or M0603_DEFAULT_ID
        if motor not in M0603_MOTOR_IDS:
            raise ValueError("M0603A 电机 ID 必须为 0 或 1～8")
        self.active_m0603_motors.discard(motor)
        self.action_queue = deque(
            item for item in self.action_queue
            if not (40 <= item.slot.type_id < 50 and (item.slot.motor or M0603_DEFAULT_ID) == motor)
        )
        priority = 1 if self.action_queue and self.action_queue[0].slot.type_id in {
            ACTION_EMERGENCY_STOP, ACTION_EMERGENCY_RESET,
        } else 0
        self.action_queue.insert(priority, QueuedAction(slot, repeat))
        self._refresh_action_active_locked()

    def _queue_m0601_stop_locked(self, slot: ActionSlot, repeat: int) -> None:
        motor = slot.motor
        if motor != 0 and motor not in M0601_MOTOR_IDS:
            raise ValueError("M0601C 电机 ID 必须为 0（全部）或 1～8")
        if motor == 0:
            self.active_m0601_motors.clear()
            self.action_queue = deque(
                item for item in self.action_queue
                if item.slot.type_id != ACTION_M0601_SPEED
            )
        else:
            self.active_m0601_motors.discard(motor)
            self.action_queue = deque(
                item for item in self.action_queue
                if not (item.slot.type_id == ACTION_M0601_SPEED and item.slot.motor == motor)
            )
        priority = 1 if self.action_queue and self.action_queue[0].slot.type_id in {
            ACTION_EMERGENCY_STOP, ACTION_EMERGENCY_RESET,
        } else 0
        self.action_queue.insert(priority, QueuedAction(slot, repeat))
        self._refresh_action_active_locked()

    def queue_action(self, slot: ActionSlot, repeat: int = 2, owner: str = "") -> int:
        repeat = require_int(repeat, "重复帧数", 1, ACTION_REPEAT_MAX)
        with self.lock:
            if slot.type_id in {ACTION_EMERGENCY_STOP, ACTION_EMERGENCY_RESET}:
                if slot.type_id == ACTION_EMERGENCY_RESET:
                    self._require_emergency_reset_locked()
                else:
                    self._clear_motion_state_locked()
                    self._require_control_available()
                self._enqueue_emergency_locked(slot.type_id, repeat, clear_xiaomi_only=True)
                command_id = self.motion_command_id
                log_slot = ActionSlot(slot.type_id, 0, 0, 0, 0)
            elif slot.type_id == ACTION_M0603_SPEED and slot.p1 == 0:
                self._require_control_available()
                self._require_page_active_locked(owner)
                self._queue_m0603_stop_locked(slot, repeat)
                command_id = self.motion_command_id
                log_slot = slot
            elif slot.type_id == ACTION_M0601_SPEED and slot.p1 == 0:
                self._require_control_available()
                self._require_page_active_locked(owner)
                self._queue_m0601_stop_locked(slot, repeat)
                command_id = self.motion_command_id
                log_slot = slot
            else:
                self._require_control_available()
                self._require_motion_owner_locked(owner)
                if 13 <= slot.type_id <= 17 and slot.motor not in AK60_MOTOR_IDS:
                    raise ValueError("AK60 电机 CAN ID 必须为 1～8")
                if slot.type_id == ACTION_M0601_SPEED and slot.motor not in M0601_MOTOR_IDS:
                    raise ValueError("M0601C 电机 ID 必须为 1～8")
                if slot.type_id == ACTION_M0601_SET_ACC and slot.motor != 0 and slot.motor not in M0601_MOTOR_IDS:
                    raise ValueError("M0601C 电机 ID 必须为 0（全部）或 1～8")
                if slot.type_id != 0:
                    self._require_fresh_board_feedback_locked()
                if len(self.action_queue) >= ACTION_QUEUE_LIMIT:
                    raise RuntimeError("动作队列已满，请等待当前指令发送完成")
                self.xiaomi_only = False
                self.action_queue.append(QueuedAction(slot, repeat))
                activates = slot_activates_motion(slot)
                if slot.type_id == ACTION_M0603_SPEED:
                    motor = slot.motor or M0603_DEFAULT_ID
                    if motor not in M0603_MOTOR_IDS:
                        self.action_queue.pop()
                        raise ValueError("M0603A 电机 ID 必须为 0 或 1～8")
                    self.active_m0603_motors.add(motor)
                elif slot.type_id == ACTION_M0601_SPEED:
                    self.active_m0601_motors.add(slot.motor)
                elif slot.type_id == 25:
                    if slot.p1 == 0:
                        self.active_ax12_wheels.discard(slot.motor)
                    else:
                        self.active_ax12_wheels.add(slot.motor)
                elif slot.type_id == 24:
                    self.active_ax12_wheels.discard(slot.motor)
                elif activates:
                    self.other_action_active = True
                self._refresh_action_active_locked()
                if activates:
                    self._claim_motion_lease_locked(owner)
                command_id = self.motion_command_id
                log_slot = slot
        self.log(f"动作槽排队发送 {repeat} 帧: {log_slot.text()}")
        return command_id

    def motion_keepalive(self, command_id: Any, owner: str = "") -> None:
        value = require_int(command_id, "控制命令编号", 0, 65535)
        with self.lock:
            self._require_control_available()
            if self.motion_active and value == self.motion_command_id and owner == self.motion_owner:
                self.motion_browser_tick = time.monotonic()

    def _check_motion_lease(self, now: float) -> None:
        expired = False
        with self.lock:
            if self.motion_active and now - self.motion_browser_tick > MOTION_BROWSER_LEASE_S:
                self._enqueue_emergency_locked(ACTION_EMERGENCY_STOP, 3)
                expired = True
        if expired:
            self.log("网页控制保活超时：底盘归零并发送急停 60。")

    def _next_action_slots(self) -> list[ActionSlot]:
        """Return the next queued action while preserving command order."""
        with self.lock:
            if not self.action_queue:
                return []
            action = self.action_queue[0]
            action.remaining -= 1
            if action.remaining <= 0:
                self.action_queue.popleft()
                self._refresh_action_active_locked()
            return [action.slot]

    def emergency_stop(self) -> None:
        with self.lock:
            self._enqueue_emergency_locked(ACTION_EMERGENCY_STOP, 3)
        self.log("全局急停: 已发送动作 60，底盘归零、M0603 停止并取消 MCU 排队动作。")

    def emergency_reset(self) -> None:
        with self.lock:
            self._require_emergency_reset_locked()
            self._enqueue_emergency_locked(ACTION_EMERGENCY_RESET, 3)
        self.log("急停复位: 动作 61 已排队，等待控制板确认；控制目标保持为零。")

    def release_page(self, owner: str) -> None:
        with self.lock:
            if owner and owner not in self.released_pages:
                # Keep bounded revoked IDs so a delayed request cannot reopen a hidden page.
                if len(self.released_pages_order) >= RELEASED_PAGES_LIMIT:
                    oldest = self.released_pages_order.popleft()
                    self.released_pages.discard(oldest)
                self.released_pages_order.append(owner)
                self.released_pages.add(owner)
            if owner and ((self.motion_active and self.motion_owner == owner) or
                          (self.xiaomi_active and self.xiaomi_owner == owner)):
                self._enqueue_emergency_locked(ACTION_EMERGENCY_STOP)

    def xiaomi_submit(self, data: dict[str, Any], owner: str = "") -> int:
        operations = {"configure": XI_CONFIG, "speed": XI_SPEED, "trajectory": XI_TRAJECTORY,
                      "relative": XI_RELATIVE, "stop": XI_STOP, "zero": XI_ZERO, "legacy": XI_DISABLE,
                      "limits_read": XI_LIMITS_READ, "limits_write": XI_LIMITS_WRITE}
        op_name = str(data.get("op", ""))
        if op_name not in operations:
            raise ValueError("未知的小米 VESC 操作")
        op = operations[op_name]
        node = require_int(data.get("node", self.xiaomi_node), "小米 VESC 节点 ID", 1, 127)
        target = vmax = accel = gear = pairs = timeout = 0
        if op == XI_LIMITS_WRITE:
            target = xiaomi_fixed(data.get("current_limit"), "电机电流上限 A", .01, 40)
            vmax = xiaomi_fixed(data.get("speed_limit"), "输出轴速度上限 rad/s", .001, 8)
        if op == XI_CONFIG:
            if data.get("confirmed") is not True:
                raise ValueError("请先确认电机已停止并核对电机超时参数")
            # The matching F407 firmware uses the paired motor's fixed 21/9 geometry.
            # Config packets keep both reserved geometry fields at zero.
            pairs = gear = 0
            timeout = require_int(data.get("motor_timeout_ms"), "电机超时 ms", 30, 5000)
        elif op == XI_SPEED:
            target = xiaomi_fixed(data.get("speed"), "输出轴速度 rad/s", -8, 8)
        elif op in {XI_TRAJECTORY, XI_RELATIVE}:
            target = xiaomi_fixed(data.get("position"), "输出轴角度 rad", -1000, 1000)
            vmax = xiaomi_fixed(data.get("max_speed"), "最大速度 rad/s", .001, 8)
            accel = xiaomi_fixed(data.get("accel"), "加减速度 rad/s²", .001, 30)
        with self.lock:
            self._require_control_available()
            fb = (self.feedback or {}).get("xiaomi_vesc")
            if op == XI_STOP:
                self._require_page_active_locked(owner)
            else:
                self._require_motion_owner_locked(owner)
                self._require_fresh_board_feedback_locked()
                if not fb:
                    raise RuntimeError("当前反馈未提供小米 VESC 能力，请升级主控固件")
                if op != XI_CONFIG and (fb["state"] == 0 or fb["node"] != node):
                    raise RuntimeError("请先选择并配置当前小米 VESC 节点")
                if op == XI_CONFIG and fb["state"] in {2, 3, 4}:
                    raise RuntimeError("请先停止电机，等待停止完成后再切换配置")
                if op in {XI_LIMITS_READ, XI_LIMITS_WRITE} and fb["state"] in {2, 3, 4}:
                    raise RuntimeError("请先停止小米 VESC，等待停止完成后读写限值")
                if op in {XI_SPEED, XI_TRAJECTORY, XI_RELATIVE, XI_ZERO}:
                    if fb["valid_flags"] & 11 != 11 or fb["fault"] or fb["state"] == 4:
                        raise RuntimeError("请等待新鲜的速度、位置和故障反馈；坐标失效时停止后重新配置")
            self.xiaomi_command_id = (self.xiaomi_command_id + 1) & 0xFFFF
            self.xiaomi_node = node
            self.xiaomi_pending = (node, op, self.xiaomi_command_id, target, vmax, accel, gear, pairs, timeout)
            self.xiaomi_delivery = "等待 MCU 接收"
            self.xiaomi_pending_until = time.monotonic() + 1.0
            self.xiaomi_active = op in {XI_SPEED, XI_TRAJECTORY, XI_RELATIVE}
            self.xiaomi_browser_tick = time.monotonic()
            self.xiaomi_owner = owner if self.xiaomi_active else ""
            self.xiaomi_only = True
            command_id = self.xiaomi_command_id
        self.log(f"小米 VESC {op_name}，节点 {node}，命令 {command_id}；等待 MCU 接收反馈")
        return command_id

    def xiaomi_keepalive(self, command_id: Any, owner: str = "") -> None:
        value = require_int(command_id, "小米命令编号", 0, 65535)
        with self.lock:
            self._require_control_available()
            if self.xiaomi_active and value == self.xiaomi_command_id and owner == self.xiaomi_owner:
                self.xiaomi_browser_tick = time.monotonic()

    def _xiaomi_next(self, now: float) -> tuple[int, ...] | None:
        """Called by the sole UDP sender. Browser closure never renews movement forever."""
        with self.lock:
            if self.xiaomi_active and now - self.xiaomi_browser_tick > XI_BROWSER_LEASE_S:
                self.xiaomi_active = False
                self.xiaomi_owner = ""
                self.xiaomi_command_id = (self.xiaomi_command_id + 1) & 0xFFFF
                self.xiaomi_pending = (self.xiaomi_node, XI_STOP, self.xiaomi_command_id, 0, 0, 0, 0, 0, 0)
                self.xiaomi_pending_until = now + 1.0
            if self.xiaomi_pending and now > self.xiaomi_pending_until:
                timed_out_op = self.xiaomi_pending[1]
                self.xiaomi_active = False
                if timed_out_op in {XI_SPEED, XI_TRAJECTORY, XI_RELATIVE}:
                    self.xiaomi_delivery = "未收到 MCU 接收确认；已触发停止"
                    self.xiaomi_command_id = (self.xiaomi_command_id + 1) & 0xFFFF
                    self.xiaomi_pending = (self.xiaomi_node, XI_STOP, self.xiaomi_command_id, 0, 0, 0, 0, 0, 0)
                    self.xiaomi_pending_until = now + 1.0
                else:
                    self.xiaomi_delivery = "未收到 MCU 接收确认；已停止续租"
                    self.xiaomi_pending = None
            if self.xiaomi_pending:
                return self.xiaomi_pending
            if self.xiaomi_active:
                return (self.xiaomi_node, XI_ALIVE, self.xiaomi_command_id, 0, 0, 0, 0, 0, 0)
            return None

    def _xiaomi_feedback(self, fb: dict[str, Any], now: float) -> None:
        """Caller holds self.lock. Keep transport acknowledgements distinct from completion."""
        xi = fb.get("xiaomi_vesc")
        if not xi:
            return
        self.xiaomi_history.append({"t": now - self.started_at, **xi})
        if self.xiaomi_pending and xi["command_id"] == self.xiaomi_pending[2]:
            self.xiaomi_pending = None
            self.xiaomi_delivery = "MCU 已接收（不代表电机已到位）"
        if self.xiaomi_active and xi["command_id"] == self.xiaomi_command_id and (xi["state"] in {0, 4, 5} or xi["fault"] or xi["error"]):
            self.xiaomi_active = False
            self.xiaomi_pending = None

    def config_exchange(self, frame_type: int, payload: bytes = b"") -> dict[str, Any]:
        seq = int(time.monotonic() * 1000) & 0xFFFF
        frame = build_config_frame(frame_type, seq, payload)
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            with self.lock:
                bind_ip = self.bind_ip
                mcu_ip = self.mcu_ip
                config_port = self.config_port
            if bind_ip and bind_ip != "0.0.0.0":
                bind_socket_to_interface_for_ip(sock, bind_ip)
                sock.bind((bind_ip, 0))
            sock.settimeout(1.2)
            sock.sendto(frame, (mcu_ip, config_port))
            deadline = time.monotonic() + 1.2
            while time.monotonic() < deadline:
                data, addr = sock.recvfrom(2048)
                if addr[0] != mcu_ip or addr[1] != config_port:
                    continue
                resp = decode_config_response(data)
                if resp and int(resp["seq"]) == seq:
                    with self.lock:
                        self.config = resp
                    self.log(f"配置响应: status={resp['status_text']} loop=0x{resp['loop_enable_mask']:08x}")
                    return resp
        finally:
            sock.close()
        raise TimeoutError("配置端口没有响应")

    def config_op(self, op: str) -> dict[str, Any]:
        with self.config_lock:
            with self.lock:
                if self.mode == MODE_UPDATING:
                    raise RuntimeError("固件升级期间不能修改配置")
            if op == "get":
                return self.config_exchange(PROTO_TYPE_CFG_GET_REQ)
            if op == "all":
                return self.config_exchange(
                    PROTO_TYPE_CFG_SET_REQ,
                    build_config_write_payload(ALL_LOOP_MASK, ROBOT_CONFIG_FIELD_LOOP_ENABLE_MASK),
                )
            if op == "default":
                return self.config_exchange(PROTO_TYPE_CFG_LOAD_REQ, build_config_write_payload())
            if op == "save":
                with self.start_lock:
                    if not self.stop():
                        raise RuntimeError("控制线程未能停止，已取消保存")
                    return self.config_exchange(PROTO_TYPE_CFG_SAVE_REQ, build_config_write_payload())
            if op == "disable_action":
                current = self.config_exchange(PROTO_TYPE_CFG_GET_REQ)
                mask = int(current["loop_enable_mask"]) & ~LOOP_BITS["action"]
                return self.config_exchange(
                    PROTO_TYPE_CFG_SET_REQ,
                    build_config_write_payload(mask, ROBOT_CONFIG_FIELD_LOOP_ENABLE_MASK),
                )
        raise ValueError(f"未知配置操作: {op}")

    def _send_control_tick_locked(self, sock: socket.socket, now: float, target: tuple[str, int]) -> None:
        stamp = int((now - self.started_at) * 1_000_000)
        if not self._board_feedback_fresh_locked(now) or not self._board_command_echo_fresh_locked(now):
            self._revoke_motion_on_board_loss_locked()
        slots = [self.action_queue[0].slot] if self.action_queue else []
        stopping = bool(slots) and slots[0].type_id in {ACTION_EMERGENCY_STOP, ACTION_EMERGENCY_RESET}
        if not self.xiaomi_only or slots:
            vx, vy, wz = (0, 0, 0) if stopping or self.xiaomi_only else (self.vx, self.vy, self.wz)
            sock.sendto(build_command_frame(self.seq, stamp, vx, vy, wz, slots), target)
            if slots:
                self._next_action_slots()
            self._note_control_sent_locked(now)
        if not stopping:
            xi = self._xiaomi_next(now)
            if xi is not None:
                sock.sendto(build_xiaomi_frame(self.seq, xi), target)
                self._note_control_sent_locked(now)

    def _note_control_sent_locked(self, now: float) -> None:
        self.control_send_times[self.seq % CONTROL_SEND_HISTORY_SIZE] = (self.seq, now)
        self.seq = (self.seq + 1) & 0xFFFF
        self.tx_total += 1

    def _accept_feedback_locked(self, feedback: dict[str, Any], now: float) -> None:
        previous = self.feedback or {}
        uptime = feedback.get("uptime_ms")
        last_uptime = previous.get("uptime_ms")
        # Keep the normal uint32 uptime wrap when the forward delta fits two feedback windows.
        rebooted = uptime is not None and last_uptime is not None and uptime < last_uptime and (
            (uptime - last_uptime) & 0xFFFFFFFF
        ) > 2000 * BOARD_FEEDBACK_TIMEOUT_S
        changed_boot = bool(previous) and any(
            previous.get(field) != feedback.get(field) for field in ("firmware_board_id", "reset_reason")
        )
        if rebooted or changed_boot or not self._board_feedback_fresh_locked(now):
            self._revoke_motion_on_board_loss_locked()
        self._xiaomi_feedback(feedback, now)
        self.feedback = feedback
        self.rx_valid += 1
        self.last_rx_time = now

    def _loop(self, stop_event: threading.Event) -> None:
        sock: socket.socket | None = None
        imu_sock: socket.socket | None = None
        try:
            sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            sock.settimeout(0.02)
            bound_interface = bind_socket_to_interface_for_ip(sock, self.bind_ip)
            sock.bind((self.bind_ip, self.host_port))
            imu_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            imu_sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            bind_socket_to_interface_for_ip(imu_sock, self.bind_ip)
            imu_sock.bind((self.bind_ip, self.imu_port))
            if stop_event.is_set():
                sock.close()
                imu_sock.close()
                return
            with self.lock:
                if self.stop_event is not stop_event or self.mode == MODE_UPDATING:
                    sock.close()
                    imu_sock.close()
                    return
                self.sock = sock
                self.imu_sock = imu_sock
                self.running = True
                self.mode = MODE_RUNNING
            interface_text = f" ({bound_interface})" if bound_interface else ""
            self.log(f"控制 UDP {self.bind_ip}:{self.host_port}{interface_text} -> {self.mcu_ip}:{self.mcu_port}；IMU 监听 {self.imu_port}")
        except OSError as exc:
            for opened_socket in (sock, imu_sock):
                if opened_socket:
                    try:
                        opened_socket.close()
                    except OSError:
                        pass
            self.log(f"UDP 打开失败: {exc}")
            with self.lock:
                if self.mode != MODE_UPDATING:
                    self.mode = MODE_ERROR
            return

        try:
            next_tx = time.monotonic()
            loop_failed = False
            while not stop_event.is_set():
                now = time.monotonic()
                if now >= next_tx:
                    try:
                        # Keep command selection, queue order and UDP submission atomic
                        # with emergency stop, reset and disconnection.
                        with self.lock:
                            if stop_event.is_set():
                                break
                            self._check_motion_lease(now)
                            mcu_ip, mcu_port = self.mcu_ip, self.mcu_port
                            interval = self.interval
                            self._send_control_tick_locked(sock, now, (mcu_ip, mcu_port))
                    except OSError as exc:
                        if not stop_event.is_set():
                            self.log(f"UDP 发送失败: {exc}")
                            loop_failed = True
                        break
                    next_tx += interval
                    if next_tx <= now:
                        next_tx = now + interval

                timeout = min(0.02, max(0.0, next_tx - time.monotonic()))
                try:
                    readable, _, _ = select.select([sock, imu_sock], [], [], timeout)
                except (OSError, ValueError):
                    loop_failed = not stop_event.is_set()
                    break
                for readable_sock in readable:
                    try:
                        data, addr = readable_sock.recvfrom(2048)
                    except OSError:
                        continue
                    if readable_sock is imu_sock:
                        if addr[0] != mcu_ip:
                            with self.lock:
                                self.imu_rx_invalid += 1
                            continue
                        try:
                            imu = decode_imu_frame(data)
                        except (ValueError, struct.error):
                            imu = None
                        with self.lock:
                            if imu:
                                if imu.get("kind") == "raw":
                                    self.imu_raw_recent.extend(imu.get("raw_bytes", []))
                                    imu["recent_hex"] = " ".join(
                                        f"{value:02X}" for value in self.imu_raw_recent
                                    )
                                self.imu = imu
                                self.imu_rx_valid += 1
                                self.last_imu_rx_time = time.monotonic()
                            else:
                                self.imu_rx_invalid += 1
                        continue
                    if addr[0] != mcu_ip or addr[1] != MCU_FEEDBACK_PORT:
                        with self.lock:
                            self.rx_invalid += 1
                        continue
                    try:
                        fb = decode_feedback_frame(data)
                    except (ValueError, struct.error):
                        fb = None
                    with self.lock:
                        if fb:
                            self._accept_feedback_locked(fb, time.monotonic())
                        else:
                            self.rx_invalid += 1
        finally:
            for opened_socket in (sock, imu_sock):
                if opened_socket:
                    try:
                        opened_socket.close()
                    except OSError:
                        pass
            with self.lock:
                if self.sock is sock:
                    self.sock = None
                if self.imu_sock is imu_sock:
                    self.imu_sock = None
                self.running = False
                if self.stop_event is stop_event and self.mode == MODE_RUNNING:
                    self.mode = MODE_ERROR if loop_failed else MODE_IDLE
            self.log("UDP 线程已停止。")


HTML = r"""<!doctype html>
<html lang="zh-CN">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>STM32 UDP 电机测试工具</title>
<style>
*{box-sizing:border-box}body{margin:0;font-family:-apple-system,BlinkMacSystemFont,"Segoe UI",Arial,sans-serif;background:#f4f6f8;color:#17202a}
header{padding:14px 18px;background:#1f2937;color:white;font-size:20px;font-weight:700;position:sticky;top:0;z-index:10;box-shadow:0 1px 3px #0003}
main{display:grid;grid-template-columns:minmax(0,1.3fr) minmax(330px,.9fr);gap:12px;padding:12px;max-width:1800px;margin:auto}
section{background:white;border:1px solid #d7dde5;border-radius:8px;padding:12px;margin-bottom:12px}
h2{font-size:16px;margin:0 0 10px}
.tabs{display:flex;gap:5px;overflow-x:auto;padding:2px 2px 10px;margin-bottom:2px;border-bottom:1px solid #d7dde5;scrollbar-width:thin}.tab{white-space:nowrap;border:0;border-radius:6px 6px 0 0;padding:9px 12px;color:#526174;background:transparent}.tab:hover{background:#edf2f7}.tab.active{background:#e8f2ff;color:#064f96;box-shadow:inset 0 -2px #1677c8}.monitor-tabs{margin:0 -12px 10px;padding:0 10px 8px}.monitor-tab{font-size:13px;padding:8px 10px}.tab-panel-title{display:flex;align-items:center;justify-content:space-between}.tab-help{font-size:12px;color:#667085;font-weight:400}
.grid{display:grid;grid-template-columns:repeat(6,minmax(90px,1fr));gap:8px;align-items:end}
label{font-size:12px;color:#4b5563;display:block;margin-bottom:3px}
input{box-sizing:border-box;width:100%;font-size:15px;padding:7px;border:1px solid #c9d1dc;border-radius:6px;background:white;color:#111}
button{font-size:15px;font-weight:650;padding:8px 10px;border:1px solid #b9c2cf;border-radius:6px;background:#fff;cursor:pointer}
button:hover{background:#edf2f7}.danger{color:#a40000;background:#fff1f1}.primary{background:#e8f2ff}
.row{display:flex;gap:8px;flex-wrap:wrap}.row button{min-width:110px}
.status{display:grid;grid-template-columns:repeat(2,minmax(0,1fr));gap:8px}.pill{padding:8px;border-radius:6px;background:#eef2f6;font-size:13px;overflow-wrap:anywhere}
.actions{display:grid;grid-template-columns:repeat(2,minmax(280px,1fr));gap:10px}.actions.focused{grid-template-columns:minmax(0,1fr)}
.action-group{border:0;border-radius:10px;background:#f5f7fa;overflow:hidden}
.motor-head{display:flex;align-items:flex-start;justify-content:space-between;gap:12px;padding:14px 16px;background:linear-gradient(135deg,#172b4d,#244c73);color:#fff}
.motor-head h3{margin:0 0 3px;font-size:17px}.motor-head p{margin:0;font-size:12px;color:#d7e6f4}.family-badge{flex:none;padding:5px 9px;border:1px solid #ffffff45;border-radius:999px;background:#ffffff18;font-size:12px;font-weight:700}
.motor-context{display:grid;grid-template-columns:minmax(180px,1.4fr) repeat(4,minmax(90px,.65fr));gap:8px;align-items:end;padding:12px 14px;background:#eaf2fb;border-bottom:1px solid #cfdeed}.motor-context-title{align-self:center}.motor-context-title strong{display:block;font-size:13px;color:#153b60}.motor-context-title span{font-size:11px;color:#58718b}.motor-context button{width:100%;min-height:36px}
.command-grid{display:grid;grid-template-columns:repeat(2,minmax(260px,1fr));gap:10px;padding:12px}.command-card{display:flex;flex-direction:column;min-width:0;padding:12px;border:1px solid #d7e0ea;border-radius:9px;background:#fff;box-shadow:0 1px 2px #102a4310}.command-card.wide{grid-column:1/-1}.command-title{display:flex;align-items:center;justify-content:space-between;gap:8px;margin-bottom:10px;padding-bottom:8px;border-bottom:1px solid #edf0f3}.command-title h4{margin:0;font-size:14px;color:#172b4d}.command-code{flex:none;padding:3px 7px;border-radius:5px;background:#edf3f9;color:#365b7d;font:700 11px ui-monospace,SFMono-Regular,Consolas,monospace}.command-fields{display:grid;grid-template-columns:repeat(3,minmax(76px,1fr));gap:8px;align-items:end}.command-fields.two{grid-template-columns:repeat(2,minmax(90px,1fr))}.command-actions{display:flex;gap:7px;flex-wrap:wrap;margin-top:auto;padding-top:10px}.command-actions button{flex:1 1 120px;min-height:38px}.command-hint{margin-top:6px;font-size:11px;line-height:1.45;color:#758295}.action-note{font-size:12px;color:#667085;margin:-2px 0 8px}
pre{white-space:pre-wrap;background:#0b1020;color:#e7edf8;border-radius:8px;padding:10px;min-height:160px;max-height:310px;overflow:auto}
.small{font-size:12px;color:#667085}.full{grid-column:1/-1}
.warning{padding:10px;margin-bottom:10px;border:1px solid #efb43b;border-radius:7px;background:#fff8e7;color:#7a4b00;font-size:13px}.firmware-progress{width:100%;height:22px;margin-top:12px}.firmware-line{margin-top:7px;font-weight:650;color:#26364a}
.program-layout{display:grid;grid-template-columns:230px minmax(0,1fr);gap:12px}.program-toolbox,.program-workspace{border:1px solid #d9e1ea;border-radius:8px;padding:10px;background:#fbfcfe}.program-toolbox button{display:block;width:100%;margin:0 0 8px;text-align:left}.program-list{display:flex;flex-direction:column;gap:8px;min-height:150px}.program-empty{padding:35px 12px;text-align:center;color:#8993a1;border:2px dashed #d7dde5;border-radius:8px}.program-block{display:grid;grid-template-columns:34px minmax(110px,1.2fr) repeat(6,minmax(58px,1fr)) auto;gap:6px;align-items:end;padding:9px;border:1px solid #cdd7e3;border-left:5px solid #1677c8;border-radius:7px;background:white}.program-block.wait{border-left-color:#d58b00}.program-block.stop{border-left-color:#b42318}.program-index{align-self:center;text-align:center;font-weight:700;color:#667085}.program-actions{display:flex;gap:4px}.program-actions button{padding:7px;min-width:32px}.program-running{background:#e8f8ef!important;border-color:#4caf79!important}.program-status{margin-left:auto;font-size:13px;color:#526174}
.side{min-width:0}.live{font-size:11px;color:#087443;background:#e8f8ef;border-radius:999px;padding:3px 7px}
@media(max-width:1000px){main{grid-template-columns:1fr}.grid{grid-template-columns:repeat(2,1fr)}.actions{grid-template-columns:1fr}.side{display:grid;grid-template-columns:1fr 1fr;gap:12px}.side section{margin:0}.side section:first-child{grid-column:1/-1}.program-layout{grid-template-columns:1fr}.program-block{grid-template-columns:30px repeat(3,1fr)}.program-actions{grid-column:2/-1}}@media(max-width:620px){header{font-size:17px}.side{display:block}.side section{margin-bottom:12px}.status{grid-template-columns:1fr}.tab{padding:9px 10px;font-size:13px}.tab-panel-title{align-items:flex-start;gap:5px;flex-direction:column}.motor-head{padding:12px}.motor-context{grid-template-columns:repeat(2,1fr)}.motor-context-title{grid-column:1/-1}.command-grid{grid-template-columns:1fr;padding:8px}.command-card.wide{grid-column:auto}.command-fields,.command-fields.two{grid-template-columns:1fr 1fr}.command-actions button{flex-basis:100%}}
main>div{min-width:0}.tab-xiaomi{min-width:0}.tab-xiaomi .command-grid>div{min-width:0}.tab-xiaomi canvas{max-width:100%;display:block}.tab-xiaomi .grid{grid-template-columns:repeat(4,minmax(0,1fr))}.tab-xiaomi .command-fields.two{grid-template-columns:repeat(2,minmax(0,1fr))}
@media(max-width:1000px){.tab-xiaomi .grid{grid-template-columns:repeat(2,minmax(0,1fr))}}@media(max-width:700px){.tab-xiaomi .command-grid{grid-template-columns:minmax(0,1fr)}}
</style>
<style>
.badge-ok{display:inline-block;padding:2px 8px;border-radius:999px;background:#e6f6ec;color:#146c43;font-size:12px;font-weight:600}
.badge-err{display:inline-block;padding:2px 8px;border-radius:999px;background:#fdecec;color:#b42318;font-size:12px;font-weight:600}
.badge-warn{display:inline-block;padding:2px 8px;border-radius:999px;background:#fff4e5;color:#9a5b00;font-size:12px;font-weight:600}
.diag-grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(240px,1fr));gap:10px;margin-top:10px}
.diag-card{border:1px solid #d9e2ec;border-radius:10px;padding:10px 12px;background:#fbfdff}
.diag-card h4{margin:0 0 6px;display:flex;justify-content:space-between;align-items:center;font-size:14px}
.swerve-wrap{display:grid;grid-template-columns:minmax(280px,1fr) minmax(320px,1.15fr);gap:14px;align-items:start}
@media(max-width:960px){.swerve-wrap{grid-template-columns:1fr}}
.swerve-canvas{width:100%;height:auto;border:1px solid #d0d7de;border-radius:10px;background:#0f172a;display:block}
.gate-box{padding:10px 12px;border-radius:8px;margin-bottom:10px;font-size:13px;border:1px solid #d0d7de;background:#f8fafc}
.gate-box.ready{background:#ecfdf3;border-color:#a6f4c5;color:#067647}
.gate-box.blocked{background:#fef3f2;border-color:#fecdca;color:#b42318}
</style>
</head>
<body>
<header>砺见智行工作室通用版主控调试终端</header>
<main>
<div>
<nav class="tabs" role="tablist" aria-label="调试分类">
<button class="tab active" data-tab="connection" role="tab" aria-selected="true" onclick="showTab('connection')">连接</button>
<button class="tab" data-tab="diag" role="tab" aria-selected="false" onclick="showTab('diag')">总线诊断</button>
<button class="tab" data-tab="swerve" role="tab" aria-selected="false" onclick="showTab('swerve')">舵轮联动</button>
<button class="tab" data-tab="ak60" role="tab" aria-selected="false" onclick="showTab('ak60')">AK60 / 小米 MIT</button>
<button class="tab" data-tab="xiaomi" role="tab" aria-selected="false" onclick="showTab('xiaomi')">小米 VESC</button>
<button class="tab" data-tab="ax12" role="tab" aria-selected="false" onclick="showTab('ax12')">AX12A</button>
<button class="tab" data-tab="ubt" role="tab" aria-selected="false" onclick="showTab('ubt')">CAN1 UBT</button>
<button class="tab" data-tab="m0601" role="tab" aria-selected="false" onclick="showTab('m0601')">M0601C</button>
<button class="tab" data-tab="m0603" role="tab" aria-selected="false" onclick="showTab('m0603')">M0603A</button>
<button class="tab" data-tab="params" role="tab" aria-selected="false" onclick="showTab('params')">手动槽</button>
<button class="tab" data-tab="program" role="tab" aria-selected="false" onclick="showTab('program')">图形化编程</button>
<button class="tab" data-tab="config" role="tab" aria-selected="false" onclick="showTab('config')">配置</button>
<button class="tab" data-tab="firmware_update" role="tab" aria-selected="false" onclick="showTab('firmware_update')">固件升级</button>
</nav>
<section class="tab-content tab-diag" hidden>
<div class="tab-panel-title"><h2>板级总线与掉线诊断</h2><span class="tab-help">自动汇总 5 条总线在线电机、F407/H750 物理层错误码与板级健康体检</span></div>
<div class="row" style="margin-bottom:10px">
<button class="primary" onclick="sendSlot(18,0,0,0,0,1)">一键扫描 AK60 (MIT 1–8)</button>
<button onclick="sendSlot(26,0,0,0,0,1)">一键 PING AX12A (1–8)</button>
<button onclick="sendSlot(62,0,0,0,0,2)">清零总线错误计数</button>
<button onclick="exportDiagReport()">导出完整诊断报告 (.json)</button>
</div>
<div class="gate-box" id="diag_summary">等待主控反馈…</div>
<div class="diag-grid" id="diag_bus_grid"></div>
<h3 style="margin:14px 0 6px;font-size:15px">板级健康体检（重启原因 / 堆与栈水位 / 控制周期）</h3>
<div class="diag-grid" id="diag_board_grid"></div>
</section>
<section class="tab-content tab-swerve" hidden>
<div class="tab-panel-title"><h2>上位机舵轮解算 · 航向找零与底盘联动</h2><span class="tab-help">固件全解耦，仅在所选 2×M0601C 与 2×AK60 全部在线时解锁控制</span></div>
<div class="gate-box blocked" id="swerve_gate">正在等待主控反馈… 需要所选 2 台 M0601C 与 2 台 AK60 全部在线才可启动找零与联动控制（离线时仍可拖动滑块预览解算动画）。</div>
<div class="swerve-wrap">
<div>
<div class="command-card" style="margin-bottom:10px">
<div class="command-title"><h4>1. 舵轮电机 ID 映射</h4><span class="command-code">ID 1–8</span></div>
<div class="command-fields two">
<div><label>前右 (FR) 航向 AK60 ID</label><input id="sw_ak_fr" type="number" min="1" max="8" value="3" onchange="swerveUpdateGate()"></div>
<div><label>前右 (FR) 驱动 M0601C ID</label><input id="sw_m_fr" type="number" min="1" max="8" value="3" onchange="swerveUpdateGate()"></div>
<div><label>后左 (BL) 航向 AK60 ID</label><input id="sw_ak_bl" type="number" min="1" max="8" value="2" onchange="swerveUpdateGate()"></div>
<div><label>后左 (BL) 驱动 M0601C ID</label><input id="sw_m_bl" type="number" min="1" max="8" value="2" onchange="swerveUpdateGate()"></div>
<div><label>FR 零点偏移 raw</label><input id="sw_zero_fr" type="number" min="0" max="65535" value="32768"></div>
<div><label>BL 零点偏移 raw</label><input id="sw_zero_bl" type="number" min="0" max="65535" value="32768"></div>
</div>
<div class="row" id="swerve_online_badges" style="margin-top:8px"></div>
<div class="row" style="margin-top:8px"><button onclick="sendSlot(18,0,0,0,0,1)">一键扫描在线 AK60 (MIT 1–8)</button></div>
</div>
<div class="command-card" style="margin-bottom:10px">
<div class="command-title"><h4>2. AK60 航向碰限位找零点</h4><span class="command-code">CMD 16→13→15→17</span></div>
<div class="command-hint">按原固件逻辑由上位机编排：逐台退模式 → 进模式 → 慢速顶限位监测电流(&gt;2300) → 停转 → 写零点(CMD 17)。</div>
<div class="command-actions">
<button class="primary" id="sw_home_btn" disabled onclick="swerveHomeRun()">开始双航向碰限位找零</button>
<button class="danger" id="sw_home_abort_btn" disabled onclick="swerveHomeAbort()">中止找零</button>
</div>
<div class="small" id="sw_home_status" style="margin-top:6px">未执行找零</div>
</div>
<div class="command-card">
<div class="command-title"><h4>3. 底盘 vx / vy / wz 联动控制</h4><span class="command-code">CMD 14 + CMD 51</span></div>
<div class="command-fields">
<div><label>vx (m/s) <strong id="sw_vx_val">0.00</strong></label><input id="sw_vx" type="range" min="-0.8" max="0.8" step="0.02" value="0" oninput="swerveSyncInputs()"></div>
<div><label>vy (m/s) <strong id="sw_vy_val">0.00</strong></label><input id="sw_vy" type="range" min="-0.8" max="0.8" step="0.02" value="0" oninput="swerveSyncInputs()"></div>
<div><label>wz (rad/s) <strong id="sw_wz_val">0.00</strong></label><input id="sw_wz" type="range" min="-2.0" max="2.0" step="0.05" value="0" oninput="swerveSyncInputs()"></div>
</div>
<div class="row" style="margin-top:6px">
<button onclick="swerveSetVel(0.3,0,0)">前进</button>
<button onclick="swerveSetVel(-0.3,0,0)">后退</button>
<button onclick="swerveSetVel(0,0.3,0)">左移</button>
<button onclick="swerveSetVel(0,-0.3,0)">右移</button>
<button onclick="swerveSetVel(0,0,0.8)">左旋</button>
<button onclick="swerveSetVel(0,0,-0.8)">右旋</button>
<button onclick="swerveSetVel(0,0,0)">速度归零</button>
</div>
<div class="command-actions" style="margin-top:8px">
<button class="primary" id="sw_start_btn" disabled onclick="swerveStartLinkage()">启动舵轮联动控制</button>
<button class="danger" id="sw_stop_btn" disabled onclick="swerveStopLinkage()">停止联动并停机</button>
</div>
</div>
</div>
<div>
<canvas id="swerve_canvas" class="swerve-canvas" width="520" height="340"></canvas>
<pre id="swerve_telemetry" style="margin-top:8px">解算预览就绪：拖动左侧 vx / vy / wz 滑块查看双舵轮实时转向与轮速动画。</pre>
</div>
</div>
</section>
<section class="tab-content tab-xiaomi" hidden>
<h2>小米 VESC · 独立输出轴测试</h2>
<p class="small">与 AK60 / 小米 MIT 共用 CAN2，运行时选择一套协议。切换后旧目标不会恢复。主控升级继续使用原有固件升级页。</p>
<div class="grid">
<div><label>CAN 节点 ID</label><input id="xi_node" type="number" min="1" max="127" value="1"></div>
<div><label>固定极对数</label><input id="xi_pairs" readonly value="21"></div>
<div><label>固定减速比</label><input id="xi_gear" readonly value="9"></div>
<div><label>电机超时 ms</label><input id="xi_timeout" type="number" value="33"></div>
</div>
<p class="small">极对数 21、减速比 9:1 与配套 motorcontrol.bin 固定匹配，普通控制不依赖完整配置回读。电机 CAN_TIMEOUT 是 30 kHz 周期数，换算 ms = CAN_TIMEOUT / 30；此处选择参数不写入电机 Flash。</p>
<label><input id="xi_confirm" type="checkbox" style="width:auto"> 已确认当前小米 VESC 电机已停止，并核对超时参数</label>
<div class="row"><button class="primary" onclick="xiSend('configure')">选择小米 VESC</button><button class="danger" onclick="xiSend('stop')">停止小米 VESC 输出</button><button onclick="xiSend('legacy')">切回 AK60 / 小米 MIT</button></div>
<div class="command-card" style="margin-top:12px"><h4>电机限值 · 原有 VESC 配置接口</h4>
<div class="command-fields two"><div><label>电机电流上限 A（0.01 至 40）</label><input id="xi_current_limit" type="number" step="0.1" value="1"></div><div><label>输出轴正反向速度上限 rad/s</label><input id="xi_speed_limit" type="number" step="0.1" value="2"></div></div>
<div class="command-actions"><button onclick="xiSend('limits_read')">读取电机实际限值</button><button onclick="xiSend('limits_write')">设置限值并保存到电机 Flash</button></div>
<p class="small">这是可选的长报文诊断/写入功能，失败不会阻止状态反馈或运动。停止后才可读写；写入仅修改电流和速度限值，其他标定字节保持不变。</p><pre id="xi_limits">长报文配置未读取（不影响普通控制）</pre></div>
<div class="command-grid">
<div class="command-card"><h4>输出轴速度闭环</h4><label>速度 rad/s（−8 至 8）</label><input id="xi_speed" type="number" step="0.1" value="0.5"><div class="command-actions"><button onclick="xiSend('speed')">发送速度</button><button onclick="xiSpeed(0)">速度归零</button></div><p class="small">速度归零仍保持闭环；“停止输出”关闭驱动。页面隐藏或服务断开会停止续租。</p></div>
<div class="command-card"><h4>输出轴多圈轨迹</h4><label>目标或相对位移 rad</label><input id="xi_position" type="number" step="0.01" value="1.570796"><div class="command-fields two"><div><label>最大速度 rad/s</label><input id="xi_vmax" type="number" step="0.1" value="0.3"></div><div><label>加减速度 rad/s²</label><input id="xi_accel" type="number" step="0.1" value="0.3"></div></div><div class="command-actions"><button onclick="xiSend('trajectory')">绝对位置</button><button onclick="xiSend('relative')">相对移动</button><button onclick="xiSend('zero')">当前点设软件零点</button></div><p class="small">软件多圈坐标不保证断电保持；首次坐标为电机累计位置。轨迹由电机内部 traj 执行，主控负责下发、保活和停止；区别于单圈 SET_POS。主控接收命令不代表电机已执行，到位以反馈为准。</p></div>
</div>
<div class="row"><button onclick="xiTest('speed')">±0.5 rad/s 往返测试</button><button onclick="xiTest('position')">90° 往返测试</button><button onclick="xiTest('multiturn')">1080° 往返测试</button><button class="danger" onclick="xiCancelTest()">停止测试</button><button onclick="xiExport()">导出反馈 CSV</button></div>
<p id="xi_test_status" class="small">尚未运行测试；轨迹到位检查使用位置 ±0.05 rad、速度 ±0.1 rad/s，持续至少 0.5 秒。</p>
<pre id="xi_feedback">等待主控反馈；旧固件不提供此面板数据。</pre>
<div class="command-grid"><div><label>输出轴位置 rad</label><canvas id="xi_position_plot" width="650" height="180" style="width:100%;background:#f5f7fa"></canvas></div><div><label>输出轴速度 rad/s</label><canvas id="xi_speed_plot" width="650" height="180" style="width:100%;background:#f5f7fa"></canvas></div></div>
</section>
<section class="tab-content tab-connection">
<h2>连接设置</h2>
<div class="grid">
<div><label>单片机 IP</label><input id="mcu_ip" value="192.168.101.188"></div>
<div><label>本机绑定 IP</label><input id="bind_ip" value="192.168.101.102"></div>
<div><label>本机端口</label><input id="host_port" value="55151"></div>
<div><label>命令端口</label><input id="mcu_port" value="55152"></div>
<div><label>配置端口</label><input id="config_port" value="55154"></div>
<div><label>发送周期 ms</label><input id="interval_ms" value="20"></div>
<div><label>IMU 本机端口</label><input id="imu_port" value="55155"></div>
<button onclick="setMcu('192.168.101.188')">用 192.168.101.188</button>
<button onclick="$('bind_ip').value='192.168.101.102'">本机 192.168.101.102</button>
<button class="primary" onclick="connectUdp()">开始连接</button>
<button onclick="post('/api/stop',{})">停止发送</button>
<button class="danger" onclick="stopProgram()">全局急停</button>
<button onclick="post('/api/emergency-reset',{})" title="在反馈数据中确认控制板已退出 ESTOP。如果仍显示 ESTOP，可以再次尝试。">复位急停锁存</button>
</div>
</section>
<section class="tab-content tab-config" hidden>
<h2>配置端口</h2>
<div class="row">
<button onclick="configOp('get')">读取配置</button>
<button onclick="configOp('all')">启用全部循环</button>
<button onclick="configOp('default')">恢复默认配置</button>
<button onclick="configOp('save')">保存并重启</button>
<button onclick="configOp('disable_action')">动作槽临时禁用</button>
</div>
<div class="small" id="config_line">尚未读取配置</div>
</section>
<section class="tab-content tab-firmware_update" hidden>
<h2>STM32F407 / STM32H750 ETH 固件升级</h2>
<div class="warning">升级前确认机械处于安全状态。网页会先停止电机，再让应用进入常驻 Bootloader。请选择 ethctl 对应板型生成的应用固件。</div>
<div class="grid">
<div class="full"><label>选择应用固件（F407_ethctl.bin 或 H750_ethctl.bin）</label><input id="firmware_file" type="file" accept=".bin,application/octet-stream"></div>
<button class="primary" id="firmware_start" onclick="uploadFirmware()">上传并升级</button>
</div>
<progress class="firmware-progress" id="firmware_progress" max="100" value="0"></progress>
<div class="firmware-line" id="firmware_status">尚未开始升级</div>
<div class="small" id="firmware_meta" style="margin-top:7px">F407/H750 应用升级服务 UDP：55156</div>
</section>
<section class="tab-content tab-program" hidden>
<div class="tab-panel-title"><h2>图形化指令编程</h2><span class="tab-help">按从上到下的顺序组合测试指令</span></div>
<div class="program-layout">
<div class="program-toolbox">
<h3>添加指令块</h3>
<button onclick="addMotorBlock('ak60')">＋ AK60 动作</button>
<button onclick="addMotorBlock('ax12')">＋ AX12A 动作</button>
<button onclick="addMotorBlock('ubt')">＋ CAN1 UBT 动作</button>
<button onclick="addMotorBlock('m0601')">＋ M0601C 动作</button>
<button onclick="addMotorBlock('m0603')">＋ M0603A 动作</button>
<button onclick="addProgramBlock('wait')">＋ 等待</button>
<button class="danger" onclick="addProgramBlock('stop')">＋ 全局急停</button>
<div class="small">每种电机只显示自身支持的动作和参数，运行时自动转换为对应动作槽编号。</div>
</div>
<div class="program-workspace">
<div class="row" style="margin-bottom:10px">
<button class="primary" id="program_run" onclick="runProgram()">▶ 运行程序</button>
<button class="danger" onclick="stopProgram()">■ 停止</button>
<button onclick="clearProgram()">清空</button>
<label style="display:flex;align-items:center;gap:5px;margin:0 0 0 5px">循环次数 <input id="program_loops" type="number" min="1" max="100" value="1" style="width:70px"></label>
<span class="program-status" id="program_status">未运行</span>
</div>
<div class="program-list" id="program_list"></div>
</div>
</div>
</section>
<section class="tab-content tab-actions" hidden>
<div class="tab-panel-title"><h2 id="actions_title">动作指令测试</h2><span class="tab-help" id="actions_help"></span></div>
<div class="action-note">编号规则：1x=AK60/升降，2x=AX12A，3x=CAN1 UBT，4x=M0603A，5x=M0601C/驱动参数。</div>
<div class="actions">
<div class="action-group action-ak60">
<div class="motor-head"><div><h3>AK60 / 小米 MIT 独立控制</h3><p>全解耦 CAN2 单电机控制（ID 1–8）：使能、退模式、MIT 位置/速度与写零点</p></div><span class="family-badge">1x 指令族</span></div>
<div class="motor-context">
<div class="motor-context-title"><strong>当前 AK60 电机</strong><span>点击下方在线 ID 或手动选择 CAN ID (1–8)</span></div>
<div><label for="ak60_id">CAN ID</label><input id="ak60_id" type="number" min="1" max="8" value="1"></div>
<button onclick="setAk60Id(1)">ID 1</button><button onclick="setAk60Id(2)">ID 2</button><button onclick="setAk60Id(3)">ID 3</button><button onclick="setAk60Id(4)">ID 4</button>
<button class="primary" onclick="sendSlot(18,0,0,0,0,1)">一键扫描在线 AK60</button>
<div class="full"><label>在线 AK60 电机 (MIT · TLV 0x1012)</label><div class="row" id="ak60_online_bar"><span class="small">等待主控扫描反馈…</span></div></div>
</div>
<div class="command-grid">
<div class="command-card"><div class="command-title"><h4>模式与写零点</h4><span class="command-code">CMD 13 / 16 / 17</span></div><div class="command-hint">向顶部选中的 CAN ID 发送进入/退出电机模式或将当前位置设为零点。</div><div class="command-actions"><button class="primary" onclick="sendSlot(13,val('ak60_id'),0,0,0,2)">使能当前电机</button><button onclick="sendSlot(17,val('ak60_id'),0,0,0,2)">设为零点 (17)</button><button class="danger" onclick="sendSlot(16,val('ak60_id'),0,0,0,2)">退出电机模式</button></div></div>
<div class="command-card"><div class="command-title"><h4>位置控制</h4><span class="command-code">CMD 14</span></div><div class="command-fields"><div><label>位置 raw</label><input id="ak60_cmd_pos" value="32768"></div><div><label>kp</label><input id="ak60_cmd_kp" value="100"></div><div><label>kd</label><input id="ak60_cmd_kd" value="500"></div></div><div class="command-actions"><button class="primary" onclick="action(14,'ak60_cmd')">发送位置指令</button><button onclick="sendSlot(14,val('ak60_id'),u16ToI16(32768),10,5,2)">发送调试值</button></div></div>
<div class="command-card"><div class="command-title"><h4>速度控制</h4><span class="command-code">CMD 15</span></div><div class="command-fields"><div><label>速度 raw</label><input id="ak60_vel_cmd_vel" value="2048"></div><div><label>kp</label><input id="ak60_vel_cmd_kp" value="0"></div><div><label>kd</label><input id="ak60_vel_cmd_kd" value="500"></div></div><div class="command-actions"><button class="primary" onclick="action(15,'ak60_vel_cmd')">发送速度指令</button></div></div>
<div class="command-card wide"><div class="command-title"><h4>AK60 在线遥测与实时波形</h4><span class="command-code">TLV 0x1012</span></div><pre id="ak60_live">等待 AK60 扫描反馈…</pre><canvas id="ak60_plot" width="650" height="150" style="width:100%;margin-top:8px;border:1px solid #d9e2ec;border-radius:8px;background:#f8fafc"></canvas><div class="small" style="margin-top:4px">蓝线：当前选中 ID 位置 raw (0–65535) · 橙线：实时电流 raw (0–4095) · 红虚线：2300 堵转找零阈值</div></div>
</div>
</div>
<div class="action-group action-ax12">
<div class="motor-head"><div><h3>AX12A 舵机</h3><p>模式切换和动作参数按用途分组</p></div><span class="family-badge">2x 指令族</span></div>
<div class="motor-context"><div class="motor-context-title"><strong>当前 AX12A 舵机</strong><span>下方全部指令共用此 ID</span></div><div><label>舵机 ID</label><input id="ax12_id" value="1"></div></div>
<div class="command-grid">
<div class="command-card"><div class="command-title"><h4>位置控制</h4><span class="command-code">CMD 20 / 24</span></div><div class="command-fields two"><div><label>目标位置</label><input id="ax12_pos" value="512"></div><div><label>运动速度</label><input id="ax12_speed" value="120"></div></div><div class="command-actions"><button onclick="action(24,'ax12_mode')">切换位置模式 24</button><button class="primary" onclick="action(20,'ax12_pos')">发送位置 20</button></div></div>
<div class="command-card"><div class="command-title"><h4>车轮模式</h4><span class="command-code">CMD 23 / 25</span></div><div class="command-fields"><div><label>车轮速度 raw</label><input id="ax12_wheel" value="150"></div></div><div class="command-actions"><button onclick="action(23,'ax12_mode')">切换车轮模式 23</button><button class="primary" onclick="action(25,'ax12_wheel')">发送转速 25</button></div></div>
<div class="command-card"><div class="command-title"><h4>力矩保护</h4><span class="command-code">CMD 21</span></div><div class="command-fields"><div><label>力矩限制</label><input id="ax12_torque" value="300"></div></div><div class="command-actions"><button class="primary" onclick="action(21,'ax12_torque')">应用力矩限制</button></div></div>
<div class="command-card"><div class="command-title"><h4>故障维护</h4><span class="command-code">CMD 22</span></div><div class="command-hint">确认故障原因已经排除后，再清除舵机报警。</div><div class="command-actions"><button onclick="action(22,'ax12_mode')">清除当前舵机报警</button></div></div>
</div>
</div>
<div class="action-group action-ubt">
<div class="motor-head"><div><h3>CAN1 UBT 舵机</h3><p>位置、力矩与关节参数独立设置</p></div><span class="family-badge">3x 指令族</span></div>
<div class="motor-context"><div class="motor-context-title"><strong>当前 UBT 舵机</strong><span>位置和力矩指令共用此 ID</span></div><div><label>舵机 ID</label><input id="ubt_id" value="1"></div></div>
<div class="command-grid">
<div class="command-card"><div class="command-title"><h4>位置运动</h4><span class="command-code">CMD 30 / 31</span></div><div class="command-fields two"><div><label>目标位置</label><input id="ubt_pos" value="2048"></div><div><label>运动速度</label><input id="ubt_speed" value="200"></div></div><div class="command-actions"><button onclick="action(30,'ubt')">旋转 30</button><button class="primary" onclick="action(31,'ubt')">绝对位置 31</button></div></div>
<div class="command-card wide"><div class="command-title"><h4>三关节加速度</h4><span class="command-code">CMD 32</span></div><div class="command-fields"><div><label>关节 0 加速度</label><input id="ubt_acc0" value="50"></div><div><label>关节 1 加速度</label><input id="ubt_acc1" value="50"></div><div><label>关节 2 加速度</label><input id="ubt_acc2" value="50"></div></div><div class="command-actions"><button class="primary" onclick="sendSlot(32,0,val('ubt_acc0'),val('ubt_acc1'),val('ubt_acc2'),2)">应用三关节加速度</button></div></div>
</div>
</div>
<div class="action-group action-m0601">
<div class="motor-head"><div><h3>M0601C 独立控制</h3><p>自动扫描 USART3 在线电机 ID (1–8)，独立下发转速、停止与加速度</p></div><span class="family-badge">5x 指令族</span></div>
<div class="motor-context">
<div class="motor-context-title"><strong>当前 M0601C 电机</strong><span>点击下方自动探测到的在线 ID，或手动输入 ID (1–8)</span></div>
<div><label for="m0601_id">电机 ID</label><input id="m0601_id" type="number" min="1" max="8" value="1"></div>
<div class="full"><label>自动探测在线电机</label><div class="row" id="m0601_online_bar"><span class="small">等待主控扫描反馈…</span></div></div>
</div>
<div class="command-grid">
<div class="command-card"><div class="command-title"><h4>转速控制</h4><span class="command-code">CMD 51</span></div><div class="command-fields"><div><label>目标转速 rpm</label><input id="m0601_rpm" type="number" value="60"></div></div><div class="command-actions"><button class="primary" onclick="action(51,'m0601')">发送目标转速</button><button class="danger" onclick="sendSlot(51,val('m0601_id'),0,0,0,2)">停止当前电机</button><button class="danger" onclick="sendSlot(51,0,0,0,0,2)">停止全部 M0601C</button></div></div>
<div class="command-card"><div class="command-title"><h4>加速度参数</h4><span class="command-code">CMD 52</span></div><div class="command-fields"><div><label>加速度 (0–255)</label><input id="m0601_acc" type="number" min="0" max="255" value="20"></div></div><div class="command-actions"><button class="primary" onclick="action(52,'m0601_acc')">应用当前电机</button><button onclick="sendSlot(52,0,val('m0601_acc'),0,0,2)">应用全部电机</button></div></div>
<div class="command-card wide"><div class="command-title"><h4>M0601C 在线遥测与实时波形</h4><span class="command-code">TLV 0x1011</span></div><pre id="m0601_live">等待 M0601C 扫描反馈…</pre><canvas id="m0601_plot" width="650" height="150" style="width:100%;margin-top:8px;border:1px solid #d9e2ec;border-radius:8px;background:#f8fafc"></canvas><div class="small" style="margin-top:4px">蓝线：当前选中 ID 实测转速 rpm · 灰虚线：目标转速 rpm · 橙线：电流 raw</div></div>
</div>
</div>
<div class="action-group action-m0603">
<div class="motor-head"><div><h3>M0603A 电机</h3><p>支持 UART4 ID 1–8，按“使能 → 调速 → 停止”的顺序操作</p></div><span class="family-badge">4x 指令族</span></div>
<div class="motor-context"><div class="motor-context-title"><strong>当前 M0603A 电机</strong><span>速度模式、转速和停止共用此 ID (1–8)</span></div><div><label>电机 ID</label><input id="m0603_id" type="number" min="1" max="8" value="1"></div><button onclick="setM0603Id(1)">ID 1</button><button onclick="setM0603Id(2)">ID 2</button><button onclick="setM0603Id(3)">ID 3</button><button onclick="setM0603Id(4)">ID 4</button></div>
<div class="command-grid">
<div class="command-card"><div class="command-title"><h4>速度模式</h4><span class="command-code">CMD 42</span></div><div class="command-hint">首次调速前，先让当前电机进入速度控制模式。</div><div class="command-actions"><button onclick="sendSlot(42,val('m0603_id'),0,0,0,2)">使能速度模式</button></div></div>
<div class="command-card"><div class="command-title"><h4>转速控制</h4><span class="command-code">CMD 41</span></div><div class="command-fields"><div><label>目标转速 rpm</label><input id="m0603_rpm" value="60"></div></div><div class="command-actions"><button class="primary" onclick="action(41,'m0603')">发送目标转速</button><button class="danger" onclick="sendSlot(41,val('m0603_id'),0,0,0,2)">停止当前电机</button></div></div>
</div>
</div>
<div class="action-group action-params">
<div class="motor-head"><div><h3>手动动作槽</h3><p>用于调试任意 type、motor 与原始参数</p></div><span class="family-badge">高级</span></div>
<div class="command-grid"><div class="command-card wide"><div class="command-title"><h4>原始动作参数</h4><span class="command-code">RAW SLOT</span></div><div class="command-fields"><div><label>type</label><input id="man_type" value="0"></div><div><label>motor</label><input id="man_motor" value="0"></div><div><label>p1</label><input id="man_p1" value="0"></div><div><label>p2</label><input id="man_p2" value="0"></div><div><label>p3</label><input id="man_p3" value="0"></div></div><div class="command-actions"><button class="primary" onclick="sendSlot(val('man_type'),val('man_motor'),val('man_p1'),val('man_p2'),val('man_p3'),2)">发送手动动作槽</button></div></div></div>
</div>
</div>
</section>
</div>
<aside class="side">
<section><div class="tab-panel-title"><h2>状态</h2><span class="live">实时刷新</span></div><div class="status">
<div class="pill" id="run">未连接</div><div class="pill" id="firmware">固件版本 --</div><div class="pill" id="tx">TX 0</div><div class="pill" id="rx">RX 0</div><div class="pill" id="rate">控制频率 --</div><div class="pill" id="vel">速度 0/0/0</div><div class="pill" id="pc3">PC3 未知</div><div class="pill" id="pd3">下游光电 未知</div><div class="pill" id="pe4">PE4 未上报</div><div class="pill" id="imu_state">IMU 未接收</div>
</div></section>
<section class="monitor">
<nav class="tabs monitor-tabs" role="tablist" aria-label="实时监控数据">
<button class="tab monitor-tab active" data-monitor="feedback" role="tab" aria-selected="true" onclick="showMonitor('feedback')">反馈数据</button>
<button class="tab monitor-tab" data-monitor="imu" role="tab" aria-selected="false" onclick="showMonitor('imu')">G354 IMU</button>
<button class="tab monitor-tab" data-monitor="logs" role="tab" aria-selected="false" onclick="showMonitor('logs')">日志</button>
</nav>
<div class="monitor-panel" data-monitor-panel="feedback"><pre id="feedback">尚未收到反馈</pre></div>
<div class="monitor-panel" data-monitor-panel="imu" hidden><pre id="imu">尚未收到 IMU 数据</pre></div>
<div class="monitor-panel" data-monitor-panel="logs" hidden><pre id="logs"></pre></div>
</section>
</aside>
</main>
<script>
const API_TOKEN='__SESSION_TOKEN__';
function newPageId(){return (typeof crypto!=='undefined'&&crypto.randomUUID)?crypto.randomUUID():('page-'+Date.now()+'-'+Math.random().toString(16).slice(2))}
let PAGE_ID=newPageId(),pageReleased=false;
const $=id=>document.getElementById(id); const val=id=>Number($(id).value||0);
const TAB_META={ak60:['AK60 / 小米 MIT 独立控制','1x 指令：任意 CAN ID (1–8) 使能、退模式、位置、速度与可选升降'],ax12:['AX12A 舵机','2x 指令：位置、车轮模式、力矩限制和报警清除'],ubt:['CAN1 UBT 舵机','3x 指令：绝对位置、旋转和三关节加速度'],m0601:['M0601C 电机','5x 指令：自动探测在线 ID (1–8)、独立转速控制、停止与加速度'],m0603:['M0603A 电机','4x 指令：选择 ID、使能速度模式、转速和停止'],params:['驱动参数 / 手动动作槽','5x 通用参数及任意动作槽调试']};
function showTab(name){const isAction=Boolean(TAB_META[name]);document.querySelectorAll('.tab').forEach(tab=>{const active=tab.dataset.tab===name;tab.classList.toggle('active',active);tab.setAttribute('aria-selected',String(active))});document.querySelectorAll('.tab-content').forEach(panel=>panel.hidden=true);if(isAction){const actionPanel=document.querySelector('.tab-actions');actionPanel.hidden=false;document.querySelector('.actions').classList.add('focused');document.querySelectorAll('.action-group').forEach(group=>group.hidden=!group.classList.contains('action-'+name));$('actions_title').textContent=TAB_META[name][0];$('actions_help').textContent=TAB_META[name][1]}else{document.querySelectorAll('.tab-'+name).forEach(panel=>panel.hidden=false);document.querySelector('.actions').classList.remove('focused')}history.replaceState(null,'',`#${name}`)}
function restoreTab(){const name=location.hash.slice(1);if(document.querySelector(`.tab[data-tab="${name}"]`))showTab(name)}
function showMonitor(name){document.querySelectorAll('.monitor-tab').forEach(tab=>{const active=tab.dataset.monitor===name;tab.classList.toggle('active',active);tab.setAttribute('aria-selected',String(active))});document.querySelectorAll('.monitor-panel').forEach(panel=>panel.hidden=panel.dataset.monitorPanel!==name)}
function u16ToI16(v){v=((Number(v)||0)%65536+65536)%65536; return v>=32768?v-65536:v}
async function apiRequest(url,options={},quiet=false){
 const aborter=new AbortController(),timer=setTimeout(()=>aborter.abort(),10000);
 try{
  const headers={...(options.headers||{}),'X-Session-Token':API_TOKEN,'X-Client-Id':PAGE_ID};
  const response=await fetch(url,{...options,headers,signal:aborter.signal});
  let result;try{result=await response.json()}catch(_error){throw new Error(`服务返回了无效响应（HTTP ${response.status}）`)}
  if(!response.ok||result.ok===false)throw new Error(result.error||`请求失败（HTTP ${response.status}）`);
  return result;
 }catch(error){const message=error.name==='AbortError'?'请求超时':String(error.message||error);if(!quiet)alert(message);throw error}finally{clearTimeout(timer)}
}
let motionKeepaliveGeneration=0,xiKeepaliveGeneration=0;
let motionKeepaliveRevision=0,xiKeepaliveRevision=0;
function revokeKeepalives(){
 ++motionKeepaliveGeneration;++xiKeepaliveGeneration;
 motionKeepaliveActive=false;xiKeepaliveActive=false;
}
async function post(url,data,quiet=false){
 const manualEmergency=url==='/api/action'&&[60,61].includes(Number(data.type_id));
 const saving=url==='/api/config'&&data.op==='save';
 const stopsAll=manualEmergency||saving||['/api/emergency-stop','/api/emergency-reset','/api/stop','/api/connect'].includes(url);
 const stopsXiaomi=url==='/api/xiaomi'&&data.op==='stop';
 if(stopsAll){
  revokeKeepalives();
  xiTestAbort=true;
  if(url!=='/api/emergency-stop')programAbort=true;
 }else if(stopsXiaomi){
  ++xiKeepaliveGeneration;
  xiKeepaliveActive=false;
  xiTestAbort=true;
 }
 const motionGeneration=motionKeepaliveGeneration,xiGeneration=xiKeepaliveGeneration;
 const result=await apiRequest(url,{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(data),keepalive:url==='/api/page-stop'},quiet);
 if(!stopsAll&&motionGeneration===motionKeepaliveGeneration&&result.command_revision>motionKeepaliveRevision&&(url==='/api/velocity'||url==='/api/action')){
  motionKeepaliveRevision=result.command_revision;
  if(result.motion_active){motionKeepaliveActive=true;motionKeepaliveCmdId=Number(result.command_id||0)}
  else if(result.motion_active===false){motionKeepaliveActive=false}
 }else if(!stopsXiaomi&&xiGeneration===xiKeepaliveGeneration&&result.command_revision>xiKeepaliveRevision&&url==='/api/xiaomi'){
  xiKeepaliveRevision=result.command_revision;
  if(result.xiaomi_active){xiKeepaliveActive=true;xiKeepaliveCmdId=Number(result.command_id||0)}
  else if(result.xiaomi_active===false){xiKeepaliveActive=false}
 }
 return result;
}
function setMcu(ip){$('mcu_ip').value=ip}
function setAk60Id(id){$('ak60_id').value=id}
function setM0601Id(id){$('m0601_id').value=id}
function setM0603Id(id){$('m0603_id').value=id}
function connectUdp(){post('/api/connect',{mcu_ip:$('mcu_ip').value,bind_ip:$('bind_ip').value,host_port:val('host_port'),mcu_port:val('mcu_port'),config_port:val('config_port'),imu_port:val('imu_port'),interval_ms:val('interval_ms')})}
function sendSlot(type,motor,p1,p2,p3,repeat=2){post('/api/action',{type_id:type,motor,p1,p2,p3,repeat})}
function action(type, kind){
 if(kind==='ubt') return sendSlot(type,val('ubt_id'),val('ubt_pos'),val('ubt_speed'),0);
 if(kind==='ax12_mode') return sendSlot(type,val('ax12_id'),0,0,0);
 if(kind==='ax12_pos') return sendSlot(type,val('ax12_id'),val('ax12_pos'),val('ax12_speed'),0);
 if(kind==='ax12_torque') return sendSlot(type,val('ax12_id'),val('ax12_torque'),0,0);
 if(kind==='ax12_wheel') return sendSlot(type,val('ax12_id'),val('ax12_wheel'),0,0);
 if(kind==='m0601') return sendSlot(type,val('m0601_id'),val('m0601_rpm'),0,0);
 if(kind==='m0601_acc') return sendSlot(type,val('m0601_id'),val('m0601_acc'),0,0);
 if(kind==='m0603') return sendSlot(type,val('m0603_id'),val('m0603_rpm'),0,0);
 if(kind==='lift') return sendSlot(type,0,val('lift_target'),val('lift_speed'),0);
 if(kind==='ak60_cmd') return sendSlot(type,val('ak60_id'),u16ToI16(val('ak60_cmd_pos')),val('ak60_cmd_kp'),val('ak60_cmd_kd'),2);
 if(kind==='ak60_vel_cmd') return sendSlot(type,val('ak60_id'),val('ak60_vel_cmd_vel'),val('ak60_vel_cmd_kp'),val('ak60_vel_cmd_kd'),2);
}
let m0601AutoPicked=false;
function m0601Render(feedback){
 const bar=$('m0601_online_bar'),live=$('m0601_live');
 if(!bar||!live)return;
 const scan=feedback&&feedback.m0601_scan;
 if(!scan){bar.innerHTML='<span class="small">等待主控扫描反馈…</span>';live.textContent=feedback?'当前固件未提供 M0601C 扫描反馈':'尚未收到主控反馈，请先连接主控。';return}
 const online=scan.motors.filter(m=>m.online);
 if(!online.length){
  bar.innerHTML='<span class="small">未探测到在线 M0601C 电机（正在轮询 ID 1–8）</span>';
  live.textContent='USART3 正在周期探测 ID 1–8，当前无在线 M0601C 电机。';
  return;
 }
 if(!m0601AutoPicked){$('m0601_id').value=online[0].id;m0601AutoPicked=true}
 const curId=val('m0601_id');
 bar.innerHTML=online.map(m=>`<button class="${m.id===curId?'primary':''}" onclick="setM0601Id(${m.id})">在线 ID ${m.id} (${m.speed_rpm} rpm · ${m.hz}Hz)</button>`).join('');
 live.textContent=online.map(m=>`ID ${m.id}: 实测=${m.speed_rpm} rpm  目标=${m.target_rpm} rpm  电流raw=${m.current_raw}  故障=0x${m.fault.toString(16).padStart(2,'0')}  频率=${m.hz}Hz`).join('\n');
 const sel=scan.motors.find(m=>m.id===curId&&m.online)||online[0];
 if(sel&&typeof drawMiniDualPlot==='function'){
  m0601Hist.push({rpm:sel.speed_rpm,tgt:sel.target_rpm,cur:sel.current_raw});
  if(m0601Hist.length>120)m0601Hist.shift();
  drawMiniDualPlot('m0601_plot',m0601Hist,'rpm',-220,220,'cur',-4000,4000,null,'tgt');
 }
}
function configOp(op){post('/api/config',{op})}
async function uploadFirmware(){
 const file=$('firmware_file').files[0];
 if(!file)return alert('请先选择对应板型的应用 .bin 固件');
 if(!confirm(`确定通过网络升级 ${file.name}\n大小：${file.size} 字节？\n升级期间请勿断电。`))return;
 const button=$('firmware_start');button.disabled=true;
 try{
  await apiRequest('/api/firmware',{method:'POST',headers:{'Content-Type':'application/octet-stream','X-Filename':encodeURIComponent(file.name)},body:file});
 }catch(_error){button.disabled=false}
}
let programBlocks=[]; let programAbort=false;
const PROGRAM_TYPES={velocity:'底盘速度',action:'电机动作',wait:'等待',stop:'全局急停'};
const MOTOR_ACTIONS={
 ax12:[
  {id:'position',name:'位置控制 (20)',type_id:20,params:[['motor','电机 ID',1],['p1','目标位置',512],['p2','速度',120]]},
  {id:'torque',name:'力矩限制 (21)',type_id:21,params:[['motor','电机 ID',1],['p1','力矩限制',300]]},
  {id:'clear',name:'清除报警 (22)',type_id:22,params:[['motor','电机 ID',1]]},
  {id:'wheel_mode',name:'轮式模式 (23)',type_id:23,params:[['motor','电机 ID',1]]},
  {id:'position_mode',name:'位置模式 (24)',type_id:24,params:[['motor','电机 ID',1]]},
  {id:'wheel',name:'轮式转动 (25)',type_id:25,params:[['motor','电机 ID',1],['p1','轮速 raw',150]]}],
 ak60:[
  {id:'enable',name:'单电机使能 (13)',type_id:13,params:[['motor','电机 ID',1]]},
  {id:'disable',name:'退出电机模式 (16)',type_id:16,params:[['motor','电机 ID',1]]},
  {id:'position',name:'位置控制 (14)',type_id:14,params:[['motor','电机 ID',1],['p1','位置 i16',-32768],['p2','kp',100],['p3','kd',500]]},
  {id:'velocity',name:'速度控制 (15)',type_id:15,params:[['motor','电机 ID',1],['p1','速度 raw',2048],['p2','kp',0],['p3','kd',500]]},
  {id:'set_zero',name:'设为零点 (17)',type_id:17,params:[['motor','电机 ID',1]]}],
 ubt:[
  {id:'position',name:'绝对位置 (31)',type_id:31,params:[['motor','舵机 ID',1],['p1','目标位置',2048],['p2','运动速度',200]]},
  {id:'rotate',name:'旋转控制 (30)',type_id:30,params:[['motor','舵机 ID',1],['p1','目标位置',2048],['p2','运动速度',200]]},
  {id:'accel',name:'加速度设置 (32)',type_id:32,params:[['motor','舵机 ID (0=三关节)',1],['p1','加速度',50]]}],
 m0601:[
  {id:'speed',name:'转速控制 (51)',type_id:51,params:[['motor','电机 ID',1],['p1','目标 rpm',60]]},
  {id:'stop',name:'停止 (51)',type_id:51,params:[['motor','电机 ID',1],['p1','目标 rpm',0]]},
  {id:'accel',name:'加速度设置 (52)',type_id:52,params:[['motor','电机 ID',1],['p1','加速度',20]]}],
 m0603:[
  {id:'speed',name:'转速控制 (41)',type_id:41,params:[['motor','电机 ID',1],['p1','目标 rpm',60]]},
  {id:'stop',name:'停止 (41)',type_id:41,params:[['motor','电机 ID',1],['p1','目标 rpm',0]]},
  {id:'enable',name:'使能速度模式 (42)',type_id:42,params:[['motor','电机 ID',1]]}]
};
const MOTOR_NAMES={ax12:'AX12A',ak60:'AK60',ubt:'CAN1 UBT',m0601:'M0601C',m0603:'M0603A'};
function defaultProgramBlock(type){if(type==='velocity')return {type,vx:0,vy:0,wz:0,ms:1000};if(type==='action')return {type,model:'m0603',action:'speed',type_id:41,motor:1,p1:60,p2:0,p3:0,ms:300};if(type==='wait')return {type,ms:1000};return {type}}
function addProgramBlock(type){programBlocks.push(defaultProgramBlock(type));saveProgram();renderProgram()}
function addMotorBlock(model){const block=defaultProgramBlock('action');block.model=model;applyMotorAction(block,MOTOR_ACTIONS[model][0]);programBlocks.push(block);saveProgram();renderProgram()}
function applyMotorAction(block,preset){block.action=preset.id;block.type_id=preset.type_id;block.motor=0;block.p1=0;block.p2=0;block.p3=0;preset.params.forEach(([key,_label,value])=>block[key]=value)}
function changeMotorAction(index,actionId){const block=programBlocks[index],preset=MOTOR_ACTIONS[block.model].find(x=>x.id===actionId);if(preset)applyMotorAction(block,preset);saveProgram();renderProgram()}
function setProgramValue(index,key,value){programBlocks[index][key]=Number(value)||0;saveProgram()}
function moveProgramBlock(index,delta){const target=index+delta;if(target<0||target>=programBlocks.length)return;[programBlocks[index],programBlocks[target]]=[programBlocks[target],programBlocks[index]];saveProgram();renderProgram()}
function removeProgramBlock(index){programBlocks.splice(index,1);saveProgram();renderProgram()}
async function clearProgram(){if(programBlocks.length&&!confirm('确定清空全部指令块吗？'))return;const wasRunning=$('program_run').disabled;programAbort=true;if(wasRunning)try{await post('/api/emergency-stop',{},true)}catch(_error){}programBlocks=[];saveProgram();renderProgram();$('program_status').textContent='已清空'}
function field(index,key,label,value){
 const number=Number(value),change=`onchange="setProgramValue(${index},'${key}',this.value)"`;
 return `<div><label>${label}</label><input type="number" value="${Number.isFinite(number)?number:0}" ${change}></div>`;
}
function renderProgram(){const list=$('program_list');if(!programBlocks.length){list.innerHTML='<div class="program-empty">从左侧添加指令块，组合你的测试流程</div>';return}list.innerHTML=programBlocks.map((b,i)=>{let fields='',title=PROGRAM_TYPES[b.type];if(b.type==='velocity')fields=field(i,'vx','vx',b.vx)+field(i,'vy','vy',b.vy)+field(i,'wz','wz',b.wz)+field(i,'ms','保持 ms',b.ms);else if(b.type==='action'){if(!MOTOR_ACTIONS[b.model])b.model='m0603';const actions=MOTOR_ACTIONS[b.model],preset=actions.find(x=>x.id===b.action)||actions[0];if(!b.action)applyMotorAction(b,preset);title=MOTOR_NAMES[b.model];const options=actions.map(x=>`<option value="${x.id}" ${x.id===b.action?'selected':''}>${x.name}</option>`).join('');fields=`<div><label>动作</label><select onchange="changeMotorAction(${i},this.value)">${options}</select></div>`+preset.params.map(([key,label])=>field(i,key,label,b[key])).join('')+field(i,'ms','动作后等待 ms',b.ms)}else if(b.type==='wait')fields=field(i,'ms','等待 ms',b.ms);return `<div class="program-block ${b.type} ${b.model||''}" id="program_block_${i}"><div class="program-index">${i+1}</div><div><label>指令</label><strong>${title}</strong></div>${fields}<div class="program-actions"><button title="上移" onclick="moveProgramBlock(${i},-1)">↑</button><button title="下移" onclick="moveProgramBlock(${i},1)">↓</button><button class="danger" title="删除" onclick="removeProgramBlock(${i})">×</button></div></div>`}).join('')}
function saveProgram(){localStorage.setItem('udpMotorProgram',JSON.stringify(programBlocks))}
function migrateProgramBlock(block){if(block.type!=='action'||MOTOR_ACTIONS[block.model])return block;const family=Math.floor((Number(block.type_id)||0)/10);block.model={1:'ak60',2:'ax12',3:'ubt',4:'m0603',5:'m0601'}[family]||'m0603';const actions=MOTOR_ACTIONS[block.model],match=actions.find(x=>x.type_id===Number(block.type_id));block.action=(match||actions[0]).id;return block}
function loadProgram(){try{const saved=JSON.parse(localStorage.getItem('udpMotorProgram')||'[]'),allowed=new Set(Object.keys(PROGRAM_TYPES));programBlocks=Array.isArray(saved)?saved.filter(x=>x&&typeof x==='object'&&allowed.has(x.type)).slice(0,500).map(migrateProgramBlock):[]}catch(e){programBlocks=[]}saveProgram();renderProgram()}
async function delay(ms){let remaining=Math.max(0,Math.min(3600000,Number(ms)||0));while(remaining>0&&!programAbort){const step=Math.min(remaining,50);await new Promise(resolve=>setTimeout(resolve,step));remaining-=step}}
async function runProgram(){
 if(!programBlocks.length)return alert('请先添加指令块');
 programAbort=false;$('program_run').disabled=true;
 const page=PAGE_ID;
 const loops=Math.max(1,Math.min(100,val('program_loops'))),execution=programBlocks.map(block=>({...block}));
 try{
  for(let loop=0;loop<loops&&!programAbort;loop++)for(let i=0;i<execution.length&&!programAbort;i++){
   document.querySelectorAll('.program-block').forEach(x=>x.classList.remove('program-running'));const el=$(`program_block_${i}`);if(el)el.classList.add('program-running');$('program_status').textContent=`第 ${loop+1}/${loops} 轮，第 ${i+1}/${execution.length} 步`;
   const b=execution[i];if(programAbort)break;if(b.type==='velocity'){await post('/api/velocity',{vx:b.vx,vy:b.vy,wz:b.wz});if(programAbort)break;await delay(b.ms);if(programAbort)break;await post('/api/velocity',{vx:0,vy:0,wz:0})}else if(b.type==='action'){await post('/api/action',{type_id:b.type_id,motor:b.motor,p1:b.p1,p2:b.p2,p3:b.p3,repeat:2});if(programAbort)break;await delay(b.ms)}else if(b.type==='wait'){await delay(b.ms)}else if(b.type==='stop'){await post('/api/emergency-stop',{});if(programAbort)break;await delay(100)}if(programAbort)break
  }
  $('program_status').textContent=programAbort?'已停止':'运行完成';
 }catch(error){
  if(programAbort||PAGE_ID!==page){$('program_status').textContent='已停止'}
  else{programAbort=true;$('program_status').textContent=`运行失败：${error.message||error}`;try{await post('/api/emergency-stop',{},true)}catch(_stopError){}}
 }
 finally{$('program_run').disabled=false;document.querySelectorAll('.program-block').forEach(x=>x.classList.remove('program-running'))}
}
async function stopProgram(){programAbort=true;if(typeof swerveStopAll==='function')swerveStopAll(false);$('program_status').textContent='正在停止…';try{await post('/api/emergency-stop',{});$('program_status').textContent='已停止'}catch(error){$('program_status').textContent=`停止请求失败：${error.message||error}`}}
let xiState=null,xiHistory=[],xiTestAbort=false,xiTestRunning=false,xiKeepaliveActive=false,xiKeepaliveCmdId=0,xiKeepaliveInFlight=false;
async function xiDelay(ms){let remaining=Math.max(0,Math.min(3600000,Number(ms)||0));while(remaining>0&&!xiTestAbort){const step=Math.min(remaining,50);await new Promise(resolve=>setTimeout(resolve,step));remaining-=step}}
async function xiSendKeepalive(){if(!xiKeepaliveActive||document.hidden||xiKeepaliveInFlight)return;xiKeepaliveInFlight=true;try{await post('/api/xiaomi/keepalive',{command_id:xiKeepaliveCmdId},true)}catch(_error){}finally{xiKeepaliveInFlight=false}}
let motionKeepaliveActive=false,motionKeepaliveCmdId=0,motionKeepaliveInFlight=false;
async function motionSendKeepalive(){if(!motionKeepaliveActive||document.hidden||motionKeepaliveInFlight)return;motionKeepaliveInFlight=true;try{await post('/api/motion/keepalive',{command_id:motionKeepaliveCmdId},true)}catch(_error){}finally{motionKeepaliveInFlight=false}}
function xiData(op){return {op,node:val('xi_node'),motor_timeout_ms:val('xi_timeout'),confirmed:$('xi_confirm').checked,current_limit:val('xi_current_limit'),speed_limit:val('xi_speed_limit'),speed:val('xi_speed'),position:val('xi_position'),max_speed:val('xi_vmax'),accel:val('xi_accel')}}
async function xiSend(op){const result=await post('/api/xiaomi',xiData(op));return result.command_id}
function xiSpeed(speed){$('xi_speed').value=speed;return xiSend('speed')}
function xiPlot(id,key,flag){const c=$(id),ctx=c.getContext('2d'),rows=xiHistory.filter(r=>r.valid_flags&flag).slice(-250);ctx.clearRect(0,0,c.width,c.height);if(rows.length<2)return;let low=Math.min(...rows.map(r=>r[key])),high=Math.max(...rows.map(r=>r[key]));if(high-low<.01){high+=.05;low-=.05}ctx.fillStyle='#526174';ctx.font='12px sans-serif';ctx.fillText(high.toFixed(3),5,14);ctx.fillText(low.toFixed(3),5,c.height-5);ctx.strokeStyle='#1677c8';ctx.beginPath();const t0=rows[0].t,dt=Math.max(.001,rows[rows.length-1].t-t0);rows.forEach((r,i)=>{const x=50+(c.width-60)*(r.t-t0)/dt,y=20+(c.height-40)*(high-r[key])/(high-low);i?ctx.lineTo(x,y):ctx.moveTo(x,y)});ctx.stroke()}
function xiRender(s){xiState=s;xiHistory=s.xiaomi_history||[];const l=s.feedback&&s.feedback.xiaomi_limits;const limitFresh=l&&l.valid&&s.rx_age!==null&&s.rx_age<=.5;const geometry=s.feedback&&s.feedback.xiaomi_vesc;$('xi_pairs').value=geometry?geometry.pole_pairs:21;$('xi_gear').value=geometry?geometry.gear_ratio_milli/1000:9;$('xi_limits').textContent=l?`${l.status_text} · 命令 ${l.command_id}\n结果：${l.error_text}\n电机回读电流上限：${limitFresh?(l.current_ma/1000).toFixed(3)+' A':'--'}\n输出轴正向 / 反向速度上限：${limitFresh?(l.max_speed_mrad_s/1000).toFixed(3)+' / '+(l.min_speed_mrad_s/1000).toFixed(3)+' rad/s':'--'}\n实际极对数 / 减速比：${l.pole_pairs} / ${l.gear_ratio_milli/1000}\n配置已接收：${l.reserved} 字节（完整配置 438 字节）\n配置回读年龄：${limitFresh?l.age_ms+' ms':'--'}\n写入使用电机 Flash；此处显示设备回读值，不是输入框目标值。`:(s.feedback?'当前固件未提供小米 VESC 配置反馈':'尚未收到主控反馈，请先连接主控');const x=s.feedback&&s.feedback.xiaomi_vesc;if(!x){$('xi_feedback').textContent=s.feedback?'当前固件未提供小米 VESC 数据；请通过原来的网页升级主控。':'尚未收到主控反馈，请先连接主控。';return}const valid=(flag,value)=>s.rx_age!==null&&s.rx_age<=.5&&(x.valid_flags&flag)?value:'--（无效或过期）';$('xi_feedback').textContent=`协议选择：${x.state_text} / CAN2 ID ${x.node}\n命令 ${x.command_id} · ${s.xiaomi_delivery}\n保护：${x.error_text}；电机故障 ${valid(8,x.fault)}\n位置 ${valid(2,x.position_rad.toFixed(4))} rad（${valid(2,(x.position_rad*180/Math.PI).toFixed(2))}°）\n速度 ${valid(1,x.speed_rad_s.toFixed(4))} rad/s；目标 ${x.target.toFixed(4)} ${x.state===2?'rad/s':'rad'}\n位置误差 ${x.state===3?valid(2,(x.target-x.position_rad).toFixed(4)):'--'} rad\n相电流 ${valid(1,x.current_a.toFixed(2))} A；电压 ${valid(2,x.voltage_v.toFixed(2))} V\n驱动温度 ${valid(4,x.fet_c.toFixed(1))}°C；电机温度 ${valid(4,x.motor_c.toFixed(1))}°C\n数据年龄：速度 ${x.speed_age_ms} / 位置 ${x.position_age_ms} / 故障 ${x.fault_age_ms} ms\nCAN TX ${x.tx_count} · 失败 ${x.tx_failures} · RX ${x.rx_count}\n配置：极对数 ${x.pole_pairs}，减速比 ${x.gear_ratio_milli/1000}，电机超时 ${x.motor_timeout_ms} ms`;xiPlot('xi_position_plot','position_rad',2);xiPlot('xi_speed_plot','speed_rad_s',1)}
async function xiExport(){let rows=xiHistory;try{const res=await apiRequest('/api/xiaomi/history',{},true);if(Array.isArray(res.history)&&res.history.length)rows=res.history}catch(_error){}if(!rows.length)return alert('尚无反馈数据');const keys=['t','node','state','command_id','valid_flags','position_rad','speed_rad_s','target','current_a','voltage_v','fault','error','speed_age_ms','position_age_ms','fault_age_ms','tx_count','tx_failures'];const text=[keys.join(','),...rows.map(r=>keys.map(k=>r[k]).join(','))].join('\n');const url=URL.createObjectURL(new Blob(['\ufeff'+text],{type:'text/csv;charset=utf-8'}));const a=document.createElement('a');a.href=url;a.download='xiaomi-vesc-feedback.csv';a.click();URL.revokeObjectURL(url)}
function xiCheck(id){if(xiTestAbort)throw Error('测试已取消');const x=xiState&&xiState.feedback&&xiState.feedback.xiaomi_vesc;if(!x||xiState.rx_age===null||xiState.rx_age>.5)throw Error('主控反馈过期');if(x.fault||x.error)throw Error(x.error_text||'电机故障');if(x.command_id===id&&(x.state===4||x.state===5))throw Error('电机已进入保护停止');return x}
async function xiHold(id,ms){const until=Date.now()+ms;let accepted=false;while(Date.now()<until){await xiDelay(100);const x=xiCheck(id);if(x.command_id===id)accepted=true}if(!accepted)throw Error('MCU 未确认测试命令')}
async function xiArrive(id,target,timeout){const until=Date.now()+timeout;let settled=0;while(Date.now()<until){await xiDelay(100);const x=xiCheck(id);if(x.command_id===id&&x.state===3&&(x.valid_flags&3)===3&&Math.abs(x.position_rad-target)<.05&&Math.abs(x.speed_rad_s)<.1){if(!settled)settled=Date.now();if(Date.now()-settled>=500)return}else settled=0}throw Error('轨迹到位超时')}
async function xiTest(kind){if(xiTestRunning)return;const page=PAGE_ID;xiTestRunning=true;xiTestAbort=false;$('xi_test_status').textContent='测试进行中…';let result='测试完成';try{if(kind==='speed'){const a=await xiSpeed(.5);await xiHold(a,2000);const b=await xiSpeed(-.5);await xiHold(b,2000)}else{const start=xiState&&xiState.feedback&&xiState.feedback.xiaomi_vesc;if(!start||(start.valid_flags&2)===0)throw Error('没有有效的多圈位置');const base=start.position_rad,delta=kind==='multiturn'?6*Math.PI:Math.PI/2;const timeout=Math.min(180000,Math.max(15000,(delta/Math.max(.001,val('xi_vmax'))+2*val('xi_vmax')/Math.max(.001,val('xi_accel'))+5)*1000));$('xi_position').value=base+delta;const a=await xiSend('trajectory');await xiArrive(a,base+delta,timeout);$('xi_position').value=base;const b=await xiSend('trajectory');await xiArrive(b,base,timeout)}}catch(error){result=`测试未通过：${error.message||error}`}finally{if(!pageReleased&&PAGE_ID===page){try{await xiSend('stop')}catch(_error){result+='；停止请求失败，已停止网页续租'}}xiTestAbort=true;xiTestRunning=false;$('xi_test_status').textContent=result}}
async function xiCancelTest(){xiTestAbort=true;await xiSend('stop');$('xi_test_status').textContent='已请求停止测试'}
function stopAllOnHide(){programAbort=true;if(typeof swerveStopAll==='function')swerveStopAll(false);revokeKeepalives();xiTestAbort=true;pageReleased=true;const runBtn=$('program_run'),statusEl=$('program_status');if(runBtn&&runBtn.disabled&&statusEl)statusEl.textContent='已停止';post('/api/page-stop',{},true).catch(()=>{})}
function restorePageSession(){if(pageReleased&&!document.hidden){PAGE_ID=newPageId();pageReleased=false}}
document.addEventListener('visibilitychange',()=>{if(document.hidden)stopAllOnHide();else restorePageSession()});
window.addEventListener('pagehide',stopAllOnHide);
window.addEventListener('pageshow',restorePageSession);

function fmtPe4(level){if(level===0)return '检测到物体 (0)';if(level===1)return '空闲 (1)';return '未上报'}
function fmtFeedback(f){if(!f)return '尚未收到反馈'; const pc3=Number(f.pc3)===1?'高电平 (1)':'低电平 (0)'; const pd13=Number(f.pd13)===1?'高电平 (1)':'低电平 (0)'; return `seq=${f.seq} status=${SYSTEM_STATE_TEXT[f.status]??f.status}
协议 v${f.protocol_version} / TLV ${f.tlv_count} 项
固件版本: ${f.firmware_version}  板型: ${f.firmware_board_id}
控制频率: ${f.rate_valid?f.control_hz+' Hz':'测量中'}（目标 ${f.target_control_hz} Hz）  UDP反馈: ${f.rate_valid?f.feedback_hz+' Hz':'测量中'}
PC3 数字输入: ${pc3}  原下游光电（F407 PD13 / H750 PE4）: ${pd13}  PE4 光电: ${fmtPe4(f.pe4)}
CAN1关节: ${f.joint0}, ${f.joint1}, ${f.joint2}  升降高度: ${f.lift_height_mm}mm
M0601C 在线: ${f.m0601_scan?(f.m0601_scan.online_ids.length?f.m0601_scan.motors.filter(m=>m.online).map(m=>`ID${m.id}(${m.speed_rpm}/${m.target_rpm}rpm, ${m.hz}Hz)`).join(', '):'无在线电机（扫描 ID 1–8）'):f.m0601.map(x=>`ID${x.id}:${x.hz}Hz/${x.state}`).join(', ')}
M0603A: turns=${f.m0603_turns}, pos=${f.m0603_position_raw}, fault=${f.m0603_fault}
${f.m0603_detail?`M0603A 速度=${f.m0603_detail.speed_rpm} RPM, 电流raw=${f.m0603_detail.current_raw}, 温度=${f.m0603_detail.temperature_c}°C, 反馈=${f.m0603_detail.feedback_hz}Hz, 速度反馈年龄=${f.m0603_detail.drive_age_ms}ms (${f.m0603_detail.drive_fresh?'新鲜':'无效/过期'})`:'M0603A 扩展反馈：旧固件未提供'}
${f.control_diag?`控制最大耗时=${f.control_diag.max_control_us}us, 超周期=${f.control_diag.control_overruns}, 反馈丢弃=${f.control_diag.feedback_drops}`:''}
${f.action_status?`MCU动作队列=${f.action_status.queue_depth}, 接收=${f.action_status.accepted}, 已分发=${f.action_status.dispatched}, 拒绝=${f.action_status.rejected}`:''}
AK60: ${f.ak60.map(x=>`ID${x.id}: pos_raw=${x.position_raw}, ${x.hz}Hz/${x.state}`).join(', ')}
M0601C: ${f.m0601.map(x=>`ID${x.id}:${x.hz}Hz/${x.state}`).join(', ')}
M0603A通信: ${f.m0603.map(x=>`ID${x.id}:${x.state}`).join(', ')}
首个故障: ${f.fault}`;}
function fmtImu(i){if(!i)return '尚未收到 IMU 数据';if(i.kind==='raw'){const ext=i.diag_version?`\n初始化状态: ${i.init_status===0?'HAL_OK':'HAL错误 '+i.init_status}  接收挂接失败: ${i.rx_arm_failures}\nUSART1中断次数: ${i.irq_count}  PA10当前电平: ${i.pa10_level?'高':'低'}\nSR当前/最近IRQ: 0x${i.usart_sr.toString(16).padStart(8,'0')} / 0x${i.irq_last_sr.toString(16).padStart(8,'0')}\nCR1: 0x${i.usart_cr1.toString(16).padStart(8,'0')}  BRR: 0x${i.usart_brr.toString(16).padStart(8,'0')}\nHAL ErrorCode: 0x${i.hal_error_code.toString(16)}  RxState/GState: 0x${i.hal_rx_state.toString(16)}/0x${i.hal_g_state.toString(16)}`:'';return `USART1 原始数据诊断\nUDP块序号: ${i.seq}  本块: ${i.chunk_len} 字节\nUART累计接收: ${i.rx_total} 字节\n环形缓冲丢弃: ${i.rx_dropped} 字节\nUART错误: ${i.uart_errors}${ext}\n\n最近原始字节（最多256字节）:\n${i.recent_hex||i.chunk_hex}`;}return `seq=${i.seq}  状态=${i.status}\nPTP 时间: ${i.ptp_time_ns} ns\n时间戳来源: ${i.timestamp_source}\nPTP 锁定: ${i.ptp_locked?'是':'否（时间可能尚未被主时钟校正）'}\n陀螺仪 raw: ${i.gyro_raw.join(', ')}\n陀螺仪 dps: ${i.gyro_dps.join(', ')}\n加速度 raw: ${i.accel_raw.join(', ')}\n加速度 mG: ${i.accel_mg.join(', ')}`;}
const SYSTEM_STATE_TEXT={0:'BOOT',1:'NETWORK_READY',2:'DEVICE_CHECK',3:'READY',4:'ACTIVE',5:'FAULT',6:'ESTOP',7:'UPDATE'};
const MODE_TEXT={idle:'未连接',starting:'连接中',running:'已连接/发送',updating:'固件升级中',error:'连接错误'};
async function poll(){
 try{
  const motionRevision=motionKeepaliveRevision,xiRevision=xiKeepaliveRevision;
  const s=await apiRequest('/api/state',{},true),fw=s.firmware;
  lastFullState=s;
  if(xiRevision===xiKeepaliveRevision&&(!s.xiaomi_active||Number(s.xiaomi_command_id||0)!==xiKeepaliveCmdId))xiKeepaliveActive=false;
  if(xiKeepaliveActive&&!document.hidden)void xiSendKeepalive();
  if(motionRevision===motionKeepaliveRevision&&(!s.motion_active||Number(s.motion_command_id||0)!==motionKeepaliveCmdId))motionKeepaliveActive=false;
  if(motionKeepaliveActive&&!document.hidden)void motionSendKeepalive();
  xiRender(s);
  const feedback=s.feedback_fresh?s.feedback:null;
  if(typeof m0601Render==='function')m0601Render(feedback);
  if(typeof ak60Render==='function')ak60Render(feedback);
  if(typeof diagRender==='function')diagRender(feedback);
  if(typeof swerveOnFeedback==='function')swerveOnFeedback(feedback);
  const stale=Boolean(s.feedback&&!feedback),unavailable=stale?'过期':'未知';
  $('run').textContent=`${MODE_TEXT[s.controller_mode]||s.controller_mode} · 队列 ${s.action_queue_depth||0}`;$('firmware').textContent=s.feedback?`固件 ${s.feedback.firmware_version}`:'固件版本 --';$('tx').textContent='TX '+s.tx_total;$('rx').textContent='RX '+s.rx_valid+' 无效 '+s.rx_invalid;$('rate').textContent=feedback&&feedback.rate_valid?`控制 ${feedback.control_hz}Hz / UDP ${feedback.feedback_hz}Hz`:'控制频率未确认';$('vel').textContent='M0601C 在线: '+(feedback&&feedback.m0601_scan?(feedback.m0601_scan.online_ids.length?feedback.m0601_scan.online_ids.map(id=>'ID'+id).join(','):'无'):unavailable);
  $('pc3').textContent='PC3 '+(feedback?(feedback.pc3===1?'高 (1)':'低 (0)'):unavailable);
  $('pd3').textContent='下游光电 '+(feedback?(feedback.pd13===1?'高 (1)':'低 (0)'):unavailable);
  $('pe4').textContent='PE4 '+(stale?'过期':fmtPe4(feedback?.pe4));
  $('feedback').textContent=stale?'控制板反馈已过期':fmtFeedback(feedback);
  $('imu_state').textContent=s.imu&&s.imu.kind==='raw'?`IMU RAW ${s.imu.rx_total}B 错误${s.imu.uart_errors}`:`IMU ${s.imu_rx_valid} ${s.imu&&s.imu.ptp_locked?'PTP锁定':'未锁定'}`;$('imu').textContent=fmtImu(s.imu);$('logs').textContent=s.logs.join('\n');if(s.config)$('config_line').textContent=`status=${s.config.status_text} fw=${s.config.fw_version} loop=0x${s.config.loop_enable_mask.toString(16)} timeout=${s.config.cmd_timeout_ms}ms`;
  if(fw){$('firmware_progress').value=fw.progress||0;$('firmware_status').textContent=`${fw.progress||0}%  ${fw.message||''}`;$('firmware_meta').textContent=`${fw.filename||''}  ${fw.size||0} 字节  ${fw.crc32||''}  | F407/H750升级服务 UDP 55156`;$('firmware_start').disabled=Boolean(fw.running)}
 }catch(_error){$('run').textContent='网页服务连接失败'}
 setTimeout(poll,250)
}poll();setInterval(xiSendKeepalive,350);setInterval(motionSendKeepalive,350);
restoreTab();
loadProgram();

/* --- AK60 在线遥测与实时波形 (TLV 0x1012) --- */
let ak60AutoPicked=false,lastFullState=null;
const ak60Hist=[],m0601Hist=[];
function drawMiniDualPlot(canvasId,rows,k1,min1,max1,k2,min2,max2,ref2,k3){
 const c=$(canvasId);if(!c||!c.getContext)return;
 const ctx=c.getContext('2d'),w=c.width,h=c.height;
 ctx.clearRect(0,0,w,h);
 ctx.strokeStyle='#e2e8f0';ctx.lineWidth=1;
 for(let y=25;y<h;y+=30){ctx.beginPath();ctx.moveTo(42,y);ctx.lineTo(w-8,y);ctx.stroke()}
 if(rows.length<2){ctx.fillStyle='#64748b';ctx.font='12px sans-serif';ctx.fillText('等待实时采样数据…',50,h/2);return}
 const mapX=i=>44+(w-54)*i/Math.max(1,rows.length-1);
 const mapY=(v,lo,hi)=>12+(h-24)*(1-Math.max(0,Math.min(1,(v-lo)/Math.max(1e-6,hi-lo))));
 if(ref2!==null){
  const ry=mapY(ref2,min2,max2);
  ctx.strokeStyle='#ef4444';ctx.setLineDash([5,4]);ctx.lineWidth=1.5;
  ctx.beginPath();ctx.moveTo(44,ry);ctx.lineTo(w-10,ry);ctx.stroke();ctx.setLineDash([]);
 }
 if(k3){
  ctx.strokeStyle='#94a3b8';ctx.setLineDash([4,3]);ctx.lineWidth=1.5;ctx.beginPath();
  rows.forEach((r,i)=>{const x=mapX(i),y=mapY(r[k3],min1,max1);i?ctx.lineTo(x,y):ctx.moveTo(x,y)});ctx.stroke();ctx.setLineDash([]);
 }
 ctx.strokeStyle='#0284c7';ctx.lineWidth=2;ctx.beginPath();
 rows.forEach((r,i)=>{const x=mapX(i),y=mapY(r[k1],min1,max1);i?ctx.lineTo(x,y):ctx.moveTo(x,y)});ctx.stroke();
 ctx.strokeStyle='#ea580c';ctx.lineWidth=1.8;ctx.beginPath();
 rows.forEach((r,i)=>{const x=mapX(i),y=mapY(r[k2],min2,max2);i?ctx.lineTo(x,y):ctx.moveTo(x,y)});ctx.stroke();
 const last=rows[rows.length-1];
 ctx.fillStyle='#0284c7';ctx.font='11px monospace';ctx.fillText(`${k1}:${last[k1]}`,4,14);
 ctx.fillStyle='#ea580c';ctx.fillText(`${k2}:${last[k2]}`,4,h-6);
}
function ak60Render(feedback){
 const bar=$('ak60_online_bar'),live=$('ak60_live');
 if(!bar||!live)return;
 const scan=feedback&&feedback.ak60_scan;
 if(!scan){bar.innerHTML='<span class="small">等待主控 AK60 扫描反馈…</span>';live.textContent=feedback?'当前固件未提供 AK60 扫描反馈':'尚未收到主控反馈，请先连接主控。';return}
 const online=scan.motors.filter(m=>m.online);
 if(!online.length){
  bar.innerHTML='<span class="small">未检测到在线 AK60（点击“一键扫描在线 AK60”唤醒 MIT 回包）</span>';
  live.textContent='CAN2 当前无在线 AK60 电机。';
  return;
 }
 if(!ak60AutoPicked){$('ak60_id').value=online[0].id;ak60AutoPicked=true}
 const curId=val('ak60_id');
 bar.innerHTML=online.map(m=>`<button class="${m.id===curId?'primary':''}" onclick="setAk60Id(${m.id})">在线 ID ${m.id} (pos ${m.pos_raw} · ${m.hz}Hz)</button>`).join('');
 live.textContent=online.map(m=>`ID ${m.id}: pos_raw=${m.pos_raw}  电流raw=${m.current_raw}  温度=${m.temp_c}°C  错误=0x${m.error.toString(16)}  使能=${m.armed?'是':'否'}  ${m.hz}Hz`).join('\n');
 const sel=scan.motors.find(m=>m.id===curId&&m.online)||online[0];
 if(sel){
  ak60Hist.push({pos:sel.pos_raw,cur:sel.current_raw});
  if(ak60Hist.length>120)ak60Hist.shift();
  drawMiniDualPlot('ak60_plot',ak60Hist,'pos',0,65535,'cur',0,4095,2300,null);
 }
}

/* --- 板级总线与掉线诊断总览 (TLV 0x1013 + HEALTH/STACK/CTRL) --- */
const CAN_LEC_TEXT={0:'无',1:'位填充错(Stuff)',2:'格式错(Form)',3:'无应答(ACK—未接电机/断电)',4:'显性位错(Bit1)',5:'隐性位错(Bit0)',6:'CRC错',7:'未更新'};
function decodeCanEsr(esr,boardId){
 const isH7=String(boardId||'').includes('H750')||Number(boardId)===0x48373530;
 if(isH7){
  const tec=esr&0xFF,rec=(esr>>>8)&0x7F,psr=(esr>>>16)&0xFFFF;
  const lec=psr&0x07,ew=(psr&0x20)!==0,ep=(psr&0x40)!==0,bo=(psr&0x80)!==0;
  return {bo,ep,ew,tec,rec,lec,lecText:CAN_LEC_TEXT[lec]||`0x${lec.toString(16)}`,arch:'FDCAN(H750)'};
 }
 const bo=(esr&0x04)!==0,ep=(esr&0x02)!==0,ew=(esr&0x01)!==0,lec=(esr>>>4)&0x07;
 const tec=(esr>>>16)&0xFF,rec=(esr>>>24)&0xFF;
 return {bo,ep,ew,tec,rec,lec,lecText:CAN_LEC_TEXT[lec]||`0x${lec.toString(16)}`,arch:'bxCAN(F407)'};
}
function decodeResetReason(r){
 const flags=[];
 if(r&0x01)flags.push('独立看门狗(IWDG)');if(r&0x02)flags.push('窗口看门狗(WWDG)');
 if(r&0x04)flags.push('软件复位(SFTRST)');if(r&0x08)flags.push('上电复位(POR)');
 if(r&0x10)flags.push('按键/NRST复位(PIN)');if(r&0x20)flags.push('欠压复位(BOR)');
 return flags.length?flags.join(' + '):`0x${(Number(r)||0).toString(16)}`;
}
function decodeAx12Errors(m){
 const e=[];
 if(m&0x01)e.push('输入电压异常');if(m&0x02)e.push('角度超限');if(m&0x04)e.push('过温');
 if(m&0x08)e.push('参数超范围');if(m&0x10)e.push('校验错');if(m&0x20)e.push('过载');if(m&0x40)e.push('非法指令');
 return e.length?e.join('、'):'无';
}
function exportDiagReport(){
 const payload={exported_at:new Date().toISOString(),state:lastFullState};
 const url=URL.createObjectURL(new Blob([JSON.stringify(payload,null,2)],{type:'application/json;charset=utf-8'}));
 const a=document.createElement('a');a.href=url;a.download=`ethctl-diag-${Date.now()}.json`;a.click();URL.revokeObjectURL(url);
}
function diagRender(feedback){
 const sum=$('diag_summary'),grid=$('diag_bus_grid'),bgrid=$('diag_board_grid');
 if(!sum||!grid)return;
 if(!feedback){
  sum.className='gate-box blocked';
  sum.textContent='未收到控制板新鲜反馈：请检查网线连接、本机 IP (192.168.101.102) 与控制板供电。';
  grid.innerHTML='';if(bgrid)bgrid.innerHTML='';
  return;
 }
 const bh=feedback.bus_health||{can1_tx_fail:0,can2_tx_fail:0,can1_esr:0,can2_esr:0,uart3_err:0,uart3_crc_err:0,uart4_err:0,uart4_crc_err:0,uart6_err:0,m0603_online_ids:[],ubt_online_ids:[],ax12_online_ids:[],ax12_error_mask:0};
 const akOnline=(feedback.ak60_scan&&feedback.ak60_scan.online_ids)||[];
 const m1Online=(feedback.m0601_scan&&feedback.m0601_scan.online_ids)||[];
 const m3Online=bh.m0603_online_ids||[],ubtOnline=bh.ubt_online_ids||[],axOnline=bh.ax12_online_ids||[];
 const boardId=feedback.firmware_board_id||'';
 const c1=decodeCanEsr(bh.can1_esr||0,boardId),c2=decodeCanEsr(bh.can2_esr||0,boardId);
 const hints=[];
 if(c2.bo||c2.ep||bh.can2_tx_fail>0)hints.push(`CAN2(AK60) ${c2.bo?'Bus-Off':(c2.ep?'Error Passive':'TX失败')} [LEC:${c2.lecText}]`);
 if(bh.uart3_err>0||bh.uart3_crc_err>5)hints.push('USART3(M0601C) 帧错/CRC错：请检查 RS485 A/B 线序与共地');
 if(bh.uart4_err>0||bh.uart4_crc_err>5)hints.push('UART4(M0603A) 帧错/CRC错：请检查串口线序与 38400 波特率');
 if(c1.bo||c1.ep||bh.can1_tx_fail>0)hints.push(`CAN1(UBT) 异常 [LEC:${c1.lecText}]`);
 if(bh.uart6_err>0||bh.ax12_error_mask)hints.push(`USART6(AX12A) 错误=${bh.uart6_err} 报警=${decodeAx12Errors(bh.ax12_error_mask)}`);
 sum.className='gate-box '+(hints.length?'blocked':'ready');
 sum.textContent=hints.length?('发现异常：'+hints.join('；')):`全板通信正常 · AK60[${akOnline.join(',')||'无'}] M0601C[${m1Online.join(',')||'无'}] M0603A[${m3Online.join(',')||'无'}] UBT[${ubtOnline.join(',')||'无'}] AX12A[${axOnline.join(',')||'无'}]`;
 const card=(title,ok,badge,lines)=>`<div class="diag-card"><h4><span>${title}</span><span class="${ok?'badge-ok':'badge-err'}">${badge}</span></h4><div class="small">${lines.join('<br>')}</div></div>`;
 grid.innerHTML=[
  card(`CAN2 · AK60 MIT (${c2.arch})`,!c2.bo&&bh.can2_tx_fail===0,akOnline.length?`${akOnline.length} 台在线`:'无在线',[
   `在线 ID: ${akOnline.length?akOnline.map(i=>'ID'+i).join(', '):'无（点上方扫描）'}`,
   `TX失败: ${bh.can2_tx_fail} · TEC=${c2.tec} REC=${c2.rec}`,
   `LEC: ${c2.lecText}`+(c2.bo?' · <strong style="color:#b42318">Bus-Off!</strong>':'')
  ]),
  card('USART3 · M0601C (RS485)',bh.uart3_err===0&&bh.uart3_crc_err<10,m1Online.length?`${m1Online.length} 台在线`:'无在线',[
   `在线 ID: ${m1Online.length?m1Online.map(i=>'ID'+i).join(', '):'扫描中 (1–8)'}`,
   `HAL错误: ${bh.uart3_err} · CRC错误: ${bh.uart3_crc_err}`
  ]),
  card('UART4 · M0603A (自动探测)',bh.uart4_err===0&&bh.uart4_crc_err<10,m3Online.length?`${m3Online.length} 台在线`:'无在线',[
   `在线 ID: ${m3Online.length?m3Online.map(i=>'ID'+i).join(', '):'后台探测中 (1–8)'}`,
   `HAL错误: ${bh.uart4_err} · CRC错误: ${bh.uart4_crc_err}`
  ]),
  card(`CAN1 · UBT 舵机 (${c1.arch})`,!c1.bo&&bh.can1_tx_fail===0,ubtOnline.length?`${ubtOnline.length} 台在线`:(c1.bo?'Bus-Off':'就绪'),[
   `在线 ID: ${ubtOnline.length?ubtOnline.map(i=>'ID'+i).join(', '):'无 (1–8)'}`,
   `TX失败: ${bh.can1_tx_fail} · TEC=${c1.tec} REC=${c1.rec} · LEC:${c1.lecText}`
  ]),
  card('USART6 · AX12A 舵机',bh.uart6_err===0&&!bh.ax12_error_mask,axOnline.length?`${axOnline.length} 台在线`:(bh.uart6_err?'有通信错':'就绪'),[
   `在线 ID: ${axOnline.length?axOnline.map(i=>'ID'+i).join(', '):'点上方 PING 扫描'}`,
   `通信错误: ${bh.uart6_err} · 硬件报警: ${decodeAx12Errors(bh.ax12_error_mask)}`
  ])
 ].join('');
 if(bgrid){
  const cd=feedback.control_diag||{},ts=feedback.task_stack||{},bi=feedback.build_identity||{};
  const heapB=(Number(feedback.min_free_heap_div16)||0)*16;
  const stale=Number(feedback.stale_task_mask)||0;
  bgrid.innerHTML=[
   card('重启原因与版本',!(feedback.reset_reason&0x23),feedback.firmware_board_id||'--', [
    `固件: ${feedback.firmware_version} · Git: 0x${(Number(bi.git_hash)||0).toString(16)}`,
    `上次重启: ${decodeResetReason(feedback.reset_reason)} · 运行 ${(Number(feedback.uptime_ms||0)/1000).toFixed(1)}s`
   ]),
   card('RTOS 内存与任务栈',stale===0&&heapB>4096,stale?`卡死 0x${stale.toString(16)}`:'健康',[
    `历史最小堆余量: ${heapB} B · 任务数: ${ts.task_count||'--'}`,
    `最紧栈水位: ${ts.min_stack_words||'--'} words · 拒绝指令: ${feedback.control_reject_count||0}`
   ]),
   card('实时控制周期',!(cd.control_overruns>0),feedback.rate_valid?`${feedback.control_hz} Hz`:'测量中',[
    `最大单周期耗时: ${cd.max_control_us||0} us · 超周期: ${cd.control_overruns||0}`,
    `反馈丢弃: ${cd.feedback_drops||0} · 首个故障: ${feedback.fault||'无'}`
   ])
  ].join('');
 }
}

/* --- 上位机舵轮解算 + AK60 碰限位找零 + 2D 实时动画 --- */
const SW_MAX_RPM=200,SW_MAX_RATIO=0.8,SW_WHEEL_D=0.082,SW_WHEEL_CIRC=Math.PI*SW_WHEEL_D;
const SW_DIST_X=0.33,SW_DIST_Y=0.24,SW_RADIUS=Math.hypot(SW_DIST_X,SW_DIST_Y),SW_MAX_ALLOWED=SW_MAX_RPM*SW_MAX_RATIO;
const SW_AK60_COUNTS=16384;
const swState={pre1:0,pre4:0,vx:0,vy:0,wz:0,h1:0,h4:0,rpm1:0,rpm4:0,rev1:false,rev4:false,
 active:false,homing:false,homeAbort:false,timer:null,lastFb:null,phase1:0,phase4:0,lastAnimTs:0};

function swShortestTurn(heading,rpm,prev){
 let h=heading,r=rpm,rev=false;
 let diff=h-prev;
 while(diff>Math.PI)diff-=2*Math.PI;
 while(diff<-Math.PI)diff+=2*Math.PI;
 if(Math.abs(diff)>Math.PI/2){
  h=h>0?h-Math.PI:h+Math.PI;
  r=-r;rev=true;
 }
 return {h,r,rev};
}
function swerveCompute(vx,vy,wz){
 if(Math.abs(vx)<0.01&&Math.abs(vy)<0.01&&Math.abs(wz)<0.01){
  return {h1:swState.pre1,h4:swState.pre4,rpm1:0,rpm4:0,rev1:false,rev4:false};
 }
 const tanVel=wz*(SW_RADIUS/2);
 const xRpm=(vx*60)/SW_WHEEL_CIRC,yRpm=(-vy*60)/SW_WHEEL_CIRC,tanRpm=(tanVel*60)/SW_WHEEL_CIRC;
 const reqA=xRpm-tanRpm*(SW_DIST_Y/SW_RADIUS),reqB=xRpm+tanRpm*(SW_DIST_Y/SW_RADIUS);
 const reqC=yRpm-tanRpm*(SW_DIST_X/SW_RADIUS),reqD=yRpm+tanRpm*(SW_DIST_X/SW_RADIUS);
 let r1=Math.hypot(reqB,reqC),r4=Math.hypot(reqA,reqD);
 const mx=Math.max(r1,r4);
 if(mx>SW_MAX_ALLOWED){const s=SW_MAX_ALLOWED/mx;r1*=s;r4*=s}
 const rawH1=Math.atan2(reqC,reqB),rawH4=Math.atan2(reqD,reqA);
 const t1=swShortestTurn(rawH1,r1,swState.pre1),t4=swShortestTurn(rawH4,r4,swState.pre4);
 swState.pre1=t1.h;swState.pre4=t4.h;
 return {h1:t1.h,h4:t4.h,rpm1:t1.r,rpm4:t4.r,rev1:t1.rev,rev4:t4.rev};
}
function swerveIds(){
 return {akFr:Math.max(1,Math.min(8,val('sw_ak_fr'))),mFr:Math.max(1,Math.min(8,val('sw_m_fr'))),
         akBl:Math.max(1,Math.min(8,val('sw_ak_bl'))),mBl:Math.max(1,Math.min(8,val('sw_m_bl')))};
}
function swerveCheckOnline(fb){
 const ids=swerveIds();
 const akMap=new Map(((fb&&fb.ak60_scan&&fb.ak60_scan.motors)||[]).map(m=>[m.id,m]));
 const m1Map=new Map(((fb&&fb.m0601_scan&&fb.m0601_scan.motors)||[]).map(m=>[m.id,m]));
 const akFrOk=Boolean(akMap.get(ids.akFr)?.online),akBlOk=Boolean(akMap.get(ids.akBl)?.online);
 const mFrOk=Boolean(m1Map.get(ids.mFr)?.online),mBlOk=Boolean(m1Map.get(ids.mBl)?.online);
 const distinct=ids.akFr!==ids.akBl&&ids.mFr!==ids.mBl;
 return {ids,akFrOk,akBlOk,mFrOk,mBlOk,distinct,allOnline:Boolean(fb)&&distinct&&akFrOk&&akBlOk&&mFrOk&&mBlOk,akMap,m1Map};
}
function swerveUpdateGate(){
 const gate=$('swerve_gate'),badges=$('swerve_online_badges');
 if(!gate||!badges)return;
 const st=swerveCheckOnline(swState.lastFb);
 const b=(label,ok)=>`<span class="${ok?'badge-ok':'badge-err'}">${label}: ${ok?'在线':'掉线'}</span>`;
 badges.innerHTML=[b(`FR AK60 #${st.ids.akFr}`,st.akFrOk),b(`FR M0601 #${st.ids.mFr}`,st.mFrOk),
                   b(`BL AK60 #${st.ids.akBl}`,st.akBlOk),b(`BL M0601 #${st.ids.mBl}`,st.mBlOk)].join(' ');
 if(st.allOnline){
  gate.className='gate-box ready';
  gate.textContent=swState.active?'舵轮联动运行中：实时下发 AK60 航向角 (CMD 14) 与 M0601C 转速 (CMD 51)。':'全部 4 台电机在线！已解锁 AK60 碰限位找零与舵轮 vx/vy/wz 联动控制。';
 }else{
  gate.className='gate-box blocked';
  const miss=[];
  if(!st.distinct)miss.push('FR 与 BL 电机 ID 不能重复');
  if(!st.akFrOk)miss.push(`FR AK60 #${st.ids.akFr}`);
  if(!st.mFrOk)miss.push(`FR M0601 #${st.ids.mFr}`);
  if(!st.akBlOk)miss.push(`BL AK60 #${st.ids.akBl}`);
  if(!st.mBlOk)miss.push(`BL M0601 #${st.ids.mBl}`);
  gate.textContent=`舵轮联动已锁定（仅可预览动画）· 未就绪：${miss.join('、')}`;
  if(swState.active)swerveStopLinkage(true);
 }
 $('sw_home_btn').disabled=!st.allOnline||swState.homing||swState.active;
 $('sw_home_abort_btn').disabled=!swState.homing;
 $('sw_start_btn').disabled=!st.allOnline||swState.homing||swState.active;
 $('sw_stop_btn').disabled=!swState.active;
}
function swerveSyncInputs(){
 swState.vx=val('sw_vx');swState.vy=val('sw_vy');swState.wz=val('sw_wz');
 $('sw_vx_val').textContent=swState.vx.toFixed(2);
 $('sw_vy_val').textContent=swState.vy.toFixed(2);
 $('sw_wz_val').textContent=swState.wz.toFixed(2);
 const res=swerveCompute(swState.vx,swState.vy,swState.wz);
 Object.assign(swState,res);
 swerveUpdateTelemetry();
}
function swerveSetVel(vx,vy,wz){
 $('sw_vx').value=vx;$('sw_vy').value=vy;$('sw_wz').value=wz;
 swerveSyncInputs();
}
function swerveUpdateTelemetry(){
 const pre=$('swerve_telemetry');if(!pre)return;
 const st=swerveCheckOnline(swState.lastFb);
 const akFr=st.akMap.get(st.ids.akFr),akBl=st.akMap.get(st.ids.akBl);
 const mFr=st.m1Map.get(st.ids.mFr),mBl=st.m1Map.get(st.ids.mBl);
 const deg=r=>(r*180/Math.PI).toFixed(1)+'°';
 const zFr=val('sw_zero_fr'),zBl=val('sw_zero_bl');
 const measFr=akFr&&akFr.online?deg((akFr.pos_raw-zFr)*2*Math.PI/SW_AK60_COUNTS):'--';
 const measBl=akBl&&akBl.online?deg((akBl.pos_raw-zBl)*2*Math.PI/SW_AK60_COUNTS):'--';
 pre.textContent=`模式: ${swState.active?'实机联动下发中':(swState.homing?'航向找零中':'解算预览（未下发）')}
输入: vx=${swState.vx.toFixed(2)} m/s  vy=${swState.vy.toFixed(2)} m/s  wz=${swState.wz.toFixed(2)} rad/s
前右 (FR): 目标角=${deg(swState.h1)} (实测 ${measFr})  目标轮速=${swState.rpm1.toFixed(1)} rpm (实测 ${mFr&&mFr.online?mFr.speed_rpm:'--'})${swState.rev1?' [最短路径反转]':''}
后左 (BL): 目标角=${deg(swState.h4)} (实测 ${measBl})  目标轮速=${swState.rpm4.toFixed(1)} rpm (实测 ${mBl&&mBl.online?mBl.speed_rpm:'--'})${swState.rev4?' [最短路径反转]':''}`;
}
function swerveOnFeedback(fb){
 swState.lastFb=fb;
 swerveUpdateGate();
 swerveUpdateTelemetry();
}
async function swerveSleep(ms){
 const end=Date.now()+ms;
 while(Date.now()<end&&!swState.homeAbort)await new Promise(r=>setTimeout(r,25));
}
async function swerveHomeOne(id,label){
 const stEl=$('sw_home_status');
 stEl.textContent=`[${label} AK60 #${id}] 1/4 退出电机模式并重新使能…`;
 await post('/api/action',{type_id:16,motor:id,p1:0,p2:0,p3:0,repeat:2},true);
 await swerveSleep(80);if(swState.homeAbort)return false;
 await post('/api/action',{type_id:13,motor:id,p1:0,p2:0,p3:0,repeat:2},true);
 await swerveSleep(150);if(swState.homeAbort)return false;
 const start=Date.now();let hits=0,reached=false;
 while(!swState.homeAbort&&Date.now()-start<5000){
  const cur=swerveCheckOnline(swState.lastFb).akMap.get(id);
  if(!cur||!cur.online){stEl.textContent=`[${label} AK60 #${id}] 反馈掉线，找零中止`;break}
  await post('/api/action',{type_id:15,motor:id,p1:2248,p2:0,p3:800,repeat:1},true);
  hits=cur.current_raw>2300?hits+1:0;
  stEl.textContent=`[${label} AK60 #${id}] 2/4 慢速顶限位中… 电流=${cur.current_raw} (命中 ${hits}/3)`;
  if(hits>=3){reached=true;break}
  await swerveSleep(60);
 }
 await post('/api/action',{type_id:15,motor:id,p1:2048,p2:0,p3:200,repeat:2},true);
 if(!reached||swState.homeAbort)return false;
 await swerveSleep(120);if(swState.homeAbort)return false;
 stEl.textContent=`[${label} AK60 #${id}] 3/4 写入零点 (CMD 17)…`;
 for(let i=0;i<3&&!swState.homeAbort;i++){
  await post('/api/action',{type_id:17,motor:id,p1:0,p2:0,p3:0,repeat:2},true);
  await swerveSleep(60);
 }
 return !swState.homeAbort;
}
async function swerveHomeRun(){
 const st=swerveCheckOnline(swState.lastFb);
 if(!st.allOnline)return;
 swState.homing=true;swState.homeAbort=false;swerveUpdateGate();
 try{
  const okBl=await swerveHomeOne(st.ids.akBl,'后左 BL');
  const okFr=okBl?await swerveHomeOne(st.ids.akFr,'前右 FR'):false;
  $('sw_home_status').textContent=(okBl&&okFr)?'双航向碰限位找零完成！可启动舵轮联动控制。':(swState.homeAbort?'找零已中止':'找零未完成（超时或电机掉线）');
 }catch(err){$('sw_home_status').textContent='找零失败：'+(err.message||err)}
 finally{swState.homing=false;swerveUpdateGate()}
}
function swerveHomeAbort(){swState.homeAbort=true;$('sw_home_status').textContent='正在中止找零…'}
async function swerveTick(){
 if(!swState.active)return;
 const st=swerveCheckOnline(swState.lastFb);
 if(!st.allOnline){swerveStopLinkage(true);return}
 const res=swerveCompute(swState.vx,swState.vy,swState.wz);
 Object.assign(swState,res);
 const zFr=val('sw_zero_fr'),zBl=val('sw_zero_bl');
 const posFr=Math.max(0,Math.min(65535,Math.round(zFr+res.h1*SW_AK60_COUNTS/(2*Math.PI))));
 const posBl=Math.max(0,Math.min(65535,Math.round(zBl+res.h4*SW_AK60_COUNTS/(2*Math.PI))));
 const akFr=st.akMap.get(st.ids.akFr),akBl=st.akMap.get(st.ids.akBl);
 const errFr=akFr?Math.abs((akFr.pos_raw-posFr)*2*Math.PI/SW_AK60_COUNTS):9;
 const errBl=akBl?Math.abs((akBl.pos_raw-posBl)*2*Math.PI/SW_AK60_COUNTS):9;
 const ready=errFr<=0.25&&errBl<=0.25;
 const rpmFr=ready?Math.round(-res.rpm1):0,rpmBl=ready?Math.round(-res.rpm4):0;
 try{
  await post('/api/action',{type_id:14,motor:st.ids.akFr,p1:u16ToI16(posFr),p2:100,p3:500,repeat:1},true);
  await post('/api/action',{type_id:14,motor:st.ids.akBl,p1:u16ToI16(posBl),p2:100,p3:500,repeat:1},true);
  await post('/api/action',{type_id:51,motor:st.ids.mFr,p1:rpmFr,p2:0,p3:0,repeat:1},true);
  await post('/api/action',{type_id:51,motor:st.ids.mBl,p1:rpmBl,p2:0,p3:0,repeat:1},true);
 }catch(_e){swerveStopLinkage(false)}
}
async function swerveStartLinkage(){
 const st=swerveCheckOnline(swState.lastFb);
 if(!st.allOnline)return;
 swState.active=true;swerveUpdateGate();
 try{
  await post('/api/action',{type_id:13,motor:st.ids.akFr,p1:0,p2:0,p3:0,repeat:2},true);
  await post('/api/action',{type_id:13,motor:st.ids.akBl,p1:0,p2:0,p3:0,repeat:2},true);
 }catch(_e){}
 if(swState.timer)clearInterval(swState.timer);
 swState.timer=setInterval(()=>{void swerveTick()},80);
 void swerveTick();
}
function swerveStopLinkage(sendZero=true){
 swState.active=false;
 if(swState.timer){clearInterval(swState.timer);swState.timer=null}
 swerveSetVel(0,0,0);
 if(sendZero){
  const ids=swerveIds();
  post('/api/action',{type_id:51,motor:ids.mFr,p1:0,p2:0,p3:0,repeat:2},true).catch(()=>{});
  post('/api/action',{type_id:51,motor:ids.mBl,p1:0,p2:0,p3:0,repeat:2},true).catch(()=>{});
 }
 swerveUpdateGate();
}
function swerveStopAll(sendZero=true){swState.homeAbort=true;swerveStopLinkage(sendZero)}

function drawSwerveWheel(ctx,cx,cy,targetRad,measRad,rpm,phase,label,online){
 ctx.save();ctx.translate(cx,cy);
 /* 轮座圆环 */
 ctx.strokeStyle=online?'#22c55e':'#ef4444';ctx.lineWidth=2;
 ctx.beginPath();ctx.arc(0,0,34,0,Math.PI*2);ctx.stroke();
 /* 目标角虚线指示 */
 ctx.save();ctx.rotate(-targetRad);
 ctx.strokeStyle='#38bdf8';ctx.setLineDash([4,3]);ctx.lineWidth=2;
 ctx.strokeRect(-22,-11,44,22);ctx.setLineDash([]);
 /* 轮胎滚动条纹 */
 const color=rpm>=0?'#38bdf8':'#fb923c';
 ctx.fillStyle='rgba(56,189,248,0.16)';ctx.fillRect(-20,-9,40,18);
 ctx.strokeStyle=color;ctx.lineWidth=2;
 for(let x=-18;x<=18;x+=9){
  let ox=((x+phase)%36+36)%36-18;
  ctx.beginPath();ctx.moveTo(ox,-8);ctx.lineTo(ox,8);ctx.stroke();
 }
 /* 轮速矢量箭头 */
 if(Math.abs(rpm)>1){
  const len=Math.min(58,14+Math.abs(rpm)*0.26)*(rpm>=0?1:-1);
  ctx.strokeStyle=color;ctx.fillStyle=color;ctx.lineWidth=3;
  ctx.beginPath();ctx.moveTo(0,0);ctx.lineTo(len,0);ctx.stroke();
  const s=len>=0?1:-1;
  ctx.beginPath();ctx.moveTo(len,0);ctx.lineTo(len-8*s,-5);ctx.lineTo(len-8*s,5);ctx.closePath();ctx.fill();
 }
 ctx.restore();
 /* 实测角实线指针 */
 if(measRad!==null){
  ctx.save();ctx.rotate(-measRad);
  ctx.strokeStyle='#4ade80';ctx.lineWidth=2.5;
  ctx.beginPath();ctx.moveTo(-14,0);ctx.lineTo(24,0);ctx.stroke();
  ctx.restore();
 }
 ctx.fillStyle='#e2e8f0';ctx.font='bold 12px sans-serif';ctx.textAlign='center';
 ctx.fillText(label,0,-40);
 ctx.fillStyle='#94a3b8';ctx.font='11px monospace';
 ctx.fillText(`${(targetRad*180/Math.PI).toFixed(0)}° · ${rpm.toFixed(0)}rpm`,0,48);
 ctx.restore();
}
function drawSwerveCanvas(ts){
 const c=$('swerve_canvas');
 if(c&&c.getContext){
  const dt=swState.lastAnimTs?Math.min(0.05,(ts-swState.lastAnimTs)/1000):0.016;
  swState.lastAnimTs=ts;
  swState.phase1+=swState.rpm1*dt*1.2;
  swState.phase4+=swState.rpm4*dt*1.2;
  const ctx=c.getContext('2d'),w=c.width,h=c.height,cx=w/2,cy=h/2;
  ctx.clearRect(0,0,w,h);
  /* 背景网格 */
  ctx.strokeStyle='#1e293b';ctx.lineWidth=1;
  for(let x=0;x<w;x+=26){ctx.beginPath();ctx.moveTo(x,0);ctx.lineTo(x,h);ctx.stroke()}
  for(let y=0;y<h;y+=26){ctx.beginPath();ctx.moveTo(0,y);ctx.lineTo(w,y);ctx.stroke()}
  /* 底盘轮廓 (X向前=向上, Y向左=向左) */
  const bw=170,bh=130;
  ctx.strokeStyle='#64748b';ctx.fillStyle='rgba(30,41,59,0.75)';ctx.lineWidth=2;
  ctx.fillRect(cx-bw/2,cy-bh/2,bw,bh);ctx.strokeRect(cx-bw/2,cy-bh/2,bw,bh);
  /* 车头方向 (+X 向上) */
  ctx.fillStyle='#94a3b8';ctx.font='bold 12px sans-serif';ctx.textAlign='center';
  ctx.fillText('▲ 车头 (+X)',cx,cy-bh/2-12);
  /* 底盘合速度矢量 */
  if(Math.hypot(swState.vx,swState.vy)>0.01){
   const vxPx=-swState.vy*85,vyPx=-swState.vx*85;
   ctx.strokeStyle='#facc15';ctx.lineWidth=3;
   ctx.beginPath();ctx.moveTo(cx,cy);ctx.lineTo(cx+vxPx,cy+vyPx);ctx.stroke();
  }
  /* 自旋 wz 弧形箭头 */
  if(Math.abs(swState.wz)>0.02){
   ctx.strokeStyle='#c084fc';ctx.lineWidth=3;
   ctx.beginPath();ctx.arc(cx,cy,28,-Math.PI/2,-Math.PI/2-swState.wz*0.6,swState.wz>0);ctx.stroke();
  }
  const st=swerveCheckOnline(swState.lastFb);
  const akFr=st.akMap.get(st.ids.akFr),akBl=st.akMap.get(st.ids.akBl);
  const zFr=val('sw_zero_fr'),zBl=val('sw_zero_bl');
  const mFrRad=akFr&&akFr.online?((akFr.pos_raw-zFr)*2*Math.PI/SW_AK60_COUNTS):null;
  const mBlRad=akBl&&akBl.online?((akBl.pos_raw-zBl)*2*Math.PI/SW_AK60_COUNTS):null;
  /* 画布中 +X 朝上，所以角度偏移 +PI/2 */
  drawSwerveWheel(ctx,cx+bw/2,cy-bh/2,swState.h1+Math.PI/2,mFrRad===null?null:mFrRad+Math.PI/2,swState.rpm1,swState.phase1,`FR (AK#${st.ids.akFr}/M#${st.ids.mFr})`,st.akFrOk&&st.mFrOk);
  drawSwerveWheel(ctx,cx-bw/2,cy+bh/2,swState.h4+Math.PI/2,mBlRad===null?null:mBlRad+Math.PI/2,swState.rpm4,swState.phase4,`BL (AK#${st.ids.akBl}/M#${st.ids.mBl})`,st.akBlOk&&st.mBlOk);
 }
 if(typeof requestAnimationFrame==='function')requestAnimationFrame(drawSwerveCanvas);
}
if(typeof requestAnimationFrame==='function')requestAnimationFrame(drawSwerveCanvas);
</script>
</body></html>
"""


controller = MotorController()


class Handler(BaseHTTPRequestHandler):
    def setup(self) -> None:
        super().setup()
        self.connection.settimeout(10.0)

    def log_message(self, _fmt: str, *_args: Any) -> None:
        return

    def valid_host(self) -> bool:
        host = self.headers.get("Host", "")
        port = self.server.server_address[1]
        return host in {f"127.0.0.1:{port}", f"localhost:{port}"}

    def authorize_api(self) -> bool:
        if not self.valid_host():
            self.send_json({"ok": False, "error": "无效的请求主机"}, status=403)
            return False
        try:
            if not ipaddress.ip_address(self.client_address[0]).is_loopback:
                self.send_json({"ok": False, "error": "仅允许本机访问"}, status=403)
                return False
        except ValueError:
            self.send_json({"ok": False, "error": "无效的客户端地址"}, status=403)
            return False
        if not secrets.compare_digest(self.headers.get("X-Session-Token", ""), SESSION_TOKEN):
            self.send_json({"ok": False, "error": "会话令牌无效，请刷新页面"}, status=403)
            return False
        origin = self.headers.get("Origin")
        if origin and origin != f"http://{self.headers.get('Host')}":
            self.send_json({"ok": False, "error": "拒绝跨站控制请求"}, status=403)
            return False
        return True

    def do_GET(self) -> None:
        if self.path == "/" or self.path.startswith("/index"):
            if not self.valid_host():
                self.send_error(403)
                return
            page = HTML.replace("__SESSION_TOKEN__", SESSION_TOKEN)
            self.send_bytes(page.encode("utf-8"), "text/html; charset=utf-8")
        elif self.path == "/api/state":
            if not self.authorize_api():
                return
            self.send_json(controller.state())
        elif self.path == "/api/xiaomi/history":
            if not self.authorize_api():
                return
            self.send_json({"ok": True, "history": controller.xiaomi_full_history()})
        else:
            self.send_error(404)

    def do_POST(self) -> None:
        try:
            if not self.authorize_api():
                return
            if self.path == "/api/firmware":
                if self.headers.get_content_type() != "application/octet-stream":
                    raise ValueError("固件请求类型必须是 application/octet-stream")
                length = int(self.headers.get("Content-Length", "0"))
                if not 0 < length <= fwup.MAX_IMAGE_SIZE:
                    raise ValueError("固件请求大小无效")
                filename = unquote(self.headers.get("X-Filename", "ethctl.bin"))
                filename = filename.replace("\\", "/").rsplit("/", 1)[-1][:128] or "ethctl.bin"
                controller.start_firmware_update(self.rfile.read(length), filename)
                self.send_json({"ok": True})
                return
            if self.headers.get_content_type() != "application/json":
                raise ValueError("控制请求类型必须是 application/json")
            data = self.read_json()
            client_id = (self.headers.get("X-Client-Id") or str(data.get("client_id") or "")).strip()[:128]
            if self.path == "/api/connect":
                controller.start(data)
                self.send_json({"ok": True})
            elif self.path == "/api/stop":
                controller.stop()
                self.send_json({"ok": True})
            elif self.path == "/api/velocity":
                with controller.lock:
                    command_id = controller.set_velocity(data.get("vx", 0), data.get("vy", 0), data.get("wz", 0), owner=client_id)
                    active = controller.motion_active and controller.motion_owner == client_id
                    reply = controller._command_reply_locked(command_id, "motion_active", active)
                self.send_json(reply)
            elif self.path == "/api/motion/keepalive":
                controller.motion_keepalive(data.get("command_id"), owner=client_id)
                self.send_json({"ok": True})
            elif self.path == "/api/action":
                slot = ActionSlot(
                    require_int(data.get("type_id", 0), "type_id", 0, 255),
                    require_int(data.get("motor", 0), "motor", 0, 255),
                    require_int(data.get("p1", 0), "p1", -32768, 32767),
                    require_int(data.get("p2", 0), "p2", -32768, 32767),
                    require_int(data.get("p3", 0), "p3", -32768, 32767),
                )
                repeat = require_int(data.get("repeat", 2), "repeat", 1, ACTION_REPEAT_MAX)
                with controller.lock:
                    command_id = controller.queue_action(slot, repeat, owner=client_id)
                    active = controller.motion_active and controller.motion_owner == client_id
                    reply = controller._command_reply_locked(command_id, "motion_active", active)
                self.send_json(reply)
            elif self.path == "/api/xiaomi":
                with controller.lock:
                    command_id = controller.xiaomi_submit(data, owner=client_id)
                    active = controller.xiaomi_active and controller.xiaomi_owner == client_id
                    reply = controller._command_reply_locked(command_id, "xiaomi_active", active)
                self.send_json(reply)
            elif self.path == "/api/xiaomi/keepalive":
                controller.xiaomi_keepalive(data.get("command_id"), owner=client_id)
                self.send_json({"ok": True})
            elif self.path == "/api/emergency-stop":
                controller.emergency_stop()
                self.send_json({"ok": True})
            elif self.path == "/api/page-stop":
                controller.release_page(client_id)
                self.send_json({"ok": True})
            elif self.path == "/api/emergency-reset":
                controller.emergency_reset()
                self.send_json({"ok": True})
            elif self.path == "/api/config":
                resp = controller.config_op(str(data.get("op", "get")))
                self.send_json({"ok": True, "config": resp})
            else:
                self.send_error(404)
        except Exception as exc:
            controller.log(f"操作失败: {exc}")
            self.send_json({"ok": False, "error": str(exc)}, status=400)

    def read_json(self) -> dict[str, Any]:
        length = int(self.headers.get("Content-Length", "0"))
        if length <= 0:
            return {}
        if length > MAX_JSON_BODY_SIZE:
            raise ValueError("JSON 请求体过大")
        value = json.loads(self.rfile.read(length).decode("utf-8"))
        if not isinstance(value, dict):
            raise ValueError("JSON 请求体必须是对象")
        return value

    def send_json(self, value: dict[str, Any], status: int = 200) -> None:
        self.send_bytes(json.dumps(value, ensure_ascii=False).encode("utf-8"), "application/json; charset=utf-8", status)

    def send_bytes(self, body: bytes, content_type: str, status: int = 200) -> None:
        self.send_response(status)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Content-Type-Options", "nosniff")
        self.send_header("X-Frame-Options", "DENY")
        self.send_header("Content-Security-Policy", "default-src 'self'; script-src 'self' 'unsafe-inline'; style-src 'self' 'unsafe-inline'; connect-src 'self'; frame-ancestors 'none'")
        self.send_header("Referrer-Policy", "no-referrer")
        self.end_headers()
        self.wfile.write(body)


class LocalThreadingHTTPServer(ThreadingHTTPServer):
    daemon_threads = True
    request_queue_size = 16


def find_free_port(start: int = 8765) -> int:
    for port in range(start, start + 50):
        with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as probe:
            try:
                probe.bind(("127.0.0.1", port))
                return port
            except OSError:
                continue
    raise RuntimeError("找不到可用的本地网页端口")


def main() -> None:
    if "--self-test" in sys.argv:
        probe = build_command_frame(1, 1, 0, 0, 0, [ActionSlot(41, 1, 0, 0, 0)])
        if crc16_modbus(probe[:-2]) != struct.unpack("<H", probe[-2:])[0]:
            raise RuntimeError("协议 CRC 自检失败")
        if "__SESSION_TOKEN__" not in HTML:
            raise RuntimeError("网页资源自检失败")
        print("STM32 UDP Motor Tool packaged self-test: OK")
        return
    port = find_free_port()
    server = LocalThreadingHTTPServer(("127.0.0.1", port), Handler)
    url = f"http://127.0.0.1:{port}/"
    print(f"STM32 UDP 电机测试工具已启动: {url}")
    print("浏览器窗口关闭后，可在终端按 Ctrl+C 结束。")
    webbrowser.open(url)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        controller.stop()
        server.server_close()


if __name__ == "__main__":
    main()
