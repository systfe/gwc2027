#!/usr/bin/env python3
"""STM32F407/H750 Ethernet firmware updater (UDP protocol v2, no dependencies)."""

from __future__ import annotations

import argparse
from collections.abc import Callable
import select
import socket
import struct
import time
from typing import Any
import zlib
from pathlib import Path

MAGIC = 0x4355
VERSION = 2
HEADER = struct.Struct("<HBBHHIBBH")
TLV_HEADER = struct.Struct("<HH")
OPTION_TLV = 1
CONFIG_PORT = 55154
UPDATE_PORT = 55156
TYPE_BOOT = 0x14
TYPE_DISCOVER, TYPE_BEGIN, TYPE_DATA, TYPE_END = 0x20, 0x21, 0x22, 0x23
TYPE_INFO, TYPE_ACK = 0xA0, 0xA1
TLV_CONFIG_WRITE = 0x2001
TLV_IMAGE_INFO, TLV_DATA_BLOCK = 0x3001, 0x3002
TLV_STATUS, TLV_DEVICE_INFO, TLV_IDENTITY = 0x3101, 0x3102, 0x3103
CONFIG_KEY = 0x52434647
UPDATE_KEY = 0x46575550
BOARD_ID_F407 = 0x46343037
BOARD_ID_H750 = 0x48373530
BOARD_PROFILES = {
    BOARD_ID_F407: {
        "name": "F407",
        "app_base": 0x08020000,
        "max_size": 256 * 1024,
        "ram_ranges": ((0x20000000, 0x20020000),),
    },
    BOARD_ID_H750: {
        "name": "H750",
        "app_base": 0x90000000,
        "max_size": 8 * 1024 * 1024 - 12 * 1024,
        "ram_ranges": (
            (0x20000000, 0x20020000),
            (0x24000000, 0x24080000),
            (0x30000000, 0x30048000),
            (0x38000000, 0x38010000),
        ),
    },
}
# Backward-compatible exports used by the web updater.
APP_BASE = BOARD_PROFILES[BOARD_ID_F407]["app_base"]
MAX_IMAGE_SIZE = max(int(profile["max_size"]) for profile in BOARD_PROFILES.values())
CHUNK_SIZE = 1024


def crc16(data: bytes) -> int:
    value = 0xFFFF
    for byte in data:
        value ^= byte
        for _ in range(8):
            value = (value >> 1) ^ (0xA001 if value & 1 else 0)
    return value & 0xFFFF


def tlv(kind: int, value: bytes) -> bytes:
    return TLV_HEADER.pack(kind, len(value)) + value


def frame(kind: int, sequence: int, payload: bytes = b"") -> bytes:
    header = HEADER.pack(MAGIC, VERSION, kind, sequence, len(payload),
                         int(time.monotonic() * 1_000_000) & 0xFFFFFFFF,
                         0, 0, OPTION_TLV)
    packet = header + payload
    return packet + struct.pack("<H", crc16(packet))


def decode(data: bytes) -> dict[str, int | str] | None:
    if len(data) < HEADER.size + 2:
        return None
    magic, version, kind, sequence, length, _ts, _flags, _mode, options = HEADER.unpack_from(data)
    if (magic, version) != (MAGIC, VERSION) or not options & OPTION_TLV:
        return None
    if HEADER.size + length + 2 != len(data) or crc16(data[:-2]) != struct.unpack_from("<H", data, len(data) - 2)[0]:
        return None
    values: dict[int, bytes] = {}
    offset, end = HEADER.size, HEADER.size + length
    while offset < end:
        if offset + TLV_HEADER.size > end:
            return None
        field_type, field_len = TLV_HEADER.unpack_from(data, offset)
        offset += TLV_HEADER.size
        if offset + field_len > end:
            return None
        values[field_type] = data[offset:offset + field_len]
        offset += field_len
    status_raw = values.get(TLV_STATUS)
    if status_raw is None or len(status_raw) != 12:
        return None
    status, _reserved, next_offset, value = struct.unpack("<HHII", status_raw)
    result: dict[str, int | str] = {
        "type": kind, "sequence": sequence, "status": status,
        "offset": next_offset, "value": value,
    }
    if TLV_DEVICE_INFO in values and len(values[TLV_DEVICE_INFO]) == 8:
        result["max_size"], result["chunk_size"] = struct.unpack("<II", values[TLV_DEVICE_INFO])
    if TLV_IDENTITY in values and len(values[TLV_IDENTITY]) == 20:
        uid0, uid1, uid2, board_id, boot_version, protocol_version = struct.unpack("<4IHH", values[TLV_IDENTITY])
        result.update(uid=f"{uid0:08X}{uid1:08X}{uid2:08X}", board_id=board_id,
                      boot_version=boot_version, protocol_version=protocol_version)
    return result


def exchange(sock: socket.socket, target: tuple[str, int], packet: bytes,
             sequence: int, expected_type: int, timeout: float, retries: int) -> dict[str, int | str]:
    for _ in range(retries):
        sock.sendto(packet, target)
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            ready, _, _ = select.select([sock], [], [], max(0.0, deadline - time.monotonic()))
            if not ready:
                break
            try:
                data, address = sock.recvfrom(2048)
            except ConnectionResetError:
                # Windows reports an ICMP port-unreachable response as
                # WSAECONNRESET while the MCU is rebooting into its loader.
                # It is transient; retry discovery until the boot window opens.
                continue
            response = decode(data)
            if address[0] == target[0] and response and response["sequence"] == sequence and response["type"] == expected_type:
                return response
    raise TimeoutError("目标升级服务没有响应")


def validate_image(image: bytes) -> dict[str, int | str]:
    if not 1024 <= len(image) <= MAX_IMAGE_SIZE:
        raise ValueError(f"固件大小必须为 1KB..{MAX_IMAGE_SIZE} 字节")
    stack, reset = struct.unpack_from("<II", image)
    reset_address = reset & ~1
    profile = next(
        (candidate for candidate in BOARD_PROFILES.values()
         if int(candidate["app_base"]) <= reset_address <
            int(candidate["app_base"]) + int(candidate["max_size"])),
        None,
    )
    if profile is None or not reset & 1:
        raise ValueError(f"无法从 Reset_Handler=0x{reset:08X} 识别 F407/H750 固件")
    ram_ranges = profile["ram_ranges"]
    if (stack & 3) != 0 or not any(low <= stack <= high for low, high in ram_ranges):
        raise ValueError(f"初始栈指针 0x{stack:08X} 不在 {profile['name']} 支持的 SRAM 范围或未 4 字节对齐")
    app_base = int(profile["app_base"])
    max_size = int(profile["max_size"])
    if len(image) > max_size or reset_address >= app_base + len(image):
        raise ValueError(
            f"{profile['name']} 固件大小或链接地址无效（基址 0x{app_base:08X}，"
            f"Reset_Handler=0x{reset:08X}）"
        )
    return profile


def resolve_begin_offset(response: dict[str, int], image_len: int, chunk_size: int) -> int:
    if chunk_size <= 0:
        raise ValueError(f"无效的块大小: {chunk_size}")
    offset = int(response.get("offset", 0))
    if offset < 0 or offset > image_len or (offset != image_len and offset % chunk_size != 0):
        raise ValueError(
            f"Bootloader返回的起始偏移无效: offset={offset}, image_len={image_len}, chunk_size={chunk_size}"
        )
    return offset


def perform_update(
    image: bytes,
    image_crc: int,
    profile: dict[str, int | str],
    *,
    mcu_ip: str,
    bind_ip: str = "",
    config_port: int = CONFIG_PORT,
    already_in_bootloader: bool = False,
    bind_fn: Callable[[socket.socket, str], Any] | None = None,
    on_progress: Callable[..., None] | None = None,
) -> None:
    sequence = int(time.monotonic() * 1000) & 0xFFFF

    def next_sequence() -> int:
        nonlocal sequence
        sequence = (sequence + 1) & 0xFFFF
        return sequence

    def report(stage: str | None = None, progress: int | None = None,
               message: str | None = None) -> None:
        if on_progress is not None:
            on_progress(stage=stage, progress=progress, message=message)

    use_bind = bool(bind_ip and bind_ip != "0.0.0.0")
    storage_label = "外部QSPI应用区" if profile.get("name") == "H750" else "内部Flash应用区"

    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        if use_bind:
            if bind_fn is not None:
                bind_fn(sock, bind_ip)
            sock.bind((bind_ip, 0))
        if not already_in_bootloader:
            request = struct.pack("<IIIH2s", CONFIG_KEY, 0, 0, 0, b"\0\0")
            boot = frame(TYPE_BOOT, next_sequence(), tlv(TLV_CONFIG_WRITE, request))
            with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as reboot_sock:
                if use_bind:
                    if bind_fn is not None:
                        bind_fn(reboot_sock, bind_ip)
                    reboot_sock.bind((bind_ip, 0))
                for _ in range(2):
                    reboot_sock.sendto(boot, (mcu_ip, config_port))
                    time.sleep(0.08)

        target = (mcu_ip, UPDATE_PORT)
        report("discover", 2, f"正在发现{profile['name']}网络Bootloader")
        info = None
        deadline = time.monotonic() + 20.0
        while time.monotonic() < deadline:
            seq = next_sequence()
            try:
                info = exchange(sock, target, frame(TYPE_DISCOVER, seq), seq, TYPE_INFO, 0.35, 1)
                break
            except TimeoutError:
                pass
        if info is None:
            raise TimeoutError("20秒内未发现Bootloader，请检查IP、网线和首次烧录")
        expected_board_id = next(
            board_id for board_id, candidate in BOARD_PROFILES.items()
            if candidate is profile
        )
        if info.get("board_id") != expected_board_id:
            actual = int(info.get("board_id", 0))
            actual_name = BOARD_PROFILES.get(actual, {}).get("name", f"0x{actual:08X}")
            raise ValueError(f"目标板型不匹配：固件={profile['name']}，设备={actual_name}")
        if info.get("protocol_version") != VERSION or int(info.get("boot_version", 0)) < 5:
            raise ValueError("Bootloader版本或协议不兼容")
        chunk_size = min(int(info.get("chunk_size", CHUNK_SIZE)), CHUNK_SIZE)
        if chunk_size <= 0:
            raise ValueError("Bootloader上报的数据块长度无效")
        if len(image) > int(info.get("max_size", 0)):
            raise ValueError(f"固件超过设备上报的最大容量 {info.get('max_size')} 字节")

        report("erase", 3, f"已识别{profile['name']} UID={info.get('uid')}，正在擦除{storage_label}")
        image_info = tlv(TLV_IMAGE_INFO, struct.pack("<III", len(image), image_crc, UPDATE_KEY))
        seq = next_sequence()
        response = exchange(sock, target, frame(TYPE_BEGIN, seq, image_info), seq, TYPE_ACK, 5.0, 8)
        if response["status"] != 0:
            raise RuntimeError(f"应用区擦除失败，状态={response['status']}")
        start_offset = resolve_begin_offset(response, len(image), chunk_size)
        start_progress = 5 + int(90 * start_offset / len(image))
        start_msg = (
            f"正在写入{storage_label}"
            if start_offset == 0
            else f"正在续传{storage_label}（起始 {start_offset}/{len(image)} 字节）"
        )
        report("program", start_progress, start_msg)

        for offset in range(start_offset, len(image), chunk_size):
            chunk = image[offset:offset + chunk_size]
            seq = next_sequence()
            payload = tlv(TLV_DATA_BLOCK, struct.pack("<I", offset) + chunk)
            response = exchange(sock, target, frame(TYPE_DATA, seq, payload), seq, TYPE_ACK, 0.8, 12)
            expected = offset + len(chunk)
            if response["status"] != 0 or response["offset"] != expected:
                raise RuntimeError(
                    f"写入0x{offset:06X}失败，状态={response['status']}，设备偏移={response['offset']}"
                )
            progress = 5 + int(90 * expected / len(image))
            report(None, progress, f"正在写入：{expected}/{len(image)} 字节")

        report("verify", 96, "写入完成，正在校验CRC32并提交向量表")
        seq = next_sequence()
        response = exchange(sock, target, frame(TYPE_END, seq, image_info), seq, TYPE_ACK, 1.0, 20)
        if response["status"] != 8 or response["value"] != image_crc:
            raise RuntimeError(f"CRC32校验失败，Bootloader状态={response['status']}")
        report("done", 100, "升级成功，控制板正在重启；请稍后重新连接")


def main() -> int:
    parser = argparse.ArgumentParser(description="通过 ETH/UDP 升级 STM32F407/H750 应用固件")
    parser.add_argument("firmware", type=Path, help="F407 或 H750 应用 .bin 文件")
    parser.add_argument("--ip", default="192.168.101.188", help="控制板 IPv4 地址")
    parser.add_argument("--bind-ip", default="", help="指定本机网卡 IPv4 地址")
    parser.add_argument("--already-in-bootloader", action="store_true", help="不发送应用重启请求")
    args = parser.parse_args()

    image = args.firmware.read_bytes()
    profile = validate_image(image)
    image_crc = zlib.crc32(image) & 0xFFFFFFFF
    print(f"固件: {args.firmware}  {len(image)} bytes  CRC32=0x{image_crc:08X}")
    wrote_chunks = False

    def cli_progress(*, stage: str | None = None, progress: int | None = None,
                     message: str | None = None) -> None:
        nonlocal wrote_chunks
        if stage in {"discover", "erase"} and message:
            print(message, flush=True)
        elif stage is None and message and message.startswith("正在写入："):
            wrote_chunks = True
            print(f"\r{message} ({progress or 0:3d}%)", end="", flush=True)
        elif stage == "verify":
            if wrote_chunks:
                print()
            if message:
                print(message, flush=True)
        elif stage == "done" and message:
            print(message, flush=True)

    perform_update(
        image,
        image_crc,
        profile,
        mcu_ip=args.ip,
        bind_ip=args.bind_ip,
        already_in_bootloader=args.already_in_bootloader,
        on_progress=cli_progress,
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
