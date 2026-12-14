#!/usr/bin/env bash
# 根据 src/config/robot.yaml 自动探测物理有线网卡与时间戳能力，以普通用户进程拉起 PTPv2 主时钟。
#   - 支持内核 TX/RX 时间戳的网卡（如板载 r8169）：优先使用 linuxptp ptp4l；
#   - 缺少内核 TX_SOFTWARE 的 USB 千兆网卡（如 RTL8153 / r8152）：在 software 模式下自动切换 ptpd 主时钟。

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
CONFIG_DIR="${GWC_CONFIG_DIR:-${REPO_ROOT}/src/config}"
ROBOT_CONFIG="${CONFIG_DIR}/robot.yaml"
PTP4L_BIN="/usr/sbin/ptp4l"
PTPD_BIN=""
if [[ -x /usr/sbin/ptpd ]]; then
  PTPD_BIN="/usr/sbin/ptpd"
elif [[ -x /usr/sbin/ptpd2 ]]; then
  PTPD_BIN="/usr/sbin/ptpd2"
fi

if [[ ! -f "${ROBOT_CONFIG}" ]]; then
  printf '[错误] 缺少唯一运行配置文件：%s\n' "${ROBOT_CONFIG}" >&2
  exit 1
fi

verify_ptp_caps() {
  local bin="$1"
  local pkg_hint="$2"
  if [[ -z "${bin}" || ! -x "${bin}" ]]; then
    printf '[错误] 未找到 %s，请先执行 bash scripts/setup_env.sh 安装 %s。\n' "${bin:-ptpd}" "${pkg_hint}" >&2
    exit 1
  fi
  # 校验已通过 setcap 赋予最小权限，无需 sudo 提权，确保 ros2 launch 关停时可正常终止子进程
  local current_caps
  current_caps="$(/usr/sbin/getcap "${bin}" 2>/dev/null || true)"
  if [[ "${current_caps}" != *"cap_net_bind_service"* \
     || "${current_caps}" != *"cap_net_raw"* \
     || "${current_caps}" != *"cap_net_admin"* \
     || "${current_caps}" != *"cap_sys_time"* ]]; then
    printf '[错误] %s 缺少 PTP 运行所需能力权限，请先运行 bash scripts/setup_env.sh。\n' "${bin}" >&2
    exit 1
  fi
}

# 从单一真值配置解析网卡、PTP 后端（ptp4l / ptpd）与同步周期
mapfile -t PTP_PARAMS < <(
  python3 - "${ROBOT_CONFIG}" <<'PY'
import array
import fcntl
from pathlib import Path
import socket
import struct
import sys
import yaml

SIOCETHTOOL = 0x8946
ETHTOOL_GET_TS_INFO = 0x00000041
SOF_TX_HARDWARE = 1 << 0
SOF_TX_SOFTWARE = 1 << 1
SOF_RX_HARDWARE = 1 << 2
SOF_RX_SOFTWARE = 1 << 3


def supports_ptp4l_mode(iface_name: str, ptp_mode: str) -> bool:
    """通过内核 ETHTOOL_GET_TS_INFO 核验网卡是否支持 ptp4l 所需的 TX+RX 时间戳。"""
    required = (
        (SOF_TX_SOFTWARE | SOF_RX_SOFTWARE)
        if ptp_mode == "software"
        else (SOF_TX_HARDWARE | SOF_RX_HARDWARE)
    )
    arr = array.array("I", [ETHTOOL_GET_TS_INFO] + [0] * 11)
    ptr, _ = arr.buffer_info()
    ifr = struct.pack("16sP", iface_name.encode("utf-8"), ptr)
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        try:
            fcntl.ioctl(sock.fileno(), SIOCETHTOOL, ifr)
        except OSError:
            return False
    return (arr[1] & required) == required


cfg = yaml.safe_load(Path(sys.argv[1]).read_text(encoding="utf-8"))
if not isinstance(cfg, dict):
    raise SystemExit("robot.yaml 根节点必须为键值映射。")

iface_cfg = str(cfg.get("network_interface", "auto")).strip()
ptp_cfg = cfg.get("ptp")
if not isinstance(ptp_cfg, dict):
    raise SystemExit("robot.yaml 缺少 ptp 配置段。")

mode = str(ptp_cfg.get("timestamp_mode", "software")).strip()
interval = int(ptp_cfg.get("log_sync_interval", -3))

if mode == "software":
    mode_flag = "-S"
elif mode == "hardware":
    mode_flag = "-H"
else:
    raise SystemExit(f"ptp.timestamp_mode 非法：'{mode}'（仅允许 software 或 hardware）")

net_root = Path("/sys/class/net")
backend = "ptp4l"

if iface_cfg == "auto":
    wired = [
        p.name for p in sorted(net_root.iterdir())
        if (p / "device").exists() and not (p / "wireless").is_dir()
    ]
    ptp4l_ready = [name for name in wired if supports_ptp4l_mode(name, mode)]
    up_wired = [
        name for name in wired
        if (net_root / name / "operstate").is_file()
        and (net_root / name / "operstate").read_text(encoding="utf-8").strip() == "up"
    ]
    up_ptp4l_ready = [name for name in up_wired if name in ptp4l_ready]

    if len(up_ptp4l_ready) == 1:
        iface = up_ptp4l_ready[0]
        backend = "ptp4l"
    elif mode == "software" and len(up_wired) == 1:
        # 唯一已连通有线网卡为缺少 TX_SOFTWARE 的 USB 千兆网卡（如 r8152）时，自动切 ptpd 软件主时钟
        iface = up_wired[0]
        backend = "ptpd"
    elif len(wired) == 1 and wired[0] in ptp4l_ready:
        iface = wired[0]
        backend = "ptp4l"
    elif mode == "software" and len(wired) == 1:
        iface = wired[0]
        backend = "ptpd"
    else:
        raise SystemExit(
            f"network_interface=auto 未能唯一确定已连通的有线网卡"
            f"（物理有线={wired}，UP={up_wired}，支持 ptp4l({mode})={ptp4l_ready}）；"
            "请确认仅接通目标有线口，或在 robot.yaml 显式指定 network_interface。"
        )
else:
    if not (net_root / iface_cfg).is_dir():
        raise SystemExit(f"配置的网卡 '{iface_cfg}' 在宿主机中不存在。")
    if supports_ptp4l_mode(iface_cfg, mode):
        iface = iface_cfg
        backend = "ptp4l"
    elif mode == "software":
        iface = iface_cfg
        backend = "ptpd"
    else:
        raise SystemExit(
            f"配置的网卡 '{iface_cfg}' 不支持 hardware PTP 硬件时间戳，请更换网卡或将 timestamp_mode 改为 software。"
        )

print(iface)
print(backend)
print(mode_flag)
print(interval)
PY
)

if [[ "${#PTP_PARAMS[@]}" -ne 4 ]]; then
  exit 1
fi

TARGET_IFACE="${PTP_PARAMS[0]}"
PTP_BACKEND="${PTP_PARAMS[1]}"
MODE_FLAG="${PTP_PARAMS[2]}"
SYNC_INTERVAL="${PTP_PARAMS[3]}"

if [[ "${PTP_BACKEND}" == "ptp4l" ]]; then
  verify_ptp_caps "${PTP4L_BIN}" "linuxptp"
  printf '[阶段: 启动 PTP 时间同步] backend=ptp4l iface=%s mode=%s logSyncInterval=%s\n' \
    "${TARGET_IFACE}" "${MODE_FLAG}" "${SYNC_INTERVAL}"
  # 普通用户对 /var/run 无写权限，将 UDS 管理套接字放到用户可写目录，避免 port 0 报 Permission denied
  # 附加 --masterOnly 1 对齐固件 ptp4l_master.conf，跳过 BMCA 等待立即进入 MASTER 授时
  UDS_SOCKET="${XDG_RUNTIME_DIR:-/tmp}/gwc2027-ptp4l.sock"
  exec "${PTP4L_BIN}" -i "${TARGET_IFACE}" -m "${MODE_FLAG}" \
    --masterOnly 1 --logSyncInterval "${SYNC_INTERVAL}" --uds_address "${UDS_SOCKET}"
else
  if [[ -z "${PTPD_BIN}" || ! -x "${PTPD_BIN}" ]]; then
    printf '[错误] 未找到 /usr/sbin/ptpd，请先执行 bash scripts/setup_env.sh 安装 ptpd。\n' >&2
    exit 1
  fi
  if [[ ! -f /etc/systemd/system/gwc2027-ptpd@.service ]]; then
    printf '[错误] 缺少 USB 网卡 PTP 服务模板 gwc2027-ptpd@.service，请先执行 bash scripts/setup_env.sh。\n' >&2
    exit 1
  fi

  UNIT_NAME="gwc2027-ptpd@${TARGET_IFACE}.service"
  printf '[阶段: 启动 PTP 时间同步] backend=ptpd(systemd) iface=%s mode=software(userspace) unit=%s\n' \
    "${TARGET_IFACE}" "${UNIT_NAME}"

  LOG_PID=""
  STOPPING=0
  cleanup_ptpd() {
    if [[ -n "${LOG_PID}" ]]; then
      kill "${LOG_PID}" >/dev/null 2>&1 || true
    fi
    sudo -n /usr/bin/systemctl stop "${UNIT_NAME}" >/dev/null 2>&1 || true
  }
  on_signal() {
    STOPPING=1
    cleanup_ptpd
    exit 0
  }
  trap cleanup_ptpd EXIT
  trap on_signal INT TERM HUP

  if ! sudo -n /usr/bin/systemctl restart "${UNIT_NAME}"; then
    printf '[错误] 无法免密启动 %s，请先执行 bash scripts/setup_env.sh 完成最小权限配置。\n' "${UNIT_NAME}" >&2
    exit 1
  fi

  sleep 0.4
  if ! /usr/bin/systemctl is-active --quiet "${UNIT_NAME}"; then
    printf '[错误] %s 启动后立即退出，最近日志如下：\n' "${UNIT_NAME}" >&2
    /usr/bin/journalctl -u "${UNIT_NAME}" -n 20 --no-pager >&2 || true
    exit 1
  fi

  # 普通用户进程常驻监控并透出日志：收到 ros2 launch / Ctrl-C 信号立即经 trap 停掉 root 服务，零孤儿残留
  /usr/bin/journalctl -u "${UNIT_NAME}" -n 5 -f --no-pager &
  LOG_PID=$!
  while /usr/bin/systemctl is-active --quiet "${UNIT_NAME}"; do
    sleep 1 &
    wait $! || true
  done
  printf '[错误] %s 意外退出。\n' "${UNIT_NAME}" >&2
  exit 1
fi
