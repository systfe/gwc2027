#!/usr/bin/env bash
# 根据 src/config/robot.yaml 自动探测物理有线网卡，以普通用户进程拉起 ptp4l 时间同步。

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
CONFIG_DIR="${GWC_CONFIG_DIR:-${REPO_ROOT}/src/config}"
ROBOT_CONFIG="${CONFIG_DIR}/robot.yaml"
PTP_BIN="/usr/sbin/ptp4l"

if [[ ! -f "${ROBOT_CONFIG}" ]]; then
  printf '[错误] 缺少唯一运行配置文件：%s\n' "${ROBOT_CONFIG}" >&2
  exit 1
fi

if [[ ! -x "${PTP_BIN}" ]]; then
  printf '[错误] 未找到 %s，请先执行 bash scripts/setup_env.sh 安装 linuxptp。\n' "${PTP_BIN}" >&2
  exit 1
fi

# 校验已通过 setcap 赋予最小权限，无需 sudo 提权，确保 ros2 launch 关停时可正常终止子进程
CURRENT_CAPS="$(/usr/sbin/getcap "${PTP_BIN}" 2>/dev/null || true)"
if [[ "${CURRENT_CAPS}" != *"cap_net_bind_service"* \
   || "${CURRENT_CAPS}" != *"cap_net_raw"* \
   || "${CURRENT_CAPS}" != *"cap_net_admin"* \
   || "${CURRENT_CAPS}" != *"cap_sys_time"* ]]; then
  printf '[错误] %s 缺少 PTP 运行所需能力权限，请先运行 bash scripts/setup_env.sh。\n' "${PTP_BIN}" >&2
  exit 1
fi

# 从单一真值配置解析网卡与 PTP 参数，auto 模式下只接受唯一物理有线网卡
mapfile -t PTP_PARAMS < <(
  python3 - "${ROBOT_CONFIG}" <<'PY'
from pathlib import Path
import sys
import yaml

cfg = yaml.safe_load(Path(sys.argv[1]).read_text(encoding="utf-8"))
if not isinstance(cfg, dict):
    raise SystemExit("robot.yaml 根节点必须为键值映射。")

iface_cfg = str(cfg.get("network_interface", "auto")).strip()
ptp_cfg = cfg.get("ptp")
if not isinstance(ptp_cfg, dict):
    raise SystemExit("robot.yaml 缺少 ptp 配置段。")

mode = str(ptp_cfg.get("timestamp_mode", "software")).strip()
interval = int(ptp_cfg.get("log_sync_interval", -3))

net_root = Path("/sys/class/net")
if iface_cfg == "auto":
    wired = [
        p.name for p in sorted(net_root.iterdir())
        if (p / "device").exists() and not (p / "wireless").is_dir()
    ]
    if len(wired) != 1:
        raise SystemExit(
            f"network_interface=auto 未能唯一确定物理有线网卡（候选={wired}），"
            "请在 robot.yaml 显式指定目标网卡名。"
        )
    iface = wired[0]
else:
    if not (net_root / iface_cfg).is_dir():
        raise SystemExit(f"配置的网卡 '{iface_cfg}' 在宿主机中不存在。")
    iface = iface_cfg

if mode == "software":
    mode_flag = "-S"
elif mode == "hardware":
    mode_flag = "-H"
else:
    raise SystemExit(f"ptp.timestamp_mode 非法：'{mode}'（仅允许 software 或 hardware）")

print(iface)
print(mode_flag)
print(interval)
PY
)

TARGET_IFACE="${PTP_PARAMS[0]}"
MODE_FLAG="${PTP_PARAMS[1]}"
SYNC_INTERVAL="${PTP_PARAMS[2]}"

printf '[阶段: 启动 PTP 时间同步] iface=%s mode=%s logSyncInterval=%s\n' \
  "${TARGET_IFACE}" "${MODE_FLAG}" "${SYNC_INTERVAL}"

# 普通用户对 /var/run 无写权限，将 UDS 管理套接字放到用户可写目录，避免 port 0 报 Permission denied
UDS_SOCKET="${XDG_RUNTIME_DIR:-/tmp}/gwc2027-ptp4l.sock"
exec "${PTP_BIN}" -i "${TARGET_IFACE}" -m "${MODE_FLAG}" \
  --logSyncInterval "${SYNC_INTERVAL}" --uds_address "${UDS_SOCKET}"
