#!/usr/bin/env bash
# gwc2027 宿主机原生环境幂等准备脚本（Ubuntu 22.04 + ROS 2 Humble）
# 职责：
#   1. 核验宿主机发行版、ROS 2 基础环境与仓库依赖清单；
#   2. 幂等补齐核心 apt 工具包（vcstool、mcap 录包插件、CycloneDDS、linuxptp 等）；
#   3. 初始化/按需更新 rosdep，拉取 deps.repos 至 src/third_party/，并解析工作区依赖；
#   4. 探测本机 CPU/内存、物理网卡与 GPU 现状，辅助核验编译并发数与 auto 适配策略。

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"

ROS_SETUP_SCRIPT="/opt/ros/humble/setup.bash"
DEPS_REPOS_FILE="${REPO_ROOT}/deps.repos"
THIRD_PARTY_DIR="${REPO_ROOT}/src/third_party"
ROSDEP_DEFAULT_LIST="/etc/ros/rosdep/sources.list.d/20-default.list"
ROSDEP_CACHE_INDEX="${HOME}/.ros/rosdep/sources.cache/index"

FORCE_UPDATE_ROSDEP="false"

# 纯宿主机精简基础包：不包含 Gazebo 仿真依赖或历史遗留库
REQUIRED_APT_PACKAGES=(
  "git"
  "libcap2-bin"
  "python3-vcstool"
  "python3-yaml"
  "ros-humble-rosbag2-storage-mcap"
  "ros-humble-rmw-cyclonedds-cpp"
  "linuxptp"
  "ptpd"
  "python3-colcon-common-extensions"
  "python3-rosdep"
  # 独立桌面控制面板（scripts/panel.py）所需系统 GTK3 + WebKit2 依赖（零 pip 安装，不碰 numpy）
  "python3-gi"
  "gir1.2-gtk-3.0"
  "gir1.2-webkit2-4.0"
)

print_usage() {
  cat <<'EOF'
用法：bash scripts/setup_env.sh [选项]

选项：
  --update-rosdep   强制联网执行 rosdep update（默认在本地缓存已存在时跳过以保证幂等与离线可用）
  -h, --help        显示本帮助信息
EOF
}

log_stage() {
  printf '\n[阶段: %s]\n' "$1"
}

log_info() {
  printf '  [信息] %s\n' "$1"
}

log_error() {
  printf '  [错误] %s\n' "$1" >&2
}

parse_args() {
  while [[ $# -gt 0 ]]; do
    case "$1" in
      --update-rosdep)
        FORCE_UPDATE_ROSDEP="true"
        shift
        ;;
      -h|--help)
        print_usage
        exit 0
        ;;
      *)
        log_error "未知参数：$1"
        print_usage >&2
        exit 2
        ;;
    esac
  done
}

verify_base_environment() {
  log_stage "基础环境核验"

  if [[ ! -r /etc/os-release ]]; then
    log_error "无法读取 /etc/os-release，无法确认宿主机系统版本。"
    exit 1
  fi

  # shellcheck disable=SC1091
  source /etc/os-release
  if [[ "${ID:-}" != "ubuntu" || "${VERSION_CODENAME:-}" != "jammy" ]]; then
    log_error "当前系统为 ${PRETTY_NAME:-未知}，本项目仅面向 Ubuntu 22.04 (jammy) + ROS 2 Humble。"
    exit 1
  fi
  log_info "宿主机系统：${PRETTY_NAME}"

  if [[ ! -f "${ROS_SETUP_SCRIPT}" ]]; then
    log_error "未找到 ${ROS_SETUP_SCRIPT}，请先安装 ROS 2 Humble 宿主机基础包。"
    exit 1
  fi
  log_info "ROS 2 环境已就绪：${ROS_SETUP_SCRIPT}"

  if [[ ! -d "${REPO_ROOT}/src" ]]; then
    log_error "未找到工作区源码目录：${REPO_ROOT}/src"
    exit 1
  fi

  if [[ ! -f "${DEPS_REPOS_FILE}" ]]; then
    log_error "未找到外部源码清单：${DEPS_REPOS_FILE}"
    exit 1
  fi
  log_info "仓库根目录：${REPO_ROOT}"
}

install_missing_apt_packages() {
  log_stage "系统基础工具包检查与安装"

  local missing_packages=()
  local pkg status
  for pkg in "${REQUIRED_APT_PACKAGES[@]}"; do
    status="$(dpkg-query -W -f='${Status}\n' "${pkg}" 2>/dev/null || true)"
    if [[ "${status}" != "install ok installed" ]]; then
      missing_packages+=("${pkg}")
    fi
  done

  # 全部已安装时跳过 apt 调用，保证二次运行无需 sudo 提权且离线幂等
  if [[ ${#missing_packages[@]} -eq 0 ]]; then
    log_info "所需系统基础工具包已全部安装，跳过 apt 安装。"
    return 0
  fi

  log_info "待安装缺失包：${missing_packages[*]}"
  sudo apt-get update
  sudo apt-get install -y "${missing_packages[@]}"
}

prepare_rosdep() {
  log_stage "rosdep 索引准备"

  if [[ ! -f "${ROSDEP_DEFAULT_LIST}" ]]; then
    log_info "未检测到 rosdep 默认规则，执行首次 rosdep init..."
    sudo rosdep init
  else
    log_info "rosdep 规则已初始化：${ROSDEP_DEFAULT_LIST}"
  fi

  if [[ "${FORCE_UPDATE_ROSDEP}" == "true" || ! -f "${ROSDEP_CACHE_INDEX}" ]]; then
    log_info "正在执行 rosdep update..."
    rosdep update
  else
    log_info "本地 rosdep 缓存已存在，跳过联网刷新（如需强制更新请附加 --update-rosdep）。"
  fi
}

sync_third_party_sources() {
  log_stage "外部源码依赖同步"

  if ! command -v vcs >/dev/null 2>&1; then
    log_error "未找到 vcs 命令，请确认 python3-vcstool 安装成功。"
    exit 1
  fi

  mkdir -p "${THIRD_PARTY_DIR}"
  # --recursive 同步嵌套子模块（如 rslidar_sdk/src/rs_driver），--skip-existing 保持幂等
  vcs import --recursive --skip-existing "${THIRD_PARTY_DIR}" < "${DEPS_REPOS_FILE}"
  # 防止已存在仓库在历史拉取时未初始化子模块，幂等补齐嵌套子模块
  local repo_dir
  for repo_dir in "${THIRD_PARTY_DIR}"/*; do
    if [[ -f "${repo_dir}/.gitmodules" ]]; then
      git -C "${repo_dir}" submodule update --init --recursive
    fi
  done
  log_info "已完成 deps.repos 同步（目标隔离目录：${THIRD_PARTY_DIR}）。"
}

install_workspace_rosdeps() {
  log_stage "ROS2 工作区包依赖解析"

  # ROS 2 setup.bash 内部会引用可能未提前声明的环境变量，仅在 source 边界临时放开 nounset
  set +u
  # shellcheck disable=SC1090
  source "${ROS_SETUP_SCRIPT}"
  set -u

  # 不附加 -r，确保任何无法解析的依赖显式失败而非静默遗漏
  rosdep install \
    --from-paths "${REPO_ROOT}/src" \
    --ignore-src \
    --rosdistro humble \
    -y

  # 旧版 Humble 宿主机上的 ros-humble-diagnostic-updater(4.0.6) 为纯头文件包，
  # 与新版 ros-humble-robot-localization(3.5.5+) 动态链接的 libdiagnostic_updater.so 不兼容，按需定向升级
  if [[ -x /opt/ros/humble/lib/robot_localization/ekf_node ]] \
     && ldd /opt/ros/humble/lib/robot_localization/ekf_node 2>/dev/null | grep -q 'libdiagnostic_updater\.so => not found'; then
    log_info "检测到 ekf_node 缺少 libdiagnostic_updater.so，正在升级 ros-humble-diagnostic-updater..."
    sudo apt-get install -y --only-upgrade ros-humble-diagnostic-updater
  fi

  log_info "工作区 rosdep 依赖检查与安装通过。"
}

configure_ptp_capabilities() {
  log_stage "PTP 最小权限免密托管配置"

  local ptp4l_bin="/usr/sbin/ptp4l"
  local ptpd_bin="/usr/sbin/ptpd"
  local legacy_sudoers="/etc/sudoers.d/gwc2027-ptp4l"
  local ptpd_unit="/etc/systemd/system/gwc2027-ptpd@.service"
  local ptpd_sudoers="/etc/sudoers.d/gwc2027-ptpd"
  local required_caps="cap_net_bind_service,cap_net_raw,cap_net_admin,cap_sys_time+ep"
  local current_caps

  if [[ ! -x "${ptp4l_bin}" ]]; then
    log_error "未找到可执行文件 ${ptp4l_bin}，请确认 linuxptp 已正确安装。"
    exit 1
  fi
  if [[ ! -x "${ptpd_bin}" ]]; then
    log_error "未找到可执行文件 ${ptpd_bin}，请确认 ptpd 已正确安装。"
    exit 1
  fi

  # 1. ptp4l 采用 Linux file capabilities 免密以普通用户运行（支持内核 TX 时间戳的板载网卡）
  current_caps="$(/usr/sbin/getcap "${ptp4l_bin}" 2>/dev/null || true)"
  if [[ "${current_caps}" == *"cap_net_bind_service"* \
     && "${current_caps}" == *"cap_net_raw"* \
     && "${current_caps}" == *"cap_net_admin"* \
     && "${current_caps}" == *"cap_sys_time"* ]]; then
    log_info "已具备 ${ptp4l_bin} 所需最小能力权限（${current_caps}），跳过配置。"
  else
    sudo /usr/sbin/setcap "${required_caps}" "${ptp4l_bin}"
    log_info "已为 ${ptp4l_bin} 配置最小能力权限：$(/usr/sbin/getcap "${ptp4l_bin}")"
  fi

  # 2. ptpd 2.3.1 在源码中硬检查 geteuid()==0，无法仅凭 setcap 运行；
  #    安装受控 systemd 模板服务 + 仅限启停该服务的最小 sudoers，确保 run_ptp.sh（普通用户进程）
  #    在收到 ros2 launch / Ctrl-C 信号时可可靠回收 ptpd 且零孤儿进程（服务缺 TX_SOFTWARE 的 USB 网卡）。
  local desired_unit
  desired_unit="$(cat <<'EOF'
[Unit]
Description=gwc2027 PTPv2 software Grandmaster (ptpd) on %i
After=network.target

[Service]
Type=simple
ExecStart=/usr/sbin/ptpd --ptpengine:interface=%i --ptpengine:preset=masteronly --ptpengine:ip_mode=multicast --ptpengine:delay_mechanism=E2E --ptpengine:log_sync_interval=-3 --ptpengine:log_announce_interval=0 --ptpengine:utc_offset=0 --global:foreground=Y --global:ignore_lock=Y --global:use_syslog=N --global:log_status=N --clock:no_adjust=Y
Restart=no
KillSignal=SIGTERM
TimeoutStopSec=3
EOF
)"
  local desired_sudoers="%sudo ALL=(root) NOPASSWD: /usr/bin/systemctl restart gwc2027-ptpd@*.service, /usr/bin/systemctl stop gwc2027-ptpd@*.service"

  local unit_ok="false"
  if [[ -r "${ptpd_unit}" ]] && [[ "$(cat "${ptpd_unit}")" == "${desired_unit}" ]]; then
    unit_ok="true"
  fi
  if [[ "${unit_ok}" == "false" ]]; then
    printf '%s\n' "${desired_unit}" | sudo tee "${ptpd_unit}" >/dev/null
    sudo chmod 0644 "${ptpd_unit}"
    sudo systemctl daemon-reload
    log_info "已安装/更新 USB 网卡 PTP 模板服务：${ptpd_unit}"
  else
    log_info "USB 网卡 PTP 模板服务已是最新：${ptpd_unit}"
  fi

  # 冷缓存下 sudo -n 放行才代表 NOPASSWD 规则真实生效；若 sudo 缓存已热，直接核对文件内容防漏写
  local sudoers_ok="false"
  if ! sudo -n -v >/dev/null 2>&1; then
    if sudo -n /usr/bin/systemctl stop gwc2027-ptpd@__probe__.service >/dev/null 2>&1; then
      sudoers_ok="true"
    fi
  elif sudo grep -qxF "${desired_sudoers}" "${ptpd_sudoers}" 2>/dev/null; then
    sudoers_ok="true"
  fi

  if [[ "${sudoers_ok}" == "true" ]]; then
    log_info "已具备 gwc2027-ptpd@.service 免密启停权限，跳过 sudoers 写入。"
  else
    local tmp_sudoers
    tmp_sudoers="$(mktemp)"
    printf '%s\n' "${desired_sudoers}" > "${tmp_sudoers}"
    sudo /usr/sbin/visudo -cf "${tmp_sudoers}"
    sudo install -m 0440 -o root -g root "${tmp_sudoers}" "${ptpd_sudoers}"
    rm -f "${tmp_sudoers}"
    log_info "已配置最小权限 sudoers：${ptpd_sudoers}"
  fi

  # 清理早期试验的 ptp4l sudoers 规则
  if [[ -e "${legacy_sudoers}" ]]; then
    sudo rm -f "${legacy_sudoers}"
  fi
}

report_host_capabilities() {
  log_stage "本机硬件自动探测摘要"

  local cpu_cores memory_capacity memory_budget recommended_workers
  cpu_cores="$(nproc)"
  # 内部约定容量单位为 GiB，用于与 CPU 核数共同限制 C++ 编译并发防止工控机 OOM
  memory_capacity="$(awk '/^MemTotal:/ {print int($2 / 1024 / 1024)}' /proc/meminfo)"
  memory_budget=$(( memory_capacity / 2 ))
  if [[ ${memory_budget} -lt 1 ]]; then
    memory_budget=1
  fi

  recommended_workers=$(( cpu_cores / 2 ))
  if [[ ${recommended_workers} -lt 1 ]]; then
    recommended_workers=1
  fi
  if [[ ${recommended_workers} -gt ${memory_budget} ]]; then
    recommended_workers=${memory_budget}
  fi
  # 上限收敛避免多模板 C++ 包瞬时打满内存带宽与页面缓存
  if [[ ${recommended_workers} -gt 8 ]]; then
    recommended_workers=8
  fi

  log_info "CPU 逻辑核数：${cpu_cores}，总内存约：${memory_capacity} GiB"
  log_info "建议编译命令：colcon build --symlink-install --parallel-workers ${recommended_workers}"

  log_info "物理网卡探测（过滤回环/虚拟网卡，供 network_interface=auto 参考）："
  local net_path iface_name iface_kind link_state found_physical="false"
  for net_path in /sys/class/net/*; do
    [[ -e "${net_path}/device" ]] || continue
    found_physical="true"
    iface_name="$(basename "${net_path}")"
    if [[ -d "${net_path}/wireless" ]]; then
      iface_kind="wireless"
    else
      iface_kind="ethernet"
    fi
    link_state="$(cat "${net_path}/operstate" 2>/dev/null || echo "unknown")"
    printf '    - %-12s 类型=%-8s 状态=%s\n' "${iface_name}" "${iface_kind}" "${link_state}"
  done
  if [[ "${found_physical}" == "false" ]]; then
    printf '    - 未探测到物理网卡设备\n'
  fi

  if command -v nvidia-smi >/dev/null 2>&1; then
    local gpu_summary
    if gpu_summary="$(nvidia-smi --query-gpu=name,driver_version --format=csv,noheader 2>/dev/null)" && [[ -n "${gpu_summary}" ]]; then
      log_info "GPU 探测（vision_device=auto 将优先 CUDA）：${gpu_summary}"
    else
      log_info "GPU 探测：已安装 nvidia-smi 但当前驱动不可用，vision_device=auto 将回退 CPU。"
    fi
  else
    log_info "GPU 探测：未检测到 NVIDIA 驱动环境，vision_device=auto 将回退 CPU。"
  fi
}

main() {
  parse_args "$@"
  verify_base_environment
  install_missing_apt_packages
  prepare_rosdep
  sync_third_party_sources
  install_workspace_rosdeps
  configure_ptp_capabilities
  report_host_capabilities
  printf '\n[完成] 环境准备已完成。\n'
}

main "$@"
