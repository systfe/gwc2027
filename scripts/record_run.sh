#!/usr/bin/env bash
# gwc2027 一键运行录包脚本（MCAP 话题数据包 + 运行日志 + 配置与状态快照）
# 职责：
#   在 recordings/<YYYYMMDD_HHMMSS>[_<tag>]/ 下同步归档三类排错证据：
#   - bag/      ：强制采用 mcap 格式录制的 ROS 2 话题数据包
#   - logs/     ：本次录包终端输出与最新 ROS 2 节点日志副本
#   - snapshot/ ：启动瞬间的 robot.yaml 真值副本、Git 版本与差异、环境/网络/节点话题快照

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"

ROS_SETUP_SCRIPT="/opt/ros/humble/setup.bash"
WORKSPACE_SETUP_SCRIPT="${REPO_ROOT}/install/setup.bash"
ROBOT_CONFIG_FILE="${REPO_ROOT}/src/config/robot.yaml"
RECORDINGS_ROOT="${REPO_ROOT}/recordings"

# 默认统一使用 CycloneDDS，与顶层启动栈保持一致，同时允许外部环境变量显式覆盖
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}"

# 快照查询 ROS 图结构的等待上限（内部统一时间量纲为秒，避免 DDS 未就绪时阻塞启动）
GRAPH_QUERY_TIMEOUT=5

RUN_TAG=""
EXCLUDE_REGEX=""
TOPICS=()
STOP_REQUESTED="false"
BAG_PID=""
TAIL_PID=""

print_usage() {
  cat <<'EOF'
用法：bash scripts/record_run.sh [选项] [标签] [话题...]

示例：
  bash scripts/record_run.sh                            # 录制全部话题，目录名仅含时间戳
  bash scripts/record_run.sh smoke                      # 录制全部话题，目录名附加 _smoke
  bash scripts/record_run.sh smoke /imu /rslidar_points # 附加 _smoke 并仅录制指定话题
  bash scripts/record_run.sh /imu /cmd_vel              # 无标签，仅录制指定话题
  bash scripts/record_run.sh -t nav_test -x '.*image.*' # 录制全部话题并排除匹配正则的话题

选项：
  -t, --tag <label>      运行归档标签（仅允许字母、数字、下划线和短横线）
  -x, --exclude <regex>  全量录制时排除匹配正则表达式的话题（不可与显式话题列表混用）
  -h, --help             显示本帮助信息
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

validate_tag() {
  local candidate="$1"
  if [[ ! "${candidate}" =~ ^[A-Za-z0-9_-]+$ ]]; then
    log_error "运行标签不合法：'${candidate}'（仅允许字母、数字、下划线和短横线）。"
    exit 2
  fi
}

parse_args() {
  local positional=()
  while [[ $# -gt 0 ]]; do
    case "$1" in
      -t|--tag)
        if [[ $# -lt 2 ]]; then
          log_error "选项 $1 缺少标签参数。"
          exit 2
        fi
        RUN_TAG="$2"
        validate_tag "${RUN_TAG}"
        shift 2
        ;;
      -x|--exclude)
        if [[ $# -lt 2 ]]; then
          log_error "选项 $1 缺少正则表达式参数。"
          exit 2
        fi
        EXCLUDE_REGEX="$2"
        shift 2
        ;;
      -h|--help)
        print_usage
        exit 0
        ;;
      --)
        shift
        positional+=("$@")
        break
        ;;
      -*)
        log_error "未知选项：$1"
        print_usage >&2
        exit 2
        ;;
      *)
        positional+=("$1")
        shift
        ;;
    esac
  done

  # 未通过 --tag 指定时，若首个位置参数不以 '/' 开头则识别为快捷标签，其余按话题处理
  if [[ ${#positional[@]} -gt 0 ]]; then
    if [[ -z "${RUN_TAG}" && "${positional[0]}" != /* ]]; then
      RUN_TAG="${positional[0]}"
      validate_tag "${RUN_TAG}"
      TOPICS=("${positional[@]:1}")
    else
      TOPICS=("${positional[@]}")
    fi
  fi

  if [[ -n "${EXCLUDE_REGEX}" && ${#TOPICS[@]} -gt 0 ]]; then
    log_error "--exclude 仅用于全量录制，不能与显式话题列表同时指定。"
    exit 2
  fi
}

prepare_ros_environment() {
  log_stage "ROS2 环境与 MCAP 存储插件校验"

  if [[ ! -f "${ROS_SETUP_SCRIPT}" ]]; then
    log_error "未找到 ${ROS_SETUP_SCRIPT}，请确认 ROS 2 Humble 已正确安装。"
    exit 1
  fi

  if [[ ! -f "${ROBOT_CONFIG_FILE}" ]]; then
    log_error "未找到唯一运行配置文件：${ROBOT_CONFIG_FILE}"
    exit 1
  fi

  # ROS 2 setup.bash 内部可能访问未预先声明的变量，仅在加载边界局部放开 nounset
  set +u
  # shellcheck disable=SC1090
  source "${ROS_SETUP_SCRIPT}"
  if [[ -f "${WORKSPACE_SETUP_SCRIPT}" ]]; then
    # shellcheck disable=SC1090
    source "${WORKSPACE_SETUP_SCRIPT}"
    log_info "已加载工作区叠加环境：${WORKSPACE_SETUP_SCRIPT}"
  else
    log_info "未检测到 install/setup.bash，仅使用系统 ROS 2 基础环境（录制自定义消息前请先 colcon build）。"
  fi
  set -u

  # 强制校验 mcap 插件已注册，禁止静默回退到容易损坏和高丢帧的 sqlite3
  # 先将输出读入变量再匹配，避免 pipefail 下 grep -q 提前关闭管道引发 SIGPIPE 误判
  local record_help_output
  record_help_output="$(ros2 bag record --help 2>/dev/null || true)"
  if ! grep -qE -- '--storage \{[^}]*\bmcap\b' <<< "${record_help_output}"; then
    log_error "当前 ROS 2 环境未启用 mcap 存储插件，请先执行 bash scripts/setup_env.sh 安装 ros-humble-rosbag2-storage-mcap。"
    exit 1
  fi
  log_info "MCAP 存储插件校验通过。"
}

write_snapshots() {
  local snapshot_dir="$1"
  log_stage "采集运行前配置与状态快照"

  cp "${ROBOT_CONFIG_FILE}" "${snapshot_dir}/robot.yaml"

  # 采集 Git 版本与本地未提交改动，兼容无 git 命令、无 .git 目录或尚未提交的新仓库
  {
    printf 'recorded_at: %s\n' "$(date --iso-8601=seconds)"
    if ! command -v git >/dev/null 2>&1; then
      printf 'git_repo: GIT_NOT_INSTALLED\n'
    elif git -C "${REPO_ROOT}" rev-parse --is-inside-work-tree >/dev/null 2>&1; then
      printf 'branch: %s\n' "$(git -C "${REPO_ROOT}" symbolic-ref --short HEAD 2>/dev/null || echo 'DETACHED')"
      if git -C "${REPO_ROOT}" rev-parse --verify HEAD >/dev/null 2>&1; then
        printf 'commit: %s\n' "$(git -C "${REPO_ROOT}" rev-parse HEAD)"
      else
        printf 'commit: NO_COMMITS_YET\n'
      fi
      printf '\n--- git status --short ---\n'
      git -C "${REPO_ROOT}" status --short
      printf '\n--- git diff ---\n'
      git -C "${REPO_ROOT}" diff
    else
      printf 'git_repo: NOT_A_GIT_REPOSITORY\n'
    fi
  } > "${snapshot_dir}/git_state.txt"

  # 采集主机、ROS 环境变量、网卡状态与当前可见计算图快照
  {
    printf 'recorded_at: %s\n' "$(date --iso-8601=seconds)"
    printf 'hostname: %s\n' "$(hostname)"
    printf 'kernel: %s\n' "$(uname -a)"
    printf 'ROS_DISTRO: %s\n' "${ROS_DISTRO:-unset}"
    printf 'RMW_IMPLEMENTATION: %s\n' "${RMW_IMPLEMENTATION:-default}"
    printf 'ROS_DOMAIN_ID: %s\n' "${ROS_DOMAIN_ID:-0(default)}"
    printf 'ROS_LOCALHOST_ONLY: %s\n' "${ROS_LOCALHOST_ONLY:-0(default)}"

    printf '\n--- ip -br addr ---\n'
    ip -br addr

    printf '\n--- ros2 node list ---\n'
    if ! timeout "${GRAPH_QUERY_TIMEOUT}" ros2 node list 2>&1; then
      printf '[警告] 查询节点列表超时或返回异常。\n'
    fi

    printf '\n--- ros2 topic list -t ---\n'
    if ! timeout "${GRAPH_QUERY_TIMEOUT}" ros2 topic list -t 2>&1; then
      printf '[警告] 查询话题列表超时或返回异常。\n'
    fi
  } > "${snapshot_dir}/env_state.txt"

  log_info "已写入快照：robot.yaml、git_state.txt、env_state.txt"
}

handle_stop_signal() {
  STOP_REQUESTED="true"
  printf '\n[信息] 收到停止信号，正在等待 ros2 bag 刷盘并完成 MCAP 索引写入...\n'
  # 对外部 kill -TERM 场景显式向录包进程转发 SIGINT，确保 MCAP 尾部索引完整落盘
  if [[ -n "${BAG_PID}" ]] && kill -0 "${BAG_PID}" 2>/dev/null; then
    kill -INT "${BAG_PID}" 2>/dev/null || true
  fi
}

archive_ros_logs() {
  local logs_dir="$1"
  local start_marker="$2"

  if [[ -n "${ROS_LOG_DIR:-}" && -d "${ROS_LOG_DIR}" ]]; then
    mkdir -p "${logs_dir}/ros_logs"
    cp -aL "${ROS_LOG_DIR}/." "${logs_dir}/ros_logs/"
    log_info "已归档 ROS_LOG_DIR 日志：${ROS_LOG_DIR}"
    return 0
  fi

  local default_ros_log_root="${HOME}/.ros/log"
  if [[ ! -d "${default_ros_log_root}" ]]; then
    printf '未发现可用 ROS 2 日志目录（ROS_LOG_DIR 未设置且 %s 不存在）。\n' "${default_ros_log_root}" \
      > "${logs_dir}/ros_logs_note.txt"
    log_info "未检测到 ${default_ros_log_root}，已在 logs/ros_logs_note.txt 中注明。"
    return 0
  fi

  # ROS 2 Humble 默认不在 ~/.ros/log 下建 latest 软链，而是直接平铺节点 .log 文件及按时间戳命名的 launch 子目录
  local archived_count=0
  mkdir -p "${logs_dir}/ros_logs"

  # 1) 归档本次录包期间有写入更新的节点日志文件
  while IFS= read -r -d '' log_file; do
    cp -aL "${log_file}" "${logs_dir}/ros_logs/"
    archived_count=$((archived_count + 1))
  done < <(find "${default_ros_log_root}" -maxdepth 1 -type f -name '*.log' -newer "${start_marker}" -print0)

  # 2) 归档最近一次启动的 launch 日志子目录（awk 扫描全程不提前断管，避免 pipefail SIGPIPE）
  local latest_launch_dir
  latest_launch_dir="$(
    find "${default_ros_log_root}" -maxdepth 1 -mindepth 1 -type d -printf '%T@ %p\n' \
      | awk '$1 > max { max = $1; path = substr($0, index($0, " ") + 1) } END { if (path != "") print path }'
  )"
  if [[ -n "${latest_launch_dir}" ]]; then
    cp -aL "${latest_launch_dir}" "${logs_dir}/ros_logs/"
    archived_count=$((archived_count + 1))
  fi

  if [[ ${archived_count} -gt 0 ]]; then
    log_info "已从 ${default_ros_log_root} 归档 ${archived_count} 项最新 ROS 2 日志至 logs/ros_logs/。"
  else
    rmdir "${logs_dir}/ros_logs" 2>/dev/null || true
    printf '本次录包期间 %s 下未发现新增或活跃的 ROS 2 日志。\n' "${default_ros_log_root}" \
      > "${logs_dir}/ros_logs_note.txt"
    log_info "未检测到本次运行关联的 ROS 2 日志，已在 logs/ros_logs_note.txt 中注明。"
  fi
}

main() {
  parse_args "$@"
  prepare_ros_environment

  local timestamp run_name run_dir bag_dir bag_output_dir logs_dir snapshot_dir record_log
  timestamp="$(date +%Y%m%d_%H%M%S)"
  if [[ -n "${RUN_TAG}" ]]; then
    run_name="${timestamp}_${RUN_TAG}"
  else
    run_name="${timestamp}"
  fi

  run_dir="${RECORDINGS_ROOT}/${run_name}"
  bag_dir="${run_dir}/bag"
  bag_output_dir="${bag_dir}/rosbag"
  logs_dir="${run_dir}/logs"
  snapshot_dir="${run_dir}/snapshot"
  record_log="${logs_dir}/record.log"

  local start_marker="${run_dir}/.start_marker"
  mkdir -p "${bag_dir}" "${logs_dir}" "${snapshot_dir}"
  touch "${start_marker}"
  write_snapshots "${snapshot_dir}"

  local bag_cmd=(ros2 bag record -s mcap -o "${bag_output_dir}")
  if [[ ${#TOPICS[@]} -gt 0 ]]; then
    bag_cmd+=("${TOPICS[@]}")
  else
    bag_cmd+=(-a)
    if [[ -n "${EXCLUDE_REGEX}" ]]; then
      bag_cmd+=(-x "${EXCLUDE_REGEX}")
    fi
  fi

  log_stage "启动 MCAP 话题录制（按 Ctrl+C 优雅停止并收尾归档）"
  log_info "归档目录：${run_dir}"
  log_info "执行命令：${bag_cmd[*]}"

  : > "${record_log}"
  trap 'handle_stop_signal' INT TERM

  # 通过独立 tail 镜像日志而不使用管道，避免 pipefail 提前中断收尾归档逻辑
  tail -n +1 -f "${record_log}" &
  TAIL_PID=$!

  "${bag_cmd[@]}" >> "${record_log}" 2>&1 &
  BAG_PID=$!

  # 循环等待直至 ros2 bag 彻底完成 MCAP 尾部写入并退出
  local bag_exit_code=0
  while kill -0 "${BAG_PID}" 2>/dev/null; do
    wait "${BAG_PID}" || bag_exit_code=$?
  done

  if [[ -n "${TAIL_PID}" ]] && kill -0 "${TAIL_PID}" 2>/dev/null; then
    kill "${TAIL_PID}" 2>/dev/null || true
    wait "${TAIL_PID}" 2>/dev/null || true
  fi
  # 收尾归档与摘要校验耗时短且涉及结果写入，短暂屏蔽重复 Ctrl+C 避免误打断
  trap '' INT
  trap - TERM

  log_stage "归档 ROS 日志与录制结果核验"
  archive_ros_logs "${logs_dir}" "${start_marker}"
  rm -f "${start_marker}"

  if [[ -f "${bag_output_dir}/metadata.yaml" ]]; then
    log_info "正在生成录包信息摘要（ros2 bag info），请稍候..."
    ros2 bag info "${bag_output_dir}" | tee "${snapshot_dir}/bag_info.txt"
  else
    log_error "未生成 ${bag_output_dir}/metadata.yaml，录包可能异常中止，请查看：${record_log}"
    exit 1
  fi

  trap - INT

  # 区分正常 SIGINT/SIGTERM 停机与意外崩溃退出
  if [[ "${STOP_REQUESTED}" != "true" && ${bag_exit_code} -ne 0 ]]; then
    log_error "ros2 bag record 非正常退出（退出码：${bag_exit_code}），详情见：${record_log}"
    exit "${bag_exit_code}"
  fi

  printf '\n[完成] 运行录包归档已保存至：%s\n' "${run_dir}"
}

main "$@"
