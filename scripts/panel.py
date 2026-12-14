#!/usr/bin/env python3
"""gwc2027 独立桌面启动控制面板（基于系统预装 Gtk3 + WebKit2，零外部端口暴露）。

设计原则：
  - 独立桌面窗口 + 单实例防重开：经 Gtk.Application 拥有独立 Dock/Alt+Tab 图标，与浏览器和外部插件完全隔离；
  - 唯一配置真值：直接读取并保留注释回写 src/config/robot.yaml，不生成 commands.json 影子文件；
  - 零硬编码：自动向上定位仓库根，动态扫描 src/config/fields/*.yaml，严禁 sudo 明文密码；
  - 严格安全与优雅退场：Nav2 与键盘遥控双向互斥；关窗时若有服务运行先弹窗确认，确认后按安全顺序停止全部子进程。
"""

from __future__ import annotations

import argparse
from collections import deque
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import ipaddress
import json
import os
from pathlib import Path
import re
import shlex
import shutil
import signal
import subprocess
import sys
import tempfile
import threading
import time
from urllib.parse import parse_qs, urlparse

import yaml


ANSI_ESCAPE_RE = re.compile(r"\x1b\[[0-9;?]*[A-Za-z]|\x1b\][^\x07]*\x07")
TAG_RE = re.compile(r"^[A-Za-z0-9_-]{0,48}$")
FIELD_NAME_RE = re.compile(r"^[A-Za-z_][A-Za-z0-9_]*$")
HOSTNAME_RE = re.compile(r"^[A-Za-z0-9][A-Za-z0-9.-]{0,252}$")
TOP_KEY_RE = re.compile(r"^([A-Za-z0-9_]+):(.*)$")
SUB_KEY_RE = re.compile(r"^(\s+)([A-Za-z0-9_]+):(.*)$")
KEY_VALUE_SPLIT_RE = re.compile(r"^(\s*[A-Za-z0-9_]+:\s*)([^#\r\n]*?)(\s*(#.*)?)$")

SERVICE_ORDER = ("stack", "main", "record", "teleop")
SERVICE_LABELS = {
    "stack": "底层运行栈",
    "main": "比赛总控",
    "record": "运行录包",
    "teleop": "键盘遥控",
}
APP_ID = "org.gwc2027.panel"
WM_CLASS = "gwc2027-panel"
WINDOW_TITLE = "gwc2027 机器人控制面板"
WINDOW_ICON = "applications-engineering"
WINDOW_WIDTH = 1220
WINDOW_HEIGHT = 820
APT_GUI_PACKAGES = "python3-gi gir1.2-gtk-3.0 gir1.2-webkit2-4.0"


def locate_repo_root() -> Path:
    """从 scripts/panel.py 定位包含 src/config/robot.yaml 的仓库根目录。"""
    candidate = Path(__file__).resolve().parents[1]
    if (candidate / "src" / "config" / "robot.yaml").is_file():
        return candidate
    raise FileNotFoundError(f"无法在 {candidate} 下找到 src/config/robot.yaml")


def discover_fields(repo_root: Path) -> list[dict]:
    """动态扫描 src/config/fields/*.yaml，过滤 *_map.yaml 等非场地配置文件。"""
    fields_dir = repo_root / "src" / "config" / "fields"
    control_fields_dir = repo_root / "src" / "robot_control" / "fields"
    if not fields_dir.is_dir():
        return []

    found: list[dict] = []
    for path in sorted(fields_dir.glob("*.yaml")):
        if path.name.endswith("_map.yaml"):
            continue
        try:
            data = yaml.safe_load(path.read_text(encoding="utf-8"))
        except Exception:
            continue
        if not isinstance(data, dict) or "map" not in data or "start_pose" not in data:
            continue
        name = path.stem
        found.append(
            {
                "name": name,
                "map": str(data.get("map", "")),
                "has_control_points": (control_fields_dir / f"{name}.py").is_file(),
            }
        )
    return found


def load_robot_settings(robot_yaml_path: Path) -> dict:
    """读取唯一运行配置 robot.yaml 中的面板关键参数。"""
    raw = yaml.safe_load(robot_yaml_path.read_text(encoding="utf-8"))
    if not isinstance(raw, dict):
        raise ValueError(f"配置文件格式非法：{robot_yaml_path}")
    return {
        "robot_id": int(raw["robot_id"]),
        "field": str(raw["field"]).strip(),
        "mcu_address": str(raw["chassis"]["mcu_address"]).strip(),
        "mode": str(raw["localization"]["mode"]).strip(),
        "ptp": bool(raw["ptp"]["enabled"]),
        "vision": bool(raw["vision"]["enabled"]),
    }


def _format_yaml_scalar(value) -> str:
    if isinstance(value, bool):
        return "true" if value else "false"
    if isinstance(value, int):
        return str(value)
    return str(value).strip()


def patch_robot_yaml_text(original_text: str, updates: dict[tuple[str | None, str], object]) -> str:
    """原地更新 robot.yaml 指定标量键值，完整保留全部注释、空行与顺序。"""
    if not updates:
        return original_text

    matched: set[tuple[str | None, str]] = set()
    lines = original_text.splitlines(keepends=True)
    new_lines: list[str] = []
    current_section: str | None = None

    for line in lines:
        stripped = line.lstrip()
        if not stripped or stripped.startswith("#"):
            new_lines.append(line)
            continue

        top_match = TOP_KEY_RE.match(line)
        if top_match:
            key = top_match.group(1)
            rest = top_match.group(2).split("#", 1)[0].strip()
            if rest == "":
                current_section = key
                new_lines.append(line)
                continue
            current_section = None
            target_key = (None, key)
        else:
            sub_match = SUB_KEY_RE.match(line)
            if sub_match and current_section is not None:
                target_key = (current_section, sub_match.group(2))
            else:
                new_lines.append(line)
                continue

        if target_key not in updates:
            new_lines.append(line)
            continue

        ending = "\n" if line.endswith("\n") else ""
        body = line[:-1] if ending else line
        kv_match = KEY_VALUE_SPLIT_RE.match(body)
        if not kv_match:
            raise ValueError(f"无法安全改写配置行：{body!r}")

        prefix, _old_val, suffix, comment = (
            kv_match.group(1),
            kv_match.group(2),
            kv_match.group(3),
            kv_match.group(4),
        )
        formatted = _format_yaml_scalar(updates[target_key])
        if comment:
            spacer = suffix[: len(suffix) - len(comment)]
            if not spacer:
                spacer = " "
            rebuilt = f"{prefix}{formatted}{spacer}{comment}{ending}"
        else:
            rebuilt = f"{prefix}{formatted}{ending}"

        new_lines.append(rebuilt)
        matched.add(target_key)

    missing = set(updates.keys()) - matched
    if missing:
        raise KeyError(f"robot.yaml 中未找到目标键：{sorted(missing)}")

    patched = "".join(new_lines)
    parsed = yaml.safe_load(patched)
    if not isinstance(parsed, dict):
        raise ValueError("改写后的 robot.yaml 解析异常")

    for (section, key), expected in updates.items():
        actual = parsed[key] if section is None else parsed[section][key]
        if actual != expected:
            raise ValueError(f"回写校验失败 {section}.{key}: 期望={expected!r}, 实际={actual!r}")
    return patched


def _validate_mcu_address(addr: str) -> str:
    clean = addr.strip()
    if not clean:
        raise ValueError("STM32 地址不能为空")
    try:
        ipaddress.ip_address(clean)
        return clean
    except ValueError:
        if HOSTNAME_RE.match(clean):
            return clean
    raise ValueError(f"非法的 STM32 IP/主机名：{addr!r}")


def save_robot_settings(repo_root: Path, patch: dict) -> dict:
    """校验并原子回写 src/config/robot.yaml，保留全部注释。"""
    robot_yaml_path = repo_root / "src" / "config" / "robot.yaml"
    known_fields = {item["name"] for item in discover_fields(repo_root)}
    updates: dict[tuple[str | None, str], object] = {}

    if "robot_id" in patch:
        robot_id = int(patch["robot_id"])
        if robot_id not in (1, 2):
            raise ValueError(f"同构双车车号仅允许 1 或 2，实际={robot_id}")
        updates[(None, "robot_id")] = robot_id

    if "field" in patch:
        field_name = str(patch["field"]).strip()
        if not FIELD_NAME_RE.match(field_name) or field_name not in known_fields:
            raise ValueError(f"未找到合法场地配置：{field_name!r}")
        updates[(None, "field")] = field_name

    if "mcu_address" in patch:
        updates[("chassis", "mcu_address")] = _validate_mcu_address(str(patch["mcu_address"]))

    if "mode" in patch:
        mode = str(patch["mode"]).strip()
        if mode not in ("nav", "mapping"):
            raise ValueError(f"mode 仅允许 nav 或 mapping，实际={mode!r}")
        updates[("localization", "mode")] = mode

    if "ptp" in patch:
        updates[("ptp", "enabled")] = bool(patch["ptp"])

    if "vision" in patch:
        updates[("vision", "enabled")] = bool(patch["vision"])

    if not updates:
        return load_robot_settings(robot_yaml_path)

    original_text = robot_yaml_path.read_text(encoding="utf-8")
    patched_text = patch_robot_yaml_text(original_text, updates)

    fd, tmp_name = tempfile.mkstemp(prefix=".robot_yaml_", dir=str(robot_yaml_path.parent))
    try:
        with os.fdopen(fd, "w", encoding="utf-8") as tmp_file:
            tmp_file.write(patched_text)
        os.replace(tmp_name, robot_yaml_path)
    except Exception:
        if os.path.exists(tmp_name):
            os.unlink(tmp_name)
        raise

    return load_robot_settings(robot_yaml_path)


def build_ros_shell_cmd(repo_root: Path, inner_cmd: str) -> list[str]:
    """构造带 ROS 2 环境加载与 CycloneDDS 统一的 bash 执行命令。"""
    ros_setup = Path("/opt/ros/humble/setup.bash")
    ws_setup = repo_root / "install" / "setup.bash"
    if not ros_setup.is_file():
        raise FileNotFoundError(f"未找到 ROS 2 Humble 环境脚本：{ros_setup}")
    if not ws_setup.is_file():
        raise FileNotFoundError(
            f"尚未编译工作区（缺少 {ws_setup}），请先运行 colcon build --symlink-install"
        )
    script = (
        f"source {shlex.quote(str(ros_setup))} && "
        f"source {shlex.quote(str(ws_setup))} && "
        f"{inner_cmd}"
    )
    return ["bash", "-c", script]


class ManagedService:
    """单个受控子进程状态与环形日志缓冲。"""

    def __init__(self, name: str, max_lines: int = 600) -> None:
        self.name = name
        self.proc: subprocess.Popen | None = None
        self.status: str = "stopped"  # stopped | running | stopping | error
        self.exit_code: int | None = None
        self.started_at: float | None = None
        self.command_display: str = ""
        self.options: dict = {}
        self.pid_file: Path | None = None
        self.logs: deque[tuple[int, str]] = deque(maxlen=max_lines)
        self.next_seq: int = 1

    def append_log(self, text: str) -> None:
        clean = ANSI_ESCAPE_RE.sub("", text.rstrip("\r\n"))
        if not clean:
            return
        stamp = time.strftime("%H:%M:%S")
        self.logs.append((self.next_seq, f"[{stamp}] {clean}"))
        self.next_seq += 1


class ServiceManager:
    """统一管理底层栈、总控、录包、键盘遥控与 wait_ready 就绪探针。"""

    def __init__(self, repo_root: Path) -> None:
        self.repo_root = repo_root
        self._lock = threading.RLock()
        self.services: dict[str, ManagedService] = {
            name: ManagedService(name) for name in SERVICE_ORDER
        }
        self.probe_state: dict = {
            "status": "idle",  # idle | checking | ready | timeout | error
            "message": "尚未检测",
            "updated_at": None,
        }
        self._probe_proc: subprocess.Popen | None = None
        self._probe_gen: int = 0

    def _base_env(self) -> dict[str, str]:
        env = os.environ.copy()
        env.setdefault("RMW_IMPLEMENTATION", "rmw_cyclonedds_cpp")
        env["PYTHONUNBUFFERED"] = "1"
        return env

    def _is_running_unlocked(self, name: str) -> bool:
        svc = self.services[name]
        return svc.proc is not None and svc.proc.poll() is None

    def _refresh_process_states_unlocked(self) -> None:
        for svc in self.services.values():
            if svc.proc is not None and svc.proc.poll() is not None:
                code = svc.proc.returncode
                svc.exit_code = code
                if svc.status != "stopping":
                    svc.status = "stopped" if code in (0, -2, -15, 130, 143) else "error"
                else:
                    svc.status = "stopped"
                svc.proc = None
                self._cleanup_pid_file(svc)

    @staticmethod
    def _cleanup_pid_file(svc: ManagedService) -> None:
        if svc.pid_file is not None:
            try:
                svc.pid_file.unlink(missing_ok=True)
            except OSError:
                pass
            svc.pid_file = None

    def _stream_output(self, name: str, proc: subprocess.Popen) -> None:
        assert proc.stdout is not None
        try:
            for raw_line in iter(proc.stdout.readline, ""):
                with self._lock:
                    self.services[name].append_log(raw_line)
        except Exception as exc:
            with self._lock:
                self.services[name].append_log(f"[日志流异常] {exc}")
        finally:
            try:
                proc.stdout.close()
            except Exception:
                pass
            code = proc.wait()
            with self._lock:
                svc = self.services[name]
                if svc.proc is proc:
                    svc.exit_code = code
                    was_stopping = svc.status == "stopping"
                    svc.status = (
                        "stopped"
                        if (was_stopping or code in (0, -2, -15, 130, 143))
                        else "error"
                    )
                    svc.proc = None
                    self._cleanup_pid_file(svc)
                    svc.append_log(f"[面板] 进程已退出（退出码 {code}）")
                    if name == "stack":
                        self._cancel_probe_unlocked("底层运行栈已停止")

    def _spawn_unlocked(
        self,
        name: str,
        argv: list[str],
        display: str,
        options: dict,
        pid_file: Path | None = None,
    ) -> None:
        svc = self.services[name]
        svc.append_log(f"[面板] 启动：{display}")
        proc = subprocess.Popen(
            argv,
            cwd=str(self.repo_root),
            env=self._base_env(),
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            encoding="utf-8",
            errors="replace",
            bufsize=1,
            start_new_session=True,
        )
        svc.proc = proc
        svc.status = "running"
        svc.exit_code = None
        svc.started_at = time.time()
        svc.command_display = display
        svc.options = dict(options)
        svc.pid_file = pid_file
        threading.Thread(
            target=self._stream_output,
            args=(name, proc),
            name=f"panel_log_{name}",
            daemon=True,
        ).start()

    def _stack_uses_nav_unlocked(self) -> bool:
        if not self._is_running_unlocked("stack"):
            return False
        opts = self.services["stack"].options
        return opts.get("mode", "nav") == "nav" and bool(opts.get("navigation", True))

    def start_service(self, name: str, payload: dict) -> dict:
        if name not in self.services:
            raise ValueError(f"未知服务名：{name}")

        with self._lock:
            self._refresh_process_states_unlocked()
            if self._is_running_unlocked(name):
                raise RuntimeError(f"{SERVICE_LABELS[name]}已在运行中")

            robot_cfg = load_robot_settings(self.repo_root / "src" / "config" / "robot.yaml")
            known_fields = {item["name"] for item in discover_fields(self.repo_root)}

            if name == "stack":
                mode = str(payload.get("mode", robot_cfg["mode"])).strip()
                if mode not in ("nav", "mapping"):
                    raise ValueError(f"非法模式：{mode!r}")
                field = str(payload.get("field", robot_cfg["field"])).strip()
                if field not in known_fields:
                    raise ValueError(f"场地配置不存在：{field!r}")
                ptp = bool(payload.get("ptp", robot_cfg["ptp"]))
                vision = bool(payload.get("vision", robot_cfg["vision"]))
                navigation = bool(payload.get("navigation", True))
                rviz = bool(payload.get("rviz", False))

                if mode == "nav" and navigation and self._is_running_unlocked("teleop"):
                    raise PermissionError(
                        "键盘遥控正在运行，严禁与 Nav2 并发抢占 /cmd_vel！请先停止键盘遥控。"
                    )

                launch_args = [
                    f"mode:={mode}",
                    f"field:={field}",
                    f"ptp:={'true' if ptp else 'false'}",
                    f"vision:={'true' if vision else 'false'}",
                    f"navigation:={'true' if navigation else 'false'}",
                    f"rviz:={'true' if rviz else 'false'}",
                ]
                inner = "exec ros2 launch bringup robot.launch.py " + " ".join(launch_args)
                argv = build_ros_shell_cmd(self.repo_root, inner)
                opts = {
                    "mode": mode,
                    "field": field,
                    "ptp": ptp,
                    "vision": vision,
                    "navigation": navigation,
                    "rviz": rviz,
                }
                self._spawn_unlocked("stack", argv, "ros2 launch bringup robot.launch.py " + " ".join(launch_args), opts)
                self._start_probe_unlocked(
                    require_nav=(mode == "nav" and navigation),
                    require_vision=vision,
                    timeout=30.0,
                )

            elif name == "main":
                argv = build_ros_shell_cmd(
                    self.repo_root,
                    "exec python3 -u src/robot_control/main.py",
                )
                self._spawn_unlocked("main", argv, "python3 -u src/robot_control/main.py", {})

            elif name == "record":
                tag = str(payload.get("tag", "")).strip()
                if not TAG_RE.match(tag):
                    raise ValueError("录包标签仅允许字母、数字、下划线和短横线（最多 48 字符）")
                exclude_images = bool(payload.get("exclude_images", False))
                cmd_parts = ["bash", str(self.repo_root / "scripts" / "record_run.sh")]
                if tag:
                    cmd_parts.extend(["-t", tag])
                if exclude_images:
                    cmd_parts.extend(["-x", ".*image.*"])
                display = " ".join(
                    shlex.quote(p) if " " in p or "*" in p else p
                    for p in ["bash", "scripts/record_run.sh", *cmd_parts[2:]]
                )
                self._spawn_unlocked(
                    "record",
                    cmd_parts,
                    display,
                    {"tag": tag, "exclude_images": exclude_images},
                )

            elif name == "teleop":
                if self._stack_uses_nav_unlocked():
                    raise PermissionError(
                        "当前底层栈正在运行 Nav2 导航，严禁并发启动键盘遥控！请先关闭 navigation 或切换 mapping 模式。"
                    )
                has_display = bool(os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY"))
                term_bin = shutil.which("gnome-terminal")
                if not has_display or not term_bin:
                    raise ValueError(
                        "当前处于无桌面环境（无 DISPLAY 或未安装 gnome-terminal），请在 SSH 终端运行："
                        "RMW_IMPLEMENTATION=rmw_cyclonedds_cpp ros2 run teleop_twist_keyboard teleop_twist_keyboard"
                    )

                pid_file = Path(tempfile.gettempdir()) / f"gwc2027_teleop_{os.getpid()}_{int(time.time() * 1000)}.pid"
                ros_setup = shlex.quote("/opt/ros/humble/setup.bash")
                ws_setup = shlex.quote(str(self.repo_root / "install" / "setup.bash"))
                bash_body = (
                    f"echo $$ > {shlex.quote(str(pid_file))}; "
                    f"export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp; "
                    f"source {ros_setup} && source {ws_setup} && "
                    f"exec ros2 run teleop_twist_keyboard teleop_twist_keyboard"
                )
                argv = [
                    term_bin,
                    "--wait",
                    "--title",
                    "gwc2027 键盘遥控 (按 Ctrl+C 停止)",
                    "--geometry=82x24",
                    "--",
                    "bash",
                    "-c",
                    bash_body,
                ]
                self._spawn_unlocked(
                    "teleop",
                    argv,
                    "gnome-terminal -> ros2 run teleop_twist_keyboard teleop_twist_keyboard",
                    {},
                    pid_file=pid_file,
                )

            return self.get_state()

    def stop_service(self, name: str) -> dict:
        if name not in self.services:
            raise ValueError(f"未知服务名：{name}")

        with self._lock:
            self._refresh_process_states_unlocked()
            svc = self.services[name]
            proc = svc.proc
            pid_file = svc.pid_file
            if proc is None or proc.poll() is not None:
                svc.status = "stopped"
                svc.proc = None
                self._cleanup_pid_file(svc)
                if name == "stack":
                    self._cancel_probe_unlocked("底层运行栈未运行")
                return self.get_state()

            svc.status = "stopping"
            svc.append_log("[面板] 正在优雅停止...")
            if name == "stack":
                self._cancel_probe_unlocked("底层运行栈正在停止")

        # 锁外等待子进程退出，避免阻塞面板轮询与其他服务操作
        if name == "record":
            # 仅向 record_run.sh 主进程发 SIGTERM，由其向 ros2 bag 转发 SIGINT 写完 MCAP 尾部索引
            try:
                proc.terminate()
            except ProcessLookupError:
                pass
            self._wait_then_escalate(proc, first_wait=15.0, term_wait=3.0)
        elif name == "teleop":
            self._stop_teleop_terminal(proc, pid_file)
        else:
            self._signal_pg(proc.pid, signal.SIGINT)
            wait_sec = 10.0 if name == "stack" else 6.0
            self._wait_then_escalate(proc, first_wait=wait_sec, term_wait=3.0)

        with self._lock:
            self._refresh_process_states_unlocked()
            return self.get_state()

    def _stop_teleop_terminal(self, proc: subprocess.Popen, pid_file: Path | None) -> None:
        if pid_file is not None and pid_file.is_file():
            try:
                inner_pid = int(pid_file.read_text(encoding="utf-8").strip())
                os.kill(inner_pid, signal.SIGINT)
                time.sleep(0.4)
                try:
                    os.kill(inner_pid, signal.SIGTERM)
                except ProcessLookupError:
                    pass
            except (ValueError, ProcessLookupError, PermissionError, OSError):
                pass
        self._signal_pg(proc.pid, signal.SIGTERM)
        self._wait_then_escalate(proc, first_wait=3.0, term_wait=1.5)

    @staticmethod
    def _signal_pg(pid: int, sig: int) -> None:
        try:
            os.killpg(pid, sig)
        except ProcessLookupError:
            pass
        except PermissionError:
            try:
                os.kill(pid, sig)
            except ProcessLookupError:
                pass

    def _wait_then_escalate(self, proc: subprocess.Popen, first_wait: float, term_wait: float) -> None:
        try:
            proc.wait(timeout=first_wait)
            return
        except subprocess.TimeoutExpired:
            pass
        self._signal_pg(proc.pid, signal.SIGTERM)
        try:
            proc.wait(timeout=term_wait)
            return
        except subprocess.TimeoutExpired:
            pass
        self._signal_pg(proc.pid, signal.SIGKILL)
        try:
            proc.wait(timeout=2.0)
        except subprocess.TimeoutExpired:
            pass

    def _cancel_probe_unlocked(self, message: str) -> None:
        self._probe_gen += 1
        proc = self._probe_proc
        self._probe_proc = None
        if proc is not None and proc.poll() is None:
            self._signal_pg(proc.pid, signal.SIGTERM)
        self.probe_state = {
            "status": "idle",
            "message": message,
            "updated_at": time.strftime("%H:%M:%S"),
        }

    def run_probe(self, payload: dict) -> dict:
        with self._lock:
            self._refresh_process_states_unlocked()
            stack_opts = self.services["stack"].options if self._is_running_unlocked("stack") else {}
            default_nav = stack_opts.get("mode", "nav") == "nav" and bool(stack_opts.get("navigation", True))
            default_vis = bool(stack_opts.get("vision", False))
            require_nav = bool(payload.get("require_nav", default_nav))
            require_vision = bool(payload.get("require_vision", default_vis))
            require_base_tf = bool(payload.get("require_base_tf", False))
            timeout = min(60.0, max(2.0, float(payload.get("timeout", 15.0))))
            self._start_probe_unlocked(
                require_nav=require_nav,
                require_vision=require_vision,
                require_base_tf=require_base_tf,
                timeout=timeout,
            )
            return self.get_state()

    def _start_probe_unlocked(
        self,
        *,
        require_nav: bool,
        require_vision: bool,
        require_base_tf: bool = False,
        timeout: float = 25.0,
    ) -> None:
        self._cancel_probe_unlocked("正在启动就绪检测...")
        gen = self._probe_gen
        args = [f"--timeout {timeout:.1f}"]
        if not require_nav:
            args.append("--no-nav")
        if require_vision:
            args.append("--require-vision")
        if require_base_tf:
            args.append("--require-base-tf")

        inner = "exec ros2 run bringup wait_ready " + " ".join(args)
        try:
            argv = build_ros_shell_cmd(self.repo_root, inner)
        except Exception as exc:
            self.probe_state = {
                "status": "error",
                "message": str(exc),
                "updated_at": time.strftime("%H:%M:%S"),
            }
            return

        self.probe_state = {
            "status": "checking",
            "message": "正在等待 ROS 图与 TF 就绪（wait_ready）...",
            "updated_at": time.strftime("%H:%M:%S"),
        }
        threading.Thread(
            target=self._run_probe_thread,
            args=(gen, argv),
            name="panel_wait_ready",
            daemon=True,
        ).start()

    def _run_probe_thread(self, gen: int, argv: list[str]) -> None:
        proc = subprocess.Popen(
            argv,
            cwd=str(self.repo_root),
            env=self._base_env(),
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            encoding="utf-8",
            errors="replace",
            start_new_session=True,
        )
        with self._lock:
            if gen != self._probe_gen:
                self._signal_pg(proc.pid, signal.SIGTERM)
                return
            self._probe_proc = proc

        output, _ = proc.communicate()
        clean_lines = [
            ANSI_ESCAPE_RE.sub("", line).strip()
            for line in output.splitlines()
            if line.strip()
        ]
        summary = clean_lines[-1] if clean_lines else f"wait_ready 退出码 {proc.returncode}"

        with self._lock:
            if gen != self._probe_gen:
                return
            self._probe_proc = None
            if proc.returncode == 0:
                status = "ready"
            elif "TIMEOUT" in summary or proc.returncode == 1:
                status = "timeout"
            else:
                status = "error"
            self.probe_state = {
                "status": status,
                "message": summary,
                "updated_at": time.strftime("%H:%M:%S"),
            }
            self.services["stack"].append_log(f"[就绪门控] {summary}")

    def running_service_labels(self) -> list[str]:
        """返回当前仍在运行中的受控服务中文名列表（供关窗前安全确认提示）。"""
        with self._lock:
            self._refresh_process_states_unlocked()
            return [
                SERVICE_LABELS[name]
                for name in SERVICE_ORDER
                if self._is_running_unlocked(name)
            ]

    def stop_all(self) -> dict:
        """按安全顺序全部停止：先停运动下发（main/teleop），再落盘录包（record），最后退底层栈（stack）。"""
        for name in ("main", "teleop", "record", "stack"):
            self.stop_service(name)
        return self.get_state()

    def clear_logs(self, name: str) -> None:
        if name not in self.services:
            raise ValueError(f"未知服务名：{name}")
        with self._lock:
            self.services[name].logs.clear()

    def get_logs(self, name: str, since: int = 0) -> dict:
        if name not in self.services:
            raise ValueError(f"未知服务名：{name}")
        with self._lock:
            svc = self.services[name]
            lines = [{"seq": seq, "text": text} for seq, text in svc.logs if seq > since]
            return {"service": name, "lines": lines, "next_seq": svc.next_seq}

    def get_state(self) -> dict:
        with self._lock:
            self._refresh_process_states_unlocked()
            robot_cfg = load_robot_settings(self.repo_root / "src" / "config" / "robot.yaml")
            fields = discover_fields(self.repo_root)
            services_out = {}
            for name in SERVICE_ORDER:
                svc = self.services[name]
                services_out[name] = {
                    "label": SERVICE_LABELS[name],
                    "status": svc.status,
                    "pid": svc.proc.pid if svc.proc is not None else None,
                    "exit_code": svc.exit_code,
                    "uptime": round(time.time() - svc.started_at, 1)
                    if (svc.status == "running" and svc.started_at is not None)
                    else 0.0,
                    "command": svc.command_display,
                    "options": svc.options,
                }
            return {
                "repo_root": str(self.repo_root),
                "config": robot_cfg,
                "fields": fields,
                "services": services_out,
                "probe": dict(self.probe_state),
                "teleop_blocked": self._stack_uses_nav_unlocked(),
                "has_desktop": bool(
                    (os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY"))
                    and shutil.which("gnome-terminal")
                ),
            }


HTML_PAGE = r"""<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1.0">
<title>gwc2027 机器人启动控制面板</title>
<style>
  :root {
    color-scheme: dark;
    --bg: #0f172a;
    --card: #1e293b;
    --card-border: #334155;
    --text: #f1f5f9;
    --muted: #94a3b8;
    --green: #22c55e;
    --green-bg: rgba(34, 197, 94, 0.16);
    --amber: #f59e0b;
    --amber-bg: rgba(245, 158, 11, 0.16);
    --red: #ef4444;
    --red-bg: rgba(239, 68, 68, 0.16);
    --blue: #38bdf8;
    --blue-bg: rgba(56, 189, 248, 0.16);
  }
  * { box-sizing: border-box; }
  body {
    margin: 0;
    font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", "PingFang SC", "Noto Sans CJK SC", sans-serif;
    background: var(--bg);
    color: var(--text);
    line-height: 1.45;
  }
  .wrap { max-width: 1180px; margin: 0 auto; padding: 16px; }
  .topbar {
    display: flex; flex-wrap: wrap; align-items: center; justify-content: space-between;
    gap: 12px; background: var(--card); border: 1px solid var(--card-border);
    border-radius: 12px; padding: 14px 18px; margin-bottom: 14px;
  }
  .brand { display: flex; align-items: center; gap: 10px; }
  .brand h1 { margin: 0; font-size: 18px; letter-spacing: 0.3px; }
  .chip {
    font-size: 12px; padding: 3px 9px; border-radius: 999px;
    background: var(--blue-bg); color: var(--blue); font-weight: 600;
  }
  .cfg-row { display: flex; flex-wrap: wrap; align-items: center; gap: 10px; }
  label.inline { display: inline-flex; align-items: center; gap: 6px; font-size: 13px; color: var(--muted); }
  select, input[type="text"] {
    background-color: #0f172a; color: var(--text); border: 1px solid #475569;
    border-radius: 7px; padding: 6px 10px; font-size: 13px;
  }
  /* 禁用 WebKitGTK 原生浅色 menulist 外观，避免深色文字配白底看不清 */
  select {
    -webkit-appearance: none; appearance: none;
    padding-right: 28px; cursor: pointer;
    background-image: url("data:image/svg+xml,%3Csvg xmlns='http://www.w3.org/2000/svg' width='12' height='12' viewBox='0 0 12 12'%3E%3Cpath d='M2.5 4.25L6 7.75l3.5-3.5' stroke='%23cbd5e1' stroke-width='1.5' stroke-linecap='round' stroke-linejoin='round' fill='none'/%3E%3C/svg%3E");
    background-repeat: no-repeat; background-position: right 9px center;
  }
  select option { background-color: #0f172a; color: var(--text); }
  input[type="text"]:focus, select:focus { outline: none; border-color: var(--blue); }
  button {
    border: none; border-radius: 8px; padding: 8px 14px; font-size: 13px; font-weight: 600;
    cursor: pointer; transition: opacity 0.15s, transform 0.05s;
  }
  button:active { transform: translateY(1px); }
  button:disabled { opacity: 0.45; cursor: not-allowed; }
  .btn-start { background: #16a34a; color: #fff; }
  .btn-stop { background: #dc2626; color: #fff; }
  .btn-danger { background: #b91c1c; color: #fff; }
  .btn-sec { background: #334155; color: var(--text); }
  .btn-sec:hover:not(:disabled), .btn-start:hover:not(:disabled), .btn-stop:hover:not(:disabled), .btn-danger:hover:not(:disabled) { opacity: 0.9; }
  .toast {
    display: none; padding: 10px 14px; border-radius: 8px; margin-bottom: 12px; font-size: 13px;
    border: 1px solid transparent;
  }
  .toast.show { display: block; }
  .toast.ok { background: var(--green-bg); border-color: var(--green); color: #bbf7d0; }
  .toast.err { background: var(--red-bg); border-color: var(--red); color: #fecaca; }
  .grid {
    display: grid; grid-template-columns: repeat(auto-fit, minmax(265px, 1fr));
    gap: 12px; margin-bottom: 14px;
  }
  .card {
    background: var(--card); border: 1px solid var(--card-border);
    border-radius: 12px; padding: 14px 16px; display: flex; flex-direction: column; gap: 10px;
  }
  .card-head { display: flex; align-items: center; justify-content: space-between; gap: 8px; }
  .card-title { font-size: 15px; font-weight: 700; }
  .badge {
    font-size: 12px; font-weight: 600; padding: 3px 9px; border-radius: 999px;
    display: inline-flex; align-items: center; gap: 5px;
  }
  .badge.stopped { background: #334155; color: #cbd5e1; }
  .badge.running, .badge.ready { background: var(--green-bg); color: var(--green); }
  .badge.stopping, .badge.checking { background: var(--amber-bg); color: var(--amber); }
  .badge.error, .badge.timeout { background: var(--red-bg); color: var(--red); }
  .badge.idle { background: #334155; color: #94a3b8; }
  .toggles { display: flex; flex-wrap: wrap; gap: 8px 14px; font-size: 13px; color: #cbd5e1; }
  .toggles label { display: inline-flex; align-items: center; gap: 5px; cursor: pointer; }
  .hint { font-size: 12px; color: var(--muted); word-break: break-all; }
  .warn { font-size: 12px; color: #fde68a; background: var(--amber-bg); padding: 6px 9px; border-radius: 7px; }
  .actions { display: flex; gap: 8px; margin-top: auto; flex-wrap: wrap; }
  .probe-bar {
    display: flex; flex-wrap: wrap; align-items: center; justify-content: space-between; gap: 10px;
    background: #162032; border: 1px solid var(--card-border); border-radius: 10px;
    padding: 10px 14px; margin-bottom: 14px; font-size: 13px;
  }
  .probe-msg { flex: 1; min-width: 200px; color: #cbd5e1; font-family: ui-monospace, SFMono-Regular, Menlo, monospace; font-size: 12px; }
  .log-box {
    background: #020617; border: 1px solid var(--card-border); border-radius: 12px; overflow: hidden;
  }
  .tabs {
    display: flex; flex-wrap: wrap; align-items: center; justify-content: space-between;
    background: var(--card); border-bottom: 1px solid var(--card-border); padding: 6px 10px; gap: 8px;
  }
  .tab-group { display: flex; gap: 6px; flex-wrap: wrap; }
  .tab {
    background: transparent; color: var(--muted); padding: 6px 12px; border-radius: 7px; font-size: 13px;
  }
  .tab.active { background: #0f172a; color: var(--blue); border: 1px solid #334155; }
  pre#log-content {
    margin: 0; padding: 12px 14px; height: 320px; overflow-y: auto;
    font-family: ui-monospace, SFMono-Regular, Menlo, Consolas, monospace;
    font-size: 12px; line-height: 1.5; color: #e2e8f0; white-space: pre-wrap; word-break: break-word;
  }
</style>
</head>
<body>
<div class="wrap">
  <div class="topbar">
    <div class="brand">
      <h1>gwc2027 控制面板</h1>
      <span class="chip" id="repo-chip">CycloneDDS</span>
    </div>
    <div class="cfg-row">
      <label class="inline">车号
        <select id="cfg-robot-id">
          <option value="1">1 号车 (A架)</option>
          <option value="2">2 号车 (B架)</option>
        </select>
      </label>
      <label class="inline">场地
        <select id="cfg-field"></select>
      </label>
      <label class="inline">STM32 IP
        <input type="text" id="cfg-mcu" style="width: 128px;" placeholder="192.168.1.188">
      </label>
      <button class="btn-sec" id="btn-save-cfg">写入 robot.yaml</button>
      <button class="btn-danger" id="btn-stop-all">全部停止</button>
    </div>
  </div>

  <div id="toast" class="toast"></div>

  <div class="probe-bar">
    <span class="badge idle" id="probe-badge">就绪检测：未运行</span>
    <span class="probe-msg" id="probe-msg">启动底层栈后自动运行 bringup/wait_ready 核验 ROS 图与 TF</span>
    <div style="display:flex; gap:8px; align-items:center;">
      <label class="inline" style="color:#cbd5e1;"><input type="checkbox" id="probe-base-tf"> 要求 map→base_link</label>
      <button class="btn-sec" id="btn-reprobe">重测就绪</button>
    </div>
  </div>

  <div class="grid">
    <div class="card">
      <div class="card-head">
        <span class="card-title">1. 底层运行栈</span>
        <span class="badge stopped" id="badge-stack">未运行</span>
      </div>
      <div class="toggles">
        <label>模式
          <select id="opt-mode">
            <option value="nav">nav (导航)</option>
            <option value="mapping">mapping (建图)</option>
          </select>
        </label>
        <label><input type="checkbox" id="opt-nav" checked> Nav2</label>
        <label><input type="checkbox" id="opt-ptp"> PTP</label>
        <label><input type="checkbox" id="opt-vision"> 视觉</label>
        <label><input type="checkbox" id="opt-rviz"> RViz</label>
      </div>
      <div class="hint" id="meta-stack">ros2 launch bringup robot.launch.py</div>
      <div class="actions">
        <button class="btn-start" id="btn-stack" onclick="toggleService('stack')">启动底层栈</button>
        <button class="btn-sec" id="btn-save-defaults" title="将模式/PTP/视觉写入 robot.yaml">设为默认</button>
      </div>
    </div>

    <div class="card">
      <div class="card-head">
        <span class="card-title">2. 比赛总控</span>
        <span class="badge stopped" id="badge-main">未运行</span>
      </div>
      <div class="hint">直接运行 <code>python3 src/robot_control/main.py</code>，按当前 <code>robot.yaml</code> 的车号与场地执行；停止自动发 SIGINT 急停。</div>
      <div class="hint" id="meta-main">未启动</div>
      <div class="actions">
        <button class="btn-start" id="btn-main" onclick="toggleService('main')">启动比赛总控</button>
      </div>
    </div>

    <div class="card">
      <div class="card-head">
        <span class="card-title">3. MCAP 运行录包</span>
        <span class="badge stopped" id="badge-record">未运行</span>
      </div>
      <div class="cfg-row">
        <input type="text" id="opt-rec-tag" placeholder="标签（可选，如 real01）" style="flex:1; min-width:130px;">
        <label class="inline" style="color:#cbd5e1;"><input type="checkbox" id="opt-rec-noimg"> 排除图像</label>
      </div>
      <div class="hint" id="meta-record">归档至 recordings/&lt;时间&gt;_&lt;标签&gt;/（停止自动刷盘写索引）</div>
      <div class="actions">
        <button class="btn-start" id="btn-record" onclick="toggleService('record')">开始录包</button>
      </div>
    </div>

    <div class="card">
      <div class="card-head">
        <span class="card-title">4. 手动键盘遥控</span>
        <span class="badge stopped" id="badge-teleop">未运行</span>
      </div>
      <div class="warn" id="teleop-warn" style="display:none;">Nav2 正在运行，已锁定键盘遥控防止抢占 /cmd_vel。请先取消勾选 Nav2 或切到 mapping 模式。</div>
      <div class="hint" id="meta-teleop">在本机桌面打开独立终端运行 teleop_twist_keyboard（松键 0.3s 自动急停）。</div>
      <div class="actions">
        <button class="btn-start" id="btn-teleop" onclick="toggleService('teleop')">打开键盘终端</button>
      </div>
    </div>
  </div>

  <div class="log-box">
    <div class="tabs">
      <div class="tab-group">
        <button class="tab active" data-tab="stack" onclick="selectTab('stack')">底层栈日志</button>
        <button class="tab" data-tab="main" onclick="selectTab('main')">比赛总控日志</button>
        <button class="tab" data-tab="record" onclick="selectTab('record')">运行录包日志</button>
        <button class="tab" data-tab="teleop" onclick="selectTab('teleop')">键盘遥控日志</button>
      </div>
      <div style="display:flex; gap:8px; align-items:center;">
        <label class="inline" style="color:#cbd5e1;"><input type="checkbox" id="auto-scroll" checked> 自动滚底</label>
        <button class="btn-sec" onclick="clearCurrentLog()">清空日志</button>
      </div>
    </div>
    <pre id="log-content">等待操作...</pre>
  </div>
</div>

<script>
let currentState = null;
let initializedCfg = false;
let activeTab = "stack";
const logCache = { stack: [], main: [], record: [], teleop: [] };
const logSeq = { stack: 0, main: 0, record: 0, teleop: 0 };
const STATUS_TEXT = { stopped: "未运行", running: "运行中", stopping: "停止中...", error: "异常退出" };
const PROBE_TEXT = { idle: "未检测", checking: "检测中...", ready: "就绪 PASS", timeout: "超时", error: "错误" };

function showToast(msg, ok = true) {
  const el = document.getElementById("toast");
  el.textContent = msg;
  el.className = "toast show " + (ok ? "ok" : "err");
  clearTimeout(el._timer);
  el._timer = setTimeout(() => { el.className = "toast"; }, 4500);
}

async function api(url, method = "GET", body = null) {
  const opts = { method, headers: {} };
  if (body !== null) {
    opts.headers["Content-Type"] = "application/json";
    opts.body = JSON.stringify(body);
  }
  const resp = await fetch(url, opts);
  const data = await resp.json();
  if (!resp.ok) throw new Error(data.error || ("HTTP " + resp.status));
  return data;
}

function renderState(state) {
  currentState = state;
  const fieldSel = document.getElementById("cfg-field");
  const prevField = fieldSel.value;
  const fieldNames = state.fields.map(f => f.name);
  if (fieldSel.options.length !== fieldNames.length || fieldNames.some((n, i) => fieldSel.options[i].value !== n)) {
    fieldSel.innerHTML = "";
    state.fields.forEach(f => {
      const opt = document.createElement("option");
      opt.value = f.name;
      opt.textContent = f.has_control_points ? f.name : (f.name + " (无总控点位)");
      fieldSel.appendChild(opt);
    });
  }

  if (!initializedCfg) {
    document.getElementById("cfg-robot-id").value = String(state.config.robot_id);
    fieldSel.value = state.config.field;
    document.getElementById("cfg-mcu").value = state.config.mcu_address;
    document.getElementById("opt-mode").value = state.config.mode;
    document.getElementById("opt-ptp").checked = state.config.ptp;
    document.getElementById("opt-vision").checked = state.config.vision;
    syncModeNavCheckbox();
    initializedCfg = true;
  } else {
    if (document.activeElement !== document.getElementById("cfg-robot-id")) {
      document.getElementById("cfg-robot-id").value = String(state.config.robot_id);
    }
    if (document.activeElement !== fieldSel && fieldNames.includes(state.config.field)) {
      fieldSel.value = state.config.field;
    } else if (prevField && fieldNames.includes(prevField)) {
      fieldSel.value = prevField;
    }
  }

  // 更新 4 个服务卡片
  for (const name of ["stack", "main", "record", "teleop"]) {
    const svc = state.services[name];
    const badge = document.getElementById("badge-" + name);
    badge.className = "badge " + svc.status;
    badge.textContent = svc.status === "running"
      ? `运行中 ${Math.floor(svc.uptime)}s`
      : (STATUS_TEXT[svc.status] || svc.status);

    const btn = document.getElementById("btn-" + name);
    const busy = svc.status === "stopping";
    const running = svc.status === "running";
    btn.className = running ? "btn-stop" : "btn-start";
    if (name === "stack") btn.textContent = running ? "停止底层栈" : "启动底层栈";
    if (name === "main") btn.textContent = running ? "停止比赛总控" : "启动比赛总控";
    if (name === "record") btn.textContent = running ? "停止并归档" : "开始录包";
    if (name === "teleop") btn.textContent = running ? "关闭键盘终端" : "打开键盘终端";
    btn.disabled = busy || (name === "teleop" && !running && state.teleop_blocked);

    const meta = document.getElementById("meta-" + name);
    if (running && svc.command) {
      meta.textContent = `PID ${svc.pid} | ${svc.command}`;
    } else if (svc.exit_code !== null && svc.exit_code !== undefined) {
      meta.textContent = `上次退出码：${svc.exit_code}`;
    }
  }

  // 键盘遥控提示
  const warn = document.getElementById("teleop-warn");
  warn.style.display = state.teleop_blocked ? "block" : "none";
  if (!state.has_desktop && state.services.teleop.status !== "running") {
    document.getElementById("meta-teleop").textContent =
      "无桌面环境：请另开 SSH 终端执行 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp ros2 run teleop_twist_keyboard teleop_twist_keyboard";
  }

  // 就绪探针栏
  const p = state.probe;
  const pBadge = document.getElementById("probe-badge");
  pBadge.className = "badge " + p.status;
  pBadge.textContent = "就绪检测：" + (PROBE_TEXT[p.status] || p.status);
  document.getElementById("probe-msg").textContent =
    (p.updated_at ? `[${p.updated_at}] ` : "") + p.message;
}

async function saveConfig(includeDefaults = false) {
  const payload = {
    robot_id: Number(document.getElementById("cfg-robot-id").value),
    field: document.getElementById("cfg-field").value,
    mcu_address: document.getElementById("cfg-mcu").value.trim(),
  };
  if (includeDefaults) {
    payload.mode = document.getElementById("opt-mode").value;
    payload.ptp = document.getElementById("opt-ptp").checked;
    payload.vision = document.getElementById("opt-vision").checked;
  }
  try {
    const state = await api("/api/config", "POST", payload);
    initializedCfg = false;
    renderState(state);
    showToast(includeDefaults ? "已将默认启动选项与配置写入 src/config/robot.yaml（保留全部注释）" : "已同步写入 src/config/robot.yaml（保留全部注释）");
  } catch (e) {
    showToast("保存失败：" + e.message, false);
  }
}

async function toggleService(name) {
  if (!currentState) return;
  const running = currentState.services[name].status === "running";
  selectTab(name);
  try {
    if (running) {
      const state = await api(`/api/service/${name}/stop`, "POST", {});
      renderState(state);
      showToast(`已停止${state.services[name].label}`);
      return;
    }
    let payload = {};
    if (name === "stack") {
      payload = {
        mode: document.getElementById("opt-mode").value,
        field: document.getElementById("cfg-field").value,
        navigation: document.getElementById("opt-nav").checked,
        ptp: document.getElementById("opt-ptp").checked,
        vision: document.getElementById("opt-vision").checked,
        rviz: document.getElementById("opt-rviz").checked,
      };
    } else if (name === "record") {
      payload = {
        tag: document.getElementById("opt-rec-tag").value.trim(),
        exclude_images: document.getElementById("opt-rec-noimg").checked,
      };
    }
    const state = await api(`/api/service/${name}/start`, "POST", payload);
    renderState(state);
    showToast(`已启动${state.services[name].label}`);
  } catch (e) {
    showToast(e.message, false);
  }
}

function selectTab(name) {
  activeTab = name;
  document.querySelectorAll(".tab").forEach(btn => {
    btn.classList.toggle("active", btn.dataset.tab === name);
  });
  renderLogs();
  pollLogs();
}

function renderLogs() {
  const pre = document.getElementById("log-content");
  const lines = logCache[activeTab];
  pre.textContent = lines.length ? lines.join("\n") : "暂无日志输出...";
  if (document.getElementById("auto-scroll").checked) {
    pre.scrollTop = pre.scrollHeight;
  }
}

async function clearCurrentLog() {
  try {
    await api(`/api/logs/clear?service=${activeTab}`, "POST", {});
    logCache[activeTab] = [];
    renderLogs();
  } catch (e) {
    showToast("清空日志失败：" + e.message, false);
  }
}

async function pollState() {
  try {
    renderState(await api("/api/state"));
  } catch (e) { /* 静默等待重连 */ }
}

async function pollLogs() {
  try {
    const data = await api(`/api/logs?service=${activeTab}&since=${logSeq[activeTab]}`);
    if (data.lines.length > 0) {
      data.lines.forEach(item => {
        logCache[activeTab].push(item.text);
        if (logCache[activeTab].length > 600) logCache[activeTab].shift();
        logSeq[activeTab] = item.seq;
      });
      renderLogs();
    }
  } catch (e) { /* 静默等待重连 */ }
}

function syncModeNavCheckbox() {
  const isMapping = document.getElementById("opt-mode").value === "mapping";
  const navBox = document.getElementById("opt-nav");
  navBox.disabled = isMapping;
  if (isMapping) navBox.checked = false;
}

document.getElementById("opt-mode").onchange = syncModeNavCheckbox;
document.getElementById("btn-save-cfg").onclick = () => saveConfig(false);
document.getElementById("btn-save-defaults").onclick = () => saveConfig(true);
document.getElementById("cfg-field").onchange = () => saveConfig(false);
document.getElementById("cfg-robot-id").onchange = () => saveConfig(false);
document.getElementById("btn-reprobe").onclick = async () => {
  try {
    const state = await api("/api/probe", "POST", {
      require_base_tf: document.getElementById("probe-base-tf").checked,
    });
    renderState(state);
  } catch (e) {
    showToast("触发就绪检测失败：" + e.message, false);
  }
};
document.getElementById("btn-stop-all").onclick = async () => {
  try {
    const state = await api("/api/stop_all", "POST", {});
    renderState(state);
    showToast("已按安全顺序停止全部运行进程");
  } catch (e) {
    showToast("停止失败：" + e.message, false);
  }
};

pollState();
pollLogs();
setInterval(pollState, 1000);
setInterval(pollLogs, 700);
</script>
</body>
</html>
"""


class PanelHTTPServer(ThreadingHTTPServer):
    allow_reuse_address = True
    daemon_threads = True
    block_on_close = False

    def __init__(self, server_address: tuple[str, int], manager: ServiceManager) -> None:
        self.manager = manager
        super().__init__(server_address, PanelRequestHandler)


class PanelRequestHandler(BaseHTTPRequestHandler):
    server: PanelHTTPServer

    def log_message(self, fmt: str, *args) -> None:
        # 屏蔽高频轮询的终端刷屏
        return

    def _send_json(self, status: int, payload: dict) -> None:
        body = json.dumps(payload, ensure_ascii=False).encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Cache-Control", "no-store")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def _read_json_body(self) -> dict:
        raw_len = self.headers.get("Content-Length", "0").strip()
        length = int(raw_len) if raw_len.isdigit() else 0
        if length <= 0:
            return {}
        if length > 65536:
            raise ValueError("请求体过大")
        raw = self.rfile.read(length).decode("utf-8")
        data = json.loads(raw)
        if not isinstance(data, dict):
            raise ValueError("JSON 请求体必须为对象")
        return data

    def do_GET(self) -> None:
        parsed = urlparse(self.path)
        try:
            if parsed.path in ("/", "/index.html"):
                body = HTML_PAGE.encode("utf-8")
                self.send_response(HTTPStatus.OK)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Cache-Control", "no-store")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)
                return

            if parsed.path == "/api/state":
                self._send_json(HTTPStatus.OK, self.server.manager.get_state())
                return

            if parsed.path == "/api/logs":
                qs = parse_qs(parsed.query)
                service = (qs.get("service") or ["stack"])[0]
                since_raw = (qs.get("since") or ["0"])[0]
                since = int(since_raw) if since_raw.isdigit() else 0
                self._send_json(HTTPStatus.OK, self.server.manager.get_logs(service, since=since))
                return

            self._send_json(HTTPStatus.NOT_FOUND, {"error": f"未知接口：{parsed.path}"})
        except ValueError as exc:
            self._send_json(HTTPStatus.BAD_REQUEST, {"error": str(exc)})
        except Exception as exc:
            self._send_json(HTTPStatus.INTERNAL_SERVER_ERROR, {"error": str(exc)})

    def do_POST(self) -> None:
        parsed = urlparse(self.path)
        try:
            body = self._read_json_body()

            if parsed.path == "/api/config":
                save_robot_settings(self.server.manager.repo_root, body)
                self._send_json(HTTPStatus.OK, self.server.manager.get_state())
                return

            if parsed.path == "/api/probe":
                self._send_json(HTTPStatus.OK, self.server.manager.run_probe(body))
                return

            if parsed.path == "/api/stop_all":
                self._send_json(HTTPStatus.OK, self.server.manager.stop_all())
                return

            if parsed.path == "/api/logs/clear":
                qs = parse_qs(parsed.query)
                service = (qs.get("service") or [str(body.get("service", ""))])[0]
                self.server.manager.clear_logs(service)
                self._send_json(HTTPStatus.OK, {"ok": True})
                return

            parts = [p for p in parsed.path.split("/") if p]
            if len(parts) == 4 and parts[0] == "api" and parts[1] == "service":
                _, _, name, action = parts
                if action == "start":
                    self._send_json(HTTPStatus.OK, self.server.manager.start_service(name, body))
                    return
                if action == "stop":
                    self._send_json(HTTPStatus.OK, self.server.manager.stop_service(name))
                    return

            self._send_json(HTTPStatus.NOT_FOUND, {"error": f"未知接口：{parsed.path}"})
        except PermissionError as exc:
            self._send_json(HTTPStatus.CONFLICT, {"error": str(exc)})
        except (ValueError, RuntimeError, FileNotFoundError, KeyError) as exc:
            self._send_json(HTTPStatus.BAD_REQUEST, {"error": str(exc)})
        except Exception as exc:
            self._send_json(HTTPStatus.INTERNAL_SERVER_ERROR, {"error": str(exc)})


def render_desktop_entry(repo_root: Path) -> str:
    """生成无终端黑框的独立桌面快捷方式内容（不向仓库写入硬编码路径）。"""
    script_path = repo_root / "scripts" / "panel.py"
    python_bin = shlex.quote(sys.executable or "/usr/bin/python3")
    exec_cmd = f"{python_bin} {shlex.quote(str(script_path))}"
    return (
        "[Desktop Entry]\n"
        "Type=Application\n"
        f"Name={WINDOW_TITLE}\n"
        "Comment=启动 gwc2027 独立桌面控制面板\n"
        f"Exec={exec_cmd}\n"
        f"Path={repo_root}\n"
        f"Icon={WINDOW_ICON}\n"
        "Terminal=false\n"
        f"StartupWMClass={WM_CLASS}\n"
        "Categories=Utility;\n"
    )


def install_desktop_shortcut(repo_root: Path) -> list[Path]:
    """在当前用户桌面与应用菜单生成双击启动快捷方式。"""
    content = render_desktop_entry(repo_root)
    created: list[Path] = []
    targets = [Path.home() / ".local" / "share" / "applications" / "gwc2027-panel.desktop"]
    for desktop_name in ("桌面", "Desktop"):
        desktop_dir = Path.home() / desktop_name
        if desktop_dir.is_dir():
            targets.append(desktop_dir / "gwc2027-panel.desktop")
            break

    gio_bin = shutil.which("gio")
    for target in targets:
        target.parent.mkdir(parents=True, exist_ok=True)
        target.write_text(content, encoding="utf-8")
        # Ubuntu GNOME Desktop Icons 要求非组可写（0755）且带 metadata::trusted=true 才允许双击启动
        target.chmod(0o755)
        if gio_bin:
            subprocess.run(
                [gio_bin, "set", "-t", "string", str(target), "metadata::trusted", "true"],
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
                check=False,
            )
        created.append(target)
    return created


def _parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="gwc2027 独立桌面启动控制面板（Gtk3 + WebKit2）")
    parser.add_argument(
        "--install-desktop",
        action="store_true",
        help="生成当前用户的桌面双击快捷方式后退出",
    )
    return parser.parse_args(argv)


def _load_gtk_webkit():
    """核验图形会话与系统 GTK3/WebKit2 依赖，缺失时显式报错并给出安装或 CLI 替代指引。"""
    if not (os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY")):
        raise RuntimeError(
            "未检测到图形桌面环境（DISPLAY / WAYLAND_DISPLAY 均为空），无法打开独立控制面板窗口。\n"
            "若通过纯 SSH 操作，请直接使用命令行启动：\n"
            "  RMW_IMPLEMENTATION=rmw_cyclonedds_cpp ros2 launch bringup robot.launch.py"
        )
    # 规避 NVIDIA 混合显卡 X11 下 WebKitGTK DMA-BUF 合成白屏问题（纯表单与日志界面无需硬件合成）
    os.environ.setdefault("WEBKIT_DISABLE_DMABUF_RENDERER", "1")
    try:
        import gi

        gi.require_version("Gtk", "3.0")
        gi.require_version("WebKit2", "4.0")
        from gi.repository import GLib, Gtk, WebKit2
    except (ImportError, ValueError) as exc:
        raise RuntimeError(
            f"缺少独立桌面窗口所需的系统 GTK3 / WebKit2 依赖（{exc}）。\n"
            f"请先执行以下命令安装系统包（不改动 Python numpy 版本）：\n"
            f"  sudo apt-get update && sudo apt-get install -y {APT_GUI_PACKAGES}"
        ) from exc
    return GLib, Gtk, WebKit2


def run_desktop_app(repo_root: Path, *, app_id: str = APP_ID) -> int:
    """拉起单实例 Gtk3 + WebKit2 独立控制面板，内部仅监听 127.0.0.1 随机临时端口。"""
    GLib, Gtk, WebKit2 = _load_gtk_webkit()
    GLib.set_prgname(WM_CLASS)
    GLib.set_application_name(WINDOW_TITLE)

    app = Gtk.Application(application_id=app_id)
    runtime: dict = {"manager": None, "server": None, "window": None, "cleaned": False}

    def _cleanup() -> None:
        if runtime["cleaned"]:
            return
        runtime["cleaned"] = True
        manager = runtime["manager"]
        server = runtime["server"]
        if manager is not None:
            manager.stop_all()
        if server is not None:
            server.shutdown()
            server.server_close()

    def _on_unix_signal() -> bool:
        win = runtime["window"]
        if win is not None:
            win.hide()
        app.quit()
        return GLib.SOURCE_REMOVE

    def _on_startup(_app) -> None:
        manager = ServiceManager(repo_root)
        server = PanelHTTPServer(("127.0.0.1", 0), manager)
        threading.Thread(
            target=server.serve_forever,
            kwargs={"poll_interval": 0.25},
            name="panel_loopback_http",
            daemon=True,
        ).start()
        runtime["manager"] = manager
        runtime["server"] = server
        for sig in (signal.SIGINT, signal.SIGTERM, getattr(signal, "SIGHUP", None)):
            if sig is not None:
                GLib.unix_signal_add(GLib.PRIORITY_DEFAULT, sig, _on_unix_signal)

    def _on_delete_event(window, _event) -> bool:
        manager: ServiceManager | None = runtime["manager"]
        running = manager.running_service_labels() if manager is not None else []
        if running:
            dialog = Gtk.MessageDialog(
                transient_for=window,
                modal=True,
                message_type=Gtk.MessageType.WARNING,
                buttons=Gtk.ButtonsType.NONE,
                text="仍有受控服务正在运行",
            )
            dialog.format_secondary_text(
                f"当前运行中：{'、'.join(running)}。\n"
                "关闭控制面板将按安全顺序自动停止上述全部进程，确认退出？"
            )
            dialog.add_button("取消", Gtk.ResponseType.CANCEL)
            stop_btn = dialog.add_button("停止并退出", Gtk.ResponseType.OK)
            stop_btn.get_style_context().add_class("destructive-action")
            response = dialog.run()
            dialog.destroy()
            if response != Gtk.ResponseType.OK:
                return True
        # 先隐藏窗口再退出主循环，避免 stop_all 等待 ROS/录包落盘期间触发桌面“未响应”提示
        window.hide()
        return False

    def _on_activate(_app) -> None:
        existing = runtime["window"]
        if existing is not None:
            existing.present()
            return

        # 启用 GTK 深色主题，确保 WebKit2 原生下拉弹出菜单与确认框与深色面板一致
        gtk_settings = Gtk.Settings.get_default()
        if gtk_settings is not None:
            gtk_settings.set_property("gtk-application-prefer-dark-theme", True)

        server: PanelHTTPServer = runtime["server"]
        local_url = f"http://127.0.0.1:{server.server_address[1]}/"

        window = Gtk.ApplicationWindow(application=app, title=WINDOW_TITLE)
        window.set_default_size(WINDOW_WIDTH, WINDOW_HEIGHT)
        window.set_icon_name(WINDOW_ICON)
        window.connect("delete-event", _on_delete_event)

        webview = WebKit2.WebView()
        settings = webview.get_settings()
        if hasattr(settings, "set_hardware_acceleration_policy"):
            settings.set_hardware_acceleration_policy(WebKit2.HardwareAccelerationPolicy.NEVER)
        webview.load_uri(local_url)
        window.add(webview)
        window.show_all()
        window.present()
        runtime["window"] = window

    def _on_shutdown(_app) -> None:
        _cleanup()

    app.connect("startup", _on_startup)
    app.connect("activate", _on_activate)
    app.connect("shutdown", _on_shutdown)

    try:
        return int(app.run([]))
    finally:
        _cleanup()


def main(argv: list[str] | None = None) -> int:
    args = _parse_args(argv)
    repo_root = locate_repo_root()

    if args.install_desktop:
        paths = install_desktop_shortcut(repo_root)
        for p in paths:
            print(f"[完成] 已创建快捷方式：{p}")
        print("[提示] 若桌面图标显示“未信任”，右键点击该图标选择“允许启动”即可双击打开。")
        return 0

    try:
        return run_desktop_app(repo_root)
    except RuntimeError as exc:
        print(f"[错误] {exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
