"""scripts/panel.py 纯逻辑、配置无损回写、内部回环 API 与独立桌面窗口生命周期单元测试。"""

import importlib.util
import json
import os
from pathlib import Path
import signal
import socket
import subprocess
import sys
import threading
import time
from urllib.error import HTTPError
from urllib.request import Request, urlopen

import pytest
import yaml


REPO_ROOT = Path(__file__).resolve().parents[1]
PANEL_PATH = REPO_ROOT / "scripts" / "panel.py"


def _load_panel_module():
    spec = importlib.util.spec_from_file_location("gwc_panel", PANEL_PATH)
    module = importlib.util.module_from_spec(spec)
    assert spec.loader is not None
    spec.loader.exec_module(module)
    return module


panel = _load_panel_module()


def test_discover_fields_excludes_static_map_yaml():
    fields = panel.discover_fields(REPO_ROOT)
    names = [item["name"] for item in fields]
    assert "cd1" in names
    assert "cd1_map" not in names
    cd1 = next(item for item in fields if item["name"] == "cd1")
    assert cd1["has_control_points"] is True


def test_patch_robot_yaml_preserves_all_comments():
    original = (REPO_ROOT / "src" / "config" / "robot.yaml").read_text(encoding="utf-8")
    patched = panel.patch_robot_yaml_text(
        original,
        {
            (None, "robot_id"): 2,
            ("chassis", "mcu_address"): "127.0.0.1",
            ("ptp", "enabled"): True,
            ("vision", "enabled"): True,
            ("localization", "mode"): "mapping",
        },
    )
    parsed = yaml.safe_load(patched)
    assert parsed["robot_id"] == 2
    assert parsed["chassis"]["mcu_address"] == "127.0.0.1"
    assert parsed["ptp"]["enabled"] is True
    assert parsed["vision"]["enabled"] is True
    assert parsed["localization"]["mode"] == "mapping"
    # 确认关键中文注释与总行数完全无损保留
    assert "# 同构双车车号占位" in patched
    assert "# STM32 控制板 IP" in patched
    assert "# 是否在顶层 launch 启动时同步托管 ptp4l" in patched
    assert len(patched.splitlines()) == len(original.splitlines())


def test_save_robot_settings_validates_inputs(tmp_path):
    cfg_dir = tmp_path / "src" / "config"
    (cfg_dir / "fields").mkdir(parents=True)
    (cfg_dir / "robot.yaml").write_text(
        (REPO_ROOT / "src" / "config" / "robot.yaml").read_text(encoding="utf-8"),
        encoding="utf-8",
    )
    (cfg_dir / "fields" / "cd1.yaml").write_text(
        (REPO_ROOT / "src" / "config" / "fields" / "cd1.yaml").read_text(encoding="utf-8"),
        encoding="utf-8",
    )

    updated = panel.save_robot_settings(tmp_path, {"robot_id": 2, "mcu_address": "127.0.0.1"})
    assert updated["robot_id"] == 2
    assert updated["mcu_address"] == "127.0.0.1"

    with pytest.raises(ValueError):
        panel.save_robot_settings(tmp_path, {"robot_id": 3})
    with pytest.raises(ValueError):
        panel.save_robot_settings(tmp_path, {"field": "nonexistent_field"})
    with pytest.raises(ValueError):
        panel.save_robot_settings(tmp_path, {"mcu_address": "bad ip; rm -rf /"})


def test_http_api_state_and_record_tag_validation():
    manager = panel.ServiceManager(REPO_ROOT)
    server = panel.PanelHTTPServer(("127.0.0.1", 0), manager)
    port = server.server_address[1]
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    try:
        with urlopen(f"http://127.0.0.1:{port}/api/state", timeout=3) as resp:
            assert resp.status == 200
            state = json.loads(resp.read().decode("utf-8"))
            assert state["config"]["field"] == "cd1"
            assert set(state["services"].keys()) == {"stack", "main", "record", "teleop"}

        # 验证注入字符的录包标签被显式拒绝（400）
        req = Request(
            f"http://127.0.0.1:{port}/api/service/record/start",
            data=json.dumps({"tag": "bad;whoami"}).encode("utf-8"),
            headers={"Content-Type": "application/json"},
            method="POST",
        )
        with pytest.raises(HTTPError) as exc_info:
            urlopen(req, timeout=3)
        assert exc_info.value.code == 400
    finally:
        server.shutdown()
        server.server_close()
        manager.stop_all()


def test_nav_and_teleop_mutual_exclusion():
    manager = panel.ServiceManager(REPO_ROOT)

    class _DummyProc:
        pid = 999999

        def poll(self):
            return None

    # 模拟底层栈正在以 mode=nav + navigation=True 运行
    manager.services["stack"].proc = _DummyProc()
    manager.services["stack"].status = "running"
    manager.services["stack"].options = {"mode": "nav", "navigation": True}

    with pytest.raises(PermissionError):
        manager.start_service("teleop", {})

    # 切换为 mapping 后互斥解除（清理模拟桩）
    manager.services["stack"].options = {"mode": "mapping", "navigation": False}
    assert manager._stack_uses_nav_unlocked() is False
    manager.services["stack"].proc = None
    manager.services["stack"].status = "stopped"


def test_running_service_labels_and_desktop_entry():
    manager = panel.ServiceManager(REPO_ROOT)
    assert manager.running_service_labels() == []

    class _DummyProc:
        pid = 999998

        def poll(self):
            return None

    manager.services["stack"].proc = _DummyProc()
    manager.services["teleop"].proc = _DummyProc()
    assert manager.running_service_labels() == ["底层运行栈", "键盘遥控"]
    manager.services["stack"].proc = None
    manager.services["teleop"].proc = None

    entry = panel.render_desktop_entry(REPO_ROOT)
    assert "Terminal=false\n" in entry
    assert f"StartupWMClass={panel.WM_CLASS}\n" in entry
    assert f"Icon={panel.WINDOW_ICON}\n" in entry
    assert "--port" not in entry


def test_panel_fails_explicitly_without_display():
    env = {
        k: v
        for k, v in os.environ.items()
        if k not in ("DISPLAY", "WAYLAND_DISPLAY")
    }
    res = subprocess.run(
        [sys.executable, str(PANEL_PATH)],
        env=env,
        capture_output=True,
        text=True,
        timeout=5,
        check=False,
    )
    assert res.returncode == 1
    assert "DISPLAY" in res.stderr
    assert "ros2 launch" in res.stderr


@pytest.mark.skipif(
    not (os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY")),
    reason="无桌面环境跳过真机 GTK3/WebKit2 窗口启动验证",
)
def test_desktop_app_starts_without_8080_and_exits_cleanly_on_sigterm():
    # 使用独立 test app_id 避免干扰用户正在使用的控制面板实例
    app_id = f"org.gwc2027.panel.test{os.getpid()}"
    code = (
        f"import importlib.util, pathlib, sys;"
        f"spec = importlib.util.spec_from_file_location('p', {str(PANEL_PATH)!r});"
        f"m = importlib.util.module_from_spec(spec); spec.loader.exec_module(m);"
        f"sys.exit(m.run_desktop_app(pathlib.Path({str(REPO_ROOT)!r}), app_id={app_id!r}))"
    )
    proc = subprocess.Popen(
        [sys.executable, "-c", code],
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
    )
    try:
        time.sleep(1.2)
        assert proc.poll() is None, f"窗口提前退出：{proc.stderr.read() if proc.stderr else ''}"
        # 确认不再占用对外 8080 端口
        with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as check_8080:
            check_8080.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            check_8080.bind(("127.0.0.1", 8080))
        proc.send_signal(signal.SIGTERM)
        rc = proc.wait(timeout=5.0)
        assert rc == 0
    finally:
        if proc.poll() is None:
            proc.kill()
            proc.wait()
