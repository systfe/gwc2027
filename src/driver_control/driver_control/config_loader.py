"""读取全库唯一运行配置 robot.yaml 及物理有线网卡自动探测。"""

from __future__ import annotations

import os
from pathlib import Path
from typing import Any

import yaml


def locate_config_dir() -> Path:
    """定位全库唯一的静态配置目录 src/config，禁止任何绝对路径硬编码。

    查找优先级：
      1. 环境变量 GWC_CONFIG_DIR（显式指定但无效时直接报错，不静默回退）；
      2. 从当前模块真实路径向上查找包含 src/config/robot.yaml 的仓库根目录。
    """
    env_override = os.environ.get("GWC_CONFIG_DIR", "").strip()
    if env_override:
        config_dir = Path(env_override).expanduser().resolve()
        if not (config_dir / "robot.yaml").is_file():
            raise FileNotFoundError(
                f"环境变量 GWC_CONFIG_DIR 指向目录缺少 robot.yaml：{config_dir}"
            )
        return config_dir

    current_path = Path(__file__).resolve()
    for ancestor in current_path.parents:
        candidate = ancestor / "src" / "config"
        if (candidate / "robot.yaml").is_file():
            return candidate

    raise FileNotFoundError(
        f"无法从 {current_path} 向上定位包含 src/config/robot.yaml 的仓库根目录，"
        "请确认在 gwc2027 工作区内运行或设置环境变量 GWC_CONFIG_DIR。"
    )


def load_robot_config(config_path: Path | None = None) -> dict[str, Any]:
    """加载并校验唯一运行配置 robot.yaml。"""
    resolved_path = config_path if config_path is not None else (locate_config_dir() / "robot.yaml")
    if not resolved_path.is_file():
        raise FileNotFoundError(f"运行配置文件不存在：{resolved_path}")

    with resolved_path.open("r", encoding="utf-8") as file_obj:
        data = yaml.safe_load(file_obj)

    if not isinstance(data, dict):
        raise ValueError(f"运行配置文件根节点必须为键值映射：{resolved_path}")
    return data


def resolve_wired_interface(configured: str) -> str:
    """将配置中的 network_interface 解析为宿主机物理有线网卡名。

    - 若显式填写网卡名，校验 /sys/class/net/<name> 存在后原样返回；
    - 若为 auto，仅匹配具备物理设备节点且非无线的唯一有线网卡，
      存在 0 张或多于 1 张时显式报错，禁止猜测。
    """
    target = configured.strip()
    if not target:
        raise ValueError("network_interface 不能为空，请设为 auto 或具体网卡名。")

    net_root = Path("/sys/class/net")
    if target != "auto":
        if not (net_root / target).is_dir():
            raise RuntimeError(f"配置的网卡 '{target}' 在宿主机中不存在。")
        return target

    wired_candidates: list[str] = []
    for iface_dir in sorted(net_root.iterdir()):
        # 仅保留真实物理设备（过滤 lo / docker0 / veth / 虚拟隧道）并排除无线网卡
        if not (iface_dir / "device").exists():
            continue
        if (iface_dir / "wireless").is_dir():
            continue
        wired_candidates.append(iface_dir.name)

    if len(wired_candidates) == 1:
        return wired_candidates[0]
    if not wired_candidates:
        raise RuntimeError(
            "network_interface=auto 未探测到任何物理有线网卡，请检查硬件或显式配置网卡名。"
        )
    raise RuntimeError(
        f"network_interface=auto 探测到多张物理有线网卡 {wired_candidates}，"
        "请在 src/config/robot.yaml 中显式指定目标网卡名。"
    )
