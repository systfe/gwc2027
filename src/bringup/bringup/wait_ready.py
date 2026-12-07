"""gwc2027 底层运行栈就绪门控工具（基于真实 ROS 图状态替代固定 sleep）。

职责边界：
  - 不包含任何比赛业务逻辑；
  - 从唯一运行配置读取话题名，显式检查 Nav2 Action Server、/cmd_vel 唯一发布/底盘订阅、
    REP-105 TF 链与可选视觉话题就绪；
  - 全部就绪立即返回 0，超时返回 1 并逐项列出未就绪原因。
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass
import os
from pathlib import Path
import sys
import time
from typing import Sequence

from nav2_msgs.action import NavigateToPose
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener
import yaml


@dataclass(frozen=True)
class ReadinessSnapshot:
    """单次 ROS 计算图就绪状态快照（纯数据，便于单元测试）。"""

    cmd_vel_publishers: tuple[str, ...]
    cmd_vel_subscribers: tuple[str, ...]
    nav_action_ready: bool
    tf_map_to_odom_ready: bool
    tf_map_to_base_ready: bool
    vision_publishers: tuple[str, ...]


def evaluate_readiness(
    snapshot: ReadinessSnapshot,
    *,
    require_nav: bool = True,
    require_chassis: bool = True,
    require_base_tf: bool = False,
    require_vision: bool = False,
) -> list[str]:
    """根据当前计算图快照返回未就绪项列表；返回空列表表示全部就绪。"""
    missing: list[str] = []

    if not snapshot.tf_map_to_odom_ready:
        missing.append("TF(map -> odom)")

    if require_base_tf and not snapshot.tf_map_to_base_ready:
        missing.append("TF(map -> base_link)")

    if require_chassis and "stm32_chassis_node" not in snapshot.cmd_vel_subscribers:
        missing.append("/cmd_vel 订阅者(stm32_chassis_node)")

    if require_nav:
        if not snapshot.nav_action_ready:
            missing.append("Action(/navigate_to_pose)")
        if snapshot.cmd_vel_publishers != ("velocity_smoother",):
            missing.append(
                f"/cmd_vel 唯一发布者(期望 velocity_smoother，当前 {list(snapshot.cmd_vel_publishers)})"
            )

    if require_vision and not snapshot.vision_publishers:
        missing.append("/vision/detections 发布者")

    return missing


def _load_topics_from_config(raw_config_path: str) -> tuple[str, str]:
    """从唯一运行配置读取 cmd_vel 与 detections 话题名，缺失直接报错。"""
    if raw_config_path:
        cfg_path = Path(raw_config_path).expanduser().resolve()
    else:
        env_dir = os.environ.get("GWC_CONFIG_DIR", "").strip()
        if env_dir:
            cfg_path = Path(env_dir).expanduser().resolve() / "robot.yaml"
        else:
            cfg_path = None
            for ancestor in Path(__file__).resolve().parents:
                candidate = ancestor / "src" / "config" / "robot.yaml"
                if candidate.is_file():
                    cfg_path = candidate
                    break
            if cfg_path is None:
                raise FileNotFoundError("无法向上定位 src/config/robot.yaml，请传入 --config-path。")

    if not cfg_path.is_file():
        raise FileNotFoundError(f"运行配置文件不存在：{cfg_path}")

    with cfg_path.open("r", encoding="utf-8") as file_obj:
        cfg = yaml.safe_load(file_obj)
    if not isinstance(cfg, dict):
        raise ValueError(f"运行配置根节点必须为键值映射：{cfg_path}")

    cmd_vel_topic = str(cfg["chassis"]["cmd_vel_topic"]).strip()
    detections_topic = str(cfg["vision"]["detections_topic"]).strip()
    return cmd_vel_topic, detections_topic


class ReadinessProbeNode(Node):
    """查询 ROS 图与 TF 的轻量探针节点。"""

    def __init__(self, cmd_vel_topic: str, detections_topic: str) -> None:
        super().__init__("bringup_wait_ready")
        self._cmd_vel_topic = cmd_vel_topic
        self._detections_topic = detections_topic
        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self, spin_thread=False)
        self._nav_client = ActionClient(self, NavigateToPose, "navigate_to_pose")

    def sample(self) -> ReadinessSnapshot:
        pubs = tuple(sorted(p.node_name for p in self.get_publishers_info_by_topic(self._cmd_vel_topic)))
        subs = tuple(sorted(s.node_name for s in self.get_subscriptions_info_by_topic(self._cmd_vel_topic)))
        vis_pubs = tuple(
            sorted(p.node_name for p in self.get_publishers_info_by_topic(self._detections_topic))
        )
        nav_ready = self._nav_client.server_is_ready()
        tf_map_odom = self._tf_buffer.can_transform("map", "odom", Time())
        tf_map_base = self._tf_buffer.can_transform("map", "base_link", Time())
        return ReadinessSnapshot(
            cmd_vel_publishers=pubs,
            cmd_vel_subscribers=subs,
            nav_action_ready=nav_ready,
            tf_map_to_odom_ready=tf_map_odom,
            tf_map_to_base_ready=tf_map_base,
            vision_publishers=vis_pubs,
        )


def _parse_args(argv: Sequence[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="等待 gwc2027 底层栈真实就绪（基于 ROS 图与 TF 门控，替代固定 sleep）。"
    )
    parser.add_argument("--config-path", default="", help="可选：显式指定 robot.yaml 路径")
    parser.add_argument("--timeout", type=float, default=20.0, help="最大等待超时（单位：秒）")
    parser.add_argument("--no-nav", action="store_true", help="不检查 Nav2 Action 与 /cmd_vel 发布者")
    parser.add_argument("--no-chassis", action="store_true", help="不检查底盘节点订阅 /cmd_vel")
    parser.add_argument(
        "--require-base-tf",
        action="store_true",
        help="额外要求 TF(map -> base_link) 就绪（实车 LIO 在线或仿真运行时开启）",
    )
    parser.add_argument(
        "--require-vision",
        action="store_true",
        help="额外要求视觉检测话题 /vision/detections 存在发布者",
    )
    return parser.parse_args(argv)


def main(argv: Sequence[str] | None = None) -> int:
    args = _parse_args(argv)
    if args.timeout <= 0.0:
        raise ValueError(f"--timeout 必须为正数，实际={args.timeout}")

    cmd_vel_topic, detections_topic = _load_topics_from_config(args.config_path)

    rclpy.init()
    node = ReadinessProbeNode(cmd_vel_topic, detections_topic)
    start = time.monotonic()
    last_missing: list[str] = []
    try:
        while True:
            rclpy.spin_once(node, timeout_sec=0.05)
            snap = node.sample()
            last_missing = evaluate_readiness(
                snap,
                require_nav=not args.no_nav,
                require_chassis=not args.no_chassis,
                require_base_tf=args.require_base_tf,
                require_vision=args.require_vision,
            )
            elapsed = time.monotonic() - start
            if not last_missing:
                print(
                    f"[就绪门控 PASS] 耗时 {elapsed:.2f}s | "
                    f"/cmd_vel pub={list(snap.cmd_vel_publishers)} sub={list(snap.cmd_vel_subscribers)} | "
                    f"nav_action={snap.nav_action_ready} tf(map->odom)={snap.tf_map_to_odom_ready} "
                    f"tf(map->base)={snap.tf_map_to_base_ready} vision_pubs={list(snap.vision_publishers)}"
                )
                return 0
            if elapsed >= args.timeout:
                print(
                    f"[就绪门控 TIMEOUT] 等待 {args.timeout:.1f}s 仍未就绪，缺少：{', '.join(last_missing)}",
                    file=sys.stderr,
                )
                return 1
            time.sleep(0.05)
    except KeyboardInterrupt:
        return 130
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
