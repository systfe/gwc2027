"""总控配置模块：单源读取 src/config/robot.yaml 并加载对应比赛点位。"""

import importlib
import os
from pathlib import Path
import yaml

# ==================== 5 轴伸缩臂硬件标定常量 ====================
EXTENSION_MOTOR = 1   # 伸缩臂电机编号
LIFT_MOTOR = 2        # 升降电机底层编号（STM32 type=1 槽位 motor=2）
SWING_MOTOR = 4       # 摇臂舵机编号
CAMERA_MOTOR = 11     # 相机俯仰舵机编号
CLAW_MOTOR = 14       # 夹爪舵机编号
BASKET_MOTOR = 18     # 货篮舵机编号

CLAW_GRAB = 280
CLAW_RELEASE = 450
CLAW_TORQUE_LIMIT = 512

CAMERA_UPRIGHT = 510  # 0 度直立刻度
CAMERA_FLAT = 210     # 90 度前倾刻度
SWING_FORWARD = 512   # 0 度朝前刻度
SWING_LEFT = 832      # -90 度朝左刻度

TIER_HEIGHTS = (0, 320, 600)  # 1/2/3 层升降高度（硬件原始刻度：毫米）
TEMP_STORAGE_HEIGHT = 210
CATCH_LIFT_DELTA = 30

# ==================== 外置 AI 端与视觉默认参数 ====================
AI_SERVER_HOST = "192.168.3.111"
AI_IMAGE_PORT = 5008
AI_UDP_LISTEN_PORT = 5006
FLEET_SYNC_TOPIC = "/fleet/sync"
BOTTLE_ALIGN_OFFSET = -55.0


def locate_repo_root(config_path=None):
    """定位唯一运行配置 src/config/robot.yaml 与仓库根目录，缺失显式报错。"""
    if config_path:
        cfg_path = Path(config_path).expanduser().resolve()
        if not cfg_path.is_file():
            raise FileNotFoundError(f"指定的运行配置文件不存在：{cfg_path}")
        if cfg_path.parent.name == "config" and cfg_path.parent.parent.name == "src":
            return cfg_path.parent.parent.parent, cfg_path
        return cfg_path.parent, cfg_path

    env_dir = os.environ.get("GWC_CONFIG_DIR", "").strip()
    if env_dir:
        cfg_path = Path(env_dir).expanduser().resolve() / "robot.yaml"
        if not cfg_path.is_file():
            raise FileNotFoundError(f"GWC_CONFIG_DIR 指向目录缺少 robot.yaml：{cfg_path}")
        return cfg_path.parent.parent.parent, cfg_path

    for ancestor in Path(__file__).resolve().parents:
        candidate = ancestor / "src" / "config" / "robot.yaml"
        if candidate.is_file():
            return ancestor, candidate

    raise FileNotFoundError("无法向上定位 src/config/robot.yaml，请在 gwc2027 工作区内运行。")


def load_config(config_path=None):
    """读取唯一运行配置 robot.yaml，返回运行参数字典。"""
    repo_root, cfg_path = locate_repo_root(config_path)
    with cfg_path.open("r", encoding="utf-8") as file_obj:
        raw = yaml.safe_load(file_obj)
    if not isinstance(raw, dict):
        raise ValueError(f"运行配置根节点必须为键值映射：{cfg_path}")

    robot_id = int(raw["robot_id"])
    if robot_id not in (1, 2):
        raise ValueError(f"同构双车 robot_id 仅允许 1 或 2，实际={robot_id}")

    field = str(raw.get("field", "")).strip()
    if not field:
        raise ValueError("src/config/robot.yaml 缺少 field 场地名。")

    return {
        "repo_root": repo_root,
        "robot_id": robot_id,
        "field": field,
        "cmd_vel_topic": str(raw["chassis"]["cmd_vel_topic"]).strip(),
        "actuator_topic": str(raw["chassis"]["actuator_topic"]).strip(),
        "image_topic": str(raw["vision"]["image_topic"]).strip(),
        "detections_topic": str(raw["vision"]["detections_topic"]).strip(),
        "fleet_sync_topic": FLEET_SYNC_TOPIC,
        "chassis_cmd_timeout": float(raw["chassis_cmd_timeout"]),
        "photo_save_dir": repo_root / "recordings" / "photos",
        "ai_server_host": AI_SERVER_HOST,
        "ai_image_port": AI_IMAGE_PORT,
        "ai_udp_listen_port": AI_UDP_LISTEN_PORT,
        "bottle_align_offset": BOTTLE_ALIGN_OFFSET,
    }


def load_field(field_name):
    """按场地名加载 src/robot_control/fields/<field>.py 比赛业务点位模块。"""
    clean = str(field_name).strip()
    if not clean or not clean.isidentifier():
        raise ValueError(f"非法场地名：{field_name!r}")
    try:
        return importlib.import_module(f"robot_control.fields.{clean}")
    except ModuleNotFoundError as exc:
        raise FileNotFoundError(f"缺少比赛点位文件 src/robot_control/fields/{clean}.py") from exc
