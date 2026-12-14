"""gwc2027 定位模块启动入口（FAST-LIMO + 双舵轮 /wheel_odom EKF 融合 + 显式 map->odom）。

职责与单一真值源约束：
  - 支持 mode:=nav|mapping，加载对应 FAST-LIMO 配置文件；
  - 自动展开唯一机身描述 src/config/description/robot.urdf.xacro，提取 base_to_lidar 与
    base_to_imu 静态外参注入 fast_LIMO，杜绝外参在 URDF 与 YAML 间多头维护；
  - 通过 lio_odom_bridge 规整 FAST-LIMO 坐标系与协方差，由 robot_localization/ekf_node 融合
    /localization/lio_odom（位姿）与 /wheel_odom（车体速度）统一发布 /odom 与 odom->base_link；
  - nav 模式下显式读取 src/config/fields/<field>.yaml 的 start_pose 发布 map->odom，
    禁止旧代码 gicp_lock_to_start_pose=True 类伪重定位旁路（见 ADR-0005 / ADR-0007）。
"""

from __future__ import annotations

import math
import os
from pathlib import Path
import subprocess
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml

VALID_MODES = ("nav", "mapping")
MAX_OPENMP_THREADS = 8


def _resolve_config_dir(raw_config_path: str) -> Path:
    """定位唯一静态配置目录 src/config，禁止任何绝对路径硬编码或静默回退。"""
    if raw_config_path:
        robot_yaml = Path(raw_config_path).expanduser().resolve()
        if not robot_yaml.is_file():
            raise FileNotFoundError(f"参数 config_path 指向文件不存在：{robot_yaml}")
        return robot_yaml.parent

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
        f"无法从 {current_path} 向上定位 src/config/robot.yaml，"
        "请在 gwc2027 工作区中启动或传入 config_path / GWC_CONFIG_DIR。"
    )


def _rpy_to_row_major_matrix(roll: float, pitch: float, yaw: float) -> list[float]:
    """按 URDF 规范（R = Rz(yaw) * Ry(pitch) * Rx(roll)）生成行优先 3x3 旋转矩阵。"""
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return [
        cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr,
        sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr,
        -sp, cp * sr, cp * cr,
    ]


def _extract_urdf_joint_extrinsics(
    urdf_xacro_path: Path,
    joint_name: str,
    expected_parent: str,
    expected_child: str,
) -> tuple[list[float], list[float]]:
    """展开 robot.urdf.xacro 并读取指定静态关节的 (t, R)，确保外参全库唯一真值。"""
    proc = subprocess.run(
        ["xacro", str(urdf_xacro_path)],
        check=True,
        capture_output=True,
        text=True,
    )
    root = ET.fromstring(proc.stdout)

    for joint in root.findall("joint"):
        if joint.attrib.get("name") != joint_name:
            continue
        parent_el = joint.find("parent")
        child_el = joint.find("child")
        origin_el = joint.find("origin")
        if parent_el is None or child_el is None or origin_el is None:
            raise ValueError(f"URDF 关节 {joint_name} 缺少 parent/child/origin 定义。")

        parent_link = parent_el.attrib.get("link", "")
        child_link = child_el.attrib.get("link", "")
        if parent_link != expected_parent or child_link != expected_child:
            raise ValueError(
                f"URDF 关节 {joint_name} 链路不符：期望 {expected_parent}->{expected_child}，"
                f"实际 {parent_link}->{child_link}"
            )

        xyz = [float(v) for v in origin_el.attrib.get("xyz", "0 0 0").split()]
        rpy = [float(v) for v in origin_el.attrib.get("rpy", "0 0 0").split()]
        if len(xyz) != 3 or len(rpy) != 3:
            raise ValueError(f"URDF 关节 {joint_name} 的 xyz/rpy 维度不为 3。")
        return xyz, _rpy_to_row_major_matrix(rpy[0], rpy[1], rpy[2])

    raise ValueError(f"在 {urdf_xacro_path} 中未找到静态关节：{joint_name}")


def _load_field_start_pose(config_dir: Path, field_name: str) -> list[float]:
    """从 src/config/fields/<field>.yaml 读取并校验导航起点 [x, y, z, roll, pitch, yaw]。"""
    field_path = config_dir / "fields" / f"{field_name}.yaml"
    if not field_path.is_file():
        raise FileNotFoundError(f"缺少场地配置文件：{field_path}")

    with field_path.open("r", encoding="utf-8") as file_obj:
        field_cfg = yaml.safe_load(file_obj)
    if not isinstance(field_cfg, dict):
        raise ValueError(f"场地配置根节点必须为键值映射：{field_path}")

    raw_pose = field_cfg.get("start_pose")
    if not isinstance(raw_pose, list) or len(raw_pose) != 6:
        raise ValueError(
            f"{field_path} 的 start_pose 必须包含 6 个数值 [x, y, z, roll, pitch, yaw]。"
        )

    pose: list[float] = []
    for value in raw_pose:
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            raise ValueError(f"{field_path} 的 start_pose 含非数值项：{value!r}")
        numeric = float(value)
        if not math.isfinite(numeric):
            raise ValueError(f"{field_path} 的 start_pose 含非有限数值：{numeric}")
        pose.append(numeric)
    return pose


def _build_localization_nodes(context) -> list[Node]:
    raw_config_path = LaunchConfiguration("config_path").perform(context).strip()
    config_dir = _resolve_config_dir(raw_config_path)
    robot_yaml_path = config_dir / "robot.yaml"
    urdf_path = config_dir / "description" / "robot.urdf.xacro"
    if not urdf_path.is_file():
        raise FileNotFoundError(f"缺少唯一机身模型文件：{urdf_path}")

    with robot_yaml_path.open("r", encoding="utf-8") as file_obj:
        robot_cfg = yaml.safe_load(file_obj)
    if not isinstance(robot_cfg, dict):
        raise ValueError(f"运行配置文件根节点必须为键值映射：{robot_yaml_path}")

    loc_cfg = robot_cfg.get("localization")
    imu_cfg = robot_cfg.get("imu")
    lidar_cfg = robot_cfg.get("lidar")
    chassis_cfg = robot_cfg.get("chassis")
    if (
        not isinstance(loc_cfg, dict)
        or not isinstance(imu_cfg, dict)
        or not isinstance(lidar_cfg, dict)
        or not isinstance(chassis_cfg, dict)
    ):
        raise ValueError("src/config/robot.yaml 必须包含 imu、lidar、chassis 与 localization 配置段。")

    requested_mode = LaunchConfiguration("mode").perform(context).strip()
    mode = requested_mode or str(loc_cfg.get("mode", "nav")).strip()
    if mode not in VALID_MODES:
        raise ValueError(f"不支持的定位模式 mode='{mode}'，仅允许 {VALID_MODES}")

    lidar_t, lidar_r = _extract_urdf_joint_extrinsics(
        urdf_path, "base_to_lidar", "base_link", "lidar_link"
    )
    imu_t, imu_r = _extract_urdf_joint_extrinsics(
        urdf_path, "base_to_imu", "base_link", "imu_link"
    )

    loc_share_dir = Path(get_package_share_directory("localization"))
    params_file = loc_share_dir / "config" / f"fast_limo_{mode}.yaml"
    ekf_params_file = loc_share_dir / "config" / "ekf_params.yaml"
    if not params_file.is_file():
        raise FileNotFoundError(f"缺少 FAST-LIMO 配置文件：{params_file}")
    if not ekf_params_file.is_file():
        raise FileNotFoundError(f"缺少 EKF 融合配置文件：{ekf_params_file}")

    odom_topic = str(loc_cfg["odom_topic"]).strip()
    lio_odom_topic = str(loc_cfg["lio_odom_topic"]).strip()
    cloud_topic = str(loc_cfg["registered_cloud_topic"]).strip()
    wheel_odom_topic = str(chassis_cfg["wheel_odom_topic"]).strip()
    thread_count = max(1, min(os.cpu_count() or 4, MAX_OPENMP_THREADS))

    fast_limo_overrides = {
        "topics.input.lidar": str(lidar_cfg["topic"]).strip(),
        "topics.input.imu": str(imu_cfg["topic"]).strip(),
        "frames.tf_pub": False,
        "num_threads": thread_count,
        "extrinsics.imu.t": imu_t,
        "extrinsics.imu.R": imu_r,
        "extrinsics.lidar.t": lidar_t,
        "extrinsics.lidar.R": lidar_r,
    }

    fast_limo_node = Node(
        package="fast_limo",
        executable="fast_limo_multi_exec",
        name="fast_limo",
        output="screen",
        parameters=[str(params_file), fast_limo_overrides],
        remappings=[
            ("/fast_limo/state", "/localization/lio_state_raw"),
            ("/fast_limo/body", "/localization/lio_body"),
            ("/fast_limo/pointcloud", cloud_topic),
        ],
    )

    lio_odom_bridge_node = Node(
        package="localization",
        executable="lio_odom_bridge",
        name="lio_odom_bridge",
        output="screen",
        parameters=[
            {
                "input_topic": "/localization/lio_body",
                "output_topic": lio_odom_topic,
                "odom_frame": "odom",
                "base_frame": "base_link",
            }
        ],
    )

    ekf_node = Node(
        package="robot_localization",
        executable="ekf_node",
        name="ekf_filter_node",
        output="screen",
        parameters=[
            str(ekf_params_file),
            {
                "odom0": lio_odom_topic,
                "odom1": wheel_odom_topic,
            },
        ],
        remappings=[("odometry/filtered", odom_topic)],
    )

    if mode == "nav":
        requested_field = LaunchConfiguration("field").perform(context).strip()
        field_name = requested_field or str(robot_cfg.get("field", "")).strip()
        if not field_name:
            raise ValueError("src/config/robot.yaml 缺少 field 场地名称配置。")
        map_to_odom_pose = _load_field_start_pose(config_dir, field_name)
    else:
        map_to_odom_pose = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]

    # 显式发布 REP-105 静态 map -> odom（nav 取场地发车原点，mapping 取单位阵）
    map_to_odom_node = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="map_to_odom_broadcaster",
        output="screen",
        arguments=[
            "--x", str(map_to_odom_pose[0]),
            "--y", str(map_to_odom_pose[1]),
            "--z", str(map_to_odom_pose[2]),
            "--roll", str(map_to_odom_pose[3]),
            "--pitch", str(map_to_odom_pose[4]),
            "--yaw", str(map_to_odom_pose[5]),
            "--frame-id", "map",
            "--child-frame-id", "odom",
        ],
    )

    return [map_to_odom_node, fast_limo_node, lio_odom_bridge_node, ekf_node]


def generate_launch_description() -> LaunchDescription:
    declare_mode = DeclareLaunchArgument(
        "mode",
        default_value="",
        description="定位模式：nav 或 mapping（留空时读取 src/config/robot.yaml 的 localization.mode）",
    )
    declare_config_path = DeclareLaunchArgument(
        "config_path",
        default_value="",
        description="可选：显式指定 robot.yaml 路径（默认自动向上定位 src/config/robot.yaml）",
    )
    declare_field = DeclareLaunchArgument(
        "field",
        default_value="",
        description="可选：覆盖 robot.yaml 中的 field 场地名（如 cd1/cd2/cd3）",
    )
    return LaunchDescription(
        [
            declare_mode,
            declare_config_path,
            declare_field,
            OpaqueFunction(function=_build_localization_nodes),
        ]
    )
