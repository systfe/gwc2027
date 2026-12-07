"""gwc2027 规划与控制模块启动入口（精简 Nav2 核心栈：Theta* + DWB 全向 + VoxelLayer）。

职责与单一真值源约束：
  - 从唯一运行配置 src/config/robot.yaml 与场地配置 src/config/fields/<field>.yaml 读取
    地图路径、话题名与速度超时；
  - 启动期自动展开 src/config/description/robot.urdf.xacro 读取底盘碰撞外廓推导 footprint，
    杜绝底盘尺寸在 URDF 与 Nav2 YAML 间多头漂移；
  - 将 controller_server 与 behavior_server 的速度输出统一收敛至 /cmd_vel_nav，
    由 velocity_smoother 作为自主导航期间唯一 /cmd_vel 发布者。
"""

from __future__ import annotations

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


def _extract_chassis_footprint(urdf_xacro_path: Path) -> str:
    """展开 robot.urdf.xacro 读取 base_link 碰撞盒尺寸，单源生成 Nav2 矩形 footprint 字符串。"""
    proc = subprocess.run(
        ["xacro", str(urdf_xacro_path)],
        check=True,
        capture_output=True,
        text=True,
    )
    root = ET.fromstring(proc.stdout)

    for link in root.findall("link"):
        if link.attrib.get("name") != "base_link":
            continue
        box = link.find("./collision/geometry/box")
        if box is None:
            raise ValueError(f"{urdf_xacro_path} 的 base_link 缺少 collision/geometry/box 定义。")
        dims = [float(v) for v in box.attrib.get("size", "").split()]
        if len(dims) != 3 or dims[0] <= 0.0 or dims[1] <= 0.0:
            raise ValueError(f"{urdf_xacro_path} 的 base_link 碰撞盒尺寸非法：{dims}")
        half_x = dims[0] / 2.0
        half_y = dims[1] / 2.0
        return (
            f"[[{half_x:.4f}, {half_y:.4f}], [{half_x:.4f}, {-half_y:.4f}], "
            f"[{-half_x:.4f}, {-half_y:.4f}], [{-half_x:.4f}, {half_y:.4f}]]"
        )

    raise ValueError(f"在 {urdf_xacro_path} 中未找到 base_link 节点。")


def _resolve_field_map_path(config_dir: Path, field_name: str, map_override: str) -> Path:
    """解析并校验静态 2D 栅格地图 YAML 路径（支持显式覆盖，缺失直接报错）。"""
    if map_override:
        resolved = Path(map_override).expanduser().resolve()
        if not resolved.is_file():
            raise FileNotFoundError(f"显式传入的地图文件不存在：{resolved}")
        return resolved

    fields_dir = config_dir / "fields"
    field_path = fields_dir / f"{field_name}.yaml"
    if not field_path.is_file():
        raise FileNotFoundError(f"缺少场地配置文件：{field_path}")

    with field_path.open("r", encoding="utf-8") as file_obj:
        field_cfg = yaml.safe_load(file_obj)
    if not isinstance(field_cfg, dict):
        raise ValueError(f"场地配置根节点必须为键值映射：{field_path}")

    raw_map = str(field_cfg.get("map", "")).strip()
    if not raw_map:
        raise ValueError(f"{field_path} 缺少 map 静态地图字段。")

    map_path = Path(raw_map).expanduser()
    if not map_path.is_absolute():
        map_path = (fields_dir / map_path).resolve()
    if not map_path.is_file():
        raise FileNotFoundError(f"{field_path} 指向的地图文件不存在：{map_path}")
    return map_path


def _render_nav2_runtime_params(
    base_params_path: Path,
    map_yaml_path: Path,
    footprint: str,
    odom_topic: str,
    lidar_topic: str,
    cmd_timeout: float,
) -> Path:
    """将唯一真值源参数注入 Nav2 模板并输出至 ~/.ros/，保持源码树洁净。"""
    with base_params_path.open("r", encoding="utf-8") as file_obj:
        params = yaml.safe_load(file_obj)
    if not isinstance(params, dict):
        raise ValueError(f"Nav2 参数文件根节点必须为键值映射：{base_params_path}")

    params["map_server"]["ros__parameters"]["yaml_filename"] = str(map_yaml_path)
    params["bt_navigator"]["ros__parameters"]["odom_topic"] = odom_topic
    params["controller_server"]["ros__parameters"]["odom_topic"] = odom_topic
    params["velocity_smoother"]["ros__parameters"]["odom_topic"] = odom_topic
    params["velocity_smoother"]["ros__parameters"]["velocity_timeout"] = cmd_timeout

    local_params = params["local_costmap"]["local_costmap"]["ros__parameters"]
    local_params["footprint"] = footprint
    local_params["voxel_layer"]["rslidar"]["topic"] = lidar_topic

    global_params = params["global_costmap"]["global_costmap"]["ros__parameters"]
    global_params["footprint"] = footprint
    global_params["voxel_layer"]["rslidar"]["topic"] = lidar_topic

    ros_home = Path(os.environ.get("ROS_HOME", "").strip() or (Path.home() / ".ros"))
    ros_home.mkdir(parents=True, exist_ok=True)
    runtime_path = ros_home / "gwc2027_nav2_runtime.yaml"
    with runtime_path.open("w", encoding="utf-8") as file_obj:
        yaml.safe_dump(params, file_obj, sort_keys=False)
    return runtime_path


def _build_navigation_nodes(context) -> list[Node]:
    raw_config_path = LaunchConfiguration("config_path").perform(context).strip()
    map_override = LaunchConfiguration("map").perform(context).strip()
    config_dir = _resolve_config_dir(raw_config_path)

    robot_yaml_path = config_dir / "robot.yaml"
    urdf_path = config_dir / "description" / "robot.urdf.xacro"
    if not urdf_path.is_file():
        raise FileNotFoundError(f"缺少唯一机身模型文件：{urdf_path}")

    with robot_yaml_path.open("r", encoding="utf-8") as file_obj:
        robot_cfg = yaml.safe_load(file_obj)
    if not isinstance(robot_cfg, dict):
        raise ValueError(f"运行配置文件根节点必须为键值映射：{robot_yaml_path}")

    requested_field = LaunchConfiguration("field").perform(context).strip()
    field_name = requested_field or str(robot_cfg.get("field", "")).strip()
    if not field_name:
        raise ValueError("src/config/robot.yaml 缺少 field 场地名称配置。")

    cmd_timeout = float(robot_cfg["chassis_cmd_timeout"])
    chassis_cfg = robot_cfg.get("chassis")
    lidar_cfg = robot_cfg.get("lidar")
    loc_cfg = robot_cfg.get("localization")
    if not isinstance(chassis_cfg, dict) or not isinstance(lidar_cfg, dict) or not isinstance(loc_cfg, dict):
        raise ValueError("src/config/robot.yaml 必须包含 chassis、lidar 与 localization 配置段。")

    cmd_vel_topic = str(chassis_cfg["cmd_vel_topic"]).strip()
    lidar_topic = str(lidar_cfg["topic"]).strip()
    odom_topic = str(loc_cfg["odom_topic"]).strip()

    footprint = _extract_chassis_footprint(urdf_path)
    map_yaml_path = _resolve_field_map_path(config_dir, field_name, map_override)

    nav_share_dir = Path(get_package_share_directory("navigation"))
    base_params_path = nav_share_dir / "config" / "nav2_params.yaml"
    if not base_params_path.is_file():
        raise FileNotFoundError(f"缺少 Nav2 基础参数文件：{base_params_path}")

    runtime_params_path = _render_nav2_runtime_params(
        base_params_path=base_params_path,
        map_yaml_path=map_yaml_path,
        footprint=footprint,
        odom_topic=odom_topic,
        lidar_topic=lidar_topic,
        cmd_timeout=cmd_timeout,
    )
    params_arg = [str(runtime_params_path)]

    lifecycle_nodes = [
        "map_server",
        "planner_server",
        "controller_server",
        "behavior_server",
        "bt_navigator",
        "velocity_smoother",
    ]

    map_server_node = Node(
        package="nav2_map_server",
        executable="map_server",
        name="map_server",
        output="screen",
        parameters=params_arg,
    )
    planner_server_node = Node(
        package="nav2_planner",
        executable="planner_server",
        name="planner_server",
        output="screen",
        parameters=params_arg,
    )
    # 控制器与恢复行为均发至中间话题 /cmd_vel_nav，由 velocity_smoother 唯一输出至 /cmd_vel
    controller_server_node = Node(
        package="nav2_controller",
        executable="controller_server",
        name="controller_server",
        output="screen",
        parameters=params_arg,
        remappings=[("cmd_vel", "/cmd_vel_nav")],
    )
    behavior_server_node = Node(
        package="nav2_behaviors",
        executable="behavior_server",
        name="behavior_server",
        output="screen",
        parameters=params_arg,
        remappings=[("cmd_vel", "/cmd_vel_nav")],
    )
    bt_navigator_node = Node(
        package="nav2_bt_navigator",
        executable="bt_navigator",
        name="bt_navigator",
        output="screen",
        parameters=params_arg,
    )
    velocity_smoother_node = Node(
        package="nav2_velocity_smoother",
        executable="velocity_smoother",
        name="velocity_smoother",
        output="screen",
        parameters=params_arg,
        remappings=[
            ("cmd_vel", "/cmd_vel_nav"),
            ("cmd_vel_smoothed", cmd_vel_topic),
        ],
    )
    lifecycle_manager_node = Node(
        package="nav2_lifecycle_manager",
        executable="lifecycle_manager",
        name="lifecycle_manager_navigation",
        output="screen",
        parameters=[
            {
                "use_sim_time": False,
                "autostart": True,
                "node_names": lifecycle_nodes,
            }
        ],
    )

    return [
        map_server_node,
        planner_server_node,
        controller_server_node,
        behavior_server_node,
        bt_navigator_node,
        velocity_smoother_node,
        lifecycle_manager_node,
    ]


def generate_launch_description() -> LaunchDescription:
    declare_config_path = DeclareLaunchArgument(
        "config_path",
        default_value="",
        description="可选：显式指定 robot.yaml 路径（默认自动向上定位 src/config/robot.yaml）",
    )
    declare_map = DeclareLaunchArgument(
        "map",
        default_value="",
        description="可选：覆盖场地配置中的静态地图 YAML 路径",
    )
    declare_field = DeclareLaunchArgument(
        "field",
        default_value="",
        description="可选：覆盖 robot.yaml 中的 field 场地名（如 cd1/cd2/cd3）",
    )
    return LaunchDescription(
        [
            declare_config_path,
            declare_map,
            declare_field,
            OpaqueFunction(function=_build_navigation_nodes),
        ]
    )
