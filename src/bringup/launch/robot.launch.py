"""gwc2027 唯一顶层启动入口（逐步挂载静态模型、时间同步、驱动、定位、导航与视觉）。"""

from __future__ import annotations

import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    OpaqueFunction,
    SetEnvironmentVariable,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import yaml


def _locate_repo_root() -> Path:
    """从当前 launch 真实路径向上回溯包含 scripts/run_ptp.sh 与 src/config 的仓库根。"""
    current_path = Path(__file__).resolve()
    for ancestor in current_path.parents:
        if (ancestor / "scripts" / "run_ptp.sh").is_file() and (ancestor / "src" / "config").is_dir():
            return ancestor

    raise FileNotFoundError(
        f"无法从 {current_path} 向上定位 gwc2027 仓库根目录（需包含 scripts/run_ptp.sh 与 src/config）。"
    )


def _locate_config_dir(repo_root: Path) -> Path:
    """定位唯一静态配置目录，支持环境变量 GWC_CONFIG_DIR 覆盖且禁用静默回退。"""
    env_override = os.environ.get("GWC_CONFIG_DIR", "").strip()
    if env_override:
        config_dir = Path(env_override).expanduser().resolve()
        if not (config_dir / "robot.yaml").is_file():
            raise FileNotFoundError(
                f"环境变量 GWC_CONFIG_DIR 指向的目录缺少 robot.yaml：{config_dir}"
            )
        return config_dir

    config_dir = repo_root / "src" / "config"
    if not (config_dir / "robot.yaml").is_file():
        raise FileNotFoundError(f"缺少唯一运行配置文件：{config_dir / 'robot.yaml'}")
    return config_dir


def _require_file(path: Path, label: str) -> Path:
    """校验关键配置或脚本文件存在，缺失时显式中止启动。"""
    if not path.is_file():
        raise FileNotFoundError(f"缺少{label}文件：{path}")
    return path


def _render_rslidar_runtime_config(robot_cfg: dict) -> Path:
    """将唯一运行配置 robot.yaml 中的 lidar 段渲染为 rslidar_sdk 运行期配置。

    写入 ~/.ros/ 而非仓库内，保持源码树洁净且杜绝多头维护第三方 YAML。
    """
    lidar_cfg = robot_cfg.get("lidar")
    if not isinstance(lidar_cfg, dict):
        raise ValueError("src/config/robot.yaml 缺少 lidar 配置段。")

    min_distance = float(lidar_cfg["min_distance"])
    max_distance = float(lidar_cfg["max_distance"])
    if min_distance < 0.0 or max_distance <= min_distance:
        raise ValueError(
            f"lidar 距离范围非法：min_distance={min_distance}, max_distance={max_distance}"
        )

    queue_length = int(lidar_cfg["queue_length"])
    if queue_length < 1:
        raise ValueError(f"lidar.queue_length 必须 >= 1，实际={queue_length}")

    sdk_config = {
        "common": {
            "msg_source": 1,
            "send_packet_ros": False,
            "send_point_cloud_ros": True,
        },
        "lidar": [
            {
                "driver": {
                    "lidar_type": str(lidar_cfg["type"]),
                    "host_address": str(lidar_cfg["host_address"]),
                    "msop_port": int(lidar_cfg["msop_port"]),
                    "difop_port": int(lidar_cfg["difop_port"]),
                    "user_layer_bytes": 0,
                    "tail_layer_bytes": 0,
                    "min_distance": min_distance,
                    "max_distance": max_distance,
                    "use_lidar_clock": bool(lidar_cfg["use_lidar_clock"]),
                    "dense_points": bool(lidar_cfg["dense_points"]),
                    "ts_first_point": bool(lidar_cfg["ts_first_point"]),
                    "start_angle": 0,
                    "end_angle": 360,
                },
                "ros": {
                    "ros_frame_id": str(lidar_cfg["frame_id"]),
                    "ros_send_point_cloud_topic": str(lidar_cfg["topic"]),
                    "ros_queue_length": queue_length,
                },
            }
        ],
    }

    ros_home = Path(os.environ.get("ROS_HOME", "").strip() or (Path.home() / ".ros"))
    ros_home.mkdir(parents=True, exist_ok=True)
    runtime_path = ros_home / "gwc2027_rslidar_runtime.yaml"
    with runtime_path.open("w", encoding="utf-8") as file_obj:
        yaml.safe_dump(sdk_config, file_obj, sort_keys=False)
    return runtime_path


def generate_launch_description() -> LaunchDescription:
    repo_root = _locate_repo_root()
    config_dir = _locate_config_dir(repo_root)
    robot_yaml_path = _require_file(config_dir / "robot.yaml", "运行配置")
    description_dir = config_dir / "description"
    urdf_path = _require_file(description_dir / "robot.urdf.xacro", "机身 URDF 模型")
    rviz_config_path = _require_file(description_dir / "robot.rviz", "RViz 视图配置")
    ptp_script_path = _require_file(repo_root / "scripts" / "run_ptp.sh", "PTP 启动脚本")

    with robot_yaml_path.open("r", encoding="utf-8") as file_obj:
        robot_cfg = yaml.safe_load(file_obj)
    if not isinstance(robot_cfg, dict):
        raise ValueError(f"运行配置文件根节点必须为键值映射：{robot_yaml_path}")

    ptp_cfg = robot_cfg.get("ptp")
    ptp_default_enabled = (
        "true" if isinstance(ptp_cfg, dict) and bool(ptp_cfg.get("enabled", False)) else "false"
    )
    vision_cfg = robot_cfg.get("vision")
    vision_default_enabled = (
        "true" if isinstance(vision_cfg, dict) and bool(vision_cfg.get("enabled", False)) else "false"
    )
    loc_cfg = robot_cfg.get("localization")
    default_mode = (
        str(loc_cfg.get("mode", "nav")).strip() if isinstance(loc_cfg, dict) else "nav"
    ) or "nav"
    default_field = str(robot_cfg.get("field", "")).strip()
    if not default_field:
        raise ValueError("src/config/robot.yaml 缺少 field 场地名称配置。")
    rslidar_config_path = _render_rslidar_runtime_config(robot_cfg)

    # 默认启用 CycloneDDS 避免 Humble FastDDS 大帧点云掉帧；不死绑有线网卡以免离线/Wi-Fi 受阻
    set_rmw_env = SetEnvironmentVariable(
        name="RMW_IMPLEMENTATION",
        value=os.environ.get("RMW_IMPLEMENTATION", "").strip() or "rmw_cyclonedds_cpp",
    )

    declare_rviz = DeclareLaunchArgument(
        "rviz",
        default_value="false",
        description="是否同时启动 RViz2 可视化（无屏实车默认 false，调试时传 rviz:=true）",
    )
    declare_imu = DeclareLaunchArgument(
        "imu",
        default_value="true",
        description="是否启动 STM32 UDP IMU 驱动节点",
    )
    declare_chassis = DeclareLaunchArgument(
        "chassis",
        default_value="true",
        description="是否启动 STM32 底盘与通用执行器 UDP 驱动节点",
    )
    declare_lidar = DeclareLaunchArgument(
        "lidar",
        default_value="true",
        description="是否启动速腾 RSBP 雷达驱动节点（rslidar_sdk）",
    )
    declare_localization = DeclareLaunchArgument(
        "localization",
        default_value="true",
        description="是否启动定位模块（localization / FAST-LIMO）",
    )
    declare_navigation = DeclareLaunchArgument(
        "navigation",
        default_value="true",
        description="是否在 nav 模式下启动 Nav2 规划与控制栈（mapping 模式自动跳过）",
    )
    declare_vision = DeclareLaunchArgument(
        "vision",
        default_value=vision_default_enabled,
        description="是否启动视觉相机采集与 YOLO 检测节点（默认读取 robot.yaml 中的 vision.enabled）",
    )
    declare_mode = DeclareLaunchArgument(
        "mode",
        default_value=default_mode,
        description="运行模式：nav（导航定位）或 mapping（建图），默认读取 robot.yaml",
    )
    declare_field = DeclareLaunchArgument(
        "field",
        default_value=default_field,
        description="场地配置名（同步透传给 localization 与 navigation，默认读取 robot.yaml）",
    )
    declare_ptp = DeclareLaunchArgument(
        "ptp",
        default_value=ptp_default_enabled,
        description="是否由顶层启动同步托管 ptp4l（默认读取 robot.yaml 中的 ptp.enabled）",
    )

    # Humble 中必须显式包装为 str，避免 launch_ros 将含注释的 XML 字符串误解析为 YAML
    robot_description = ParameterValue(
        Command(["xacro ", str(urdf_path)]),
        value_type=str,
    )

    robot_state_publisher_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="screen",
        parameters=[{"robot_description": robot_description}],
    )

    ptp_process = ExecuteProcess(
        condition=IfCondition(LaunchConfiguration("ptp")),
        cmd=["bash", str(ptp_script_path)],
        output="screen",
    )

    imu_node = Node(
        condition=IfCondition(LaunchConfiguration("imu")),
        package="driver_control",
        executable="imu_node",
        name="stm32_imu_node",
        output="screen",
        parameters=[{"config_path": str(robot_yaml_path)}],
    )

    chassis_node = Node(
        condition=IfCondition(LaunchConfiguration("chassis")),
        package="driver_control",
        executable="chassis_node",
        name="stm32_chassis_node",
        output="screen",
        parameters=[{"config_path": str(robot_yaml_path)}],
    )

    # rslidar_sdk_node 内部创建 param_handle 与 rslidar_points_destination_0 两个节点，
    # 不显式覆盖 name 以免被 --ros-args -r __node 映射为同名节点触发告警
    lidar_node = Node(
        condition=IfCondition(LaunchConfiguration("lidar")),
        package="rslidar_sdk",
        executable="rslidar_sdk_node",
        output="screen",
        parameters=[{"config_path": str(rslidar_config_path)}],
    )

    localization_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            str(
                Path(get_package_share_directory("localization"))
                / "launch"
                / "localization.launch.py"
            )
        ),
        condition=IfCondition(LaunchConfiguration("localization")),
        launch_arguments={
            "mode": LaunchConfiguration("mode"),
            "field": LaunchConfiguration("field"),
            "config_path": str(robot_yaml_path),
        }.items(),
    )

    # 仅在 navigation:=true 且 mode:=nav 时启动 Nav2，避免建图阶段与手动遥控抢占 /cmd_vel
    navigation_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            str(
                Path(get_package_share_directory("navigation"))
                / "launch"
                / "navigation.launch.py"
            )
        ),
        condition=IfCondition(
            PythonExpression(
                [
                    "'",
                    LaunchConfiguration("navigation"),
                    "'.lower() == 'true' and '",
                    LaunchConfiguration("mode"),
                    "' == 'nav'",
                ]
            )
        ),
        launch_arguments={
            "field": LaunchConfiguration("field"),
            "config_path": str(robot_yaml_path),
        }.items(),
    )

    vision_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            str(
                Path(get_package_share_directory("vision"))
                / "launch"
                / "vision.launch.py"
            )
        ),
        condition=IfCondition(LaunchConfiguration("vision")),
        launch_arguments={
            "config_path": str(robot_yaml_path),
        }.items(),
    )

    rviz_node = Node(
        condition=IfCondition(LaunchConfiguration("rviz")),
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="screen",
        arguments=["-d", str(rviz_config_path)],
    )

    def _validate_selected_field(context):
        selected_field = LaunchConfiguration("field").perform(context).strip()
        if not selected_field:
            raise ValueError("参数 field 不能为空。")
        field_file = config_dir / "fields" / f"{selected_field}.yaml"
        if not field_file.is_file():
            raise FileNotFoundError(f"缺少场地配置文件：{field_file}")
        return []

    return LaunchDescription(
        [
            set_rmw_env,
            declare_rviz,
            declare_imu,
            declare_chassis,
            declare_lidar,
            declare_localization,
            declare_navigation,
            declare_vision,
            declare_mode,
            declare_field,
            declare_ptp,
            # 在拉起任何子节点前先校验场地文件存在，避免非法 field 导致先起节点残留
            OpaqueFunction(function=_validate_selected_field),
            robot_state_publisher_node,
            ptp_process,
            imu_node,
            chassis_node,
            lidar_node,
            localization_launch,
            navigation_launch,
            vision_launch,
            rviz_node,
        ]
    )
