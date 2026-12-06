"""gwc2027 唯一顶层启动入口（逐步挂载静态模型、时间同步、驱动、定位、导航与视觉）。"""

from __future__ import annotations

import os
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration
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

    rviz_node = Node(
        condition=IfCondition(LaunchConfiguration("rviz")),
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="screen",
        arguments=["-d", str(rviz_config_path)],
    )

    return LaunchDescription(
        [
            declare_rviz,
            declare_imu,
            declare_chassis,
            declare_ptp,
            robot_state_publisher_node,
            ptp_process,
            imu_node,
            chassis_node,
            rviz_node,
        ]
    )
