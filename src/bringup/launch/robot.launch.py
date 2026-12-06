"""gwc2027 唯一顶层启动入口（逐步挂载静态模型、驱动、定位、导航与视觉）。"""

from __future__ import annotations

import os
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _locate_config_dir() -> Path:
    """定位全库唯一的静态配置目录 src/config，禁止任何用户绝对路径硬编码。

    查找优先级：
      1. 环境变量 GWC_CONFIG_DIR（显式指定时若无效则直接报错，不静默回退）；
      2. 从当前 launch 文件真实路径向上回溯包含 src/config/robot.yaml 的仓库根目录。
    """
    env_override = os.environ.get("GWC_CONFIG_DIR", "").strip()
    if env_override:
        config_dir = Path(env_override).expanduser().resolve()
        if not (config_dir / "robot.yaml").is_file():
            raise FileNotFoundError(
                f"环境变量 GWC_CONFIG_DIR 指向的目录缺少 robot.yaml：{config_dir}"
            )
        return config_dir

    current_path = Path(__file__).resolve()
    for ancestor in current_path.parents:
        candidate = ancestor / "src" / "config"
        if (candidate / "robot.yaml").is_file():
            return candidate

    raise FileNotFoundError(
        f"无法从 {current_path} 向上定位包含 src/config/robot.yaml 的工作区根目录，"
        "请确认在 gwc2027 工作区内运行或设置环境变量 GWC_CONFIG_DIR。"
    )


def _require_file(path: Path, label: str) -> Path:
    """校验关键配置或模型文件存在，缺失时显式中止启动。"""
    if not path.is_file():
        raise FileNotFoundError(f"缺少{label}文件：{path}")
    return path


def generate_launch_description() -> LaunchDescription:
    config_dir = _locate_config_dir()
    description_dir = config_dir / "description"
    urdf_path = _require_file(description_dir / "robot.urdf.xacro", "机身 URDF 模型")
    rviz_config_path = _require_file(description_dir / "robot.rviz", "RViz 视图配置")

    declare_rviz = DeclareLaunchArgument(
        "rviz",
        default_value="false",
        description="是否同时启动 RViz2 可视化（无屏实车默认 false，调试时传 rviz:=true）",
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
            robot_state_publisher_node,
            rviz_node,
        ]
    )