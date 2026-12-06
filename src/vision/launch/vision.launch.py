"""gwc2027 视觉识别模块启动入口（系统 v4l2_camera + 通用 YOLO 检测节点）。

职责边界：
  - 复用系统 apt 包 v4l2_camera 发布标准 /camera/image_raw 与 /camera/camera_info；
  - 支持 camera:=false 跳过实体相机，直接对接离线 rosbag、测试图流或外部仿真图像；
  - 全部相机与推理参数从唯一运行配置 src/config/robot.yaml 单源读取。
"""

from __future__ import annotations

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from vision.vision_core import load_robot_config, resolve_camera_device


def _build_vision_nodes(context) -> list[Node]:
    raw_config_path = LaunchConfiguration("config_path").perform(context).strip()
    start_camera = LaunchConfiguration("camera").perform(context).strip().lower() == "true"
    camera_device_override = LaunchConfiguration("camera_device").perform(context).strip()
    device_override = LaunchConfiguration("device").perform(context).strip()
    model_path_override = LaunchConfiguration("model_path").perform(context).strip()

    robot_cfg, _ = load_robot_config(raw_config_path or None)
    vision_cfg = robot_cfg.get("vision")
    if not isinstance(vision_cfg, dict):
        raise ValueError("src/config/robot.yaml 缺少 vision 配置段。")

    image_topic = str(vision_cfg["image_topic"]).strip()
    camera_info_topic = str(vision_cfg["camera_info_topic"]).strip()
    camera_frame_id = str(vision_cfg["camera_frame_id"]).strip()
    pixel_format = str(vision_cfg["pixel_format"]).strip()
    image_width = int(vision_cfg["image_width"])
    image_height = int(vision_cfg["image_height"])

    nodes: list[Node] = []

    if start_camera:
        device_spec = camera_device_override or str(vision_cfg["camera_device"])
        resolved_video_device = resolve_camera_device(device_spec)
        camera_node = Node(
            package="v4l2_camera",
            executable="v4l2_camera_node",
            name="camera_node",
            output="screen",
            parameters=[
                {
                    "video_device": resolved_video_device,
                    "camera_frame_id": camera_frame_id,
                    "pixel_format": pixel_format,
                    "image_size": [image_width, image_height],
                    "output_encoding": "bgr8",
                }
            ],
            remappings=[
                ("image_raw", image_topic),
                ("camera_info", camera_info_topic),
            ],
        )
        nodes.append(camera_node)

    detector_node = Node(
        package="vision",
        executable="detector_node",
        name="yolo_detector_node",
        output="screen",
        parameters=[
            {
                "config_path": raw_config_path,
                "device_override": device_override,
                "model_path_override": model_path_override,
            }
        ],
    )
    nodes.append(detector_node)
    return nodes


def generate_launch_description() -> LaunchDescription:
    declare_config_path = DeclareLaunchArgument(
        "config_path",
        default_value="",
        description="可选：显式指定 robot.yaml 路径（默认自动向上定位 src/config/robot.yaml）",
    )
    declare_camera = DeclareLaunchArgument(
        "camera",
        default_value="true",
        description="是否启动 v4l2_camera 实体相机采集（离线 rosbag / 仿真喂图时传 camera:=false）",
    )
    declare_camera_device = DeclareLaunchArgument(
        "camera_device",
        default_value="",
        description="可选：覆盖 robot.yaml 中的 vision.camera_device",
    )
    declare_device = DeclareLaunchArgument(
        "device",
        default_value="",
        description="可选：覆盖 robot.yaml 中的 vision_device（auto / cpu / cuda:0）",
    )
    declare_model_path = DeclareLaunchArgument(
        "model_path",
        default_value="",
        description="可选：覆盖 robot.yaml 中的 vision.model_path 权重路径",
    )
    return LaunchDescription(
        [
            declare_config_path,
            declare_camera,
            declare_camera_device,
            declare_device,
            declare_model_path,
            OpaqueFunction(function=_build_vision_nodes),
        ]
    )
