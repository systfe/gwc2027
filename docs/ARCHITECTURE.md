# 购物车架构总图（gwc2027）

> 目标结构契约。每完成 `docs/重构指南.md` 中的一步，须按实测结果同步更新本文件（节点名、话题名、TF 以实测为准）。

## 模块拓扑与数据流

```mermaid
flowchart LR
  subgraph TOP["直接启动区（src/robot_control/，普通 Python 文件夹）"]
    rc["src/robot_control/<br/>过程式比赛总控（三类移动 / 5 轴伸缩臂 / 外置 AI / /fleet/sync）"]
  end
  subgraph CFG["静态配置区（src/config/，普通文件夹）"]
    cfg_yaml["src/config/robot.yaml + fields/"]
    cfg_desc["src/config/description/<br/>URDF / 静态 TF / RViz"]
    cfg_if["src/config/interfaces/<br/>msg / srv (ament_cmake)"]
  end
  subgraph ROS["ROS2 一键启动栈（src/）"]
    bringup["bringup<br/>唯一 robot.launch.py + 录包"]
    nav["navigation<br/>Nav2 规划与控制"]
    loc["localization<br/>FAST-LIMO + 轮速 EKF 融合"]
    vis["vision<br/>相机与视觉识别"]
    drv["driver_control<br/>STM32 v2 IMU / 舵轮底盘与轮速 / 执行器"]
    lidar["third_party: rslidar_sdk<br/>RSBP 32 线雷达"]
  end

  bringup --> cfg_yaml
  bringup --> cfg_desc
  bringup --> nav
  bringup --> loc
  bringup --> vis
  bringup --> drv
  bringup --> lidar
  rc --> cfg_yaml
  rc -->|Nav2 / Spin Action| nav
  rc -->|视觉话题| vis
  rc -->|通用舵机 / 短距微移| drv
  nav -->|/cmd_vel| drv
  nav --> loc
  drv -->|/imu /wheel_odom| loc
  loc --> lidar
  loc --> cfg_desc
  drv --> cfg_if
  vis --> cfg_if
  rc --> cfg_if
  plugins["可选插件包（独立启停，删掉零影响）<br/>如 overhead_gt 观测 / simulation 仿真"] -.标准 ROS2 话题 / 只读配置.-> loc
```

## TF 树（REP-105）

> 约定：`base_link` 原点位于底盘几何中心在地面上的投影点（`z = 0` 即地面），`+X` 朝车头、`+Y` 朝左、`+Z` 向上；静态外参唯一真值源为 `src/config/description/robot.urdf.xacro`。

```text
map ──(localization: map_to_odom)──> odom ──(localization: ekf_filter_node)──> base_link
                                                ├─(robot_state_publisher, 静态)─> lidar_link
                                                └─(robot_state_publisher, 静态)─> imu_link
```

## 职责边界

| 目录 / 包 | 性质 | 负责发布 / 提供 | 订阅 / 依赖 | 明确禁止 |
|---|---|---|---|---|
| `src/config/` | 普通文件夹 | 唯一 `robot.yaml`（入 Git）、`fields/`、`description/`（`robot.urdf.xacro`、静态 TF 外参、标准 `robot.rviz`） | — | 放业务逻辑；在别处重复定义外参 |
| `src/config/interfaces/` | `ament_cmake` 子包 | 极简跨包自定义消息：`Detection.msg`、`DetectionArray.msg`（通用像素框/类别/置信度/耗时） | `std_msgs` | 写死舵机业务动作、2027 具体商品字典或双车业务字段 |
| `src/robot_control/` | 普通 Python 文件夹（`python3 src/robot_control/main.py` 直启） | 过程式比赛总控（`ros_bridge` 唯一共享节点、`drive_control` 三类运动、`motor_control` 5 轴伸缩臂、`vision_client`、`comm_control` 外置 AI + `/fleet/sync` 自由 JSON、`fields/<field>.py` 比赛点位，见 ADR-0006） | `config/robot.yaml`、`/navigate_to_pose`、`/spin`、`TF`、`/camera/image_raw`、`/vision/detections`、`/actuator_cmd`、`/cmd_vel`（短距微移前自动取消导航）、`/fleet/sync` | 做成 `ament_python` 或 `launch.py`；硬编码绝对路径；在底层写死业务动作或自写 PurePursuit |
| `src/driver_control/` | `ament_python` | `stm32_imu_node`（STM32 v2 `0x82/0x1101` 端口 `55155` → `/imu`，`RELIABLE+VOLATILE` 浅队列，严守 PTP 锁定与单调递增时间戳门控，带 200 Hz 频率与丢帧统计）、`stm32_chassis_node`（50 Hz v2 114B TLV 合帧下发、200 Hz `0x81` 反馈解码含 v0.4.9 `0x1014`~`0x1016`/精简反馈/板端找零忙门控、双轮舵轮软限位逆/正解含单周期限步与抗饱和舵角积分消静差、开机自动绝对编码器柔顺回正至最优直行零位、超时急停、`/wheel_odom`、`/chassis/state` 含实测与目标舵角/轮速遥测及 `/chassis/{home_swerve,emergency_stop,emergency_reset}` 服务，保留 `/actuator_cmd` 薄通道）；键盘遥控复用系统 `teleop_twist_keyboard` | `/cmd_vel`（`Twist`）、`/actuator_cmd`（`Int32MultiArray`） | 做定位/规划；写死舵机编号映射或固定动作；静默回退非 PTP 时间戳；向定位放行非单调 IMU 时间戳；对 5B 精简反馈 AK60 执行堵转找零或 `CMD 17` 覆写标定零点 |
| `src/localization/` | `ament_cmake` | `localization.launch.py`（`mode:=nav|mapping`，`fast_limo` 输出 `/localization/lio_body` 与 `/localization/cloud` 并关闭自身 TF，`lio_odom_bridge` 过滤未校准帧输出 `/localization/lio_odom`，`ekf_filter_node` 融合 LIO 位姿与 `/wheel_odom` 速度唯一发布 `/odom` 与 `odom→base_link`，`map_to_odom_broadcaster` 显式发布 `map→odom`） | `/rslidar_points`、`/imu`、`/wheel_odom`、`robot.urdf.xacro` 外参、`fields/<field>.yaml` | 塞入多套算法源码；修改 `src/third_party/`；发布 `/cmd_vel`；隐蔽锁死伪重定位 |
| `src/navigation/` | `ament_cmake` | `navigation.launch.py`（apt 精简 Nav2 6 节点：`map_server`、`planner_server` Theta\*、`controller_server` 全向 DWB、`behavior_server`、`bt_navigator`、`velocity_smoother`；`controller_server`/`behavior_server` 收敛至 `/cmd_vel_nav`，由 `velocity_smoother` 唯一发布 `/cmd_vel`） | `TF`、`/odom`、`/rslidar_points`（3D `VoxelLayer`）、`robot.urdf.xacro` 外廓、`fields/<field>.yaml` 先验地图、`/navigate_to_pose` Action | 直接操作底层硬件；多节点并发布 `/cmd_vel`；`mode:=mapping` 时拉起导航 |
| `src/vision/` | `ament_python` | `vision.launch.py`（复用系统 apt `v4l2_camera_node` 发布 `/camera/image_raw` + `/camera/camera_info`，`yolo_detector_node` 按 `vision_device: auto` 限频推理发布 `/vision/detections` 与按需 `/vision/debug_image`） | `/camera/image_raw`（`RELIABLE depth=1`）、`config/robot.yaml`、`interfaces` | 直接控制底盘或舵机；弹窗 `cv2.imshow`；绑定具体商品业务规则 |
| `src/bringup/` | `ament_python` | 唯一顶层启动入口 `robot.launch.py`（支持 `mode:=nav|mapping`、`field:=` 场地透传与启动前校验、各子模块开关）与无业务逻辑就绪门控 `wait_ready`；录包独立使用 `scripts/record_run.sh` | 读取 `src/config/robot.yaml` 组装下层模块，查询 TF/Nav2/话题就绪状态 | 包含比赛业务逻辑；侵入仿真分支代码 |
| `src/third_party/` | 外部源码隔离区 | 由 `deps.repos` 锁版本的 `rslidar_sdk`（`v1.5.18` + `rslidar_msg` `v1.5.9`，经根目录 `colcon.meta` 启用 `XYZIRT`，发布 `/rslidar_points`）与主 LIO `fast_LIMO`（`ros2-v2.1.0`） | — | 直接改上游源码打补丁；纳入本库提交 |

> **插件包扩展契约**：任何独立运行的可选**插件包**（如外部真值 `overhead_gt`、仿真插件及潜在上层编排工具）一律遵循单向解耦与独立启停原则，严禁放入 `src/` 或反向侵入本体；完整接口、端口/QoS/TF 避让表与验收门禁见 [docs/PLUGIN_GUIDE.md](PLUGIN_GUIDE.md) 与 [ADR-0008](adr/0008-plugin-package-architecture.md)。
