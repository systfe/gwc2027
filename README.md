# gwc2027 — 同构双车伸缩臂购物车 ROS 2 工程

面向 Ubuntu 22.04 + ROS 2 Humble 的同构双车（1 号车 / 2 号车）购物车导航与控制仓库：纯宿主机原生精简安装、唯一运行配置 `src/config/robot.yaml`（直接入 Git）、速腾 `RSBP` 32 线雷达、STM32 v2 双轮舵轮与 IMU 驱动、`FAST-LIMO` + 轮速 EKF 定位融合、精简 apt `Nav2`（Theta\* + 全向 DWB + VoxelLayer）、`v4l2_camera` + YOLO 视觉与直接运行 Python 比赛总控。

## 10 分钟跨机部署与启动

### 1. 克隆并准备宿主机环境

```bash
git clone <你的仓库地址> gwc2027
cd gwc2027
bash scripts/setup_env.sh
```

`scripts/setup_env.sh` 幂等完成基础 apt 工具安装、`deps.repos` 拉取至 `src/third_party/`（`rslidar_msg`、`rslidar_sdk`+`rs_driver`、`fast_LIMO`）、`rosdep install` 与 `ptp4l` 最小权限配置，并给出本机推荐编译并发数。

> 如需启用视觉推理（`vision:=true`），确保宿主机 Python 已安装 `torch` 与 `ultralytics`（**勿升级系统 `numpy` 到 2.x**，以免破坏 ROS Humble `cv_bridge`），并将权重文件放入 `src/vision/weights/`（已被 `.gitignore` 忽略不入库），在 `src/config/robot.yaml` 更新 `vision.model_path`。

### 2. 仅修改本机运行配置

编辑唯一配置文件 [src/config/robot.yaml](src/config/robot.yaml)：
- `robot_id`：`1`（1 号车）或 `2`（2 号车）
- `field`：当前场地名（对应 `src/config/fields/<field>.yaml` 与 `src/robot_control/fields/<field>.py`）
- `chassis.mcu_address`：STM32 控制板 IP（宿主机有线网卡须配置为 `192.168.101.102`，匹配 STM32 v2 固件 IMU 单播目的地址）
- `chassis.swerve.*`：双轮对角舵轮几何、实车标定朝前零位/软限位（单源维护于 `robot.yaml`，换车须核对）与回正策略（默认 `homing_mode: calibrated_align`、`auto_home_on_start: false`；板端自带上电回正时设 `require_homing: false` 启动直开）
- `network_interface` / `vision_device`：保持 `auto` 自动探测（多有线网卡时显式填写网卡名）

### 3. 编译并校验

```bash
source /opt/ros/humble/setup.bash
# 按 scripts/setup_env.sh 输出的本机建议并发数替换 --parallel-workers（例如 7）
colcon build --symlink-install --parallel-workers 4
source install/setup.bash
python3 -m pytest \
  scripts/test_panel.py \
  src/robot_control/tests/test_robot_control.py \
  src/bringup/test/test_wait_ready.py \
  src/vision/test/test_vision_core.py \
  src/driver_control/test/test_chassis_protocol.py \
  src/driver_control/test/test_imu_protocol.py \
  src/driver_control/test/test_swerve_kinematics.py \
  src/localization/test/test_lio_odom_bridge.py
```

### 4. 一键启动（推荐独立桌面控制面板，也支持命令行）

#### 方式 A：独立桌面控制面板（原生独立窗口，不占浏览器标签页与外部端口）

> 依赖系统 apt 包（`scripts/setup_env.sh` 已自动包含，Ubuntu 22.04 桌面版通常已预装，**零 pip 安装、不碰 ROS `numpy 1.x`**）：
> `sudo apt-get install -y python3-gi gir1.2-gtk-3.0 gir1.2-webkit2-4.0`

```bash
# 打开独立桌面控制面板窗口（单实例：已打开时再次启动自动置顶，不暴露外部端口）
python3 scripts/panel.py

# 可选：为当前用户生成无终端黑框的桌面双击启动图标（不向仓库写入硬编码路径）
python3 scripts/panel.py --install-desktop
```

面板直接联动唯一配置 [src/config/robot.yaml](src/config/robot.yaml)（保留全部注释），支持切 1/2 号车、切场地、改 STM32 IP、一键起停底层栈（自动运行 `wait_ready` 就绪检测）、比赛总控、MCAP 录包与键盘遥控（与 Nav2 双向安全互锁），并实时显示 4 路终端日志；关闭窗口时若有运行中服务会先弹窗确认再按安全顺序自动停机。纯 SSH 无图形环境请直接使用下方方式 B。

#### 方式 B：命令行直接启动

```bash
# 终端 1：拉起底层栈（常用覆盖：mode:=nav|mapping field:=cd1 vision:=true rviz:=true ptp:=true）
source install/setup.bash
ros2 launch bringup robot.launch.py

# 终端 2：等待底层真实就绪（零固定 sleep）后直接启动比赛总控
source install/setup.bash
ros2 run bringup wait_ready
python3 src/robot_control/main.py

# 终端 3（推荐）：独立运行 MCAP 全量录包 + 日志 + 快照留证
bash scripts/record_run.sh run_tag
```

手动键盘遥控（**严禁与自主导航并发**，启动底层栈时传 `navigation:=false`）：

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

舵轮航向找零、急停控制与独立台架工具：

```bash
# 按需执行标定零位柔顺回正（require_homing=true 时驱动前必调；确认车轮周围净空）
ros2 service call /chassis/home_swerve std_srvs/srv/Trigger {}

# 软件急停锁存 / 解除急停锁存
ros2 service call /chassis/emergency_stop std_srvs/srv/Trigger {}
ros2 service call /chassis/emergency_reset std_srvs/srv/Trigger {}

# 独立台架调试 / OTA 固件升级 / Flash 配置工具（勿与底层栈并发抢占 STM32 端口）
python3 scripts/udp_motor_web.py
```

## 目录与关键文档

| 路径 | 职责 |
|---|---|
| [src/config/](src/config/robot.yaml) | 唯一运行配置 `robot.yaml`、底层场地地图 `fields/`、唯一外参真值 `description/robot.urdf.xacro` 与自定义消息 `interfaces/` |
| [src/driver_control/](src/driver_control/package.xml) | STM32 v2 IMU（`55155`）与双轮舵轮 UDP 驱动（逆/正解、找零、急停、`/wheel_odom`、`/chassis/state`、`/actuator_cmd` 透传） |
| [src/localization/](src/localization/package.xml) | `FAST-LIMO` + `lio_odom_bridge` + `robot_localization` EKF 轮速融合（URDF 外参单源注入，显式发 `map → odom`） |
| [src/navigation/](src/navigation/package.xml) | 精简 apt Nav2 6 节点（Theta\* + 全向 DWB + 3D VoxelLayer，自动从 URDF 推导 `footprint`） |
| [src/vision/](src/vision/package.xml) | 复用系统 `v4l2_camera` + YOLO 限频检测节点（`vision_device: auto` CUDA/CPU 适配） |
| [src/bringup/](src/bringup/package.xml) | 唯一顶层入口 `robot.launch.py` 与就绪门控 `wait_ready` |
| [src/robot_control/](src/robot_control/main.py) | 普通 Python 比赛总控目录（三类移动、5 轴伸缩臂、视觉订阅、外置 AI 与 `/fleet/sync`） |

延伸阅读：[架构总图](docs/ARCHITECTURE.md) · [插件包开发指南](docs/PLUGIN_GUIDE.md) · [领域术语表](GLOSSARY.md) · [架构决策记录](docs/adr/) · [交接与复盘日志](docs/HANDOFF.md) · [重构指南](docs/重构指南.md)
