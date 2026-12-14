# gwc2027 插件包开发与接入准则

> 适用对象：人类开发者与 AI Agent。后续立项、编写、评审或联调任何面向 `gwc2027` 的**插件包**（如外部观测、仿真、潜在的上层任务编排工具等）时，请直接引用本文件作为接口契约与验收门禁。
>
> 配套架构决策：[ADR-0004（仿真解耦先例）](adr/0004-simulation-as-decoupled-plugin.md) · [ADR-0008（通用插件包架构）](adr/0008-plugin-package-architecture.md) · [架构总图](ARCHITECTURE.md) · [领域术语表](../GLOSSARY.md)

---

## 1. 定位与五大核心铁律

**插件包**是独立于 `gwc2027` 车载本体运行、通过标准接口与本体协同以扩展观测、仿真或上层编排能力的可选功能模块。任意插件包必须同时满足以下五条不可违背的红线：

1. **增删零侵入**：直接删除、移动或停用任意插件包，不得对 `gwc2027` 的 `scripts/setup_env.sh`、`colcon build --symlink-install`、全套 `pytest`、`ros2 launch bringup robot.launch.py`、`scripts/panel.py` 或 `src/robot_control/main.py` 产生任何报错或行为变化。
2. **独立启停，本体零托管**：每个插件包自带独立启动入口（如 `./start.sh`、`python3 -m <pkg>` 或独立 `ros2 launch`），与本体在各自终端中先后拉起并经标准通道互通。**严禁**要求 `gwc2027` 在 `bringup/robot.launch.py`、`scripts/panel.py` 或其他本体包内增加插件管理器、插件开关或 `if plugin:` 业务分支。
3. **严格单向依赖**：允许 `插件包 → gwc2027`（按标准 ROS 2 接口、HTTP 接口或只读配置对接），**严禁** `gwc2027 → 插件包`（本体 `package.xml`、`deps.repos`、launch 文件与核心代码绝不引用插件包任何符号、路径、话题或依赖）。
4. **唯一真值与零硬编码**：插件包不得修改 `gwc2027/src/config/robot.yaml`、不得向其中塞入插件专用字段、不得向 `src/config/interfaces/` 追加插件私有消息；插件包自身维护单一配置真值源，全库严禁硬编码 `/home/<user>/...` 绝对路径、固定网卡名或无降级 CUDA 绑定。
5. **工程质量守则对齐**：插件包代码须与本库保持一致的工程规范——统一内部 SI 量纲且变量/函数命名**零单位后缀**（如用 `timeout` 而非 `timeout_s`）、零兼容别名、显式错误处理（禁止静默 `except: pass`）、意图驱动中文注释与最小作用域内聚。

---

## 2. 物理存放与代码形态

### 2.1 目录存放规则

- **默认推荐（最省事）**：放在 `gwc2027` 项目外的独立平级目录与独立 Git 仓库（例如与 `gwc2027/` 同级的 `overhead_gt/`、`gwc_sim/`）。天然对本体 `git status`、`colcon build` 与 `rosdep` 零干扰，无需维护任何额外忽略规则。
- **允许临时放项目根下**：如开发调试图方便将插件包目录放在 `gwc2027/` 根下独立子目录，**必须**同时满足两项底线：
  1. 若目录内包含任意 ROS 2 `package.xml`，必须在该目录根部放置空文件 `COLCON_IGNORE`（在 `gwc2027` 根目录执行 `colcon build --symlink-install` 会递归扫描所有子目录，缺少 `COLCON_IGNORE` 会污染本体构建）；
  2. 不得将插件包源码提交进 `gwc2027` 主仓库。
- **绝对禁区**：**严禁将任何插件包放入 `gwc2027/src/`**（`scripts/setup_env.sh` 固定执行 `rosdep install --from-paths src`，一旦塞入 `src/` 会立刻污染实车宿主机依赖树）。

### 2.2 两种合法代码形态

| 形态 | 适用场景 | 典型代表 | 构建与环境要求 |
|---|---|---|---|
| **独立非 ROS 进程**（Python / C++ / Web） | 顶置视觉观测、监控面板、评测工具、轻量上层编排器 | `overhead_gt` | 无需 `colcon`；通过 `./start.sh` 按需 `source /opt/ros/humble/setup.bash`（若用到 `interfaces` 则叠加 `gwc2027/install/setup.bash`）并内置轻量 `rclpy`/`rclcpp` 桥接 |
| **独立 ROS 2 工作区包** | 物理仿真器（Gazebo / 传感器模拟）、复杂 C++ ROS 2 节点集合 | 仿真插件（ADR-0004） | 自带独立 `src/`、`build/`、`install/` 与构建脚本，在自身工作区内 `colcon build`；运行时先叠加本体环境再叠加插件环境 |

---

## 3. 全系统共享接口与资源避让契约

以下所有参数、端口、话题、QoS 与坐标系均核验自 `gwc2027` 当前源码，插件包接入时须严格遵守。

### 3.1 ROS 2 中间件与宿主机环境契约

- **强制默认 CycloneDDS**：`gwc2027` 全链路（`robot.launch.py`、`scripts/panel.py`、`scripts/record_run.sh`）均默认使用 `rmw_cyclonedds_cpp`。插件包的启动脚本**必须**显式补齐同一默认值（同时保留外部覆盖能力）：
  ```bash
  export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}"
  ```
  未设置该变量时，ROS 2 Humble 默认退回 FastDDS，与本体 CycloneDDS 存在跨实现发现不稳定或大帧丢包风险。
- **继承域隔离变量**：禁止在插件代码或脚本中硬编码 `ROS_DOMAIN_ID` 或 `ROS_LOCALHOST_ONLY`，一律从宿主环境继承，以便双车同机/多机隔离测试。
- **保护宿主机 Python / ROS 2 基础库**：Ubuntu 22.04 + ROS 2 Humble 的 `cv_bridge` 依赖系统 `numpy 1.x`；插件包安装 Python 依赖时**严禁将宿主机全局 `numpy` 升级至 2.x**（如需重型独立 Python 依赖且不直接导入 `rclpy`，应使用独立虚拟环境或零第三方依赖标准库方案）。
- **消息类型优先标准包**：优先使用 `std_msgs`、`geometry_msgs`、`nav_msgs`、`sensor_msgs`、`nav2_msgs`、`std_srvs`。仅在确需消费视觉检测结果时单向引用本体的 `interfaces/msg/DetectionArray`；**严禁**向 `gwc2027/src/config/interfaces/` 添加插件私有消息定义。

### 3.2 端口、网络带宽与 PTP 时钟避让表

宿主机、车载路由器与千兆有线链路为本体和插件包的共享基础设施，以下端口与资源已被占用，新插件**严禁冲突**：

| 资源 / 端口 | 协议 | 当前归属 | 避让与共享要求 |
|---|---|---|---|
| `8080` | HTTP | 保留（原 `panel.py` 端口） | 本体 `scripts/panel.py` 已改为独立桌面窗口（仅进程内 `127.0.0.1` 随机回环，不再占 `8080`），新插件仍统一使用 `8090–8199` |
| `8765–8814` | HTTP | `gwc2027` `scripts/udp_motor_web.py` | 台架调试 / OTA 工具自动探测区间，禁止占用 |
| `8090` | HTTP | `overhead_gt` 外部真值控制台 | 首个已落地插件默认端口，新插件勿冲突 |
| **`8090–8199`** | **HTTP** | **插件包 Web / API 推荐避让段** | **新插件在此区间各自选定唯一默认端口，且必须支持 `--port` 覆盖、端口冲突时显式报错非零退出** |
| `55151 / 55152 / 55153` | UDP | `driver_control` ↔ STM32 v2 底盘 | 实车硬件独占通道，旁路插件严禁绑定或发包 |
| `55155` | UDP | `driver_control` ← STM32 v2 IMU | 实车硬件独占通道，旁路插件严禁绑定 |
| `6604 / 7704` | UDP | `rslidar_sdk` ← RSBP 32 线雷达 | 实车雷达 MSOP/DIFOP 独占端口，禁止绑定 |
| `5006` (UDP) / `5008` (TCP) | UDP/TCP | `src/robot_control` ↔ 外置 AI 端 | `robot_control/config.py` 外置识别默认端口，避免撞口 |
| `319 / 320` + `ptp4l` | IEEE 1588 | `gwc2027` `scripts/run_ptp.sh` | 宿主机仅允许存在**唯一 `ptp4l` Grandmaster**；插件设备作为 Slave 对时（如顶置 FLIR），严禁插件再拉起第二个 `ptp4l` |
| 车载有线千兆网卡 | Ethernet | RSBP + STM32 + 外置相机共享 | 插件若接入高带宽网口设备，须显式控制帧率、像素格式、包大小（非巨帧路由器保持 `1500`）与包间隔，为雷达点云与 50 Hz 控制流留足余量 |

### 3.3 本体标准 ROS 2 话题、Action、Service 与 QoS 真值表

> 关键避坑：ROS 2 DDS 中 `BEST_EFFORT` 发布者**无法**被 `RELIABLE` 订阅者接收（反向则兼容）。下面标出 `RELIABLE` 的关键传感器话题（尤其是 `/imu` 与 `/camera/image_raw`）在替代发布时必须严格匹配，否则下游节点会静默收不到数据。

| 接口名 | 类型 | 推荐 / 要求 QoS | 坐标系 | 本体职责归属与插件使用约定 |
|---|---|---|---|---|
| `/rslidar_points` | `sensor_msgs/msg/PointCloud2` | `RELIABLE + VOLATILE` | `lidar_link` | `rslidar_sdk` 发布；`fast_LIMO`（`sensor_type: 2`）要求完整 `XYZIRT`（含 `ring` 与 `FLOAT64 timestamp`）；Nav2 `VoxelLayer` 消费 |
| `/imu` | `sensor_msgs/msg/Imu` | **`RELIABLE + VOLATILE` (`depth=10`)** | `imu_link` | `stm32_imu_node` 发布；`fast_LIMO` 以 `RELIABLE` 订阅，**仿真发布时严禁使用 `BEST_EFFORT`** |
| `/wheel_odom` | `nav_msgs/msg/Odometry` | `RELIABLE + VOLATILE` (`depth=10`) | `odom → base_link` | `stm32_chassis_node` 发布车体速度，供 `ekf_filter_node` 融合 |
| `/odom` | `nav_msgs/msg/Odometry` | `RELIABLE + VOLATILE` | `odom → base_link` | `ekf_filter_node` 唯一发布；旁路插件建议只读订阅（可用 `BEST_EFFORT` 或 `RELIABLE`） |
| `/localization/cloud` | `sensor_msgs/msg/PointCloud2` | `RELIABLE + VOLATILE` | `odom` | `fast_LIMO` 配准点云输出，可供观测类只读订阅 |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | `RELIABLE + VOLATILE` (`depth=10`) | `base_link` | `stm32_chassis_node` 订阅（含超时急停）；自主导航时由 `velocity_smoother` 唯一发布；**旁路插件严禁发布**，上层控制须与 Nav2 / 键盘遥控互斥 |
| `/actuator_cmd` | `std_msgs/msg/Int32MultiArray` | `RELIABLE + VOLATILE` (`depth=10`) | — | 通用执行器薄通道（每 5 整数一槽 `[type, motor, p1, p2, p3]`，见 ADR-0002） |
| `/chassis/state` | `std_msgs/msg/String` | `RELIABLE + VOLATILE` (`depth=10`) | — | 主板反馈、找零、急停锁存与光电 IO 的轻量 JSON 快照，适合只读监控 |
| `/chassis/home_swerve` `/chassis/emergency_stop` `/chassis/emergency_reset` | `std_srvs/srv/Trigger` | 默认 Service QoS | — | 底盘航向找零、软件急停锁存与显式复位服务 |
| `/camera/image_raw` | `sensor_msgs/msg/Image` | **`RELIABLE + VOLATILE` (`depth=1`)** | `camera_link` | `v4l2_camera_node` 发布 `bgr8`；大帧须 `RELIABLE` 保障 UDP 分片重组，`depth=1` 防积压 |
| `/camera/camera_info` | `sensor_msgs/msg/CameraInfo` | `RELIABLE + VOLATILE` | `camera_link` | 相机内参话题 |
| `/vision/detections` | `interfaces/msg/DetectionArray` | `RELIABLE + VOLATILE` (`depth=5`) | `camera_link` | `yolo_detector_node` 通用目标检测结果 |
| `/vision/debug_image` | `sensor_msgs/msg/Image` | `RELIABLE + VOLATILE` (`depth=1`) | `camera_link` | 按需调试标注图（仅存在订阅者时绘制发布） |
| `/fleet/sync` | `std_msgs/msg/String` | `RELIABLE + VOLATILE` (`depth=20`) | — | 双车协同自由 JSON 通道（见 ADR-0002 / ADR-0006），插件若监听应按自身事件类型过滤并容忍未知字段 |
| `/navigate_to_pose` / `/spin` | `nav2_msgs/action/{NavigateToPose,Spin}` | Action 默认 | `map` / `base_link` | Nav2 导航与原地旋转 Action Server |

### 3.4 REP-105 TF 树单一所有权红线

`gwc2027` 严格遵守每条 TF 边仅有一个权威发布者：

```text
map ──(map_to_odom_broadcaster)──> odom ──(ekf_filter_node)──> base_link
                                                                 ├─(robot_state_publisher)─> lidar_link
                                                                 └─(robot_state_publisher)─> imu_link
```

- **旁路观测类插件**：**严禁**向 `/tf` 或 `/tf_static` 发布 `map`、`odom`、`base_link`、`lidar_link`、`imu_link` 中的任何一条边。若需要对外输出位姿（如外部真值），必须使用独立非冲突坐标系名（如 `gt_map`）并通过独立 `PoseStamped` / `Odometry` 话题发布，避免破坏 Nav2 与 EKF 的 TF 树。
- **仿真替代类插件**：仅在显式关闭本体对应发布者（如 `localization:=false` 关闭 `map_to_odom_broadcaster` 与 `ekf_filter_node`）后，方可接管对应 TF 边，并须保持完全相同的 REP-105 拓扑方向与右手坐标系（`+X` 朝车头、`+Y` 朝左、`+Z` 向上、`z = 0` 贴地面）。

### 3.5 本体静态真值的单向只读定位

当插件包需要与本体保持 `field`、话题名、车身尺寸或传感器外参同步时，按以下顺序单向只读定位 `gwc2027/src/config/`（**严禁写死 `/home/<user>/gwc2027`**）：

1. 优先读取插件显式命令行参数（如 `--gwc-config-dir` / `--gwc-root`）；
2. 其次读取本体已约定的环境变量 `GWC_CONFIG_DIR`；
3. 若插件未要求强绑定本体配置文件（如独立视觉观测工具），允许在自身独立配置中维护所需参数，在本体目录缺失时仍可单独启动与自测。

插件包读取 `robot.yaml`、`fields/<field>.yaml`、`description/robot.urdf.xacro` 必须严格**只读**，严禁反向改写本体文件。

### 3.6 录包友好、优雅退场与观测友好约定

- **MCAP 录包友好**：`scripts/record_run.sh` 默认执行 `ros2 bag record -s mcap -a` 全量录制当前 DDS 域话题。因此：
  - 插件包的轻量级状态/真值/事件话题（如 `/ground_truth/pose`）可直接常驻发布，本体录包会自动同步归档便于离线复盘；
  - 插件包的**大带宽调试图像或高密点云话题**（如 `/<plugin>/debug_image`）**必须**先检查 `publisher.get_subscription_count() > 0` 再编码发布，避免在无人观看或全量录包时打爆 CPU 与磁盘；
  - 话题命名应带清晰前缀（如 `/ground_truth/*`、`/sim/*`、`/plugins/<name>/*`），禁止污染根命名空间。
- **信号安全与优雅退场**：必须正确捕获 `SIGINT` 与 `SIGTERM`，释放相机/串口/套接字端口、关闭 ROS 上下文、确保退出码为 `0` 且不遗留后台孤儿线程或子进程；若插件具备运动控制能力，退场或异常前**必须**取消活跃 Nav2 Action 并向 `/cmd_vel` 下发零速急停。
- **离线自测与 AI Agent 友好**：推荐提供不依赖实车硬件的演示/自测模式（如 `--demo`）；凡自带 Web 控制台的插件，建议复刻 `overhead_gt` 的同源接口实践——暴露轻量只读 JSON 接口（如 `GET /api/status`），让现场人员与调试中的 AI Agent 均可免重录包快速读取运行态。

---

## 4. 三类典型场景实战接入契约

### 4.1 旁路观测与外置评测类（标杆样本：`overhead_gt`）

`overhead_gt`（顶置 FLIR 视觉外部真值系统）是本项目首个完整落地的插件包样本。开发同类观测、监控、标定或离线分析插件时，直接复用其经实测验证的架构模式：

- **可复用标杆实践**：
  1. **物理彻底独立**：位于 `gwc2027` 外的独立目录与独立 Git 仓库，自带 `./start.sh`、`config/overhead.yaml`、`docs/ARCHITECTURE.md`、`GLOSSARY.md` 与 `tests/`；
  2. **零 TF 与零控制侵入**：仅只读订阅 `/odom`，在独立参考系 `gt_map` 下发布 `/ground_truth/pose`；不发 `/cmd_vel`，不碰 REP-105 TF 树；
  3. **按需发布重型图像**：`debug_has_subscribers()` 门控 `/overhead/debug_image`，无订阅者时零拷贝、零编码开销；
  4. **独立端口 + Web/Agent 同源接口**：默认监听 `:8090` 并支持 `--port` 覆盖与绑定失败显式报错，同时提供 `/api/status`、`/api/trajectory`、`/api/frame.jpg` 与 `--demo` 离线模式；
  5. **共享网络与 PTP 礼让**：不自启 `ptp4l`，仅让相机同步宿主机唯一 Grandmaster；以 `BayerRG8 + 25 Hz + packet_size=1500` 严控千兆带宽，为雷达和 STM32 留足裕量；
  6. **无 ROS 降级与信号退场**：当宿主机未 `source` ROS 环境或传 `--no-ros` 时，系统仍可作为纯视觉工具独立工作；捕获 `SIGINT`/`SIGTERM` 在独立线程安全停止 HTTP 服务并回收 ROS 节点。
- **当前已知待对齐项（写新插件时须一步到位补齐）**：
  - 截至本准则编写时，`overhead_gt/start.sh` 仅 `source /opt/ros/humble/setup.bash`，尚未显式设置 `export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}"`。新插件的 `start.sh` 必须默认补上该行，避免独立终端启动时与 `gwc2027` 的 CycloneDDS 失配。

### 4.2 硬件替代 / 仿真插件（规划中，承接 ADR-0004）

`gwc2027/src/bringup/launch/robot.launch.py` 已原生提供逐模块开关（`ptp`、`imu`、`chassis`、`lidar`、`localization`、`navigation`、`vision`、`rviz`），仿真插件可直接按需关闭对应实车节点，无需修改本体 launch 文件。根据测试目标支持以下**两档接入模式**：

#### 档位 A：轻量运动学 / 里程计级仿真（推荐优先，快测 Nav2 与上层逻辑）

- **本体启动方式**（关闭硬件驱动与 LIO/EKF 定位，保留 `robot_state_publisher` 与 Nav2）：
  ```bash
  ros2 launch bringup robot.launch.py \
    mode:=nav field:=cd1 ptp:=false imu:=false chassis:=false lidar:=false localization:=false
  ```
- **仿真插件须提供的标准接口**：
  - 订阅 `/cmd_vel`（全向速度积分模拟双舵轮运动学）与可选 `/actuator_cmd`；
  - 发布 `/odom`（`odom → base_link`）及 REP-105 TF 链 `map → odom`（起点读取自 `fields/<field>.yaml` 的 `start_pose`）与 `odom → base_link`；
  - 发布障碍物点云至 `/rslidar_points`（`lidar_link` 系，供 Nav2 `VoxelLayer` 实时避障；此档不运行 `fast_LIMO`，普通 `XYZ` 点云即可）；
  - 可选发布 `/chassis/state` JSON 并提供 `/chassis/{home_swerve,emergency_stop,emergency_reset}` 模拟服务。

#### 档位 B：全栈传感器级仿真（验证 `FAST-LIMO` + 轮速 EKF + 视觉全栈）

- **本体启动方式**（仅关闭硬件驱动，保留定位、导航与按需视觉）：
  ```bash
  ros2 launch bringup robot.launch.py \
    mode:=nav field:=cd1 ptp:=false imu:=false chassis:=false lidar:=false
  # 如同步验证 YOLO 检测，另开视觉且关闭实体相机，由仿真插件喂图：
  ros2 launch vision vision.launch.py camera:=false
  ```
- **仿真插件须严格满足的三项底层契约**：
  1. `/rslidar_points` 必须包含 `x, y, z, intensity, ring, timestamp`（其中 `timestamp` 为 `FLOAT64`），严格匹配 [fast_limo_nav.yaml](../src/localization/config/fast_limo_nav.yaml) 中的 `sensor_type: 2` 与 `ts_first_point: true`；
  2. `/imu` 必须以 **`RELIABLE + VOLATILE`** 发布（`imu_link` 系），并保持与 `/rslidar_points` 同源单调递增时间戳；
  3. `/wheel_odom` 必须提供有效非零协方差与车体系速度 `(vx, vy, vyaw)`，供 `ekf_filter_node` 融合；若接入视觉喂图，`/camera/image_raw` 须以 **`RELIABLE + VOLATILE (depth=1)`** 发布 `bgr8`。

#### 仿真插件的两处实测踩坑规避（务必提前处理）

1. **时钟契约（`use_sim_time` 现状）**：当前 `gwc2027` 的 [nav2_params.yaml](../src/navigation/config/nav2_params.yaml) 与 [navigation.launch.py](../src/navigation/launch/navigation.launch.py) 均固定 `use_sim_time: False`。
   - **默认零侵入方案**：仿真插件以 **1x 实时墙钟**（宿主机当前时间）为所有消息与 TF 打戳，即可在零修改本体代码的情况下直接联调全栈。
   - **非实时仿真演进红线**：若未来确需 Gazebo 等重型仿真以 RTF < 1.0 运行并发布 `/clock`，须先立专项 ADR 评估在本体中透传标准 ROS 2 `use_sim_time` 参数，**严禁**在 `bringup` 或业务节点中编写 `if sim:` 分支逻辑。
2. **底盘就绪门控节点名校验**：[wait_ready.py](../src/bringup/bringup/wait_ready.py) 与 [ros_bridge.py](../src/robot_control/ros_bridge.py) 当前会精确检查 `/cmd_vel` 的订阅者中是否包含节点名 `stm32_chassis_node`。仿真插件可二选一处理：
   - **无缝兼容方案**：仿真底盘节点直接以 `stm32_chassis_node` 为 ROS 节点名，可直接通过原生 `wait_ready` 与总控发车前检查；
   - **显式跳过方案**：使用自定义节点名时，在仿真联调命令中明确使用 `ros2 run bringup wait_ready --no-chassis`（总控侧对应 `require_chassis=False`）。

### 4.3 上层任务编排 / 控制类（潜在方向参考，如图形化主逻辑程序）

> [!NOTE]
> “图形化主逻辑程序”等上层编排类插件目前尚未立项或确定具体实现方案。本节仅沉淀其未来接入 `gwc2027` 时必须遵守的架构边界，不预设界面形态或具体框架。

若未来开发用于编排、调试或执行比赛流程的上层插件包，须归入以下两种合规模式之一，且**严禁让 `gwc2027` 本体产生任何反向依赖**：

- **模式 1：直接执行型**
  - 插件自带运行引擎直接控制机器人；底层默认对接第 3.3 节标准 ROS 2 接口（`/navigate_to_pose`、`/spin`、`/cmd_vel`、`/actuator_cmd`、`/vision/detections`、`/camera/image_raw`、`/fleet/sync`、`/chassis/*`、`TF`）。
  - 为避免重复维护 5 轴伸缩臂线协议与闭环微移逻辑，**允许插件以单向只读方式**引入 `gwc2027/src/robot_control` 中的动作原语（`RosBridge`、`DriveControl`、`MotorControl`、`VisionClient`、`CommControl`）与 `fields/<field>.py` 业务点位（路径经环境变量或 CLI 参数注入，禁硬编码），但严禁要求 `src/robot_control` 反向导入插件代码。
- **模式 2：流程导出型**
  - 插件仅在编排期工作，将可视化流程导出为独立可执行的 Python 流程脚本或标准流程文件；导出完成后即使彻底卸载该插件包，产物仍可在 `gwc2027` 环境下独立运行。
- **此类插件的强制安全红线**：
  1. **运行时严格互斥**：与手写 `python3 src/robot_control/main.py`、键盘遥控 `teleop_twist_keyboard` **二选一运行**，严禁双总控并发争抢 `/cmd_vel` 与 `/actuator_cmd`；
  2. **短距微移前置互锁**：任何直发 `/cmd_vel` 的动作前，必须先取消活跃的 Nav2 `/navigate_to_pose` 或 `/spin` 任务，并尊重 `robot.yaml` 中的 `chassis_cmd_timeout` 与底盘急停锁存状态；
  3. **异常与停机必刹车**：用户点击停止、收到 `SIGINT`/`SIGTERM` 或流程报错退出时，必须立即取消活跃导航并下发零速 `Twist(0, 0, 0)`。

---

## 5. 标准目录骨架与最小启动脚本模板

### 5.1 形态 A：独立非 ROS 进程（Python + 可选 Web + 可选 ROS 2 桥）

```text
<plugin_name>/                     # 默认放于 gwc2027 外部平级目录，独立 Git 仓库
├── config/
│   └── <plugin_name>.yaml         # 插件唯一配置真值源（统一内部 SI 量纲，无单位后缀）
├── docs/
│   ├── ARCHITECTURE.md            # 模块边界、坐标系、端口与数据流图
│   └── adr/                       # 仅记录不可逆权衡决策
├── <plugin_name>/
│   ├── __init__.py
│   ├── __main__.py                # 统一 CLI 入口（支持 --config / --port / --no-ros / --demo）
│   ├── config.py                  # 配置加载校验与原子落盘
│   └── runtime.py                 # 核心运行时与可选独立 Context 的 rclpy 桥接
├── tests/                         # 离线单元测试（不依赖实车硬件即可运行）
├── GLOSSARY.md                    # 如有新领域术语再按需建立
├── .gitignore
└── start.sh                       # 独立启动入口（0755）
```

最小合规 `start.sh` 模板：

```bash
#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

# 1. 与 gwc2027 统一默认 CycloneDDS，同时允许外部环境变量覆盖
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}"

# 2. 按需加载 ROS 2 基础环境（若需消费 interfaces 自定义消息，再通过 GWC_ROOT 叠加）
if [[ -f /opt/ros/humble/setup.bash ]]; then
  set +u
  source /opt/ros/humble/setup.bash
  if [[ -n "${GWC_ROOT:-}" && -f "${GWC_ROOT}/install/setup.bash" ]]; then
    source "${GWC_ROOT}/install/setup.bash"
  fi
  set -u
fi

cd "${ROOT_DIR}"
exec python3 -m <plugin_name> "$@"
```

### 5.2 形态 B：独立 ROS 2 工作区包（如仿真插件）

```text
<plugin_ws>/                       # 独立工作区与独立 Git 仓库（严禁放进 gwc2027/src/）
├── src/
│   └── <plugin_pkg>/              # 标准 ament_cmake 或 ament_python 包
├── scripts/
│   └── build.sh                   # 在本工作区内独立执行 colcon build
├── start.sh                       # 设 RMW_IMPLEMENTATION、叠加环境并 exec ros2 launch ...
└── README.md                      # 写清与 gwc2027 的启动顺序及需关闭的本体参数
```

独立 ROS 2 工作区 `start.sh` 关键片段：

```bash
#!/usr/bin/env bash
set -euo pipefail

WS_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}"

set +u
source /opt/ros/humble/setup.bash
if [[ -n "${GWC_ROOT:-}" && -f "${GWC_ROOT}/install/setup.bash" ]]; then
  source "${GWC_ROOT}/install/setup.bash"
fi
source "${WS_DIR}/install/setup.bash"
set -u

exec ros2 launch <plugin_pkg> <plugin>.launch.py "$@"
```

---

## 6. 开发前自检与交付验收 Checklist

无论人工开发还是由 AI Agent 承接新插件包，均按以下门禁逐项核验通过后方可声明完成：

### 阶段 A：立项与设计前自检
- [ ] 插件包源码位于 `gwc2027/src/` 之外（默认独立外置目录/仓库；若临时置根下且含 ROS 包已放 `COLCON_IGNORE` 且不入主库）。
- [ ] 已核对第 3.2 节端口与网络表，未占用本体及既有插件端口，规划的 Web/HTTP 默认端口落在 `8090–8199` 且支持 `--port`。
- [ ] 已核对第 3.3 / 3.4 节话题、QoS 与 REP-105 TF 归属，明确哪些通道为只读、哪些为互斥替代，无静默冲突。
- [ ] 确认未要求修改 `gwc2027` 的 `robot.yaml`、`interfaces`、`robot.launch.py` 或 `panel.py`。

### 阶段 B：实现与质量自检
- [ ] `start.sh` 已默认导出 `RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}"` 且未硬编码 `ROS_DOMAIN_ID`。
- [ ] 全库无 `/home/<user>/...` 绝对路径硬编码、无固定网卡名硬编码、无无降级 CUDA 绑定；未升级宿主机 `numpy` 至 2.x。
- [ ] 命名遵循内部统一 SI 量纲且零单位后缀，关键边界错误显式暴露，无静默吞错。
- [ ] 重型调试图像/点云话题已做 `get_subscription_count() > 0` 按需发布门控，不影响 `record_run.sh` 全量录包。
- [ ] 端口冲突、缺配置、缺硬件时报错清晰可定位；支持离线 `--demo` 或独立单元测试验证。

### 阶段 C：交付与“删插件零回归”硬验收
- [ ] **独立启停与优雅退场**：单独启动与 `Ctrl+C` / `SIGTERM` 退出返回码为 `0`，无残留孤儿进程或未释放端口/设备；控制类插件退场确认下发零速并取消导航。
- [ ] **与本体协同实测**：与 `gwc2027` 同机启动后，用 `ros2 topic list -t`、`ros2 topic info -v <topic>` 验证 DDS 发现与 QoS 匹配正常，用 `ros2 run tf2_tools view_frames`（或 `tf2_echo`）确认 REP-105 TF 树无多发布者抖动。
- [ ] **核心红线回归（删插件验证）**：停用或移走该插件包目录后，在 `gwc2027` 内验证 `colcon list` 仍仅含本体包、`git status` 洁净、`pytest` 全绿且 `robot.launch.py` 正常启动无任何报错。
