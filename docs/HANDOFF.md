# 交接与变更留痕日志（HANDOFF）

> 遵循 `engineering-standards` 0.3 要求：每次经过验证的关键变更在尾部按时间戳追加结构化记录，完整包含四要素：**【改动原因与背景】、【深层机理】、【防范的故障类型】、【影响范围与验证结论】**。

---

## 2026-12-06 — 完成 gwc2027 重构总体规划、架构契约与项目规则落盘

1. **【改动原因与背景】**
   旧购物车项目（`/home/cst/文档/购物车.zip`）存在 4 大核心痛点：34 个包混杂且残留 2025 MoveIt2/多雷达/多套冗余定位算法；启动需开 4~5 个终端手输命令与 `sudo ptp4l`；全新编译耗时 1 小时以上且因硬编码路径、网卡名与显卡环境导致跨机频频报错；实车无点云时缺少运行留证无法排查而被迫重装系统。现确立在 `/home/cst/gwc2027` 从零手动重构 2026/2027 同构双车伸缩臂购物车项目，并同步系统学习导航知识。

2. **【深层机理】**
   通过三轮设计对齐，将系统职责按正交边界拆分为 `src/` 下的 2 个普通目录（`src/config/` 统一收口静态配置、外参与 `interfaces` 消息子包；`src/robot_control/` 保持空壳普通 Python 目录直接启动，不强行包成 `ament_python`/`launch.py`）、5 个精简 ROS2 运行包（`driver_control`、`localization`、`navigation`、`vision`、`bringup`）及第三方源码隔离区（`src/third_party/`，由 `deps.repos` 锁版本）。对本车舵机与双车协同坚持“薄通道”原则，不写死编号或业务字段；仿真定为独立外部插件包，对本体零侵入；`src/config/robot.yaml` 为唯一运行配置且直接纳入 Git 跟踪。

3. **【防范的故障类型】**
   - 防范跨对话忘掉“用户手动构建 + 边学导航”边界或擅自引入 MoveIt2/冗余包；
   - 防范 `.gitignore` 过滤配置文件或维护双份模板导致调车改动丢失与配置漂移；
   - 防范硬编码路径/网卡/显卡导致跨机编译和启动失败；
   - 防范过度封装舵机与双车协议导致比赛期增删硬件/协同逻辑被迫反复重编译。

4. **【影响范围与验证结论】**
   - 新增规范与设计文档：`AGENTS.md`、`GLOSSARY.md`、`docs/ARCHITECTURE.md`、`docs/重构指南.md`、`docs/HANDOFF.md`、`docs/adr/0001~0004`。
   - 验证结论：全部文档已按审批定版写入 `/home/cst/gwc2027`，暂未提前生成业务源码包（严格留待用户切换工作区至 `/home/cst/gwc2027` 后开启步 0 手动构建）。

---

## 2026-12-06 — 完成步 0：工作区骨架、幂等环境脚本与 MCAP 运行录包验收

1. **【改动原因与背景】**
   进入正式重构首步（步 0），需要建立干净正交的 `gwc2027` 工作区骨架，解决旧项目 34 包平铺、无依赖锁、手工敲 apt/cmake 编译且缺少现场运行留证的痛点。

2. **【深层机理】**
   - 利用 `colcon` 仅识别含 `package.xml` 目录的递归发现机制，保持 `src/config/` 与 `src/robot_control/` 为普通文件夹，同时让 `src/config/interfaces/` 与 5 个运行包作为标准 ROS 2 包参与构建；
   - 以 `deps.repos` + `vcs import --skip-existing` 隔离外部源码至被 `.gitignore` 忽略的 `src/third_party/`，以 `scripts/setup_env.sh` 幂等补齐 `vcstool`、`mcap`、`CycloneDDS` 与 `rosdep` 依赖，并基于 `/sys/class/net/*/device` 与 CPU/内存自动探测本机硬件能力；
   - 以 `scripts/record_run.sh` 强制使用 MCAP 存储格式（缺失时显式拦截不回退 `sqlite3`），在 `recordings/<timestamp>[_<tag>]/` 下同步归档 `bag/`、`logs/`、`snapshot/`，并通过循环 `wait` + 收尾阶段屏蔽误触 `SIGINT` 确保 MCAP 尾部索引与 `ros2 bag info` 完整落盘。

3. **【防范的故障类型】**
   - 防范配置文件未入 Git 或被 `.gitignore` 误过滤导致调参丢失；
   - 防范重复执行环境脚本触发非幂等覆盖或断网/无 sudo 失败；
   - 防范 `sqlite3` 录包在高速点云下掉帧或 `Ctrl+C` 中断导致 MCAP 索引损坏；
   - 防范实车排错缺乏对应时刻 `robot.yaml` / Git diff / 环境快照而陷入盲猜。

4. **【影响范围与验证结论】**
   - 新增与调整文件：`deps.repos`、`src/config/robot.yaml`、`src/config/fields/`、`src/config/description/`、`src/robot_control/`、6 个自研空包（`interfaces`、`driver_control`、`localization`、`navigation`、`vision`、`bringup`）、`scripts/setup_env.sh`、`scripts/record_run.sh`。
   - 验证结论：`scripts/setup_env.sh` 连续运行两次幂等通过（探测 32 核 / 15 GiB → 建议 `--parallel-workers 7`、有线 `enp8s0`、无线 `wlp14s0`、RTX 5060）；`colcon build --symlink-install` 6 包全绿（1.00s）；`ros2 pkg list` 精确发现 6 个自研包；`scripts/record_run.sh smoke /smoke_test` 实测生成 `bag/rosbag/rosbag_0.mcap`（`Storage id: mcap`，8.34s 共 85 条消息）、`logs/` 与 `snapshot/`；`git status` 确认 `src/config/robot.yaml` 受跟踪且构建与录包产物被忽略。

---

## 2026-12-06 — 完成步 1：车身模型、静态 TF 外参唯一真值源与顶层启动入口

1. **【改动原因与背景】**
   旧项目借用 RoboMaster 哨兵模型（`sentry_robot_16.xacro`），将速腾 RSBP 错标为 `livox_frame` 与 `VLP16_scan.stl`、在 11 个 launch 中散落 `static_transform_publisher`、启动两套重复 `robot_state_publisher`，且将 `base_link` 与 IMU 原点混为一谈导致外参失真。步 1 需要建立干净、单一真值源的车身模型与静态 TF 树。

2. **【深层机理】**
   - 确立 REP-103 / REP-105 基准：`base_link` 原点置于底盘几何中心地面投影（`z = 0` 即地面），`+X` 朝车头、`+Y` 朝左、`+Z` 向上；所有外观几何挂载在 `base_link` 下避免污染 TF 树，全库仅在 `src/config/description/robot.urdf.xacro` 声明 `base_link → lidar_link` 与 `base_link → imu_link` 两处静态外参，由唯一 `robot_state_publisher` 统一向 `/tf_static` 与 `/robot_description` 发布；
   - 在唯一顶层入口 `src/bringup/launch/robot.launch.py` 中通过向上探测含 `src/config/robot.yaml` 的仓库根（支持 `GWC_CONFIG_DIR` 覆盖）实现零硬编码路径，并以 `ParameterValue(Command(...), value_type=str)` 避免 ROS 2 Humble 将 URDF XML 误解析为 YAML；
   - 在 `src/config/description/robot.rviz` 中将 `/robot_description` 订阅耐久策略设为 `Transient Local`，保证后启动 RViz 稳定渲染车身模型。

3. **【防范的故障类型】**
   - 防范外参在 URDF、YAML、launch 间多头维护导致静态 TF 与算法配置漂移；
   - 防范重复发布同一 TF 引发位姿鬼畜闪跳与 `livox_frame` 遗留命名错配；
   - 防范依赖外部 `.stl` 网格包或硬编码 `/home/<user>` 路径导致跨机启动失败；
   - 防范 `Volatile` QoS 订阅 `/robot_description` 引发 RViz 模型空白。

4. **【影响范围与验证结论】**
   - 新增与调整文件：`src/config/description/robot.urdf.xacro`、`src/config/description/robot.rviz`、`src/bringup/launch/robot.launch.py`、`src/bringup/package.xml`、`src/bringup/setup.py`，并同步更新 `docs/ARCHITECTURE.md`、`docs/重构指南.md`（命名统一为 `robot.urdf.xacro` / `robot.rviz`）。
   - 验证结论：`xacro` 展开零报错；`scripts/setup_env.sh` 依赖检查全绿；`colcon build --symlink-install` 6 包全绿（0.90s）；`ros2 launch bringup robot.launch.py rviz:=true` 正常加载 `base_link`、`imu_link`、`lidar_link` 并启动 RViz2；`view_frames` 输出 TF 树仅含 `base_link → lidar_link` 与 `base_link → imu_link`；`tf2_echo base_link lidar_link` 实测 `[0.000, 0.000, 0.515]` 与真值一致。

---

## 2026-12-06 — 完成步 2：PTP 最小权限托管与 STM32 UDP IMU 驱动验收

1. **【改动原因与背景】**
   旧项目需手工输入密码运行硬编码网卡的 `sudo ptp4l -i enp8s0`，且 `stm32imu.py` 在 PTP 失锁时静默回退到宿主机接收时间并以默认 `RELIABLE` QoS 发布 `/imu/data`，实车一旦 PTP 异常会隐蔽诱发 LIO 发散。步 2 需要建立单一配置驱动、严格时间源门禁与无孤儿进程的 PTP/IMU 通道。

2. **【深层机理】**
   - 将 STM32 `IMU5` UDP 分组包与 Epson M-G354 32-bit 载荷解码抽离为纯 Python 模块 `imu_protocol.py`（边界内统一换算为 REP-103 弧度/秒、米/秒² 与整数纳秒纪元时间）；强制 `timestamp_source=ptp` 下遇到 `ptp_status=0` 抛出 `PtpNotLockedError` 丢帧报错，仅允许显式切换 `host_receive` 进行无 PTP 桌面测试；节点采用 `qos_profile_sensor_data`（`BEST_EFFORT` + `VOLATILE`）发布 `/imu`；
   - 以 Linux file capabilities（`setcap cap_net_bind_service,cap_net_raw,cap_net_admin,cap_sys_time+ep /usr/sbin/ptp4l`）替代 `sudoers` 提权运行 `ptp4l`，并将 `--uds_address` 指向用户可写目录，使 `ptp4l` 以普通用户进程运行、可随 `ros2 launch` 干净关停且无 `port 0` 权限失败；
   - 同步适配 ROS 2 Humble 的 `~/.ros/log/` 目录布局（按启动时间戳锚点归档活跃节点日志与最新 launch 子目录），并将全库 6 个包的维护者元数据统一去个人化为 `gwc2027`。

3. **【防范的故障类型】**
   - 防范 PTP 失锁时静默混入宿主机接收时间导致 IMU/雷达时间轴错位与 LIO 发散；
   - 防范 `sudo ptp4l` 成为 root 子进程导致普通用户 `ros2 launch` 关停时因 `EPERM` 遗留孤儿进程；
   - 防范高频 IMU 使用 `RELIABLE` QoS 引发重传阻塞及跨机无 `git`/硬编码网卡名报错。

4. **【影响范围与验证结论】**
   - 新增与修改文件：`src/config/robot.yaml`、`src/driver_control/driver_control/{config_loader,imu_protocol,imu_node}.py`、`src/driver_control/test/test_imu_protocol.py`、`src/driver_control/{package.xml,setup.py}`、`src/bringup/{package.xml,launch/robot.launch.py}`、`scripts/{setup_env.sh,run_ptp.sh,record_run.sh}`、其余 4 包 `package.xml` / `setup.py` 维护者元数据。
   - 验证结论：`scripts/setup_env.sh` 连续两次幂等通过并赋予 `ptp4l` 最小 capabilities；`scripts/run_ptp.sh` 自动探测 `enp8s0` 以普通用户拉起 `ptp4l`（`port 0/1` 初始化正常）且 1 秒超时干净退出无残留；`colcon build --symlink-install` 6 包全绿（0.88s）；`pytest` 4/4 通过；实测 `/imu` QoS 为 `BEST_EFFORT`/`VOLATILE`，未锁帧 `seq=0` 被拦截报 ERROR，500 帧锁定帧 0 丢帧并由 `record_run.sh` 完整写入 MCAP（500 条）。

---

## 2026-12-06 — 完成步 3：STM32 底盘与通用执行器合帧 UDP 驱动及回环验收

1. **【改动原因与背景】**
   旧底盘桥接 `udp1.py` 内嵌 180 余行多语法字符串解析、19 个命令别名与 `cmd==1 -> motor=2` 静默改写兼容壳，硬编码默认 IP/端口，且缺少对 `NaN`/越界字段的边界校验与 UDP 发送报错节流；旧 `MotorControl.py` 则将舵机编号与业务动作写死；同时经核查 `fake_vel_transform` 为哨兵自旋云台专用、STM32 协议完全单向无编码器回传。步 3 需落地极简、无别名、符合 ADR-0002 薄通道与超时急停安全门控的底盘/执行器驱动，并与顶层启动入口集成。

2. **【深层机理】**
   - 按 STM32 106 字节定长 UDP 协议将底盘速度 `(vx, vy, wz)` 与 10 槽执行器动作表合帧发送，抽离零 ROS 依赖的纯编解码模块 `chassis_protocol.py`（帧头/载荷/CRC16-Modbus 为小端，单槽 `>BBhhh` 为大端；对外统一 REP-103 量纲，仅在打包/解包边界完成毫米/秒与毫弧度/秒换算）；
   - 通用执行器通道直接采用 `std_msgs/Int32MultiArray`（每 5 整数 `[type_id, motor, p1, p2, p3]` 映射 1 槽，零自定义 `.msg` 编译开销），保留 30 帧连续重发防线（`action_id=12`）对抗无 ACK 的 UDP 丢包并在倒计时结束后自动清零为 `action_id=0`；
   - 断联急停超时直接复用 `robot.yaml` 顶层唯一真值 `chassis_cmd_timeout`，采用 `elapsed >= timeout` 失效安全语义（消除 IEEE-754 浮点舍入在边界处的非确定性），对 `NaN`/溢出速度与越界槽位显式报错拒收且不刷新活跃时间戳，并在 `SIGINT`/`ExternalShutdownException` 退出前补发零速空闲保护帧；
   - 经评估舍弃 `fake_vel_transform` 与无协议依据的 `/wheel_odom`，手动键盘遥控直接复用系统 `teleop_twist_keyboard`（写入 `driver_control/package.xml` 供 `rosdep` 跨机自动安装）。

3. **【防范的故障类型】**
   - 防范上层导航或遥控崩溃断联后底盘持续沿最后速度失控冲撞（0.3 秒硬超时急停 + 节点退出零速保护帧）；
   - 防范非法 `NaN`/超量程速度或越界舵机参数被静默截断后触发错误机构动作；
   - 防范无 ACK 的 UDP 单帧丢失导致执行器漏执行（30 帧重发后自动恢复空闲帧）与断网时 100 Hz 刷屏日志；
   - 防范字符串别名与硬编码舵机映射导致赛期增删硬件被迫修改底层驱动。

4. **【影响范围与验证结论】**
   - 新增与修改文件：`src/config/robot.yaml`、`src/driver_control/driver_control/{chassis_protocol,chassis_node}.py`、`src/driver_control/test/test_chassis_protocol.py`、`src/driver_control/{setup.py,package.xml}`、`src/bringup/launch/robot.launch.py`、`docs/{ARCHITECTURE.md,重构指南.md,HANDOFF.md}`。
   - 验证结论：`colcon build --symlink-install` 6 包全绿；`python3 -m pytest` 8/8 通过（`test_chassis_protocol.py` + `test_imu_protocol.py`），新增文件零 `flake8` 告警；本地 UDP 回环实测 100.0 Hz、0 解码错误，真实 `teleop_twist_keyboard`（PTY）验证前进 `i` / 转向 `j` / 横移 `Shift+L` / 手停 `k` 正常、松键 `0.302s` 自动急停归零；独立脚本经 `/actuator_cmd` 下发 2 槽准确重发 30 帧（`action_id=12`）后自动清零（`action_id=0`）；`motor=256` 与 `NaN` 速度均被 `[指令拒收]` 拦截；进程组 `SIGINT` 返回码 0 且尾帧补发零速保护帧；`ros2 launch bringup robot.launch.py` 正常拉起 `robot_state_publisher`、`stm32_imu_node`、`stm32_chassis_node` 且退出零残留进程。
   - 留待实车补测：确认 2026/2027 STM32 固件最终 `0x4355` 协议字段、IP/端口及是否新增编码器回传；实车评估 `teleop_twist_keyboard` 长按首击约 0.5 秒系统重复间隔是否影响现场操控手感。

---

## 2026-12-06 — 完成步 4：RSBP 雷达驱动隔离接入、XYZIRT 编译注入与离线回环/录包验收

1. **【改动原因与背景】**
   旧项目将 `rslidar_sdk` 直接拷入主库并手工修改其 `CMakeLists.txt`（改为 `XYZIRT` 与 `ENABLE_STAMP_WITH_LOCAL=ON`），在 `configBP.yaml` 中将 `ros_frame_id` 错标为 `livox_frame` 且独立终端启动，同时缺乏统一 CycloneDDS 配置。步 4 需要以零上游源码修改方式接入速腾 RSBP 32 线，并将雷达参数与自身近距点剔除收口至唯一真值 `src/config/robot.yaml`。

2. **【深层机理】**
   - 在 `deps.repos` 锁定 `rslidar_msg`（`v1.5.9`）与 `rslidar_sdk`（`v1.5.18`），并在 `scripts/setup_env.sh` 为 `vcs import` 补齐 `--recursive` 与幂等子模块初始化，将完整外部源码隔离在被 `.gitignore` 忽略的 `src/third_party/`；
   - 利用 `colcon` 默认读取根目录 `colcon.meta` 的机制，向 `rslidar_sdk` 声明式注入 `-DCMAKE_CXX_FLAGS=-UPOINT_TYPE_XYZI -DPOINT_TYPE_XYZIRT`（`<FLAGS>` 位于 `<DEFINES>` 之后，干净覆写上游默认 `XYZI`，保留步 5 `fast_LIMO` 运动去畸变必需的 `ring` 与 `FLOAT64 timestamp`）及 `-DENABLE_STAMP_WITH_LOCAL=ON`（抵消 RSBP v3 YMD 时间戳在 CST UTC+8 下被 `mktime` 偏移 -8 小时的问题）；
   - 由 `src/bringup/launch/robot.launch.py` 从 `src/config/robot.yaml` 的 `lidar` 段动态渲染运行期 YAML 至 `~/.ros/gwc2027_rslidar_runtime.yaml` 并传给 `rslidar_sdk_node`（不覆盖节点 `name` 以免进程内 `param_handle` 与 `rslidar_points_destination_0` 重名告警）；步 4 直接使用驱动层 `min_distance: 0.35` 剔除近距自身点以保持零拷贝与逐点时间戳完整，复杂 `cropBox + voxelGrid` 交由步 5 主 LIO 内置滤波完成；
   - 在 `robot.launch.py` 与 `scripts/record_run.sh` 默认启用 `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`（不死绑有线网卡，避免离线或 Wi-Fi 协同受阻），并在 `robot.rviz` 以 `BEST_EFFORT` QoS 订阅 `/rslidar_points`（与驱动 `RELIABLE` 发布者兼容且防界面反压）。

3. **【防范的故障类型】**
   - 防范修改 `src/third_party/` 源码导致跨机 `vcs import` 丢失 `XYZIRT` 进而引发步 5 LIO 无法去畸变或时间戳偏差 8 小时；
   - 防范缺少 `--recursive` 导致 `rslidar_sdk/src/rs_driver` 子模块空目录编译失败；
   - 防范在 `launch` 中强行重命名 `rslidar_sdk_node` 引发单进程双节点同名冲突；
   - 防范在 LIO 之前插入破坏性体素滤波丢失逐点时间戳，以及死绑未插线网卡导致本机 DDS 通信受阻。

4. **【影响范围与验证结论】**
   - 新增与修改文件：`colcon.meta`、`deps.repos`、`scripts/{setup_env.sh,record_run.sh}`、`src/config/robot.yaml`、`src/config/description/robot.rviz`、`src/bringup/{package.xml,launch/robot.launch.py}`、`docs/{ARCHITECTURE.md,重构指南.md,HANDOFF.md}`。
   - 验证结论：`scripts/setup_env.sh` 幂等拉取 `rslidar_msg` 与 `rslidar_sdk`（含 `rs_driver`）且 `rosdep` 全绿；`colcon build --symlink-install --parallel-workers 7` 8 包全绿（13.2s），`flags.make` 确认 `XYZIRT` 与 `ENABLE_STAMP_WITH_LOCAL` 生效且 `src/third_party/` 零改动；`robot.launch.py` 在 CycloneDDS 下活跃节点无同名告警；离线 RSBP v3 DIFOP/MSOP + IMU5 回环实测 `/rslidar_points` 频率 9.9 Hz、`frame_id=lidar_link`、6 字段 `['x','y','z','intensity','ring','timestamp']`（`point_step=26`）、与宿主机 UTC 差值 0.102s、0.20 m 近距噪点 0 泄漏（2880 个 2.00 m 有效点全部保留）；`scripts/record_run.sh` 完整写入 `/rslidar_points`（10 帧）与 `/imu`（55 帧）至 MCAP；`SIGINT` 退出零残留进程。
   - 留待实车补测：接入真实 RSBP 雷达实测 `ros2 topic hz /rslidar_points` 与 RViz 可视化，核对点云与 `/imu` 时间差（若差整 28800 秒说明雷达为 RSBP v4 固件，需将 `colcon.meta` 的 `ENABLE_STAMP_WITH_LOCAL` 改为 `OFF` 重编）；录制首段实车标准 MCAP（含点云 + IMU）并按实车立柱/伸缩臂视野微调 `min_distance`。

---

## 2026-12-06 — 完成步 5：FAST-LIMO 主定位接入、外参单源注入与完整 REP-105 TF 链验收

1. **【改动原因与背景】**
   旧项目采用 `fast_LIMO` 的 `ros2-humble-relocation` 分支并手工修改 9 个文件，硬绑 apt 缺失的 `nano_gicp`/`KISS-Matcher`/`ROBIN`，在 YAML 与 URDF 间多头维护外参，且在 `bringup_real_16_fast_limo.launch.py` 中挂了 `small_gicp_relocalization` 却默认 `gicp_lock_to_start_pose=True` 伪装重定位。此外查实上游 `fast_LIMO` 订阅 `/imu` 为 `RELIABLE` QoS 且未开 `qos_overrides`，与步 2 `/imu` 的 `BEST_EFFORT` 存在兼容冲突。步 5 需以零上游源码改动接入主定位并打通完整 `map -> odom -> base_link` TF 树。

2. **【深层机理】**
   - 锁定上游正式 tag `fast_LIMO` `ros2-v2.1.0`（仅依赖本机已有 PCL 1.12 / Eigen3 / OpenMP），零第三方源码改动隔离于 `src/third_party/`；
   - 在 `src/localization/launch/localization.launch.py` 中于启动期展开 `src/config/description/robot.urdf.xacro` 解析 `base_to_lidar` 与 `base_to_imu` 静态关节的 `(xyz, rpy)` 并转换为行优先 3×3 旋转矩阵，覆盖注入 `fast_limo_multi_exec` 参数，彻底消除外参多头漂移；同时重映射 `/fast_limo/state -> /odom` 与 `/fast_limo/pointcloud -> /localization/cloud`；
   - 将 `stm32_imu_node` 的 `/imu` 发布 QoS 调整为浅队列 `RELIABLE + VOLATILE`（`depth=10`，与 `rslidar_sdk` 一致），单机 CycloneDDS 下无网络重传阻塞，同时兼容 `fast_LIMO`（`RELIABLE` 订阅）与 RViz 等 `BEST_EFFORT` 订阅者（详见 `docs/adr/0005-localization-fast-limo-and-relocalization.md`）；
   - 按 `ADR-0005` 在 3.1×2.6 m 固定发车小场地暂不引入先验点云重定位与轮速融合：`nav` 模式显式读取 `src/config/fields/<field>.yaml` 的 `start_pose` 发布 `map -> odom`，`mapping` 模式发布单位阵 `map -> odom`，并通过 `robot.launch.py` 的 `localization:=true` / `mode:=nav|mapping` 统一编排。

3. **【防范的故障类型】**
   - 防范 `/imu` 发布 `BEST_EFFORT` 与 `fast_LIMO` 订阅 `RELIABLE` 不匹配导致 LIO 静默收不到 IMU 数据；
   - 防范外参在 URDF 与 LIO YAML 两处分叉导致重力/点云配准漂移与 LIO 发散；
   - 防范步 4 `ts_first_point=true` 与 `fast_LIMO` `end_of_sweep` 配置错配，以及 `gicp_lock_to_start_pose=True` 类伪重定位隐藏真实定位边界；
   - 防范冷门第三方依赖（`nano_gicp`/`KISS-Matcher`/`ROBIN`）拖慢跨机环境重建。

4. **【影响范围与验证结论】**
   - 新增与修改文件：`deps.repos`、`src/driver_control/driver_control/imu_node.py`、`src/config/robot.yaml`、`src/config/fields/cd1.yaml`、`src/config/description/robot.rviz`、`src/localization/{CMakeLists.txt,package.xml,config/fast_limo_nav.yaml,config/fast_limo_mapping.yaml,launch/localization.launch.py}`、`src/bringup/{package.xml,launch/robot.launch.py}`、`docs/adr/0005-localization-fast-limo-and-relocalization.md`、`docs/{ARCHITECTURE.md,重构指南.md,HANDOFF.md}`。
   - 验证结论：用户实测 `setup_env.sh` 拉取 `fast_LIMO` `ros2-v2.1.0`、`colcon build` 全绿、`ros2 launch bringup robot.launch.py mode:=nav` 全部 7 个节点（含 `/fast_limo`、`/map_to_odom_broadcaster`）正常上线，`/imu` 与 `/rslidar_points` 均为 `RELIABLE/VOLATILE` 双向匹配，`/odom` 发布在线，`tf2_echo map odom` 稳定输出 `[0.000, 0.000, 0.000]`；进一步离线合成 3.1×2.6 m 四面墙 RSBP v3 + 1g IMU5 回环实测 `fast_limo` 完成 3 秒校准并输出 `/odom`（151 帧）与 `/localization/cloud`（10 帧），完整 TF 链 `map -> odom -> base_link` 畅通且静止总漂移 `0.0000 m`；`mode:=mapping` 启动验证通过且退出零残留。
   - 留待实车补测：接入实车完成静止 10 分钟漂移、绕场闭环误差与故意快转抗发散三项量化实测；用标定后的实车外参回写 `src/config/description/robot.urdf.xacro`；若实车长时漂移超标，再按 `ADR-0005` 升级真实先验地图重定位替换 `map_to_odom_broadcaster`。

---

## 2026-12-06 — 完成步 6：精简 Nav2 规划与控制栈（Theta\* + 全向 DWB + VoxelLayer）闭环验收

1. **【改动原因与背景】**
   旧项目在规划控制层堆叠了 `pb_omni_pid_pursuit_controller`、`pb_nav2_plugins`（含自定义 `IntensityVoxelLayer` 与硬编码路径行为树）、`rm_navigation` 多套参数及 `pointcloud_to_laserscan` 中间转换，配置中存在绝对路径、多处硬编码底盘尺寸，且多进程向 `/cmd_vel` 发布存在抢占风险。步 6 在零新增 `src/third_party/` 源码包的前提下，纯用系统 `apt` Nav2 Humble 搭建精简、单一真值源、单 `/cmd_vel` 发布者的规划控制栈，并以旧真实超市建图 `cd2.pgm` 导入 `src/config/fields/cd1_map.pgm` 完成端到端闭环验证。

2. **【深层机理】**
   - **6 节点零源码最小栈**：`src/navigation/launch/navigation.launch.py` 仅拉起 `map_server`、`planner_server`（`nav2_theta_star_planner/ThetaStarPlanner`）、`controller_server`（`dwb_core::DWBLocalPlanner` 全向平移 + `RotateToGoal` 终点对正）、`behavior_server`、`bt_navigator`（默认系统 BT XML，零拷贝、零绝对路径）与 `velocity_smoother`，由 `lifecycle_manager_navigation` 统一托管激活与退场；
   - **单一真值源自动注入**：启动期展开 `src/config/description/robot.urdf.xacro` 读取 `base_link` 碰撞盒尺寸自动生成矩形 `footprint`（`0.2500 × 0.2400`），并从 `src/config/robot.yaml` 与 `src/config/fields/<field>.yaml` 注入地图路径、`/odom`、`/rslidar_points` 与 `velocity_timeout`，渲染至 `~/.ros/gwc2027_nav2_runtime.yaml`，保持源码树零脏文件；
   - **唯一 `/cmd_vel` 速度总线**：`controller_server` 与 `behavior_server` 的 `cmd_vel` 统一重映射到 `/cmd_vel_nav`，仅由 `velocity_smoother` 将平滑限幅后的速度发布到 `/cmd_vel`（与手动键盘遥控严格互斥）；
   - **贴架停滞根因修复（经 `/evaluation` 实测定位）**：首轮闭环在货架 B 前 `(1.62, 1.25)` 距终点约 6.7 cm 处停滞，抓取 `/evaluation` 证实两点叠加：① `StandardTrajectoryGenerator` 全量程粗分步长过大，切为 `LimitedAccelGenerator`（`acceleration_time: 0.05`）获得 `0.015 m/s` 精细低速档；② `dwb_critics::MapGridCritic` 内部将 `GoalDist.scale` 乘以 `0.5 × resolution`（0.025 m 栅格下仅 `0.40/格`），而 `inflation_radius: 0.35` 在外缘截断处制造了从 `0` 突跳至 `137` 的代价断崖，`137 × 0.01 = 1.37` 压倒了前进收益。最终将膨胀半径扩大至 `0.45`（`cost_scaling_factor: 10.0`）平滑外缘衰减，并将 `BaseObstacle.scale` 调为 `0.003`、`GoalDist.scale: 48.0`、`PathDist.scale: 32.0`——致命/内切碰撞（`cost >= 253`）仍由 DWB 硬否决，同时贴近货架前合法目标点稳定收口。

3. **【防范的故障类型】**
   - 防范 URDF 底盘尺寸变更后 Nav2 `footprint` 忘记同步导致撞架或误判碰撞；
   - 防范控制器、恢复行为或多节点同时向 `/cmd_vel` 抢发速度指令引发底盘抖动或失控；
   - 防范膨胀半径截断断崖与 `MapGridCritic` 栅格缩放失配导致小场地靠货架前提前停滞；
   - 防范 `mode:=mapping` 建图模式下误拉起 Nav2 强占 `/cmd_vel` 或读取未建成地图报错。

4. **【影响范围与验证结论】**
   - 新增与修改文件：`src/navigation/{CMakeLists.txt,package.xml,config/nav2_params.yaml,launch/navigation.launch.py}`、`src/config/fields/{cd1.yaml,cd1_map.yaml,cd1_map.pgm}`、`src/config/description/robot.rviz`、`src/bringup/{package.xml,launch/robot.launch.py}`、`docs/{ARCHITECTURE.md,重构指南.md,HANDOFF.md}`。
   - 验证结论（基于真实旧图 `cd1_map.pgm` `1453×846 @ 0.015 m/px` + 真实 `robot_state_publisher` + 真实 `stm32_chassis_node` UDP 回环 + 运动学闭环仿真）：
     - `rosdep check`、`colcon build --symlink-install`（9 包）与 `driver_control` 单元测试（8/8）全绿；
     - Check 1：6 个 Nav2 生命周期节点全部激活，`/cmd_vel` 唯一发布者为 `velocity_smoother`（订阅者 `stm32_chassis_node`），运行时配置正确注入 URDF `footprint` 与 `cd1_map.yaml`；
     - Check 2（起点 `(0.60, 0.25, 0)` → 货架 B `(1.62, 1.25, 0)`）：`SUCCEEDED` 耗时 3.76 s，实测终点误差 `44.2 mm` / `0.013 rad`，触发全向横移 `max|vy|=0.435 m/s`，底盘 UDP 实收 `370/641` 帧 CRC16 校验通过的非零速度指令；
     - Check 3（货架 B → 起点 `(0.60, 0.25, π)`，途中在直连中点 `(1.12, 0.75)` 注入 3D 动态障碍点云）：`VoxelLayer` 经 `lidar_link -> odom` TF 标记为致命栅格（`cost=99`），成功绕障并 180° 对正到点（耗时 8.26 s，误差 `40.0 mm` / `0.075 rad`，全程距动态障碍物中心最近 `0.298 m > 0.240 m` 内切半径）；
     - Check 4（驶向拍照点途中取消 `NavigateToPose`）：`/cmd_vel` 与 STM32 UDP(CRC16) 速度在 `115.3 ms` 内同步归零（`<= 450 ms`）；
     - Check 5：`ros2 launch bringup robot.launch.py mode:=mapping` 启动 0 个 Nav2 节点、`mode:=nav` 全栈拉起且 `/cmd_vel` 仅 `velocity_smoother -> stm32_chassis_node` 一发一收，`SIGINT` 约 4.0 s 有序退场零残留。
   - 留待实车补测：接入实车 `fast_LIMO` 与真实 RSBP 点云后，在真场地复测货架前停车精度、动态挡人绕障与急停距离，按实车惯量与抓地力微调 `max_vel` / `acc_lim` / `xy_goal_tolerance`，并现场确定控制器最终选型与货架前精对正方案（届时补记 ADR）。

---

## 2026-12-06 — 完成步 7：通用视觉识别栈（`interfaces` 消息 + `v4l2_camera` + YOLO `auto` CUDA/CPU）全链路验收

1. **【改动原因与背景】**
   旧项目视觉部分存在两代割裂方案：2025 `shibiev8` 强耦合 RealSense、PaddleOCR、硬编码 `/home/zzb/...` 路径、26 类商品字典与魔法字符串 `Inference.srv`（`zhilin/atask/btask`）；2026 `Camera.py` 虽改为 USB 相机 + 单 YOLO，但将采图、推理、`cv2.imshow` 弹窗与业务偏移揉在一个类且不发 ROS 话题，导致 `record_run.sh` 无法录包、RViz 无法观察且离线不可复现。同时实测发现旧 `.pt` 权重在 NumPy 2.x 下保存，直接加载于 Ubuntu 22.04 ROS 2 Humble 系统 `numpy 1.21.5` 会报 `No module named 'numpy._core'`，而盲目升级全局 NumPy 会破坏 `cv_bridge` ABI。步 7 需构建解耦、可录包、不破系统环境的极简视觉栈。

2. **【深层机理】**
   - **业务无关最小消息契约**：在 `src/config/interfaces/msg/` 定义 `Detection.msg`（像素框 `center_x/y/width/height`、`class_id/class_name/confidence`）与 `DetectionArray.msg`（含 `header`、`image_width/height`、`inference_duration` 秒与 `detections[]`），零业务字段，既满足货架前像素精对正，也满足后续多类目标识别；
   - **采集与推理彻底解耦**：`src/vision/launch/vision.launch.py` 直接复用系统已装 apt 包 `v4l2_camera_node`（支持 `camera_device: auto` / 设备路径 / 名称子串如 `C670i` 解析，并支持 `camera:=false` 离线/仿真喂图）发布 `/camera/image_raw` 与 `/camera/camera_info`；`yolo_detector_node` 订阅图像并按 `robot.yaml` 顶层 `vision_device: auto` 自动选择 `cuda:0` 或降级 `cpu`（显式写 `cuda` 但无独显时直接报错），按 `infer_rate`（10 Hz）限频推理，调试图 `/vision/debug_image` 仅在存在订阅者时绘制发布；
   - **大帧图像 CycloneDDS QoS 根因修正**：首次验证中 640×480 `bgr8` 图像（约 921 KB）在 `BEST_EFFORT` 下因超过 Linux 默认 212 KB UDP 接收缓冲发生分片丢失（0 帧到达）；调整为浅队列 `RELIABLE + VOLATILE + KEEP_LAST(1)` 后，与 `v4l2_camera_node` 默认 `RELIABLE` 匹配，既零 `sysctl` 调优即可稳定重组大帧，又用 `depth=1` 严控不积压旧帧；
   - **零破坏兼容旧权重**：`vision_core.numpy_core_pickle_compat()` 仅在 `YOLO()` 加载权重瞬间将 `numpy._core*` 映射至 `numpy.core*`，退出 `with` 立即恢复 `sys.modules`，不升级系统 NumPy、不破坏 `cv_bridge`、不留全局污染；43 MB 测试权重 `src/vision/weights/danping517.pt` 通过 `.gitignore` 规则排除二进制入库（配置文件始终入 Git）。

3. **【防范的故障类型】**
   - 防范升级系统 `numpy>=2` 破坏 ROS Humble `cv_bridge` C++ ABI；
   - 防范 CycloneDDS 默认 UDP 缓冲下大帧 `BEST_EFFORT` 图像分片静默丢光；
   - 防范视觉高帧率或无订阅调试绘图抢占 `fast_LIMO` 与 `Nav2` 的 CPU/GPU 算力；
   - 防范 43 MB+ 二进制模型权重污染 Git 历史，以及硬编码 `/dev/video0` 或绝对路径导致跨机失效。

4. **【影响范围与验证结论】**
   - 新增与修改文件：`.gitignore`、`src/config/robot.yaml`、`src/config/description/robot.rviz`、`src/config/interfaces/{CMakeLists.txt,package.xml,msg/Detection.msg,msg/DetectionArray.msg}`、`src/vision/{package.xml,setup.py,vision/vision_core.py,vision/detector_node.py,launch/vision.launch.py,test/test_vision_core.py}`、`src/bringup/{package.xml,launch/robot.launch.py}`、`docs/{ARCHITECTURE.md,重构指南.md,HANDOFF.md}`。
   - 验证结论（宿主机 RTX 5060 Laptop GPU、`torch 2.11.0+cu130`、`ultralytics 8.4.45`、系统 `numpy 1.21.5`，加载旧实车权重 `danping517.pt`）：
     - `rosdep check` 通过、`colcon build --symlink-install` 9 包全绿、`pytest` **14/14** 通过（`vision_core` 6 项 + `driver_control` 8 项）；
     - Check 2（旧实车货架真图 `上货_20260524_*.jpg` + `vision_device: auto → cuda:0` + 按需调试图）：20 Hz 喂图被精准限频至 `7.9 Hz`（≤ 10 Hz），`16/24` 帧检出真实目标（如 `class=1, conf=0.878, xy=(585.7, 304.6)`），平均推理 **4.43 ms**，按需 `/vision/debug_image` 稳定输出 24 帧 `640×480 bgr8`；
     - Check 3（强制 `device:=cpu` 降级实测同批真图）：切换 `cpu` 无报错，平均推理 **22.77 ms**，`14/20` 帧检出目标；
     - Check 4（实体 V4L2 相机 `camera_device: auto` 接入 `/dev/video0`）：`/camera/image_raw` 65 帧、`/vision/detections` 10 帧，平均推理 **4.63 ms**；
     - Check 5（`bringup robot.launch.py mode:=nav vision:=true` 全栈并发 Nav2 + FAST-LIMO + 驱动 + 视觉）：并发推理 **4.74 ms**、GPU 占用 **6%**、显存 **729 / 8151 MiB**，`v4l2_camera_node` CPU **9.7%** / 内存 **0.3%**，`SIGINT` 约 3.5 s 有序退场零残留。
   - 留待实车补测：接入实车外接 USB 相机（如 C670i）验证 `camera_device` 绑定与帧率/曝光参数；2027 新训练权重到位后放入 `src/vision/weights/` 并更新 `robot.yaml` 的 `vision.model_path`；如需像素到车体系三维投影，再按实车相机安装标定结果将 `camera_link` 外参写入 `robot.urdf.xacro`。

---

## 2026-12-06 — 完成步 8（底层编排阶段）：`bringup` 顶层 `field:=` 透传、就绪门控 `wait_ready` 与全栈任务 + MCAP 录包验收

1. **【改动原因与背景】**
   旧项目靠 `Qidong.py + commands.json` 弹 6 个终端手动启停并靠 `time.sleep(15)` 盲等，切场地需多处手改。步 8 需让一条 `ros2 launch bringup robot.launch.py` 即可按场地一致拉起全栈，并用基于真实 ROS 计算图/TF 的就绪门控替代固定 `sleep`，再配合独立运行的 `scripts/record_run.sh` 完成“起点 → 货架 → 终点”全程 MCAP 留档验收。按 `AGENTS.md` 红线及用户明确指示，`src/robot_control/` 本阶段继续保持空壳（待用户后续给出参考后再建，且届时在 `robot_client` 预留 `std_msgs/String` 自由 JSON 双车协同话题接口）。

2. **【深层机理】**
   - **单一入口 `field:=` 校验与透传**：在 `src/localization/launch/localization.launch.py` 与 `src/navigation/launch/navigation.launch.py` 补齐可选 `field` 参数（留空回退 `robot.yaml`），并由 `src/bringup/launch/robot.launch.py` 统一向下透传；同时在 `robot.launch.py` 首个节点前增加 `OpaqueFunction` 前置校验 `src/config/fields/<field>.yaml` 存在，避免非法场地名在已拉起 `robot_state_publisher` 后才报错而遗留孤儿进程；
   - **无业务就绪门控 `bringup/wait_ready.py`**：通过 `ros2 run bringup wait_ready` 显式探测 `TF(map->odom)`、可选 `TF(map->base_link)`、`/cmd_vel` 唯一发布者 `velocity_smoother` 与订阅者 `stm32_chassis_node`、`/navigate_to_pose` Action Server 及可选 `/vision/detections` 发布者，全部就绪即刻返回 `0`（超时返回 `1` 并列出具体缺失项），零固定 `sleep` 且零业务逻辑侵入；
   - **录包进程解耦与信号规范**：坚持在独立终端运行 `bash scripts/record_run.sh`（交互终端 `Ctrl+C` 或后台脚本发 `SIGTERM` 触发脚本向 `ros2 bag record` 转发 `SIGINT` 落盘 MCAP 索引），避免与 `robot.launch.py` 互抢 `SIGINT` 或在节点尚未起全时抓空快照。

3. **【防范的故障类型】**
   - 防范临时切场地时定位 `start_pose` 与 Nav2 静态地图不一致；
   - 防范非法 `field:=` 在部分节点已启动后才报错导致 `robot_state_publisher` 等孤儿进程残留；
   - 防范固定 `sleep` 在慢机上抢跑失败或在快机上浪费发车等待时间；
   - 防范在用户指明结构前擅自在 `src/robot_control/` 预设业务子文件。

4. **【影响范围与验证结论】**
   - 新增与修改文件：`src/localization/launch/localization.launch.py`、`src/navigation/launch/navigation.launch.py`、`src/bringup/{package.xml,setup.py,launch/robot.launch.py,bringup/wait_ready.py,test/test_wait_ready.py}`、`docs/{ARCHITECTURE.md,重构指南.md,HANDOFF.md}`；`src/robot_control/` 严格维持空壳（仅 `.gitkeep`）。
   - 验证结论：
     - `rosdep check` 通过、`colcon build --symlink-install` 9 包全绿、`pytest` **17/17** 通过（`wait_ready` 3 项 + `vision_core` 6 项 + `driver_control` 8 项）；
     - 非法 `field:=nonexistent_field_xyz` 在拉起任何节点前即报错中止，零残留进程；
     - 一条 `ros2 launch bringup robot.launch.py mode:=nav field:=cd1 vision:=true`（配合运动学桥）下，`ros2 run bringup wait_ready --require-base-tf --require-vision` 仅 **2.03 s** 即判定全链路就绪；临时验收脚本跑通完整任务：`TO_SHELF_B` 3.76 s 到点（误差 **43.7 mm**）→ `AT_SHELF_B` 发送通用 `/actuator_cmd` 槽位并实收 44 帧实时 `/vision/detections` → `RETURN_HOME` 3.36 s 归位（误差 **49.1 mm**）；全程 `scripts/record_run.sh` 完整归档 **13,161 条** MCAP 消息（覆盖 `/odom` 5993、`/tf` 5998、`/vision/detections` 1006、`/cmd_vel` 152、`/plan` 8、`/tf_static` 3、`/actuator_cmd` 1）与全部快照/日志，`robot.launch.py` `SIGINT` 约 1.0 s 退出零残留。
   - 留待后续推进：待用户给出 `src/robot_control/` 参考结构后，直接以普通 Python 文件夹方式落地总控与自由 JSON `std_msgs/String` 双车协同通信；并接入实车复验全栈启动与录包。

---

## 2026-12-07 — 完成步 8（总控落地）：`src/robot_control/` 过程式直启架构、三类运动接口与全链路闭环验收

1. **【改动原因与背景】**
   结合旧 `legacy_gwc/src/robot_move/src` 的 2026 比赛业务架构与 `car1.zip` 的分层整洁度（单一可注入底层客户端），经三轮 `/grill-with-docs` 明确边界（沉淀为 `docs/adr/0006-robot-control-architecture.md` 与 `GLOSSARY.md`）：保持 `src/robot_control/` 为直接用 `python3` 启动的普通目录，不引入刚性 `StateMachine`（避免赛场增改动作牵一发动全身）、删除 1500 行自定义 `PurePursuit`、支持与导航完全解耦的底盘四向直驱，并清理旧 `MotorControl`/`CommControl`/`Camera` 中的冗余 ROS 节点、隐式协议转义、忙等轮询、硬编码路径与 `A/B` 车旧称。

2. **【深层机理】**
   - **共享单节点可注入适配层（`ros_bridge.py`）**：全总控仅起 1 个 `robot_control_node` + 1 条后台 spin 线程，收口 TF、Nav2 `/navigate_to_pose`、`/spin`、直驱 `/cmd_vel`、`/actuator_cmd`、步 7 视觉话题与 `/fleet/sync`，消灭旧代码 6 节点混建与 `shazou` 每次重建销毁节点的问题，并支持离线 Mock 注入单元测试；
   - **三类正交运动接口（`drive_control.py`）**：
     - 导航绝对到点：`move(x, y, yaw)`（`/navigate_to_pose`）与 `turn(yaw)`（最短角换算后走 Nav2 `/spin`）；
     - 导航车体系相对位移：`rmove(dx, dy, dyaw)`（车体系前正左正换算为 `map` 目标后走 Nav2）与 `rturn(delta_yaw)`（`/spin`）；
     - 直接相对位移：`forward / backward / left / right` —— 先显式取消活跃 Nav2/Spin 任务保证运行时互斥，再直发 `driver_control` 的 `/cmd_vel` 并以 `TF(odom -> base_link)` 投影闭环计距 + 末端比例减速刹车，确保 `navigation:=false` 无导航时亦可独立精准直驱（缺 `odom` TF 显式拒跑）；
   - **5 轴真实线协议修正（`motor_control.py`）**：溯源旧 `udp1.py:429` 发现旧 `Shengjiang(h, vel)` 发 `(1, h, 0, vel)` 依赖旧桥隐式转译为 `motor=2`；新实现直接发送步 3 薄通道要求的真实 STM32 槽位 `[1, 2, height, speed, 0]`，全部槽位经 `chassis_protocol.parse_actuator_array` + 106B 帧编码实测通过，并删掉手工 30 帧 `sleep` 循环；
   - **视觉订阅与外联双通道清理（`vision_client.py`、`comm_control.py`）**：`vision_client` 直接订阅步 7 `/camera/image_raw` 与 `/vision/detections`（消除与 `v4l2_camera` 抢 `/dev/video*` 锁及双份 YOLO 显存）；`comm_control` 保留外置 AI TCP 传图（8 字节 `!Q` 头）+ UDP 收任务与 ACK（以 `Condition.wait` 取代 100% CPU 忙等），双车协同统一走 `/fleet/sync` 自由 JSON 话题；
   - **底层/上层场地配置分治（`config.py` + `fields/cd1.py`）**：`robot_id(1|2)`、`field` 与话题名唯一读自 `src/config/robot.yaml`，比赛点位归 `src/robot_control/fields/<field>.py`（移除重复 `NAV_START_POSE`），按同一场地名联动。

3. **【防范的故障类型】**
   - 防范升降电机沿用旧 `(1, height, 0, speed)` 触发步 3 `stm32_chassis_node` `motor <= 255` 越界拒收；
   - 防范贴近货架（中心净空 0.31 m < 车身外接圆半径 0.346 m）直接原地旋转导致边角撞架（验收中 Nav2 `/spin` 实测主动拦截，已明确须先 `rmove` 退入通道净空再转）；
   - 防范总控进程直开 `/dev/video0` 与步 7 `v4l2_camera_node` 硬件冲突，以及直驱 `/cmd_vel` 与活跃 Nav2 抢控；
   - 防范 `colcon` 误将 `src/robot_control/` 识别为 ROS 包破坏普通 Python 目录直启约定。

4. **【影响范围与验证结论】**
   - 新增与修改文件：`src/robot_control/{__init__.py,config.py,ros_bridge.py,drive_control.py,motor_control.py,vision_client.py,comm_control.py,main.py,fields/__init__.py,fields/cd1.py,tests/test_robot_control.py}`、`docs/adr/0006-robot-control-architecture.md`、`GLOSSARY.md`、`docs/{ARCHITECTURE.md,重构指南.md,HANDOFF.md}`。
   - 验证结论：
     - `colcon list` 确认仍为 9 个 ROS 包（`robot_control` 保持普通 Python 目录）；`rosdep check` 与 `colcon build --symlink-install` 全绿；`pytest` **23/23** 全通过（`robot_control` 6 组 + `bringup` 3 项 + `vision` 6 项 + `driver_control` 8 项，含 5 轴槽位步 3 编码校验与真实 TCP/UDP 本地回环）；
     - 无 Nav2 实测（`robot.launch.py navigation:=false`）：`forward(0.15)→+0.146 m`、`left(0.12)→+0.116 m`、`backward(0.10)→-0.097 m`、`right(0.12)→-0.116 m`（3–4 mm 闭环精度，完全不依赖导航）；
     - 全栈实测（一条 `robot.launch.py mode:=nav field:=cd1 vision:=true` + `wait_ready` + 面向动作无参数 `main.py` 中的 `demo()` + `scripts/record_run.sh`）：`move` → `rmove/rturn/turn` → 四向直驱 → 5 轴 `/actuator_cmd` → 实时 CUDA `/vision/detections` → `/fleet/sync` 自由 JSON → 归位全部通过，MCAP 完整归档 8 话题，全栈有序退场零残留。
   - 留待实车补测：接入实车 STM32 核对 5 轴伸缩臂真实行程刻度与方向，接入外置 AI 服务端联调真实比赛流 `python3 src/robot_control/main.py`，并按 2027 真场地标定更新 `fields/cd1.py` 及后续场地文件。

---

## 2026-12-07 — 完成步 9：零债审计（`/ponytail-debt`）、文档/注释零漂移收口与干净环境跨机可复现验收

1. **【改动原因与背景】**
   步 0~8 已完成全部核心模块重构与闭环验收，但跨机交付前存在四项收尾风险：① `README.md` 仍为 0 字节空文件，队友拉库后缺少 10 分钟上手入口；② 全库需系统核对 `GLOSSARY.md`、`docs/ARCHITECTURE.md`、`docs/adr/0001~0006`、源码注释与实现是否存在漂移，并做 `/ponytail-debt` 快捷债清账；③ 需用独立干净克隆目录端到端验证“克隆 → 仅改 `robot.yaml` 车号/IP → `setup_env.sh` → 冷编译 → 单测 → 一键拉起 + `wait_ready`”是否严格满足 ≤ 10 分钟且零路径泄漏；④ 遵守 `AGENTS.md` 不为尚未发生的实车故障提前堆砌复杂自检脚本。

2. **【深层机理】**
   - **全库零漂移与零债收口**：扫描全库跟踪文件与源码注释，确认 `/ponytail-debt` 账本 0 条欠债、`TODO`/`FIXME`/硬编码 `/home/<user>` 路径/遗留禁用包均为 0 命中；同时修正步 5/步 7/步 8 演进后遗留的 3 处过时文字（`src/config/robot.yaml` 第 18 行 IMU QoS 注释、`src/vision/vision/detector_node.py` 第 4 行图像 QoS 文档串、`docs/重构指南.md` 两处“当前空壳”表述），并编写精简版 `README.md`（明确不升级系统 `numpy 1.21.5` 与本地 `.pt` 权重放置约定）；
   - **隔离干净克隆跨机可复现验证**：将主仓克隆至独立临时目录 `/tmp/gwc2027_clean_clone` 并隔离 `ROS_HOME=/tmp/gwc2027_clean_ros_home`，验证 `deps.repos` 重新拉取 `rslidar_msg`/`rslidar_sdk`（含 `rs_driver` 子模块）/`fast_LIMO`、`colcon.meta` 注入 `XYZIRT` 与 `ENABLE_STAMP_WITH_LOCAL`、全部运行期 YAML（`rslidar`/`nav2`）及 `robot_control.config.load_config()` 自动定位到新克隆根路径而绝不泄漏原仓库路径 `/home/cst/gwc2027`。

3. **【防范的故障类型】**
   - 防范队友在新机克隆后无启动说明、误升 `numpy>=2` 破坏 `cv_bridge` 或因旧注释误配 IMU/图像 QoS；
   - 防范仓库内隐含对原开发目录 `/home/cst/gwc2027` 或预置构建产物的隐式依赖，导致跨机冷编译或运行期读错配置/地图路径；
   - 防范未清账的技术快捷债或未退场孤儿进程带入后续实车调试阶段。

4. **【影响范围与验证结论】**
   - 新增与修改文件：`README.md`、`src/config/robot.yaml`（注释）、`src/vision/vision/detector_node.py`（文档串）、`docs/{重构指南.md,HANDOFF.md}`。
   - 验证结论：
     - `/ponytail-debt` 扫描（`git grep --no-index --exclude-standard -nE '(#|//|/[*]) ?(shortcut|ponytail):'`）：**0 命中**（`No shortcut debt. Clean ledger.`）；全库 `src/` 与 `scripts/` 零 `TODO`/`FIXME`/绝对路径/`enp8s0`/禁用旧包残留；
     - 独立干净克隆实测（`/tmp/gwc2027_clean_clone`，仅修改 `robot_id: 2` 与 `chassis.mcu_address: 127.0.0.1`）：
       - `bash scripts/setup_env.sh`（在线拉取 3 个第三方源码仓含子模块 + `rosdep install`）：**26 s**；
       - 冷编译 `colcon build --symlink-install --parallel-workers 7`（9 包全量，`flags.make` 确认 `POINT_TYPE_XYZIRT` 与 `ENABLE_STAMP_WITH_LOCAL`）：**49.0 s**；
       - `robot_control.config.load_config()` 确认 `repo_root=/tmp/gwc2027_clean_clone`、`robot_id=2`，全库 `pytest` **23/23 通过（0.60 s）**；
       - `ros2 launch bringup robot.launch.py mode:=nav` + `ros2 run bringup wait_ready` **0.45 s 通过**（`/cmd_vel` 唯一发布者 `velocity_smoother` → 订阅者 `stm32_chassis_node`、`nav_action=True`、`tf(map->odom)=1`），运行期 YAML 含新克隆地图路径且原仓路径泄漏 **0 处**，`SIGINT` 约 3.5 s 退场零残留，测试目录自动清理；
       - 全流程总耗时 **81 s**（远低于 10 分钟目标与旧库 > 1 小时编译耗时）；
     - 主工作区最终门禁：`rosdep check`、`colcon build --symlink-install`（9 包）与 `pytest`（23/23）全部通过，`src/third_party/` 零改动。
   - 留待实车与实机复验：在全新未预装 ROS/PyTorch 的实体第二台电脑上由队友复走一次 `README.md` 流程；进入实车上电联调（RSBP + STM32 + 外接 USB 相机 + 外置 AI）后，如遇具体现场故障再按需沉淀针对性诊断脚本。

---

## 2026-12-07 — 新增零依赖 Web 启动控制面板（`scripts/panel.py`）与桌面快捷方式支持

1. **【改动原因与背景】**
   用户希望像旧 `Qidong.py` 一样具备直观的一键启动面板，但旧工具存在 4 类架构问题：生成影子配置 `commands.json`、硬编码路径与明文 `sudo` 密码、把底层拆成 7 个独立终端按钮且缺乏 Nav2/键盘遥控互斥校验、无屏工控机不便操作。现按用户确认方案，提供零外部依赖的单文件 Web 控制面板 `scripts/panel.py`（支持本机浏览器与同局域网手机/笔记本访问，并支持 `--install-desktop` 生成桌面双击图标）。

2. **【深层机理】**
   - **唯一真值无损联动**：直接读取 `src/config/robot.yaml` 与动态扫描 `src/config/fields/*.yaml`（自动排除 `*_map.yaml` 等非场地文件），通过行级正则原位更新并经 `yaml.safe_load` 回读校验 + 临时文件原子替换回写，100% 保留配置文件全部中文注释，零影子配置；
   - **四路精简托管与安全互锁**：仅暴露 `stack`（`robot.launch.py`）、`main`（`src/robot_control/main.py`）、`record`（`scripts/record_run.sh`）与 `teleop`（`teleop_twist_keyboard`）四个真正独立的进程入口；`stack` 启动后自动异步运行 `bringup/wait_ready` 探针上报真实 ROS 图与 TF 状态；`stack(mode=nav, navigation=true)` 与 `teleop` 实现双向 HTTP 409 硬互斥；所有受控进程强制白名单参数构造，杜绝局域网任意命令执行风险；
   - **信号与停机顺序隔离**：`stack`/`main` 按进程组发 `SIGINT` 优雅退出；`record` 仅向 `record_run.sh` 主进程发 `SIGTERM`（由其向 `ros2 bag record` 转发 `SIGINT` 落盘 MCAP 尾部索引并完成日志/摘要归档）；“全部停止”与面板退出严格按 `main/teleop → record → stack` 顺序收尾。

3. **【防范的故障类型】**
   - 防范影子配置 `commands.json` 与 `robot.yaml` 漂移，或 PyYAML `safe_dump` 抹除 `robot.yaml` 调参注释；
   - 防范 Nav2 与 `teleop_twist_keyboard` 并发抢占 `/cmd_vel`；
   - 防范向录包进程组粗暴发 `SIGTERM`/`SIGKILL` 导致 MCAP 索引损坏或收尾归档中断；
   - 防范局域网监听时暴露任意 shell 命令编辑接口引发安全隐患。

4. **【影响范围与验证结论】**
   - 新增与修改文件：`scripts/panel.py`、`scripts/test_panel.py`、`README.md`、`docs/HANDOFF.md`。
   - 验证结论：
     - `pytest scripts/test_panel.py`（5/5）与全库测试（28/28）全通过（覆盖场地过滤、注释无损回写、非法输入/注入标签拒收与 Nav2/键盘互斥）；
     - 实测拉起 `scripts/panel.py` 并经 HTTP API 完成全链路演练：`GET /` 200 OK → 启动 `stack`（`mode=nav`）后自动 `wait_ready` **0.45 s PASS** → `teleop` 启动被 **HTTP 409** 拦截 → 实时流式拉取 220 行日志 → `record` 启停完整落盘 `metadata.yaml` 与 `bag_info.txt` → `stop_all` 与面板 `SIGINT` 退出码 `0`、残留 ROS 进程 `0` 个；
     - `python3 scripts/panel.py --install-desktop` 已生成用户桌面与菜单快捷方式（零硬编码路径入库）。


---

## 2026-12-07 — 适配 STM32 v2 解耦固件：双轮舵轮上位机解算与找零、IMU v2 替换及轮速 EKF 融合

1. **【改动原因与背景】**
   STM32 主控固件升级至 v2 TLV 协议（源码核查自 `ethctl.zip` 与独立台架工具 `scripts/udp_motor_web.py`），固件侧彻底解耦，移除片上舵轮运动学与找零逻辑，并新增 200 Hz `0x81` 电机/开关回传（端口 `55153`）与 `0x82 / TLV 0x1101` IMU 上报（端口 `55155`）。原有上位机驱动仍停留在单向 v1 106 字节协议与旧 `IMU5:5600`，且因旧固件无编码器回传未启用轮速融合。经两轮 `/grill-with-docs` 确认方案后，彻底替换为 v2 协议，并将双轮对角舵轮解算、堵转找零、轮速推算与 `robot_localization` EKF 融合落地到本体运行栈（详见 `docs/adr/0007-stm32-v2-host-swerve-and-wheel-ekf.md`）。

2. **【深层机理】**
   - **严格对齐 STM32 v2 线协议（零旧协议兼容壳）**：
     - `chassis_protocol.py` 实现 114 字节 v2 命令帧（`0x4355`、`version=2`、`seq` 严格递增、强制携带 `TLV 0x0001`、80 字节 `TLV 0x0002` 尾槽全零校验及 CRC16-Modbus，帧头校验先于 CRC 与固件 `ethctl_runtime.c` 一致）与 `0x81` 反馈帧（`TLV 0x0101` M0601C、`TLV 0x0102` AK60、`TLV 0x0104` 输入电平 PE4/PC3、`TLV 0x0105` 运行态与急停标志）解码；
     - `imu_protocol.py` 彻底替换旧 `IMU5`，解码 `0x82 / TLV 0x1101`（26 字节 `<IQ3h3hBB`，16-bit 标度 `0.016 deg/s` / `0.2 mg`）并节流跳过 `0x1102` 串口原始块，严格保留 `ptp_locked` 门禁不静默回退；`scripts/run_ptp.sh` 为 `ptp4l` 补齐 `--masterOnly 1` 匹配 STM32 从时钟同步。
   - **上位机双轮对角舵轮控制、非阻塞找零与安全互锁**：
     - `swerve_kinematics.py` 封装双轮对角舵轮逆解（最近角劣弧翻转 + 大偏角降速 + 低速防抖，与台架网页实测几何一致）、解析最小二乘正解与 RK2 中点积分推算 `/wheel_odom`，以及非阻塞堵转**航向找零**状态机（先 BL 后 FR，带超时与状态回落）；
     - `chassis_node.py` 以 50 Hz 发帧并每周期非阻塞抽干 200 Hz `0x81` 接收缓冲防积压；离线 AK60 按周期自动发送 `CMD 18` 探测触发固件保活；默认 `require_homing: true`、`auto_home_on_start: false`，未找零时禁止向 AK60 发送 `CMD 13/14` 且轮速归零（杜绝未找零瞬间猛甩），已找零且未使能时自动补发 `CMD 13`；暴露 `/chassis/home_swerve`、`/chassis/emergency_stop`（独占单槽 `CMD 60`）、`/chassis/emergency_reset`（独占单槽 `CMD 61`）三项 `std_srvs/Trigger` 服务，发布 `/wheel_odom` 与 `/chassis/state` JSON，同时原样保留 `/actuator_cmd` 薄通道与 `0.3 s` 超时急停。
   - **W2 轮速里程计 EKF 融合（`src/third_party/` 零改动）**：
     - `fast_LIMO`（`fast_limo_nav.yaml` / `fast_limo_mapping.yaml`）关闭自身 TF 发布（`frames.tf_pub: false`），`/fast_limo/body` 重映射至 `/localization/lio_body`；
     - 新增轻量桥接节点 `src/localization/scripts/lio_odom_bridge.py`，显式丢弃 `fast_LIMO` 校准前全零协方差帧，修正其硬编码 `frame_id="map"` 与空 `child_frame_id` 为 `odom -> base_link`，并写入良态对角协方差后输出 `/localization/lio_odom`；
     - `localization.launch.py` 拉起 `robot_localization/ekf_node`（配置 `src/localization/config/ekf_params.yaml`，`two_d_mode: true`），融合 LIO 绝对位姿 `(x, y, yaw)` 与 `/wheel_odom` 车体速度 `(vx, vy, vyaw)`，将 `odometry/filtered` 重映射为唯一 `/odom` 并唯一发布 `odom -> base_link` TF。

3. **【防范的故障类型】**
   - 防范上位机发帧缺少 `TLV 0x0001`、尾槽非零或未严格递增 `seq` 被固件 `ParseCommandFrame` 静默丢包；
   - 防范 200 Hz 回传在 50 Hz 主循环下仅 `recv` 一帧导致内核 UDP 缓冲积压滞后 1 秒以上；
   - 防范未完成航向找零时向 AK60 发送 `CMD 13/14 (heading=0)` 引发舵轮猛甩撞击机械限位；
   - 防范将 `CMD 61` 解除急停与其他槽位混发或带非零速度导致固件拒收解锁；
   - 防范 `fast_LIMO` 校准前零协方差与 `frame_id="map"` 污染 EKF 状态矩阵，以及双节点并发发布 `odom -> base_link` TF 冲突。

4. **【影响范围与验证结论】**
   - 新增与修改文件：`src/config/robot.yaml`、`scripts/{run_ptp.sh,setup_env.sh}`、`src/driver_control/{package.xml,driver_control/{chassis_protocol,swerve_kinematics,chassis_node,imu_protocol,imu_node}.py,test/{test_chassis_protocol,test_imu_protocol,test_swerve_kinematics}.py}`、`src/localization/{package.xml,CMakeLists.txt,scripts/lio_odom_bridge.py,config/{ekf_params,fast_limo_nav,fast_limo_mapping}.yaml,launch/localization.launch.py,test/test_lio_odom_bridge.py}`、`src/robot_control/tests/test_robot_control.py`、`docs/adr/{0005-localization-fast-limo-and-relocalization.md,0007-stm32-v2-host-swerve-and-wheel-ekf.md}`、`GLOSSARY.md`、`docs/ARCHITECTURE.md`、`README.md`、`docs/HANDOFF.md`。
   - 验证结论：
     - 宿主机已安装 `ros-humble-robot-localization`（`3.5.5`）并定向升级 `ros-humble-diagnostic-updater`（`4.0.6 -> 4.0.7`，解决上游包未声明版本下限导致 `ekf_node` 缺 `libdiagnostic_updater.so` 退出码 127 的问题，已同步沉淀至 `scripts/setup_env.sh` 幂等检查）；`rosdep check` 全绿、`bash scripts/setup_env.sh` 二次幂等通过；
     - `colcon build --symlink-install` 全工作区 9/9 包全绿，零 `src/third_party/` 修改；
     - 全库 `pytest` **42/42 通过**（覆盖 v2 命令/回传/IMU 协议、舵轮逆/正解/积分/找零、桥接与 EKF YAML、总控 5 轴 v2 编码、面板、视觉与就绪门控）；7 个新增/改写 Python 文件 `ament_flake8 --linelength 110` 0 告警；`bash -n scripts/run_ptp.sh` 与 `bash -n scripts/setup_env.sh` 通过；
     - 本地 UDP v2 协议与节点回环实测通过：与 `scripts/udp_motor_web.py` 帧字节完全一致且互解，自动 `CMD 18` 探测 AK60、200 Hz 抽干接收、未找零安全锁零、`home_swerve` 先 BL 后 FR 堵转完成、前进 `0.30 m/s` 时 `/wheel_odom` 正解 `vx=0.301 m/s`、`/actuator_cmd` 槽位合并、`0.3 s` 超时自动零速、独占单槽 `CMD 60/61` 急停与解锁、`stm32_imu_node` v2 PTP 门禁与 `0x1102` 忽略全部通过；
     - 实跑全栈 `ros2 launch bringup robot.launch.py mode:=nav ptp:=false lidar:=false vision:=false` 实测通过：`wait_ready` 0.45 s 通过，`/odom` 唯一发布者为 `ekf_filter_node`，`/fast_limo` 参数 `frames.tf_pub=False`，5 帧校准前零协方差 LIO 消息被 `lio_odom_bridge` 拦截，注入校准后 LIO 位姿 + `/wheel_odom`（`vx=0.30 m/s`）后 `ekf_filter_node` 稳定输出融合 `/odom`（`pos=(1.122, 0.250), vx=0.303`）与 `TF(map -> odom -> base_link)`（`1.722, 0.500, 0.000`），`wait_ready --require-base-tf` 0.10 s 通过，`SIGINT` 退场退出码 `0` 且零残留进程。
   - **留待实车补测**：
     - 确认宿主机有线网卡 IP 配置为 `192.168.101.102` 以接收 STM32 v2 IMU 单播；
     - 实车首测前须架空底盘验证 `yRpm=-vy`、`rpm=-res.rpm` 转向/轮速极性与 AK60 找零限位方向，并按实车运行录包微调 `ekf_params.yaml` 协方差。


## 2026-12-09 — 沉淀通用插件包开发与接入准则（`docs/PLUGIN_GUIDE.md`）及 ADR-0008 / 术语 / 架构同步

1. **【改动原因与背景】**
   自 ADR-0004 将仿真定为解耦插件后，项目已出现首个真实独立外部工具（顶置视觉外部真值 `overhead_gt`），后续还规划演进仿真插件及潜在的上层编排工具。此前仓库缺少统一的插件包开发规范，仅靠口头约定容易在 DDS 中间件、端口分配、QoS、TF 所有权、录包带宽与 `colcon` 扫描边界上踩坑。经两轮 `/grill-with-docs` 访谈与审批，制定面向人类开发者与 AI Agent 双栖可执行的插件包开发准则，并保持 `gwc2027` 本体零代码改动、不引入宿主侧插件管理器。

2. **【深层机理】**
   - **架构决策（`docs/adr/0008-plugin-package-architecture.md`）与术语定名（`GLOSSARY.md`）**：统一权威术语 **`插件包`**；确立“增删零侵入、独立启停、单向依赖、默认外置（严禁入 `src/`）”的硬性边界，并记录为何舍弃 `panel.py` 托管管理、`src/` 内混放与 ROS `pluginlib` 进程内加载。
   - **源码实测共享契约（`docs/PLUGIN_GUIDE.md`）**：逐项核验 `gwc2027` 当前源码并汇总成权威契约表——强制默认 `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`、保护宿主机 `numpy 1.x`、宿主机/车载路由器端口避让（插件 HTTP 推荐 `8090–8199`）与唯一 `ptp4l` Grandmaster、全部 ROS 2 话题/Action/Service 与关键 `RELIABLE` QoS（`/imu`、`/camera/image_raw`）、REP-105 TF 单一所有权、`GWC_CONFIG_DIR` 只读配置定位、配合 `record_run.sh -a` 的按需调试图门控与信号优雅退场。
   - **三类典型场景实战指南**：提炼 `overhead_gt` 6 项可复用标杆实践并诚实标注其 `start.sh` 尚未默认导出 `RMW_IMPLEMENTATION` 的待对齐项；为未来仿真插件给出“轻量运动学/里程计级（`localization:=false`）”与“全栈传感器级（`XYZIRT` `sensor_type: 2` + `RELIABLE /imu` + `/wheel_odom`）”双档接入、1x 实时墙钟默认策略及 `stm32_chassis_node` 名称校验规避方案；为尚未立项定型的上层编排类插件（如潜在图形化主逻辑程序）沉淀“直接执行型”与“流程导出型”合规边界及运行时互斥/急停红线。

3. **【防范的故障类型】**
   - 防范插件未设 `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp` 导致与本体 CycloneDDS 跨实现发现不稳定或丢包；
   - 防范仿真插件以 `BEST_EFFORT` 发布 `/imu` 或缺少 `XYZIRT` 字段导致 `fast_LIMO` 静默拒收，以及因 `stm32_chassis_node` 节点名校验或 `use_sim_time` 固定 `False` 卡死联调；
   - 防范旁路插件向 `/tf` 发布核心边污染 REP-105 TF 树，或无门控发布重型调试图撑爆 `record_run.sh` MCAP 录包；
   - 防范将 ROS 插件误放 `src/` 或无 `COLCON_IGNORE` 放根目录导致 `rosdep` 与 `colcon build` 依赖污染。

4. **【影响范围与验证结论】**
   - 新增与修改文件：`docs/PLUGIN_GUIDE.md`（新建）、`docs/adr/0008-plugin-package-architecture.md`（新建）、`GLOSSARY.md`、`docs/ARCHITECTURE.md`、`AGENTS.md`、`README.md`、`docs/HANDOFF.md`（均零业务源码修改，未触碰 `src/`、`scripts/`、`.gitignore` 与 `overhead_gt` 仓库）。
   - 验证结论：
     - `colcon list --names-only` 仍为本体 9 个包；
     - 全库 `pytest` **42/42 通过**（1.19 s），本体零回归；
     - 自动化校验确认全部新增/修改文档内相对链接 100% 有效、零 `/home/<user>/...` 绝对路径硬编码、且 `overhead_gt` 仓库未被修改。


---

## 2026-12-11 — 对齐最新 F407 ethctl v0.4.9 固件：AK60 5 字节精简反馈、绝对编码器软限位翻转与柔顺回正修复

1. **【改动原因与背景】**
   实车最新 F407 固件快照 `F407_最新源码_20261211.zip`（`v0.4.9 · 2026-12-11`，随附 BIN 编译选项 `ETHCTL_CART_STEERING_HOME=OFF`）相对早期 `v0.4.5` 引入了四项影响实车安全的关键硬件事实与协议增量：① 实车 CAN2 上的 AK60 实际返回 **5 字节精简帧**（`StdId=0, DLC=5`，仅含位置与速度，无电流/温度，固件通过新增 `TLV 0x1014` 的 `compact_feedback_mask` 上报，且固件侧已禁止对该类电机做碰限位堵转找零）；② 实车双舵轮 AK60 已按绝对编码器手工标定朝前零位与物理机械限位（FR 朝前 `41658` / 安全软限位 `[33924, 48969]`，BL 朝前 `42129` / 安全软限位 `[34718, 49743]`，原默认 `32768` 与无软限位逆解在靠近 `±180°` 时会直接撞击限位，且发 `CMD 17` 会破坏标定零点）；③ `0x81` 反馈新增 `TLV 0x1014`（AK60 CAN2 统计与精简掩码）、`TLV 0x1015`（M0601C 总线统计与未映射 ID）、`TLV 0x1016`（UART3 错误细分）及 `TLV 0x100A` 的 `flags & 0x02`（板端找零忙标志）。须据此修复 `driver_control` 与唯一运行配置。

2. **【深层机理】**
   - **协议解码对齐 v0.4.9（`chassis_protocol.py`）**：新增 `TLV 0x1014`（40 B `<7IBB8sBx`）、`TLV 0x1015`（24 B `<5IBBBx`）、`TLV 0x1016`（16 B `<4I`）长度校验与关键字段解析，并从 `TLV 0x100A` 提取 `firmware_homing_busy`（`ACTION_FLAG_HOMING_BUSY=0x02`）；当 `compact_feedback_mask` 对应位为 1 时，将 `Ak60Telemetry.compact_feedback=True` 且 `current_raw=None` / `temperature=None`，杜绝将缺省 0 误作有效电流。
   - **软限位等价翻转与真实物理误差门控（`swerve_kinematics.py`、`robot.yaml`）**：在 `src/config/robot.yaml` 写入实车标定 `fr_zero_raw/fr_min_raw/fr_max_raw` 与 `bl_zero_raw/bl_min_raw/bl_max_raw`；新增 `select_steering_target()` 对齐 `udp_motor_web_test.py:swPositionTarget`，对 `{pos, pos+8192, pos-8192}` 过滤至 `[min_raw, max_raw]` 并择距实测最近候选（同步反转轮速），确保任意 360° 航向永不触碰物理限位；到位误差改为直接以真实物理编码器差值计算（不跨机械限位 `wrap_angle`）；若实测编码器越出物理安全行程（`[min_raw - 260, max_raw + 260]`），立即锁零 `M0601` 且停止发送 `CMD 13/14`。
   - **绝对编码器柔顺回正与安全互锁（`swerve_kinematics.py`、`chassis_node.py`）**：默认 `homing_mode: calibrated_align`，`/chassis/home_swerve` 先核验双轴在线、无故障且在安全行程内，使能 `CMD 13` 后按固件 `motor_business.c` 同款阶梯限步位置律（`CMD 14`，中段 `560/步, kp=240`、末端 `120/步, kp=140` + `1.0 s` 卡滞保护）柔顺回正至标定朝前位，**全程不发 `CMD 17`**；`stall_current` 模式遇到 5 字节精简反馈立即拒绝/中止；若固件开启板端回零（`firmware_homing_busy=True`），`chassis_node` 暂停下发动作槽仅发零速保活避免抢控；`/chassis/state` 增报 `firmware_homing_busy`、`homing_mode`、`ak60_compact_ids`、`steering_in_range` 与 `m0601_unmapped_id`。

3. **【防范的故障类型】**
   - 防范 5 字节精简反馈 AK60 因 `current_raw` 恒为 0 导致堵转找零持续顶死机械限位直至超时损机；
   - 防范 `CMD 17` 误覆写实车已标定的 `41658 / 42129` 绝对编码器零点，以及旧默认 `32768` 导致发车瞬间大角度甩轮；
   - 防范靠近 `±180°` 航向指令未做软限位半圈翻转而撞击物理限位，或编码器跳变越界时继续发送 `CMD 14` 引发飞轮；
   - 防范固件侧开启 `ETHCTL_CART_STEERING_HOME=ON` 时上位机与板端回零任务并发抢控。

4. **【影响范围与验证结论】**
   - 修改文件：`src/config/robot.yaml`、`src/driver_control/driver_control/{chassis_protocol,swerve_kinematics,chassis_node}.py`、`src/driver_control/test/{test_chassis_protocol,test_swerve_kinematics}.py`、`docs/adr/0007-stm32-v2-host-swerve-and-wheel-ekf.md`、`GLOSSARY.md`、`docs/ARCHITECTURE.md`、`README.md`、`docs/HANDOFF.md`（`imu_protocol.py`/`imu_node.py` 经 diff 确认上游固件零变更，未改动；`src/third_party/` 零改动）。
   - 验证结论：
     - `colcon build --symlink-install --parallel-workers 7` 9/9 包全绿（1.41 s）；
     - 5 个改动 Python 文件 `ament_flake8 --linelength 110` 0 告警；全库 `pytest` **48/48 通过**（1.21 s）；
     - 本地 UDP v0.4.9 实时回环验证通过：与新固件包内 `udp_motor_web_test.py` 帧字节 100% 一致且 `0x1014`~`0x1016` 互解通过，验证 `firmware_homing_busy` 让权门控、5B 精简反馈识别、`calibrated_align` 无 `CMD 17` 柔顺回正、行驶软限位约束 + `/wheel_odom`（`vx=0.301 m/s`）及编码器越界锁零保护，退场零残留进程。
   - **留待实车复核**：若实车使用 1/2 号车不同底盘或重装舵轮联轴器，须先复核并更新 `robot.yaml` 中 `fr/bl` 的 `zero_raw/min_raw/max_raw`；实车架空首测仍须确认驱动轮正反转极性与 EKF 协方差。


---

## 2026-12-12 — 实车直连排障修复：2 号车实测零位校准、免手动回正直驱、启动航向同步与 `panel.py` `SIGHUP` 防僵尸

1. **【改动原因与背景】**
   实车通过网线直连 STM32（`192.168.101.188`，实装固件 `0.4.9+20261210`）进行键盘遥控测试时出现无法驱动。经现场日志、进程与原始 `0x81` 帧逐层溯源，定位到四项实车根因：① 首轮测试中 `robot.yaml` 默认 `require_homing: true`，`stm32_chassis_node` 已收到 `/cmd_vel` 但按门控拦截（尚未调用 `/chassis/home_swerve`）；② 实车 2 号车板端上电回正后实测朝前刻度为 `BL=33933`、`FR=33262`（较 `20261211` 源码常量 `42129 / 41658` 偏移约半圈 `8192`），落在旧软限位 `[34718, 49743]` / `[33924, 48969]` 之外，若直接启用会被越界保护锁零；③ 此前关闭运行 `panel.py` 的终端窗口触发 `SIGHUP`，因 `scripts/panel.py` 仅捕获 `SIGINT`/`SIGTERM`，导致残留 2 组孤儿 `robot.launch.py` 同时绑定 UDP `55151` 争抢板端反馈；④ 底盘重启断链重连时，宿主机 `enp8s0` 因 `flir-gwc-lan` 优先级（100）高于 `配置 1`（0）自动回落至 `192.168.1.105`（已按用户意愿仅恢复当前连接到 `192.168.101.102`，不改动网卡优先级）。

2. **【深层机理】**
   - **实车标定零位与软限位同步（`robot.yaml`、`swerve_kinematics.py`）**：以 2 号车板端回正后的实测朝前位 `FR=33262`、`BL=33933` 为零位基准，保持物理机械行程与 200 刻度安全余量（FR `[25528, 40573]`、BL `[26522, 41547]`，行程均 > 15000 刻度覆盖全 360° 半圈翻转）；按用户确认将 `require_homing` 设为 `false`，实现底层栈启动后即可直接键盘遥控（保留 `/chassis/home_swerve` 随时手动回正与 `firmware_homing_busy` / `ESTOP` / 越界安全门控）。
   - **免手动回正启动航向记忆同步（`chassis_node.py`）**：新增 `_headings_initialized` 状态锚点，节点启动或退出 `ESTOP` / `firmware_homing_busy` 后，在首次进入常规闭环前先用实测 AK60 编码器角初始化 `_solver` 内部航向记忆，确保车轮即使停在非零角度，零速上电时也原地柔顺保持而不突然甩回 `0°`。
   - **面板 `SIGHUP` 优雅收尾（`scripts/panel.py`）**：将 `signal.SIGHUP` 接入 `_shutdown_handler`，确保直接点击关闭终端窗口时同样触发 `manager.stop_all()` 清理受控 ROS 进程组，杜绝多实例争抢 UDP `55151`。

3. **【防范的故障类型】**
   - 防范 2 号车实测零位与旧配置相差半圈导致越界锁死或启动强转 180° 撞击机械限位；
   - 防范 `require_homing: false` 下车轮停在偏角处时零速启动瞬间甩轮；
   - 防范直接关闭 `panel.py` 终端窗口遗留孤儿 `robot.launch.py` 与双 `chassis_node` 并发争抢 STM32 端口；
   - 保持 `ESTOP`、`firmware_homing_busy`、越界锁零及 `0.3 s` 断联急停四道防线完整不削弱。

4. **【影响范围与验证结论】**
   - 修改文件：`src/config/robot.yaml`、`src/driver_control/driver_control/{swerve_kinematics,chassis_node}.py`、`src/driver_control/test/test_swerve_kinematics.py`、`scripts/panel.py`、`docs/adr/0007-stm32-v2-host-swerve-and-wheel-ekf.md`、`README.md`、`docs/HANDOFF.md`。
   - 验证结论：
     - 已清理现场 2 组僵尸 `robot.launch.py` 进程并切回 `enp8s0 = 192.168.101.102/24`（`ping 192.168.101.188` `0.2 ms` 0 丢包）；
     - `colcon build --symlink-install --parallel-workers 7` 9/9 包通过（1.58 s）；`ament_flake8 --linelength 110` 0 告警；全库 `pytest` **49/49 通过**（1.26 s，含零速偏角原位保持回归测试）；
     - 实车 `192.168.101.188` 零速在线联测通过：`stm32_chassis_node` 零告警上线，实测 `/chassis/state` 为 `feedback_fresh: true`、`system_state: "ACTIVE"`、`swerve_online: true`、`steering_in_range: true`、`homed: true`、`ak60_online_ids: [2, 3]`（`compact_ids: [2, 3]`）、`m0601_online_ids: [2, 3]`、`fault: "NONE/NONE"`，`/wheel_odom` 稳定输出（24 帧，`vx=0.0000, vy=0.0000`），测试节点退出零残留。
   - **留待现场实测**：由用户通过 `panel.py`（关闭 `navigation`）启动底层栈与键盘遥控，在架空状态下逐向实测前进/后退/横移/旋转极性与软限位表现；如后续需定位融合，再排查 `ptp4l` 未锁定 STM32（`ptp_locked=0`）原因。


---

## 2026-12-12 — 修复实车重启节点后 AK60 `armed=True, online=False` 永久探测死锁

1. **【改动原因与背景】**
   实车校准零位并设 `require_homing: false` 后，通过 `panel.py` 重新启动底层栈与键盘遥控，发现键盘仍无法控车。现场抓包与 `/chassis/state` 显示 `m0601_online_ids: [2, 3]` 正常但 `ak60_online_ids: []`（`swerve_online: false`）；直接读取单片机原始 `TLV 0x1012` 证实两台 AK60 处于 `online=False, armed=True, hz=0` 的死锁态。

2. **【深层机理】**
   - 溯源固件 `App/Src/motor_business.c:453-455, 501, 519` 定位完整死锁环路：上一轮 `stm32_chassis_node` 发送 `CMD 14` 使能 AK60（置 `motion_armed=1` 且清零板端 `cart_hold`），退出时仅停转 `M0601C` 而未发 `CMD 16` 退 MIT 模式；500 ms 后板端手动刹车结束但 `motion_armed` 仍为 `1`，固件既跳过 300 ms 空闲保活（要求 `motion_armed==0`）又忽略上位机周期下发的 `CMD 18` 探测（同样要求 `motion_armed==0`）；MIT 模式 AK60 无 CAN2 下行帧便不回包，导致 `online_mask` 超时归零且永远无法被 `CMD 18` 唤醒。
   - **双保险根因修复**：
     - 在 `swerve_kinematics.py` 新增纯函数 `build_ak60_wakeup_slots()`：对 `online=False` 且 `armed=True` 的离线轴发送零力矩 `CMD 13`（`ACTION_AK60_ENABLE`，MIT 进模式帧 `{FF..FC}`）立即触发 CAN2 回包破除死锁，对未使能离线轴仍发安全非励磁 `CMD 18`；
     - 在 `chassis_node.py:close()` 退出保护帧中同步补发双轴 `CMD 16`（`ACTION_AK60_DISABLE`），将固件 `motion_armed` 干净复位为 `0` 以恢复固件 300 ms 空闲保活；同时在 `/chassis/state` 增报 `ak60_armed_ids` 便于现场一眼定位同类问题。

3. **【防范的故障类型】**
   - 防范不重启 STM32 直接启停或崩溃重启 `robot.launch.py` 后，AK60 残留 `motion_armed=1` 陷入“上位机等在线、固件拒探测”的永久死锁；
   - 防范上位机发 `CMD 14` 唤醒离线轴可能带来的未知位置突变（`CMD 13` 为纯零力矩进入模式帧，无位置/速度目标）。

4. **【影响范围与验证结论】**
   - 修改文件：`src/driver_control/driver_control/{chassis_protocol,swerve_kinematics,chassis_node}.py`、`src/driver_control/test/test_swerve_kinematics.py`、`docs/HANDOFF.md`。
   - 验证结论：
     - `colcon build --symlink-install --packages-select driver_control` 通过，`ament_flake8 --linelength 110` 0 告警，全库 `pytest` **50/50 通过**（新增 4 场景唤醒死锁回归测试）；
     - 实车 `192.168.101.188` **不重启单片机**直接在 `AK60 #2/#3: online=False, armed=True` 死锁态下通过 `panel.py` 启动底层栈，1 秒内自动恢复为 `ak60_online_ids: [2, 3]`、`ak60_armed_ids: [2, 3]`、`swerve_online: true`、`steering_in_range: true`、`homed: true`，且 `/cmd_vel` 已与打开中的 `teleop_twist_keyboard` 正常连通。


---

## 2026-12-12 — 新增 `chassis.swerve.drive_direction` 驱动极性单源配置并修复 2 号车前后左右全反向

1. **【改动原因与背景】**
   实车键盘遥控打通后，用户现场实测反馈“前后左右刚好是反的”。对照实测零位与固件标定源码定位根因：2 号车板端回正后的朝前刻度为 `BL=33933`、`FR=33262`，相对 `20261211` 固件参考零位 `42129 / 41658` 旋转了约半圈（`8196 / 8396 ≈ 8192 = 180°`）。舵轮整组绕竖直转向轴旋转 180° 后，AK60 转向极性不变（刻度增大仍为顺时针），但 M0601C 轮毂电机滚动极性翻转 180°；原有代码中硬编码 `cmd_rpm = -eff_speed`（对应 `42129/41658` 朝向），导致 `vx`（前后）、`vy`（左右平移）与 `wz`（左右旋转）同时反向。

2. **【深层机理】**
   - 在唯一配置 `src/config/robot.yaml` 的 `chassis.swerve` 下新增无量纲整数参数 `drive_direction`（仅允许 `1` 或 `-1`，2 号车实测设为 `1`），由 `chassis_node.py:_load_swerve_config()` 显式校验并传入 `SwerveConfig`；
   - `swerve_kinematics.py` 的逆运动学下发（`build_control_slots`：`drive_direction * eff_speed`）与正运动学轮速里程计反解（`solve_forward_kinematics`：`drive_direction * fb_speed`）共乘同一极性因子，保证 `/wheel_odom` 与下发指令始终互为精确逆且不破坏 1 号/2 号车差异化标定能力。

3. **【防范的故障类型】**
   - 防范 1/2 号车舵轮标定零位相差半圈或轮毂装反时，必须改代码硬编码正负号导致正/逆运动学极性脱节（污染 `/wheel_odom` 与 EKF 融合）；
   - 防范非法极性配置值（如 `0`、`2` 或布尔值）静默通过导致驱动轮锁零或超速。

4. **【影响范围与验证结论】**
   - 修改文件：`src/config/robot.yaml`、`src/driver_control/driver_control/{swerve_kinematics,chassis_node}.py`、`src/driver_control/test/test_swerve_kinematics.py`、`docs/HANDOFF.md`。
   - 验证结论：
     - `colcon build --symlink-install --packages-select driver_control` 通过（0.61 s）；`ament_flake8 --linelength 110` 0 告警；全库 8 文件 `pytest` **59/59 通过**（1.22 s，新增 `drive_direction ∈ {1, -1}` 正逆运动学双向闭环、下发极性与非法值拦截测试）；
     - 已通过 `panel.py` 热重启实车底层栈，`stm32_chassis_node` 启动日志确认 `drive_direction=1`，`/chassis/state` 实测 `swerve_online: true`、`ak60_online_ids: [2, 3]`、`steering_in_range: true`、`homed: true`、`fault: "NONE/NONE"`，`/cmd_vel` 已直连已打开的 `teleop_twist_keyboard`；待用户架空复测前后（`i/,`）、左右平移（`Shift+J/L`）与左右转向（`j/l`）。


---

## 2026-12-12 — 修复 `scripts/panel.py` 终端关闭 `SIGHUP` 信号处理器自死锁导致 `8080` 端口被僵死进程占满

1. **【改动原因与背景】**
   用户关闭此前打开的控制面板终端窗口后再次双击启动控制面板失败。现场排查发现旧 `panel.py`（PID `21615`）脱离终端变为 `?` 孤儿进程并永久卡死在 `futex_wait_queue`（仅剩主线程、忽略后续 `SIGTERM`），但仍占着 TCP `0.0.0.0:8080`（监听套接字未关闭），导致新面板启动时因 `Address already in use` 立即退出。

2. **【深层机理】**
   - 根因在原 `_shutdown_handler()` 违背异步信号安全约束：在信号处理器内部直接执行 `stopping.set()`、`print(...)` 与 `threading.Thread(target=server.shutdown, daemon=True).start()`；当关闭终端触发 `SIGHUP` 且主线程正处理浏览器高频 `/api/state` 轮询（`ThreadingMixIn.process_request()` 持有 `_active_limbo_lock` 或 PTY 已失效触发 `EIO`）时，信号处理器引发非重入锁自死锁或因 `EIO` 提前中断而锁死 `stopping` 标志，致使 `server.server_close()` 永不执行、端口永不释放。
   - **修复方案**：
     - 将 `_shutdown_handler` 改为纯标志赋值（`received_signal[0] = signum`，零锁、零 I/O、零启线程），主循环改用 `server.timeout = 0.25` + `while received_signal[0] == 0: server.handle_request()`；
     - `PanelHTTPServer` 显式设 `block_on_close = False`，防止客户端长连接线程阻塞停机；
     - 停机日志改走 `_safe_print()`，在 PTY 关闭抛出 `OSError(EIO)` 时将 `sys.stdout` 切至 `os.devnull`，确保 `finally` 完整执行 `manager.stop_all()` 与 `server.server_close()` 且退出码为 `0`（不触发 CPython 退出刷缓冲 `120`）。

3. **【防范的故障类型】**
   - 防范点击关闭终端窗口（`SIGHUP`）时 `panel.py` 自死锁占死 `8080` 端口、导致桌面快捷方式无法再次启动；
   - 防范 `SIGTERM`/`SIGINT` 因信号处理器已置位但未退出而被永久忽略，以及客户端慢连接阻塞 `server_close()`。

4. **【影响范围与验证结论】**
   - 修改文件：`scripts/panel.py`、`scripts/test_panel.py`、`docs/HANDOFF.md`。
   - 验证结论：
     - 已清理僵死进程 PID `21615`，确认 TCP `8080` 端口空闲且无残留 ROS/遥控进程；
     - `ament_flake8 --linelength 110 scripts/test_panel.py` 0 告警，`python3 -m py_compile scripts/panel.py` 通过；
     - 全库 8 文件 `pytest` **60/60 通过**（新增真实 PTY 控制终端 + 50 Hz `/api/state` 并发轮询下关闭 PTY 主端触发 `SIGHUP` 回归测试，连续 5 轮均在 `0.33 s` 内以退出码 `0` 退出并立即释放端口）。


---

## 2026-12-13 — 将 `scripts/panel.py` 改造为独立桌面窗口（`Gtk3 + WebKit2`），移除网页端与 `8080` 对外端口暴露

1. **【改动原因与背景】**
   用户在桌面端使用 `scripts/panel.py` 时，原浏览器标签页形态与 `overhead_gt` 等外部插件网页以及常规浏览网页混在同一 Firefox 窗口中，切换不便。经设计确认：仅改造 `gwc2027` 本体控制面板（不改动 `scripts/udp_motor_web.py` 与外部插件包），以 Ubuntu 22.04 原生系统库 `Gtk3 + WebKit2` 封装为独立桌面应用窗口，彻底移除对外网页/局域网访问与无图形 Web 降级模式。

2. **【深层机理】**
   - **独立原生窗口 + 零外部端口（`scripts/panel.py`）**：基于 `Gtk.Application(application_id="org.gwc2027.panel")` 与 `WebKit2.WebView` 直接渲染原有前端界面，底层仅在主实例 `startup` 时监听进程内 `127.0.0.1:0` 随机临时回环口，彻底删除 `--host`、`--port`、`--no-browser`、`webbrowser` 与 `detect_lan_urls()`，不再占用对外 `8080` 端口；设置 `WEBKIT_DISABLE_DMABUF_RENDERER=1` 与 `HardwareAccelerationPolicy.NEVER` 规避 Intel/NVIDIA 混合显卡 X11 合成白屏。
   - **单实例防重开与安全关窗**：二次双击桌面快捷方式由 `Gtk.Application` 自动置顶聚焦已有窗口而不重复启动；关闭窗口（`delete-event`）时通过 `ServiceManager.running_service_labels()` 检查运行中服务，若有运行服务先弹原生确认框防误关，确认后先隐藏窗口（避免等待 ROS/录包落盘时触发 GNOME“未响应”提示）再由 `shutdown` 钩子执行 `manager.stop_all()` 与回环服务清理；`SIGINT`/`SIGTERM`/`SIGHUP` 经 `GLib.unix_signal_add` 异步安全接入主循环退出。
   - **无终端桌面快捷方式与显式依赖登记**：`render_desktop_entry()` / `install_desktop_shortcut()` 改为 `Terminal=false`、`Icon=applications-engineering`、`StartupWMClass=gwc2027-panel`；将 3 个系统 apt 包（`python3-gi`、`gir1.2-gtk-3.0`、`gir1.2-webkit2-4.0`，零 pip、不碰 `numpy 1.x`）登记至 `scripts/setup_env.sh` 与 `README.md`，无 `DISPLAY` 或缺库时显式报错非零退出并打印安装/SSH 命令行指引。

3. **【防范的故障类型】**
   - 防范本体控制面板与浏览器标签页/插件网页混叠导致误切或误关标签页；
   - 防范误点窗口关闭按钮无提示直接停掉正在运行的底盘/导航/录包进程，以及重复双击桌面图标启动多实例争抢 ROS/STM32 资源；
   - 防范对外监听 `0.0.0.0:8080` 造成局域网误操作或端口冲突，以及 NVIDIA X11 下 WebKit2 DMA-BUF 白屏。

4. **【影响范围与验证结论】**
   - 修改文件：`scripts/panel.py`、`scripts/test_panel.py`、`scripts/setup_env.sh`、`README.md`、`docs/PLUGIN_GUIDE.md`、`docs/HANDOFF.md`；已重新执行 `python3 scripts/panel.py --install-desktop` 更新用户桌面与菜单快捷方式。
   - 验证结论：
     - `bash -n scripts/setup_env.sh`、`python3 -m py_compile scripts/panel.py`、`ament_flake8 --linelength 110 scripts/test_panel.py` 全部通过 0 告警；
     - 全库 8 文件 `pytest` **62/62 通过**（2.55 s，覆盖 `running_service_labels`、`.desktop` 无终端与 `StartupWMClass` 生成、无 `DISPLAY` 显式报错、真机 `Gtk3 + WebKit2` 启动不占 `8080` 且 `SIGTERM` 退出码 `0`）；
     - 真机双实例实测验证：首实例仅监听 `127.0.0.1:<随机端口>`（零 `0.0.0.0`、零 `:8080`）、二次启动 `0.08 s` 返回 `0` 置顶聚焦且首实例持续存活、`SIGTERM` 退出码 `0` 且 `stderr` 为空。


---

## 2026-12-13 — 适配单片机新固件 PTP 时间同步与稳定 200 Hz IMU 输出，清理搭建期协作规则

1. **【改动原因与背景】**
   单片机底层固件完成时间同步（PTP）打通并稳定输出 200 Hz IMU 数据，同时项目已结束初期“手动搭建教学”阶段。源码自查与宿主机实测发现三处工程缺口：① `scripts/run_ptp.sh` 的 `network_interface: auto` 仅统计全部物理有线网卡数量，在本机存在板载 `enp8s0`（DOWN，支持 `TX_SOFTWARE`）与 USB 网卡 `enx00242788029e`（UP，内核 `ETHTOOL_GET_TS_INFO` 实测缺少 `TX_SOFTWARE`）双有线口时直接报错或选中不支持 PTP 时间戳的 USB 网卡导致 `ptp4l` 崩溃；且 `src/config/robot.yaml` 中 `ptp.enabled` 仍为 `false`；② `stm32_imu_node` 在 200 Hz 下存在浅队列偏小（`depth=10` 仅缓冲 50 ms）、每帧调用 `rclpy.spin_once` 增加循环抖动、缺少时间戳单调性防倒退拦截（上游 `fast_LIMO` `Localizer.cpp:721` 不拦截 `dt < 0`）以及缺少实测频率与 `sequence` 丢帧统计；③ `AGENTS.md` 仍保留搭建期“手动构建与教学协作边界”节，阻碍日常迭代编辑。

2. **【深层机理】**
   - **PTP 网卡能力与链路联合探测（`scripts/run_ptp.sh`、`src/config/robot.yaml`）**：在 `run_ptp.sh` 中用 Python 标准库 `fcntl.ioctl(SIOCETHTOOL, ETHTOOL_GET_TS_INFO)` 核验网卡 `SOF_TIMESTAMPING_{TX,RX}_{SOFTWARE,HARDWARE}` 能力，结合 `operstate=up` 优先选中唯一支持目标 PTP 模式且已连通的有线网卡；若选中或显式配置的网卡不支持所选模式（如缺少 `TX_SOFTWARE` 的 USB 网卡），立即输出可操作中文诊断并退出（避免 bash `mapfile` 空数组继续报错）；`robot.yaml` 将 `ptp.enabled` 默认置为 `true`。
   - **200 Hz IMU 边界守卫与低抖动收发（`imu_protocol.py`、`imu_node.py`）**：在零 ROS 依赖的 `imu_protocol.py` 中新增 `ImuStreamGuard`，在发布边界强制要求 `stamp_epoch` 严格递增（拒绝重复或倒退时间戳防止 `dt <= 0` 进入 `fast_LIMO`），并基于 uint32 半空间差值统计 `sequence` 丢帧（跨 32 位回绕准确计数且防止 MCU 重启序号归零误算）；`imu_node.py` 将浅队列深度提升至 `IMU_QOS_DEPTH=50`（200 Hz 下提供 250 ms 抖动余量）、将 `rclpy.spin_once` 节流至 `ROS_SPIN_INTERVAL=0.05`（20 Hz）降低主循环抖动，并在周期 PTP 日志中一并输出 `rate(Hz)`、`drop` 与 `non_mono` 指标。
   - **架构最小化与规则精简（`AGENTS.md`、`docs/ARCHITECTURE.md`）**：按 `/grill-with-docs` 确认保持 `ekf_filter_node` 两路融合（不重复接入 `/imu` 防双计）与 `lio_odom_bridge` 原样零改动；删除 `AGENTS.md` 搭建期「手动构建与教学协作边界」节，保留架构红线与配置/排错铁律。

3. **【防范的故障类型】**
   - 防范宿主机同时插着板载网卡与 USB 网卡时 `network_interface: auto` 误拒或误选不支持 `TX_SOFTWARE` 的 USB 网卡导致 `ptp4l` 启动失败；
   - 防范 UDP 乱序/重复包携带非正 `dt` 注入上游 `fast_LIMO` iKFoM 导致滤波状态发散；
   - 防范 200 Hz IMU 在录包或 GC 短暂卡顿时因 `depth=10`（50 ms）丢帧及无丢帧/频率可观测性；
   - 防范 MCU 重启重置 `sample_seq` 时丢帧计数器溢出误报。

4. **【影响范围与验证结论】**
   - 修改文件：`AGENTS.md`、`scripts/run_ptp.sh`、`src/config/robot.yaml`、`src/driver_control/driver_control/{imu_protocol,imu_node}.py`、`src/driver_control/test/test_imu_protocol.py`、`docs/ARCHITECTURE.md`、`docs/HANDOFF.md`。
   - 验证结论：
     - `bash -n scripts/run_ptp.sh` 通过；本机实测准确识别 `物理有线=['enp8s0', 'enx00242788029e']`、`UP=['enx00242788029e']`、`支持 software PTP=['enp8s0']` 并给出明确中文排错提示且非零退出；
     - `colcon build --symlink-install --packages-select driver_control` 通过（0.69 s）；3 个改动 Python 文件 `ament_flake8 --linelength 110` 0 告警；
     - 全库 8 文件 `pytest` **64/64 通过**（2.71 s，新增单调时间戳拦截、序列号丢帧、uint32 回绕与 MCU 重启重置回归测试）；
     - 200 Hz UDP 本地实跑 `stm32_imu_node` 回环验证通过：准确拦截注入的倒退时间戳告警（`non_mono=1`）、精准检出跳号（`drop=1`）并输出实时频率与 PTP 统计，`SIGINT` 退出码 `0` 零残留。
   - **留待上车实测**：实车需将网线接至支持 `TX_SOFTWARE` 的板载网口（如 `enp8s0`，避开当前无 `TX_SOFTWARE` 的 USB 网卡 `enx00242788029e`），首次联车抓包核对 STM32 IMU 与 RSBP 雷达是否存在 TAI/UTC 37 秒差值，并录包标定 `robot.urdf.xacro` 外参与 `fast_limo_*.yaml` 噪声协方差。


---

## 2026-12-13 — 烧录修复版 F407 PTP 固件实测锁定 200 Hz IMU，并落地双舵轮余弦缩放、反向抵消与二阶离散化控制升级

1. **【改动原因与背景】**
   实车连接 `enp8s0` 验收 `0.4.9+20261213` 固件时发现标准 `ptp4l` 组播 `224.0.1.129` 经路由器无法锁定 STM32，且单播测试因 `TimestampAll=DISABLE` 导致 `t2=0` 收敛至 `2 × host_time`。按固件双板开发规范在 `/home/cst/F407_ethctl_v0.4.9_20261213_imu200_source/App/Src/ptp_slave.c` 完成最小修复并 OTA 刷板实测通过；同时将双对角舵轮三项进阶控制技巧（余弦速度缩放、原地近等距反向旋转抵消搓胎、SE(2) 二阶离散化补偿）与 Epson M-G354 实测对角协方差落地至 `driver_control`。

2. **【深层机理】**
   - **固件 PTP 组播与全帧 RX 硬件打戳（外置源码 `App/Src/ptp_slave.c`）**：开启 MAC 组播放行（F407 `ETH_MACFFR_PAM` / H750 `ETH_MACPFR_PM`）并每 5 s 在未锁定时主动刷新 `224.0.1.129` IGMP 入组，避免路由器 IGMP 监听丢弃 PTP 组播；开启 `config.TimestampAll = ENABLE` 并在 `ptp_slave_capture_rx_frame` 拒收 `(0, 0)` 未打戳帧，确保组播/单播 Sync 均获真实硬件 `t2`。
   - **双对角舵轮进阶控制（`swerve_kinematics.py`、`chassis_node.py`、`robot.yaml`）**：
     - 新增 `discretize_velocity()` 执行 SE(2) 闭式二阶离散化（`chassis_node` 按 `tx_interval` 传入），抑制边平移边自旋画弧畸变；
     - 在 `build_control_slots()` 内保留有界软限位半圈翻转，新增联合双轮择优 `_select_steering_pair()`：总行程最短优先，在 `±90°` 等近等距转向（`<= 200` 刻度容差）时优先选择反向旋转以抵消整车搓胎扭矩；
     - 在航向截止门限（`heading_tolerance: 0.61` ≈ `35°`）内对双轮统一乘以 `min(cos(err_fr), cos(err_bl))` 余弦缩放，保持双轮速度比例不变的同时消除转舵滞后侧滑，超门限仍严格锁零。
   - **G354 IMU 实测对角协方差（`imu_node.py`）**：按静置 200 Hz 实测噪声（陀螺 `std ≈ 0.00045 rad/s`、加计 `std ≈ 0.0033 m/s²`）填入保守正定对角协方差（`1e-5` / `1e-3`），消除 `sensor_msgs/Imu` 零协方差隐患。

3. **【防范的故障类型】**
   - 防范路由器 IGMP 监听老化导致 `ptp4l` 组播 Sync 无法触达 STM32，以及未打戳帧注入 `t2=0` 引发 `ptp_epoch` 漂移至 `2 × host_time`；
   - 防范双舵轮转舵滞后时硬发满速引发侧滑偏轨、原地 ±90° 同向转舵搓胎拧歪车身及边平移边自旋的离散周期画弧偏移；
   - 防范 `/imu` 协方差全零影响下游滤波消费。

4. **【影响范围与验证结论】**
   - 修改文件（`gwc2027` 本体）：`src/driver_control/driver_control/{swerve_kinematics,chassis_node,imu_node}.py`、`src/driver_control/test/test_swerve_kinematics.py`、`src/config/robot.yaml`、`docs/HANDOFF.md`（外置固件源码：`/home/cst/F407_ethctl_v0.4.9_20261213_imu200_source/App/Src/ptp_slave.c`）。
   - 验证结论：
     - 外置固件基线复现原 SHA-256 一致，修改后 0 警告编译（RAM +0 B，FLASH +112 B）并 UDP OTA 成功刷入 `192.168.101.188`（`CRC32=0xE7DEBA14`）；
     - 实车 `enp8s0` + `ptp4l -S` 组播联测一次通关：`ptp4l` 进 MASTER 后 `0.4 s` 即锁定 STM32，连续 1201 帧 `/imu` 实测 **`rate=200.00 Hz`、`drop=0`、`non_mono=0`、`timing=drdy_capture`、`imu_dt=5.000 ± 0.001 ms`（`std=0.000 ms`）、`host_now - imu_ptp = 1.98 ms (std=0.39 ms)`**，确认零 37 s 偏移；
     - `colcon build --symlink-install --packages-select driver_control` 通过（0.61 s）；4 文件 `ament_flake8 --linelength 110` 0 告警；全库 8 文件 `pytest` **65/65 通过**（2.59 s，含余弦缩放、反向抵消与 SE(2) 二阶补偿回归测试）。


---

## 2026-12-14 — 打通 USB 千兆网卡 `ptpd` 授时、刷入无自动复位固件并完成基于外部真值系统（`overhead_gt`）的双舵轮运动学标定与 L2 解算优化

1. **【改动原因与背景】**
   进入顶置外部真值系统（`overhead_gt`，FLIR 相机 25 Hz 需约 630 Mbps）与 STM32 经路由器同网段联调阶段，遇到三项实车刚需：① 板载网口仅协商百兆而 USB 千兆网卡 `enx00242788029e`（`RTL8153 / r8152` 驱动，实测 `1000 Mbps`）缺少内核 `SOF_TIMESTAMPING_TX_SOFTWARE`，导致 `ptp4l -S` 拒跑；② 新烧录固件 `F407_ethctl_v0.4.9_20261214_视觉试验台_无自动复位.bin`（`129,660 B`, `CRC32=0x4222D416`）移除板端开机复位，需由上位机接管启动柔顺复位至视觉测得的最优直行舵机朝向；③ 此前落地的双舵轮运动学参数仍为标称初值，首轮外部真值与 200 Hz IMU 联合基线测验暴露出四项核心误差：IMU `gyro_scale: 0.016` 导致 360° 旋转积分出 `726°`（偏大 `2.016×`）、前后直行偏航 `-5.6°/+6.5°`（横偏 `3.3~4.1 cm`）、有效轮径偏小约 `4.1%`、常规驱动大角度换向一步满力矩下发导致 `BL` 过冲触及软限位保护以及 `±90°` 线束回弹产生 `15~28 counts` 稳态垂头。

2. **【深层机理】**
   - **USB 千兆网卡 `ptpd` 托管（`scripts/setup_env.sh`、`scripts/run_ptp.sh`）**：`ptpd 2.3.1` 在源码中硬检查 `geteuid()==0` 无法仅靠 `setcap` 运行；`setup_env.sh` 幂等安装 Ubuntu 官方 `apt` 包 `ptpd`、受控 systemd 模板 `gwc2027-ptpd@.service`（`masteronly`、UDPv4 组播 `224.0.1.129`、E2E、`log_sync_interval=-3`、`utc_offset=0`）与仅限 `restart/stop` 该模板的最小 sudoers（修复热缓存漏写判定）；`run_ptp.sh` 按 `ETHTOOL_GET_TS_INFO` 自动路由：支持 `TX_SOFTWARE` 优先 `ptp4l`，缺失时由普通用户进程托管 `gwc2027-ptpd@<iface>.service` 并在 `SIGINT`/`SIGTERM` 时零孤儿回收。
   - **L2 运动学解算与遥测增强（`swerve_kinematics.py`、`chassis_node.py`）**：
     - 在 `SwerveInverseSolver.build_control_slots()` 新增常规驱动单周期位置限步超前约束（`STEER_MAX_STEP=900`），避免 `90°~175°` 换向大阶跃在较高 `kp` 下过冲撞出软限位，同时保持到位门控按最终目标评估；
     - 新增小范围抗饱和舵角积分偏置（仅在进入目标 `±400 counts` 内启用、`STEER_TRIM_GAIN=0.15`、硬限幅 `±120 counts`、换向自动清零），彻底消除穿轴线束回弹与静摩擦造成的 MIT 稳态垂头；
     - 在 `/chassis/state` JSON 增补 `fr/bl` 实测与指令舵角刻度及驱动轮转速 8 项轻量遥测（向后 100% 兼容）。
   - **L1 外部真值闭环标定与主机接管复位（`robot.yaml`、`AGENTS.md`、`ADR-0007`、`ARCHITECTURE.md`）**：
     - 经 5 轮 PTP 锁相自动测验（第 4/5 轮采用 `-0.45 → +0.50 m` 对称穿越中心 `0.95 m` 四向直线 + `±360°` 原地正反转 + 阶跃系统辨识，其中第 5 轮人工理线消除网线拖曳，两轮独立拟合一致性达 FR `1 count` / BL `2 counts` / 轮径 `0.08 mm`），最终定稿回写唯一配置：`fr_zero_raw=33196`、`bl_zero_raw=34000`、`wheel_diameter=0.0791`、`wheelbase_x=0.3365`、`track_y=0.2448`、`kp=150`、`kd=600`、`heading_tolerance=0.21`（约 `12°`）、`imu.gyro_scale=0.00794`；
     - 开启 `auto_home_on_start: true` 与 `require_homing: true` 由上位机接管无自动复位固件的开机柔顺回正；同步在 `AGENTS.md`、`robot.yaml` 与 `test_panel.py` 明确登记当前测试车无固定车号。

3. **【防范的故障类型】**
   - 防范 USB 千兆网卡无法启动 `ptp4l` 迫使回退百兆网口导致 FLIR 顶置相机降频丢帧，以及 `ptpd` 直接 `sudo` 启动遗留 root 孤儿进程；
   - 防范 `imu.gyro_scale` 2 倍标度错误在后续 FAST-LIMO 联调中导致航向积分直接发散；
   - 防范无自动复位固件启动后车轮停在随机偏角直接驱动，以及常规驱动大角度换向一步满力矩过冲撞击无滑环硬止挡；
   - 防范穿轴线束大转角回弹在横移时引入差模静差导致轨迹持续弯弧。

4. **【影响范围与验证结论】**
   - 修改文件：`AGENTS.md`、`scripts/setup_env.sh`、`scripts/run_ptp.sh`、`scripts/test_panel.py`、`src/config/robot.yaml`、`src/driver_control/driver_control/{swerve_kinematics,chassis_node}.py`、`src/driver_control/test/test_swerve_kinematics.py`、`docs/adr/0007-stm32-v2-host-swerve-and-wheel-ekf.md`、`docs/ARCHITECTURE.md`、`docs/HANDOFF.md`。
   - 实车联测结论（总耗时 ~23 min，零故障）：
     - **OTA 与双端 PTP**：`v0.4.9+20261214` 刷板校验通过（`CRC32=0x4222D416`）；USB 千兆网卡 `ptpd` 同步锁定 FLIR 相机（`25.0 Hz, ptp_status=Slave`）与 STM32 200 Hz `/imu`（`host_now - imu_ptp = 1.30 ± 0.087 ms`, `drop=0`, `non_mono=0`, 零 37 s 偏移）；
     - **冷启动自动复位**：重启 `stm32_chassis_node` 后 `1.2 s` 完成 `calibrated_align`，实测 `fr_pos_raw=33203/33203`、`bl_pos_raw=33987/33987`（**0 刻度误差**）；
     - **前后精度对比（第 4 轮 `0.95 m` 终验 vs 第 0 轮 `0.65 m` 基线）**：
       - 前进 `0.30 m/s`：横偏 `4.06 cm → 0.63 cm`，航向漂移 `-5.60° → +0.05°`，曲率 `-0.146 → -0.0005 rad/m`；
       - 后退 `0.30 m/s`：横偏 `2.83 cm → 0.38 cm`，航向漂移 `+6.47° → +1.25°`，`gt/odom` 误差 `-0.7%`；
       - 四组 `±360°` 原地转向（`0.6 / 1.2 rad/s`）：`odom/gt` 从 `1.027~1.101` 收敛至 **`0.9970~1.0032`（< 0.35%）**，旋转中心漂移 **`0.94~1.02 cm`**；
       - 低速 `0.05 m/s`：横偏 `0.26 cm`，航向漂移 `+0.37°`；系统辨识前向阶跃 `tau ≈ 300~315 ms`、`T63 ≈ 774~908 ms`（主要来自 M0601C 内部 ~26 RPM/s 加速斜坡）；复合边平移边自旋零过冲、零越界通过。
     - **固件侧留待协同修复项**：实测发现外部编译的 `v0.4.9+20261214` 固件未合入 2026-12-13 的 5 s IGMP 定时刷新补丁，在路由器 IGMP 监听老化（开机约 250 s）后 STM32 PTP 会脱锁（FLIR 相机不受影响）；建议在下一版固件补回 5 s IGMP 入组刷新后再做 `gyro_scale=0.00794` 复核与 FAST-LIMO 联调。
   - 离线验证门禁：`bash -n`、`colcon build --symlink-install --parallel-workers 7`（9/9 包）、改动 Python 文件 `ament_flake8 --linelength 110` 0 告警、全库 8 文件 `pytest` **67/67 通过**，退场零残留进程。
