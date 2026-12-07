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
