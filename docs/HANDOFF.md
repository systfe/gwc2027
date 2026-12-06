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
