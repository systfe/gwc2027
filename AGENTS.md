---
description: gwc2027 购物车 ROS2 项目的架构红线与配置版本化约定
---

# gwc2027 项目协作与架构规则

在本仓库（`/home/cst/gwc2027`）内进行任何设计、教学、审查、排错或编码时，必须严格遵守以下规则，并同步落实全局 `engineering-standards` 守则（变更前溯源、无量纲后缀命名、零别名、显式错误处理、意图驱动中文注释、单一真值源、最小作用域内聚与四要素留痕）。

## 1. 目录与模块正交架构红线

- **`src/` 内的普通目录（非 ROS 包）**：
  - `src/config/`：全库静态配置与外参总入口，包含唯一运行配置 `src/config/robot.yaml`、场地配置 `src/config/fields/`、车身模型与外参唯一真值源 `src/config/description/`（URDF、RViz），以及子目录 `src/config/interfaces/`（仅该子目录为 `ament_cmake`，用于 `rosidl` 生成自定义 msg/srv）。
  - `src/robot_control/`：开发者自由编写的 Python 比赛总控与双车协同区。**保持为普通 Python 文件夹直接启动，禁止强行包装成 `ament_python` 或 `launch.py`；在用户明确指明其内部结构前保持空壳状态，禁止擅自预设子文件**。
- **`src/` 内的标准 ROS2 运行包（仅 5 个自研包 + 第三方隔离区）**：
  - `src/driver_control`（`ament_python`）：本车硬件接口（IMU、底盘 `/cmd_vel` 下发含超时急停、通用舵机透传通道）与**手动键盘控制程序**。
  - `src/localization`（`ament_cmake`）：主定位算法配置与 launch（不含第三方算法源码）。
  - `src/navigation`（`ament_cmake`）：Nav2 配置、Costmap 与控制器（唯一连续 `/cmd_vel` 导航发布者）。
  - `src/vision`（`ament_python`）：相机接入与视觉识别（推理设备遵循 `auto` 自动选 CUDA/CPU）。
  - `src/bringup`（`ament_python`）：唯一顶层启动入口 `robot.launch.py` 与运行录包入口（**严禁包含业务逻辑**）。
  - `src/third_party/`：经 `deps.repos` 拉取的最小外部源码（如 `rslidar_sdk`、主 LIO），不修改其源码，不纳入本库提交。
- **同构双车（1 号车 / 2 号车）与唯一雷达**：2026/2027 为硬件同构伸缩臂双车，唯一雷达为速腾 `RSBP` 32 线。严禁引入 2025 遗留（MoveIt2、`ubtscara`、`uros`、`livox_ros_driver2`、`pb_rmsimulation` 及多套并存定位包）。**当前阶段测试用车无固定车号，不区分 1/2 号车，`robot.yaml` 中的 `robot_id` 仅作占位字段，后续调试与标定禁止再向用户询问车号。**
- **薄通道原则（保住 Python 自由度）**：
  - `driver_control` 对舵机只提供通用指令透传通道，**禁止写死舵机数量、编号映射或固定业务动作**；
  - 双车协同通信只保留自由可扩展方式，**禁止在底层 ROS 接口写死业务协同字段**。
- **插件包即插即拔原则**：仿真、外部真值（如 `overhead_gt`）及潜在上层编排工具等所有**插件包**必须独立于本体（默认外置、严禁放入 `src/`）且自行独立启停，添加或删除对本体构建、测试与启动零影响；禁止向本体代码、`panel.py` 或 `bringup` launch 侵入插件管理或仿真分支；开发与评审插件包必须遵循 `docs/PLUGIN_GUIDE.md` 与 `docs/adr/0008-plugin-package-architecture.md`。

## 2. 配置、依赖与排错铁律

- **纯宿主机原生精简安装**：不引入 Docker；第三方依赖优先 `apt` / `rosdep`，极少数源码包用 `deps.repos` 锁版本。
- **唯一配置且直接入 Git**：`src/config/robot.yaml` 为全库唯一运行配置且直接纳入 Git 管理；**严禁创建 `robot.example.yaml` 等影子模板文件，严禁将任何配置文件加入 `.gitignore`**，防止调车改动丢失。
- **零硬编码与自动适配**：全库禁止 `/home/<user>/...` 绝对路径、硬编码网卡名（如 `enp8s0`）或无降级强绑独显 CUDA；网卡与推理设备默认 `auto` 自动探测。
- **先留证后排错**：优先使用一键运行录包工具（`rosbag` + 节点终端日志 + 运行配置与状态快照）离线复盘；不为尚未在实车出现的故障提前过度设计复杂自检工具。
- **文档与代码零漂移**：架构变更同步 `docs/ARCHITECTURE.md`，术语同步 `GLOSSARY.md`，难逆转权衡记入 `docs/adr/`，实测改动按四要素追加到 `docs/HANDOFF.md`。
