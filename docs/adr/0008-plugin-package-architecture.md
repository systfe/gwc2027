# 通用插件包解耦架构与独立启停原则

在 [0004-simulation-as-decoupled-plugin.md](0004-simulation-as-decoupled-plugin.md) 确立仿真解耦原则后，项目已出现首个真实外部工具（顶置真值系统 `overhead_gt`），后续还将演进仿真插件及潜在的上层编排工具。我们决定将所有此类可选扩展统一收口为**插件包**架构：每个插件包默认独立存放于项目外（严禁放入 `gwc2027/src/`）、自行独立启停，仅通过标准 ROS 2 话题/Action/Service、HTTP 接口及单向只读配置与本体协同；`gwc2027` 本体不内置插件发现器或托管启动器，也不引入任何插件依赖或分支，确保任意插件包增删对本体构建、测试与实车启动 100% 零影响。

## Considered Options

- **在 `scripts/panel.py` 或 `bringup` 中内置插件清单扫描与托管启停**：虽能把外部工具收进同一网页，但会在本体引入额外进程状态机与清单协议维护负担；实际插件数量少且运行形态各异（纯 Python Web 工具、独立 ROS 2 工作区包、远程观测工具），独立启动更轻且彻底避免反向耦合。
- **在 `gwc2027/src/` 内放可选 ROS 2 包并用 `COLCON_IGNORE` 或构建参数隔离**：容易在执行 `scripts/setup_env.sh`（`rosdep install --from-paths src`）或根目录 `colcon build` 时意外扫描进无关重型依赖，违背纯宿主机精简安装铁律。
- **采用 ROS 2 `pluginlib` 进程内动态插件**：强绑定 C++ ABI 与单一进程生命周期，插件异常会直接拖垮车载核心节点，且无法兼容 `overhead_gt` 这类非 ROS 独立进程。

## Consequences

- `gwc2027` 本体源码树、依赖清单、`robot.launch.py` 与 `panel.py` 在有无插件包时保持完全一致，删掉任意插件包均无需改本体一行代码。
- 跨插件协同的正确性由明确的单向契约（详见 [docs/PLUGIN_GUIDE.md](../PLUGIN_GUIDE.md)）保障：各插件包须自行声明 `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`、遵守宿主机端口/PTP/REP-105 TF 避让红线、大带宽调试话题按需发布，并负责自身优雅退场与运行时安全互斥。
