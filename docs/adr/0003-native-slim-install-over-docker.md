# 采用纯宿主机原生精简安装而非 Docker

旧项目编译耗时超 1 小时且频繁报错的根因是 34 个包混杂了大量无用源码（`gtsam`、`livox_ros_driver2`、`pb_rmsimulation`、`ubtscara`、`uros`、5 套定位包），而非宿主机本身不可控。因本项目同时承担“边手动构建边学习 ROS2 导航”的目标，我们选择在 Ubuntu 22.04 + ROS2 Humble 宿主机上采用原生精简安装：第三方二进制依赖一律走 `apt` / `rosdep`，极少数必须源码编译的包（`rslidar_sdk`、唯一选定的主 LIO）通过 `deps.repos` 锁版本并隔离在 `src/third_party/`，配套幂等脚本 `scripts/setup_env.sh`。

## Considered Options

- **Docker 镜像封装 C++ 底座 + 宿主机挂载业务代码**：跨机环境一致性强，但在学习与实车调试阶段会增加一层网络（PTP/多播）、GPU/RViz 图形转发与 USB 串口透传的排查心智负担。

## Consequences

- 网卡、PTP 时间同步、USB 相机与 RViz 渲染完全透明直观，利于深入学习导航原理与现场排错。
- 必须严格守住依赖准入门槛，禁止把未验证的庞大 C++ 库随手塞进 `src/`，确保全新机器从零部署控制在 10 分钟内。
