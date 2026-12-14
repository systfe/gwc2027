# 步 5 主定位选型 FAST-LIMO、暂不启用先验重定位与 `/imu` QoS 权衡

在 3.1×2.6 m 固定发车点的室内赛场中，选定唯一主定位算法为上游 `fast_LIMO`（`tag: ros2-v2.1.0`），暂不融合轮速里程计，暂不引入先验点云重定位；`nav` 模式显式读取 `src/config/fields/<field>.yaml` 的 `start_pose` 发布 `map -> odom`，`fast_LIMO` 发布 `odom -> base_link` 与 `/odom`；同时将 `/imu` 发布端 QoS 收口为 `RELIABLE`（`depth=10, VOLATILE`）。

## Considered Options

- **引入 `fast_LIMO` `ros2-humble-relocation` 分支或 `small_gicp_relocalization`**：前者强依赖 apt 中不存在的 `nano_gicp` / `KISS-Matcher` / `ROBIN` 且旧队手改了 9 个文件；后者在对称货架小场地容易出现 GICP 误配准跳变，旧代码最终被迫靠 `gicp_lock_to_start_pose=True` 锁死起点变成伪重定位。
- **保留 `/imu` 为 `BEST_EFFORT` 并新增 QoS 转发节点或修改上游 `fast_LIMO` 源码**：前者增加多余转发节点与延迟，后者破坏 `src/third_party/` 上游源码零修改红线。
- **融合轮速里程计**：步 3 源码核查证实 STM32 UDP 协议完全单向，无编码器回传字段，当前无物理数据来源。

## Consequences

- **极简可复现**：`fast_LIMO` `ros2-v2.1.0` 仅依赖本机已有 apt 包（PCL / Eigen3 / OpenMP），`src/third_party/` 零改动；传感器外参由 `localization.launch.py` 在启动时从 `src/config/description/robot.urdf.xacro` 单源提取注入，杜绝外参漂移。
- **QoS 兼容且无额外开销**：`stm32_imu_node` 以浅队列 `RELIABLE + VOLATILE` 发布 `/imu`（与 `rslidar_sdk` 一致），单机 CycloneDDS 下无丢包重传阻塞，同时兼容 `fast_LIMO`（`RELIABLE` 订阅）与 RViz 等 `BEST_EFFORT` 订阅者。
- **上游细节记录**：`fast_LIMO` `ros2-v2.1.0` 发布的 TF 严格遵循配置的 `odom -> base_link`，但内部 `fromLimoToROS()` 将里程计消息 `header.frame_id` 硬编码为 `"map"`；下游 Nav2 依据 TF 树 `map -> odom -> base_link` 与里程计速度工作，不受影响。
- **实车升级门禁**：实车到位后须量化实测静止 10 分钟漂移、绕场闭环误差与快转抗发散三项指标；若长时漂移超出比赛容差（或赛制改为任意点发车），再按需引入真实先验重定位替换 `map_to_odom_broadcaster` 节点即可，对 LIO 与上层零侵入。
- **后续修订（见 `ADR-0007`）**：STM32 v2 固件新增 200 Hz M0601C/AK60 反馈回传后，已启用 `lio_odom_bridge` + `robot_localization` `ekf_node` 融合 `fast_LIMO` 位姿与 `/wheel_odom` 速度；`fast_LIMO` 关闭自身 TF 发布（`frames.tf_pub: false`），`/odom` 与 `odom -> base_link` 移交 `ekf_filter_node` 唯一发布。
