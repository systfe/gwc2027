# 0007：STM32 v2 固件解耦、上位机双轮舵轮解算与轮速 EKF 融合

STM32 控制板升级为 v2 TLV 协议并完全解耦（不再内置舵轮运动学解算与找零逻辑）后，全栈作出四项配套架构决策：

1. **上位机接管双轮对角舵轮运动学、软限位保护、回正与反馈解码**：`driver_control/stm32_chassis_node` 以 50 Hz 下发 114 字节 v2 命令帧（必含 `TLV 0x0001` 与严格零填充 80 字节 `TLV 0x0002`），以 200 Hz 非阻塞抽干接收 `0x81` 回传帧（含 v0.4.9 新增 `TLV 0x1014`~`0x1016` 及 `action_status.flags & 0x02` 板端找零忙标志），实现带软限位半圈等价翻转的双轮对角舵轮逆解（`CMD 14 + CMD 51`，具体车号标定零位与软限位统一维护在唯一真值 `src/config/robot.yaml`）、绝对编码器柔顺回正（`homing_mode: calibrated_align`，兼容实车 AK60 5 字节精简反馈且绝不发 `CMD 17` 覆写标定零点；`stall_current` 模式遇精简反馈自动拒跑）、正解推算 `/wheel_odom`（`nav_msgs/Odometry`）及 `/chassis/state`（`std_msgs/String` JSON）；对外提供 `std_srvs/Trigger` 服务 `/chassis/home_swerve`、`/chassis/emergency_stop`（独占单槽 `CMD 60`）与 `/chassis/emergency_reset`（独占单槽 `CMD 61`），并继续保留 `/actuator_cmd` 通用槽位薄通道。
2. **彻底替换 IMU 为 STM32 v2 协议并支持 USB 千兆网卡 `ptpd` 授时回退**：删除旧 `IMU5`（端口 `5600`）协议与任何双协议兼容壳，`stm32_imu_node` 监听端口 `55155` 解码 `0x82 / TLV 0x1101`（26 字节 16-bit 标度，经外部真值 4 组 360° 实测校准 `gyro_scale=0.00794`），节流忽略 `0x1102` 串口诊断包，保留严格 `ptp_locked` 门控不静默回退；`scripts/run_ptp.sh` 对支持内核 `TX_SOFTWARE` 的板载网卡优先拉起 `ptp4l --masterOnly 1`，对缺少 `TX_SOFTWARE` 的 USB 千兆网卡（如 `RTL8153 / r8152`）自动通过受控模板服务 `gwc2027-ptpd@.service` 启动 `ptpd 2.3.1 masteronly` 前台托管并在退场时零残留停机。
3. **W2 轮速里程计融合（零改 `src/third_party/`）**：在 `localization` 中关闭 `fast_LIMO` 自身 TF 发布（`frames.tf_pub: false`），通过轻量节点 `lio_odom_bridge` 过滤 `fast_LIMO` 校准前零协方差帧并规范化坐标系（`odom -> base_link`）与对角协方差后输出 `/localization/lio_odom`，再由系统 apt `robot_localization` 的 `ekf_node` 融合 `/localization/lio_odom` 位姿 `(x, y, yaw)` 与 `/wheel_odom` 车体速度 `(vx, vy, vyaw)`，作为全库唯一的 `/odom` 与 `odom -> base_link` 发布者。
4. **工程维护工具与运行栈解耦**：保留 `scripts/udp_motor_web.py` 与 `scripts/udp_firmware_update.py` 作为独立台架调试 / OTA（`55156`）/ Flash 配置（`55154`）/ 总线诊断工具，不迁入 ROS 运行节点；小米 VESC（`0x02`）在 STM32 CAN2 硬件上与 AK60 互斥，本底盘不接入。

## Considered Options

- **继续在上位机保留旧 `IMU5` / 106 字节协议双兼容分支**：引入影子路径与隐式降级，违背零别名与单一真值源原则，且旧固件已下线，故彻底替换。
- **直接修改 `src/third_party/fast_LIMO` 源码注入轮速因子**：破坏 `src/third_party/` 上游源码零改动红线，增加跨机重建与维护成本；而外置 `lio_odom_bridge` + apt `robot_localization` 即可在不碰第三方源码前提下完成紧耦融合。
- **无自动复位固件下由上位机接管启动柔顺回正（`auto_home_on_start: true` + `require_homing: true`）**：新固件（`v0.4.9+20261214` 无自动复位版）移除板端上电回正，将复位朝向完全交由上位机按视觉标定的最优直行零位（`fr_zero_raw / bl_zero_raw`）通过绝对编码器阶梯限步柔顺回正（`homing_mode: calibrated_align`，全程不碰限位、不发 `CMD 17`，未完成前锁止驱动轮，编码器越界直接拒跑）；常规驱动侧同步补入单周期限步（`STEER_MAX_STEP`）与小范围抗饱和积分偏置（`±120 counts` 限幅），消除大角度换向过冲与线束回弹稳态垂头。

## Consequences

- **依赖变更**：`src/localization/package.xml` 新增 `robot_localization`（`ros-humble-robot-localization`），首次升级后需在宿主机运行 `bash scripts/setup_env.sh`（或 `sudo apt-get install -y ros-humble-robot-localization`）补装。
- **网络约定**：STM32 v2 固件将 IMU 单播目的地址写死为 `192.168.101.102:55155`（而 `0x81` 回传按最近一条控制帧源 IP 回复），宿主机有线网卡须配置为 `192.168.101.102` 才能接收 IMU 数据。
- **实车首测门禁**：上电前须架空底盘实测验证舵轮逆解符号约定（`yRpm=-vy`、`rpm=-res.rpm`）与左右轮转向/转速反馈方向，并基于实车录包微调 `src/localization/config/ekf_params.yaml` 的过程噪声与观测量协方差。
- **修订 `ADR-0005`**：自本决策起，轮速里程计融合正式启用，`odom -> base_link` 与 `/odom` 的唯一发布职责由 `fast_limo` 移交至 `ekf_filter_node`。
