# 0006：`src/robot_control/` 总控分层、三类运动控制与场地配置分治

`src/robot_control/` 保持为直接用 `python3` 启动的普通 Python 目录（不包装为 `ament_python`），吸取旧包业务结构与单一可注入底层客户端（`ros_bridge.py`）的整洁性，落地四项架构边界决策：

1. **过程式总控而非刚性 `StateMachine`**：比赛现场频繁增删动作与调整顺序，刚性状态机枚举会导致牵一发动全身；`main.py` 采用线性过程式函数编排，保持可读与高频改写敏捷度。
2. **三类运动接口，彻底删除自定义 PurePursuit**：
   - 导航绝对到点（`move` / `turn`）走 Nav2 `/navigate_to_pose` 与 `/spin`；
   - 导航车体系相对位移（`rmove` / `rturn`）经当前位姿换算后走 Nav2 `/navigate_to_pose` 与 `/spin`；
   - 直接车体系相对位移（`forward` / `backward` / `left` / `right`）走 `driver_control` 订阅的 `/cmd_vel` 并以 `TF(odom → base_link)` 闭环计距，确保即便关闭 Nav2（`navigation:=false`）也能独立直控底盘；调用前自动取消任何活跃 Nav2/Spin 目标以保证运行时互斥。
3. **底层场地配置与上层比赛点位分治**：`src/config/fields/<field>.yaml` 仅维护定位/导航所需的 `start_pose` 与静态 `map`；货架工位、拍照点、卸货点等比赛点位留在 `src/robot_control/fields/<field>.py`，两者共同以 `src/config/robot.yaml` 的 `field` 联动切换，方便赛场在 Python 中快速微调业务点位而不污染底层 ROS 配置。
4. **外联与协同职责收敛**：`comm_control.py` 负责外置 AI 识别端（TCP 传图 + UDP 收任务清单与 ACK），双车协同（1 号车 ↔ 2 号车）统一走 ROS 2 `/fleet/sync`（`std_msgs/String` 自由 JSON，不写死业务字段，自动纳入 MCAP 录包）。

## Considered Options

- **将 `forward/backward/left/right` 经由 `/cmd_vel_nav` 转给 `velocity_smoother`**：虽能保持 `/cmd_vel` 在图谱中始终仅有一个注册发布者，但在关闭 Nav2 做单模块硬件调试时会完全失效，违背“直接移动与导航解耦”的需求，故舍弃，改为运行时先取消导航目标再直发 `/cmd_vel`。
- **将所有货架与拍照点位合并进 `src/config/fields/<field>.yaml`**：虽能少一层文件，但赛场在 YAML 中不如 Python 方便做点位数组推导与逻辑调试，故采用底/上层按职责分治、同 `field` 名联动。
- **双车协同保留旧 TCP 5001 Server/Client 直连**：需固定 1/2 号车角色与对端 IP 且无法进入 MCAP 录包，故改走 `/fleet/sync` 自由 JSON 话题（若未来双车物理隔离在不同 `ROS_DOMAIN_ID`，可再替换传输实现）。

## Consequences

- `robot_control` 运行期间 `/cmd_vel` 存在两个注册发布者（`velocity_smoother` 与 `robot_control`），`bringup/wait_ready` 应在启动 `robot_control` 前执行；`drive_control` 须在每次直驱前显式取消活跃 Nav2/Spin 任务并设严格超时与零速刹车。
- `motor_control.py` 面对步 3 薄通道 `/actuator_cmd` 必须直接下发真实 STM32 槽位（尤其升降电机为 `[1, 2, height, speed, 0]`，而非旧 `udp1.py` 隐式转译前的 `(1, height, 0, speed)`）。
