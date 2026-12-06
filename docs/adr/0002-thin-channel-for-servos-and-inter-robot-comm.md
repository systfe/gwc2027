# 舵机与双车协同采用薄通道，总控区保持普通 Python 目录

比赛迭代期间经常增减舵机、调整舵机编号或修改 1/2 号车之间的协同字段。因此 `src/driver_control` 对舵机/伸缩臂只提供通用的底层透传原语，禁止在 ROS 接口层写死舵机数量、序号映射或固定业务动作；双车协同通信同样禁止写死底层 ROS 消息字段；上层 `src/robot_control/` 保持为普通 Python 文件夹（非 `ament_python`，不做成 `launch.py`），直接由 Python 启动，其内部结构由开发者自由定义。

## Considered Options

- **强类型 ROS2 Action 封装舵机业务动作 + `ament_python` 启动任务**：虽然静态约束更强，但每增减一个舵机或新增一个双车信号都需要修改 `.msg`/`.action` 并重新 `colcon build`，严重拖慢比赛现场迭代速度。

## Consequences

- 开发者修改上层控制逻辑与双车协同策略时无需重新编译 ROS2 包，也无需维护多余的 `launch.py`。
- 安全边界由底层保障：`driver_control` 仍强制执行 `/cmd_vel` 断联超时急停与合法参数边界校验。
