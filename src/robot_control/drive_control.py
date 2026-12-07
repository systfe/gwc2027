"""底盘三类运动控制（统一米/秒/弧度，零自定义 PurePursuit）。

  1. 导航绝对到点：move / turn（走 Nav2 /navigate_to_pose 与 /spin）；
  2. 导航车体系相对位移：rmove / rturn（+dx 前、+dy 左、+dyaw 逆时针）；
  3. 无导航直驱相对位移：forward / backward / left / right（先取消活跃导航，
     直发 driver_control 的 /cmd_vel 并以 TF(odom -> base_link) 闭环计距）。
"""

import math
import time

from .ros_bridge import Pose2D


def wrap_angle(angle):
    """归一化弧度到 [-pi, +pi]。"""
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def body_delta_to_map_goal(current, dx, dy, dyaw=0.0):
    """将车体系相对位移 (+dx 前, +dy 左, +dyaw 逆时针) 转为 map 全局位姿。"""
    c, s = math.cos(current.yaw), math.sin(current.yaw)
    return Pose2D(
        current.x + c * dx - s * dy,
        current.y + s * dx + c * dy,
        wrap_angle(current.yaw + dyaw),
    )


def projected_travel(start, current, dir_x, dir_y):
    """将 odom 位移投影到起点车体系指令单位方向，返回已行进距离（米）。"""
    c, s = math.cos(start.yaw), math.sin(start.yaw)
    wx = c * dir_x - s * dir_y
    wy = s * dir_x + c * dir_y
    return (current.x - start.x) * wx + (current.y - start.y) * wy


class DriveControl:
    """底盘高层控制器，支持通过 set_bridge() 注入测试桩。"""

    def __init__(self, bridge, default_speed=0.20, max_direct_speed=0.50, control_period=0.04, sleep_fn=time.sleep):
        self._bridge = bridge
        self._default_speed = float(default_speed)
        self._max_direct_speed = float(max_direct_speed)
        self._control_period = float(control_period)
        self._sleep = sleep_fn

    def set_bridge(self, bridge):
        self._bridge = bridge

    def wait_ready(self, timeout=20.0, require_nav=True, require_chassis=True, require_vision=False):
        """基于真实 ROS 计算图与 TF 状态等待就绪，替代固定 sleep。"""
        deadline = time.monotonic() + timeout
        while True:
            missing = []
            if not self._bridge.can_transform("odom", "base_link"):
                missing.append("TF(odom -> base_link)")
            if require_nav:
                if not self._bridge.can_transform("map", "base_link"):
                    missing.append("TF(map -> base_link)")
                if not self._bridge.is_nav_ready():
                    missing.append("Action(/navigate_to_pose)")
                if not self._bridge.is_spin_ready():
                    missing.append("Action(/spin)")
            if require_chassis and not self._bridge.has_chassis_subscriber():
                missing.append("/cmd_vel 订阅者(stm32_chassis_node)")
            if require_vision and not self._bridge.has_vision_publisher():
                missing.append("/vision/detections 发布者")

            if not missing:
                return
            if time.monotonic() >= deadline:
                raise TimeoutError(f"底层栈等待超时（{timeout:.1f}s），缺少：{', '.join(missing)}")
            self._sleep(0.05)

    def get_pose(self, frame="map", timeout=1.0):
        pose = self._bridge.get_pose(frame, "base_link", timeout=timeout)
        if pose is None:
            raise RuntimeError(f"无法获取 TF({frame} -> base_link)")
        return pose

    def print_pose(self):
        pose = self.get_pose("map")
        print(f"[当前位姿] x={pose.x:.3f}, y={pose.y:.3f}, yaw={pose.yaw:+.3f}")
        return pose

    def stop(self):
        """取消活跃导航并连发零速急停。"""
        self._bridge.cancel_navigation()
        for _ in range(3):
            self._bridge.publish_cmd_vel(0.0, 0.0, 0.0)
            self._sleep(0.01)

    # ==================== 1. 导航绝对到点（map 系） ====================

    def move(self, x, y, yaw=None, timeout=20.0):
        target_yaw = self.get_pose("map").yaw if yaw is None else wrap_angle(float(yaw))
        return bool(self._bridge.navigate_to_pose(float(x), float(y), target_yaw, timeout=timeout))

    def turn(self, yaw, timeout=10.0):
        delta = wrap_angle(float(yaw) - self.get_pose("map").yaw)
        if abs(delta) <= 0.02:
            return True
        return self.rturn(delta, timeout=timeout)

    # ==================== 2. 导航相对位移（车体系） ====================

    def rmove(self, dx, dy=0.0, dyaw=0.0, timeout=15.0):
        goal = body_delta_to_map_goal(self.get_pose("map"), float(dx), float(dy), float(dyaw))
        return bool(self._bridge.navigate_to_pose(goal.x, goal.y, goal.yaw, timeout=timeout))

    def rturn(self, delta_yaw, timeout=10.0):
        delta = wrap_angle(float(delta_yaw))
        if abs(delta) <= 0.02:
            return True
        return bool(self._bridge.spin(delta, timeout=timeout))

    # ==================== 3. 直接相对位移（直发 /cmd_vel，与导航无关） ====================

    def _direct_move(self, distance, dir_x, dir_y, speed, timeout):
        dist = float(distance)
        if not math.isfinite(dist) or dist < 0.0:
            raise ValueError(f"移动距离须为非负有限数，实际={distance}")
        if dist == 0.0:
            return True

        spd = self._default_speed if speed is None else float(speed)
        if not math.isfinite(spd) or spd <= 0.0:
            raise ValueError(f"移动速度须为正有限数，实际={speed}")
        spd = min(spd, self._max_direct_speed)

        # 直驱前先取消活跃导航任务，保证运行时互斥
        self._bridge.cancel_navigation()
        start = self._bridge.get_pose("odom", "base_link", timeout=1.0)
        if start is None:
            raise RuntimeError("未获取到 TF(odom -> base_link)，拒绝盲目直驱底盘。")

        limit = max(3.0, (dist / spd) * 3.0 + 1.5) if timeout is None else float(timeout)
        deadline = time.monotonic() + limit
        min_creep = min(spd, 0.05)

        try:
            while True:
                cur = self._bridge.get_pose("odom", "base_link", timeout=0.2)
                if cur is None:
                    raise RuntimeError("直驱过程中 TF(odom -> base_link) 中断，立即急停。")
                remaining = dist - projected_travel(start, cur, dir_x, dir_y)
                if remaining <= 0.005:
                    return True
                if time.monotonic() >= deadline:
                    return False

                cmd_spd = min(spd, max(min_creep, remaining * 2.5)) if remaining < 0.08 else spd
                self._bridge.publish_cmd_vel(dir_x * cmd_spd, dir_y * cmd_spd, 0.0)
                self._sleep(self._control_period)
        finally:
            for _ in range(3):
                self._bridge.publish_cmd_vel(0.0, 0.0, 0.0)
                self._sleep(0.01)

    def forward(self, distance, speed=None, timeout=None):
        return self._direct_move(distance, 1.0, 0.0, speed, timeout)

    def backward(self, distance, speed=None, timeout=None):
        return self._direct_move(distance, -1.0, 0.0, speed, timeout)

    def left(self, distance, speed=None, timeout=None):
        return self._direct_move(distance, 0.0, 1.0, speed, timeout)

    def right(self, distance, speed=None, timeout=None):
        return self._direct_move(distance, 0.0, -1.0, speed, timeout)
