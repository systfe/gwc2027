"""5 轴伸缩臂执行器控制（走步 3 /actuator_cmd 真实 STM32 槽位，删掉冗余节点与手工 30 帧循环）。"""

import time

from . import config as cfg

TYPE_LIFT = 1
TYPE_SERVO_POS = 5
TYPE_TORQUE_MODE = 6
TYPE_EXTENSION_VEL = 8


class MotorControl:
    """5 轴伸缩臂控制器（摇臂、夹爪、货篮、相机俯仰、伸缩、升降与组合动作）。"""

    def __init__(self, bridge, shelf_depth=0.10, sleep_fn=time.sleep):
        self._bridge = bridge
        self._shelf_depth = float(shelf_depth)
        self._sleep = sleep_fn

    def set_bridge(self, bridge):
        self._bridge = bridge

    def send_slot(self, type_id, motor, p1=0, p2=0, p3=0):
        self._bridge.publish_actuator_slots(
            [(int(type_id), int(motor), int(round(p1)), int(round(p2)), int(round(p3)))]
        )

    def init_claw_torque(self):
        """设置夹爪力矩模式，防夹碎瓶体（底层已自动 30 帧重发）。"""
        self.send_slot(TYPE_TORQUE_MODE, cfg.CLAW_MOTOR, cfg.CLAW_TORQUE_LIMIT, 250, 0)

    # ==================== 单轴控制 ====================

    def yaobi(self, angle=0.0, speed=400):
        """摇臂角度（0 朝前，左负右正，单位：度）。"""
        pos = (cfg.SWING_FORWARD - cfg.SWING_LEFT) * float(angle) / 90.0 + cfg.SWING_FORWARD
        self.send_slot(TYPE_SERVO_POS, cfg.SWING_MOTOR, pos, speed, 0)

    def zhuafang(self, grab=True, speed=500):
        """夹爪开合（grab=True 闭合夹取，False 张开释放）。"""
        pos = cfg.CLAW_GRAB if grab else cfg.CLAW_RELEASE
        self.send_slot(TYPE_SERVO_POS, cfg.CLAW_MOTOR, pos, speed, 0)

    def lanzi(self, position, speed=600):
        """货篮倾倒/复位舵机刻度。"""
        self.send_slot(TYPE_SERVO_POS, cfg.BASKET_MOTOR, position, speed, 0)

    def camera(self, angle=18.0, speed=600):
        """相机俯仰角度（0 直立，正值前倾，单位：度）。"""
        pos = (cfg.CAMERA_FLAT - cfg.CAMERA_UPRIGHT) * float(angle) / 90.0 + cfg.CAMERA_UPRIGHT
        self.send_slot(TYPE_SERVO_POS, cfg.CAMERA_MOTOR, pos, speed, 0)

    def shensuo(self, duration, speed=-200):
        """伸缩臂运行控制（speed<0 伸出，speed>0 收回并轻推消隙）。"""
        dur = float(duration)
        if dur < 0.0:
            raise ValueError(f"伸缩时长不能为负：{duration}")
        if speed == 0 or dur == 0.0:
            self.send_slot(TYPE_EXTENSION_VEL, cfg.EXTENSION_MOTOR, 0, 250, 0)
            return

        if speed < 0:
            self.send_slot(TYPE_EXTENSION_VEL, cfg.EXTENSION_MOTOR, speed, 250, 0)
            self._sleep(dur)
            self.send_slot(TYPE_EXTENSION_VEL, cfg.EXTENSION_MOTOR, 0, 250, 0)
            return

        self.send_slot(TYPE_EXTENSION_VEL, cfg.EXTENSION_MOTOR, speed, 250, 0)
        self._sleep(dur + 0.025)
        self.send_slot(TYPE_EXTENSION_VEL, cfg.EXTENSION_MOTOR, 0, 250, 0)
        self._sleep(0.2)
        self.send_slot(TYPE_EXTENSION_VEL, cfg.EXTENSION_MOTOR, -speed, 250, 0)
        self._sleep(0.1)
        self.send_slot(TYPE_EXTENSION_VEL, cfg.EXTENSION_MOTOR, 0, 250, 0)

    def shengjiang(self, height, speed=400):
        """升降电机位置控制（真实 STM32 槽位 [1, 2, height, speed, 0]）。"""
        self.send_slot(TYPE_LIFT, cfg.LIFT_MOTOR, height, speed, 0)

    def cen(self, tier, lift_for_catch=False, speed=500):
        """升降到位至指定货架层（1/2/3）。"""
        if tier not in (1, 2, 3):
            raise ValueError(f"货架层号仅支持 1/2/3，实际={tier}")
        height = cfg.TIER_HEIGHTS[tier - 1] + (cfg.CATCH_LIFT_DELTA if lift_for_catch else 0)
        self.shengjiang(height, speed)

    # ==================== 组合动作 ====================

    def reset_home(self):
        """发车前安全归位。"""
        self.init_claw_torque()
        self.lanzi(600)
        self._sleep(0.8)
        self.shensuo(0.45)
        self._sleep(0.4)
        self.camera()
        self._sleep(0.4)
        self.yaobi(-110)
        self._sleep(0.8)
        self.zhuafang(True)

    def catch(self, tier, side="outer"):
        """从指定层货架伸臂抓取（outer 外排 / inner 内排）。"""
        if side not in ("outer", "inner"):
            raise ValueError(f"side 仅支持 outer/inner，实际={side!r}")
        depth = self._shelf_depth
        if tier == 1:
            depth += 0.30
        elif tier == 2:
            depth += 0.40 if side == "outer" else 0.82

        self.yaobi(0)
        self._sleep(0.5)
        self.shensuo(depth, -200)
        self._sleep(0.4)
        self.zhuafang(True)
        self._sleep(1.0)
        self.cen(tier, lift_for_catch=True)
        self._sleep(0.2)
        self.shensuo(depth, 200)
        self._sleep(0.2)
        self.yaobi(40, 150)

    def put(self, tier):
        """将当前夹持物品放置到指定层货架。"""
        if tier == 3:
            self.shengjiang(650)
            self._sleep(0.2)
        self.yaobi(0, 150)
        self._sleep(1.0)
        depth = 0.42 + self._shelf_depth
        self.shensuo(depth, -200)
        self._sleep(0.45)
        self.cen(tier, speed=400)
        self._sleep(0.5)
        self.zhuafang(False)
        self._sleep(1.0)
        self.shensuo(depth, 200)
        self._sleep(0.1)
        self.yaobi(40)

    def input_zancun(self):
        """放入暂存位。"""
        self.shengjiang(cfg.TEMP_STORAGE_HEIGHT)
        self._sleep(1.0)
        self.yaobi(-85, 150)
        self._sleep(1.8)
        self.zhuafang(False)
        self._sleep(0.7)
        self.cen(1, speed=400)
        self._sleep(0.6)
        self.yaobi(40)

    def output_zancun(self):
        """从暂存位取出。"""
        self.zhuafang(False)
        self.cen(1, speed=600)
        self._sleep(1.5)
        self.yaobi(-85)
        self._sleep(1.0)
        self.shengjiang(cfg.TEMP_STORAGE_HEIGHT)
        self._sleep(1.1)
        self.zhuafang(True)
        self._sleep(0.6)
        self.yaobi(40, 200)

    def put_in_box(self):
        """投入车体货篮。"""
        self.lanzi(500, 200)
        self._sleep(0.5)
        self.shengjiang(650, 500)
        self._sleep(1.5)
        self.yaobi(-80, 300)
        self._sleep(1.0)
        self.zhuafang(False)
        self._sleep(0.7)
        self.lanzi(640)
        self._sleep(0.5)
        self.yaobi(-100, 300)
        self._sleep(1.0)
        self.yaobi(40)
        self._sleep(0.7)
        self.lanzi(600, 100)
