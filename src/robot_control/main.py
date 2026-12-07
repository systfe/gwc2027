#!/usr/bin/env python3
"""gwc2027 面向动作的直接运行比赛主程序（python3 src/robot_control/main.py）。"""

from pathlib import Path
import sys
import time

# 直接 python3 src/robot_control/main.py 运行时自动定位 src/，无需包装为 ROS 包
if __package__ in (None, ""):
    _src_dir = str(Path(__file__).resolve().parents[1])
    if _src_dir not in sys.path:
        sys.path.insert(0, _src_dir)

from robot_control import (
    CommControl,
    DriveControl,
    MotorControl,
    RosBridge,
    VisionClient,
    load_config,
    load_field,
)

# ==================== 运行模式与控制器实例 ====================
SINGLE_CAR = False  # True=单车顺序作业双架；False=1/2 号车协同

cfg = load_config()
field = load_field(cfg["field"])
ROBOT_ID = cfg["robot_id"]  # 1 号车负责 A 货架，2 号车负责 B 货架

bridge = RosBridge(cfg)
drive = DriveControl(bridge)
motor = MotorControl(bridge, shelf_depth=field.SHELF_DEPTH)
vision = VisionClient(bridge, save_dir=cfg["photo_save_dir"], default_offset_x=cfg["bottle_align_offset"])
comm = CommControl(
    bridge,
    robot_id=ROBOT_ID,
    ai_server_host=cfg["ai_server_host"],
    ai_image_port=cfg["ai_image_port"],
    ai_udp_listen_port=cfg["ai_udp_listen_port"],
)


# ==================== 复合动作函数 ====================

def capture_point(point, timeout=17.0):
    """前往拍照点、调升降与相机俯仰并传图给外置 AI 端。"""
    x, y, yaw = point["pose"]
    drive.turn(yaw)
    motor.yaobi(70)
    motor.shengjiang(point["lift"])
    if not drive.move(x, y, yaw, timeout=timeout):
        print(f"[警告] 到达拍照点失败：{point['pose']}")
        return False
    motor.camera(point["camera"])
    time.sleep(0.8)
    photo_path = vision.save_image("TARGET_IMG.jpg", overlay_text=point["label"])
    return comm.send_photo(photo_path)


def move_to_shelf(index, tier=1, side=None):
    """导航到指定货架（A/B）的指定层（1~3）工位。"""
    shelf_side = ("A" if ROBOT_ID == 1 else "B") if side is None else side
    slots = field.SHELF_A if shelf_side == "A" else field.SHELF_B
    base_x, base_yaw = field.SHELF_A_BASE if shelf_side == "A" else field.SHELF_B_BASE
    target_y = slots[tier - 1][index]
    print(f"[货架 {shelf_side}] 层={tier} 工位={index} -> ({base_x:.2f}, {target_y:.2f})")
    return drive.move(base_x, target_y, base_yaw, timeout=15.0)


def vision_align_lr(desc, tolerance=15.0, pixel_to_meter=0.001, max_step=0.11, max_rounds=5):
    """货架前基于视觉中心偏差的左右短距微移对正。"""
    for k in range(1, max_rounds + 1):
        target = vision.get_target_xy(timeout=1.5)
        if target is None:
            print(f"[{desc}] 第 {k}/{max_rounds} 次未检出目标")
            continue

        cx, _, error = target
        print(f"[{desc}] 第 {k}/{max_rounds} 次: x={cx:.1f}, 偏差={error:+.1f}")
        if abs(error) <= tolerance:
            return True

        step = min(max_step, abs(error) * pixel_to_meter)
        if error > 0:
            drive.right(step, speed=0.12)
        else:
            drive.left(step, speed=0.12)
        time.sleep(0.25)

    print(f"[{desc}] 达到最大纠偏轮次，按当前位姿继续")
    return False


def shanghuo(tasks, side=None):
    """一层取瓶上至三层货架。"""
    for src, dst, _ in tasks:
        motor.camera()
        drive.backward(0.06, speed=0.12)
        motor.cen(1, speed=600)
        time.sleep(0.8)
        move_to_shelf(src, 1, side=side)
        vision_align_lr("上货")
        motor.catch(1, side="outer")
        drive.backward(0.08, speed=0.12)
        motor.cen(3, lift_for_catch=True, speed=650)
        move_to_shelf(dst, 3, side=side)
        drive.forward(0.05, speed=0.10)
        motor.put(3)


def alt_shanghuo(tasks):
    """跨架交替上货：首件入暂存，换架后再放置。"""
    if len(tasks) < 2:
        shanghuo(tasks)
        return
    my_side = "A" if ROBOT_ID == 1 else "B"
    other_side = "B" if ROBOT_ID == 1 else "A"
    other_yaw = field.SHELF_B_BASE[1] if other_side == "B" else field.SHELF_A_BASE[1]

    # 1. 取首件进暂存
    motor.camera()
    motor.cen(1, speed=600)
    move_to_shelf(tasks[0][0], 1, side=my_side)
    vision_align_lr("交替上货-1")
    drive.backward(0.05, speed=0.12)
    motor.catch(1, side="outer")
    drive.backward(0.08, speed=0.12)
    motor.input_zancun()

    # 2. 放第二件到本侧三层
    move_to_shelf(tasks[1][0], 1, side=my_side)
    vision_align_lr("交替上货-2")
    drive.backward(0.05, speed=0.12)
    motor.catch(1, side="outer")
    drive.backward(0.08, speed=0.12)
    motor.cen(3, lift_for_catch=True, speed=650)
    move_to_shelf(tasks[1][1], 3, side=my_side)
    drive.forward(0.05, speed=0.10)
    motor.put(3)

    # 3. 同步对端车后退入通道并换架放置首件
    drive.backward(0.20, speed=0.20)
    if not SINGLE_CAR:
        comm.send_event("shanghuo_done")
        comm.wait_event("shanghuo_done", timeout=120.0)
    drive.turn(other_yaw)
    move_to_shelf(2, 3, side=other_side)
    motor.output_zancun()
    move_to_shelf(tasks[0][1], 3, side=other_side)
    motor.cen(3, lift_for_catch=True)
    drive.forward(0.05, speed=0.10)
    motor.put(3)


def zhuaqu(tasks, side=None):
    """二层货架抓取并投入车体货篮。"""
    for src, grab_mode, _ in tasks:
        motor.camera()
        motor.yaobi(60)
        motor.cen(2)
        move_to_shelf(src, 2, side=side)
        vision_align_lr("二层抓取")

        if grab_mode == 1:
            motor.catch(2, side="outer")
            drive.backward(0.08, speed=0.12)
            motor.yaobi(90, 800)
            motor.zhuafang(False, 800)
            drive.forward(0.08, speed=0.12)
            motor.cen(2)
            time.sleep(0.8)
            motor.catch(2, side="inner")
            motor.put_in_box()
        else:
            motor.catch(2, side="outer")
            motor.put_in_box()
            if grab_mode == 2:
                motor.cen(2, speed=600)
                time.sleep(0.8)
                motor.catch(2, side="inner")
                motor.put_in_box()
        motor.lanzi(610, 100)


def unload_at_face(face_index):
    """双车协同后前往人脸区卸货。"""
    if not SINGLE_CAR:
        if comm.wait_event("going_face", timeout=1.0) is not None:
            print("[协同] 对端车正在卸货，等待完成...")
            comm.wait_event("done_face", timeout=30.0)
        comm.send_event("going_face")

    drive.backward(0.15, speed=0.20)
    face_y, face_yaw = field.FACE_BASE
    drive.turn(face_yaw)
    drive.move(field.FACE_POS[face_index], face_y, face_yaw, timeout=15.0)
    for _ in range(2):
        motor.lanzi(640, 300)
        time.sleep(0.2)
        motor.lanzi(300, 650)
        time.sleep(0.8)
    motor.lanzi(600)

    if not SINGLE_CAR:
        comm.send_event("done_face")


def main_init():
    """发车前就绪等待、机构归位与双车握手。"""
    drive.wait_ready(timeout=25.0, require_nav=True, require_chassis=True, require_vision=True)
    motor.reset_home()
    comm.start_udp_receiver()
    if not SINGLE_CAR:
        comm.send_event("car_ready")
        if ROBOT_ID == 1:
            print("[协同] 1 号车等待 2 号车就绪...")
            comm.wait_event("car_ready", timeout=120.0)


# ==================== 主流程与联调自检 ====================

def main():
    """正式比赛过程式主流程。"""
    t0 = time.time()
    main_init()
    drive.print_pose()

    sides = ("B", "A") if SINGLE_CAR else (("A",) if ROBOT_ID == 1 else ("B",))
    for side in sides:
        # 1. 拍照发外置 AI
        photos = field.SHELF_B_PHOTOS if side == "B" else field.SHELF_A_PHOTOS
        if side == "B":
            capture_point(field.ORDER_PHOTO)
            if SINGLE_CAR:
                capture_point(field.FACE_PHOTO)
        for pt in photos:
            capture_point(pt)
            if comm.get_tasks(timeout=0.3) != ([], []):
                break

        # 2. 获取上货/抓取清单
        shanghuo_lst, zhuaqu_lst = comm.get_tasks(timeout=10.0)
        if not shanghuo_lst and not zhuaqu_lst:
            print(f"[警告] 货架 {side} 未收到 AI 任务，跳过")
            continue

        # 3. 抓取 + 上货 + 卸货
        zhuaqu(zhuaqu_lst, side=side)
        if shanghuo_lst and shanghuo_lst[0][2] and not SINGLE_CAR:
            alt_shanghuo(shanghuo_lst)
        else:
            shanghuo(shanghuo_lst, side=side)

        drive.backward(0.10, speed=0.15)
        motor.reset_home()
        unload_at_face(zhuaqu_lst[0][2])
        comm.clear_tasks()

    # 4. 归位
    hx, hy, hyaw = field.DEMO_HOME_POSE
    drive.move(hx, hy, hyaw, timeout=20.0)
    print(f"[完成] 比赛流程结束，总耗时 {time.time() - t0:.1f}s")


def demo():
    """全链路联调自检：顺序验证三类移动、5 轴执行器、实时视觉与 /fleet/sync。"""
    drive.wait_ready(timeout=25.0, require_nav=True, require_chassis=True, require_vision=True)
    drive.print_pose()

    sx, sy, syaw = field.DEMO_SHELF_POSE
    assert drive.move(sx, sy, syaw, timeout=20.0), "move 到货架失败"
    assert drive.rmove(-0.20, 0.0, 0.0, timeout=15.0), "rmove 后退失败"
    assert drive.rturn(0.5, timeout=10.0), "rturn 失败"
    assert drive.turn(syaw, timeout=10.0), "turn 回正失败"

    assert drive.forward(0.08, speed=0.15), "forward 失败"
    assert drive.backward(0.08, speed=0.15), "backward 失败"
    assert drive.left(0.08, speed=0.15), "left 失败"
    assert drive.right(0.08, speed=0.15), "right 失败"

    motor.init_claw_torque()
    motor.shengjiang(320, speed=400)
    motor.yaobi(40, speed=300)
    comm.send_event("demo_at_shelf", pose=list(field.DEMO_SHELF_POSE))

    snap = vision.get_detections(timeout=3.0)
    assert snap is not None, "未收到实时 /vision/detections"
    print(f"[联调] 视觉检测在线 ({snap.image_width}x{snap.image_height}, targets={len(snap.detections)})")

    hx, hy, hyaw = field.DEMO_HOME_POSE
    assert drive.move(hx, hy, hyaw, timeout=20.0), "返回起点失败"
    print("[联调] 全部环节通过，已安全归位。")


if __name__ == "__main__":
    print(f"当前车号：{ROBOT_ID} 号车 | 当前场地：{cfg['field']} | 单车模式：{SINGLE_CAR}")
    try:
        main()
        # demo()
    except KeyboardInterrupt:
        print("\n[中断] 收到停止信号，立即急停...")
    finally:
        drive.stop()
        comm.close()
        bridge.close()
