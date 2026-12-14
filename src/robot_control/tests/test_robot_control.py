"""robot_control 全模块离线单元测试（Mock RosBridge + 真实本地回环 Socket）。"""

import json
import math
from pathlib import Path
import socket
import struct
import sys
import threading
import time

import numpy as np
import pytest

_SRC_DIR = str(Path(__file__).resolve().parents[2])
if _SRC_DIR not in sys.path:
    sys.path.insert(0, _SRC_DIR)

from driver_control.chassis_protocol import (
    ZERO_VELOCITY,
    decode_command_frame,
    encode_command_frame,
    parse_actuator_array,
)
from robot_control.comm_control import CommControl, classify_ai_marks
from robot_control.config import load_config, load_field
from robot_control.drive_control import (
    DriveControl,
    body_delta_to_map_goal,
    projected_travel,
    wrap_angle,
)
from robot_control.motor_control import MotorControl
from robot_control.ros_bridge import DetectionItem, DetectionSnapshot, Pose2D
from robot_control.vision_client import VisionClient, select_nearest_target


class MockBridge:
    """脱离 ROS 硬件的轻量可注入测试桩。"""

    def __init__(self, map_pose=None, odom_pose=None):
        self.map_pose = map_pose if map_pose is not None else Pose2D(0.0, 0.0, 0.0)
        self.odom_pose = odom_pose
        self.nav_ready = True
        self.spin_ready = True
        self.chassis_sub = True
        self.vision_pub = True

        self.nav_calls = []
        self.spin_calls = []
        self.cancel_count = 0
        self.cmd_vel_calls = []
        self.actuator_calls = []
        self.sync_messages = []
        self.latest_image = None
        self.latest_detections = None
        self.step_dt = 0.1

    def is_nav_ready(self):
        return self.nav_ready

    def is_spin_ready(self):
        return self.spin_ready

    def has_chassis_subscriber(self):
        return self.chassis_sub

    def has_vision_publisher(self):
        return self.vision_pub

    def can_transform(self, target_frame, source_frame):
        return (self.odom_pose is not None) if target_frame == "odom" else True

    def get_pose(self, target_frame="map", source_frame="base_link", timeout=0.5):
        return self.odom_pose if target_frame == "odom" else self.map_pose

    def navigate_to_pose(self, x, y, yaw, timeout=20.0):
        self.nav_calls.append((x, y, yaw))
        self.map_pose = Pose2D(x, y, yaw)
        return True

    def spin(self, delta_yaw, timeout=10.0):
        self.spin_calls.append(delta_yaw)
        self.map_pose = Pose2D(
            self.map_pose.x, self.map_pose.y, wrap_angle(self.map_pose.yaw + delta_yaw)
        )
        return True

    def cancel_navigation(self):
        self.cancel_count += 1

    def publish_cmd_vel(self, vx, vy, wz):
        self.cmd_vel_calls.append((vx, vy, wz))
        if self.odom_pose is not None and (vx or vy or wz):
            c, s = math.cos(self.odom_pose.yaw), math.sin(self.odom_pose.yaw)
            self.odom_pose = Pose2D(
                self.odom_pose.x + (c * vx - s * vy) * self.step_dt,
                self.odom_pose.y + (s * vx + c * vy) * self.step_dt,
                wrap_angle(self.odom_pose.yaw + wz * self.step_dt),
            )

    def publish_actuator_slots(self, slots):
        self.actuator_calls.append([tuple(int(v) for v in s) for s in slots])

    def get_latest_image(self):
        return self.latest_image

    def get_latest_detections(self):
        return self.latest_detections

    def publish_fleet_sync(self, payload):
        self.sync_messages.append(dict(payload))

    def wait_fleet_sync(self, predicate, timeout):
        for idx, item in enumerate(self.sync_messages):
            if predicate(item):
                return self.sync_messages.pop(idx)
        return None


def test_config_and_field_loading():
    cfg = load_config()
    assert cfg["robot_id"] in (1, 2)
    assert cfg["field"] == "cd1"
    assert cfg["cmd_vel_topic"] == "/cmd_vel"
    assert cfg["actuator_topic"] == "/actuator_cmd"
    assert cfg["detections_topic"] == "/vision/detections"

    field = load_field("cd1")
    assert len(field.SHELF_A) == 3
    assert len(field.SHELF_B) == 3
    assert len(field.FACE_POS) == 4
    with pytest.raises(FileNotFoundError):
        load_field("cd_nonexistent")


def test_drive_nav_absolute_and_body_relative_moves():
    bridge = MockBridge(map_pose=Pose2D(1.0, 2.0, math.pi / 2.0), odom_pose=Pose2D(0.0, 0.0, 0.0))
    drive = DriveControl(bridge, sleep_fn=lambda _: None)

    assert drive.move(1.5, 2.5) is True
    assert bridge.nav_calls[-1] == pytest.approx((1.5, 2.5, math.pi / 2.0))

    assert drive.turn(-3.0 * math.pi / 4.0) is True
    assert bridge.spin_calls[-1] == pytest.approx(3.0 * math.pi / 4.0)

    goal = body_delta_to_map_goal(Pose2D(1.0, 2.0, math.pi / 2.0), 1.0, 0.5, -0.2)
    assert goal.x == pytest.approx(0.5)
    assert goal.y == pytest.approx(3.0)
    assert goal.yaw == pytest.approx(math.pi / 2.0 - 0.2)

    bridge.map_pose = Pose2D(1.0, 2.0, math.pi / 2.0)
    assert drive.rmove(1.0, 0.5, -0.2) is True
    assert bridge.nav_calls[-1] == pytest.approx((0.5, 3.0, math.pi / 2.0 - 0.2))


def test_drive_direct_moves_work_without_nav2_and_stop_on_odom_distance():
    bridge = MockBridge(map_pose=Pose2D(0.0, 0.0, 0.0), odom_pose=Pose2D(0.0, 0.0, math.pi / 2.0))
    bridge.nav_ready = False
    bridge.spin_ready = False
    drive = DriveControl(bridge, control_period=0.0, sleep_fn=lambda _: None)

    p0 = bridge.odom_pose
    assert drive.forward(0.20, speed=0.20) is True
    assert bridge.cancel_count >= 1
    assert projected_travel(p0, bridge.odom_pose, 1.0, 0.0) >= 0.195
    assert bridge.cmd_vel_calls[-1] == (0.0, 0.0, 0.0)

    p1 = bridge.odom_pose
    assert drive.left(0.15, speed=0.20) is True
    assert projected_travel(p1, bridge.odom_pose, 0.0, 1.0) >= 0.145

    p2 = bridge.odom_pose
    assert drive.backward(0.10, speed=0.20) is True
    assert projected_travel(p2, bridge.odom_pose, -1.0, 0.0) >= 0.095

    p3 = bridge.odom_pose
    assert drive.right(0.10, speed=0.20) is True
    assert projected_travel(p3, bridge.odom_pose, 0.0, -1.0) >= 0.095

    bridge.odom_pose = None
    with pytest.raises(RuntimeError):
        drive.forward(0.10)


def test_motor_control_emits_valid_stm32_wire_slots():
    bridge = MockBridge()
    motor = MotorControl(bridge, shelf_depth=0.10, sleep_fn=lambda _: None)

    motor.init_claw_torque()
    motor.shengjiang(650, speed=400)
    motor.cen(2, lift_for_catch=True, speed=500)
    motor.yaobi(-90, speed=300)
    motor.zhuafang(False, speed=500)
    motor.camera(0.0)
    motor.shensuo(0.2, speed=-200)
    motor.shensuo(0.2, speed=200)

    assert bridge.actuator_calls[0] == [(6, 14, 512, 250, 0)]
    assert bridge.actuator_calls[1] == [(1, 2, 650, 400, 0)]
    assert bridge.actuator_calls[2] == [(1, 2, 350, 500, 0)]
    assert bridge.actuator_calls[3] == [(5, 4, 832, 300, 0)]
    assert bridge.actuator_calls[4] == [(5, 14, 450, 500, 0)]
    assert bridge.actuator_calls[5] == [(5, 11, 510, 600, 0)]

    for call_slots in bridge.actuator_calls:
        flat = [v for slot in call_slots for v in slot]
        parsed = parse_actuator_array(flat)
        frame = encode_command_frame(1, 0.1, ZERO_VELOCITY, slots=parsed)
        decoded = decode_command_frame(frame)
        assert len(frame) == 114
        assert decoded.slots == parsed

    with pytest.raises(ValueError):
        motor.cen(4)


def test_vision_client_target_selection_and_save(tmp_path):
    dets = (
        DetectionItem(0, "bottle", 0.90, 120.0, 240.0, 40.0, 90.0),
        DetectionItem(1, "bottle", 0.85, 270.0, 230.0, 42.0, 92.0),
    )
    item, err = select_nearest_target(dets, image_width=640, offset_x=-55.0)
    assert item.center_x == pytest.approx(270.0)
    assert err == pytest.approx(5.0)

    bridge = MockBridge()
    bridge.latest_detections = DetectionSnapshot(640, 480, 0.004, dets, time.monotonic())
    bridge.latest_image = (np.full((480, 640, 3), 120, dtype=np.uint8), time.monotonic())
    vision = VisionClient(bridge, save_dir=tmp_path, default_offset_x=-55.0, sleep_fn=lambda _: None)

    assert vision.get_target_xy(timeout=0.2) == pytest.approx((270.0, 230.0, 5.0))
    saved = vision.save_image("shot.jpg", overlay_text="B:1,2")
    assert saved.is_file() and saved.stat().st_size > 100


def test_comm_control_fleet_sync_and_external_ai_loopback(tmp_path):
    bridge = MockBridge()
    comm1 = CommControl(bridge, robot_id=1)
    comm2 = CommControl(bridge, robot_id=2)

    comm1.send_event("going_face", slot=2)
    assert comm1.wait_event("going_face", timeout=0.05) is None
    peer_msg = comm2.wait_event("going_face", timeout=0.1)
    assert peer_msg is not None and peer_msg["sender_id"] == 1 and peer_msg["slot"] == 2

    sample_file = tmp_path / "photo.jpg"
    payload = b"\xff\xd8\xff\xe0TEST_JPEG_PAYLOAD"
    sample_file.write_bytes(payload)

    received = []
    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind(("127.0.0.1", 0))
    srv_port = srv.getsockname()[1]
    srv.listen(1)

    def _tcp_server():
        conn, _ = srv.accept()
        with conn:
            length = struct.unpack("!Q", conn.recv(8))[0]
            body = b""
            while len(body) < length:
                chunk = conn.recv(length - len(body))
                if not chunk:
                    break
                body += chunk
            received.append(body)
        srv.close()

    t_srv = threading.Thread(target=_tcp_server, daemon=True)
    t_srv.start()
    assert comm1.send_photo(sample_file, host="127.0.0.1", port=srv_port, timeout=2.0) is True
    t_srv.join(timeout=2.0)
    assert received == [payload]

    marks = [
        {"mode": "grab_to_3rd", "from": [0, 1, 5], "to": [1, 3, 2]},
        {"mode": "grab_to_3rd", "from": [0, 1, 1], "to": [0, 3, 4]},
        {"mode": "grab_temp", "from": [0, 2, 3], "show_back": True, "all_grab": False, "face": [0, 2]},
        {"mode": "grab_temp", "from": [0, 2, 0], "show_back": False, "all_grab": False, "face": [0, 1]},
    ]
    sh, zq = classify_ai_marks(marks)
    assert sh == [(5, 2, True), (1, 4, False)]
    assert zq == [(0, 0, 1), (3, 1, 2)]

    udp_port = comm1.start_udp_receiver(port=0, bind_host="127.0.0.1")
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as cli:
            cli.settimeout(2.0)
            cli.sendto(json.dumps(marks).encode("utf-8"), ("127.0.0.1", udp_port))
            ack = json.loads(cli.recvfrom(4096)[0].decode("utf-8"))
            assert ack["status"] == "ok" and ack["shanghuo_count"] == 2 and ack["zhuaqu_count"] == 2

            cli.sendto(b"{broken-json", ("127.0.0.1", udp_port))
            assert json.loads(cli.recvfrom(4096)[0].decode("utf-8"))["status"] == "error"

        assert comm1.get_tasks(timeout=1.0) == (sh, zq)
    finally:
        comm1.close()
