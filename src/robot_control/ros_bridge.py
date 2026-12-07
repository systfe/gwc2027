"""总控唯一共享 ROS 2 适配层（全总控共用 1 个 rclpy 节点与后台 spin 线程）。"""

from collections import deque, namedtuple
import json
import math
import threading
import time

from action_msgs.msg import GoalStatus
from builtin_interfaces.msg import Duration as RosDuration
from cv_bridge import CvBridge
from geometry_msgs.msg import PoseStamped, Twist
from interfaces.msg import DetectionArray
from nav2_msgs.action import NavigateToPose, Spin
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import Image
from std_msgs.msg import Int32MultiArray, String
from tf2_ros import Buffer, TransformException, TransformListener

Pose2D = namedtuple("Pose2D", "x y yaw")
DetectionItem = namedtuple("DetectionItem", "class_id class_name confidence center_x center_y width height")
DetectionSnapshot = namedtuple("DetectionSnapshot", "image_width image_height inference_duration detections received_at")


def _quat_to_yaw(x, y, z, w):
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


class RosBridge:
    """封装 TF、Nav2 Action、/cmd_vel、/actuator_cmd、视觉话题与 /fleet/sync。"""

    def __init__(self, cfg, node_name="robot_control_node"):
        self._cfg = cfg
        self._owns_rclpy = False
        if not rclpy.ok():
            rclpy.init(args=None)
            self._owns_rclpy = True

        self._node = Node(node_name)
        self._bridge = CvBridge()
        self._closed = False

        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self._node, spin_thread=False)

        self._nav_client = ActionClient(self._node, NavigateToPose, "navigate_to_pose")
        self._spin_client = ActionClient(self._node, Spin, "spin")
        self._goal_lock = threading.Lock()
        self._active_goal_handle = None

        cmd_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )
        # 与步 7 视觉节点一致：640x480 图像需 RELIABLE 保障分片重组，depth=1 防旧帧积压
        image_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        sync_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=20,
        )

        self._cmd_vel_pub = self._node.create_publisher(Twist, cfg["cmd_vel_topic"], cmd_qos)
        self._actuator_pub = self._node.create_publisher(Int32MultiArray, cfg["actuator_topic"], cmd_qos)
        self._sync_pub = self._node.create_publisher(String, cfg["fleet_sync_topic"], sync_qos)

        self._media_lock = threading.Lock()
        self._latest_image = None
        self._latest_detections = None

        self._sync_cond = threading.Condition(threading.Lock())
        self._sync_queue = deque(maxlen=64)

        self._node.create_subscription(Image, cfg["image_topic"], self._on_image, image_qos)
        self._node.create_subscription(DetectionArray, cfg["detections_topic"], self._on_detections, cmd_qos)
        self._node.create_subscription(String, cfg["fleet_sync_topic"], self._on_sync, sync_qos)

        self._executor = SingleThreadedExecutor()
        self._executor.add_node(self._node)
        self._stop_event = threading.Event()
        self._spin_thread = threading.Thread(target=self._spin_loop, name="robot_control_spin", daemon=True)
        self._spin_thread.start()

    def _spin_loop(self):
        while not self._stop_event.is_set() and rclpy.ok():
            try:
                self._executor.spin_once(timeout_sec=0.02)
            except Exception as exc:
                if not self._stop_event.is_set() and rclpy.ok():
                    self._node.get_logger().error(f"ROS 后台事件循环异常：{exc}")
                break

    def _on_image(self, msg):
        try:
            frame_bgr = self._bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        except Exception as exc:
            self._node.get_logger().error(f"彩色图像解码失败：{exc}", throttle_duration_sec=2.0)
            return
        if frame_bgr is None or frame_bgr.size == 0:
            return
        with self._media_lock:
            self._latest_image = (frame_bgr.copy(), time.monotonic())

    def _on_detections(self, msg):
        items = tuple(
            DetectionItem(
                int(d.class_id),
                str(d.class_name),
                float(d.confidence),
                float(d.center_x),
                float(d.center_y),
                float(d.width),
                float(d.height),
            )
            for d in msg.detections
        )
        snap = DetectionSnapshot(
            int(msg.image_width),
            int(msg.image_height),
            float(msg.inference_duration),
            items,
            time.monotonic(),
        )
        with self._media_lock:
            self._latest_detections = snap

    def _on_sync(self, msg):
        try:
            payload = json.loads(msg.data)
        except json.JSONDecodeError as exc:
            self._node.get_logger().warning(f"忽略非法 /fleet/sync JSON：{exc}")
            return
        if not isinstance(payload, dict):
            return
        with self._sync_cond:
            self._sync_queue.append(payload)
            self._sync_cond.notify_all()

    def is_nav_ready(self):
        return bool(self._nav_client.server_is_ready())

    def is_spin_ready(self):
        return bool(self._spin_client.server_is_ready())

    def has_chassis_subscriber(self):
        subs = self._node.get_subscriptions_info_by_topic(self._cfg["cmd_vel_topic"])
        return any(s.node_name == "stm32_chassis_node" for s in subs)

    def has_vision_publisher(self):
        return len(self._node.get_publishers_info_by_topic(self._cfg["detections_topic"])) > 0

    def can_transform(self, target_frame, source_frame):
        return bool(self._tf_buffer.can_transform(target_frame, source_frame, Time()))

    def get_pose(self, target_frame="map", source_frame="base_link", timeout=0.5):
        deadline = time.monotonic() + max(0.0, timeout)
        while True:
            try:
                tf = self._tf_buffer.lookup_transform(target_frame, source_frame, Time())
                tr = tf.transform.translation
                rot = tf.transform.rotation
                return Pose2D(float(tr.x), float(tr.y), _quat_to_yaw(rot.x, rot.y, rot.z, rot.w))
            except TransformException:
                if time.monotonic() >= deadline:
                    return None
                time.sleep(0.02)

    def _await_future(self, future, timeout):
        deadline = time.monotonic() + timeout
        while not future.done():
            if time.monotonic() >= deadline:
                return False, None
            time.sleep(0.02)
        return True, future.result()

    def navigate_to_pose(self, x, y, yaw, timeout=20.0):
        if not self._nav_client.wait_for_server(timeout_sec=min(timeout, 3.0)):
            raise RuntimeError("Nav2 /navigate_to_pose 不可用，请确认导航栈已启动。")
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = "map"
        goal.pose.header.stamp = self._node.get_clock().now().to_msg()
        goal.pose.pose.position.x = float(x)
        goal.pose.pose.position.y = float(y)
        goal.pose.pose.orientation.z = math.sin(yaw / 2.0)
        goal.pose.pose.orientation.w = math.cos(yaw / 2.0)
        return self._run_action(self._nav_client, goal, timeout)

    def spin(self, delta_yaw, timeout=10.0):
        if not self._spin_client.wait_for_server(timeout_sec=min(timeout, 3.0)):
            raise RuntimeError("Nav2 /spin 不可用，请确认 behavior_server 已启动。")
        goal = Spin.Goal()
        goal.target_yaw = float(delta_yaw)
        goal.time_allowance = RosDuration(sec=int(max(1.0, timeout)), nanosec=0)
        return self._run_action(self._spin_client, goal, timeout)

    def _run_action(self, client, goal, timeout):
        send_future = client.send_goal_async(goal)
        ok, handle = self._await_future(send_future, min(timeout, 5.0))
        if not ok or handle is None or not handle.accepted:
            return False
        with self._goal_lock:
            self._active_goal_handle = handle
        try:
            ok, wrapped = self._await_future(handle.get_result_async(), timeout)
            if not ok or wrapped is None:
                self._await_future(handle.cancel_goal_async(), 1.5)
                return False
            return int(wrapped.status) == GoalStatus.STATUS_SUCCEEDED
        finally:
            with self._goal_lock:
                if self._active_goal_handle is handle:
                    self._active_goal_handle = None

    def cancel_navigation(self):
        with self._goal_lock:
            handle = self._active_goal_handle
            self._active_goal_handle = None
        if handle is not None:
            self._await_future(handle.cancel_goal_async(), 1.0)

    def publish_cmd_vel(self, vx, vy, wz):
        msg = Twist()
        msg.linear.x = float(vx)
        msg.linear.y = float(vy)
        msg.angular.z = float(wz)
        self._cmd_vel_pub.publish(msg)

    def publish_actuator_slots(self, slots):
        flat = []
        for slot in slots:
            if len(slot) != 5:
                raise ValueError(f"执行器槽位须含 5 个整数，实际={slot!r}")
            flat.extend(int(v) for v in slot)
        self._actuator_pub.publish(Int32MultiArray(data=flat))

    def get_latest_image(self):
        with self._media_lock:
            if self._latest_image is None:
                return None
            frame, stamp = self._latest_image
            return frame.copy(), stamp

    def get_latest_detections(self):
        with self._media_lock:
            return self._latest_detections

    def publish_fleet_sync(self, payload):
        self._sync_pub.publish(String(data=json.dumps(payload, ensure_ascii=False)))

    def wait_fleet_sync(self, predicate, timeout):
        deadline = time.monotonic() + max(0.0, timeout)
        with self._sync_cond:
            while True:
                for idx, item in enumerate(self._sync_queue):
                    if predicate(item):
                        del self._sync_queue[idx]
                        return item
                remaining = deadline - time.monotonic()
                if remaining <= 0.0:
                    return None
                self._sync_cond.wait(timeout=remaining)

    def close(self):
        if self._closed:
            return
        self._closed = True
        self.cancel_navigation()
        self.publish_cmd_vel(0.0, 0.0, 0.0)
        self._stop_event.set()
        if self._spin_thread.is_alive():
            self._spin_thread.join(timeout=1.5)
        self._executor.shutdown()
        self._node.destroy_node()
        if self._owns_rclpy and rclpy.ok():
            rclpy.shutdown()
