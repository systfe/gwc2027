"""外置 AI 识别接口（TCP 传图 + UDP 收任务/ACK）与双车自由 JSON 协同（/fleet/sync）。"""

import json
from pathlib import Path
import socket
import struct
import threading
import time


def classify_ai_marks(marks):
    """解析外置 AI 标记列表，返回去重排序后的 (上货任务列表, 抓取任务列表)。"""
    if not isinstance(marks, list):
        raise ValueError(f"AI 任务标记须为列表，实际={type(marks).__name__}")

    shanghuo_set = set()
    zhuaqu_set = set()
    for item in marks:
        if not isinstance(item, dict):
            continue
        mode = item.get("mode")
        if mode == "grab_to_3rd":
            shanghuo_set.add((int(item["from"][2]), int(item["to"][2]), bool(item["to"][0])))
        elif mode == "grab_temp":
            side = int(bool(item["show_back"])) + int(bool(item.get("all_grab", False)))
            zhuaqu_set.add((int(item["from"][2]), side, int(item["face"][1])))

    shanghuo = sorted(shanghuo_set, key=lambda row: (not row[2], row[0], row[1]))
    zhuaqu = sorted(zhuaqu_set, key=lambda row: (row[1], row[0], row[2]))
    return shanghuo, zhuaqu


class CommControl:
    """统一管理外置 AI 端连接与双车自由 JSON 协同。"""

    def __init__(self, bridge, robot_id, ai_server_host="192.168.3.111", ai_image_port=5008, ai_udp_listen_port=5006):
        self._bridge = bridge
        self._robot_id = int(robot_id)
        self._ai_server_host = ai_server_host
        self._ai_image_port = int(ai_image_port)
        self._ai_udp_listen_port = int(ai_udp_listen_port)

        self._udp_socket = None
        self._udp_thread = None
        self._udp_bound_port = None
        self._stop_event = threading.Event()

        self._data_cond = threading.Condition(threading.Lock())
        self._shanghuo_tasks = []
        self._zhuaqu_tasks = []

    def set_bridge(self, bridge):
        self._bridge = bridge

    @property
    def bound_udp_port(self):
        return self._udp_bound_port

    # ==================== 双车自由 JSON 协同（/fleet/sync） ====================

    def send_sync(self, payload):
        envelope = dict(payload)
        envelope["sender_id"] = self._robot_id
        envelope.setdefault("timestamp", time.time())
        self._bridge.publish_fleet_sync(envelope)

    def wait_sync(self, predicate, timeout=10.0, ignore_self=True):
        def _match(msg):
            if ignore_self and msg.get("sender_id") == self._robot_id:
                return False
            return predicate(msg)

        return self._bridge.wait_fleet_sync(_match, timeout=timeout)

    def send_event(self, event, **extra):
        self.send_sync({"event": event, **extra})

    def wait_event(self, event, timeout=10.0):
        return self.wait_sync(lambda msg: msg.get("event") == event, timeout=timeout)

    # ==================== 外置 AI 识别端（TCP 传图 + UDP 收清单） ====================

    def send_photo(self, photo_path, timeout=10.0, host=None, port=None):
        """TCP 发送图像至外置 AI 端（8 字节大端长度头 + 图片字节）。"""
        data = Path(photo_path).read_bytes()
        target_host = self._ai_server_host if host is None else host
        target_port = self._ai_image_port if port is None else int(port)
        try:
            with socket.create_connection((target_host, target_port), timeout=timeout) as sock:
                sock.settimeout(timeout)
                sock.sendall(struct.pack("!Q", len(data)))
                sock.sendall(data)
            return True
        except OSError as exc:
            print(f"[外置AI传图失败] {target_host}:{target_port} -> {exc}")
            return False

    def start_udp_receiver(self, port=None, bind_host="0.0.0.0"):
        """幂等启动 UDP 任务接收线程，返回实际绑定端口。"""
        if self._udp_socket is not None and self._udp_bound_port is not None:
            return self._udp_bound_port

        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        sock.bind((bind_host, self._ai_udp_listen_port if port is None else int(port)))
        sock.settimeout(0.2)

        self._stop_event.clear()
        self._udp_socket = sock
        self._udp_bound_port = int(sock.getsockname()[1])
        self._udp_thread = threading.Thread(target=self._udp_loop, name="comm_ai_udp", daemon=True)
        self._udp_thread.start()
        return self._udp_bound_port

    def _send_udp_ack(self, addr, ack):
        if self._udp_socket is None:
            return
        try:
            self._udp_socket.sendto(json.dumps(ack, ensure_ascii=False).encode("utf-8"), addr)
        except OSError as exc:
            print(f"[UDP ACK 失败] {addr}: {exc}")

    def _udp_loop(self):
        while not self._stop_event.is_set():
            try:
                raw_data, addr = self._udp_socket.recvfrom(8192)
            except socket.timeout:
                continue
            except OSError:
                break

            try:
                marks = json.loads(raw_data.decode("utf-8"))
                shanghuo, zhuaqu = classify_ai_marks(marks)
            except (UnicodeDecodeError, json.JSONDecodeError, ValueError, KeyError, TypeError) as exc:
                print(f"[UDP 非法任务包] {addr}: {exc}")
                self._send_udp_ack(addr, {"status": "error", "message": str(exc)})
                continue

            with self._data_cond:
                self._shanghuo_tasks = sorted(
                    set(self._shanghuo_tasks) | set(shanghuo),
                    key=lambda row: (not row[2], row[0], row[1]),
                )
                self._zhuaqu_tasks = sorted(
                    set(self._zhuaqu_tasks) | set(zhuaqu),
                    key=lambda row: (row[1], row[0], row[2]),
                )
                sh_n, zq_n = len(self._shanghuo_tasks), len(self._zhuaqu_tasks)
                self._data_cond.notify_all()

            self._send_udp_ack(addr, {"status": "ok", "received": len(marks), "shanghuo_count": sh_n, "zhuaqu_count": zq_n})

    def get_tasks(self, timeout=0.05, min_shanghuo=2, min_zhuaqu=2):
        """事件等待直至收齐任务，超时返回 ([], [])。"""
        deadline = time.monotonic() + max(0.0, timeout)
        with self._data_cond:
            while True:
                if len(self._shanghuo_tasks) >= min_shanghuo and len(self._zhuaqu_tasks) >= min_zhuaqu:
                    return list(self._shanghuo_tasks), list(self._zhuaqu_tasks)
                remaining = deadline - time.monotonic()
                if remaining <= 0.0:
                    return [], []
                self._data_cond.wait(timeout=remaining)

    def clear_tasks(self):
        with self._data_cond:
            self._shanghuo_tasks.clear()
            self._zhuaqu_tasks.clear()

    def close(self):
        self._stop_event.set()
        if self._udp_socket is not None:
            try:
                self._udp_socket.close()
            finally:
                self._udp_socket = None
                self._udp_bound_port = None
        if self._udp_thread is not None and self._udp_thread.is_alive():
            self._udp_thread.join(timeout=1.0)
            self._udp_thread = None
