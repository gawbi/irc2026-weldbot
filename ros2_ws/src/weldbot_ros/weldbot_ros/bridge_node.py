"""WeldBot ↔ ROS 2 브리지 노드.

WeldBot 제어 서버(FastAPI, 디지털 트윈 + 실기)를 ROS 2 그래프에 노출한다.
  발행
    /joint_states            sensor_msgs/JointState   (실기 연결 시 실기 엔코더, 아니면 시뮬 트윈)
    /joint_states_sim        sensor_msgs/JointState   (항상 시뮬 트윈)
    /weldbot/torch_tip       geometry_msgs/PointStamped
    /weldbot/bead            visualization_msgs/Marker (증착 비드, SPHERE_LIST)
    /weldbot/seam            visualization_msgs/Marker (용접선, LINE_STRIP)
    /weldbot/plan_path       nav_msgs/Path            (최근 계획의 토치 팁 경로)
    /weldbot/status          std_msgs/String (JSON)
    /weldbot/wrist_camera/image/compressed  sensor_msgs/CompressedImage (실물 손목 카메라 시점, 2 Hz)
    /weldbot/wrist_camera/camera_info       sensor_msgs/CameraInfo
    TF  gripper_link → tcp                  (활성 용접봉/토치 끝 — 공구 교체·장착 보정 즉시 반영, E63)
        wrist_yaw_link → wrist_camera_optical (손목 카메라 광학 프레임 — 손-눈 보정 결과 반영)
  구독
    /weldbot/instruction     std_msgs/String  → 에이전트(OpenClaw/내장)에 자연어 지시 전달
    /weldbot/set_tool        std_msgs/String  → 용접봉/토치 프로파일 교체(config/tools.json 이름)
  서비스 (std_srvs/Trigger)
    /weldbot/scan  /weldbot/plan  /weldbot/execute_sim  /weldbot/execute_real  /weldbot/stop  /weldbot/home
robot_state_publisher 가 /joint_states + URDF(weldbot.urdf) 로 TF 를 만든다 → RViz 표시.
"""
from __future__ import annotations

import json
import threading

import httpx
import rclpy
from geometry_msgs.msg import Point, PointStamped, PoseStamped, TransformStamped
from nav_msgs.msg import Path
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, CompressedImage, JointState
from tf2_ros import TransformBroadcaster
from std_msgs.msg import ColorRGBA, String
from std_srvs.srv import Trigger
from visualization_msgs.msg import Marker

JOINTS = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_yaw", "wrist_roll", "gripper"]


class WeldBotBridge(Node):
    def __init__(self):
        super().__init__("weldbot_bridge")
        self.declare_parameter("server", "http://127.0.0.1:8765")
        self.declare_parameter("rate_hz", 25.0)
        self.declare_parameter("frame", "world")         # 용접선·비드·끝점은 MuJoCo world 좌표(받침대 높이 포함) → world→base_link TF 발행
        self.base = self.get_parameter("server").value.rstrip("/")
        self.frame = self.get_parameter("frame").value
        self.http = httpx.Client(base_url=self.base, timeout=120)
        # 콜백 그룹 분리 + MultiThreadedExecutor: 수 초 걸리는 scan/plan 서비스가 /joint_states·TF 발행과
        # stop 서비스를 막지 않게(리뷰 M)
        g_rt, g_slow, g_srv, g_stop = (MutuallyExclusiveCallbackGroup() for _ in range(4))
        self.pub_js = self.create_publisher(JointState, "/joint_states", 10)
        self.pub_js_sim = self.create_publisher(JointState, "/joint_states_sim", 10)
        self.pub_tip = self.create_publisher(PointStamped, "/weldbot/torch_tip", 10)
        self.pub_bead = self.create_publisher(Marker, "/weldbot/bead", 10)
        self.pub_seam = self.create_publisher(Marker, "/weldbot/seam", 10)
        self.pub_path = self.create_publisher(Path, "/weldbot/plan_path", 10)
        self.pub_status = self.create_publisher(String, "/weldbot/status", 10)
        self.create_subscription(String, "/weldbot/instruction", self.on_instruction, 10)
        self.create_subscription(String, "/weldbot/set_tool", self.on_set_tool, 10, callback_group=g_srv)
        self.tf = TransformBroadcaster(self)
        self.frames = {}
        self.pub_wimg = self.create_publisher(CompressedImage, "/weldbot/wrist_camera/image/compressed", 2)
        self.pub_winfo = self.create_publisher(CameraInfo, "/weldbot/wrist_camera/camera_info", 2)
        self.create_timer(0.1, self.tf_tick, callback_group=g_rt)
        self.create_timer(0.5, self.wrist_tick, callback_group=g_slow)
        for name, fn in [("scan", self.srv_scan), ("plan", self.srv_plan), ("execute_sim", self.srv_exec_sim),
                         ("execute_real", self.srv_exec_real), ("stop", self.srv_stop), ("home", self.srv_home)]:
            self.create_service(Trigger, f"/weldbot/{name}", fn, callback_group=g_stop if name == "stop" else g_srv)
        self.last_plan = None
        self.bead_n = 0
        self.bead_seq = None
        self.bead_pts = []
        self.create_timer(1.0 / self.get_parameter("rate_hz").value, self.tick, callback_group=g_rt)
        self.create_timer(1.0, self.slow_tick, callback_group=g_slow)
        self.get_logger().info(f"WeldBot bridge → {self.base}")

    # ------------------------------------------------------------ 공구·카메라 프레임(E63)
    def tf_tick(self):
        self._tf_n = getattr(self, "_tf_n", 0) + 1
        if not self.frames or self._tf_n % 20 == 0:          # 2 s 마다 갱신(공구 교체·보정 반영)
            try:
                self.frames = self.http.get("/api/frames", timeout=1.0).json()
            except Exception:
                return
        now = self.get_clock().now().to_msg()
        for child, key in (("base_link", "base_link"), ("tcp", "tcp"), ("wrist_camera_optical", "wrist_camera_optical")):
            f = self.frames.get(key)
            if not f:
                continue
            t = TransformStamped()
            t.header.stamp = now; t.header.frame_id = f["parent"]; t.child_frame_id = child
            t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = f["xyz"]
            (t.transform.rotation.x, t.transform.rotation.y, t.transform.rotation.z, t.transform.rotation.w) = f["quat_xyzw"]
            self.tf.sendTransform(t)

    def wrist_tick(self):
        info = self.frames.get("wrist_camera_info")
        if not info:
            return
        try:
            jpg = self.http.get("/api/camera/wrist_cam_real.jpg", timeout=2.0).content
        except Exception:
            return
        now = self.get_clock().now().to_msg()
        im = CompressedImage(); im.header.stamp = now; im.header.frame_id = "wrist_camera_optical"
        im.format = "jpeg"; im.data = jpg
        self.pub_wimg.publish(im)
        ci = CameraInfo(); ci.header = im.header; ci.width = info["width"]; ci.height = info["height"]
        ci.k = [float(v) for v in info["K"]]; ci.distortion_model = "plumb_bob"; ci.d = [0.0] * 5
        ci.p = [ci.k[0], 0.0, ci.k[2], 0.0, 0.0, ci.k[4], ci.k[5], 0.0, 0.0, 0.0, 1.0, 0.0]
        self.pub_winfo.publish(ci)

    def on_set_tool(self, msg):
        try:
            r = self.http.post("/api/tool", json={"name": msg.data.strip()}, timeout=30.0)
            self.get_logger().info(f"set_tool {msg.data}: HTTP {r.status_code}")
            self.frames = {}
        except Exception as e:
            self.get_logger().warn(f"set_tool 실패: {e}")

    # ------------------------------------------------------------ 주기 발행
    def _js(self, q):
        m = JointState()
        m.header.stamp = self.get_clock().now().to_msg()
        m.name = JOINTS
        m.position = [float(v) for v in q[:7]]
        return m

    def tick(self):
        try:
            s = self.http.get("/api/status", timeout=1.0).json()
        except Exception as e:
            self.get_logger().warn(f"server unreachable: {e}", throttle_duration_sec=5.0)
            return
        q_sim = s["q"]
        self.pub_js_sim.publish(self._js(q_sim))
        real = s.get("real") or {}
        q = real.get("q") if real.get("connected") and real.get("q") else q_sim
        self.pub_js.publish(self._js(q))
        tip = PointStamped()
        tip.header.stamp = self.get_clock().now().to_msg()
        tip.header.frame_id = self.frame
        tip.point = Point(x=float(s["tip"][0]), y=float(s["tip"][1]), z=float(s["tip"][2]))
        self.pub_tip.publish(tip)
        st = String()
        st.data = json.dumps({k: s.get(k) for k in ("exec", "real", "plans", "workpiece", "detected")}, ensure_ascii=False)
        self.pub_status.publish(st)
        # 비드: 증분 수신
        if s.get("bead_seq") != self.bead_seq:
            self.bead_seq, self.bead_n, self.bead_pts = s.get("bead_seq"), 0, []
        if s.get("bead_n", 0) > self.bead_n:
            b = self.http.get("/api/bead", params={"since": self.bead_n}, timeout=1.0).json()
            self.bead_pts += b["points"]
            self.bead_n = b["n"]
            self.publish_points(self.pub_bead, self.bead_pts, Marker.SPHERE_LIST, 0.003, (1.0, 0.45, 0.1, 1.0), "bead")

    def slow_tick(self):
        try:
            s = self.http.get("/api/status", timeout=1.0).json()
        except Exception:
            return
        plans = s.get("plans") or []
        if plans and plans[-1]["plan_id"] != self.last_plan:
            self.last_plan = plans[-1]["plan_id"]
            try:
                p = self.http.get(f"/api/plan/{self.last_plan}", params={"stride": 5}).json()
            except Exception:
                return
            path = Path()
            path.header.frame_id = self.frame
            path.header.stamp = self.get_clock().now().to_msg()
            for xyz in p["tip"]:
                ps = PoseStamped()
                ps.header = path.header
                ps.pose.position = Point(x=float(xyz[0]), y=float(xyz[1]), z=float(xyz[2]))
                ps.pose.orientation.w = 1.0
                path.poses.append(ps)
            self.pub_path.publish(path)
            for sm in p.get("seams", []):
                self.publish_points(self.pub_seam, sm["points"], Marker.LINE_STRIP, 0.002, (0.1, 0.9, 1.0, 1.0), "seam")

    def publish_points(self, pub, pts, mtype, scale, rgba, ns):
        mk = Marker()
        mk.header.frame_id = self.frame
        mk.header.stamp = self.get_clock().now().to_msg()
        mk.ns, mk.id, mk.type, mk.action = ns, 0, mtype, Marker.ADD
        mk.scale.x = mk.scale.y = mk.scale.z = scale
        mk.pose.orientation.w = 1.0
        mk.color = ColorRGBA(r=rgba[0], g=rgba[1], b=rgba[2], a=rgba[3])
        mk.points = [Point(x=float(p[0]), y=float(p[1]), z=float(p[2])) for p in pts]
        pub.publish(mk)

    # ------------------------------------------------------------ 서비스/지시
    def _call(self, resp, method, path, **kw):
        try:
            r = getattr(self.http, method)(path, **kw)
            resp.success = r.status_code < 400
            resp.message = r.text[:2000]
        except Exception as e:
            resp.success, resp.message = False, repr(e)
        return resp

    def srv_scan(self, req, resp):
        return self._call(resp, "post", "/api/scan")

    def srv_plan(self, req, resp):
        return self._call(resp, "post", "/api/plan", json={"params": {}, "source": "auto"})

    def _exec(self, resp, target):
        try:
            s = self.http.get("/api/status").json()
            pid = s["plans"][-1]["plan_id"]
        except Exception as e:
            resp.success, resp.message = False, f"계획 없음: {e!r}"
            return resp
        return self._call(resp, "post", "/api/execute", json={"plan_id": pid, "target": target})

    def srv_exec_sim(self, req, resp):
        return self._exec(resp, "sim")

    def srv_exec_real(self, req, resp):
        return self._exec(resp, "real")

    def srv_stop(self, req, resp):
        return self._call(resp, "post", "/api/stop")

    def srv_home(self, req, resp):
        return self._call(resp, "post", "/api/home")

    def on_instruction(self, msg: String):
        self.get_logger().info(f"instruction: {msg.data}")

        def run():
            try:
                r = self.http.post("/api/agent/chat", json={"message": msg.data, "session": "ros2"}, timeout=600)
                self.get_logger().info(f"agent: {r.text[:500]}")
            except Exception as e:
                self.get_logger().error(f"agent call failed: {e!r}")
        threading.Thread(target=run, daemon=True).start()


def main():
    rclpy.init()
    node = WeldBotBridge()
    try:
        ex = MultiThreadedExecutor(num_threads=4)
        ex.add_node(node)
        ex.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
