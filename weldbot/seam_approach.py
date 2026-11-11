"""C: walk the follower to the detected seam start, switch the laser on, nudge the dot onto the
start point, then hand over to the policy.

1. top-camera frame -> SeamDetector -> right end (u, v)
2. three waypoints from config/seam_approach_tplate.json (linear in u, v; fitted on the demos by
   scripts/fit_seam_approach.py): the demos' approach shape at 33 %, 66 % and the laser-on pose.
   Walked at deg_s in joint space with the hand interlock checked every step; gripper kept open.
3. gripper -> laser_press_gripper (laser on), wait, find the green dot in the top image.
4. dot servo: probe shoulder_pan and wrist_flex by +PROBE_DEG each to measure how the dot moves
   (2x2 image Jacobian), then up to MAX_ITERS corrections, each joint at most STEP_DEG per step and
   TOTAL_DEG overall, until the dot is within TOL_PX of target = right end + demo dot offset.
   No dot -> no servo (logged), the policy starts anyway.
The follower port is closed afterwards with torque on, so the arm holds the pose for the policy.
"""
from __future__ import annotations

import json
from pathlib import Path
import sys
import time

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
MODEL = ROOT / "config/seam_approach_tplate.json"
ARM = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_yaw", "wrist_roll"]
PROBE_DEG, STEP_DEG, TOTAL_DEG, TOL_PX, MAX_ITERS = 2.0, 3.0, 8.0, 6.0, 6


def green_dot(rgb):
    hsv = cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV)
    m = ((hsv[..., 0] >= 45) & (hsv[..., 0] <= 90) & (hsv[..., 1] >= 90) & (hsv[..., 2] >= 200)).astype(np.uint8)
    n, _, st, cen = cv2.connectedComponentsWithStats(m)
    if n < 2:
        return None
    k = 1 + int(np.argmax(st[1:, cv2.CC_STAT_AREA]))
    return cen[k] if 3 <= st[k, cv2.CC_STAT_AREA] <= 3000 else None


class TopCamera:
    def __init__(self):
        from lerobot_camera_weldbot_zmq import WeldbotZMQCamera, WeldbotZMQCameraConfig
        self.cam = WeldbotZMQCamera(WeldbotZMQCameraConfig(role="top", width=640, height=480, fps=30))
        self.cam.connect()

    def frame(self):
        return self.cam.async_read()

    def dot(self, n=5):
        pts = [p for p in (green_dot(self.frame()) for _ in range(n)) if p is not None]
        return np.median(pts, 0) if len(pts) >= max(2, n // 2) else None

    def close(self):
        self.cam.disconnect()


def predict(right, model):
    f = np.array([1.0, right[0], right[1]])
    return [dict(zip(model["joints"], f @ np.array(w["W"]))) for w in model["waypoints"]]


def walk(bus, pose, deg_s, interlock=None, hz=50, keys=ARM, timeout_s=None):
    target = {k: float(v) for k, v in bus.sync_read("Present_Position").items()}
    gap = max(abs(pose[k] - target[k]) for k in keys)
    deadline = time.monotonic() + (timeout_s or gap / deg_s + 10.0)
    step = deg_s / hz
    while max(abs(pose[k] - target[k]) for k in keys) > 0.2:
        if interlock and (problem := interlock.problem()):
            bus.sync_write("Goal_Position", bus.sync_read("Present_Position", normalize=False), normalize=False)
            sys.exit(f"끝점 접근 중 정지(손 감시): {problem}")
        for k in keys:
            target[k] += max(-step, min(step, pose[k] - target[k]))
        bus.sync_write("Goal_Position", target)
        if time.monotonic() > deadline:
            sys.exit("끝점 접근 시간 초과")
        time.sleep(1 / hz)
    time.sleep(0.4)


def approach(port, interlock=None, deg_s=15.0, servo=True, log=print):
    from lerobot_robot_so102 import SO102Follower, SO102FollowerConfig
    from weldbot.seam_endpoint import SeamDetector
    model = json.loads(MODEL.read_text())
    cam = TopCamera()
    report = {}
    try:
        det = SeamDetector().detect(cam.frame())
        if not det["ok"]:
            sys.exit(f"상단 카메라에서 T판 용접선을 찾지 못함 (점수 {det['score']:.2f})")
        target_px = np.array(det["right"]) + np.array(model["dot_offset_px"])
        report.update(right=det["right"], score=round(det["score"], 3), target_px=target_px.round(1).tolist())
        poses = predict(det["right"], model)
        log(f"용접선 시작 끝점 {det['right']} (점수 {det['score']:.2f}) → 접근 경유점 {len(poses)}개, {deg_s:.0f}°/s")
        follower = SO102Follower(SO102FollowerConfig(port=port, id="so102_follower"))
        bus = follower.bus
        bus.connect()
        try:
            for pose in poses:
                walk(bus, pose, deg_s, interlock)
            press = model["laser_press_gripper"]
            walk(bus, {"gripper": press}, 30.0, interlock, keys=["gripper"], timeout_s=8)
            time.sleep(0.4)
            if not servo:
                return report
            dot = cam.dot()
            if dot is None:
                log("레이저 점을 찾지 못해 점 보정 생략")
                report["servo"] = "no_dot"
                return report
            err = dot - target_px
            log(f"레이저 점 {dot.round(1).tolist()} / 목표 {target_px.round(1).tolist()} (오차 {np.hypot(*err):.1f}px)")
            present = {k: float(v) for k, v in bus.sync_read("Present_Position").items()}
            jac = []
            for k in ("shoulder_pan", "wrist_flex"):  # probe each joint, measure the dot shift
                walk(bus, {**present, k: present[k] + PROBE_DEG}, 10.0, interlock)
                moved = cam.dot()
                walk(bus, present, 10.0, interlock)
                if moved is None:
                    log(f"{k} 탐색 중 레이저 점을 잃어 점 보정 생략")
                    report["servo"] = "lost_dot"
                    return report
                jac.append((moved - dot) / PROBE_DEG)
            J = np.array(jac).T  # px per degree, columns pan / wrist_flex
            if abs(np.linalg.det(J)) < 1e-3:
                log("레이저 점이 관절에 거의 반응하지 않아 점 보정 생략")
                report["servo"] = "singular"
                return report
            total = np.zeros(2)
            for it in range(MAX_ITERS):
                dot = cam.dot()
                if dot is None:
                    break
                err = dot - target_px
                if np.hypot(*err) <= TOL_PX:
                    break
                d = np.clip(np.linalg.solve(J, -err), -STEP_DEG, STEP_DEG)
                d = np.clip(total + d, -TOTAL_DEG, TOTAL_DEG) - total
                total += d
                walk(bus, {**present, "shoulder_pan": present["shoulder_pan"] + total[0],
                           "wrist_flex": present["wrist_flex"] + total[1]}, 10.0, interlock)
            final = cam.dot()
            report.update(servo="done", correction_deg=total.round(2).tolist(),
                          final_err_px=None if final is None else round(float(np.hypot(*(final - target_px))), 1))
            log(f"점 보정 완료: pan {total[0]:+.1f}°, wrist_flex {total[1]:+.1f}°, 남은 오차 {report['final_err_px']}px")
            return report
        finally:
            bus.port_handler.closePort()  # torque stays on: the policy starts from this pose
    finally:
        cam.close()
