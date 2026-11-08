"""WeldBot 제어 서버 (FastAPI) — 디지털 트윈 + 실기 + 비전 + 계획 + 에이전트 API.

실행: uvicorn weldbot.server:app --host 0.0.0.0 --port 8765
흐름(시뮬 우선 게이트):
  scan(비전) → plan(계획+검증 리포트+물리 시뮬 자동 실행) → preview(고스트) → execute sim
  → [시뮬 검증 통과한 plan 만] execute real
에이전트(OpenClaw 스킬/내장 에이전트)는 같은 REST API 를 도구로 사용한다.
"""
from __future__ import annotations

import asyncio
import base64
import json
import os
import threading
import time
from collections import deque

import weldbot  # noqa: F401  (GL 백엔드 설정)
import cv2
import mujoco
import numpy as np
from fastapi import FastAPI, HTTPException, Request, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse, JSONResponse, Response, RedirectResponse
from fastapi.staticfiles import StaticFiles
from pydantic import BaseModel

from .hardware import RealArm, load_calibration, make_bus, find_port, lerobot_pos_to_rad
from .render import CamRenderer, camera_matrices
from .scene import ALL_JOINTS, HOME_Q, ROOT, SERVO, build_model, make_workpiece
from .sim import SimRobot, bead_deviation
from .backlash import load_backlash
from .twin_sync import estimate_workpiece, needs_sync, plausible
from .camcal import detect_corners, mask_markers, refine_extrinsics
from .imgq import denoise_if_needed, quality as image_quality
from .inspect import metrics as inspect_metrics, vlm_inspect
from .vision import detect_seams, fuse_joint_type, seam_error_mm, vlm_classify
from .weld_planner import DT, WeldParams, WeldPlanner, plan_with_fallback

SCAN_Q = [1.5, 0.0, 0.8, -1.0, 0.0, 0.0, 0.0]
REAL_GRIPPER_RGBA = (0.45, 0.2, 0.65, 1)    # 실물 그리퍼 보라(seamdet 학습 색 중심값)
REAL_WORKPIECE_RGBA = (0.06, 0.06, 0.07, 1)
LEAD_STEPS = 6      # 명령 선행 스텝(50 Hz → 120 ms), E17 최적값
START_TOL = 0.10    # 실기 시작 자세 허용 오차(rad). 남은 차이는 RealArm 스텝 제한(2.4 rad/s)으로 램프   # 팔을 카메라 시야 밖으로
ROBOT_BODIES = ["base_link", "shoulder_link", "upper_arm_link", "lower_arm_link", "wrist_flex_link",
                "wrist_yaw_link", "gripper_link", "jaw_link", "torch"]
LLM_URL = os.environ.get("WELDBOT_LLM_URL", "http://127.0.0.1:8080/v1")
OPENCLAW_URL = os.environ.get("OPENCLAW_URL", "http://127.0.0.1:18789/v1")
OPENCLAW_TOKEN = os.environ.get("OPENCLAW_GATEWAY_TOKEN", "")


# LLM 이 열거형 대신 한국어/동의어를 넘기는 경우(E24: weave="삼각") 정규화
_ENUM_ALIASES = {
    "weave": {"none": "none", "없음": "none", "무": "none", "직선": "none", "no": "none", "off": "none",
              "zigzag": "zigzag", "지그재그": "zigzag", "사인": "zigzag", "sine": "zigzag",
              "triangle": "triangle", "삼각": "triangle", "삼각형": "triangle", "triangular": "triangle",
              "circle": "circle", "원": "circle", "원형": "circle", "circular": "circle",
              "crescent": "crescent", "초승달": "crescent", "반달": "crescent"},
    "technique": {"push": "push", "전진": "push", "전진법": "push", "forehand": "push",
                  "drag": "drag", "pull": "drag", "후진": "drag", "후진법": "drag", "backhand": "drag"},
}


def normalize_params(params: dict | None) -> dict:
    out = dict(params or {})
    for key, table in _ENUM_ALIASES.items():
        v = out.get(key)
        if isinstance(v, str):
            k = v.strip().lower().replace(" 위빙", "").replace("위빙", "").strip() or v
            out[key] = table.get(k, table.get(v.strip().lower(), v))
    for k, v in list(out.items()):          # "3mm", "5 mm/s" 같은 문자열 숫자
        if k.endswith(("_mm", "_deg", "_hz", "_mm_s")) and isinstance(v, str):
            import re
            m = re.search(r"-?\d+(\.\d+)?", v)
            if m:
                out[k] = float(m.group(0))
    return out


class Core:
    def __init__(self):
        self.real_hold_q = None     # 실기 전용 유지 자세(시뮬 트윈과 분리)
        self.lock = threading.RLock()
        self.events = deque(maxlen=200)
        self.plans = {}
        self.real: RealArm | None = None
        self.real_info = {}
        self.exec = None            # {"plan": Plan, "k": int, "target": "sim"|"real", "t0": float}
        self.bead_live = []
        self.bead_seq = 0
        self.last_scan = None       # {"img": rgb, "dbg": rgb, "seams": [...], "info": {...}}
        self.last_exec_plan = None  # 마지막으로 실행한 용접 계획(검사 기준)
        self.last_inspect_img = None
        self.last_inspect = None    # 마지막 검사 결과(보고서·UI 신호등)
        self.detected = None        # 비전 검출 seam 목록(계획에 사용)
        self.cam = None
        self.real_colors = os.environ.get("WELDBOT_REAL_COLORS", "0") == "1"   # 렌더만 실물 색(보라 그리퍼·검은 공작물)
        self.render_q = deque()
        from .tools import get_tool
        self.tool = get_tool()                 # 활성 용접봉/토치 프로파일(config/tools.json, E60)
        # 기본 시연 공작물은 config/demo.json; 환경변수로 개발 장면 선택 가능.
        from .demo_env import load as load_demo
        k0 = os.environ.get("WELDBOT_DEFAULT_WP", load_demo()["default"])
        self.set_workpiece(k0, x0=0.25 if k0.startswith("blocks") else 0.27)
        self.running = True
        self.thread = threading.Thread(target=self._loop, daemon=True)
        self.thread.start()

    # ---------------------------------------------------------------- 상태
    def log(self, kind, msg, **kw):
        e = {"t": round(time.time(), 2), "kind": kind, "msg": msg, **kw}
        self.events.append(e)
        return e

    def set_workpiece(self, kind="fillet", x0=0.27, y0=0.0, yaw_deg=0.0, keep_pose=False, items=None, block_mm=None):
        """keep_pose: 트윈 동기화처럼 '같은 장면의 공작물 위치만 갱신'이면 로봇 트윈 자세를 유지(실기와 어긋나지 않게)."""
        with self.lock:
            q_keep = self.sim.q.copy() if (keep_pose and hasattr(self, "sim")) else None
            if self.exec:
                raise HTTPException(409, "실행 중에는 공작물을 바꿀 수 없음")
            if kind == "layout":                     # 여러 판 배치(layout.py): 사람이 판을 정해진 자리에 깔고 시작
                from .layout import load_layout, make_layout
                items = items or load_layout()
                self.wp = make_layout(items)
                self.wp_args = dict(kind="layout", items=items)
            else:
                self.wp = make_workpiece(kind, x0=x0, y0=y0, yaw_deg=yaw_deg, block_mm=block_mm)
                self.wp_args = dict(kind=kind, x0=x0, y0=y0, yaw_deg=yaw_deg, **({"block_mm": block_mm} if block_mm else {}))
            self.m = build_model(self.wp, markers=True, tool=self.tool["name"])   # 마커(E49b) + 활성 공구(E60)
            if self.real is not None and hasattr(self.real, "set_model"):
                self.real.set_model(self.m)
            self.planner = WeldPlanner(self.m, HOME_Q)
            self.sim = SimRobot(self.m, HOME_Q if q_keep is None else list(q_keep))
            self.hold_q = np.array(HOME_Q if q_keep is None else q_keep, float)
            self.integ = np.zeros(6)
            self.bead_live = []
            self.bead_seq += 1
            # 공작물 판(version): 이전 공작물로 만든 계획을 실행하지 못하게(자율 임무가 옛 계획을 재사용, E55d)
            self.wp_version = getattr(self, "wp_version", 0) + 1
            self.detected = None
            self.last_scan = None
            self.cam = None
            self._body_ids = [self.m.body(b).id for b in ROBOT_BODIES]
            self.log("scene", f"공작물 설정: {self.wp.title}" + ("" if kind == "layout" else f" (x0={x0:.3f}, y0={y0:.3f}, yaw={yaw_deg:.0f}°)"))
        return self.wp

    def set_tool(self, name: str):
        """용접봉/토치 교체(사람이 물리적으로 바꾼 뒤 지정). 모델 재생성 → IK·충돌·시뮬 검증·중력 보상이 새 치수를 따름.
        공작물 판(wp_version)도 올라가므로 이전 공구로 만든 계획은 실행 거부."""
        from .tools import get_tool, set_active
        prof = get_tool(name)                 # 없는 이름이면 KeyError
        with self.lock:
            if self.exec:
                raise HTTPException(409, "실행 중에는 공구를 바꿀 수 없음")
            old = self.tool
            self.tool = prof
            try:
                self.set_workpiece(**self.wp_args)
            except Exception:
                self.tool = old             # 모델 재생성 실패 → 이전 공구 유지(리뷰 M)
                raise
            set_active(prof["name"])        # 성공한 뒤에만 기본 공구로 저장
        self.log("scene", f"공구 교체: {prof['label']} (길이 {prof['length']*1000:.0f} mm, 기본 조건 {prof.get('defaults', {})})")
        return prof

    def body_poses(self, d) -> list:
        out = []
        for b in self._body_ids:
            out.append([*np.round(d.xpos[b], 5).tolist(), *np.round(d.xquat[b], 5).tolist()])
        return out

    # ---------------------------------------------------------------- 50 Hz 제어 루프
    def _loop(self):
        nxt = time.time()
        while self.running:
            nxt += DT
            try:
                self._tick()
            except Exception as e:  # 루프는 죽지 않는다
                self.log("error", f"control loop: {e!r}")
                with self.lock:
                    self.exec = None
            time.sleep(max(0.0, nxt - time.time()))
            if time.time() - nxt > 0.5:
                nxt = time.time()

    def _tick(self):
        with self.lock:
            ex = self.exec
            if ex is not None:
                plan = ex["plan"]
                k = ex["k"]
                q_des = plan.q[min(k, len(plan.q) - 1)]
                # 명령 선행(E17): 지연+서보 동특성 보상, 120 ms 앞선 기준을 명령
                q_ff = plan.q[min(k + LEAD_STEPS, len(plan.q) - 1)]
                arc = bool(plan.arc[min(k, len(plan.q) - 1)])
                ex["k"] += 1
                if ex["k"] >= len(plan.q):
                    self.exec = None
                    self.hold_q = np.array(list(plan.q[-1]) + [0.0])
                    self.log("exec", f"실행 완료: plan {plan.id} ({ex['target']})", plan_id=plan.id)
                    if ex["target"] == "sim":
                        plan.sim["realtime_done"] = True
                        if ex.get("then") == "real":
                            # 시뮬 미리보기 → 실물: 미리보기가 끝나면 조건을 다시 확인하고 실기로 이어서 실행
                            ok = self.real is not None and self.real.connected and not self.real.estop
                            if ok:
                                try:
                                    qr = self.real.read()
                                    ok = bool(np.all(np.isfinite(qr[:6])) and
                                              np.max(np.abs(qr[:6] - plan.q[0])) <= START_TOL)
                                except Exception as e:      # 읽기 실패 → 실기 생략(안전 쪽으로)
                                    self.log("error", f"미리보기 후 실기 읽기 실패: {e!r}")
                                    ok = False
                            if ok:
                                self.real.resync()          # 명령 기준 = 실측 자세, 적분기 0
                                self.bead_live = []
                                self.bead_seq += 1
                                self.exec = {"plan": plan, "k": 0, "target": "real", "t0": time.time()}
                                self.log("exec", f"시뮬 미리보기 완료 → 실기 실행 시작: plan {plan.id}", plan_id=plan.id)
                            else:
                                self.log("safety", f"시뮬 미리보기 후 실기 조건 불충족(연결/비상정지/시작자세) → 실기 생략: plan {plan.id}")
            else:
                q_des = self.hold_q[:6]
                q_ff = q_des
                arc = False
            # 시뮬 트윈: 실기와 같은 보상 제어(명령 선행 + 중력 FF + 외부 적분 루프)
            q_cmd = q_ff + self.sim.gravity_offset(q_ff)
            self.integ += 3.0 * (q_des - self.sim.q[:6]) * DT
            self.integ = np.clip(self.integ, -0.15, 0.15)
            self.sim.step_cmd(q_cmd + self.integ, 0.0)
            # 실기
            # 실기는 '실기 실행' 중에만 계획을 따른다. 그 외(대기·시뮬 미리보기·시뮬 정지)에는
            # 시뮬 트윈 자세가 아닌 실기 자신의 유지 자세(real_hold_q)를 지킨다 → 계획 외 실기 동작 없음.
            if self.real is not None and self.real.connected:
                real_exec = ex is not None and ex["target"] == "real"
                try:
                    q_meas = self.real.read()
                    finite = bool(np.all(np.isfinite(q_meas)))
                    if not finite and getattr(self.real, "bad_reads", 0) >= 10:
                        raise IOError(f"서보 위치 읽기 연속 실패 {self.real.bad_reads}회")
                    q_r = q_rff = None
                    if self.real.estop:
                        pass                # 비상정지 중: 명령·유지자세 갱신 없음(해제 시 실측으로 재동기화)
                    elif getattr(self, "zero_unverified", False):
                        # 영점 미확인 = 읽기 전용: 유지 명령도 보내지 않음(중력 보상·적분·관절 한계 클램프·그리퍼 0 이
                        # 틀린 영점 기준이라 연결만 해도 팔이 움직였음, 10-27 실물). 서보는 연결 때 쓴 현재 자세를 유지,
                        # 트윈이 실물 자세를 따라간다.
                        if finite and ex is None:
                            self.hold_q = np.array(q_meas, float)
                    elif real_exec:
                        q_r, q_rff = q_des, q_ff
                        self.real_hold_q = np.array(q_des, float)
                    else:
                        if getattr(self, "real_hold_q", None) is None and finite:
                            self.real_hold_q = np.array(q_meas[:6], float)
                        q_r = q_rff = getattr(self, "real_hold_q", None)
                    if q_r is not None:
                        self.real.command(list(q_r) + [0.0], q_meas if finite else None,
                                          q_ff=list(q_rff) + [0.0])
                    if finite:
                        self.real_info["q"] = np.round(q_meas, 4).tolist()
                except Exception as e:
                    self.log("error", f"실기 통신 오류: {e!r} → 실기 비상정지")
                    self.real.estop = True          # 통신 이상 → 실기는 비상정지(현재 목표 유지)
                    if real_exec:
                        self.exec = None
                        self.hold_q = np.array(list(self.sim.q[:6]) + [0.0])
            elif ex is None and (tq := _teleop_q()) is not None:
                self.hold_q = np.array(tq, float)   # 텔레옵 미러링: 트윈이 실물을 따라감
                # 연속 회전 wrist_roll 이 ±180° 를 넘으면(같은 자세) 추종 제어가 반대로 한 바퀴 돌아감 → 그 관절만 바로 옮김
                k = ALL_JOINTS.index("wrist_roll")
                if abs(tq[k] - self.sim.q[k]) > np.pi:
                    self.sim.d.qpos[self.sim.qadr[k]] = tq[k]
                    self.sim.d.qvel[self.sim.m.jnt_dofadr[self.sim.m.joint("wrist_roll").id]] = 0.0
                    mujoco.mj_forward(self.sim.m, self.sim.d)
            if arc:
                p, a = self.sim.tip()
                plan = ex["plan"]
                if ex["target"] == "real" and self.real is not None and "q" in self.real_info:
                    # 실기 엔코더 값 → FK 로 실제 토치 위치
                    p, a, _ = self.planner.kin.fk(np.array(self.real_info["q"][:6]))
                dep = p + plan.params.standoff_mm / 1000 * a
                self.bead_live.append(np.round(dep, 4).tolist())

    def snapshot(self):
        with self.lock:
            d = self.sim.d
            p, a = self.sim.tip()
            ex = self.exec
            s = {
                "type": "state", "t": round(time.time(), 3),
                "q": np.round(self.sim.q, 4).tolist(),
                "poses": self.body_poses(d),
                "tip": np.round(p, 4).tolist(),
                "exec": None if ex is None else {
                    "plan_id": ex["plan"].id, "target": ex["target"], "then": ex.get("then"), "k": ex["k"], "n": len(ex["plan"].q),
                    "phase": ex["plan"].phase[min(ex["k"], len(ex["plan"].q) - 1)],
                    "arc": bool(ex["plan"].arc[min(ex["k"], len(ex["plan"].q) - 1)])},
                "real": {"connected": bool(self.real and self.real.connected), **self.real_info,
                         "estop": bool(self.real and self.real.estop), "mirror": getattr(self, "teleop_mirror", True)},
                "bead_seq": self.bead_seq, "bead_n": len(self.bead_live), "real_colors": self.real_colors,
                "auto": self.auto.status()["state"] if hasattr(self, "auto") else "idle",
                "tool": {"name": self.tool["name"], "label": self.tool["label"], "type": self.tool.get("type"),
                         "length_mm": round(self.tool["length"] * 1000, 1)},
                "scene_version": self.wp_version,
                "auto_n": self.auto.status()["missions"] if hasattr(self, "auto") else 0,
            }
            p_real = None
            q_real = None
            if self.real is not None and self.real.connected and "q" in self.real_info:
                q_real = self.real_info["q"]
            elif (q_real := _teleop_q()) is not None:
                s["real"].update(teleop=True, q=np.round(q_real, 4).tolist())
            if q_real is not None:
                dr = mujoco.MjData(self.m)
                dr.qpos[:7] = q_real
                mujoco.mj_kinematics(self.m, dr)
                s["poses_real"] = self.body_poses(dr)
                p_real = dr.site_xpos[self.m.site("torch_tip").id].copy()
            if ex is not None:
                # 실시간 품질 감시(FANUC Arc Production Monitor·Lincoln CheckPoint 의 '허용 띠' 방식): 계획 팁 대비 추종 오차,
                # 팁 속도, 현재 용접선 번호/개수 → UI 그래프·용접선 신호등·진행률
                pl = ex["plan"]; k = min(ex["k"], len(pl.q) - 1)
                cur = p_real if (ex["target"] == "real" and p_real is not None) else p
                e = s["exec"]
                e["track_mm"] = round(float(np.linalg.norm(cur - pl.tip[k])) * 1000, 2)
                prev = getattr(self, "_snap_prev", None)
                now = time.time()
                if prev is not None and prev[0] == pl.id and now > prev[1]:
                    e["speed_mm_s"] = round(float(np.linalg.norm(cur - prev[2]) / (now - prev[1])) * 1000, 1)
                self._snap_prev = (pl.id, now, cur.copy())
                if pl.seam_idx is not None:
                    e["seam"] = int(pl.seam_idx[k]); e["n_seams"] = len(pl.seams)
                    e["seam_ids"] = [sm.id for sm in pl.seams]
                if pl.t is not None and len(pl.t):
                    e["remain_s"] = round(float(pl.t[-1] - pl.t[k]), 1)       # 저속판(slowed)은 t 자체가 늘어나 있음
            return s

    # ---------------------------------------------------------------- 비전
    def _apply_colors(self):
        """실물 색을 렌더에만 입힌다(geom 색은 물리와 무관). 모델을 새로 만들면 원래 색을 다시 저장한다.
        기본 트윈은 회색 블록·흰 팔이라 실물(검은 블록·보라 그리퍼)·YOLO 학습 조건과 다르다."""
        m = self.m
        if getattr(self, "_color_m", None) is not m:
            self._color_m, self._color_orig, self._color_on = m, (m.geom_rgba.copy(), m.geom_matid.copy()), False
        if self._color_on == self.real_colors:
            return
        m.geom_rgba[:], m.geom_matid[:] = self._color_orig
        if self.real_colors:
            for i in range(m.ngeom):
                body = m.body(m.geom_bodyid[i]).name
                if body in ("gripper_link", "jaw_link") and not m.geom(i).name:          # 그리퍼 메시(카메라 브래킷 등 이름 있는 것 제외)
                    m.geom_rgba[i], m.geom_matid[i] = REAL_GRIPPER_RGBA, -1
                elif m.body(m.body_rootid[m.geom_bodyid[i]]).name == "workpiece" and m.geom_rgba[i, 3] > 0:
                    m.geom_rgba[i], m.geom_matid[i] = REAL_WORKPIECE_RGBA, -1
        self._color_on = self.real_colors

    def render(self, camera="top_cam", q=None, overlay=None):
        with self.lock:
            self._apply_colors()
            if self.cam is None:
                self.cam = CamRenderer(self.m, 640, 480)
            d = mujoco.MjData(self.m)
            d.qpos[:7] = q if q is not None else self.sim.q
            mujoco.mj_forward(self.m, d)
            img = self.cam.render(d, camera, extra_points=overlay)
            return img, d

    def camera_available(self) -> bool:
        import glob
        others = {os.path.realpath(x) for x in (os.environ.get("WELDBOT_WRIST_CAMERA"), os.environ.get("WELDBOT_OBLIQUE_CAMERA")) if x}
        top = [d for d in glob.glob("/dev/video*") if os.path.realpath(d) not in others]
        return bool((top or os.environ.get("WELDBOT_CAMERA_IMAGE")) and
                    os.path.exists(os.path.join(ROOT, "config", "camera_calibration.json")))

    def scan(self, source="sim", use_vlm=True, by_agent=False):
        if source == "wrist" or (self.wrist_mode() and source in ("auto", "sim", "camera")):
            # 손목 카메라 전용 구성에는 상단 카메라가 없다 → 에이전트가 어떤 출처를 고르든 손목 스캔(E67: sim 을 골라
            # 트윈의 가상 상단 카메라로 '옛 공작물'을 보고 계획 → 실제 대비 피복 0%)
            self._check_auto_halt(by_agent)        # 손목 스캔은 팔을 움직인다 → ■ 중단 후 에이전트 요청 거부(리뷰 M)
            # 'sim' 은 실물 손목 카메라가 없으면 실기를 움직이지 않음(가상 영상뿐이라 실기를 옮길 이유 없음).
            # 실물 손목 카메라가 있으면 그것이 유일한 인식이므로 출처와 무관하게 실기 스캔(E67)
            allow_real = source != "sim" or bool(os.environ.get("WELDBOT_WRIST_CAMERA"))
            return self.wrist_scan(use_vlm, allow_real=allow_real)
        if source == "auto" and self.wp.name in ("t_plate_pac", "corner3_pac"):
            source = "camera"  # camera-required demo: never substitute a virtual image
        if source == "auto":
            # 대회장: 실제 카메라 + 외부 보정 파일이 있으면 실사 영상, 아니면 시뮬 카메라
            source = "camera" if self.camera_available() else "sim"     # 자율 감시와 같은 판단(단일 기준)
        if source == "camera":
            K, R, t = load_camera_calib()  # fail before acquisition if projection is uncalibrated
            img = grab_usb_camera()
            if img is None:
                raise HTTPException(503, "USB 카메라 없음 (/dev/video*)")
        else:
            img, d = self.render("top_cam", q=SCAN_Q)
            K, R, t = camera_matrices(self.m, d, "top_cam", 640, 480)
        # 스캔마다 같은 영상 속 ArUco 마커로 외부보정 재추정 + 마커 영역 제거 후 용접선 검출(E49b)
        corners = detect_corners(img)
        cal = {"markers": sorted(corners), "ok": False}
        iq = image_quality(img, corners)                   # 잡음·과노출·흐림 진단(E49c)
        img_det, iq["denoised"] = denoise_if_needed(img, iq)
        if corners:
            R, t, cal = refine_extrinsics(img, K, R, t)
            img_det, _ = mask_markers(img_det, corners)
        # 실사: 이음 종류는 경사 카메라 VLM(E23: 20/20)이 확신하면 그것, 아니면 지정된 공작물(CAD) — 위치는 상단 CV.
        # 종류를 먼저 정해 CV 에 힌트로 준다(필릿 루트 높이·가려진 루트 보정이 종류에 따라 달라짐, E51).
        hint, vlm, circular = None, None, False
        if source == "camera":
            hint = self.wp.name if self.wp.name in ("fillet", "butt", "lap") else ("fillet" if self.wp.name == "circle" else None)
            type_src = "cad_hint"
            oimg = grab_oblique_camera() if use_vlm else None
            if oimg is not None:
                try:
                    vlm = vlm_classify(oimg, url=LLM_URL, crop=True)
                    with self.lock:
                        self.last_oblique = oimg
                    if vlm.get("confidence", 0) >= 0.7 and vlm.get("joint_type") in ("fillet", "butt", "lap", "circle"):
                        circular = vlm["joint_type"] == "circle"
                        hint, type_src = ("fillet" if circular else vlm["joint_type"]), "vlm_oblique"
                except Exception as e:
                    vlm = {"joint_type": "unknown", "error": str(e)[:200]}
            use_vlm = False      # 상단 시점 VLM 은 8/20(E23) — 아래 융합 단계는 시뮬 전용
        if self.wp.name in ("block", "block_pac"):     # E81: 어디에 어떤 각도로 놓인 블록 1개 — 상단 전역 추정, 이음 = 밑동 필릿
            from .block_free import scan_block
            seams, info = scan_block(img, K, R, t, self.wp.name, getattr(self.wp, "block_mm", None))
            dbg, use_vlm = img, False
        else:
            geo = {}
            from .pac_board import is_pac, vision_geometry
            if is_pac(self.wp):                    # PAC 타공판 블록: 지그 규격 높이로 역투영(테이블 위 4 mm 판 가정 대신)
                geo = vision_geometry(self.wp)
                hint = hint or geo.pop("type_hint")  # 이음 종류 = 지정 공작물(보조 카메라 없음 → VLM 시점 판정 안 함)
                geo.pop("type_hint", None)
                use_vlm = False
            seams, info, dbg = detect_seams(img_det, K, R, t, type_hint=hint, **geo)
        if source == "camera":
            info["type_source"] = type_src
            if vlm is not None:
                info["vlm"] = vlm
                info["cv_joint_type"] = None
            else:
                info["vlm_skipped"] = "경사 카메라 없음 → 지정 공작물 종류 사용(상단 시점 VLM 정확도 낮음)"
        info["extrinsics"] = cal
        info["image_quality"] = iq
        # 시뮬: 이음 '종류'는 VLM(비스듬한 시점 렌더)과 CV 를 융합, 위치는 CV(상단 카메라) 사용
        if use_vlm and seams:
            try:
                if source == "camera":
                    oimg = img
                else:
                    oimg, _ = self.render("oblique_cam", q=SCAN_Q)
                with self.lock:
                    self.last_oblique = oimg
                vlm = vlm_classify(oimg, url=LLM_URL, crop=(source == "camera"))
                jt, how = fuse_joint_type(seams[0].joint_type, vlm, info)
                if jt == "circle":          # VLM 의 '원형'은 형상 범주 → 이음 종류는 원주 필릿
                    info["shape"] = "circular"
                    jt = "fillet"
                info["cv_joint_type"] = seams[0].joint_type
                info["vlm"] = vlm
                info["fusion"] = how
                info["joint_type"] = jt
                for sm in seams:
                    sm.joint_type = jt
            except Exception as e:      # VLM 실패해도 CV 결과로 진행
                info["vlm_error"] = str(e)[:200]
        res = {"n": len(seams), "info": info, "source": source,
               "seams": [{"id": s.id, "joint_type": s.joint_type, "points": np.round(s.points, 4).tolist(),
                          "note": s.note} for s in seams]}
        if seams and source == "sim":
            res["error_vs_truth_mm"] = seam_error_mm(seams[0], self.wp.seams[0])
        if seams and self.wp.name not in ("t_plate_pac", "corner3_pac") and source == "camera" and self.exec is None and os.environ.get("WELDBOT_TWIN_SYNC", "1") != "0":
            # 인식 → 트윈 동기화(E55c): 실제 놓인 공작물로 트윈을 다시 세워 충돌 검사·검증·검사 기준을 맞춘다
            est = estimate_workpiece(seams[0].joint_type, seams[0].points, circular=circular)
            res["twin_sync"] = est
            ok_, why = plausible(est)
            if not ok_:
                res["twin_sync"]["rejected"] = why
                self.log("vision", f"트윈 동기화 보류: {why}")
            elif needs_sync(self.wp, est):
                prev = f"{self.wp.name}"
                try:
                    self.set_workpiece(est["kind"], est["x0"], est["y0"], est["yaw_deg"], keep_pose=True)
                    res["twin_sync"]["applied"] = True
                    self.log("scene", f"트윈 동기화: {prev} → {est['kind']} (x0={est['x0']:.3f}, y0={est['y0']:.3f}, "
                                      f"yaw={est['yaw_deg']:.1f}°) — 카메라로 본 공작물 기준")
                except HTTPException:
                    pass
        with self.lock:
            self.last_scan = {"img": img, "dbg": dbg, **res}
            self.detected = seams or None
            self.detected_source = source       # "sim"(가상 카메라) | "camera"(실물)
            self.detected_pose = info.get("pose") if self.wp.name in ("block", "block_pac") else None   # 블록 여러 면 계획용
        if iq.get("warnings"):
            self.log("vision", "영상 품질 경고: " + " / ".join(iq["warnings"]))
        if source == "sim" and self.real is not None and self.real.connected:
            res["warning"] = ("실물 팔이 연결돼 있지만 실물 카메라가 없어 '가상 카메라'로 본 결과입니다 — "
                              "실물 공작물의 위치가 아닙니다. 실기 계획은 지그(CAD) 좌표를 씁니다.")
            self.log("safety", "가상 카메라 스캔(실물 카메라 없음) — 실기 계획에는 사용하지 않음")
        self.log("vision", f"용접선 {len(seams)}개 검출: {info.get('joint_type', '?')}"
                 + ((f" (경사 카메라 VLM {vlm.get('joint_type')} {vlm.get('confidence')})" if info.get("type_source") == "vlm_oblique"
                     else f" (CV {info.get('cv_joint_type')} / VLM {vlm.get('joint_type')} {vlm.get('confidence')} → {info.get('fusion')})") if vlm
                    else (" (지정 공작물 종류)" if info.get("type_source") == "cad_hint" else ""))
                 + (f", 정답 대비 횡오차 {res['error_vs_truth_mm']['mean']}mm" if 'error_vs_truth_mm' in res else ""))
        return res

    # ---------------------------------------------------------------- 용접 후 검사
    def inspect(self, use_vlm=True):
        with self.lock:
            bead = np.array(self.bead_live, float) if self.bead_live else np.zeros((0, 3))
            seam = self.wp.seams[0].points
            plan = self.last_exec_plan
        planned = None
        if plan is not None and len(plan.q):
            ax = plan.axis / np.maximum(np.linalg.norm(plan.axis, axis=1, keepdims=True), 1e-9)
            dep = plan.tip + plan.params.standoff_mm / 1000 * ax
            planned = dep[plan.arc]
        res = inspect_metrics(bead, seam, planned)
        res["plan_id"] = plan.id if plan is not None else None
        # 용접선별 판정(Fronius WeldCube '용접선마다 신호등') + 비드 점별 편차(히트맵, Path Robotics 식 열 색) — 여러 이음 계획
        if plan is not None and plan.seam_idx is not None and len(bead):
            res["seams"] = []
            dep_all = (plan.tip + plan.params.standoff_mm / 1000 *
                       (plan.axis / np.maximum(np.linalg.norm(plan.axis, axis=1, keepdims=True), 1e-9)))
            sid = np.asarray(plan.seam_idx)
            dist = []
            for j, sm in enumerate(plan.seams):
                P = np.asarray(sm.points, float)
                seg = np.linalg.norm(np.diff(P, axis=0), axis=1).sum()
                Pd = np.vstack([np.linspace(a, b, max(2, int(np.linalg.norm(b - a) / 5e-4))) for a, b in zip(P[:-1], P[1:])]) if len(P) > 1 else P
                dist.append(np.min(np.linalg.norm(bead[:, None, :] - Pd[None, ::2, :], axis=2), axis=1))
            owner = np.argmin(np.stack(dist), axis=0) if dist else np.zeros(len(bead), int)
            for j, sm in enumerate(plan.seams):
                pj = dep_all[plan.arc & (sid == j)]
                mj = inspect_metrics(bead[owner == j], sm.points, pj if len(pj) else None)
                res["seams"].append({"id": sm.id, "joint_type": sm.joint_type, "verdict": mj["verdict"],
                                     "coverage_pct": mj["coverage_pct"], "track_mm": mj.get("track_mm", mj.get("lateral_mm"))})
            if planned is not None and len(planned):
                sub = bead[:: max(1, len(bead) // 800)]
                dmin = np.full(len(sub), np.inf)
                for i in range(0, len(planned), 512):
                    dmin = np.minimum(dmin, np.linalg.norm(sub[:, None, :] - planned[None, i:i + 512, :], axis=2).min(1))
                res["heat"] = np.round(np.c_[sub, dmin * 1000], 4).tolist()      # [x, y, z, 편차 mm]
        if len(res.get("seams") or []) > 1:              # 여러 용접선(배치·분할): 전체 판정 = 모든 용접선 통과
            ss = res["seams"]
            res["verdict"] = "pass" if all(x["verdict"] == "pass" for x in ss) else "fail"
            res["coverage_pct"] = round(float(np.mean([x["coverage_pct"] for x in ss])), 1)
            res["planned_cov_pct"] = res["coverage_pct"] if res["verdict"] == "pass" else res.get("planned_cov_pct")
            tm = [x["track_mm"]["mean"] for x in ss if x.get("track_mm")]
            if tm:
                res["track_mm"] = {**(res.get("track_mm") or {}), "mean": round(float(np.mean(tm)), 2)}
        with self.lock:
            self.last_inspect = res
        if use_vlm and len(bead):
            try:
                with self.lock:
                    if self.cam is None:
                        self.cam = CamRenderer(self.m, 640, 480)
                    d = mujoco.MjData(self.m)
                    d.qpos[:7] = SCAN_Q
                    mujoco.mj_forward(self.m, d)
                    # 비드를 촘촘하고 굵게 그려 연속/끊김이 영상에서 분명하게 보이도록(E42)
                    img = self.cam.render(d, "top_cam", extra_points=bead, point_size=0.0024)
                    self.last_inspect_img = img
                pp = plan.params if plan is not None else None
                expected = (f"{pp.stitch_len_mm:.0f} mm 용접 / {pp.stitch_pitch_mm:.0f} mm 간격의 단속(스티치) 용접"
                            if pp is not None and pp.stitch_len_mm > 0 else "용접선 전체를 끊김 없이 연속 용접")
                res["vlm"] = vlm_inspect(img, url=LLM_URL, expected=expected)
            except Exception as e:
                res["vlm_error"] = str(e)[:200]
        self.log("inspect", f"용접 검사: {res['verdict']} · 피복 {res['coverage_pct']}%(계획 {res.get('planned_cov_pct')}%) · "
                 f"계획 대비 편차 {res.get('track_mm', res.get('lateral_mm', {})).get('mean')}mm · 계획 외 공백 {res.get('unplanned_gap_mm')}mm"
                 + (f" · VLM {res['vlm'].get('verdict')}" if isinstance(res.get('vlm'), dict) else ""))
        return res

    # ---------------------------------------------------------------- 계획
    def plan(self, params: dict, source="auto", by_agent=True):
        self._check_auto_halt(by_agent)
        if self.wrist_mode() and not getattr(self, "scan_fresh", True) and source in ("auto", "vision"):
            # 새 공작물을 감지했는데 아직 스캔하지 않았다(에이전트가 스캔을 건너뛰고 바로 계획, E67) → 서버가 먼저 손목 스캔
            self.log("vision", "계획 전 손목 스캔(자동) — 새 공작물을 아직 보지 않음")
            self.wrist_scan()
        if self.wrist_mode() and getattr(self, "scan_ok", True) is False and source in ("auto", "vision"):
            raise HTTPException(409, "손목 스캔으로 공작물을 확인하지 못함(빈 지그·가림·조명) — 사람 확인 후 다시 스캔하세요")
        with self.lock:
            real_on = self.real is not None and self.real.connected
            from .vision_policy import planning_error
            issue = planning_error(self.wp.name, source, self.detected,
                                   getattr(self, "detected_source", "sim"), real_on)
            if issue:
                raise HTTPException(409, issue)
            virt = getattr(self, "detected_source", "sim") == "sim"
            if source == "vision" or (source == "auto" and self.detected and not (real_on and virt)):
                seams = self.detected
                if not seams:
                    raise HTTPException(400, "비전 검출 결과가 없음 — 먼저 /api/scan")
                src = "vision_sim" if virt else "vision_camera"
            else:
                seams = self.wp.seams
                src = "cad_jig" if real_on else "cad"
            faces = params.pop("faces", None) if isinstance(params, dict) else None
            truth_override = None
            block = self.wp.name in ("block", "block_pac")
            if block and not faces:
                faces = "front"                     # 블록: 지정이 없으면 로봇 쪽 면(그때그때 조건 탐색 경로로 계획, E83)
            if faces and block:                      # 블록 여러 면 밑동(예: faces=front,left,right)
                from .block_free import face_seams
                a = self.wp_args
                pose = getattr(self, "detected_pose", None) if src.startswith("vision") else None
                pose = pose or {"x0": a.get("x0", 0.27), "y0": a.get("y0", 0.0), "yaw_deg": a.get("yaw_deg", 0.0)}
                try:
                    seams = face_seams(self.wp.name, pose["x0"], pose["y0"], pose["yaw_deg"], faces,
                                       pose.get("block_mm") or getattr(self.wp, "block_mm", None))        # 스캔이 잰 크기(없으면 지정)
                    truth_override = face_seams(self.wp.name, a.get("x0", 0.27), a.get("y0", 0.0), a.get("yaw_deg", 0.0), faces,
                                                getattr(self.wp, "block_mm", None))
                except ValueError as e:
                    raise HTTPException(400, str(e))
            elif faces:
                raise HTTPException(400, "faces 는 블록 공작물(block_pac)에서만 — 지금 공작물: " + self.wp.name)
            # 계획마다 새 플래너: Kinematics/충돌 검사가 MjData 를 공유하므로 동시 계획(에이전트 재시도·UI 동시
            # 요청)이 서로의 IK 를 오염시켰다(E55b: 위치오차 700 mm 계획). 생성 비용 ≈3 ms.
            planner = WeldPlanner(self.m, HOME_Q)
            q0 = self.sim.q[:6].copy()
            wpv = self.wp_version
        # 조건 = WPS 기본값(config/wps.json, 출처 있음) → 활성 공구 기본값(예: 피복아크봉 drag·아크 길이≈봉 지름, E60) → 지시.
        # 작업각은 이음별 표준(WPS 와 같은 값)을 플래너가 용접선마다 고르므로 여기서 채우지 않는다(여러 이음 계획).
        from .wps import defaults as wps_defaults, lookup as wps_lookup, summary as wps_summary
        wrow = wps_lookup(seams[0].joint_type, self.tool.get("type"), 4.0)
        wdef = {k: v for k, v in wps_defaults(wrow).items() if k != "work_angle_deg"}
        p = WeldParams.from_dict({**wdef, **self.tool.get("defaults", {}), **normalize_params(params)})
        t0 = time.time()
        if truth_override is not None:              # E83: 블록 면마다 그때그때 토치 조건 탐색 → 가능한 면만, 불가 면은 이유와 함께 제외
            from .block_free import FACE_NAMES
            from .seam_search import plan_seams
            labels = {sm.id: FACE_NAMES.get(getattr(sm, "face", ""), sm.id) + " 면" for sm in seams}
            plan, items = plan_seams(planner, seams, p, q_start=q0, labels=labels)
            if plan is None:
                raise HTTPException(409, {"error": "요청한 면 모두 진행할 수 없음", "faces": items})
            keep = {sm.id for sm in plan.seams}
            truth_override = [t_ for t_ in truth_override if t_.id in keep]
            plan.report["faces"] = items
            plan.report["warnings"] = list(plan.report.get("warnings", [])) + \
                [f"{it['label']}: {it['deviation']}" for it in items if it.get("deviation")] + \
                [f"{it['label']}: {it['reason']}" for it in items if it["status"] == "skipped"]
            if any(it["status"] == "skipped" for it in items):
                plan.report["skipped_faces"] = [it["label"] for it in items if it["status"] == "skipped"]
        else:
            plan = plan_with_fallback(planner, seams, p, q_start=q0)      # 실패 시 방향 반전 재시도(E60d)
            iss = " ".join(plan.report.get("issues", []))
            if not plan.report.get("ok") and ("충돌" in iss or "도달" in iss):
                # E83 일반화: 표준 조건이 충돌·도달 실패면 용접선마다 조건을 그때그때 탐색, 안 되는 용접선은 이유와 함께 제외
                from .seam_search import plan_seams
                alt, items = plan_seams(WeldPlanner(self.m, HOME_Q), seams, p, q_start=q0, labels={sm.id: sm.id for sm in seams})
                if alt is not None and alt.report.get("ok"):
                    alt.report["faces"] = items
                    alt.report["fallback"] = "seam_search"
                    alt.report["warnings"] = list(alt.report.get("warnings", [])) + [f"표준 조건 실패: {iss}"] + \
                        [f"{it['label']}: {it['deviation']}" for it in items if it.get("deviation")] + \
                        [f"{it['label']}: {it['reason']}" for it in items if it["status"] == "skipped"]
                    if any(it["status"] == "skipped" for it in items):
                        alt.report["skipped_faces"] = [it["label"] for it in items if it["status"] == "skipped"]
                    plan = alt
        ws = wps_summary(wrow, plan.params)
        if ws is not None:
            per = {}
            for sr in plan.report.get("seams", []):         # 용접선마다 자기 이음의 WPS(여러 판 배치) + 실제 달성 작업각 대조
                row = wrow if sr["joint_type"] == seams[0].joint_type else wps_lookup(sr["joint_type"], self.tool.get("type"), 4.0)
                if not row:
                    continue
                per[sr["seam_id"]] = row["id"]
                lo_hi = (row.get("ranges") or {}).get("work_angle_deg")
                m_ = sr["work_angle_deg"]["mean"]
                if lo_hi and not lo_hi[0] <= m_ <= lo_hi[1]:
                    ws["deviations"].append(f"{sr['seam_id']} 달성 작업각 {m_}° ({row['id']} {lo_hi[0]}~{lo_hi[1]}°)")
            if len(set(per.values())) > 1:
                ws["per_seam"] = per
                ws["id"] = " / ".join(dict.fromkeys(per.values()))
            plan.report["wps"] = ws
        # 물리 시뮬 자동 실행(오프라인, 실시간 아님): 트래킹·비드 품질
        simr = SimRobot(build_model(self.wp, save=False, tool=self.tool["name"]), HOME_Q)
        simr.backlash = load_backlash()        # 실측 기어 유격(config/backlash.json, E56)을 넣어 실물 기준으로 검증
        many = len(self.wp.seams) > 1                     # 여러 판 배치: 비드마다 가장 가까운 용접선 기준
        if truth_override is not None:                   # 블록 여러 면: 계획한 용접선들·같은 면의 참 용접선들 기준
            seam_pts = [sm.points for sm in seams] if len(seams) > 1 else seams[0].points
            truth_pts = [sm.points for sm in truth_override] if len(truth_override) > 1 else truth_override[0].points
        else:
            seam_pts = ([sm.points for sm in self.wp.seams] if (src == "cad" and many) else self.wp.seams[0].points if src == "cad" else
                        [sm.points for sm in seams] if len(seams) > 1 else seams[0].points)
            truth_pts = [sm.points for sm in self.wp.seams] if many else self.wp.seams[0].points
        res = simr.run_plan(plan, seam_pts=seam_pts)
        # 정답 용접선 대비 비드 오차(비전 오차까지 포함한 end-to-end)
        if res["bead"]:
            res["bead_vs_truth_mm"] = bead_deviation(np.array(res["bead"]), truth_pts)
        plan.sim = res
        plan.report["seam_source"] = src
        plan.report["wp_version"] = wpv
        bl = simr.backlash
        plan.report["sim_backlash_deg"] = round(float(np.rad2deg(bl.max())), 2) if bl.any() else 0.0
        # 시뮬 검증: 계획 OK + 팁 추종오차 + 증착점(토치 축이 용접점을 지나는지) 오차까지 확인 (E19b)
        dep = res.get("deposit_err_mm", {}).get("mean")      # 없으면(용접 샘플 없음) 미검증 — 안전 리뷰 M4
        plan.report["sim_verified"] = bool(plan.report["ok"] and res["track_err_mm"]["weld_max"] < 3.0
                                           and dep is not None and dep < 1.5)
        with self.lock:
            self.plans[plan.id] = plan
            if len(self.plans) > 30:
                self.plans.pop(next(iter(self.plans)))
        r = plan.report
        self.log("plan", f"계획 {plan.id}: ok={r['ok']} 점수 {r['quality_score']} 시간 {r['duration_s']}s "
                 f"(계산 {time.time()-t0:.1f}s), 시뮬 비드오차 {res.get('bead_vs_truth_mm', {}).get('mean')}mm",
                 plan_id=plan.id)
        return plan

    def slowed(self, plan, speed: float):
        """검증된 계획을 시간축으로만 늘린 사본(경로·아크 구간 동일, 속도 = 원래 × speed).
        관절 속도·가속이 줄어 첫 실물 투입 시 안전 여유가 커진다. 서보 지연 오차도 줄어든다."""
        import copy
        n = len(plan.q)
        m = int(np.ceil((n - 1) / speed)) + 1
        src = np.linspace(0, n - 1, m)
        i0 = np.floor(src).astype(int); i1 = np.minimum(i0 + 1, n - 1); w = (src - i0)[:, None]
        lerp = lambda a: a[i0] * (1 - w) + a[i1] * w
        sp = copy.copy(plan)
        sp.id = f"{plan.id}x{int(round(speed * 100))}"
        sp.t = np.arange(m) * DT
        sp.q, sp.tip, sp.axis = lerp(plan.q), lerp(plan.tip), lerp(plan.axis)
        nearest = np.rint(src).astype(int)
        sp.arc = plan.arc[nearest]; sp.phase = [plan.phase[k] for k in nearest]
        sp.pos_err, sp.ang_err = plan.pos_err[nearest], plan.ang_err[nearest]
        if plan.seam_idx is not None:
            sp.seam_idx = np.asarray(plan.seam_idx)[nearest]
        sp.report = {**plan.report, "speed_scale": speed, "derived_from": plan.id}
        sp.sim = {k: v for k, v in plan.sim.items() if k != "realtime_done"}   # 저속판도 미리보기부터
        self.plans[sp.id] = sp
        return sp

    def execute(self, plan_id, target="sim", speed=1.0, by_agent=True):
        with self.lock:
            plan = self.plans.get(plan_id)
            if plan is None:
                raise HTTPException(404, f"plan {plan_id} 없음")
            if not (0.25 <= float(speed) <= 1.0):
                raise HTTPException(400, "speed 는 0.25~1.0")
            if target not in ("sim", "real"):
                raise HTTPException(400, f"target 은 sim|real (받은 값: {target})")
            if self.exec is not None:
                raise HTTPException(409, "이미 실행 중")
            self._check_auto_halt(by_agent)
            if plan.report.get("kind") != "home" and plan.report.get("wp_version") != self.wp_version:
                raise HTTPException(409, "공작물이 바뀐 뒤의 옛 계획 — 현재 공작물로 다시 계획하세요(plan_weld)")
            if speed < 0.999:      # 거부될 요청이 저속 사본을 남기지 않게 검사 뒤에(리뷰)
                plan = self.slowed(plan, float(speed))
                plan_id = plan.id
            from .vision_policy import execution_error
            issue = execution_error(self.wp.name, target, plan.report.get("seam_source"))
            if issue:
                raise HTTPException(403, issue)
            if target == "real":
                if self.real is None or not self.real.connected:
                    raise HTTPException(400, "실기 미연결")
                if getattr(self, "zero_unverified", False):
                    raise HTTPException(403, "영점 미확인 — 실기 이동 불가. scripts/setup_arm.py zero 로 URDF q=0 영점을 확정하세요")
                if plan.report.get("kind") == "home":
                    raise HTTPException(403, "홈 이동 계획은 /api/home 으로만 실행")
                if plan.report.get("seam_source") == "vision_sim":
                    raise HTTPException(403, "가상 카메라로 인식한 용접선으로 만든 계획은 실기 실행 불가 — "
                                             "실물 카메라로 스캔하거나 지그(CAD) 좌표로 다시 계획")
                if not plan.report.get("sim_verified"):
                    raise HTTPException(403, "시뮬 검증 미통과 계획은 실기 실행 불가 (시뮬 우선 게이트)")
                if self.real.estop:
                    raise HTTPException(403, "비상정지 상태 — /api/real/reset_estop 필요")
                # 실기 현재 자세와 계획 시작 자세 차이 확인(NaN 이면 거부 — 안전 리뷰 H3)
                qr = self.real.read()
                if not np.all(np.isfinite(qr[:6])):
                    raise HTTPException(409, "실기 위치 읽기 실패(NaN) — 배선/전원 확인")
                if np.max(np.abs(qr[:6] - plan.q[0])) > START_TOL:
                    raise HTTPException(409, f"실기 자세가 계획 시작 자세와 {np.rad2deg(np.max(np.abs(qr[:6]-plan.q[0]))):.1f}° 다름 — 먼저 /api/home")
                self.real.resync()
            preview_first = target == "real" and not plan.sim.get("realtime_done")
            self.bead_live = []
            self.bead_seq += 1
            if plan.seams:
                self.last_exec_plan = plan
            if preview_first:
                # 규칙: 실물은 반드시 같은 계획의 시뮬 미리보기 뒤에 움직인다(에이전트가 잊어도 서버가 강제)
                self.exec = {"plan": plan, "k": 0, "target": "sim", "then": "real", "t0": time.time()}
            else:
                self.exec = {"plan": plan, "k": 0, "target": target, "t0": time.time()}
        dur = float(plan.t[-1])
        if preview_first:
            self.log("exec", f"실행 시작: plan {plan_id} → 시뮬 미리보기 후 실기", plan_id=plan_id)
            return {"ok": True, "plan_id": plan_id, "target": "sim→real", "preview_first": True,
                    "duration_s": round(2 * dur, 1),
                    "note": "실기 실행 전에 같은 계획을 시뮬 트윈으로 먼저 재생합니다(미리보기 종료 후 실기 자동 시작)."}
        self.log("exec", f"실행 시작: plan {plan_id} → {target}", plan_id=plan_id)
        return {"ok": True, "plan_id": plan_id, "target": target, "duration_s": round(dur, 1)}

    def go_home(self, target="sim", by_agent=True):
        self._check_auto_halt(by_agent)
        with self.lock:
            if target not in ("sim", "real"):
                raise HTTPException(400, f"target 은 sim|real (받은 값: {target})")
            if self.exec:
                raise HTTPException(409, "실행 중")
            if target == "real":
                if self.real is None or not self.real.connected:
                    raise HTTPException(400, "실기 미연결")
                if getattr(self, "zero_unverified", False):
                    raise HTTPException(403, "영점 미확인 — 실기 이동 불가. scripts/setup_arm.py zero 로 URDF q=0 영점을 확정하세요")
                if self.real.estop:      # 안전 리뷰 H1: 비상정지 중 '보이지 않는' 홈 실행 금지
                    raise HTTPException(403, "비상정지 상태 — /api/real/reset_estop 후 홈")
                if not np.all(np.isfinite(self.real.read()[:6])):
                    raise HTTPException(409, "실기 위치 읽기 실패(NaN)")
        plan = self._start_move(np.array(HOME_Q[:6]), "home", target)
        return {"ok": True, "plan_id": plan.id}

    def _start_move(self, q1, kind, target):
        """관절 이동 시작. 경로 탐색(RRT 등, 수 초 가능)은 잠금 밖에서 별도 계획기로 — 50 Hz 루프를 막지 않게(리뷰 L).
        잠금 안에서 다시: 다른 실행이 시작됐거나 모델이 바뀌었거나 팔이 움직였으면 409."""
        read = (lambda: self.real.read()[:6].copy()) if target == "real" else (lambda: self.sim.q[:6].copy())
        with self.lock:
            if self.exec:
                raise HTTPException(409, "실행 중")
            m, q0 = self.m, read()
        plan = self._move_plan(q0, q1, kind, planner=WeldPlanner(m, HOME_Q))
        with self.lock:
            if self.exec:
                raise HTTPException(409, "실행 중(이동 계획 동안 다른 실행이 시작됨)")
            if self.m is not m:
                raise HTTPException(409, "이동 계획 동안 장면(공작물·공구)이 바뀜 — 다시 요청")
            if target == "real":
                self.real.resync()
            if np.max(np.abs(read() - q0)) > 0.01:
                raise HTTPException(409, "이동 계획 동안 팔 위치가 바뀜 — 다시 요청")
            self.plans[plan.id] = plan
            self.exec = {"plan": plan, "k": 0, "target": target, "t0": time.time()}
        return plan

    def _at(self, q, real_on, tol=None):
        tol = tol or (0.05 if real_on else 0.02)        # 실기는 백래시·추종 오차 여유
        with self.lock:
            cur = (self.real.read()[:6] if real_on else self.sim.q[:6])
        return bool(np.all(np.isfinite(cur)) and np.max(np.abs(np.asarray(cur) - q)) < tol)

    def _move_plan(self, q0, q1, kind, planner=None):
        """관절 이동 계획(홈 복귀·손목 스캔 자세). 충돌 회피 경로(E60) 후 전 구간 충돌 재검사(안전 리뷰 M2)."""
        pl = planner or self.planner
        way = pl.safe_joint_path(q0, q1)
        qs = np.vstack([pl._joint_move(a, b)[(0 if i == 0 else 1):] for i, (a, b) in enumerate(zip(way[:-1], way[1:]))])
        hits = [h for k in range(0, len(qs), 3) for h in pl.collisions(qs[k])]
        if hits:
            raise HTTPException(409, f"{kind} 경로 충돌 예상({hits[0]}) — 먼저 후퇴가 필요")
        from .weld_planner import Plan
        n = len(qs)
        plan = Plan(id=f"{kind}{int(time.time())%10000}", t=np.arange(n) * DT, q=qs, tip=np.zeros((n, 3)),
                    axis=np.zeros((n, 3)), arc=np.zeros(n, bool), phase=[kind] * n, pos_err=np.zeros(n),
                    ang_err=np.zeros(n), params=WeldParams(), seams=[],
                    report={"ok": True, "sim_verified": True, "kind": kind})
        return plan

    def _wait_idle(self, timeout=30.0):
        t0 = time.time()
        while self.exec is not None and time.time() - t0 < timeout:
            time.sleep(0.05)
        return self.exec is None

    def _sim_truth(self):
        """시험 훅: 트윈이 믿는 공작물과 다른 '실제' 장면. WELDBOT_SIM_TRUTH(JSON) 또는 WELDBOT_SIM_TRUTH_FILE(매번 다시 읽음 —
        실행 중 공작물 교체·치우기를 흉내, {"kind": null} = 빈 지그). 없으면 None(트윈 자체가 실제)."""
        f = os.environ.get("WELDBOT_SIM_TRUTH_FILE")
        if f and os.path.exists(f):
            try:
                return json.load(open(f))
            except Exception:
                return None
        t = os.environ.get("WELDBOT_SIM_TRUTH")
        return json.loads(t) if t else None

    def _wrist_sim_image(self, q):
        tr = self._sim_truth()
        if tr is None:
            img, _ = self.render("wrist_cam_real", q=list(q) + [0.0])
            return img
        wp = make_workpiece(tr["kind"], tr.get("x0", 0.27), tr.get("y0", 0.0), tr.get("yaw_deg", 0.0)) if tr.get("kind") else None
        mt = build_model(wp, save=False, markers=True, tool=self.tool["name"])
        dt = mujoco.MjData(mt); dt.qpos[:6] = q; mujoco.mj_forward(mt, dt)
        rt = CamRenderer(mt, 640, 480)
        try:
            return rt.render(dt, "wrist_cam_real")
        finally:
            rt.close()

    def wrist_mode(self) -> bool:
        """손목 카메라가 인식의 주 센서인 구성(상단 카메라 없음): WELDBOT_SCAN=wrist 또는 손목 장치만 있을 때."""
        if os.environ.get("WELDBOT_SCAN") == "wrist":
            return True
        top_cal = os.path.exists(os.path.join(ROOT, "config", "camera_calibration.json"))
        return bool(os.environ.get("WELDBOT_WRIST_CAMERA")) and not top_cal

    def wrist_watch_signature(self):
        """자율 감시(손목 카메라 전용, E67): 팔을 지그를 내려다보는 '감시 자세'에 두고 손목 영상의 공작물 영역(유무·중심·면적)으로
        서명. 감시 자세 = 지그 명목 위치(T-필릿 기준)의 스캔 자세. 실행 중이면 None."""
        from .wristcam import hover_scan_pose, robot_mask
        from .wrist_locate import WristLocator
        real_on = self.real is not None and self.real.connected and not self.real.estop
        with self.lock:
            if self.exec is not None:
                return None
            m = self.m
            q_now = (self.real.read()[:6] if real_on else self.sim.q[:6]).copy()
        if getattr(self, "_watch", None) is None or self._watch[0] is not m:
            wp_nom = make_workpiece("fillet", 0.27, 0.0, 0.0)
            q_w, _ = hover_scan_pose(WeldPlanner(m, HOME_Q), wp_nom.seams[0])
            self._watch = (m, q_w)
        q_w = self._watch[1]
        if q_w is None:
            return ("wrist", "error")
        if np.max(np.abs(q_now - q_w)) > 0.02:
            try:
                self._start_move(q_w, "watch", "real" if real_on else "sim")   # 그 사이 시작된 실행은 덮어쓰지 않음(리뷰 H1)
            except HTTPException as e:
                if e.status_code == 409:
                    return None
                raise
            if not self._wait_idle(30.0):
                return ("wrist", "error")
            time.sleep(0.3)
            if not self._at(q_w, real_on):     # ■ 정지 등으로 감시 자세에 못 감 → 엉뚱한 시점 영상으로 판단하지 않음
                return ("wrist", "error")
        dev = os.environ.get("WELDBOT_WRIST_CAMERA")
        if real_on and dev:
            from .wristcam import grab_wrist_camera
            img = grab_wrist_camera(dev)                # 왜곡 보정 후(내부 파라미터 없으면 None → error)
        else:
            img = self._wrist_sim_image(q_w)
        if img is None:
            return ("wrist", "error")
        d = mujoco.MjData(m); d.qpos[:6] = q_w; mujoco.mj_forward(m, d)
        cid = m.camera("wrist_cam_real").id
        loc = WristLocator("fillet", d.cam_xmat[cid].reshape(3, 3), d.cam_xpos[cid], float(m.cam_fovy[cid]), fine=None)
        try:
            Hh, Ww = 240, 320
            corners = detect_corners(img)          # 테이블 ArUco(흑백)가 '공작물'로 잡히지 않게(E67: 빈 지그를 있음으로 오판)
            if corners:
                img, _ = mask_markers(img, corners)
            small = cv2.resize(img, (Ww, Hh), interpolation=cv2.INTER_AREA)
            rm = cv2.resize(robot_mask(m, d, W=img.shape[1], H=img.shape[0]).astype(np.uint8), (Ww, Hh), interpolation=cv2.INTER_NEAREST) > 0
            mask = loc.segment(small, ~rm) & ~rm
            expected = int(((loc.render(0.0, 0.0, 0.0) >= 0) & ~rm).sum())    # 명목 공작물이 보일 면적
        finally:
            loc.close()
        area = int(mask.sum())
        if area < max(150, 0.3 * expected):
            return ("wrist", None)
        ys, xs = np.nonzero(mask)
        return ("wrist", "present", round(float(xs.mean()), 1), round(float(ys.mean()), 1), area)

    def wrist_scan(self, use_vlm=True, allow_real=True):
        """손목 카메라 스캔(E64·E65): 스캔 자세로 이동(실기 연결 시 실기도) → 영상 → VLM 이음 종류(회전·확대 입력)
        → 모델 기반 정합(렌더-비교)으로 공작물 위치 → 트윈 동기화 → 용접선. 실물 영상 = WELDBOT_WRIST_CAMERA 장치."""
        from .wristcam import hover_scan_pose, remove_robot, robot_mask, upright_roi
        from .wrist_locate import WristLocator
        from .vision import vlm_classify
        if getattr(self, "wp", None) is not None and self.wp.name == "layout":
            raise HTTPException(409, "여러 판 배치에서는 판별 손목 스캔이 아직 없음 — 배치 좌표(config/layout.json)로 계획")
        real_on = allow_real and self.real is not None and self.real.connected and not self.real.estop
        target = "real" if real_on else "sim"
        dev = os.environ.get("WELDBOT_WRIST_CAMERA")
        from .wristcam import CAL_PATH, load_config

        def _cal_ok():                       # 지금 장착 링크로 잰 보정만 유효(장착 위치를 바꾸면 옛 보정은 무효) + 렌즈 내부 파라미터
            from .wristcam import INTR_PATH
            try:
                return (json.load(open(CAL_PATH, encoding="utf-8")).get("link") == load_config()["link"]
                        and os.path.exists(INTR_PATH))
            except Exception:
                return False
        if real_on and dev and not _cal_ok() and not os.environ.get("WELDBOT_ALLOW_UNCALIBRATED_WRIST"):
            # E72: 손-눈 보정 없이 설계 장착값을 쓰면 용접선 위치 평균 8 mm·최대 18 mm 오차인데 정합 점수(0.84~0.97)로는
            # 구별이 안 된다 → 실물 손목 스캔은 보정 파일이 있어야만 허용
            raise HTTPException(409, "손목 카메라 보정 없음 — 먼저 scripts/wrist_intrinsics.py(렌즈) → scripts/handeye_real.py(손-눈 보정) "
                                     "(보정 없이는 용접선 위치 오차 평균 8 mm, E72)")
        with self.lock:
            if self.exec:
                raise HTTPException(409, "실행 중에는 스캔할 수 없음")
            wp0, m = self.wp, self.m
            q_now = (self.real.read()[:6] if real_on else self.sim.q[:6]).copy()
        q_scan, vis = hover_scan_pose(WeldPlanner(m, HOME_Q), wp0.seams[0])
        if q_scan is None:
            raise HTTPException(409, "손목 카메라로 공작물을 볼 수 있는 스캔 자세를 찾지 못함")
        self._start_move(q_scan, "scan", target)   # 스캔 자세 탐색 동안 시작된 실행은 덮어쓰지 않음(리뷰 H1) → 409
        self.log("vision", f"손목 카메라 스캔 자세로 이동({target}, 용접선 가시 {vis:.0%})")
        if not self._wait_idle(30.0):
            raise HTTPException(504, "스캔 자세 이동 시간 초과")
        time.sleep(0.3)                                         # 정착
        if not self._at(q_scan, real_on):
            raise HTTPException(409, "스캔 자세에 도달하지 못함(정지됨?) — 스캔 취소")
        # 영상과 그 순간의 관절각(실기는 엔코더)
        with self.lock:
            q_cam = (self.real.read()[:6] if real_on else self.sim.q[:6]).copy()
        if real_on and dev:
            from .wristcam import grab_wrist_camera
            img = grab_wrist_camera(dev)                # 렌즈 왜곡 보정 → 트윈 핀홀(fovy) 영상
            if img is None:
                raise HTTPException(503, f"손목 카메라 영상 없음({dev}) 또는 렌즈 내부 파라미터 없음(scripts/wrist_intrinsics.py)")
            virt = False
        else:
            img = self._wrist_sim_image(q_cam)
            virt = True
        d = mujoco.MjData(m); d.qpos[:6] = q_cam; mujoco.mj_forward(m, d)
        cid = m.camera("wrist_cam_real").id
        Rc, pc = d.cam_xmat[cid].reshape(3, 3).copy(), d.cam_xpos[cid].copy()
        dbgdir = os.environ.get("WELDBOT_DEBUG_DIR")
        if dbgdir:
            os.makedirs(dbgdir, exist_ok=True)
            stamp = int(time.time())               # 영상·json 같은 이름(초 경계에서 갈리지 않게)
            cv2.imwrite(os.path.join(dbgdir, f"wrist_{stamp}.png"), img[:, :, ::-1])
            json.dump({"q_scan": np.round(q_scan, 4).tolist(), "q_cam": np.round(q_cam, 4).tolist(), "truth": self._sim_truth(),
                       "cad_kind": wp0.name, "center": [self.wp_args.get("x0", 0.27), self.wp_args.get("y0", 0.0)],
                       "tool": self.tool["name"], "t": time.time()},
                      open(os.path.join(dbgdir, f"wrist_{stamp}.json"), "w"))
        rmask = robot_mask(m, d, W=img.shape[1], H=img.shape[0])
        info = {"scan_q": np.round(q_cam, 4).tolist(), "seam_visibility": round(vis, 2)}
        # 이음 종류: VLM(월드 위로 회전 + 공작물 영역 확대, E64 16/16) → 실패 시 현재 지정 종류
        kind, type_src = wp0.name, "cad_hint"
        if use_vlm:
            roi = np.array([np.array(b.center) + np.array([sx, sy, sz]) * np.array(b.half) * 1.6 for b in wp0.boxes
                            for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)])
            try:
                crop = upright_roi(remove_robot(img, rmask), m, d, roi)     # 로봇 화소 제거 후(E64b)
                v = vlm_classify(crop, url=LLM_URL, crop=False)
                info["vlm"] = v
                with self.lock:
                    self.last_oblique = crop
                if v.get("confidence", 0) >= 0.7 and v.get("joint_type") in ("fillet", "butt", "lap", "circle"):
                    kind, type_src = v["joint_type"], "vlm_wrist"
            except Exception as e:
                info["vlm_error"] = str(e)[:200]
        info["type_source"] = type_src
        # 위치: 모델 기반 정합(E65). 겹치기↔맞대기는 VLM 이 위에서 본 영상에서 헷갈리므로(E64c) 두 모델로 모두 맞춰
        # 정합 점수가 높은 쪽(차이 0.01 미만이면 VLM)을 택한다 — 합성-분석(analysis-by-synthesis) 판별
        a = self.wp_args

        def run_loc(k):
            loc = WristLocator(k, Rc, pc, float(m.cam_fovy[cid]), center=(a["x0"], a["y0"]))
            try:
                return loc.locate(img, rmask)
            finally:
                loc.close()
        r = run_loc(kind)
        if kind in ("fillet", "lap", "butt"):
            # 판 이음 3종을 모두 맞춰 정합 점수가 가장 높은 쪽(VLM 보다 0.01 이상 높을 때만 교체). E67e: 공식 마운트 시점에서
            # VLM 이 겹치기를 필릿으로 오판(필릿 정합 0.89 vs 겹치기 ≈0.96) — 겹치기·맞대기만 비교하던 것을 확장
            fits = {kind: r}
            for alt in ("fillet", "lap", "butt"):
                if alt != kind:
                    fits[alt] = run_loc(alt)
            info["type_fusion"] = {k: round(v["score"], 4) for k, v in fits.items()}
            best = max(fits, key=lambda k: fits[k]["score"])
            if best != kind and fits[best]["score"] > r["score"] + 0.01:
                kind, r, type_src = best, fits[best], type_src + "+model_fit"
                info["type_source"] = type_src
        est = {"kind": kind, "x0": round(r["x0"], 4), "y0": round(r["y0"], 4), "yaw_deg": round(r["yaw_deg"], 2),
               "resid_mm": 0.0, "match_score": round(r["score"], 3)}
        ok_, why = plausible(est)
        res = {"source": "wrist", "info": {**info, "joint_type": "fillet" if kind == "circle" else kind, "pose": est}}
        if virt and self.real is not None and self.real.connected:
            # 실기 연결인데 실물 손목 카메라가 없음 → 가상 영상 추정으로 실기 트윈을 옮기지 않음(리뷰 H2)
            res["info"]["twin_sync_skipped"] = "가상 영상"
            self.scan_ok = True
        elif not ok_ or r["score"] < 0.3:
            res["info"]["rejected"] = why or f"정합 점수 낮음({r['score']:.2f})"
            self.scan_ok = False        # 공작물을 확인하지 못함 → 손목 전용 구성에서는 계획 거부(지그 기본 위치로 '허공 용접' 방지)
            self.log("vision", f"손목 스캔 위치 추정 보류: {res['info']['rejected']}")
            with self.lock:
                self.detected = None    # 거부된 스캔의 용접선을 이후 계획이 쓰지 않게(리뷰 M)
        elif needs_sync(self.wp, est):
            self.scan_ok = True
            self.set_workpiece(est["kind"], est["x0"], est["y0"], est["yaw_deg"], keep_pose=True)
            res["twin_sync"] = {**est, "applied": True}
            self.log("scene", f"트윈 동기화(손목 카메라): {kind} (x0={est['x0']:.3f}, y0={est['y0']:.3f}, yaw={est['yaw_deg']:.1f}°)")
        if ok_ and r["score"] >= 0.3:
            self.scan_ok = True
        rejected = "rejected" in res["info"]
        seams = self.wp.seams
        # 화면 확인용: 추정 공작물 용접선을 영상에 겹쳐 그림
        from .wristcam import project
        dbg = img.copy()
        for s_ in seams:
            uv = project(m, d, s_.points, W=img.shape[1], H=img.shape[0])
            uv = uv[np.isfinite(uv).all(1)].astype(np.int32)
            if len(uv) > 1:
                cv2.polylines(dbg, [uv.reshape(-1, 1, 2)], False, (0, 220, 255), 2)
        res.update({"n": len(seams), "seams": [{"id": s_.id, "joint_type": s_.joint_type, "points": np.round(s_.points, 4).tolist(),
                                                "note": s_.note} for s_ in seams]})
        with self.lock:
            self.last_scan = {"img": img, "dbg": dbg, **res}
            if not rejected:
                self.detected = list(seams)
                self.detected_source = "sim" if virt else "camera"
        if virt and self.real is not None and self.real.connected:
            res["warning"] = "실물 손목 카메라 장치(WELDBOT_WRIST_CAMERA)가 없어 가상 영상으로 본 결과 — 실기 계획에는 지그 좌표 사용"
        self.scan_fresh = True
        self.log("vision", f"손목 스캔: {kind} ({type_src}), 위치 x0={est['x0']:.3f} y0={est['y0']:.3f} yaw={est['yaw_deg']:.1f}° (정합 {r['score']:.2f}, {r['renders']}회 렌더)")
        return res

    def _check_auto_halt(self, by_agent=True):
        """■ 로 중단된 자율 임무(에이전트가 아직 돌고 있을 수 있음)의 계획·실행·홈 이동을 거부.
        에이전트 요청(X-WeldBot-Agent 헤더)만 막는다 — 사람 운영자의 UI 조작(홈 복귀 등)은 막지 않는다(리뷰 #4)."""
        if not by_agent:
            return
        auto = getattr(self, "auto", None)
        if auto is not None and auto.halted and auto.state == "running":
            raise HTTPException(423, "정지(■)로 자율 임무가 중단됨 — 사람 확인 후 자율 모드를 다시 시작하세요")

    def stop(self):
        # ■ 은 자율 모드도 끈다 — 락을 놓은 틈에 에이전트가 새 실행을 시작하지 못하게 먼저 차단(리뷰 #5)
        auto = getattr(self, "auto", None)
        if auto is not None and auto.state != "idle":
            auto.halt()
        with self.lock:
            ex = self.exec
            self.exec = None
            self.hold_q = np.array(list(self.sim.q[:6]) + [0.0])
            if self.real is not None and self.real.connected:
                try:
                    self.real.stop()
                except Exception as e:      # 읽기 실패해도 비상정지 상태는 반드시 설정
                    self.real.estop = True
                    self.log("error", f"비상정지 중 통신 오류: {e!r}")
        self.log("safety", "정지 명령 수신 — 현재 자세 유지" + (" (실기 비상정지)" if self.real else ""))
        return {"ok": True, "was_running": ex is not None}


# ---------------------------------------------------------------------- 실기 카메라
def grab_oblique_camera():
    """경사 카메라(이음 종류 판정용, E23). WELDBOT_OBLIQUE_CAMERA = /dev/videoN 또는 이미지 파일(시험용). 없으면 None."""
    src = os.environ.get("WELDBOT_OBLIQUE_CAMERA")
    if not src:
        return None
    if not src.startswith("/dev/") and os.path.exists(src):
        return cv2.cvtColor(cv2.imread(src), cv2.COLOR_BGR2RGB)
    return grab_usb_camera(src) if src.startswith("/dev/") else None


def grab_usb_camera(dev=None):
    import glob
    test_img = os.environ.get("WELDBOT_CAMERA_IMAGE")      # 시험용: 카메라 대신 이미지 파일(E51)
    if test_img and os.path.exists(test_img) and dev is None:
        return cv2.cvtColor(cv2.imread(test_img), cv2.COLOR_BGR2RGB)
    from .live_cameras import shared_frame
    handled, image = shared_frame(dev)
    if handled:
        return image
    dev = dev or os.environ.get("WELDBOT_CAMERA")          # 상단 카메라 장치 지정(경사 카메라와 구분)
    oblique = os.environ.get("WELDBOT_OBLIQUE_CAMERA")
    others = {os.path.realpath(x) for x in (oblique, os.environ.get("WELDBOT_WRIST_CAMERA")) if x}
    devs = [dev] if dev else [d for d in sorted(glob.glob("/dev/video*")) if os.path.realpath(d) not in others]   # 손목 카메라를 상단으로 오인 금지(리뷰 M)
    for d in devs:
        cap = cv2.VideoCapture(d)
        ok, frame = cap.read()
        cap.release()
        if ok:
            return cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
    return None


def load_camera_calib():
    p = os.path.join(ROOT, "config", "camera_calibration.json")
    if not os.path.exists(p):
        raise HTTPException(503, "카메라 캘리브레이션 없음 (scripts/calibrate_camera.py)")
    c = json.load(open(p))
    return np.array(c["K"]), np.array(c["R"]), np.array(c["t"])


# ---------------------------------------------------------------------- API
app = FastAPI(title="WeldBot", version="0.1")
core: Core | None = None


TELEOP_ZMQ = os.environ.get("WELDBOT_TELEOP_ZMQ", "tcp://127.0.0.1:5557")
TELEOP_FRESH_S = 0.5


def _teleop_q():
    """scripts/teleop_bridge.py 가 방송한 팔로워 관절각(최근 0.5 s 이내만). 서버가 실물에 직접 연결돼 있으면 쓰지 않음."""
    tp = getattr(core, "teleop", None)
    if (tp is None or time.time() - tp["t"] > TELEOP_FRESH_S or core.real is not None
            or not getattr(core, "teleop_mirror", True)):
        return None
    return tp["q"]


def _teleop_listener():
    """텔레옵 브리지(ZMQ PUB) 구독: 리더–팔로워 텔레옵 중 트윈·실물 고스트가 실물을 따라가게 한다(실기 명령 없음)."""
    try:
        import zmq
    except ImportError:
        return
    s = zmq.Context.instance().socket(zmq.SUB)
    s.setsockopt(zmq.CONFLATE, 1)                 # 최신 값만
    s.setsockopt_string(zmq.SUBSCRIBE, "")
    s.connect(TELEOP_ZMQ)
    cal = load_calibration()
    mine = core                                   # 서버 재시작(시험의 TestClient 등) 뒤 새 Core 에 쓰지 않게
    was = False
    while core is mine:
        if not s.poll(500):
            continue
        msg = json.loads(s.recv_string())
        mine.teleop = {"t": time.time(), "q": lerobot_pos_to_rad(msg["pos"], cal)}
        now = _teleop_q() is not None
        if now != was:
            mine.log("real", "텔레옵 미러링 시작 (scripts/teleop_bridge.py)" if now else "텔레옵 미러링 중지")
            was = now
    s.close()


@app.on_event("startup")
def _startup():
    global core
    core = Core()
    threading.Thread(target=_teleop_listener, daemon=True).start()


def _jpg(img_rgb, q=85):
    ok, buf = cv2.imencode(".jpg", img_rgb[:, :, ::-1], [cv2.IMWRITE_JPEG_QUALITY, q])
    return buf.tobytes()


class WPReq(BaseModel):
    kind: str = "fillet"
    x0: float = 0.27
    y0: float = 0.0
    yaw_deg: float = 0.0
    block_mm: list[float] | None = None     # 블록 공작물 치수(길이·폭·높이 mm) — 없으면 시연 기본 68×50×25


class PlanReq(BaseModel):
    params: dict = {}
    source: str = "auto"


class ExecReq(BaseModel):
    plan_id: str
    target: str = "sim"
    speed: float = 1.0          # 실기 첫 투입용 저속 배율(0.25~1.0). 경로는 그대로, 시간축만 늘림


class RealReq(BaseModel):
    bus: str = "mock"           # mock | feetech | lerobot
    port: str | None = None


class ChatReq(BaseModel):
    message: str
    session: str = "webui"
    backend: str = "auto"       # auto | openclaw | builtin


@app.get("/api/status")
def status():
    s = core.snapshot()
    s.pop("poses", None); s.pop("poses_real", None)
    s["workpiece"] = {"kind": core.wp.name, "title": core.wp.title,
                      "seams": [{"id": x.id, "joint_type": x.joint_type, "note": x.note} for x in core.wp.seams],
                      "args": {k: v for k, v in core.wp_args.items() if k != "items"}}       # 현재 배치(x0·y0·yaw·크기)
    s["detected"] = None if not core.detected else [{"id": x.id, "joint_type": x.joint_type, "note": x.note}
                                                     for x in core.detected]
    s["plans"] = [{"plan_id": p.id, "ok": p.report.get("ok"), "sim_verified": p.report.get("sim_verified"),
                   "score": p.report.get("quality_score"), "wp_version": p.report.get("wp_version")} for p in list(core.plans.values())[-5:]]
    s["wp_version"] = core.wp_version
    s["events"] = list(core.events)[-8:]
    from .wps import lookup as _wl, summary as _ws
    _seams = core.detected or core.wp.seams
    s["wps"] = _ws(_wl(_seams[0].joint_type, core.tool.get("type"), 4.0)) if _seams else None   # 계획 전 근거(LLM 이 인용)
    return s


@app.get("/api/wps")
def wps_table():
    """용접 절차(WPS) 표 — 값마다 출처(config/wps.json)."""
    from .wps import load
    return load()


@app.get("/api/model")
def model_geometry():
    """three.js 용 기하: 로봇 바디별 visual geom(메시 정점/면) + 공작물·테이블."""
    from .robot_appearance import render_rgba
    m = core.m
    bodies = []
    for bname in ROBOT_BODIES:
        b = m.body(bname).id
        geoms = []
        for g in range(m.ngeom):
            if m.geom_bodyid[g] != b:
                continue
            gt = m.geom_type[g]
            if gt == mujoco.mjtGeom.mjGEOM_MESH and m.geom_group[g] not in (1, 2):
                continue          # 충돌용 복제 메시(그룹 0) 제외 — 그룹 2 = 손목 카메라 마운트·모듈(실물 STL)
            item = {"pos": m.geom_pos[g].round(6).tolist(), "quat": m.geom_quat[g].round(6).tolist(),
                    "rgba": m.geom_rgba[g].round(3).tolist(), "name": m.geom(g).name}
            mat = m.geom_matid[g]
            if mat >= 0:
                item["rgba"] = m.mat_rgba[mat].round(3).tolist()
            if gt == mujoco.mjtGeom.mjGEOM_MESH:
                mid = m.geom_dataid[g]
                va, vn = m.mesh_vertadr[mid], m.mesh_vertnum[mid]
                fa, fn = m.mesh_faceadr[mid], m.mesh_facenum[mid]
                item["type"] = "mesh"
                item["mesh"] = m.mesh(mid).name
                item["v"] = base64.b64encode(m.mesh_vert[va:va + vn].astype(np.float32).tobytes()).decode()
                item["f"] = base64.b64encode(m.mesh_face[fa:fa + fn].astype(np.uint32).tobytes()).decode()
            elif gt == mujoco.mjtGeom.mjGEOM_CAPSULE:
                item.update(type="capsule", size=m.geom_size[g][:2].tolist())
            elif gt == mujoco.mjtGeom.mjGEOM_CYLINDER:
                item.update(type="cylinder", size=m.geom_size[g][:2].tolist())
            elif gt == mujoco.mjtGeom.mjGEOM_BOX and m.geom_group[g] == 2:     # 손목 카메라 몸체(E62)
                item.update(type="box", size=m.geom_size[g][:3].tolist())
            else:
                continue
            item['rgba']=render_rgba(item)
            geoms.append(item)
        bodies.append({"name": bname, "geoms": geoms})
    from .scene import ARUCO_LAYOUT, ARUCO_SIZE
    markers = [{"id": k, "x": v[0], "y": v[1], "size": ARUCO_SIZE} for k, v in ARUCO_LAYOUT.items()]
    wpj = core.wp.to_json()
    from .pac_board import is_pac
    if is_pac(core.wp):                    # PAC 시연 지그(타공판·받침·연결부) 메시 — 월드 고정
        d = mujoco.MjData(m); mujoco.mj_kinematics(m, d)
        jbs = {m.body("pac_jig").id, m.body("pac_topcam").id}; jig = []
        for g in range(m.ngeom):
            if m.geom_bodyid[g] not in jbs or m.geom_type[g] != mujoco.mjtGeom.mjGEOM_MESH:
                continue
            mid = m.geom_dataid[g]; va, vn = m.mesh_vertadr[mid], m.mesh_vertnum[mid]; fa, fn = m.mesh_faceadr[mid], m.mesh_facenum[mid]
            q = np.zeros(4); mujoco.mju_mat2Quat(q, d.geom_xmat[g])
            jig.append({"name": m.geom(g).name, "pos": d.geom_xpos[g].round(6).tolist(), "quat": q.round(6).tolist(),
                        "rgba": m.geom_rgba[g].round(3).tolist(), "type": "mesh",
                        "v": base64.b64encode(m.mesh_vert[va:va + vn].astype(np.float32).tobytes()).decode(),
                        "f": base64.b64encode(m.mesh_face[fa:fa + fn].astype(np.uint32).tobytes()).decode()})
        wpj["jig"] = jig
    # Static collision decomposition shared with the observational PhysX scene.
    ds = mujoco.MjData(m); mujoco.mj_forward(m, ds)
    wpj["colliders"] = []
    for g in range(m.ngeom):
        if m.geom_type[g] != mujoco.mjtGeom.mjGEOM_BOX or not m.geom_contype[g]:
            continue
        if int(m.body_rootid[m.geom_bodyid[g]]) in {m.body("base_link").id}:
            continue
        if m.body(int(m.geom_bodyid[g])).name not in ("world", "workpiece", "pac_jig"):
            continue
        q = np.zeros(4); mujoco.mju_mat2Quat(q, ds.geom_xmat[g])
        wpj["colliders"].append({"name": m.geom(g).name, "pos": ds.geom_xpos[g].tolist(),
            "half": m.geom_size[g].tolist(), "quat": q.tolist()})
    dc = mujoco.MjData(m); mujoco.mj_forward(m, dc)               # 고정 카메라(상단) — UI 가 본체·시야를 그림
    wpj["cameras"] = [{"name": "top_cam", "pos": dc.cam_xpos[m.camera("top_cam").id].round(5).tolist(),
                       "xmat": dc.cam_xmat[m.camera("top_cam").id].round(6).tolist(),
                       "fovy": float(m.cam_fovy[m.camera("top_cam").id]), "aspect": 640 / 480}]
    from .laser_tool import assembly
    return {"bodies": bodies, "workpiece": wpj, "table": {"x": [-0.10, 0.65], "y": [-0.90, 0.90]},
            "markers": markers,
            "joints": ALL_JOINTS, "home": HOME_Q,
            "tool_assembly": assembly()}


@app.post("/api/workpiece")
def set_workpiece(req: WPReq):
    wp = core.set_workpiece(req.kind, req.x0, req.y0, req.yaw_deg, block_mm=req.block_mm)
    if req.kind in ("block", "block_pac"):                 # 놓을 수 없는 자리 경고(타공판 밖·마커 덮음)
        from .block_free import placement_issues
        warn = placement_issues(req.kind, req.x0, req.y0, req.yaw_deg, req.block_mm)
        if warn:
            core.log("scene", "배치 경고: " + " / ".join(warn))
            return {"ok": True, "workpiece": wp.to_json(), "warnings": warn}
    return {"ok": True, "workpiece": wp.to_json()}


class VirtualLightReq(BaseModel):
    enabled: bool


@app.post("/api/scene/lights")
def virtual_lights(req: VirtualLightReq):
    from .t_plate import booth
    from .pac_board import is_pac
    with core.lock:
        if core.exec is not None:
            raise HTTPException(409,"시뮬 실행을 정지한 뒤 조명을 변경하세요.")
        if not is_pac(core.wp):
            raise HTTPException(409,"포토부스 장면에서 가상 조명을 변경하세요.")
        config=booth()
        for light in config.get("lights",[]):
            light["enabled"]=req.enabled
        path=os.path.join(ROOT,"config","booth.json")
        with open(path+".tmp","w",encoding="utf-8") as f:
            json.dump(config,f,ensure_ascii=False,indent=2)
        os.replace(path+".tmp",path)
        core.set_workpiece(**core.wp_args,keep_pose=True)
    return {"enabled":req.enabled,"scope":"simulation_only","wp_version":core.wp_version}


@app.post("/api/scan")
def scan(request: Request, source: str = "auto", vlm: int = 1):
    return core.scan(source, use_vlm=bool(vlm), by_agent=_by_agent(request))


@app.get("/api/camera/scan.jpg")
def scan_img(overlay: int = 1):
    if not core.last_scan:
        raise HTTPException(404, "scan 이력 없음")
    return Response(_jpg(core.last_scan["dbg" if overlay else "img"]), media_type="image/jpeg")


@app.get("/api/camera/{cam}.jpg")
def camera(cam: str):
    if cam == "inspect" and getattr(core, "last_inspect_img", None) is not None:
        return Response(_jpg(core.last_inspect_img), media_type="image/jpeg")
    if cam == "oblique_scan" and getattr(core, "last_oblique", None) is not None:
        return Response(_jpg(core.last_oblique), media_type="image/jpeg")
    if cam not in ("top_cam", "demo_cam", "wrist_cam", "oblique_cam", "wrist_cam_real") or \
            mujoco.mj_name2id(core.m, mujoco.mjtObj.mjOBJ_CAMERA, cam) < 0:      # 시연 구성에 없는 카메라(보조) 포함
        raise HTTPException(404)
    img, _ = core.render(cam, overlay=core.bead_live[-400:] if core.bead_live else None)
    return Response(_jpg(img), media_type="image/jpeg")


SEAM_WEIGHTS = os.environ.get("WELDBOT_SEAM_WEIGHTS", os.path.join(ROOT, "outputs", "seamdet", "v12_s", "weights", "best.pt"))
_seam = {"model": None, "lock": threading.Lock()}


@app.get("/api/seam/{cam}.jpg")
def seam_yolo(cam: str, conf: float = 0.25):
    """시뮬 카메라 영상 + YOLO-seg 용접선 검출(seamdet) 겹쳐 보기. 결과 요약은 X-Seam-* 헤더."""
    if cam not in ("top_cam", "demo_cam", "wrist_cam", "oblique_cam", "wrist_cam_real") or \
            mujoco.mj_name2id(core.m, mujoco.mjtObj.mjOBJ_CAMERA, cam) < 0:
        raise HTTPException(404)
    img, _ = core.render(cam)
    with _seam["lock"]:                             # 모델 1개를 여러 요청이 나눠 씀(CPU 추론 ~100 ms)
        if _seam["model"] is None:
            if not os.path.exists(SEAM_WEIGHTS):
                raise HTTPException(503, f"용접선 모델 없음: {SEAM_WEIGHTS}")
            import torch
            from ultralytics import YOLO
            torch.set_num_threads(int(os.environ.get("WELDBOT_SEAM_THREADS", "4")))   # OMP_NUM_THREADS=1(시뮬용)과 별개
            _seam["model"] = YOLO(SEAM_WEIGHTS)
        from seamdet.infer import predict_seams
        t0 = time.time()
        preds = predict_seams(_seam["model"], np.ascontiguousarray(img[:, :, ::-1]), conf)
        ms = (time.time() - t0) * 1000
    vis = img[:, :, ::-1].copy()                    # BGR 에서 그림
    colors = {0: (40, 40, 255), 1: (255, 200, 40)}  # 필릿 = 빨강, 맞대기 = 하늘
    for p in preds:
        c = colors.get(p["cls"], (255, 255, 255))
        m = p["mask"] > 0
        vis[m] = (0.55 * vis[m] + 0.45 * np.array(c)).astype(np.uint8)
        for pl in p["polylines"]:
            cv2.polylines(vis, [pl.astype(np.int32)], False, c, 2, cv2.LINE_AA)
        if p["polylines"]:
            x, y = p["polylines"][0][0].astype(int)
            cv2.putText(vis, f"{('fillet', 'butt')[p['cls']]} {p['conf']:.2f}", (x + 4, y - 4),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.45, c, 1, cv2.LINE_AA)
    cv2.putText(vis, f"YOLO seams {len(preds)}  {ms:.0f} ms", (8, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 1, cv2.LINE_AA)
    summary = ", ".join(f"{('fillet', 'butt')[p['cls']]}:{p['conf']:.2f}" for p in preds)
    return Response(_jpg(vis[:, :, ::-1]), media_type="image/jpeg",
                    headers={"X-Seam-N": str(len(preds)), "X-Seam-Ms": f"{ms:.0f}", "X-Seam-List": summary or "-"})


@app.get("/api/frames")
def frames():
    """ROS TF 용 공구·카메라 프레임(E63): 활성 공구 끝(tcp, gripper_link 기준)과 실물 손목 카메라 광학 프레임
    (ROS optical: z=시선, x=오른쪽, y=아래; 부모 링크 기준). 공구 교체·손-눈 보정 결과가 바로 반영된다."""
    from scipy.spatial.transform import Rotation as Rot
    m = core.m
    d = mujoco.MjData(m); mujoco.mj_forward(m, d)
    def rel(parent, pos_w, R_w):
        b = m.body(parent).id; Rb = d.xmat[b].reshape(3, 3); pb = d.xpos[b]
        p = Rb.T @ (pos_w - pb); R = Rb.T @ R_w
        q = Rot.from_matrix(R).as_quat()           # x y z w
        return {"parent": parent, "xyz": np.round(p, 6).tolist(), "quat_xyzw": np.round(q, 8).tolist()}
    out = {"tool": core.tool["name"]}
    b0 = m.body("base_link").id      # 받침대(base_raise, E68) 만큼 world 위 — 표시물(용접선·비드·끝점)은 world 좌표
    out["base_link"] = {"parent": "world", "xyz": np.round(d.xpos[b0], 6).tolist(),
                        "quat_xyzw": np.round(Rot.from_matrix(d.xmat[b0].reshape(3, 3)).as_quat(), 8).tolist()}
    sid = m.site("torch_tip").id
    out["tcp"] = rel("gripper_link", d.site_xpos[sid], d.site_xmat[sid].reshape(3, 3))
    try:
        cid = m.camera("wrist_cam_real").id
        Rc = d.cam_xmat[cid].reshape(3, 3) @ np.diag([1.0, -1.0, -1.0])     # MuJoCo(−z 시선, y 위) → ROS optical
        out["wrist_camera_optical"] = rel(m.body(m.cam_bodyid[cid]).name, d.cam_xpos[cid], Rc)
        from .wristcam import load_config
        cfg = load_config()
        W, H = cfg.get("width", 640), cfg.get("height", 480)
        f = 0.5 * H / np.tan(np.deg2rad(m.cam_fovy[cid]) / 2)
        out["wrist_camera_info"] = {"width": W, "height": H, "K": [f, 0, W / 2, 0, f, H / 2, 0, 0, 1]}
    except Exception:
        pass
    return out


def _by_agent(request: Request) -> bool:
    """에이전트 도구 호출(agent.dispatch, OpenClaw CLI 포함)은 X-WeldBot-Agent: 1 헤더를 붙인다."""
    return request.headers.get("x-weldbot-agent") == "1"


@app.post("/api/plan")
def plan(req: PlanReq, request: Request):
    p = core.plan(req.params, req.source, by_agent=_by_agent(request))
    return p.summary()


@app.get("/api/plan/{pid}")
def get_plan(pid: str, stride: int = 2):
    p = core.plans.get(pid)
    if p is None:
        raise HTTPException(404)
    js = p.to_json(stride=stride)
    # 미리보기용 바디 포즈(고스트)
    d = mujoco.MjData(core.m)
    poses = []
    for q in p.q[::stride]:
        d.qpos[:6] = q
        mujoco.mj_kinematics(core.m, d)
        poses.append(core.body_poses(d))
    js["poses"] = poses
    js["dt"] = DT * stride
    js["seams"] = [{"id": s.id, "points": np.round(s.points, 4).tolist()} for s in p.seams]
    return js


@app.post("/api/inspect")
def inspect(vlm: int = 1):
    return core.inspect(use_vlm=bool(vlm))


class LayoutReq(BaseModel):
    items: list | None = None


@app.post("/api/layout")
def set_layout(req: LayoutReq):
    """여러 판 배치(빈 items → config/layout.json). 계획은 sequence=nearest·segment_mode 로 순서·분할."""
    wp = core.set_workpiece("layout", items=req.items)
    return {"ok": True, "workpiece": wp.to_json()}


class ApproveReq(BaseModel):
    by: str = "operator"


@app.post("/api/plan/{pid}/approve")
def approve_plan(pid: str, req: ApproveReq):
    """사람 승인(Abagy '스캔 확인'·Kranendonk RinasWeld 'verify → one-click' 방식): 시뮬 검증 통과 계획에만, 누가·언제 승인했는지
    계획 기록에 남김(추적성). UI 는 승인 전 '실기 실행'을 막는다."""
    p = core.plans.get(pid)
    if p is None:
        raise HTTPException(404, "계획 없음")
    if not p.report.get("sim_verified"):
        raise HTTPException(409, "시뮬 검증을 통과하지 못한 계획은 승인할 수 없음")
    p.report["approved"] = {"by": req.by[:40], "at": time.strftime("%Y-%m-%d %H:%M:%S")}
    core.log("plan", f"계획 {pid} 승인({req.by[:40]})")
    return {"ok": True, "approved": p.report["approved"]}


class LearnReq(BaseModel):
    iters: int = 5
    backlash_deg: float | None = None      # 없으면 config/backlash.json(실측), 그것도 없으면 1.0°(E56 실측 범위 가정)


@app.post("/api/plan/{pid}/learn")
def learn_plan(pid: str, req: LearnReq):
    """반복 학습 제어(ILC, E73): 같은 경로를 시뮬로 반복 실행하며 백래시·처짐 등 계통 오차를 학습한 새 계획을 만든다.
    가장 좋은 패스만 채택(나빠지면 원래 계획 유지). 결과 계획은 표준 시뮬 검증을 다시 거친다(sim_verified)."""
    from .ilc import learn
    from .backlash import load_backlash
    p = core.plans.get(pid)
    if p is None:
        raise HTTPException(404, "계획 없음")
    if core.exec:
        raise HTTPException(409, "실행 중")
    bl = np.deg2rad([req.backlash_deg] * 6) if req.backlash_deg is not None else load_backlash()
    if not np.any(bl > 0):
        bl = np.deg2rad([1.0] * 6)
    m = build_model(core.wp, save=False, tool=core.tool["name"])
    planner = WeldPlanner(m, HOME_Q)
    lp, hist = learn(planner, m, p, HOME_Q, iters=max(1, min(int(req.iters), 8)), backlash=bl)
    if lp is p:
        core.log("plan", f"반복 학습(ILC) {pid}: 개선 없음 — 원래 계획 유지 ({hist[0]['tip_err_mean_mm']} mm)")
        return {"ok": True, "improved": False, "plan_id": pid, "history": hist}
    import copy as _copy
    lp = _copy.copy(lp); lp.id = f"{pid}L"; lp.report = dict(p.report)
    simr = SimRobot(m, HOME_Q); simr.backlash = bl
    res = simr.run_plan(lp, seam_pts=lp.seams[0].points)
    lp.sim = res
    dep = res.get("deposit_err_mm", {}).get("mean")
    lp.report.update({"sim_verified": bool(p.report.get("ok") and res["track_err_mm"]["weld_max"] < 3.0 and dep is not None and dep < 1.5),
                      "ilc": {"history": hist, "from": pid, "backlash_deg": round(float(np.rad2deg(bl.max())), 2)},
                      "sim_backlash_deg": round(float(np.rad2deg(bl.max())), 2), "derived_from": pid})
    lp.report.pop("approved", None)                  # 명령이 바뀌었으니 다시 승인
    with core.lock:
        core.plans[lp.id] = lp
    b = [h for h in hist if h.get("best")][0]
    core.log("plan", f"반복 학습(ILC) {pid} → {lp.id}: 토치 끝 오차 평균 {hist[0]['tip_err_mean_mm']} → {b['tip_err_mean_mm']} mm, "
                     f"최대 {hist[0]['tip_err_max_mm']} → {b['tip_err_max_mm']} mm ({b['pass']}회째 채택)", plan_id=lp.id)
    return {"ok": True, "improved": True, "plan_id": lp.id, "history": hist}


@app.get("/api/report/{pid}.html")
def weld_report(pid: str):
    """한 번에 용접 보고서(Fronius WeldCube PDF 보고서·Novarc NovData 일일 보고 방식): 공구·WPS·조건·시뮬 검증·용접선별 검사·
    영상·보정 상태·승인 이력. 브라우저 인쇄로 PDF."""
    from .report import weld_report_html
    p = core.plans.get(pid)
    if p is None:
        raise HTTPException(404, "계획 없음")
    return Response(weld_report_html(core, p), media_type="text/html; charset=utf-8")


@app.post("/api/execute")
def execute(req: ExecReq, request: Request):
    return core.execute(req.plan_id, req.target, speed=req.speed, by_agent=_by_agent(request))


class ToolReq(BaseModel):
    name: str


@app.get("/api/tools")
def tools_list():
    from .tools import load_tools
    js = load_tools()
    return {"active": core.tool["name"], "tools": [{"name": k, **{kk: v[kk] for kk in ("label", "type", "length", "defaults") if kk in v}}
                                                    for k, v in js["tools"].items()]}


class ToolAddReq(BaseModel):
    name: str
    label: str = ""
    type: str = "smaw"
    length_mm: float
    diameter_mm: float
    mass_g: float | None = None
    overwrite: bool = False


@app.post("/api/tools/add")
def tools_add(req: ToolAddReq):
    """실측한 용접봉을 새 공구로 등록(선택은 /api/tool). 기본 공정 조건은 종류·지름으로 자동."""
    from .tools import add_tool
    try:
        t = add_tool(req.name, req.label, req.type, req.length_mm, req.diameter_mm, req.mass_g, overwrite=req.overwrite)
    except ValueError as e:
        raise HTTPException(400, str(e))
    core.log("scene", f"공구 등록: {t['label']} ({req.length_mm:.0f} mm, Ø{req.diameter_mm} mm) — {t['length_note']}")
    return {"ok": True, "tool": t}


@app.post("/api/tool")
def tool_set(req: ToolReq):
    try:
        prof = core.set_tool(req.name)
    except KeyError as e:
        raise HTTPException(404, str(e))
    return {"ok": True, "tool": prof}


@app.post("/api/stop")
def stop():
    result = core.stop()
    from .teleop_setup import request_stop
    request_stop()
    return result


@app.post("/api/home")
def home(request: Request, target: str = "sim"):
    return core.go_home(target, by_agent=_by_agent(request))


@app.get("/api/bead")
def bead(since: int = 0):
    return {"seq": core.bead_seq, "points": core.bead_live[since:], "n": len(core.bead_live)}


@app.post("/api/real/connect")
def real_connect(req: RealReq):
    if core.real is not None and core.real.connected:
        return {"ok": True, "already": True}
    if core.exec is not None:            # 안전 리뷰 H2: 실행 도중 연결하면 궤적 중간 자세로 튈 수 있음
        raise HTTPException(409, "실행 중에는 실기를 연결할 수 없음 — 정지/완료 후 연결")
    port = req.port or find_port()
    if req.bus != "mock" and not port:
        import glob as _g
        n = len(_g.glob("/dev/ttyACM*") + _g.glob("/dev/ttyUSB*"))
        raise HTTPException(404, "시리얼 포트 없음 (/dev/ttyACM*)" if n == 0 else
                            f"시리얼 장치가 {n}개라 팔로워를 고를 수 없음(리더암일 수 있음) — 포트를 직접 지정하거나 "
                            "udev 별칭 /dev/so102_follower 를 만드세요(SO-102 docs/2. ports.md)")
    cal = load_calibration()
    bus = make_bus(req.bus, port, cal)
    arm = RealArm(bus, cal, model=core.m, kp_model=SERVO["kp"])
    # 영점 미확인(LeRobot 보정에서 가져온 임시 영점 등): 실제 서보면 연결·읽기는 허용, 이동은 거부(트윈과 실물이 수십 도 어긋날 수 있음)
    core.zero_unverified = req.bus != "mock" and not all(c.zero_verified for c in cal[:6])
    if core.zero_unverified:
        arm.notes = list(getattr(arm, "notes", [])) + [
            "영점 미확인(zero_verified=false) — 읽기만 가능, 실기 이동 거부. 팔을 URDF q=0 자세에 두고 "
            "`python scripts/setup_arm.py zero` 로 영점을 확정하세요(그림: docs/figures/urdf_zero_pose.png)."]
    try:
        q = arm.connect()
    except Exception as e:
        raise HTTPException(500, f"연결 실패: {e!r}")
    with core.lock:
        core.real = arm
        core.real_info = {"bus": req.bus, "port": port, "q": np.round(q, 4).tolist()}
        core.hold_q = np.array(q, float)
        core.real_hold_q = np.array(q[:6], float)
    core.log("real", f"실기 연결: {req.bus} {port or ''}")
    for n in getattr(arm, "notes", []):
        core.log("real", n)
    return {"ok": True, "q": np.round(q, 4).tolist(), "bus": req.bus, "port": port, "notes": getattr(arm, "notes", [])}


@app.post("/api/teleop/mirror")
def teleop_mirror(on: bool = True):
    """텔레옵 미러링 켜기/끄기. 끄면 트윈은 실물과 분리(텔레옵 자체는 브리지에서 계속)."""
    core.teleop_mirror = on
    core.log("real", f"텔레옵 미러링 {'켬' if on else '끔'}")
    return {"ok": True, "mirror": on}


class PoseReq(BaseModel):
    q: list[float]


@app.post("/api/sim/pose")
def sim_pose(req: PoseReq):
    """트윈 자세를 바로 설정(표시용, 예: URDF q=0 자세 확인). 실물에는 아무 명령도 보내지 않는다."""
    if len(req.q) != 7:
        raise HTTPException(400, "q 는 관절 7개(rad)")
    if _teleop_q() is not None:
        raise HTTPException(409, "텔레옵 미러링 중 — 먼저 /api/teleop/mirror?on=false")
    with core.lock:
        if core.exec is not None:
            raise HTTPException(409, "실행 중")
        q = np.array(req.q, float)
        core.sim.reset(q)
        core.hold_q = q
        core.integ[:] = 0
    core.log("sim", f"트윈 자세 설정: {np.round(np.rad2deg(q), 1).tolist()}°")
    return {"ok": True}


@app.post("/api/sim/colors")
def sim_colors(real: bool = True):
    """트윈 카메라 렌더를 실물 색(보라 그리퍼·검은 공작물)으로. 시뮬 규칙 기반 스캔도 이 색으로 보게 된다."""
    with core.lock:
        core.real_colors = real
    return {"ok": True, "real_colors": real}


class JogReq(BaseModel):
    dq: list[float]


@app.post("/api/sim/jog")
def sim_jog(req: JogReq):
    """키보드 조종: 트윈 관절을 dq(rad)만큼 상대 이동(관절 범위로 자름). hold_q 는 실물 유지 목표이기도 해서
    실물이 연결돼 있으면 거부한다 — 트윈 전용."""
    if not 1 <= len(req.dq) <= 7:
        raise HTTPException(400, "dq 는 관절 1~7개(rad)")
    if _teleop_q() is not None:
        raise HTTPException(409, "텔레옵 미러링 중 — 실기 탭에서 미러링을 끄세요")
    with core.lock:
        if core.exec is not None:
            raise HTTPException(409, "실행 중")
        if core.real is not None and core.real.connected:
            raise HTTPException(409, "실물 연결 중에는 키보드 조종 불가(트윈 전용)")
        q = np.array(core.hold_q, float)[:7].copy()
        q[:len(req.dq)] += req.dq
        rng = np.array([core.m.joint(j).range for j in ALL_JOINTS])
        lim = rng[:, 1] > rng[:, 0]                 # 범위 없는 관절은 그대로
        q[lim] = np.clip(q[lim], rng[lim, 0], rng[lim, 1])
        core.sim.reset(q)
        core.hold_q = q
        core.integ[:] = 0
    return {"ok": True, "q": q.round(4).tolist()}


@app.post("/api/real/disconnect")
def real_disconnect():
    with core.lock:
        ex = core.exec
        if ex is not None and ex["target"] == "real":
            core.exec = None                 # 실기 실행 중 해제 → 실행 중단(시뮬만 계속 도는 상태 방지)
            core.hold_q = np.array(list(core.sim.q[:6]) + [0.0])
        if core.real:
            core.real.close()
        core.real = None
        core.real_info = {}
        core.real_hold_q = None
    return {"ok": True}


@app.post("/api/real/reset_estop")
def reset_estop():
    with core.lock:                      # 안전 리뷰 M3: 제어 루프와 경합 없이 처리
        if core.real is None:
            return {"ok": True}
        if core.exec is not None:        # 안전 리뷰 H1: 실행 중 해제하면 궤적 중간으로 튈 수 있음
            raise HTTPException(409, "실행 중에는 비상정지 해제 불가 — 정지(/api/stop) 후 해제")
        try:
            q = core.real.resync()       # 실측 자세로 명령 기준·적분기 재설정(NaN 이면 예외)
        except Exception as e:
            raise HTTPException(409, f"비상정지 해제 실패: {e}")
        core.real_hold_q = np.array(q[:6], float)    # 해제 후 '현재 자세' 유지
        core.real.estop = False          # 상태를 모두 맞춘 뒤 마지막에 해제
    return {"ok": True, "q": np.round(q, 4).tolist()}


@app.get("/api/llm/health")
def llm_health():
    """로컬 LLM(llama-server) 상태 — UI 상단 칩 표시용."""
    import httpx
    try:
        r = httpx.get(LLM_URL + "/models", timeout=2.0)
        ids = [m.get("id") for m in r.json().get("data", [])]
        return {"ok": r.status_code == 200, "model": ids[0] if ids else None, "url": LLM_URL}
    except Exception as e:
        return {"ok": False, "error": str(e)[:200], "url": LLM_URL}


def _sse_safe(item: dict, limit: int = 4000) -> dict:
    """SSE 항목을 유효한 JSON 으로 줄인다(문자열 중간 절단 금지 — 안전 리뷰 M5)."""
    def shrink(v, depth=0):
        if isinstance(v, str):
            return v if len(v) <= limit else v[:limit] + "…"
        if isinstance(v, list):
            return [shrink(x, depth + 1) for x in v[:40]] + (["…"] if len(v) > 40 else [])
        if isinstance(v, dict):
            return {k: (shrink(x, depth + 1) if depth < 4 else "…") for k, x in v.items() if k not in ("points", "bead", "tip_actual")}
        return v
    return shrink(item)


class AutoReq(BaseModel):
    goal: str | None = None
    target: str = "auto"        # auto(실기 연결 시 real) | sim | real
    loop: bool = False          # True: 자율 감시(새 공작물 감지 시 자동 임무)
    backend: str = "auto"


@app.post("/api/auto/start")
def auto_start(req: AutoReq):
    from .agent import chat
    if not hasattr(core, "auto"):
        from .autonomy import AutoRunner
        core.auto = AutoRunner(core, chat)
    return core.auto.start(req.goal, req.target, req.loop, req.backend)


@app.post("/api/auto/stop")
def auto_stop():
    return core.auto.stop() if hasattr(core, "auto") else {"ok": True, "state": "idle"}


@app.get("/api/auto/status")
def auto_status():
    return core.auto.status() if hasattr(core, "auto") else {"state": "idle", "missions": 0}


@app.post("/api/agent/chat_stream")
async def agent_chat_stream(req: ChatReq):
    """에이전트 진행 상황 스트리밍(SSE). 내장 백엔드는 툴 호출 단계를, OpenClaw 는 서버 이벤트(비전·계획·실행)를
    진행 상황으로 흘려 보낸다 → 시연 중 '생각 중…' 공백을 없앤다.
    클라이언트가 끊기면 cancel 이벤트로 내장 에이전트가 다음 도구 호출 전에 멈춘다(안전 리뷰 M6)."""
    import queue
    from fastapi.responses import StreamingResponse
    from . import agent as ag
    q: "queue.Queue" = queue.Queue()
    cancel = threading.Event()
    seen = {"t": time.time(), "keys": set()}      # events 는 maxlen 200 순환 deque → 시각+내용 기준

    def work():
        try:
            backend = req.backend
            use_oc = backend == "openclaw" or (backend == "auto" and ag._openclaw_alive())
            if use_oc:
                q.put({"type": "status", "text": "OpenClaw 에이전트에 전달 (weldbot 스킬)"})
                try:
                    res = ag.chat_openclaw(req.message, req.session)
                except Exception as e:
                    if backend == "openclaw":
                        raise
                    q.put({"type": "status", "text": f"OpenClaw 실패 → 내장 에이전트로 전환 ({e})"})
                    res = ag.chat(req.message, req.session, "builtin")
            else:
                t0 = time.time()
                hist = ag.trim_history(ag._SESSIONS.get(req.session, []))
                final, hist, stats = ag.run_agent(req.message, history=hist, on_event=q.put, cancel=cancel)
                ag._SESSIONS[req.session] = hist
                stats["wall_s"] = round(time.time() - t0, 1)
                res = {"backend": "builtin", "reply": final, "steps": [], "stats": stats}
            q.put({"type": "done", **res})
        except Exception as e:
            q.put({"type": "done", "backend": req.backend, "error": str(e), "reply": f"오류: {e}"})

    threading.Thread(target=work, daemon=True).start()

    async def gen():
        try:
            while True:
                # 서버 이벤트(비전/계획/실행/안전/오류) 중계
                for e in list(core.events):
                    key = (e["t"], e["msg"])
                    if e["t"] >= seen["t"] and key not in seen["keys"]:
                        seen["keys"].add(key)
                        if e.get("kind") in ("vision", "plan", "exec", "scene", "safety", "error", "inspect", "auto"):
                            yield "data: " + json.dumps({"type": "event", "kind": e["kind"], "text": e["msg"]}, ensure_ascii=False) + "\n\n"
                try:
                    item = await asyncio.to_thread(q.get, True, 0.5)
                except Exception:
                    yield ": keepalive\n\n"
                    continue
                yield "data: " + json.dumps(_sse_safe(item), ensure_ascii=False, default=str) + "\n\n"
                if item.get("type") == "done":
                    break
        finally:
            cancel.set()            # 클라이언트 종료/완료 → 남은 도구 호출 중단

    return StreamingResponse(gen(), media_type="text/event-stream",
                             headers={"Cache-Control": "no-cache", "X-Accel-Buffering": "no"})


@app.post("/api/agent/chat")
async def agent_chat(req: ChatReq):
    from .agent import chat
    return await asyncio.to_thread(chat, req.message, req.session, req.backend)


@app.websocket("/ws")
async def ws(sock: WebSocket):
    await sock.accept()
    bead_sent = 0
    seq = -1
    try:
        while True:
            s = core.snapshot()
            if s["bead_seq"] != seq:
                seq = s["bead_seq"]
                bead_sent = 0
                s["bead_reset"] = True
            n = len(core.bead_live)
            if n > bead_sent:
                s["bead_new"] = core.bead_live[bead_sent:n]
                bead_sent = n
            s["events"] = list(core.events)[-5:]
            await sock.send_text(json.dumps(s))
            await asyncio.sleep(0.04)
    except (WebSocketDisconnect, RuntimeError):
        pass


WEB = os.path.join(ROOT, "web")
app.mount("/static", StaticFiles(directory=WEB), name="static")

# Isaac Sim runs in its own Python 3.11 process; these routes only serve its observations.
from .isaac_view import router as isaac_router
app.include_router(isaac_router)
from .live_cameras import router as camera_router
app.include_router(camera_router)
from .real_yolo import router as real_yolo_router
app.include_router(real_yolo_router)
from .episode_collection import router as collection_router
app.include_router(collection_router)


@app.get('/collect')
def collection_page():
    from fastapi.responses import FileResponse
    return FileResponse(os.path.join(WEB, 'collection.html'))

@app.on_event("shutdown")
def close_camera_streams():
    from .episode_collection import collection
    collection.close()
    from .live_cameras import close
    close()


@app.get("/")
def index():
    return RedirectResponse(url="/isaac", status_code=307)
