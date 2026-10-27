"""손목 카메라 모델 기반 공작물 위치 추정(E65) — 렌더-비교 정합.

손목 카메라는 비스듬하고 가까워서 상단 카메라용 규칙 기반 CV(선 고르기·높이 가정)가 필릿·원형에서 틀린다(E64).
대신 이음 종류(VLM)와 CAD 를 알고 있으므로: 후보 자세(x0, y0, yaw)마다 CAD 공작물을 보정된 손목 카메라 시점으로
분할 렌더 → 관측 영상의 공작물 마스크(색 분할)와 겹침(IoU) + 관측 에지와 렌더 윤곽의 챔퍼 거리 → 최적 자세.
로봇이 가린 화소는 트윈 분할 렌더로 제외. 결과 자세 → make_workpiece → 용접선(= 트윈 동기화 값).
"""
from __future__ import annotations

import math
import os

import cv2
import mujoco
import numpy as np
from scipy.optimize import minimize

from .scene import make_workpiece
from .vision import segment_workpiece

W, H = 320, 240          # 1단계(격자 탐색) 해상도. 2단계 정밀화는 원본 해상도(E65b)


def _xml(wp, cam_pos, cam_xyaxes, fovy):
    g = []
    for b in wp.boxes:
        yaw = getattr(b, "yaw", 0.0)
        g.append(f'<geom type="box" pos="{b.center[0]} {b.center[1]} {b.center[2]}" size="{b.half[0]} {b.half[1]} {b.half[2]}" euler="0 0 {yaw}"/>')
    for c in wp.cyls:
        g.append(f'<geom type="cylinder" pos="{c.center[0]} {c.center[1]} {c.center[2]}" size="{c.radius} {c.half_h}"/>')
    # 각도 단위 = 라디안(Box.yaw 는 라디안). 지정이 없으면 MuJoCo 는 도(°)로 읽는다 — yaw0≠0(E81)에서 드러난 버그
    return f"""<mujoco><compiler angle="radian"/><visual><global offwidth="{W}" offheight="{H}"/></visual><worldbody>
      <camera name="c" pos="{' '.join(map(str, cam_pos))}" xyaxes="{' '.join(map(str, cam_xyaxes))}" fovy="{fovy}"/>
      <body name="wp" mocap="true">{''.join(g)}</body></worldbody></mujoco>"""


class WristLocator:
    def __init__(self, kind, cam_R, cam_p, fovy, center=(0.27, 0.0), fine=(640, 480), yaw0=0.0):
        """cam_R: 카메라→월드 회전(MuJoCo 규약 열 = x·y·z), cam_p: 카메라 위치, center: 지그 명목 중심(회전 기준).
        yaw0: 명목(초기) 회전각(도) — 탐색은 그 둘레 ±span(E81: 상단 카메라 전역 추정을 초기값으로)."""
        self.kind, self.center, self.yaw0 = kind, np.array(center, float), float(yaw0)
        self.wp0 = make_workpiece(kind, x0=center[0], y0=center[1], yaw_deg=self.yaw0)
        self.m = mujoco.MjModel.from_xml_string(_xml(self.wp0, cam_p, np.r_[cam_R[:, 0], cam_R[:, 1]], fovy))
        self.d = mujoco.MjData(self.m)
        self.r = mujoco.Renderer(self.m, H, W); self.r.enable_segmentation_rendering()
        self.fine = fine
        if fine:
            self.m.vis.global_.offwidth, self.m.vis.global_.offheight = max(W, fine[0]), max(H, fine[1])
        self.rf = mujoco.Renderer(self.m, fine[1], fine[0]) if fine else None
        if self.rf is not None:
            self.rf.enable_segmentation_rendering()
        self.n_render = 0
        try:                                    # 실물 영상에 맞춘 분할 문턱(scripts/wrist_seg_check.py 가 추천) — 없으면 시뮬 기본값
            from .wristcam import load_config
            sg = load_config().get("segmentation", {})
        except Exception:
            sg = {}
        self.seg_de, self.seg_v = float(sg.get("de", 14.0)), float(sg.get("v_min", 60.0))

    def render(self, dx, dy, yaw_deg, r=None):
        """지그 중심 기준 yaw 회전 + (dx, dy) 이동한 공작물의 분할(geom id, 배경 −1)."""
        a = math.radians(yaw_deg); c = self.center
        Rz = np.array([[math.cos(a), -math.sin(a)], [math.sin(a), math.cos(a)]])
        t = c + np.array([dx, dy]) - Rz @ c                       # 원점 바디를 c 기준 회전시키는 이동
        self.d.mocap_pos[0] = [t[0], t[1], 0.0]
        self.d.mocap_quat[0] = [math.cos(a / 2), 0, 0, math.sin(a / 2)]
        mujoco.mj_forward(self.m, self.d)
        r = r or self.r
        r.update_scene(self.d, camera="c")
        self.n_render += 1
        return r.render()[:, :, 0].astype(np.int32)

    def score(self, x, obs_mask, valid, obs_dt, r=None, w_ch=0.03):
        seg = self.render(*x, r=r)
        mk = (seg >= 0) & valid
        inter = (mk & obs_mask).sum(); union = ((mk | obs_mask) & valid).sum()
        iou = inter / max(union, 1)
        # 렌더 윤곽(판 사이 경계 포함) → 관측 에지까지 거리(잘라서 8 px)
        edge = np.zeros_like(seg, np.uint8)
        edge[:, 1:] |= (seg[:, 1:] != seg[:, :-1]).astype(np.uint8)
        edge[1:, :] |= (seg[1:, :] != seg[:-1, :]).astype(np.uint8)
        e = (edge > 0) & valid
        ch = float(np.minimum(obs_dt[e], 8.0).mean()) if e.any() else 8.0
        return iou - w_ch * ch

    def segment(self, img, valid, r=None):
        """공작물 마스크: 테이블 기준색을 '명목 공작물 둘레 고리'에서 잰다(E64c). 손목 시점은 화면 가장자리에
        테이블 밖(어두운 배경)이 들어와 '테두리 = 테이블' 가정(segment_workpiece)이 깨진다 → 테이블 전체가 공작물로 잡힘."""
        h, w = img.shape[:2]
        nom = self.render(0.0, 0.0, 0.0, r=r) >= 0
        k1 = max(3, int(0.08 * w)) | 1; k2 = max(5, int(0.20 * w)) | 1
        near = cv2.dilate(nom.astype(np.uint8), np.ones((k1, k1), np.uint8)) > 0
        far = cv2.dilate(nom.astype(np.uint8), np.ones((k2, k2), np.uint8)) > 0
        lab = cv2.cvtColor(img, cv2.COLOR_RGB2LAB).astype(np.float32)
        hsv_v = cv2.cvtColor(img, cv2.COLOR_RGB2HSV)[:, :, 2]
        ring_all = far & ~near & valid
        ring = ring_all & (hsv_v > 40)
        # 어두운 받침(검은 PAC 타공판 등, E81): 고리 대부분이 어두우면 '밝은 테이블' 가정(v>40 기준색, v_min)이 무너져
        # 공작물을 못 잡는다 → 고리 전체로 기준색, 밝기 차를 더 크게 반영하고 v_min 은 쓰지 않음. 밝은 배경이면 예전 그대로.
        dark = ring_all.sum() >= 50 and float(np.median(hsv_v[ring_all])) < 60
        if dark:
            ref = np.median(lab[ring_all], axis=0)
            dE = np.linalg.norm(lab[:, :, 1:] - ref[1:], axis=2) + 0.6 * np.abs(lab[:, :, 0] - ref[0])
            m = (dE > self.seg_de).astype(np.uint8)
            m = cv2.morphologyEx(m, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
            return (m > 0) & far
        if ring.sum() < 50:
            return segment_workpiece(img) > 0
        ref = np.median(lab[ring], axis=0)
        dE = np.linalg.norm(lab[:, :, 1:] - ref[1:], axis=2) + 0.25 * np.abs(lab[:, :, 0] - ref[0])
        m = ((dE > self.seg_de) & (hsv_v > self.seg_v)).astype(np.uint8)
        m = cv2.morphologyEx(m, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
        return (m > 0) & far                         # 지그 주변으로 한정(테이블 밖·멀리 있는 물체 제외)

    def _prep(self, img_rgb, robot_mask, w, h, r=None):
        img = cv2.resize(img_rgb, (w, h), interpolation=cv2.INTER_AREA)
        valid = np.ones((h, w), bool)
        if robot_mask is not None:
            rm = cv2.resize(robot_mask.astype(np.uint8), (w, h), interpolation=cv2.INTER_NEAREST) > 0
            k = max(3, int(5 * w / W)) | 1
            valid = ~cv2.dilate(rm.astype(np.uint8), np.ones((k, k), np.uint8)).astype(bool)
        obs = self.segment(img, valid, r=r) & valid
        gray = cv2.GaussianBlur(cv2.cvtColor(img, cv2.COLOR_RGB2GRAY), (3, 3), 0)
        ed = (cv2.Canny(gray, 20, 60) > 0) & valid
        return obs, valid, cv2.distanceTransform((~ed).astype(np.uint8), cv2.DIST_L2, 3)

    def locate(self, img_rgb, robot_mask=None, span=(0.03, 0.04, 20.0)):
        """→ dict(x0, y0, yaw_deg, score, seam_points). 1단계 저해상도 격자+NM, 2단계 원본 해상도 에지 위주 NM."""
        from .camcal import detect_corners, mask_markers
        corners = detect_corners(img_rgb)               # 테이블 ArUco(흑백)가 공작물 마스크에 섞이지 않게 먼저 지움
        if corners:
            img_rgb, _ = mask_markers(img_rgb, corners)
        img = cv2.resize(img_rgb, (W, H), interpolation=cv2.INTER_AREA)
        obs, valid, obs_dt = self._prep(img_rgb, robot_mask, W, H)
        sx, sy, syaw = span
        grid = []
        for dx in np.linspace(-sx, sx, 11):
            for dy in np.linspace(-sy, sy, 11):
                for yw in (np.linspace(-syaw, syaw, 9) if self.kind != "circle" else [0.0]):
                    grid.append((self.score((dx, dy, yw), obs, valid, obs_dt), np.array([dx, dy, yw])))
        grid.sort(key=lambda t: -t[0])
        lim = np.array([sx * 1.3, sy * 1.3, syaw * 1.3])

        def f(x):                                   # 탐색 범위를 크게 벗어나면 벌점(NM 이 엉뚱한 국소해로 흘러감, E64b 필릿 22°)
            z = np.r_[x, 0.0] if self.kind == "circle" else np.asarray(x)
            pen = float(np.sum(np.maximum(0, np.abs(z) - lim) / lim)) * 2.0
            return -self.score(z, obs, valid, obs_dt) + pen
        step = np.array([0.004, 0.004, 2.0]) if self.kind != "circle" else np.array([0.004, 0.004])
        res = None
        for _, g0 in grid[:3]:                      # 상위 3 후보에서 각각 정밀화
            x0 = g0 if self.kind != "circle" else g0[:2]
            r_ = minimize(f, x0, method="Nelder-Mead", options={"initial_simplex": np.vstack([x0, x0 + np.diag(step)]),
                                                               "xatol": 2e-4, "fatol": 1e-4, "maxiter": 120})
            z = np.r_[r_.x, 0.0] if self.kind == "circle" else r_.x
            if np.any(np.abs(z) > lim):             # 범위를 벗어난 해는 버림(E64b 필릿 60 mm)
                continue
            if res is None or r_.fun < res.fun:
                res = r_
        if res is None:                             # 모두 벗어나면 격자 최선
            from types import SimpleNamespace
            g0 = grid[0][1]
            res = SimpleNamespace(x=g0 if self.kind != "circle" else g0[:2], fun=-grid[0][0])
        x = res.x if self.kind != "circle" else np.r_[res.x, 0.0]
        score = float(-res.fun)
        if self.rf is not None:
            # 2단계: 원본 해상도, 에지(챔퍼) 가중을 높여 경계 정밀화 — 마스크 경계는 음영으로 흐려 깊이 방향 편향(E65b)
            fw, fh = self.fine
            obs2, valid2, dt2 = self._prep(img_rgb, robot_mask, fw, fh, r=self.rf)
            if self.kind != "circle":
                f2 = lambda z: -self.score(z, obs2, valid2, dt2, r=self.rf, w_ch=0.08)
                z0, st = x, np.array([0.0015, 0.0015, 0.6])
            else:
                f2 = lambda z: -self.score((z[0], z[1], 0.0), obs2, valid2, dt2, r=self.rf, w_ch=0.08)
                z0, st = x[:2], np.array([0.0015, 0.0015])
            # 여러 출발점(카메라 깊이 방향 ±2 mm): 맞대기처럼 대칭 경계가 있으면 국소해에 빠짐(E66 맞대기 1.8 mm)
            best2 = None
            for off in (0.0, -0.002, 0.002):
                zs = z0.copy(); zs[0] += off
                r2 = minimize(f2, zs, method="Nelder-Mead", options={"initial_simplex": np.vstack([zs, zs + np.diag(st)]),
                                                                      "xatol": 1e-4, "fatol": 1e-5, "maxiter": 60})
                if best2 is None or r2.fun < best2.fun:
                    best2 = r2
            x2 = best2.x if self.kind != "circle" else np.r_[best2.x, 0.0]
            # 정밀화는 1단계 해 근처에서만(±6 mm, ±4°) — 벗어나면 에지 국소해로 흐른 것 → 1단계 해 유지(리뷰 M)
            if np.all(np.abs(x2 - x) <= np.array([0.006, 0.006, 4.0])) and np.all(np.abs(x2) <= lim):
                x = x2
            score = float(self.score(x, obs, valid, obs_dt))   # 보고 점수 = 최종 해의 1단계 척도 점수(합격선·종류 판별과 같은 척도)
        dbg = os.environ.get("WL_DEBUG")
        if dbg:
            seg = self.render(*x)
            vis = np.zeros((H, W, 3), np.uint8)
            vis[..., 0] = obs * 255; vis[..., 1] = (seg >= 0) * 255; vis[..., 2] = (~valid) * 120
            cv2.imwrite(f"{dbg}_{self.kind}_{self.n_render}.png", np.hstack([cv2.cvtColor(img, cv2.COLOR_RGB2BGR), vis]))
        wp = make_workpiece(self.kind, x0=self.center[0] + x[0], y0=self.center[1] + x[1], yaw_deg=self.yaw0 + float(x[2]))
        return {"x0": float(self.center[0] + x[0]), "y0": float(self.center[1] + x[1]), "yaw_deg": self.yaw0 + float(x[2]),
                "score": score, "renders": self.n_render, "seam": wp.seams[0]}

    def close(self):
        self.r.close()
        if self.rf is not None:
            self.rf.close()
