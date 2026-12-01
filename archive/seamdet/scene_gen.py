"""무작위 용접 장면 생성 + 보이는 용접선 자동 라벨 (MuJoCo, 헤드리스).

검은 블록·검은 바닥처럼 색 대비가 없는 실제 조건에서도 쓰려고, 모양·바닥·재질·조명·카메라를 넓게 무작위화한다.

용접선 정의(클래스):
  0 fillet : 높이 ≥ 8 mm 인 수직면이 아래 면과 만나는 오목 모서리
             (물체-바닥 접촉 둘레, T 이음 웹-플랜지, 바닥에 세운 판)
  1 butt   : 맞댄 두 부재가 표면에서 만나는 선(평판 맞대기, H형강 맞대기)
얇은 판(< 8 mm)이 바닥에 닿은 모서리·H형강이 바닥에 놓인 모서리는 용접선이 아니므로 라벨하지 않는다
(모델이 '모든 모서리'가 아니라 '용접 대상 모서리'를 배우게).

보이는지: 용접선 위 점을 빈 공간 쪽으로 1.5 mm 띄워 카메라에서 광선을 쏴(mj_ray) 앞에 가리는 물체가 없을 때만 라벨.
"""
from __future__ import annotations

import math
import os

import cv2
import numpy as np

FLOORS = ["perforated", "plain_steel", "black_matte", "wood", "concrete", "checker", "noise", "diamond"]
SHAPES = ["box", "tri_prism", "tri_lying", "cylinder", "hex_prism", "l_angle", "plate_on_floor", "t_joint",
          "h_butt", "plate_butt"]
HOLDOUT_SHAPES = {"hex_prism"}          # 학습에 안 쓰는 모양·바닥 → 일반화 시험
HOLDOUT_FLOORS = {"diamond"}
CLASSES = ["fillet", "butt"]
MIN_FILLET_H = 0.008
W, H = 640, 480
BAND_PX = 8                              # 라벨 띠 두께(px) — YOLO-seg 마스크(1/4 해상도)에서 2 px 이상 남게


# ---------------------------------------------------------------- 텍스처
def _dark_or_any(rng, p_dark=0.7):
    if rng.random() < p_dark:
        g = rng.uniform(0.02, 0.22)
        return np.clip(g + rng.normal(0, 0.015, 3), 0, 1)
    base = rng.uniform(0.2, 0.85)
    return np.clip(base + rng.normal(0, 0.08, 3), 0, 1)


def floor_texture(kind, rng, base_rgb, size=512):
    """바닥 무늬(텍스처 한 장이 tile_m 크기) → (RGB uint8, tile_m)."""
    b = (np.asarray(base_rgb) * 255).astype(np.float32)
    img = np.ones((size, size, 3), np.float32) * b
    tile = 0.2
    if kind == "perforated":
        tile = rng.uniform(0.12, 0.3)
        pitch_px = size * rng.uniform(0.010, 0.020) / tile                    # 구멍 간격 10~20 mm, 지름 4~12 mm(실 지그 판)
        n = max(4, int(size / pitch_px))
        r = max(2, int(pitch_px * rng.uniform(0.2, 0.3)))
        hole = np.clip(b * rng.uniform(0.0, 0.5), 0, 255)
        stagger = rng.random() < 0.5
        for i in range(n):
            for j in range(n):
                cx = (j + (0.5 if stagger and i % 2 else 0) + 0.5) * size / n
                cy = (i + 0.5) * size / n
                cv2.circle(img, (int(cx), int(cy)), r, hole.tolist(), -1, cv2.LINE_AA)
    elif kind == "plain_steel":
        streak = cv2.GaussianBlur(rng.normal(0, 1, (size, 1)).astype(np.float32), (1, 31), 0)
        img += np.repeat(streak, size, 1)[..., None] * rng.uniform(4, 14)
        img += rng.normal(0, 3, img.shape)
    elif kind == "black_matte":
        img += cv2.GaussianBlur(rng.normal(0, 1, (size, size)).astype(np.float32), (0, 0), 6)[..., None] * 6
    elif kind == "wood":
        y = np.linspace(0, rng.uniform(15, 40), size)[:, None]
        rings = np.sin(y + 2 * cv2.GaussianBlur(rng.normal(0, 1, (size, size)).astype(np.float32), (0, 0), 20) * 8)
        img = img * (0.8 + 0.2 * rings[..., None]) + rng.normal(0, 4, img.shape)
        tile = rng.uniform(0.3, 0.6)
    elif kind == "concrete":
        n1 = cv2.GaussianBlur(rng.normal(0, 1, (size, size)).astype(np.float32), (0, 0), 3)
        n2 = cv2.GaussianBlur(rng.normal(0, 1, (size, size)).astype(np.float32), (0, 0), 25)
        img += (n1 * 12 + n2 * 25)[..., None]
        spots = rng.random((size, size)) < 0.004
        img[spots] *= 0.4
        tile = rng.uniform(0.2, 0.5)
    elif kind == "checker":
        k = int(rng.integers(4, 12))
        cell = size // k
        alt = np.clip(b + rng.uniform(-60, 60), 0, 255)
        for i in range(k):
            for j in range(k):
                if (i + j) % 2:
                    img[i * cell:(i + 1) * cell, j * cell:(j + 1) * cell] = alt
    elif kind == "noise":
        s = rng.uniform(1, 12)
        img += cv2.GaussianBlur(rng.normal(0, 1, (size, size, 3)).astype(np.float32), (0, 0), s) * rng.uniform(20, 60)
    elif kind == "diamond":                                                   # 줄무늬 강판(체커 플레이트) — 학습 제외
        tile = rng.uniform(0.1, 0.2)
        k = int(rng.integers(8, 16))
        for i in range(k):
            for j in range(k):
                cx, cy = (j + 0.5) * size / k, (i + 0.5) * size / k
                ang = 45 if (i + j) % 2 else -45
                cv2.ellipse(img, (int(cx), int(cy)), (int(size / k * 0.38), int(size / k * 0.09)), ang, 0, 360,
                            np.clip(b + 45, 0, 255).tolist(), -1, cv2.LINE_AA)
    return np.clip(img, 0, 255).astype(np.uint8), tile


# ---------------------------------------------------------------- 기하
def _rot2(yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s], [s, c]])


def _loop_seam(fp2d, z, cls=0):
    """닫힌 둘레(볼록 다각형, 반시계) → 용접선 점 + 빈 공간 방향(바깥 수평 법선 + 위)."""
    pts, offs = [], []
    n = len(fp2d)
    for i in range(n):
        a, b = fp2d[i], fp2d[(i + 1) % n]
        e = b - a
        L = np.linalg.norm(e)
        nrm = np.array([e[1], -e[0]]) / max(L, 1e-9)                            # 반시계 다각형의 바깥 법선
        k = max(2, int(L / 0.001))
        for t in np.linspace(0, 1, k, endpoint=False):
            p = a + t * e
            pts.append([p[0], p[1], z])
            offs.append([nrm[0], nrm[1], 1.0])
    return {"cls": cls, "pts": np.array(pts), "off": _unit(np.array(offs)), "closed": True}


def _line_seam(p0, p1, off, cls):
    p0, p1 = np.asarray(p0, float), np.asarray(p1, float)
    k = max(2, int(np.linalg.norm(p1 - p0) / 0.001))
    pts = p0 + np.linspace(0, 1, k)[:, None] * (p1 - p0)
    return {"cls": cls, "pts": pts, "off": _unit(np.repeat(np.asarray(off, float)[None], k, 0)), "closed": False}


def _unit(v):
    return v / np.linalg.norm(v, axis=-1, keepdims=True)


def _ccw(poly):
    poly = np.asarray(poly, float)
    area = 0.5 * np.sum(poly[:, 0] * np.roll(poly[:, 1], -1) - np.roll(poly[:, 0], -1) * poly[:, 1])
    return poly if area > 0 else poly[::-1]


class Builder:
    """MJCF 조각을 모으고 용접선을 기록."""

    def __init__(self, rng):
        self.rng = rng
        self.geoms, self.assets, self.seams = [], [], []
        self.n = 0

    def material(self, rgb, metal=None):
        rng = self.rng
        name = f"m{self.n}"; self.n += 1
        metal = rng.random() < 0.5 if metal is None else metal
        spec = rng.uniform(0.3, 0.9) if metal else rng.uniform(0.0, 0.3)
        shin = rng.uniform(0.3, 1.0) if metal else rng.uniform(0.0, 0.3)
        refl = rng.uniform(0.0, 0.12) if metal else 0.0
        self.assets.append(f'<material name="{name}" rgba="{rgb[0]:.3f} {rgb[1]:.3f} {rgb[2]:.3f} 1" '
                           f'specular="{spec:.2f}" shininess="{shin:.2f}" reflectance="{refl:.3f}"/>')
        return name

    def box(self, center, half, yaw, mat):
        q = [math.cos(yaw / 2), 0, 0, math.sin(yaw / 2)]
        self.geoms.append(f'<geom type="box" pos="{center[0]:.5f} {center[1]:.5f} {center[2]:.5f}" '
                          f'size="{half[0]:.5f} {half[1]:.5f} {half[2]:.5f}" quat="{q[0]:.6f} 0 0 {q[3]:.6f}" material="{mat}"/>')

    def prism(self, fp2d, z0, z1, mat):
        name = f"mesh{self.n}"; self.n += 1
        v = [f"{p[0]:.5f} {p[1]:.5f} {z:.5f}" for z in (z0, z1) for p in fp2d]
        self.assets.append(f'<mesh name="{name}" vertex="{" ".join(v)}"/>')
        self.geoms.append(f'<geom type="mesh" mesh="{name}" material="{mat}"/>')

    def cylinder(self, c2, r, h, mat):
        self.geoms.append(f'<geom type="cylinder" pos="{c2[0]:.5f} {c2[1]:.5f} {h / 2:.5f}" size="{r:.5f} {h / 2:.5f}" material="{mat}"/>')


def add_shape(B: Builder, shape, c2, yaw, mat, rng):
    """바닥(z=0) 위 c2 에 모양을 놓고 용접선 기록. → 외접 반경(m)."""
    R = _rot2(yaw)
    tf = lambda pts: (np.asarray(pts, float) @ R.T) + c2
    if shape == "box":
        sx, sy, sz = rng.uniform(0.03, 0.12) / 2, rng.uniform(0.02, 0.10) / 2, rng.uniform(0.012, 0.08)
        B.box([c2[0], c2[1], sz / 2], [sx, sy, sz / 2], yaw, mat)
        B.seams.append(_loop_seam(tf([[-sx, -sy], [sx, -sy], [sx, sy], [-sx, sy]]), 0.0))
        return math.hypot(sx, sy)
    if shape in ("tri_prism", "hex_prism"):
        k = 3 if shape == "tri_prism" else 6
        r = rng.uniform(0.02, 0.055)
        ang = np.sort(rng.uniform(0, 2 * math.pi, k)) if shape == "tri_prism" and rng.random() < 0.5 else \
            np.linspace(0, 2 * math.pi, k, endpoint=False)
        fp = _ccw(tf(np.c_[r * np.cos(ang), r * np.sin(ang)]))
        h = rng.uniform(0.015, 0.08)
        B.prism(fp, 0.0, h, mat)
        B.seams.append(_loop_seam(fp, 0.0))
        return r
    if shape == "tri_lying":                                                  # 삼각기둥을 옆면으로 눕힘
        L, b, hh = rng.uniform(0.05, 0.12) / 2, rng.uniform(0.03, 0.07) / 2, rng.uniform(0.02, 0.05)
        name = f"mesh{B.n}"; B.n += 1
        apex = rng.uniform(-b * 0.6, b * 0.6)
        loc = [(x, y, z) for x in (-L, L) for (y, z) in ((-b, 0.0), (b, 0.0), (apex, hh))]
        world = [(*(np.array([x, y]) @ R.T + c2), z) for x, y, z in loc]
        B.assets.append(f'<mesh name="{name}" vertex="{" ".join(f"{p[0]:.5f} {p[1]:.5f} {p[2]:.5f}" for p in world)}"/>')
        B.geoms.append(f'<geom type="mesh" mesh="{name}" material="{mat}"/>')
        # 바닥에 닿은 사각 둘레 중 경사면 아래 긴 두 변만 '높이 있는 면'(경사면 끝은 두께 0 → 얇음): 두 긴 변
        for y in (-b, b):
            nrm = np.array([0, 1 if y > 0 else -1]) @ R.T
            B.seams.append(_line_seam([*tf([[-L, y]])[0], 0], [*tf([[L, y]])[0], 0], [nrm[0], nrm[1], 0.3], 0))
        return math.hypot(L, b)
    if shape == "cylinder":
        r, h = rng.uniform(0.012, 0.05), rng.uniform(0.015, 0.08)
        B.cylinder(c2, r, h, mat)
        a = np.linspace(0, 2 * math.pi, 96, endpoint=False)
        B.seams.append(_loop_seam(c2 + np.c_[r * np.cos(a), r * np.sin(a)], 0.0))
        return r
    if shape == "l_angle":                                                    # ㄱ형강: 아래 플랜지는 얇고, 세운 다리 바깥면만 바닥까지 높음
        L, a, b, t = rng.uniform(0.06, 0.14) / 2, rng.uniform(0.03, 0.06), rng.uniform(0.025, 0.06), rng.uniform(0.004, 0.008)
        B.box([*tf([[0, a / 2]])[0], t / 2], [L, a / 2, t / 2], yaw, mat)
        B.box([*tf([[0, t / 2]])[0], b / 2], [L, t / 2, b / 2], yaw, mat)
        nrm = np.array([0, -1.0]) @ R.T
        B.seams.append(_line_seam([*tf([[-L, 0]])[0], 0], [*tf([[L, 0]])[0], 0], [nrm[0], nrm[1], 1], 0))
        return math.hypot(L, a)
    if shape == "plate_on_floor":                                             # 바닥에 세운 판(T 이음의 웹만) → 양쪽 필릿
        L, t, h = rng.uniform(0.05, 0.14) / 2, rng.uniform(0.004, 0.012) / 2, rng.uniform(0.025, 0.07)
        B.box([c2[0], c2[1], h / 2], [L, t, h / 2], yaw, mat)
        for s in (-1, 1):
            nrm = np.array([0, s]) @ R.T
            B.seams.append(_line_seam([*tf([[-L, s * t]])[0], 0], [*tf([[L, s * t]])[0], 0], [nrm[0], nrm[1], 1], 0))
        return L
    if shape == "t_joint":                                                    # 받침판(얇음) + 웹 → 웹 양쪽 필릿(받침판-바닥은 라벨 안 함)
        Wb, Db, tb = rng.uniform(0.07, 0.15) / 2, rng.uniform(0.05, 0.12) / 2, rng.uniform(0.004, 0.01)
        L = Wb * rng.uniform(0.6, 1.0); tw = rng.uniform(0.004, 0.01) / 2; hw = rng.uniform(0.025, 0.07)
        off = rng.uniform(-0.4, 0.4) * (Db - tw)
        B.box([c2[0], c2[1], tb / 2], [Wb, Db, tb / 2], yaw, mat)
        B.box([*tf([[0, off]])[0], tb + hw / 2], [L, tw, hw / 2], yaw, B.material(_dark_or_any(rng)) if rng.random() < 0.3 else mat)
        for s in (-1, 1):
            nrm = np.array([0, s]) @ R.T
            B.seams.append(_line_seam([*tf([[-L, off + s * tw]])[0], tb], [*tf([[L, off + s * tw]])[0], tb], [nrm[0], nrm[1], 1], 0))
        return math.hypot(Wb, Db)
    if shape == "h_butt":                                                     # H형강 두 개를 맞댐 → 맞대기 선들(바닥 접촉은 라벨 안 함)
        bf, d = rng.uniform(0.04, 0.08) / 2, rng.uniform(0.04, 0.08)
        tf_, tw = rng.uniform(0.004, 0.008), rng.uniform(0.003, 0.006) / 2
        Lb, gap = rng.uniform(0.05, 0.1), rng.uniform(0.0005, 0.003)
        for sgn in (-1, 1):
            xc = sgn * (gap / 2 + Lb / 2)
            m2 = B.material(_dark_or_any(rng)) if rng.random() < 0.3 else mat
            for zc, hz, hy in ((tf_ / 2, tf_ / 2, bf), (d - tf_ / 2, tf_ / 2, bf), (d / 2, d / 2 - tf_, tw)):
                B.box([*tf([[xc, 0]])[0], zc], [Lb / 2, hy, hz], yaw, m2)
        g = lambda y, z: [*tf([[0, y]])[0], z]
        ny = lambda s: [*(np.array([0, s]) @ R.T), 0]
        B.seams += [_line_seam(g(-bf, d), g(bf, d), [0, 0, 1], 1),                               # 위 플랜지 윗면
                    _line_seam(g(-bf, d - tf_), g(-bf, d), ny(-1), 1), _line_seam(g(bf, d - tf_), g(bf, d), ny(1), 1),
                    _line_seam(g(-tw, tf_), g(-tw, d - tf_), ny(-1), 1), _line_seam(g(tw, tf_), g(tw, d - tf_), ny(1), 1),
                    _line_seam(g(-bf, tf_), g(-tw, tf_), [0, 0, 1], 1), _line_seam(g(tw, tf_), g(bf, tf_), [0, 0, 1], 1),
                    _line_seam(g(-bf, 0), g(-bf, tf_), ny(-1), 1), _line_seam(g(bf, 0), g(bf, tf_), ny(1), 1)]
        return math.hypot(Lb + gap, bf)
    if shape == "plate_butt":
        Lp, Dp, t, gap = rng.uniform(0.04, 0.09), rng.uniform(0.05, 0.12) / 2, rng.uniform(0.004, 0.012), rng.uniform(0.0005, 0.003)
        for sgn in (-1, 1):
            m2 = B.material(_dark_or_any(rng)) if rng.random() < 0.3 else mat
            B.box([*tf([[sgn * (gap / 2 + Lp / 2), 0]])[0], t / 2], [Lp / 2, Dp, t / 2], yaw, m2)
        B.seams.append(_line_seam([*tf([[0, -Dp]])[0], t], [*tf([[0, Dp]])[0], t], [0, 0, 1], 1))
        return math.hypot(Lp, Dp)
    raise ValueError(shape)


def add_distractor(B: Builder, c2, rng):
    """라벨 없는 방해물: 얇은 판(< 8 mm, 용접선 아님)·볼트·공구 막대."""
    yaw = rng.uniform(0, math.pi)
    kind = rng.integers(3)
    mat = B.material(_dark_or_any(rng, 0.5))
    if kind == 0:
        B.box([c2[0], c2[1], 0.002], [rng.uniform(0.01, 0.05), rng.uniform(0.01, 0.04), rng.uniform(0.001, 0.0035)], yaw, mat)
    elif kind == 1:
        B.cylinder(c2, rng.uniform(0.003, 0.008), rng.uniform(0.003, 0.007), mat)
    else:
        r = rng.uniform(0.002, 0.005)
        q = [math.cos(yaw / 2), 0, 0, math.sin(yaw / 2)]
        B.geoms.append(f'<geom type="capsule" fromto="{c2[0] - 0.04 * math.cos(yaw):.4f} {c2[1] - 0.04 * math.sin(yaw):.4f} {r:.4f} '
                       f'{c2[0] + 0.04 * math.cos(yaw):.4f} {c2[1] + 0.04 * math.sin(yaw):.4f} {r:.4f}" size="{r:.4f}" material="{mat}"/>')
    return 0.045


# ---------------------------------------------------------------- 손목 카메라 장치(실물 배치: 보라색 그리퍼 + 토치)
RIG_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "assets", "wrist_rig")
_RIG = None


def load_rig():
    """export_wrist_rig.py 결과(카메라 좌표계 그리퍼 메쉬·토치·토치 끝) + 바닥 관통 검사용 꼭짓점 표본."""
    global _RIG
    if _RIG is None:
        import json
        rig = json.load(open(os.path.join(RIG_DIR, "rig.json")))
        pts = []
        for name in rig["meshes"]:
            raw = open(os.path.join(RIG_DIR, name), "rb").read()
            n = int.from_bytes(raw[80:84], "little")
            rec = np.frombuffer(raw[84:84 + 50 * n], dtype=[("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")])
            pts.append(rec["v"].reshape(-1, 3)[::25])
        rig["sample"] = np.concatenate(pts).astype(float)
        rig["tip"], rig["axis"] = np.array(rig["tip"]), np.array(rig["axis"])
        _RIG = rig
    return _RIG


def _align(a, b):
    """a → b 로 돌리는 회전행렬(단위 벡터)."""
    v, c = np.cross(a, b), float(a @ b)
    if np.linalg.norm(v) < 1e-9:
        return np.eye(3) if c > 0 else -np.eye(3)
    K = np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])
    return np.eye(3) + K + K @ K * (1 / (1 + c))


def _axis_rot(ax, th):
    ax = _unit(ax)
    K = np.array([[0, -ax[2], ax[1]], [ax[2], 0, -ax[0]], [-ax[1], ax[0], 0]])
    return np.eye(3) + math.sin(th) * K + (1 - math.cos(th)) * K @ K


def wrist_pose(seam, rng, tries=30):
    """용접선 위 한 점에 토치 끝을 standoff 만큼 띄워(용접 중 8~40 mm / 스캔 40~200 mm) 토치 축을 빈 공간 쪽에서
    겨누고, 실물 장착 관계로 카메라 자세를 역산 → (pos, R 카메라→월드) 또는 None(바닥 관통)."""
    rig = load_rig()
    for _ in range(tries):
        i = int(rng.integers(len(seam["pts"])))
        S, o = seam["pts"][i], seam["off"][i]
        o = _unit(o + rng.normal(0, 0.35, 3))
        if o[2] < 0.15:
            continue
        s = rng.uniform(0.008, 0.04) if rng.random() < 0.5 else rng.uniform(0.04, 0.2)
        T, A = S + s * o, -o
        Rw = _axis_rot(A, rng.uniform(-math.pi, math.pi)) @ _align(rig["axis"], A)
        pos = T - Rw @ rig["tip"]
        if pos[2] < 0.03 or (pos + rig["sample"] @ Rw.T)[:, 2].min() < 0.001:
            continue
        return pos, Rw
    return None


def add_rig(B: Builder, pos, Rw, rng):
    """그리퍼(보라색 — 실물) + 토치를 카메라에 붙여 놓는다(장착 오차 ±2°·±2 mm)."""
    rig = load_rig()
    Rw = Rw @ _axis_rot(rng.normal(0, 1, 3), math.radians(rng.normal(0, 2)))
    pos = pos + rng.normal(0, 0.002, 3)
    hue = np.array([0.45, 0.2, 0.65]) * rng.uniform(0.6, 1.3) + rng.normal(0, 0.05, 3)
    purple = B.material(np.clip(hue, 0, 1), metal=False)
    tcol = [np.array([0.15, 0.2, 0.35]), np.array([0.05, 0.05, 0.05]), np.array([0.6, 0.6, 0.62])][int(rng.integers(3))]
    torch = B.material(np.clip(tcol + rng.normal(0, 0.03, 3), 0, 1), metal=True)
    nozzle = B.material(np.clip(np.array([0.8, 0.55, 0.2]) + rng.normal(0, 0.08, 3), 0, 1), metal=True)
    parts = []
    for k, name in enumerate(rig["meshes"]):
        mname = f"rig{k}"
        B.assets.append(f'<mesh name="{mname}" file="{os.path.join(RIG_DIR, name)}"/>')
        parts.append(f'<geom type="mesh" mesh="{mname}" material="{purple}"/>')
    for nm, mat in (("torch_body", torch), ("torch_nozzle", nozzle)):
        g = rig["torch"][nm]
        R = np.array(g["mat"])
        typ = {3: "capsule", 5: "cylinder"}[g["type"]]
        parts.append(f'<geom type="{typ}" size="{g["size"][0]:.5f} {g["size"][1]:.5f}" pos="{g["pos"][0]:.5f} {g["pos"][1]:.5f} {g["pos"][2]:.5f}" '
                     f'xyaxes="{R[0, 0]:.5f} {R[1, 0]:.5f} {R[2, 0]:.5f} {R[0, 1]:.5f} {R[1, 1]:.5f} {R[2, 1]:.5f}" material="{mat}"/>')
    B.geoms.append(f'<body pos="{pos[0]:.5f} {pos[1]:.5f} {pos[2]:.5f}" xyaxes="{Rw[0, 0]:.5f} {Rw[1, 0]:.5f} {Rw[2, 0]:.5f} '
                   f'{Rw[0, 1]:.5f} {Rw[1, 1]:.5f} {Rw[2, 1]:.5f}">{"".join(parts)}</body>')


# ---------------------------------------------------------------- 카메라
def look_at(pos, target, roll=0.0):
    f = _unit(np.asarray(target, float) - pos)
    upw = np.array([0, 0, 1.0]) if abs(f[2]) < 0.97 else np.array([1.0, 0, 0])
    x = _unit(np.cross(f, upw))
    y = np.cross(x, f)
    c, s = math.cos(roll), math.sin(roll)
    x, y = c * x + s * y, -s * x + c * y
    return x, y                                                                # MuJoCo xyaxes(오른쪽, 위), 시선 = -z


def project(P, pos, x, y, fovy_deg):
    z = np.cross(x, y)
    pc = (np.asarray(P) - pos) @ np.c_[x, y, z]
    f = 0.5 * H / math.tan(math.radians(fovy_deg) / 2)
    depth = -pc[:, 2]
    uv = np.c_[W / 2 + f * pc[:, 0] / np.maximum(depth, 1e-6), H / 2 - f * pc[:, 1] / np.maximum(depth, 1e-6)]
    return uv, depth


# ---------------------------------------------------------------- 장면
def make_scene(rng, tex_dir, split="train", view_mix=None):
    """→ (MJCF 문자열, 메타). split: train/val/test 는 제외 모양·바닥을 쓰지 않고, test_holdout 은 둘 중 하나 이상을 쓴다.
    view_mix: 시점 비율 {"free"|"top"|"wrist": 가중치} — 기본은 v1 과 같은 임의 시점만."""
    view_mix = view_mix or {"free": 1.0}
    shapes = [s for s in SHAPES if s not in HOLDOUT_SHAPES]
    floors = [f for f in FLOORS if f not in HOLDOUT_FLOORS]
    if split == "test_holdout":
        which = rng.integers(3)                                                # 모양만 / 바닥만 / 둘 다
        shape_pool = sorted(HOLDOUT_SHAPES) if which in (0, 2) else shapes
        floor_pool = sorted(HOLDOUT_FLOORS) if which in (1, 2) else floors
    else:
        shape_pool, floor_pool = shapes, floors
    floor_kind = str(rng.choice(floor_pool))
    floor_rgb = _dark_or_any(rng, 0.75)
    tex, tile = floor_texture(floor_kind, rng, floor_rgb)
    # 장면마다 다른 파일 이름: MuJoCo 는 파일 텍스처를 이름으로 캐시해서 같은 이름이면 첫 텍스처를 계속 씀
    tex_path = os.path.join(tex_dir, f"floor_{os.getpid()}_{int(rng.integers(1 << 62))}.png")
    cv2.imwrite(tex_path, tex[:, :, ::-1])

    B = Builder(rng)
    same = rng.random() < 0.4                                                  # 물체 = 바닥 색(검정-검정 같은 최악 조건)
    obj_rgb = np.clip(floor_rgb + rng.normal(0, 0.02, 3), 0, 1) if same else _dark_or_any(rng, 0.7)
    mat = B.material(obj_rgb)
    placed = []
    n_obj = 1 if rng.random() < 0.7 else 2
    shapes_used = []
    for k in range(n_obj):
        for _ in range(20):
            c2 = rng.uniform(-0.05, 0.05, 2) if k == 0 else rng.uniform(-0.15, 0.15, 2)
            if all(np.linalg.norm(c2 - c) > r + 0.09 for c, r in placed):
                break
        shape = str(rng.choice(shape_pool))
        r = add_shape(B, shape, c2, rng.uniform(0, 2 * math.pi), mat if k == 0 else B.material(_dark_or_any(rng)), rng)
        placed.append((c2, r)); shapes_used.append(shape)
    for _ in range(int(rng.integers(0, 4))):
        for _ in range(20):
            c2 = rng.uniform(-0.2, 0.2, 2)
            if all(np.linalg.norm(c2 - c) > r + 0.05 for c, r in placed):
                placed.append((c2, add_distractor(B, c2, rng)))
                break

    # 카메라: 첫 물체의 용접선 위 한 점을 보도록. view = free(임의 시점) | top(높은 상단 카메라) | wrist(실물 손목 장치)
    seam0 = B.seams[int(rng.integers(len(B.seams)))] if B.seams else None
    names = list(view_mix)
    view = names[int(rng.choice(len(names), p=np.array([view_mix[k] for k in names]) / sum(view_mix.values())))]
    rig_pose = wrist_pose(seam0, rng) if view == "wrist" and seam0 is not None else None
    if view == "wrist" and rig_pose is None:
        view = "free"
    if view == "wrist":
        pos, Rw = rig_pose
        x, y = Rw[:, 0].copy(), Rw[:, 1].copy()
        fovy = load_rig()["fovy"] + rng.normal(0, 2)
        add_rig(B, pos, Rw, rng)
    else:
        target = seam0["pts"][int(rng.integers(len(seam0["pts"])))] if seam0 is not None else np.r_[placed[0][0], 0.01]
        target = target + np.r_[rng.normal(0, 0.015, 2), rng.uniform(0, 0.02)]
        if view == "top":
            elev, dist, fovy = math.radians(rng.uniform(75, 90)), rng.uniform(0.35, 0.9), rng.uniform(45, 65)
            roll = rng.uniform(-math.pi, math.pi)
        else:
            elev = math.radians(rng.uniform(25, 89)) if rng.random() < 0.8 else math.radians(rng.uniform(70, 90))
            dist, fovy = rng.uniform(0.12, 0.6), rng.uniform(45, 85)
            roll = rng.uniform(-math.pi, math.pi) if rng.random() < 0.3 else rng.normal(0, 0.15)
        azim = rng.uniform(0, 2 * math.pi)
        pos = target + dist * np.array([math.cos(elev) * math.cos(azim), math.cos(elev) * math.sin(azim), math.sin(elev)])
        x, y = look_at(pos, target, roll)
    fwd = -np.cross(x, y)

    # 가림(그리퍼·토치처럼 화면 아래쪽 가까이) 40% — 손목 시점은 실물 장치가 이미 가림
    if view != "wrist" and rng.random() < 0.4:
        for _ in range(int(rng.integers(1, 3))):
            dep = rng.uniform(0.03, 0.09)
            u, v = rng.uniform(-0.6, 0.6), rng.uniform(-0.75, -0.2)            # 정규화 화면 좌표(아래쪽)
            th = math.tan(math.radians(fovy) / 2)
            c3 = pos + dep * fwd + dep * th * (u * W / H) * x + dep * th * v * y
            occ = B.material(np.clip(np.array([0.45, 0.2, 0.65]) * rng.uniform(0.6, 1.3), 0, 1), metal=False) \
                if rng.random() < 0.4 else B.material(_dark_or_any(rng, 0.3), metal=True)     # 실물 그리퍼는 보라색
            if rng.random() < 0.5:
                B.geoms.append(f'<geom type="capsule" fromto="{c3[0]:.4f} {c3[1]:.4f} {c3[2]:.4f} '
                               f'{c3[0] - 0.06 * y[0] + 0.02 * fwd[0]:.4f} {c3[1] - 0.06 * y[1] + 0.02 * fwd[1]:.4f} '
                               f'{c3[2] - 0.06 * y[2] + 0.02 * fwd[2]:.4f}" size="{rng.uniform(0.005, 0.015):.4f}" material="{occ}"/>')
            else:
                sz = rng.uniform(0.004, 0.015, 3)
                B.geoms.append(f'<geom type="box" pos="{c3[0]:.4f} {c3[1]:.4f} {c3[2]:.4f}" size="{sz[0]:.4f} {sz[1]:.4f} {sz[2]:.4f}" '
                               f'xyaxes="{x[0]:.4f} {x[1]:.4f} {x[2]:.4f} {y[0]:.4f} {y[1]:.4f} {y[2]:.4f}" material="{occ}"/>')

    lights = []
    for i in range(int(rng.integers(1, 4))):
        d = _unit(np.r_[rng.normal(0, 0.6, 2), -rng.uniform(0.3, 1.0)])
        lp = -d * 1.0
        dif = rng.uniform(0.2, 0.9)
        lights.append(f'<light pos="{lp[0]:.3f} {lp[1]:.3f} {lp[2]:.3f}" dir="{d[0]:.3f} {d[1]:.3f} {d[2]:.3f}" directional="true" '
                      f'diffuse="{dif:.2f} {dif:.2f} {dif:.2f}" specular="{rng.uniform(0, 0.6):.2f} {rng.uniform(0, 0.6):.2f} {rng.uniform(0, 0.6):.2f}" '
                      f'castshadow="{"true" if rng.random() < 0.8 else "false"}"/>')
    amb = rng.uniform(0.05, 0.4)
    sky1, sky2 = _dark_or_any(rng, 0.5), _dark_or_any(rng, 0.5)
    fspec, fshin = (rng.uniform(0.2, 0.8), rng.uniform(0.3, 1)) if rng.random() < 0.5 else (rng.uniform(0, 0.2), rng.uniform(0, 0.3))
    xml = f"""<mujoco>
 <compiler angle="radian"/>
 <statistic extent="1" center="0 0 0"/>
 <visual><headlight ambient="{amb:.2f} {amb:.2f} {amb:.2f}" diffuse="{rng.uniform(0, 0.3):.2f} {rng.uniform(0, 0.3):.2f} {rng.uniform(0, 0.3):.2f}" specular="0 0 0"/>
  <quality shadowsize="4096" offsamples="4"/><global offwidth="{W}" offheight="{H}"/><map znear="0.004" zfar="10"/></visual>
 <asset>
  <texture name="sky" type="skybox" builtin="gradient" rgb1="{sky1[0]:.2f} {sky1[1]:.2f} {sky1[2]:.2f}" rgb2="{sky2[0]:.2f} {sky2[1]:.2f} {sky2[2]:.2f}" width="64" height="64"/>
  <texture name="tfloor" type="2d" file="{tex_path}"/>
  <material name="mfloor" texture="tfloor" texrepeat="{1 / tile:.3f} {1 / tile:.3f}" texuniform="true" specular="{fspec:.2f}" shininess="{fshin:.2f}" reflectance="{rng.uniform(0, 0.05):.3f}"/>
  {"".join(B.assets)}
 </asset>
 <worldbody>
  {"".join(lights)}
  <geom name="floor" type="box" pos="0 0 -0.005" size="0.5 0.5 0.005" material="mfloor"/>
  {"".join(B.geoms)}
  <camera name="cam" pos="{pos[0]:.5f} {pos[1]:.5f} {pos[2]:.5f}" xyaxes="{x[0]:.5f} {x[1]:.5f} {x[2]:.5f} {y[0]:.5f} {y[1]:.5f} {y[2]:.5f}" fovy="{fovy:.2f}"/>
 </worldbody>
</mujoco>"""
    meta = {"floor": floor_kind, "shapes": shapes_used, "same_color": bool(same), "view": view, "cam_pos": pos, "x": x, "y": y,
            "fovy": fovy, "seams": B.seams, "tex_path": tex_path}
    return xml, meta


def visible_runs(m, d, meta, off_m=0.0015):
    """용접선마다 보이는 연속 구간 → [(cls, Nx2 픽셀)]."""
    import mujoco
    pos, x, y, fovy = meta["cam_pos"], meta["x"], meta["y"], meta["fovy"]
    gid = np.zeros(1, np.int32)
    out = []
    for s in meta["seams"]:
        P = s["pts"] + off_m * s["off"]
        uv, depth = project(P, pos, x, y, fovy)
        vis = np.zeros(len(P), bool)
        for i, p in enumerate(P):
            if depth[i] <= 0.01 or not (0 <= uv[i, 0] < W and 0 <= uv[i, 1] < H):
                continue
            v = p - pos
            L = np.linalg.norm(v)
            dist = mujoco.mj_ray(m, d, pos, v / L, None, 1, -1, gid)
            vis[i] = dist < 0 or dist >= L - 2e-4
        # 연속 구간(닫힌 고리는 끝-처음 이어 붙임)
        idx = np.flatnonzero(vis)
        if len(idx) == 0:
            continue
        runs, cur = [], [idx[0]]
        for a, b in zip(idx[:-1], idx[1:]):
            if b == a + 1 and np.linalg.norm(uv[b] - uv[a]) < 15:
                cur.append(b)
            else:
                runs.append(cur); cur = [b]
        runs.append(cur)
        if s["closed"] and len(runs) > 1 and runs[0][0] == 0 and runs[-1][-1] == len(P) - 1:
            runs[0] = runs[-1] + runs[0]; runs.pop()
        if s["closed"] and len(runs) == 1 and len(runs[0]) == len(P):
            runs[0] = runs[0] + [runs[0][0]]
        for r in runs:
            pts = uv[r]
            if len(r) >= 4 and np.sum(np.linalg.norm(np.diff(pts, axis=0), axis=1)) >= 10:
                out.append((s["cls"], pts))
    return out


def yolo_polygons(runs, band=BAND_PX):
    """보이는 구간 → YOLO-seg 다각형(정규화). 한 구간 = 한 인스턴스(두께 band 띠)."""
    labels = []
    for cls, pts in runs:
        mk = np.zeros((H, W), np.uint8)
        cv2.polylines(mk, [np.round(pts).astype(np.int32)], False, 255, band, cv2.LINE_8)
        cnts, _ = cv2.findContours(mk, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        for c in cnts:
            if cv2.contourArea(c) < band * 4:
                continue
            c = cv2.approxPolyDP(c, 1.0, True).reshape(-1, 2)
            if len(c) >= 3:
                labels.append((cls, c / np.array([W, H], float)))
    return labels


def degrade(img, rng):
    """카메라 열화: 노출·감마·흐림·잡음·JPEG·주변 감광."""
    f = img.astype(np.float32) / 255
    f = np.clip(f * rng.uniform(0.6, 1.6), 0, 1) ** rng.uniform(0.7, 1.4)
    if rng.random() < 0.5:
        f = cv2.GaussianBlur(f, (0, 0), rng.uniform(0.3, 1.6))
    if rng.random() < 0.4:
        yy, xx = np.mgrid[0:H, 0:W]
        r2 = ((xx - W / 2) / W) ** 2 + ((yy - H / 2) / H) ** 2
        f = f * (1 - rng.uniform(0.2, 0.8) * r2)[..., None]
    f = f + rng.normal(0, rng.uniform(0, 0.03), f.shape)
    out = np.clip(f * 255, 0, 255).astype(np.uint8)
    if rng.random() < 0.6:
        ok, buf = cv2.imencode(".jpg", out, [cv2.IMWRITE_JPEG_QUALITY, int(rng.integers(40, 95))])
        out = cv2.imdecode(buf, cv2.IMREAD_UNCHANGED)
    return out


def render_sample(seed, tex_dir, split="train", view_mix=None):
    """→ (RGB, labels[(cls, poly)], runs, meta)."""
    import mujoco
    rng = np.random.default_rng(seed)
    xml, meta = make_scene(rng, tex_dir, split, view_mix)
    try:
        m = mujoco.MjModel.from_xml_string(xml)
    finally:
        os.remove(meta["tex_path"])
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    r = mujoco.Renderer(m, H, W)
    try:
        r.update_scene(d, camera="cam")
        img = r.render()
    finally:
        r.close()
    runs = visible_runs(m, d, meta)
    return degrade(img, rng), yolo_polygons(runs), runs, meta
