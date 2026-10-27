"""E79: VLA 시범 다양화 — 화면 무작위화(조명·색·카메라)와 실행 흔들기(복구 데이터).

randomize(m, wp, rng): 만든 MjModel 을 제자리에서 바꾼다(렌더러가 매 장면 모델 값을 읽으므로 CamRenderer 전후 무관).
  조명 세기·위치, 헤드라이트, 판 색(강판 회색~녹·산화 색조), 테이블 색조, 앞 카메라 위치 ±1.5 cm·시야각 ±4°,
  손목 카메라 ±2 mm·±2°(인쇄 마운트 공차). 실물 카메라·조명은 대회장에서 달라지므로 영상에 과적합하지 않게.
OUNoise: 관절 명령에 더하는 느린 잡음(오른슈타인-울렌벡). DART(Laskey et al., 2017, "DART: Noise Injection for Robust
  Imitation Learning", CoRL) 방식 — 시범 실행만 흔들고 라벨은 계획 궤적 그대로 → '벗어났다 돌아오는' 장면이 데이터에 생김.
"""
import numpy as np


def _rot(axis, ang):
    axis = np.asarray(axis, float) / np.linalg.norm(axis)
    c, s = np.cos(ang / 2), np.sin(ang / 2)
    return np.r_[c, s * axis]


def _qmul(a, b):
    w1, x1, y1, z1 = a; w2, x2, y2, z2 = b
    return np.array([w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2, w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
                     w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2, w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2])


def randomize(m, wp, rng, strength=1.0):
    k = float(strength)
    info = {}
    g = rng.uniform(1 - 0.45 * k, 1 + 0.45 * k, m.nlight)
    m.light_diffuse[:] *= g[:, None]
    m.light_pos[:, :2] += rng.uniform(-0.25 * k, 0.25 * k, (m.nlight, 2))
    info["light_gain"] = np.round(g, 2).tolist()
    m.vis.headlight.ambient[:] = np.clip(m.vis.headlight.ambient * rng.uniform(1 - 0.5 * k, 1 + 0.5 * k), 0, 1)
    m.vis.headlight.diffuse[:] = np.clip(m.vis.headlight.diffuse * rng.uniform(1 - 0.5 * k, 1 + 0.5 * k), 0, 1)
    names = [b.name for b in wp.boxes] + [c.name for c in wp.cyls]
    for n in names:                                       # 강판: 밝기·색조(약간 푸른 밀스케일 ~ 붉은 녹)
        gid = m.geom(n).id
        base = rng.uniform(0.35, 0.75)
        tint = rng.normal(0, 0.03 * k, 3)
        m.geom_rgba[gid, :3] = np.clip(m.geom_rgba[gid, :3] * (1 - k) + k * (base + tint), 0.05, 0.95)
    tm = m.material("table_mat").id
    m.mat_rgba[tm, :3] = np.clip(m.mat_rgba[tm, :3] * rng.uniform(1 - 0.4 * k, 1 + 0.15 * k) * rng.normal(1, 0.08 * k, 3), 0, 1)
    for cam, dp, da, df in (("demo_cam", 0.015, 3.0, 4.0), ("wrist_cam", 0.002, 2.0, 2.0)):
        cid = m.camera(cam).id
        m.cam_pos[cid] += rng.uniform(-dp * k, dp * k, 3)
        ax = rng.normal(size=3)
        m.cam_quat[cid] = _qmul(m.cam_quat[cid], _rot(ax, np.deg2rad(rng.uniform(-da * k, da * k))))
        m.cam_fovy[cid] += rng.uniform(-df * k, df * k)
    info["strength"] = k
    return info


class OUNoise:
    """관절 6개 명령 잡음. sigma = 정상 상태 표준편차(rad), tau = 상관 시간(s)."""

    def __init__(self, rng, sigma, tau=0.6, dim=6):
        self.rng, self.sigma, self.tau = rng, float(sigma), float(tau)
        self.x = np.zeros(dim)

    def step(self, dt):
        if self.sigma <= 0:
            return self.x
        a = dt / self.tau
        self.x += -a * self.x + self.sigma * np.sqrt(2 * a) * self.rng.normal(size=self.x.shape)
        return self.x
