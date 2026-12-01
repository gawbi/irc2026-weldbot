"""MuJoCo 기반 정/역기구학.

용접 토치는 축 대칭이므로 과제는 5자유도(팁 위치 3 + 토치 축 방향 2)다.
팔은 6관절 → 토치 축 둘레 회전(roll)은 여유 자유도로 남기고, 영공간(null-space)에서
'편한 자세(q_rest)' 쪽으로 끌어당겨 관절 한계/특이점에서 멀어지게 한다.

해법: 감쇠 최소자승(DLS) + 관절 한계 클램프 + 영공간 자세 유지.
"""
from __future__ import annotations

from dataclasses import dataclass

import mujoco
import numpy as np

from .scene import ARM_JOINTS

N = len(ARM_JOINTS)


@dataclass
class IKResult:
    q: np.ndarray
    pos_err: float      # m
    ang_err: float      # rad (토치 축 오차)
    iters: int
    ok: bool


class Kinematics:
    def __init__(self, model: mujoco.MjModel, site: str = "torch_tip"):
        self.m = model
        self.d = mujoco.MjData(model)
        self.site = model.site(site).id
        self.qadr = np.array([model.jnt_qposadr[model.joint(j).id] for j in ARM_JOINTS])
        self.dadr = np.array([model.jnt_dofadr[model.joint(j).id] for j in ARM_JOINTS])
        self.lo = np.array([model.jnt_range[model.joint(j).id][0] for j in ARM_JOINTS])
        self.hi = np.array([model.jnt_range[model.joint(j).id][1] for j in ARM_JOINTS])
        # 한계에서 약간 안쪽을 소프트 한계로 사용 (실기 보호)
        margin = np.deg2rad(3.0)
        self.slo = self.lo + margin
        self.shi = self.hi - margin
        self.q_rest = np.array([0.0, -0.3, 0.6, -0.9, 0.0, 0.0])
        self._jp = np.zeros((3, model.nv))
        self._jr = np.zeros((3, model.nv))

    # ------------------------------------------------------------------
    def _set(self, q):
        self.d.qpos[self.qadr] = q
        mujoco.mj_kinematics(self.m, self.d)
        mujoco.mj_comPos(self.m, self.d)

    def fk(self, q):
        """→ (팁 위치, 토치 축 단위벡터, 3x3 회전)"""
        self._set(q)
        R = self.d.site_xmat[self.site].reshape(3, 3).copy()
        return self.d.site_xpos[self.site].copy(), R[:, 0].copy(), R

    def jac(self, q):
        self._set(q)
        mujoco.mj_jacSite(self.m, self.d, self._jp, self._jr, self.site)
        return self._jp[:, self.dadr].copy(), self._jr[:, self.dadr].copy()

    # ------------------------------------------------------------------
    def ik(self, pos, axis, q0, *, iters: int = 60, tol_p: float = 5e-4,
           tol_a: float = np.deg2rad(1.0), w_axis: float = 0.25, damping: float = 0.02,
           null_gain: float = 0.05, q_rest=None, roll_ref: float | None = None) -> IKResult:
        """팁 위치 pos, 토치 축(팁 진행 방향) axis 를 만족하는 관절각.

        w_axis: 방향 오차 가중(m/rad 환산). 위치를 우선한다.
        roll_ref: 지정하면 wrist_roll 을 이 값 근처로 유지(연속성).
        """
        pos = np.asarray(pos, float)
        axis = np.asarray(axis, float)
        axis = axis / np.linalg.norm(axis)
        q = np.clip(np.asarray(q0, float).copy(), self.slo, self.shi)
        q_rest = self.q_rest if q_rest is None else np.asarray(q_rest)
        if roll_ref is not None:
            q_rest = q_rest.copy()
            q_rest[5] = roll_ref
        it = 0
        ep = ea = np.inf
        for it in range(1, iters + 1):
            p, a, _ = self.fk(q)
            e_p = pos - p
            e_a = np.cross(a, axis)               # 축을 axis 로 돌리는 회전 벡터(크기 ~ sin)
            ep = float(np.linalg.norm(e_p))
            ea = float(np.arccos(np.clip(a @ axis, -1, 1)))
            if ep < tol_p and ea < tol_a:
                break
            Jp, Jr = self.jac(q)
            # 토치 축 둘레 회전 성분은 과제와 무관 → 투영으로 제거(롤 자유)
            P = np.eye(3) - np.outer(a, a)
            J = np.vstack([Jp, w_axis * (P @ Jr)])
            e = np.concatenate([e_p, w_axis * e_a])
            JJt = J @ J.T + (damping ** 2) * np.eye(6)
            Jpinv = J.T @ np.linalg.solve(JJt, np.eye(6))
            dq = Jpinv @ e
            # 영공간: 편한 자세로
            Nproj = np.eye(N) - Jpinv @ J
            dq += Nproj @ (null_gain * (q_rest - q))
            # 스텝 제한
            mx = np.max(np.abs(dq))
            if mx > 0.25:
                dq *= 0.25 / mx
            q = np.clip(q + dq, self.slo, self.shi)
        ok = ep < max(tol_p * 4, 2e-3) and ea < np.deg2rad(4.0)
        return IKResult(q, ep, ea, it, ok)

    # ------------------------------------------------------------------
    def solve(self, pos, axis, q0, *, w_pos: float = 1e6, w_axis: float = 1.0,
              w_rest: float = 2e-3, w_smooth: float = 0.0, q_prev=None, q_rest=None,
              maxiter: int = 200) -> IKResult:
        """경계(관절 한계)가 있는 최적화 IK. 위치는 사실상 강제, 방향은 소프트.

        cost = ½·w_pos·|p*-p|² + w_axis·(1 - a·d) + ½·w_rest·|q-q_rest|² + ½·w_smooth·|q-q_prev|²
        → 방향이 기구학적으로 불가능하면 '가장 가까운 가능한 토치 각'을 돌려준다.
        """
        from scipy.optimize import minimize
        pos = np.asarray(pos, float)
        d = np.asarray(axis, float)
        d = d / np.linalg.norm(d)
        q_rest = self.q_rest if q_rest is None else np.asarray(q_rest, float)
        q_prev = None if q_prev is None else np.asarray(q_prev, float)

        def f(q):
            p, a, _ = self.fk(q)
            e = pos - p
            mujoco.mj_jacSite(self.m, self.d, self._jp, self._jr, self.site)
            Jp = self._jp[:, self.dadr]
            Jr = self._jr[:, self.dadr]
            c = 0.5 * w_pos * e @ e + w_axis * (1.0 - a @ d) + 0.5 * w_rest * np.sum((q - q_rest) ** 2)
            g = -w_pos * Jp.T @ e - w_axis * Jr.T @ np.cross(a, d) + w_rest * (q - q_rest)
            if q_prev is not None and w_smooth > 0:
                c += 0.5 * w_smooth * np.sum((q - q_prev) ** 2)
                g += w_smooth * (q - q_prev)
            return c, g

        x0 = np.clip(np.asarray(q0, float), self.slo, self.shi)
        res = minimize(f, x0, jac=True, method="L-BFGS-B",
                       bounds=list(zip(self.slo, self.shi)),
                       options=dict(maxiter=maxiter, ftol=1e-12, gtol=1e-9))
        q = res.x
        p, a, _ = self.fk(q)
        ep = float(np.linalg.norm(pos - p))
        ea = float(np.arccos(np.clip(a @ d, -1, 1)))
        return IKResult(q, ep, ea, int(res.nit), ep < 1.5e-3)

    def _build_table(self):
        """pan=yaw=roll=0 에서 (lift, elbow, wflex) 격자 FK 테이블 → 전역 초기값 탐색용."""
        g = [np.linspace(self.slo[i], self.shi[i], 16) for i in (1, 2, 3)]
        Q, P, A = [], [], []
        for a in g[0]:
            for b in g[1]:
                for c in g[2]:
                    q = np.array([0, a, b, c, 0, 0.0])
                    p, ax, _ = self.fk(q)
                    Q.append(q); P.append(p); A.append(ax)
        self._tab = (np.array(Q), np.array(P), np.array(A))

    def global_seeds(self, pos, axis, k: int = 4):
        if not hasattr(self, "_tab"):
            self._build_table()
        Q, P, A = self._tab
        pos = np.asarray(pos, float)
        axis = np.asarray(axis, float) / np.linalg.norm(axis)
        # pan 회전으로 목표를 테이블 평면(xz)에 정렬: 테이블 점 p 를 pan 만큼 돌린 것과 비교
        r_t = np.hypot(pos[0], pos[1])
        r_p = np.hypot(P[:, 0], P[:, 1])
        # 축의 수평 성분은 pan 과 함께 돈다 → 반경/수직 성분으로 비교(근사)
        ah = np.hypot(axis[0], axis[1])
        cost = 30 * np.abs(r_p - r_t) + 30 * np.abs(P[:, 2] - pos[2]) + \
            np.abs(A[:, 2] - axis[2]) + 0.5 * np.abs(np.hypot(A[:, 0], A[:, 1]) - ah)
        idx = np.argsort(cost)[:k]
        out = []
        for i in idx:
            q = Q[i].copy()
            q[0] = np.arctan2(pos[1], pos[0]) - np.arctan2(P[i, 1], P[i, 0])
            q[0] = (q[0] + np.pi) % (2 * np.pi) - np.pi
            out.append(q)
        return out

    def seeds_for(self, pos, axis=None):
        yaw = float(np.arctan2(pos[1], pos[0]))
        extra = self.global_seeds(pos, axis) if axis is not None else []
        return extra + [np.array([yaw, -0.6, 0.9, -0.9, 0, 0]),
                np.array([yaw, -0.2, 0.3, -1.0, 0, 0]),
                np.array([yaw, -1.2, 1.4, -1.0, 0, 0]),
                np.array([yaw, -0.9, 1.6, 0.0, 0, 0]),
                self.q_rest]

    def ik_multi(self, pos, axis, seeds=None, **kw) -> IKResult:
        """여러 초기값에서 풀고 가장 좋은 해(위치 오차 → 방향 오차 순)."""
        seeds = self.seeds_for(pos, axis) if seeds is None else seeds
        best = None
        for s in seeds:
            r = self.solve(pos, axis, s, **kw)
            score = r.pos_err * 1000 + r.ang_err
            if best is None or score < best[0]:
                best = (score, r)
        return best[1]

    def manipulability(self, q) -> float:
        Jp, Jr = self.jac(q)
        J = np.vstack([Jp, 0.25 * Jr])
        return float(np.sqrt(max(np.linalg.det(J @ J.T), 0.0)))
