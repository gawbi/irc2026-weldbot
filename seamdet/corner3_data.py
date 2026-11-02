"""3면 코너 바닥 ㄱ자 용접선 합성 데이터: 상단 = 꼭짓점 3개(YOLO-pose), 손목 = 선 1·2 마스크(YOLO-seg).

번호: 선 1 = X 이음(바닥–오른쪽 면, 앞쪽 끝 → 모서리), 선 2 = Y 이음(바닥–뒷면, 모서리 → 왼쪽 끝).
꼭짓점 순서 = 선 1 시작, 모서리, 선 2 끝 → 이어 그리면 항상 끊기지 않는다. 팔에 가려진 점도 위치를 학습한다(v=1).

  MUJOCO_GL=egl PYTHONPATH=. python -m seamdet.corner3_data --out /tmp/prev --preview 16
  MUJOCO_GL=egl PYTHONPATH=. python -m seamdet.corner3_data --out datasets/corner3 --train 6000 --val 600 --test 600 --workers 6
"""
from __future__ import annotations

import argparse
import json
import math
import multiprocessing as mp
import os

import cv2
import mujoco
import numpy as np

W, H = 640, 480
LINE_NAMES = ["line1", "line2"]
BAND_MM = 5.0                     # 손목 마스크 띠 폭(바닥면 기준)
MAGENTA = np.array([0.80, 0.10, 0.75])


def _axis_quat(axis, ang):
    axis = np.asarray(axis, float) / np.linalg.norm(axis)
    return np.r_[math.cos(ang / 2), math.sin(ang / 2) * axis]


def _qmul(a, b):
    out = np.zeros(4)
    mujoco.mju_mulQuat(out, np.asarray(a, float), np.asarray(b, float))
    return out


class Scene:
    def __init__(self):
        from weldbot.corner3 import make_corner
        from weldbot.scene import build_model
        wp = make_corner(0.27, 0.0, 0.0)
        self.m = build_model(wp, save=False)
        self.d = mujoco.MjData(self.m)
        self.r = mujoco.Renderer(self.m, H, W)
        m = self.m
        mujoco.mj_resetDataKeyframe(m, self.d, 0)
        self.q_home = self.d.qpos.copy()
        x_seam, y_seam = wp.seams[0], wp.seams[1]
        corner = np.array([y_seam.points[0][0], x_seam.points[0][1], x_seam.points[0][2]])
        self.kp_local = np.array([x_seam.points[0], corner, y_seam.points[0]], float)
        self.c0 = np.array([0.27, 0.0])
        self.wp_body = m.body("workpiece").id
        self.wp_geoms = [i for i in range(m.ngeom) if m.geom_bodyid[i] == self.wp_body]
        self.wp_mesh = next(i for i in self.wp_geoms if m.geom_type[i] == mujoco.mjtGeom.mjGEOM_MESH)
        arm_roots = ("base_link", "shoulder_link", "upper_arm_link", "lower_arm_link", "wrist_flex_link",
                     "wrist_yaw_link", "gripper_link", "jaw_link", "moving_jaw")
        names = [mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, m.geom_bodyid[i]) or "" for i in range(m.ngeom)]
        self.arm_geoms = [i for i, n in enumerate(names) if n != "world" and n != "workpiece"
                          and not n.startswith("pac_") and (n in arm_roots or m.geom_bodyid[i] > 0)]
        gnames = [mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, i) or "" for i in range(m.ngeom)]
        self.torch_geoms = [i for i, n in enumerate(gnames) if any(s in n for s in ("torch", "tool", "nozzle", "tip"))
                            or (names[i] == "gripper_link" and m.geom_type[i] in
                                (mujoco.mjtGeom.mjGEOM_CAPSULE, mujoco.mjtGeom.mjGEOM_CYLINDER))]
        self.floor_geoms = [m.geom(n).id for n in ("pac_pegboard", "pac_stand_conn")]
        self.stand = m.geom("pac_stand").id
        self.table_mat = m.material("table_mat").id
        self.printed = m.material("printed").id
        self.walls = [m.geom(n).id for n in ("booth_left", "booth_right", "booth_back", "booth_ceiling")]
        self.tip = m.site("torch_tip").id
        self.top = m.camera("top_cam").id
        self.wrist = m.camera("wrist_cam_real").id
        self.base = {k: getattr(m, k).copy() for k in ("geom_rgba", "geom_matid", "mat_rgba", "mat_texid", "light_diffuse",
                                                       "light_pos", "cam_pos", "cam_quat", "cam_fovy", "body_pos",
                                                       "body_quat", "mat_reflectance", "mat_specular")}
        self.base_head = (m.vis.headlight.ambient.copy(), m.vis.headlight.diffuse.copy())

    def restore(self):
        for k, v in self.base.items():
            getattr(self.m, k)[:] = v
        self.m.vis.headlight.ambient[:], self.m.vis.headlight.diffuse[:] = self.base_head

    def appearance(self, rng):
        m = self.m
        grey = rng.uniform(0.18, 0.5)                # 회색 3면(무광 위주, 약한 색조). 조명이 강해 렌더는 더 밝게 나옴
        m.geom_matid[self.wp_mesh] = -1
        m.geom_rgba[self.wp_mesh] = [*np.clip(grey + rng.normal(0, 0.012, 3), 0, 1), 1]
        floor = rng.uniform(0.02, 0.22)              # 검은 바닥
        for g in self.floor_geoms:
            m.geom_matid[g] = -1
            m.geom_rgba[g] = [*np.clip(floor + rng.normal(0, 0.006, 3), 0, 1), 1]
        arm = np.clip(MAGENTA * rng.uniform(0.75, 1.15) + rng.normal(0, 0.04, 3), 0, 1)
        if rng.random() < 0.15:                      # 드물게 다른 팔 색(오검출 방지)
            arm = np.clip(rng.uniform(0.3, 0.9, 3), 0, 1)
        m.mat_rgba[self.printed, :3] = arm
        m.geom_matid[self.stand] = -1
        m.geom_rgba[self.stand, :3] = arm
        for g in self.arm_geoms:
            if m.geom_matid[g] < 0 and m.geom_rgba[g, 3] > 0:
                m.geom_rgba[g, :3] = np.clip(m.geom_rgba[g, :3] * rng.uniform(0.9, 1.1), 0, 1)
        if rng.random() < 0.7:                       # 실물은 아직 토치 없음
            for g in self.torch_geoms:
                m.geom_matid[g] = -1
                m.geom_rgba[g, 3] = 0
        tone = rng.uniform(0.25, 0.65)
        m.mat_rgba[self.table_mat, :3] = np.clip(tone + rng.normal(0, 0.03, 3), 0, 1)
        if rng.random() < 0.75:
            m.mat_texid[self.table_mat] = -1
        for g in self.walls:
            m.geom_matid[g] = -1
            v = rng.uniform(0.25, 0.65) if rng.random() < 0.8 else rng.uniform(0.03, 0.2)
            m.geom_rgba[g, :3] = np.clip(v + rng.normal(0, 0.02, 3), 0, 1)
        m.light_diffuse[:] *= rng.uniform(0.5, 1.4, (m.nlight, 1))
        m.light_pos[:, :2] += rng.uniform(-0.2, 0.2, (m.nlight, 2))
        k = rng.uniform(0.6, 1.4)
        m.vis.headlight.ambient[:] = np.clip(m.vis.headlight.ambient * k, 0, 1)
        m.vis.headlight.diffuse[:] = np.clip(m.vis.headlight.diffuse * k, 0, 1)

    def place_workpiece(self, rng, present=True):
        if not present:
            self.m.body_pos[self.wp_body] = [5, 5, -3]
            return None
        yaw = rng.uniform(-math.pi, math.pi) if rng.random() < 0.3 else rng.uniform(-math.radians(45), math.radians(45))
        c = self.c0 + np.array([rng.uniform(-0.04, 0.05), rng.uniform(-0.07, 0.07)])
        R2 = np.array([[math.cos(yaw), -math.sin(yaw)], [math.sin(yaw), math.cos(yaw)]])
        b = c - R2 @ self.c0
        self.m.body_pos[self.wp_body] = [b[0], b[1], 0]
        self.m.body_quat[self.wp_body] = _axis_quat([0, 0, 1], yaw)
        pts = self.kp_local.copy()
        pts[:, :2] = (R2 @ pts[:, :2].T).T + b
        return pts

    def ik(self, target, axis_dir=None, iters=40):
        """토치 끝 위치(+선택: 토치 축) 감쇠 최소자승 IK, 관절 범위 안."""
        m, d = self.m, self.d
        jp, jr = np.zeros((3, m.nv)), np.zeros((3, m.nv))
        act = np.arange(min(6, m.nv))
        lo, hi = m.jnt_range[act, 0], m.jnt_range[act, 1]
        for _ in range(iters):
            mujoco.mj_kinematics(m, d)
            mujoco.mj_comPos(m, d)
            mujoco.mj_jacSite(m, d, jp, jr, self.tip)
            xmat = d.site_xmat[self.tip].reshape(3, 3)
            ep = target - d.site_xpos[self.tip]
            if axis_dir is None:
                J, e = jp[:, act], ep
            else:
                er = np.cross(xmat[:, 0], axis_dir) * 0.25
                J, e = np.r_[jp[:, act], jr[:, act] * 0.25], np.r_[ep, er]
            dq = J.T @ np.linalg.solve(J @ J.T + 1e-4 * np.eye(J.shape[0]), e)
            d.qpos[act] = np.clip(d.qpos[act] + np.clip(dq, -0.15, 0.15), lo, hi)
        mujoco.mj_forward(m, d)
        return float(np.linalg.norm(target - d.site_xpos[self.tip]))

    def set_top_camera(self, rng):
        m, c = self.m, self.top
        m.cam_pos[c] += rng.uniform(-0.03, 0.03, 3)
        m.cam_quat[c] = _qmul(m.cam_quat[c], _axis_quat(rng.normal(size=3), math.radians(rng.uniform(-4, 4))))
        m.cam_fovy[c] = rng.uniform(44, 60)          # 실물 화면의 타공판 크기(약 330 px 폭)에 맞춤
        if rng.random() < 0.25:                      # 설치 방향이 반대인 경우
            m.cam_quat[c] = _qmul(m.cam_quat[c], _axis_quat([0, 0, 1], math.pi))

    def set_wrist_camera(self, rng):
        m, c = self.m, self.wrist
        m.cam_pos[c] += rng.uniform(-0.012, 0.012, 3)
        tilt = rng.uniform(-22, 22) if rng.random() < 0.6 else rng.uniform(18, 45)   # 실물처럼 그리퍼가 안 보이는 각도 포함
        m.cam_quat[c] = _qmul(m.cam_quat[c], _axis_quat([1, 0, 0], math.radians(tilt)))
        m.cam_quat[c] = _qmul(m.cam_quat[c], _axis_quat(rng.normal(size=3), math.radians(rng.uniform(-8, 8))))
        m.cam_fovy[c] = rng.uniform(55, 95)

    def project(self, pts, cam):
        d, m = self.d, self.m
        f = 0.5 * H / math.tan(math.radians(m.cam_fovy[cam]) / 2)
        R, t = d.cam_xmat[cam].reshape(3, 3), d.cam_xpos[cam]
        pc = (np.asarray(pts) - t) @ R               # 월드 → 카메라(-z 시선, +y 위)
        depth = -pc[:, 2]
        safe = np.maximum(depth, 1e-4)
        uv = np.c_[W / 2 + f * pc[:, 0] / safe, H / 2 - f * pc[:, 1] / safe]
        return uv, depth

    def mesh_world(self):
        m, d = self.m, self.d
        mid = m.geom_dataid[self.wp_mesh]
        a, n = m.mesh_vertadr[mid], m.mesh_vertnum[mid]
        v = m.mesh_vert[a:a + n]
        return d.geom_xpos[self.wp_mesh] + v @ d.geom_xmat[self.wp_mesh].reshape(3, 3).T

    def buffers(self, cam):
        r, d = self.r, self.d
        r.update_scene(d, cam)
        rgb = r.render().copy()
        r.enable_segmentation_rendering()
        r.update_scene(d, cam)
        seg = r.render()[:, :, 0].copy()
        r.disable_segmentation_rendering()
        r.enable_depth_rendering()
        r.update_scene(d, cam)
        depth = r.render().copy()
        r.disable_depth_rendering()
        return rgb, seg, depth

    def arm_pose(self, rng, pts, wrist):
        m, d = self.m, self.d
        d.qpos[:] = self.q_home
        act = np.arange(min(6, m.nv))
        d.qpos[act] += rng.normal(0, 0.12, len(act))
        if len(d.qpos) > 6:
            d.qpos[6] = rng.uniform(m.jnt_range[6, 0], m.jnt_range[6, 1])
        mode = rng.random()
        if pts is None or (not wrist and mode < 0.25):   # 팔이 비켜 있음(스캔 자세)
            d.qpos[act] += rng.normal(0, 0.15, len(act))
            d.qpos[act] = np.clip(d.qpos[act], m.jnt_range[act, 0], m.jnt_range[act, 1])
            mujoco.mj_forward(m, d)
            return
        s = rng.uniform(0, 1)
        a, b = (pts[0], pts[1]) if rng.random() < 0.5 else (pts[1], pts[2])
        goal = a + (b - a) * s
        goal = goal + np.array([*rng.normal(0, 0.006 if wrist else 0.02, 2), rng.uniform(0.008, 0.05 if wrist else 0.09)])
        axis = np.array([rng.normal(0, 0.35), rng.normal(0, 0.35), -1.0])
        self.ik(goal, axis / np.linalg.norm(axis))


def _photometric(img, rng):
    im = img.astype(np.float32)
    for _ in range(int(rng.integers(0, 3))):           # 케이블 같은 어두운 곡선(라벨은 그대로 = 가림)
        p = rng.uniform([0, 0], [W, H], (5, 2))
        t = np.linspace(0, 1, 40)[:, None]
        c = (1 - t) ** 3 * p[0] + 3 * (1 - t) ** 2 * t * p[1] + 3 * (1 - t) * t ** 2 * p[2] + t ** 3 * p[3]
        cv2.polylines(im, [c.astype(np.int32)], False, tuple(float(rng.uniform(5, 35)) for _ in range(3)),
                      int(rng.integers(2, 8)), cv2.LINE_AA)
    im *= rng.uniform(0.7, 1.25) * rng.normal(1, 0.035, 3)   # 노출·화이트밸런스
    if rng.random() < 0.5:                               # 가장자리 분홍빛(실물 렌즈 관찰)
        yy, xx = np.mgrid[0:H, 0:W].astype(np.float32)
        r2 = ((xx - W / 2) / (W / 2)) ** 2 + ((yy - H / 2) / (H / 2)) ** 2
        tint = rng.uniform(0, 22)
        im[:, :, 0] += tint * r2
        im[:, :, 2] += tint * r2
        im[:, :, 1] -= 0.4 * tint * r2
    if rng.random() < 0.5:
        k = int(rng.choice([3, 5]))
        im = cv2.GaussianBlur(im, (k, k), 0)
    im += rng.normal(0, rng.uniform(0.5, 5), im.shape)
    out = np.clip(im, 0, 255).astype(np.uint8)
    q = int(rng.integers(55, 96))
    return cv2.imdecode(cv2.imencode(".jpg", out[:, :, ::-1], [cv2.IMWRITE_JPEG_QUALITY, q])[1], cv2.IMREAD_COLOR)[:, :, ::-1]


def _visible(uv, dist, depth_buf, tol=0.006):
    """점이 화면 안이고 앞을 막는 물체가 없으면 True. depth_buf 는 시선축 거리."""
    u, v = int(round(uv[0])), int(round(uv[1]))
    if not (0 <= u < W and 0 <= v < H) or dist <= 0:
        return False
    return depth_buf[v, u] > dist - tol


def sample_top(scene, rng):
    scene.restore()
    scene.appearance(rng)
    scene.set_top_camera(rng)
    pts = scene.place_workpiece(rng, present=rng.random() > 0.06)
    scene.arm_pose(rng, pts, wrist=False)
    rgb, seg, depth = scene.buffers(scene.top)
    img = _photometric(rgb, rng)
    meta = {"present": pts is not None, "kp": None, "v": None, "occluded_kp": 0, "line_occ": None}
    if pts is None:
        return img, "", meta
    wp_px = int(sum((seg == g).sum() for g in scene.wp_geoms))
    if wp_px < 250:                                    # 거의 전부 가려짐 → 정답 없음
        meta["present"] = False
        return img, "", meta
    uv, dist = scene.project(pts, scene.top)
    flags = []
    for p, q in zip(uv, dist):
        inside = 0 <= p[0] < W and 0 <= p[1] < H and q > 0
        flags.append(0 if not inside else (2 if _visible(p, q, depth) else 1))
    if sum(f > 0 for f in flags) < 2:
        meta["present"] = False
        return img, "", meta
    occ = []
    for a, b in ((0, 1), (1, 2)):
        s = np.linspace(0, 1, 25)[:, None]
        l3 = pts[a] + (pts[b] - pts[a]) * s
        luv, ld = scene.project(l3, scene.top)
        occ.append(float(np.mean([not _visible(x, y, depth) for x, y in zip(luv, ld)])))
    vw = scene.project(scene.mesh_world(), scene.top)[0]
    x0, y0 = np.clip(vw.min(0), 0, [W - 1, H - 1])
    x1, y1 = np.clip(vw.max(0), 1, [W, H])
    kp_txt = " ".join(f"{p[0] / W:.5f} {p[1] / H:.5f} {f}" if f else "0 0 0" for p, f in zip(uv, flags))
    label = f"0 {(x0 + x1) / 2 / W:.5f} {(y0 + y1) / 2 / H:.5f} {(x1 - x0) / W:.5f} {(y1 - y0) / H:.5f} {kp_txt}"
    meta.update(kp=np.round(uv, 2).tolist(), v=flags, occluded_kp=int(sum(f == 1 for f in flags)), line_occ=occ)
    return img, label, meta


def _band(p0, p1, half_px):
    n = np.array([-(p1 - p0)[1], (p1 - p0)[0]], float)
    n = n / max(np.linalg.norm(n), 1e-6) * half_px
    return np.array([p0 + n, p1 + n, p1 - n, p0 - n])


def sample_wrist(scene, rng, tries=25):
    for _ in range(tries):
        scene.restore()
        scene.appearance(rng)
        scene.set_wrist_camera(rng)
        pts = scene.place_workpiece(rng)
        scene.arm_pose(rng, pts, wrist=True)
        out, labels, gt = [], [], []
        depth = None
        for cls, (a, b) in enumerate(((0, 1), (1, 2))):
            s = np.linspace(0, 1, 90)[:, None]
            l3 = pts[a] + (pts[b] - pts[a]) * s
            uv, dist = scene.project(l3, scene.wrist)
            ok = (dist > 0.02) & (uv[:, 0] >= 0) & (uv[:, 0] < W) & (uv[:, 1] >= 0) & (uv[:, 1] < H)
            if ok.sum() < 6:
                continue
            i0, i1 = np.flatnonzero(ok)[[0, -1]]
            if np.linalg.norm(uv[i1] - uv[i0]) < 40:
                continue
            labels.append((cls, uv[i0], uv[i1], float(dist[ok].mean()), l3[ok], uv[ok], dist[ok]))
        if not labels:
            continue
        rgb, seg, depth = scene.buffers(scene.wrist)
        f = 0.5 * H / math.tan(math.radians(scene.m.cam_fovy[scene.wrist]) / 2)
        keep = []
        for cls, p0, p1, dm, l3, uv, dist in labels:
            blocked = []
            for x, y in zip(uv, dist):
                u, v = min(int(round(x[0])), W - 1), min(int(round(x[1])), H - 1)
                front = depth[v, u] < y - 0.006
                g = seg[v, u]
                blocked.append((front, front and g in scene.wp_geoms))
            wall_hidden = float(np.mean([b[1] for b in blocked]))
            if wall_hidden > 0.3:                       # 판 뒤쪽에서 보면 선을 추정할 수 없음
                continue
            half = max(3.0, 0.5 * BAND_MM / 1000 * f / max(dm, 0.03))
            poly = np.clip(_band(p0, p1, half), [0, 0], [W - 1, H - 1])
            keep.append((cls, poly, float(np.mean([b[0] for b in blocked])), p0, p1))
        if not keep:
            continue
        img = _photometric(rgb, rng)
        text = "\n".join(f"{c} " + " ".join(f"{x / W:.5f} {y / H:.5f}" for x, y in poly) for c, poly, *_ in keep)
        meta = {"lines": [{"cls": c, "occluded": round(o, 3), "p0": np.round(a, 2).tolist(), "p1": np.round(b, 2).tolist()}
                          for c, _, o, a, b in keep]}
        return img, text, meta
    scene.restore()
    scene.appearance(rng)
    scene.set_wrist_camera(rng)
    scene.place_workpiece(rng, present=False)
    scene.arm_pose(rng, None, wrist=True)
    rgb = scene.buffers(scene.wrist)[0]
    return _photometric(rgb, rng), "", {"lines": []}


def _work(job):
    root, view, split, start, count, seed = job
    os.environ.setdefault("MUJOCO_GL", "egl")
    scene = Scene()
    gts = []
    fn = sample_top if view == "top" else sample_wrist
    for i in range(start, start + count):
        rng = np.random.default_rng([seed, hash(view) % 1000 if False else (0 if view == "top" else 1),
                                     {"train": 0, "val": 1, "test": 2}[split], i])
        img, text, meta = fn(scene, rng)
        name = f"{i:06d}"
        cv2.imwrite(os.path.join(root, view, "images", split, name + ".jpg"), img[:, :, ::-1],
                    [cv2.IMWRITE_JPEG_QUALITY, 92])
        with open(os.path.join(root, view, "labels", split, name + ".txt"), "w") as f:
            f.write(text)
        gts.append({"name": name, **meta})
    return gts


def write_yaml(root):
    abs_root = os.path.abspath(root)
    with open(os.path.join(root, "top", "data.yaml"), "w") as f:
        f.write(f"path: {abs_root}/top\ntrain: images/train\nval: images/val\ntest: images/test\n"
                "kpt_shape: [3, 3]\nflip_idx: [0, 1, 2]\nnames:\n  0: corner3\n")
    with open(os.path.join(root, "wrist", "data.yaml"), "w") as f:
        f.write(f"path: {abs_root}/wrist\ntrain: images/train\nval: images/val\ntest: images/test\n"
                "names:\n  0: line1\n  1: line2\n")


def preview(out, n, seed):
    os.makedirs(out, exist_ok=True)
    scene = Scene()
    cols, tiles = 4, {"top": [], "wrist": []}
    for i in range(n):
        rng = np.random.default_rng([seed, 0, i])
        img, _, meta = sample_top(scene, rng)
        v = img[:, :, ::-1].copy()
        if meta["kp"]:
            kp, fl = np.array(meta["kp"]), meta["v"]
            for a, b, c in ((0, 1, (60, 220, 60)), (1, 2, (255, 200, 40))):
                if fl[a] and fl[b]:
                    cv2.line(v, tuple(kp[a].astype(int)), tuple(kp[b].astype(int)), c, 2, cv2.LINE_AA)
            for p, f in zip(kp, fl):
                if f:
                    cv2.circle(v, tuple(p.astype(int)), 5, (255, 255, 255) if f == 2 else (0, 0, 255), 2, cv2.LINE_AA)
        tiles["top"].append(cv2.resize(v, (320, 240)))
        img, _, meta = sample_wrist(scene, rng)
        v = img[:, :, ::-1].copy()
        for ln in meta["lines"]:
            c = (60, 220, 60) if ln["cls"] == 0 else (255, 200, 40)
            cv2.line(v, tuple(np.array(ln["p0"]).astype(int)), tuple(np.array(ln["p1"]).astype(int)), c, 2, cv2.LINE_AA)
            cv2.putText(v, f"{ln['cls'] + 1} occ {ln['occluded']:.2f}", tuple(np.array(ln["p0"]).astype(int) + 6),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, c, 2, cv2.LINE_AA)
        tiles["wrist"].append(cv2.resize(v, (320, 240)))
    for k, t in tiles.items():
        rows = [np.hstack(t[i:i + cols] + [np.zeros_like(t[0])] * (cols - len(t[i:i + cols]))) for i in range(0, len(t), cols)]
        cv2.imwrite(os.path.join(out, f"preview_{k}.jpg"), np.vstack(rows))
    print(out, "torch_geoms", len(scene.torch_geoms), "arm_geoms", len(scene.arm_geoms))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--out", required=True)
    ap.add_argument("--train", type=int, default=6000)
    ap.add_argument("--val", type=int, default=600)
    ap.add_argument("--test", type=int, default=600)
    ap.add_argument("--workers", type=int, default=6)
    ap.add_argument("--seed", type=int, default=2026)
    ap.add_argument("--preview", type=int, default=0)
    a = ap.parse_args()
    if a.preview:
        preview(a.out, a.preview, a.seed)
        return
    jobs = []
    for view in ("top", "wrist"):
        for split, count in (("train", a.train), ("val", a.val), ("test", a.test)):
            os.makedirs(os.path.join(a.out, view, "images", split), exist_ok=True)
            os.makedirs(os.path.join(a.out, view, "labels", split), exist_ok=True)
            chunk = max(50, count // (a.workers * 4))
            jobs += [(a.out, view, split, s, min(chunk, count - s), a.seed) for s in range(0, count, chunk)]
    write_yaml(a.out)
    ctx = mp.get_context("spawn")
    results = {}
    with ctx.Pool(a.workers) as pool:
        for done, (job, gts) in enumerate(zip(jobs, pool.imap(_work, jobs)), 1):
            results.setdefault((job[1], job[2]), []).extend(gts)
            if done % 10 == 0 or done == len(jobs):
                print(f"{done}/{len(jobs)} 묶음", flush=True)
    for (view, split), gts in results.items():
        gts.sort(key=lambda g: g["name"])
        os.makedirs(os.path.join(a.out, view, "gt"), exist_ok=True)
        with open(os.path.join(a.out, view, "gt", split + ".jsonl"), "w") as f:
            f.writelines(json.dumps(g, ensure_ascii=False) + "\n" for g in gts)
        print(view, split, len(gts))


if __name__ == "__main__":
    main()
