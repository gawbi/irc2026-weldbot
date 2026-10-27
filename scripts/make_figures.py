"""보고서용 그림 생성 → docs/figures/*.jpg (실제 시뮬레이션 렌더)."""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import weldbot  # noqa: F401
import cv2
import mujoco
import numpy as np

from weldbot.render import CamRenderer, camera_matrices
from weldbot.scene import HOME_Q, build_model, make_workpiece
from weldbot.sim import SimRobot
from weldbot.vision import detect_seams
from weldbot.weld_planner import WeldParams, WeldPlanner

OUT = "docs/figures"
os.makedirs(OUT, exist_ok=True)
SCAN_Q = [1.5, 0.0, 0.8, -1.0, 0, 0, 0]


def save(name, img, q=88):
    cv2.imwrite(f"{OUT}/{name}.jpg", img[:, :, ::-1], [cv2.IMWRITE_JPEG_QUALITY, q])


def free_cam(lookat=(0.27, 0.0, 0.02), dist=0.50, az=35, el=-28):
    c = mujoco.MjvCamera()
    c.type = mujoco.mjtCamera.mjCAMERA_FREE
    c.lookat[:] = lookat
    c.distance, c.azimuth, c.elevation = dist, az, el
    return c


def weld_scene(kind, weave, frac=0.6, cam=None, W=960, H=720, name=None):
    """계획 → 물리 시뮬 실행을 frac 지점까지 → 그 순간 장면 + 증착된 비드."""
    wp = make_workpiece(kind)
    m = build_model(wp, save=False)
    plan = WeldPlanner(m, HOME_Q).plan(wp.seams, WeldParams(weave=weave))
    sim = SimRobot(m, HOME_Q)
    weld_idx = [i for i, p in enumerate(plan.phase) if p == "weld"]
    stop = weld_idx[int(len(weld_idx) * frac)]
    bead = []
    integ = np.zeros(6)
    sim.reset(list(plan.q[0]) + [0.0])
    for k in range(stop):
        q = plan.q[k]
        integ = np.clip(integ + 3.0 * (q - sim.q[:6]) * 0.02, -0.15, 0.15)
        sim.step_cmd(q + sim.gravity_offset(q) + integ)
        if plan.arc[k]:
            p, a = sim.tip()
            bead.append(p + 0.012 * a)
    r = CamRenderer(m, W, H)
    img = r.render(sim.d, cam if cam is not None else free_cam(), extra_points=bead[::2], point_rgba=(1.0, 0.55, 0.1, 1), point_size=0.0022)
    r.close()
    save(name or f"weld_{kind}_{weave}", img)
    return plan


if __name__ == "__main__":
    weld_scene("fillet", "zigzag", 0.65, name="hero_fillet_weld")
    weld_scene("circle", "none", 0.7, name="weld_circle")
    weld_scene("lap", "triangle", 0.5, name="weld_lap")
    weld_scene("fillet", "none", 0.5, cam="wrist_cam", W=640, H=480, name="wrist_view")
    # 공작물 4종 + 비전 검출
    for kind in ["fillet", "butt", "lap", "circle"]:
        wp = make_workpiece(kind, yaw_deg=8 if kind != "circle" else 0)
        m = build_model(wp, save=False)
        d = mujoco.MjData(m)
        d.qpos[:7] = SCAN_Q
        mujoco.mj_forward(m, d)
        r = CamRenderer(m, 640, 480)
        img = r.render(d, "top_cam")
        K, R, t = camera_matrices(m, d, "top_cam", 640, 480)
        seams, info, dbg = detect_seams(img, K, R, t)
        # 검출 영역 중심으로 잘라서 저장
        save(f"vision_{kind}", dbg[120:360, 180:460])
        save(f"workpiece_{kind}", r.render(d, free_cam(dist=0.26, az=200, el=-35)))   # 팔은 스캔 자세(시야 밖)
        r.close()
    print("figures →", OUT, sorted(os.listdir(OUT)))
