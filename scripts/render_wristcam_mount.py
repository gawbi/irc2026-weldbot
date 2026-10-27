"""E62d 손목 카메라 장착 모습(그리퍼 모터 아래 구멍 2개 + 공식 SO-101 Hex-Nut 마운트, 주황) + 용접 중 손목 카메라 시야 → docs/figures/wristcam_mount.png"""
import sys
sys.path.insert(0, ".")
import weldbot  # noqa
import numpy as np, mujoco, cv2
from weldbot.scene import build_model, make_workpiece, HOME_Q
from weldbot.weld_planner import WeldPlanner, WeldParams
from weldbot.render import CamRenderer
W, H = 480, 360
wp = make_workpiece("fillet"); m = build_model(wp, save=False)
plan = WeldPlanner(m, HOME_Q).plan(wp.seams, WeldParams())
w = [i for i, p in enumerate(plan.phase) if p == "weld"]; k = w[len(w) // 2]
d = mujoco.MjData(m); d.qpos[:6] = plan.q[k]; mujoco.mj_forward(m, d)
view = CamRenderer(m, W, H).render(d, "wrist_cam_real")
m.geom_rgba[m.geom("wrist_cam_body").id] = [0.95, 0.35, 0.1, 1]; m.geom_rgba[m.geom("wrist_cam_bracket").id] = [0.95, 0.6, 0.1, 1]
r = mujoco.Renderer(m, H, W)
tiles = []
for az, el, txt in [(290, -30, "mount: gripper-motor holes + SO-101 hex-nut mount"), (200, -20, "rear view (camera = orange)")]:
    cam = mujoco.MjvCamera(); cam.lookat[:] = d.xpos[m.body("wrist_yaw_link").id]; cam.distance = 0.32; cam.azimuth = az; cam.elevation = el
    r.update_scene(d, cam); img = r.render().copy()
    cv2.putText(img, txt, (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 2); tiles.append(img)
cv2.putText(view, "wrist camera view (welding T-fillet)", (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 0), 2)
cv2.imwrite("docs/figures/wristcam_mount.png", np.hstack(tiles + [view])[:, :, ::-1])
print("saved")
