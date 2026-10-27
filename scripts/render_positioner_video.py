"""E58 포지셔너 원주 용접 시뮬 영상(발표용): 물리 시뮬 실행 + 비드(공작물에 붙어 함께 회전) → docs/media/positioner_360.mp4 (2배속)."""
import math, os, subprocess, sys
sys.path.insert(0, ".")
import weldbot  # noqa
import numpy as np, cv2
from weldbot.scene import build_model, make_workpiece, HOME_Q
from weldbot.weld_planner import WeldParams
from weldbot.positioner import plan_positioner
from weldbot.render import CamRenderer
from weldbot.sim import SimRobot

C = (0.27, 0.0)
m = build_model(make_workpiece("circle", *C), save=False, positioner=C)
plan = plan_positioner(m, C, WeldParams())
sim = SimRobot(m, HOME_Q)
pa, jq = m.actuator("act_positioner").id, m.joint("positioner").qposadr[0]
cam = CamRenderer(m, 960, 720)
tmp = "/tmp/pos360_frames"; os.makedirs(tmp, exist_ok=True)
for f in os.listdir(tmp):
    os.remove(os.path.join(tmp, f))
so = plan.params.standoff_mm / 1000
bead_local, k_, nfr = [], [0], [0]
orig = sim.step_cmd


def step(q_cmd, g=0.0):
    sim.d.ctrl[pa] = plan.theta[min(k_[0], len(plan.theta) - 1)]
    orig(q_cmd, g)
sim.step_cmd = step


def rot(p, th):
    c, s = math.cos(th), math.sin(th); x, y = p[0] - C[0], p[1] - C[1]
    return [C[0] + c * x - s * y, C[1] + s * x + c * y, p[2]]


def on_step(k, q):
    k_[0] = k + 1
    th = sim.d.qpos[jq]
    if plan.arc[k]:
        p, a = sim.tip(); bead_local.append(rot(p + so * a, -th))
    if k % 5 == 0:
        pts = [rot(b, th) for b in bead_local[::4]]
        img = cam.render(sim.d, "demo_cam", extra_points=pts[-900:], point_size=0.0018)
        txt = f"{plan.phase[k]}  turntable {math.degrees(th):5.0f} deg"
        cv2.putText(img, txt, (24, 44), cv2.FONT_HERSHEY_SIMPLEX, 1.0, (255, 255, 255), 2, cv2.LINE_AA)
        cv2.imwrite(f"{tmp}/f{nfr[0]:05d}.png", img[:, :, ::-1]); nfr[0] += 1

sim.run_plan(plan, latency_steps=2, on_step=on_step)
out = "docs/media/positioner_360.mp4"
subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-framerate", "20", "-i", f"{tmp}/f%05d.png", "-c:v", "libx264",
                "-pix_fmt", "yuv420p", "-crf", "26", out], check=True)
print(out, nfr[0], "frames")
