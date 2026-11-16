"""정책 롤아웃 진단: 증착점의 용접선 대비 (진행 s, 횡 lat, 높이 dz) 분포 + 전문가 기준선(같은 지표)."""
import json, os, sys
sys.path.insert(0, os.getcwd())
import weldbot  # noqa
import numpy as np, torch, mujoco
from weldbot.scene import HOME_Q, build_model, make_workpiece
from weldbot.sim import SimRobot
from weldbot.weld_planner import DT, WeldParams, WeldPlanner
from weldbot.render import CamRenderer
from scripts.eval_policy import seam_metrics, TASK

def decompose(dep, seam):
    a, b = np.array(seam[0]), np.array(seam[-1]); L = np.linalg.norm(b - a); t = (b - a) / L
    v = np.array(dep) - a; s = v @ t; r = v - np.outer(s, t)
    return s, r[:, :2] @ np.array([-t[1], t[0]]), r[:, 2]

pose = dict(x0=0.2734, y0=-0.0070, yaw_deg=2.40)
wp = make_workpiece("fillet", **pose); m = build_model(wp, save=False)
# 전문가(계획) 25 fps 홀드 재생 — 정책과 같은 제어 조건
plan = WeldPlanner(m, HOME_Q).plan(wp.seams, WeldParams(travel_speed_mm_s=10))
sim = SimRobot(m, HOME_Q); integ = np.zeros(6); dep = []
for k in range(0, len(plan.q), 2):
    q = plan.q[min(k + 2, len(plan.q) - 1)]
    for _ in range(2):
        integ = np.clip(integ + 3.0 * (q - sim.q[:6]) * DT, -0.15, 0.15); sim.step_cmd(q + sim.gravity_offset(q) + integ)
    p, a = sim.tip(); dep.append(p + 0.012 * a)
print("EXPERT", seam_metrics(dep, wp.seams[0].points))
if len(sys.argv) > 1:
    from lerobot.policies.act.modeling_act import ACTPolicy
    from lerobot.policies.factory import make_pre_post_processors
    pol = ACTPolicy.from_pretrained(sys.argv[1]).to("cuda").eval(); pre, post = make_pre_post_processors(pol.config, pretrained_path=sys.argv[1])
    if len(sys.argv) > 2:   # 추론 설정 바꾸기: 청크 개루프 실행 n 스텝(시간적 앙상블 끔)
        pol.config.temporal_ensemble_coeff = None; pol.config.n_action_steps = int(sys.argv[2])
    sim = SimRobot(m, HOME_Q); cam = CamRenderer(m, 160, 128); pol.reset(); integ = np.zeros(6); dep = []; qs = []
    for f in range(420):
        obs = {"observation.state": torch.tensor(sim.q, dtype=torch.float32)[None],
               "observation.images.front": torch.from_numpy(cam.render(sim.d, "demo_cam")).permute(2, 0, 1)[None].float() / 255,
               "observation.images.wrist": torch.from_numpy(cam.render(sim.d, "wrist_cam")).permute(2, 0, 1)[None].float() / 255, "task": [TASK]}
        with torch.inference_mode(): act = post(pol.select_action(pre(obs)))
        q = act[0].cpu().numpy()[:6].astype(float); qs.append(q)
        for _ in range(2):
            integ = np.clip(integ + 3.0 * (q - sim.q[:6]) * DT, -0.15, 0.15); sim.step_cmd(q + sim.gravity_offset(q) + integ)
        p, a = sim.tip(); dep.append(p + 0.012 * a)
    print("POLICY", seam_metrics(dep, wp.seams[0].points))
    s, lat, dz = decompose(dep, wp.seams[0].points)
    near = (s > -0.01) & (s < 0.11) & (np.abs(lat) < 0.02) & (np.abs(dz) < 0.02)
    print("near-seam frames", near.sum(), "lat mm mean", np.round(lat[near].mean() * 1000, 2) if near.any() else None,
          "dz mm mean", np.round(dz[near].mean() * 1000, 2) if near.any() else None, "s range", np.round([s[near].min(), s[near].max()], 3) if near.any() else None)
    # 전문가 궤적과 관절 차이
    e_q = plan.q[::2][:420]; n = min(len(e_q), len(qs))
    print("joint RMS err vs expert (deg)", np.round(np.rad2deg(np.sqrt(np.mean((np.array(qs[:n]) - e_q[:n]) ** 2, axis=0))), 2))
