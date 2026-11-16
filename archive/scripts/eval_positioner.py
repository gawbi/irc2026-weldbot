"""E58: 회전 포지셔너 원주 용접 시제품 — 팔 단독(로봇 쪽 반원) vs 포지셔너(360°+15° 겹침).
물리 시뮬(서보 모델·양자화·지연·중력 보상·외부 루프)로 실행, 증착점을 공작물 좌표로 되돌려 전체 원주 대비 평가.
유격 0/1° 두 조건. 결과: experiments/E58_positioner.json"""
import json, math, sys
sys.path.insert(0, ".")
import weldbot  # noqa
import numpy as np
from weldbot.scene import build_model, make_workpiece, HOME_Q
from weldbot.weld_planner import WeldParams, WeldPlanner
from weldbot.positioner import plan_positioner, full_circle_seam
from weldbot.sim import SimRobot
from weldbot.inspect import metrics

C = (0.27, 0.0)
FULL = np.asarray(full_circle_seam(*C).points)


def run(m, plan, theta=None, backlash_deg=0.0):
    sim = SimRobot(m, HOME_Q); sim.backlash = np.deg2rad(backlash_deg) * np.ones(6)
    pa = m.actuator("act_positioner").id if theta is not None else None
    jq = m.joint("positioner").qposadr[0] if theta is not None else None
    k_ = [0]
    orig = sim.step_cmd

    def step(q_cmd, g=0.0):
        if pa is not None:
            sim.d.ctrl[pa] = theta[min(k_[0], len(theta) - 1)]
        orig(q_cmd, g)
    sim.step_cmd = step
    so = plan.params.standoff_mm / 1000
    bead_local, dep_err = [], []

    def on_step(k, q):
        k_[0] = k + 1
        if plan.arc[k]:
            p, a = sim.tip()
            dep = p + so * a
            ax = plan.axis[k] / np.linalg.norm(plan.axis[k])
            dep_err.append(np.linalg.norm(dep - (plan.tip[k] + so * ax)) * 1000)
            th = sim.d.qpos[jq] if jq is not None else 0.0
            c, s = math.cos(-th), math.sin(-th)
            x, y = dep[0] - C[0], dep[1] - C[1]
            bead_local.append([C[0] + c * x - s * y, C[1] + s * x + c * y, dep[2]])
    sim.run_plan(plan, latency_steps=2, on_step=on_step)
    met = metrics(np.array(bead_local), FULL)
    de = np.array(dep_err)
    return {"coverage_full_circle_pct": met["coverage_pct"], "max_gap_mm": met["max_gap_mm"],
            "lateral_mm": met.get("lateral_mm"), "deposit_err_mm": {"mean": round(float(de.mean()), 2),
            "p95": round(float(np.percentile(de, 95)), 2), "max": round(float(de.max()), 2)}}


rows = []
wp = make_workpiece("circle", *C)
for weave in ["none", "zigzag"]:
    prm = dict(weave=weave, weave_amp_mm=2.0, weave_freq_hz=1.0)
    m0 = build_model(wp, save=False)
    base = WeldPlanner(m0, HOME_Q).plan(wp.seams, WeldParams(**prm))
    mp = build_model(wp, save=False, positioner=C)
    pos = plan_positioner(mp, C, WeldParams(**prm))
    for bl in [0.0, 1.0]:
        for name, m, plan, th in [("팔 단독(반원)", m0, base, None), ("포지셔너(360°)", mp, pos, pos.theta)]:
            r = run(m, plan, th, bl)
            wa = None
            row = dict(method=name, weave=weave, backlash_deg=bl, plan_s=round(float(plan.t[-1]), 1), **r)
            if plan is base:
                row["work_angle_note"] = [w for w in base.report.get("warnings", []) if "작업각" in w][:1]
            else:
                row["plan_report"] = pos.report
            rows.append(row)
            print(f"{name:14s} weave={weave:6s} 유격={bl}° | 원주 피복 {r['coverage_full_circle_pct']:5.1f}% 최대 공백 {r['max_gap_mm']:6.1f} mm"
                  f" | 증착 오차 {r['deposit_err_mm']['mean']:.2f}/{r['deposit_err_mm']['p95']:.2f}/{r['deposit_err_mm']['max']:.2f} mm"
                  f" | 횡편차 {(r['lateral_mm'] or {}).get('mean')} mm | 계획 {row['plan_s']} s", flush=True)
json.dump(rows, open("experiments/E58_positioner.json", "w"), ensure_ascii=False, indent=1)
