"""E78: 공개 자료 기반 서보 가정으로 계획·추종 정확도 재평가(실물 없음).
백래시: 0(이상) · 0.5°(Feetech 데이터시트 ≤0.5°) · 0.62°(Robo9 무부하) · 0.87°(Robo9 다이얼 게이지) · 1.30°(Robo9 부하)
서보 토크: 2.94 N·m(STS3215 12 V C018/C047, SO-101 Pro) · 1.91 N·m(7.4 V C001, 표준 SO-101 팔로워)
조건: 실물 STS3215 와 같은 출력축 엔코더 + 외부 적분 루프(outer_ki=3), 지연 2 스텝.
지표: 증착 오차(계획 증착점 대비) 평균·p95·최대, 추종 최대, 시뮬 검증 통과(추종 < 3 mm & 증착 평균 < 1.5 mm),
      관절 토크 포화율(구동 토크/한계 최대).  결과: experiments/E78_servo_literature.json"""
import json, sys
from multiprocessing import Pool
sys.path.insert(0, ".")
import weldbot  # noqa
import numpy as np

CASES = [("fillet", "none"), ("fillet", "zigzag"), ("lap", "none"), ("butt", "none"), ("circle", "none")]
B_DEG = [0.0, 0.5, 0.62, 0.87, 1.30]
FORCES = [2.94, 1.91]


def job(args):
    kind, weave, bdeg, force = args
    from weldbot.scene import HOME_Q, SERVO, build_model, make_workpiece
    from weldbot.sim import SimRobot
    from weldbot.weld_planner import WeldParams, WeldPlanner
    servo = {**SERVO, "force": force}
    wp = make_workpiece(kind)
    m = build_model(wp, servo=servo, save=False, wristcam=False)
    plan = WeldPlanner(m, HOME_Q).plan(wp.seams, WeldParams(weave=weave))
    sim = SimRobot(m, HOME_Q, servo=servo); sim.backlash = np.deg2rad(bdeg) * np.ones(6)
    sat = [0.0]

    def on_step(k, q):
        sat[0] = max(sat[0], float(np.max(np.abs(sim.d.actuator_force[:6])) / force))
    r = sim.run_plan(plan, seam_pts=np.vstack([s.points for s in wp.seams]), latency_steps=2, outer_ki=3.0, on_step=on_step)
    dep = r["deposit_err_mm"]; tr = r["track_err_mm"]
    return dict(kind=kind, weave=weave, backlash_deg=bdeg, force_nm=force, deposit=dep, track_max=tr["weld_max"],
                verified=bool(plan.report["ok"] and tr["weld_max"] < 3.0 and dep["mean"] < 1.5), torque_sat=round(sat[0], 3))


if __name__ == "__main__":
    jobs = [(k, w, b, f) for f in FORCES for b in B_DEG for k, w in CASES]
    with Pool(10) as p:
        rows = p.map(job, jobs)
    json.dump(rows, open("experiments/E78_servo_literature.json", "w"), ensure_ascii=False, indent=1)
    for f in FORCES:
        print(f"\n== 토크 한계 {f} N·m")
        print("백래시°  " + "  ".join(f"{k}/{w}"[:12].ljust(12) for k, w in CASES) + "   통과  토크최대")
        for b in B_DEG:
            rr = [r for r in rows if r["force_nm"] == f and r["backlash_deg"] == b]
            print(f"{b:5.2f}   " + "  ".join(f"{r['deposit']['mean']:.2f}/{r['deposit']['max']:.2f}".ljust(12) for r in rr)
                  + f"   {sum(r['verified'] for r in rr)}/{len(rr)}   {max(r['torque_sat'] for r in rr):.2f}")
