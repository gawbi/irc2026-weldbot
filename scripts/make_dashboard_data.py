"""강건성 대시보드용 데이터셋(CSV)을 실험 원본에서 생성 → experiments/dashboard/*.csv"""
import csv, glob, json, os, sys
sys.path.insert(0, ".")
OUT = "experiments/dashboard"
os.makedirs(OUT, exist_ok=True)


def write(name, rows, cols):
    with open(f"{OUT}/{name}.csv", "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=cols); w.writeheader()
        for r in rows:
            w.writerow({c: r.get(c, "") for c in cols})
    print(name, len(rows))


KO = {"fillet": "T-필릿", "lap": "겹치기", "butt": "맞대기", "circle": "원형 보스"}
e60 = [json.loads(l) for l in open("experiments/E60_robustness.jsonl")]
e60b = [json.loads(l) for l in open("experiments/E60e_robustness.jsonl")]   # 개선 후 = E60e(계획기 개선 + 방향 반전 재시도 + 공식 손목 카메라 마운트, 판정은 E60d 와 동일)

# 1) 작업 영역: 공작물 × x0 × y0 (yaw 5개 합산) — 개선 전/후
rows = []
for kind in ["fillet", "lap", "butt", "circle"]:
    for x0 in [0.22, 0.26, 0.30, 0.34]:
        for y0 in [-0.08, -0.04, 0.0, 0.04, 0.08]:
            a = [r for r in e60 if r["grid"] == "workspace" and r["kind"] == kind and r["x0"] == x0 and r["y0"] == y0]
            b = [r for r in e60b if r["grid"] == "workspace" and r["kind"] == kind and r["x0"] == x0 and r["y0"] == y0]
            rows.append({"joint": KO[kind], "x0_mm": int(round(x0 * 1000)), "y0_mm": int(round(y0 * 1000)), "cases": len(a),
                         "pass_before": sum(r["verified"] for r in a), "pass_after": sum(r["verified"] for r in b) if b else ""})
write("workspace", rows, ["joint", "x0_mm", "y0_mm", "cases", "pass_before", "pass_after"])

# 2) 공구별
from weldbot.tools import load_tools  # noqa: E402
tools = load_tools()["tools"]
rows = []
for name, t in tools.items():
    a = [r for r in e60 if r["grid"] == "tools" and r["tool"] == name]
    b = [r for r in e60b if r["grid"] == "tools" and r["tool"] == name]
    dep = [r["deposit_mean"] for r in (b or a) if r["verified"] and r.get("deposit_mean") is not None]
    rows.append({"tool": t["label"], "length_mm": int(round(t["length"] * 1000)), "cases": len(a),
                 "pass_before": sum(r["verified"] for r in a), "pass_after": sum(r["verified"] for r in b) if b else "",
                 "deposit_mean_mm": round(sum(dep) / len(dep), 3) if dep else ""})
write("tools", rows, ["tool", "length_mm", "cases", "pass_before", "pass_after", "deposit_mean_mm"])

# 3) 재학습 필요성: ACT v6 vs 계획기 (+ 공구별 재학습 E61b, + 공구 길이 조건부 한 정책 E69: 135·150·170 mm 로 학습)
E69_SEEN = {"mock_torch", "mig_mini", "smaw_26"}


def multitool(name):
    p = f"experiments/E69_multitool_{name}.json"
    if not os.path.exists(p):
        return {"multitool_coverage_pct": "", "multitool_success": "", "multitool_seen": ""}
    s_ = json.load(open(p))["summary"]
    return {"multitool_coverage_pct": round(s_["coverage_mean"] * 100, 1), "multitool_success": round(s_["success_rate(cov>=0.8)"] * 10),
            "multitool_seen": "학습에 포함" if name in E69_SEEN else "처음 보는 길이"}
rows = []
for name in ["mock_torch", "mig_mini", "smaw_26", "smaw_32"]:
    act = json.load(open(f"experiments/E61_act_v6_{name}.json"))["summary"]
    exp = json.load(open(f"experiments/E61_expert_{name}.json"))["summary"]
    re = f"experiments/E61b_act_{name}.json"
    rt = json.load(open(re))["summary"] if os.path.exists(re) else None
    rows.append({"tool": tools[name]["label"], "length_mm": int(round(tools[name]["length"] * 1000)),
                 "act_coverage_pct": round(act["coverage_mean"] * 100, 1), "act_success": round(act["success_rate(cov>=0.8)"] * 10),
                 "planner_coverage_pct": round(exp["coverage_mean"] * 100, 1), "planner_success": round(exp["success_rate(cov>=0.8)"] * 10),
                 "retrained_coverage_pct": round(rt["coverage_mean"] * 100, 1) if rt else "",
                 "retrained_success": round(rt["success_rate(cov>=0.8)"] * 10) if rt else "",
                 **multitool(name)})
write("retrain", rows, ["tool", "length_mm", "act_coverage_pct", "act_success", "planner_coverage_pct", "planner_success",
                        "retrained_coverage_pct", "retrained_success", "multitool_coverage_pct", "multitool_success", "multitool_seen"])

# 4) 손목 카메라 장착(작업 영역 30 계획): 그리퍼 모터 아래 구멍에서의 일반 브래킷 탐색(E62c) + 공식 마운트(E62d)
m = json.load(open("experiments/E62c_wristcam_gripper_mount_ws.json"))
rows = [{"bracket": f"{r['dir_deg']}° · {r['up_mm']} mm" + (f" · 후퇴 {r['back_mm']}" if r["back_mm"] else ""), "dir_deg": r["dir_deg"],
         "up_mm": r["up_mm"], "back_mm": r["back_mm"], "collide_plans": r["collide_plans"], "plans": r["plans"],
         "weld_point_visible_pct": round(r["tip_vis"] * 100), "ahead_visible_pct": round(r["ahead_vis"] * 100)} for r in m]
o = json.load(open("experiments/E62d_wristcam_official_mount.json"))
rows.append({"bracket": "공식 SO-101 마운트", "dir_deg": "", "up_mm": "", "back_mm": "", "collide_plans": o["collide_plans"], "plans": o["plans"],
             "weld_point_visible_pct": round(o["tip_vis"] * 100), "ahead_visible_pct": round(o["ahead_vis"] * 100)})
write("wristcam_mount", rows, ["bracket", "dir_deg", "up_mm", "back_mm", "collide_plans", "plans", "weld_point_visible_pct", "ahead_visible_pct"])

# 5) 손목 스캔(손-눈 보정·규칙 CV·모델 정합·VLM)
h = json.load(open("experiments/E63_handeye_s0.json"))
rows = []
for i, r in enumerate(h["scan"]):
    if not r.get("scan_pose"):
        continue
    v = r.get("vlm"); pick = v
    if v in ("lap", "butt") and r.get("alt_kind"):
        sc = {r["kind"]: r["model_score"], r["alt_kind"]: r["alt_score"]}
        other = "butt" if v == "lap" else "lap"
        pick = other if sc.get(other, 0) > sc.get(v, 0) + 0.01 else v
    rows.append({"case": f"{KO[r['kind']]} {i % 4 + 1}", "joint": KO[r["kind"]], "rule_cv_uncalibrated_mm": r.get("nominal") if r.get("nominal") is not None else "검출 실패",
                 "rule_cv_mm": r.get("calibrated") if r.get("calibrated") is not None else "검출 실패", "model_match_mm": r.get("model_based"),
                 "vlm_raw_ok": "✓" if r.get("vlm_raw_ok") else "✗", "vlm_upright_ok": "✓" if r.get("vlm_ok") else "✗",
                 "fused_ok": "✓" if pick == r["kind"] else "✗"})
write("wrist_scan", rows, ["case", "joint", "rule_cv_uncalibrated_mm", "rule_cv_mm", "model_match_mm", "vlm_raw_ok", "vlm_upright_ok", "fused_ok"])
c = h["calib"]
write("handeye", [{"stage": "설계값(보정 전)", "pos_mm": c["nominal_vs_true(mm,deg)"][0], "rot_deg": c["nominal_vs_true(mm,deg)"][1]},
                  {"stage": "손-눈 보정 후", "pos_mm": c["calibrated_vs_true(mm,deg)"][0], "rot_deg": c["calibrated_vs_true(mm,deg)"][1]}],
      ["stage", "pos_mm", "rot_deg"])

# 5b) 손-눈 보정을 건너뛰면(E72): 장착 오차 수준별 용접선 위치 오차
if os.path.exists("experiments/E72_handeye_sensitivity.json"):
    e72 = json.load(open("experiments/E72_handeye_sensitivity.json"))
    LV = [("ideal", "장착 오차 없음"), ("calibrated", "손-눈 보정 후"), ("uncalibrated", "보정 안 함(설계값)"), ("large", "큰 오장착")]
    rows = []
    for k, name in LV:
        rr = [r for r in e72 if r["level"] == k]
        rows.append({"level": name, "mount_err": f"{rr[0]['dp_mm']:g} mm · {rr[0]['dtheta_deg']:g}°",
                     "seam_err_mean_mm": round(sum(r["err_mean_mm"] for r in rr) / len(rr), 2),
                     "seam_err_max_mm": max(r["err_max_mm"] for r in rr),
                     "score_mean": round(sum(r["score"] for r in rr) / len(rr), 3), "n": len(rr)})
    write("handeye_skip", rows, ["level", "mount_err", "seam_err_mean_mm", "seam_err_max_mm", "score_mean", "n"])

# 6) 서버 종단간(E66b): 손목 스캔 → 계획 → 실행, 비드 vs 실제 용접선
write("e2e", [{"actual": "겹치기 (278, −12 mm, 6°)", "scan_s": 15.0, "type": "겹치기 ✓ (VLM)", "coverage_pct": 100.0, "lateral_mm": 0.08},
              {"actual": "필릿 (275, 15 mm, −7°)", "scan_s": 11.1, "type": "필릿 ✓ (VLM)", "coverage_pct": 100.0, "lateral_mm": 0.22},
              {"actual": "원형 (262, −6 mm)", "scan_s": 8.3, "type": "원형 ✓ (VLM)", "coverage_pct": 100.0, "lateral_mm": 0.21},
              {"actual": "맞대기 (280, 12 mm, 8°)", "scan_s": 14.4, "type": "맞대기 ✓ (VLM 오판 → 정합 판별)", "coverage_pct": 100.0, "lateral_mm": 0.22}],
      ["actual", "scan_s", "type", "coverage_pct", "lateral_mm"])

# 7) 손목 카메라 전용 자율 감시(E67): 임무마다 실제 용접선 대비
rows = []
for be, label in (("builtin", "내장 에이전트"), ("openclaw", "OpenClaw")):
    f = f"experiments/E67_autonomy_wrist_{be}.json"
    if not os.path.exists(f):
        continue
    d = json.load(open(f))
    names = ["필릿 올림", "겹치기로 교체", "치운 뒤 같은 겹치기 재투입"]
    for i, m in enumerate(d["missions"]):
        rows.append({"step": f"{label} · {names[i] if i < len(names) else i + 1}", "agent": label,
                     "coverage_vs_truth_pct": m.get("coverage_vs_truth"), "lateral_vs_truth_mm": m.get("lateral_vs_truth"),
                     "mission_s": m.get("mission_s")})
write("autonomy_wrist", rows, ["step", "agent", "coverage_vs_truth_pct", "lateral_vs_truth_mm", "mission_s"])

# 8) 받침대 높이 × 용접봉(E68)
if os.path.exists("experiments/E68_riser.jsonl"):
    rr = [json.loads(l) for l in open("experiments/E68_riser.jsonl")]
    rows = []
    for name in ["mock_torch", "smaw_32", "smaw_40_long"]:
        for h in [0.0, 0.03, 0.06, 0.09]:
            sub = [r for r in rr if r["tool"] == name and r["h"] == h]
            if sub:
                rows.append({"key": f"{tools[name]['label']} · {int(h * 1000)} mm", "tool": tools[name]["label"],
                             "length_mm": int(round(tools[name]["length"] * 1000)), "riser_mm": int(round(h * 1000)),
                             "cases": len(sub), "passed": sum(r["verified"] for r in sub)})
    write("riser", rows, ["key", "tool", "length_mm", "riser_mm", "cases", "passed"])

# 9) 손목 인식 영상 교란 강건성(E70)
if os.path.exists("experiments/E70_wrist_robust.json"):
    rr = json.load(open("experiments/E70_wrist_robust.json"))
    names = {"clean": "깨끗함", "noise8": "잡음 σ8", "noise16": "잡음 σ16", "dark-35%": "어둡게 −35%", "bright+30%": "밝게 +30%",
             "blur5": "흐림 5 px", "jpeg30": "JPEG q30"}
    rows = []
    for k, label in names.items():
        sub = [r for r in rr if r["pert"] == k]; e = [r["err_mm"] for r in sub if r["err_mm"] is not None]
        rows.append({"condition": label, "type_ok": sum(r["type_ok"] for r in sub), "cases": len(sub),
                     "err_mean_mm": round(sum(e) / len(e), 2), "err_max_mm": round(max(e), 2)})
    write("wrist_robust", rows, ["condition", "type_ok", "cases", "err_mean_mm", "err_max_mm"])

# 9) 반복 학습 제어(ILC, E73): 공작물 × 백래시 × 패스별 토치 끝 오차
if os.path.exists("experiments/E73_ilc.json"):
    KO2 = {"fillet": "필릿", "lap": "겹치기", "circle": "원형 보스", "butt": "맞대기"}
    rows = []
    for r in json.load(open("experiments/E73_ilc.json")):
        for h in r["history"]:
            rows.append({"series": f"{KO2[r['kind']]} · 백래시 {r['backlash_deg']}°", "kind": KO2[r["kind"]], "backlash_deg": r["backlash_deg"],
                         "pass": h["pass"], "tip_err_mean_mm": h["tip_err_mean_mm"], "tip_err_max_mm": h["tip_err_max_mm"],
                         "adopted": "채택" if h.get("best") else ""})
    write("ilc", rows, ["series", "kind", "backlash_deg", "pass", "tip_err_mean_mm", "tip_err_max_mm", "adopted"])

# 10) 여러 판 배치(E74): 배치 탐색 통과 수 + 기본 4판 용접 순서 비교
if os.path.exists("experiments/E74_layout.json"):
    e74 = json.load(open("experiments/E74_layout.json"))
    write("layout_search", [{"plates": f"{s['plates']}판", "candidates": s["candidates"], "passed": s["passed"]} for s in e74["search"]],
          ["plates", "candidates", "passed"])
    write("layout_seq", [{"order": r["order"], "welds": r["welds"], "air_travel_mm": r["air_travel_mm"], "duration_s": r["duration_s"],
                          "deposit_mean_mm": r["deposit_mean_mm"]} for r in e74["sequence"]],
          ["order", "welds", "air_travel_mm", "duration_s", "deposit_mean_mm"])
