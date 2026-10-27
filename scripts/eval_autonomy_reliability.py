"""E59: 자율 모드 신뢰성 — 실기 Mock + 에이전트(OpenClaw 기본)로 공작물 4종을 번갈아 8회 투입, 임무마다 독립 검사.
사람 역할 = 공작물 설정(투입)만. 결과: experiments/E59_autonomy_reliability_<backend>.json"""
import json, sys, time
import httpx

BACKEND = sys.argv[1] if len(sys.argv) > 1 else "openclaw"
SEQ = ["fillet", "lap", "butt", "circle"] * 2
c = httpx.Client(base_url="http://127.0.0.1:8765", timeout=120)
c.post("/api/auto/stop"); c.post("/api/stop"); time.sleep(1); c.post("/api/real/disconnect")
c.post("/api/workpiece", json={"kind": "fillet"})
c.post("/api/real/connect", json={"bus": "mock"}); c.post("/api/real/reset_estop")
c.post("/api/home", params={"target": "real"}); time.sleep(5)
n0 = c.get("/api/auto/status").json()["missions"]
assert c.post("/api/auto/start", json={"loop": True, "target": "auto", "backend": BACKEND}).json()["ok"]
rows, t_all = [], time.time()
for i, kind in enumerate(SEQ):
    if i:   # 사람이 다음 공작물을 올려놓음(x0 약간씩 다르게)
        c.post("/api/workpiece", json={"kind": kind, "x0": 0.27 + 0.004 * ((i % 3) - 1)})
    t0 = time.time()
    while time.time() - t0 < 420:
        st = c.get("/api/auto/status").json()
        if st["missions"] >= n0 + i + 1 and st["state"] == "watching":
            break
        time.sleep(2)
    m = st.get("last") or {}
    insp = c.post("/api/inspect", params={"vlm": 0}).json()
    lp = (c.get("/api/status").json())
    row = {"i": i + 1, "kind": kind, "wall_s": m.get("wall_s"), "target": m.get("target"), "error": m.get("error"),
           "verdict": insp.get("verdict"), "coverage_pct": insp.get("coverage_pct"),
           "track_mm": (insp.get("track_mm") or {}).get("mean"), "real_estop": lp["real"].get("estop"),
           "reply_head": (m.get("reply") or "")[:160]}
    rows.append(row)
    print(json.dumps({k: row[k] for k in ("i", "kind", "wall_s", "target", "verdict", "coverage_pct", "track_mm", "error")}, ensure_ascii=False), flush=True)
c.post("/api/auto/stop")
while c.get("/api/auto/status").json()["state"] != "idle":
    time.sleep(1)
c.post("/api/real/disconnect"); c.post("/api/workpiece", json={"kind": "fillet"})
ok = sum(r["verdict"] == "pass" and r["target"] == "real" and not r["error"] for r in rows)
summ = {"backend": BACKEND, "pass_real": f"{ok}/{len(rows)}", "total_min": round((time.time() - t_all) / 60, 1),
        "wall_s_mean": round(sum(r["wall_s"] or 0 for r in rows) / len(rows), 1)}
print(summ)
json.dump({"summary": summ, "rows": rows}, open(f"experiments/E59_autonomy_reliability_{BACKEND}.json", "w"), ensure_ascii=False, indent=1)
