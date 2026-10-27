"""E67: 손목 카메라만 있는 구성의 자율 감시 — 감시 자세에서 손목 영상으로 새 공작물 감지 → 임무(손목 스캔 → 트윈 동기화 →
계획 → 실행 → 검사). '실제' 장면 = WELDBOT_SIM_TRUTH_FILE(실행 중 교체). 별도 서버(:8766, 내장 에이전트).
빈 지그 → 필릿 → 유지 → 겹치기로 교체 → 치움 → 같은 겹치기 재투입. 임무마다 비드를 '실제' 용접선과 비교."""
import json, os, subprocess, sys, time
sys.path.insert(0, ".")
import httpx
import numpy as np
from weldbot.scene import make_workpiece
from weldbot.inspect import metrics

PORT = int(os.environ.get("E67_PORT", "8766"))
BACKEND = sys.argv[1] if len(sys.argv) > 1 else "builtin"
TRUTH = os.path.abspath("experiments/E67_truth.json")


def put(kind=None, **kw):
    tmp = TRUTH + ".tmp"; json.dump({"kind": kind, **kw}, open(tmp, "w")); os.replace(tmp, TRUTH)
    print("put", kind, round(time.time(), 1), flush=True)


put(None)
env = {**os.environ, "PORT": str(PORT), "WELDBOT_API": f"http://127.0.0.1:{PORT}", "WELDBOT_SCAN": "wrist",
       "WELDBOT_SIM_TRUTH_FILE": TRUTH, "OPENBLAS_NUM_THREADS": "1",
       "WELDBOT_DEBUG_DIR": os.environ.get("WELDBOT_DEBUG_DIR", "")}
srv = subprocess.Popen(["bash", "scripts/run_server.sh"], env=env, stdout=open("experiments/E67_server.log", "w"),
                       stderr=subprocess.STDOUT, start_new_session=True)
c = httpx.Client(base_url=f"http://127.0.0.1:{PORT}", timeout=200)
t0, timeline, results = time.time(), [], []
try:
    for _ in range(60):
        try:
            c.get("/api/status"); break
        except Exception:
            time.sleep(1)

    def note(m):
        timeline.append((round(time.time() - t0, 1), m)); print(timeline[-1], flush=True)

    def missions():
        return c.get("/api/auto/status").json()["missions"]

    def wait_mission(n, timeout=420):
        t = time.time()
        while time.time() - t < timeout:
            st = c.get("/api/auto/status").json()
            if st["missions"] >= n and st["state"] == "watching":
                return st["last"]
            time.sleep(2)

    def judge(truth, m):
        bead = np.array(c.get("/api/bead").json()["points"] or [])
        tw = make_workpiece(truth["kind"], truth["x0"], truth["y0"], truth["yaw_deg"]).seams[0].points
        mt = metrics(bead, tw) if len(bead) else {"coverage_pct": 0}
        st = c.get("/api/status").json()["workpiece"]["kind"]
        r = {"truth": truth, "twin": st, "mission_s": m.get("wall_s") if m else None, "error": m.get("error") if m else "timeout",
             "coverage_vs_truth": mt.get("coverage_pct"), "lateral_vs_truth": (mt.get("lateral_mm") or {}).get("mean")}
        seam = c.get("/api/model").json()["workpiece"]["seams"][0]["points"]
        r["twin_seam_mid"] = np.round(np.mean(np.array(seam)[:, :2], axis=0), 4).tolist()
        r["bead_n"] = int(len(bead))
        r["events"] = [e["msg"][:120] for e in c.get("/api/status").json()["events"][-14:]]
        results.append(r); note(f"  → 트윈 {st} 중점 {r['twin_seam_mid']}, 비드 {r['bead_n']}점, 실제 대비 피복 {r['coverage_vs_truth']}%, 횡 {r['lateral_vs_truth']} mm")

    c.post("/api/workpiece", json={"kind": "fillet"})
    print(c.post("/api/auto/start", json={"loop": True, "target": "sim", "backend": BACKEND}).json())
    time.sleep(20)
    st0 = c.get("/api/auto/status").json()
    empty_ok = st0["missions"] == 0 and st0["state"] == "watching"      # 진행 중 임무도 실패로 센다
    note(f"빈 지그 20 s 후 임무 {st0['missions']}·상태 {st0['state']} (기대 0·watching)")
    A = {"kind": "fillet", "x0": 0.276, "y0": 0.012, "yaw_deg": 5.0}
    put(**A); note("[사람] 필릿 올림"); judge(A, wait_mission(1))
    time.sleep(20); same_ok = missions() == 1; note(f"유지 20 s 후 임무 수 {missions()} (기대 1)")
    B = {"kind": "lap", "x0": 0.266, "y0": -0.014, "yaw_deg": -6.0}
    put(**B); note("[사람] 겹치기로 교체"); judge(B, wait_mission(2))
    put(None); note("[사람] 치움"); time.sleep(20)
    put(**B); note("[사람] 같은 겹치기 재투입"); judge(B, wait_mission(3))
    c.post("/api/auto/stop")
    out = {"backend": BACKEND, "empty_no_mission": empty_ok, "same_no_rerun": same_ok, "missions": results, "timeline": timeline}
    json.dump(out, open(f"experiments/E67_autonomy_wrist_{BACKEND}.json", "w"), ensure_ascii=False, indent=1)
    print(json.dumps({k: out[k] for k in ("empty_no_mission", "same_no_rerun")}), flush=True)
finally:
    os.killpg(srv.pid, 15)
