"""E55: 완전 자율 모드 검증 — 자율 감시 켜기 → (사람 지시 없이) 현재 공작물 임무 → 공작물 교체 → 자동 재임무."""
import json, sys, time
import httpx
backend = sys.argv[1] if len(sys.argv) > 1 else "auto"
c = httpx.Client(base_url="http://127.0.0.1:8765", timeout=120)
c.post("/api/auto/stop"); c.post("/api/stop"); c.post("/api/real/disconnect")
c.post("/api/workpiece", json={"kind": "fillet"})
c.post("/api/real/connect", json={"bus": "mock"}); c.post("/api/real/reset_estop")
c.post("/api/home", params={"target": "real"}); time.sleep(4)
t0 = time.time(); log = []
def ev():
    return [e["msg"] for e in c.get("/api/status").json()["events"]]
print(c.post("/api/auto/start", json={"loop": True, "target": "auto", "backend": backend}).json())
def wait_missions(n, timeout=600):
    seen = set()
    while time.time() - t0 < timeout:
        st = c.get("/api/auto/status").json()
        for e in ev():
            if e not in seen:
                seen.add(e)
                if any(k in e for k in ("자율", "실행 시작", "실행 완료", "용접 검사", "계획 ", "용접선", "공작물 설정")):
                    log.append((round(time.time() - t0, 1), e)); print(log[-1], flush=True)
        if st["missions"] >= n and st["state"] == "watching":
            return st
        time.sleep(2)
    return c.get("/api/auto/status").json()
st1 = wait_missions(1)
# 사람이 '재료만' 바꿔 놓는다(로봇 조작 아님)
c.post("/api/workpiece", json={"kind": "lap"}); log.append((round(time.time() - t0, 1), "[사람] 겹치기 공작물 투입")); print(log[-1])
st2 = wait_missions(2)
c.post("/api/auto/stop"); time.sleep(1); c.post("/api/real/disconnect"); c.post("/api/workpiece", json={"kind": "fillet"})
miss = c.get("/api/auto/status").json()
out = {"backend": backend, "missions": [st1.get("last"), st2.get("last")], "timeline": log}
json.dump(out, open(f"experiments/E55_autonomy_{backend}.json", "w"), ensure_ascii=False, indent=1)
for m in out["missions"]:
    if m: print("\n임무", m["n"], m["target"], m["wall_s"], "s\n", m["reply"][:500])
