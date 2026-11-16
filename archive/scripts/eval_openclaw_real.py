"""E15b: OpenClaw 게이트웨이 경로로 '실제 로봇(Mock)으로 용접' — 스킬 → weldbot CLI → 서버 sim→real."""
import json, threading, time
import httpx
c = httpx.Client(base_url="http://127.0.0.1:8765", timeout=900)
c.post("/api/stop"); c.post("/api/workpiece", json={"kind": "lap"})
print(c.post("/api/real/connect", json={"bus": "mock"}).json()); c.post("/api/real/reset_estop")
trans, stop = [], False
def watch():
    last = None; t0 = time.time()
    while not stop:
        ex = c.get("/api/status").json()["exec"]
        key = None if ex is None else (ex["target"], ex.get("then"))
        if key != last:
            trans.append({"t": round(time.time() - t0, 1), "exec": key}); last = key
        time.sleep(0.5)
th = threading.Thread(target=watch, daemon=True); th.start()
t = time.time()
js = c.post("/api/agent/chat", json={"message": "겹치기 이음을 실제 로봇으로 용접해줘. 조건은 네가 표준대로 정해.",
                                      "session": f"oc-real-{int(t)}", "backend": "openclaw"}).json()
wall = time.time() - t
for _ in range(240):
    if c.get("/api/status").json()["exec"] is None and len(trans) > 1:
        break
    time.sleep(0.5)
stop = True; time.sleep(1)
c.post("/api/real/disconnect"); c.post("/api/workpiece", json={"kind": "fillet"})
out = {"backend": js.get("backend"), "wall_s": round(wall, 1), "stats": js.get("stats"), "error": js.get("error"),
       "transitions": trans, "reply": js.get("reply")}
json.dump(out, open("experiments/E15b_openclaw_real.json", "w"), ensure_ascii=False, indent=1)
print(json.dumps(out, ensure_ascii=False, indent=1))
