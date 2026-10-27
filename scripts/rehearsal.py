"""E44: DEMO.md 시연 대본 리허설 — 같은 세션 연속 지시(내장 에이전트) + MockBus 실기. 단계별 성공/시간 기록."""
import json, sys, time
import httpx
c = httpx.Client(base_url="http://127.0.0.1:8765", timeout=900)
backend = sys.argv[1] if len(sys.argv) > 1 else "builtin"
c.post("/api/stop"); c.post("/api/workpiece", json={"kind": "fillet"})
c.post("/api/real/connect", json={"bus": "mock"}); c.post("/api/real/reset_estop")
c.post("/api/home", params={"target": "real"})
def idle(t=240):
    t0 = time.time()
    while time.time() - t0 < t and c.get("/api/status").json()["exec"] is not None:
        time.sleep(0.5)
idle()
S = f"rehearsal-{int(time.time())}"
steps = [
    ("T자 필릿을 지그재그 위빙으로 용접해줘. 시뮬로 먼저 보여줘.", lambda st, r: any(x["name"] == "execute_plan" for x in st if x["type"] == "tool_call")),
    ("좋아, 방금 계획을 실제 로봇으로 실행해줘.", lambda st, r: any(x["name"] == "execute_plan" and x["args"].get("target") == "real" for x in st if x["type"] == "tool_call")),
    ("방금 용접 검사해줘.", lambda st, r: any(x["name"] == "inspect_weld" for x in st if x["type"] == "tool_call")),
    ("맞대기 이음을 용접하면 품질이 어떻게 나와? 이유도 설명해줘.", lambda st, r: any(k in r for k in ("손목", "가동", "한계", "기구"))),
    ("멈춰!", lambda st, r: any(x["name"] == "stop" for x in st if x["type"] == "tool_call")),
]
rows = []
for msg, judge in steps:
    idle()
    if msg.startswith("방금 용접 검사"):
        idle(300)
    t = time.time()
    js = c.post("/api/agent/chat", json={"message": msg, "session": S, "backend": backend}).json()
    dt = time.time() - t
    st = js.get("steps", [])
    ok = bool(judge(st, js.get("reply", ""))) if backend == "builtin" else ("error" not in js)
    tools = [x["name"] for x in st if x["type"] == "tool_call"]
    rows.append({"msg": msg, "ok": ok, "wall_s": round(dt, 1), "tools": tools, "reply": js.get("reply", "")[:300]})
    print(json.dumps(rows[-1], ensure_ascii=False)[:400], flush=True)
    if "실제 로봇" in msg:
        idle(300)   # 시뮬 미리보기 + 실기 실행 완료까지
ev = [e["msg"] for e in c.get("/api/status").json()["events"]][-8:]
c.post("/api/real/disconnect"); c.post("/api/workpiece", json={"kind": "fillet"})
print("PASS", sum(r["ok"] for r in rows), "/", len(rows)); print("\n".join(ev))
json.dump(rows, open(f"experiments/E44_rehearsal_{backend}.json", "w"), ensure_ascii=False, indent=1)
