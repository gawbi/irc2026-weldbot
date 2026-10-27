"""E47: OpenClaw 신뢰성/지연 반복 측정 — '계획만' 지시가 실제 plan_id 를 만들었는지 서버 상태로 판정."""
import json, re, sys, time
import httpx
sys.path.insert(0, ".")
from weldbot.agent import chat_openclaw
tag, n = sys.argv[1], int(sys.argv[2])
c = httpx.Client(base_url="http://127.0.0.1:8765", timeout=60)
rows = []
for i in range(n):
    c.post("/api/workpiece", json={"kind": "lap" if i % 2 else "fillet"})
    before = {p["plan_id"] for p in c.get("/api/status").json()["plans"]}
    kind = "겹치기" if i % 2 else "T자 필릿"
    t = time.time()
    try:
        r = chat_openclaw(f"{kind} 이음을 표준 조건으로 계획만 해줘. 실행은 하지 마.", f"rel-{tag}-{i}-{int(t)}")
        reply, u = r["reply"], (r["stats"].get("usage") or {})
    except Exception as e:
        reply, u = f"ERROR {e}", {}
    dt = time.time() - t
    after = {p["plan_id"] for p in c.get("/api/status").json()["plans"]}
    new = after - before
    ok = bool(new) and any(pid in reply for pid in new)
    rows.append({"tag": tag, "i": i, "ok": ok, "wall_s": round(dt, 1), "prompt": u.get("prompt_tokens"), "new_plans": len(new), "reply": reply[:120]})
    print(json.dumps(rows[-1], ensure_ascii=False), flush=True)
print("SUMMARY", tag, "ok", sum(r["ok"] for r in rows), "/", n, "mean_s", round(sum(r["wall_s"] for r in rows) / n, 1))
with open("experiments/E47_openclaw_rel.jsonl", "a") as f:
    for r in rows:
        f.write(json.dumps(r, ensure_ascii=False) + "\n")
