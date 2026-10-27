"""E75: OpenClaw 설정 최적화 전후 비교.
(1) 지시 없이 N 초 동안 llama.cpp 에 들어온 요청 수(백그라운드 작업), (2) 같은 지시 2개의 시간·LLM 입력 토큰·툴 사용·WPS 인용.
사용: python scripts/bench_openclaw.py <label> [idle_s]  → experiments/E75_openclaw_<label>.json"""
import json, re, sys, time
import httpx

LABEL = sys.argv[1]
IDLE = int(sys.argv[2]) if len(sys.argv) > 2 else 180
LOG = "logs/llm.log"
API = "http://127.0.0.1:8765"


def n_tasks():
    return sum(1 for l in open(LOG, errors="ignore") if "launch_slot_" in l)


out = {"label": LABEL, "t": time.strftime("%Y-%m-%d %H:%M:%S")}
a = n_tasks(); time.sleep(IDLE); b = n_tasks()
out["idle"] = {"seconds": IDLE, "llm_requests": b - a}
print("idle", out["idle"], flush=True)
reqs = [("상태 질문", "현재 상태 알려줘"),
        ("계획 지시", "T자 필릿을 지그재그 위빙으로 계획하고 시뮬 검증 결과만 알려줘. 실행은 하지 마.")]
out["requests"] = []
with httpx.Client(base_url=API, timeout=900) as c:
    for name, msg in reqs:
        c0 = n_tasks(); t0 = time.time()
        r = c.post("/api/agent/chat", json={"message": msg, "session": f"e75-{LABEL}-{int(t0)}", "backend": "openclaw"}).json()
        dt = time.time() - t0
        u = (r.get("stats") or {}).get("usage") or {}
        reply = r.get("reply") or r.get("error") or ""
        row = {"name": name, "wall_s": round(dt, 1), "prompt_tokens": u.get("prompt_tokens"), "cached_tokens": (u.get("prompt_tokens_details") or {}).get("cached_tokens"),
               "completion_tokens": u.get("completion_tokens"), "llm_requests": n_tasks() - c0, "ok": bool(r.get("reply")),
               "cites_wps": bool(re.search(r"WPS-[A-Z]", reply)), "reply_head": reply[:300]}
        out["requests"].append(row)
        print(json.dumps(row, ensure_ascii=False)[:400], flush=True)
json.dump(out, open(f"experiments/E75_openclaw_{LABEL}.json", "w"), ensure_ascii=False, indent=1)
