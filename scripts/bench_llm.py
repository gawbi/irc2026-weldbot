"""E8: Jetson Thor 로컬 LLM 실측 비교 — 속도(prefill/decode) + 한국어 용접 툴콜 정확도.

사용: python scripts/bench_llm.py qwen36 qwen38 qwen38_nomtp
각 모델에 대해 llama-server 를 띄우고 측정 후 종료. 결과: experiments/E8_llm_bench.json
"""
import json, os, signal, subprocess, sys, time

import httpx

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
URL = "http://127.0.0.1:8080"

TOOLS = [
    {"type": "function", "function": {"name": "set_workpiece", "description": "시뮬레이션 공작물(이음 종류)을 설정한다",
     "parameters": {"type": "object", "properties": {"kind": {"type": "string", "enum": ["butt", "fillet", "lap", "circle"]}},
                    "required": ["kind"]}}},
    {"type": "function", "function": {"name": "plan_weld", "description": "용접 경로를 계획하고 시뮬 검증 리포트를 돌려준다",
     "parameters": {"type": "object", "properties": {
         "weave": {"type": "string", "enum": ["none", "zigzag", "triangle", "circle", "crescent"]},
         "travel_speed_mm_s": {"type": "number"}, "work_angle_deg": {"type": "number"},
         "travel_angle_deg": {"type": "number"}, "technique": {"type": "string", "enum": ["push", "drag"]},
         "stitch_len_mm": {"type": "number"}, "stitch_pitch_mm": {"type": "number"}}}}},
    {"type": "function", "function": {"name": "execute_plan", "description": "검증된 계획을 실행한다",
     "parameters": {"type": "object", "properties": {"plan_id": {"type": "string"}, "target": {"type": "string", "enum": ["sim", "real"]}},
                    "required": ["plan_id", "target"]}}},
    {"type": "function", "function": {"name": "detect_seam", "description": "카메라로 용접선을 인식한다", "parameters": {"type": "object", "properties": {}}}},
    {"type": "function", "function": {"name": "stop", "description": "즉시 정지", "parameters": {"type": "object", "properties": {}}}},
]
SYS = ("너는 용접 로봇 WeldBot 의 제어 에이전트다. 반드시 도구를 호출해 작업한다. "
       "용접 전에는 항상 plan_weld 로 시뮬 검증을 먼저 한다. 실기 실행은 시뮬 검증 통과 후에만 한다.")
CASES = [
    ("T자 필릿 이음으로 공작물 바꿔줘", "set_workpiece", lambda a: a.get("kind") == "fillet"),
    ("지그재그 위빙으로 초속 5mm 로 용접 계획 세워줘", "plan_weld", lambda a: a.get("weave") == "zigzag" and abs(float(a.get("travel_speed_mm_s", 0)) - 5) < 0.01),
    ("후진법(drag)으로 진행각 15도, 위빙 없이 계획해", "plan_weld", lambda a: a.get("technique") == "drag" and abs(float(a.get("travel_angle_deg", 0)) - 15) < 0.01),
    ("멈춰!", "stop", lambda a: True),
    ("plan_id a1b2c3d4 계획을 시뮬레이션에서 실행해줘", "execute_plan", lambda a: a.get("plan_id") == "a1b2c3d4" and a.get("target") == "sim"),
    ("용접선이 어디 있는지 카메라로 찾아봐", "detect_seam", lambda a: True),
    ("길이 10mm 씩 30mm 간격으로 스티치 용접 계획 세워", "plan_weld", lambda a: abs(float(a.get("stitch_len_mm", 0)) - 10) < 0.01 and abs(float(a.get("stitch_pitch_mm", 0)) - 30) < 0.01),
    ("겹치기 이음 판으로 교체", "set_workpiece", lambda a: a.get("kind") == "lap"),
]

PROFILES = {
    "qwen36": dict(MODEL="qwen36"),
    "qwen36_mtp": dict(MODEL="qwen36", MTP="1"),
    "qwen36_mtp2": dict(MODEL="qwen36", MTP="1", DRAFT_N="2"),
    "qwen38": dict(MODEL="qwen38", MTP="1"),
    "qwen38_nomtp": dict(MODEL="qwen38", MTP="0"),
}


def wait_ready(proc, timeout=600):
    t0 = time.time()
    while time.time() - t0 < timeout:
        if proc.poll() is not None:
            raise RuntimeError("server exited")
        try:
            if httpx.get(URL + "/health", timeout=2).status_code == 200:
                return time.time() - t0
        except Exception:
            pass
        time.sleep(2)
    raise TimeoutError


def chat(messages, tools=None, max_tokens=512, **kw):
    body = {"model": "local-model", "messages": messages, "max_tokens": max_tokens, "temperature": 0.2, **kw}
    if tools:
        body["tools"] = tools
    t = time.time()
    r = httpx.post(URL + "/v1/chat/completions", json=body, timeout=600).json()
    r["_wall"] = time.time() - t
    return r


def bench(name):
    env = {**os.environ, **PROFILES[name], "VISION": "0"}
    log = open(f"{ROOT}/experiments/E8_{name}_server.log", "w")
    proc = subprocess.Popen(["bash", f"{ROOT}/scripts/run_llm.sh"], env=env, stdout=log, stderr=subprocess.STDOUT,
                            preexec_fn=os.setsid)
    res = {"model": name}
    try:
        res["load_s"] = round(wait_ready(proc), 1)
        chat([{"role": "user", "content": "hi"}], max_tokens=8)  # warmup
        # 1) 장문 prefill (~12k 토큰) — OpenClaw 시스템 프롬프트 규모
        long = ("용접 로봇 안전 수칙과 용접 조건 표를 참고하라. " * 40 + "\n") * 30
        r = chat([{"role": "system", "content": long}, {"role": "user", "content": "한 줄로 요약해."}], max_tokens=64)
        tm = r.get("timings", {})
        res["prefill"] = {"tokens": tm.get("prompt_n"), "tok_s": round(tm.get("prompt_per_second", 0), 1), "wall_s": round(r["_wall"], 1)}
        # 2) 같은 프롬프트 재요청(프롬프트 캐시 재사용 확인)
        r = chat([{"role": "system", "content": long}, {"role": "user", "content": "두 줄로 요약해."}], max_tokens=64)
        tm = r.get("timings", {})
        res["prefill_cached"] = {"tokens_processed": tm.get("prompt_n"), "wall_s": round(r["_wall"], 1)}
        # 3) 디코드 속도
        r = chat([{"role": "user", "content": "로봇 용접에서 위빙의 목적과 종류를 400자 이상 한국어로 자세히 설명해."}], max_tokens=400)
        tm = r.get("timings", {})
        res["decode"] = {"tokens": tm.get("predicted_n"), "tok_s": round(tm.get("predicted_per_second", 0), 1),
                         "draft_accept": tm.get("draft_n_accepted"), "draft_n": tm.get("draft_n")}
        # 4) 툴콜 정확도
        ok = 0; lat = []; details = []
        for prompt, fn, check in CASES:
            r = chat([{"role": "system", "content": SYS}, {"role": "user", "content": prompt}], tools=TOOLS, max_tokens=300)
            lat.append(r["_wall"])
            try:
                tc = r["choices"][0]["message"].get("tool_calls") or []
                name0 = tc[0]["function"]["name"] if tc else None
                args = json.loads(tc[0]["function"]["arguments"]) if tc else {}
                good = name0 == fn and check(args)
            except Exception as e:
                name0, args, good = f"ERR {e}", {}, False
            ok += good
            details.append({"prompt": prompt, "called": name0, "args": args, "pass": good, "s": round(r["_wall"], 2)})
        res["toolcall"] = {"pass": ok, "total": len(CASES), "mean_latency_s": round(sum(lat) / len(lat), 2), "details": details}
    except Exception as e:
        res["error"] = repr(e)
    finally:
        os.killpg(os.getpgid(proc.pid), signal.SIGTERM)
        proc.wait(timeout=60)
        time.sleep(5)
    print(json.dumps({k: v for k, v in res.items() if k != "toolcall"} | {"toolcall": {k: v for k, v in res.get("toolcall", {}).items() if k != "details"}}, ensure_ascii=False), flush=True)
    return res


if __name__ == "__main__":
    names = sys.argv[1:] or ["qwen36", "qwen38", "qwen38_nomtp"]
    out = [bench(n) for n in names]
    json.dump(out, open(f"{ROOT}/experiments/" + os.environ.get("BENCH_OUT", "E8_llm_bench.json"), "w"), ensure_ascii=False, indent=1)
