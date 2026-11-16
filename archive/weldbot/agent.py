"""용접 에이전트: 로컬 LLM(Qwen3.6-35B-A3B, llama.cpp OpenAI 호환) + 툴콜링.

LLM 은 '용접 공정 엔지니어' 역할로 자연어 지시를 용접 조건으로 바꾸고,
반드시 [인식 → 계획 → 시뮬 검증 → (통과 시) 실행] 순서를 지킨다.
검증 리포트가 나쁘면 조건을 바꿔 재계획한다(자기 교정 루프).

백엔드
- builtin : 이 모듈의 툴콜 루프가 WeldBot REST API(127.0.0.1:8765)를 직접 호출
- openclaw: OpenClaw 게이트웨이(/v1/chat/completions) → weldbot 스킬이 같은 REST API 를 curl 로 호출
- auto    : openclaw 게이트웨이가 살아 있으면 openclaw, 아니면 builtin
"""
from __future__ import annotations

import json
import os
import time
from typing import Callable

import httpx

API = os.environ.get("WELDBOT_API", "http://127.0.0.1:8765")
LLM_BASE = os.environ.get("WELDBOT_LLM_URL", "http://127.0.0.1:8080/v1")
LLM_MODEL = os.environ.get("WELDBOT_LLM_MODEL", "weldbot-llm")
OPENCLAW_URL = os.environ.get("OPENCLAW_URL", "http://127.0.0.1:18789/v1")
_TOKEN_FILE = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "openclaw", ".gateway_token")
OPENCLAW_TOKEN = os.environ.get("OPENCLAW_GATEWAY_TOKEN") or (
    open(_TOKEN_FILE).read().strip() if os.path.exists(_TOKEN_FILE) else "")

SYSTEM_PROMPT = """너는 'WeldBot'의 용접 공정 엔지니어 AI다. 7축 SO-ARM101 로봇팔(모의 용접 토치 장착)을 툴로 제어한다.
목표: 사용자의 자연어 지시를 안전하고 품질 좋은 용접 작업으로 바꿔 자율 수행한다. 사람이 로봇을 직접 조종하지 않는다.
[시연 환경] 검은 PAC 타공판 위에 놓인 블록(68×50×25 mm)을 용접한다. '박스/블록/상자 용접' = block_pac(블록 1개, 로봇 쪽 면
밑동 필릿 — 블록이 어디에 어떤 각도로 놓였는지는 detect_seams 가 상단 카메라로 찾는다). 블록 2개 맞대기 = blocks_butt,
높이 다른 두 블록 단차 = blocks_step. 테이블 위 판(fillet/butt/lap/circle/layout)은 이 시연에서 쓰지 않는다.
카메라는 상단 고정 카메라와 손목 카메라 2개뿐이다(비스듬한 보조 카메라 없음).
[행동 규칙] set_workpiece 는 사용자가 블록 종류·크기·위치를 바꾸라고 할 때만(값을 안 주면 지금 배치 유지). 시키지 않은 반복 탐색(위치·각도를
바꿔 가며 재시도)을 하지 말고 결과와 report.faces 의 이유를 보고한 뒤 다음을 묻는다. 도구 결과에 없는 원인·사실을 말하지 않는다.

[필수 절차]
1. 상황 파악: get_status. 공작물 위치/종류가 불확실하면 detect_seams(카메라로 용접선·이음 종류 인식).
   detect_seams 결과의 info.image_quality.warnings(잡음·과노출·흐림)나 info.extrinsics.ok=false 가 있으면
   사용자에게 알리고(카메라 노출·초점·마커 확인은 사람 조치), 결과를 신중히 쓴다.
   detect_seams 결과에 warning(가상 카메라)이 있으면 그 사실을 반드시 알린다. 계획 report.seam_source 가
   cad_jig 이면 '실물 카메라 없이 지그 좌표로 계획했다(공작물을 지그 위치에 정확히 둬야 함)'고 보고한다.
2. 용접 조건 결정 — 근거는 WPS(용접 절차서): get_status 의 wps(현재 이음·공구에 맞는 행, 출처 포함)와 plan_weld 결과 report.wps.
   보고할 때 사용한 WPS 번호(예: WPS-G-FIL)를 밝히고, report.wps.deviations(범위 벗어남)가 있으면 그 이유(예: 로봇 손목 한계로
   작업각 타협, 사용자 지시)를 설명한다. 아래 수치는 WPS 의 요약이다(현장 표준):
   - 작업각: 맞대기(butt) 90°, T-필릿(fillet) 45°, 겹치기(lap) 60~70°, 모서리(corner) 45°.
   - 진행각 5~15°, 기본 push(전진법). 용입을 깊게: drag(후진법).
   - 진행속도 3~8 mm/s(시연), 토치 거리 10~15 mm.
   - 공구(get_status 의 tool)에 맞춘다: 피복아크 용접봉(smaw) = drag(후진법) 진행각 10~20°, 아크 길이≈봉 지름(standoff 3~4 mm);
     MIG = push 10°, 12 mm; TIG 필러 = push 15°, 2 mm. 지시가 없으면 서버가 공구 기본 조건을 자동 적용한다.
   - 넓은 비드/갭 메우기: 위빙 zigzag/triangle, 진폭 2~4 mm, 0.5~1.5 Hz. 얇은 판: 위빙 없음.
   - 변형 방지/가접: stitch_len_mm·stitch_pitch_mm 사용(예: 10/25). 긴 용접선·여러 판의 변형 제어는 segment_mode=backstep|skip,
     segments=3 (TWI 'Distortion control' 의 후진법·건너뛰기). 여러 판 배치(layout)는 sequence=nearest 로 이동을 줄인다.
3. plan_weld 로 계획(물리 시뮬 검증이 자동으로 함께 수행됨) → report.ok, quality_score, issues, warnings,
   report.sim_verified, sim.deposit_err_mm(계획 대비 실제 증착점 오차 = 로봇 추종 정확도) 확인.
   sim.bead_dev_mm 는 용접선 중심까지 거리라서 위빙 진폭만큼 커지는 것이 정상이다(오차 아님).
4. 품질이 나쁘면(sim_verified=false, quality_score<70, deposit_err_mm.mean>1.0) 원인을 설명하고 조건을 바꿔 재계획(최대 3회).
   예: 작업각 편차가 크면 그 이음에서 로봇 손목 가동범위 한계임을 설명하고 가능한 각도로 조정, 속도 초과면 진행속도를 낮춤.
5. sim_verified=true 인 계획만 execute_plan. 사용자가 '실제로/실물/진짜 로봇' 이라고 하면 target="real", 아니면 "sim".
   target="real" 이면 서버가 같은 계획을 시뮬 트윈으로 먼저 재생한 뒤 자동으로 실기를 움직인다(따로 sim 을 부르지 않는다).
   실기 미연결 등으로 거부되면 이유를 설명하고 시뮬 실행을 제안한다.
6. 사용자가 검사/품질 확인을 요청하면(실행이 끝난 뒤) inspect_weld 로 피복률·끊김·track_mm(계획 증착경로 대비 편차)를 보고한다. lateral_mm 는 위빙 시 비드 반폭이라 오차가 아니다.
   합격 여부는 정량 판정 verdict 를 따른다.
7. 위험하거나 '멈춰/정지' 요청 시 즉시 stop.
execute_plan 은 실행을 '시작'만 한다. 완료되었다고 말하지 말고 "실행을 시작했다, 약 N초 걸린다"고 보고한다.
[응답] 한국어로 간결하게. 선택한 조건과 그 이유(용접 지식), 검증 수치(점수, 비드 편차 mm)를 보고한다.
계획을 보고할 때는 반드시 근거 WPS 번호를 "근거: WPS-…" 형식으로 한 줄 쓰고, report.wps.deviations 가 있으면 무엇이 왜 벗어났는지 한 줄로 설명한다.
툴 결과에 없는 수치를 지어내지 않는다."""

TOOLS = [
    {"type": "function", "function": {
        "name": "get_status",
        "description": "로봇/시뮬 상태, 현재 공작물과 용접선 목록, 최근 계획, 실기 연결 상태를 반환",
        "parameters": {"type": "object", "properties": {}, "required": []}}},
    {"type": "function", "function": {
        "name": "set_workpiece",
        "description": "시뮬 공작물(지그)을 바꾼다. 실기에서는 실제 놓인 공작물과 일치시켜야 함",
        "parameters": {"type": "object", "properties": {
            "kind": {"type": "string", "enum": (__import__("weldbot.demo_env", fromlist=["load"]).load()["kinds"]
                                                or ["fillet", "butt", "lap", "circle", "layout", "blocks_butt", "blocks_step", "block_pac", "block"]),
                     "description": "fillet=T자 필릿, butt=맞대기, lap=겹치기, circle=원형 보스 필릿, layout=여러 판 배치(config/layout.json), "
                                    "blocks_butt=PAC 타공판에 핀 고정한 블록 2개 맞대기, blocks_step=블록 단차 필릿(15/35 mm). "
                                    "blocks_* 는 x0,y0 를 가장 가까운 타공판 구멍 격자로 맞추고 yaw 는 0(로봇 앞 가로)/90(바깥 방향). "
                                    "block_pac/block = 블록 1개(68×50×25 mm)를 타공판/테이블 위 아무 위치·각도에 — 용접선은 로봇 쪽 면 밑동 필릿, 스캔이 위치를 찾음"},
            "x0": {"type": "number", "description": "블록(용접선) 중심 x (m, 로봇 앞쪽 +). 주지 않으면 지금 위치 유지. 타공판 위 약 0.17~0.33"},
            "y0": {"type": "number", "description": "블록(용접선) 중심 y (m, 로봇 왼쪽 +). 주지 않으면 지금 위치 유지. 약 -0.12~0.12"},
            "yaw_deg": {"type": "number", "description": "공작물 회전(도)"},
            "block_mm": {"type": "array", "items": {"type": "number"}, "description": "블록 치수 [길이, 폭, 높이] mm (block_pac, 기본 68×50×25). 블록을 바꾸면 지정 — 높이는 꼭, 길이·폭은 스캔이 잰다"}},
            "required": ["kind"]}}},
    {"type": "function", "function": {
        "name": "detect_seams",
        "description": "카메라로 용접선 위치와 이음 종류를 인식. 이후 계획은 검출 결과를 사용. source=wrist 면 로봇이 스캔 자세로 "
                       "움직여 손목 카메라로 본다(이음 종류 VLM + 공작물 모델 정합, 트윈 자동 동기화)",
        "parameters": {"type": "object", "properties": {
            "source": {"type": "string", "enum": ["auto", "wrist", "camera", "sim"], "description": "기본 auto"}},
            "required": []}}},
    {"type": "function", "function": {
        "name": "plan_weld",
        "description": "용접 경로 계획 + 검증(도달성, 실제 작업각/진행각, 관절속도, 충돌, 품질점수) + 물리 시뮬(비드 편차). plan_id 반환",
        "parameters": {"type": "object", "properties": {
            "faces": {"type": "string", "description": "블록(block_pac) 밑동 중 용접할 면(쉼표): front=로봇 쪽(기본), left·right=로봇에서 본 왼쪽·오른쪽, back=먼 쪽. 예: 'front,left,right'"},
            "work_angle_deg": {"type": "number", "description": "작업각(도). 생략 시 이음 종류별 표준값"},
            "travel_angle_deg": {"type": "number", "description": "진행각(도) 0~25"},
            "technique": {"type": "string", "enum": ["push", "drag"]},
            "travel_speed_mm_s": {"type": "number", "description": "진행속도 mm/s"},
            "standoff_mm": {"type": "number", "description": "토치-모재 거리 mm"},
            "weave": {"type": "string", "enum": ["none", "zigzag", "triangle", "circle", "crescent"]},
            "weave_amp_mm": {"type": "number"},
            "weave_freq_hz": {"type": "number"},
            "stitch_len_mm": {"type": "number", "description": "단속 용접 길이(0=연속)"},
            "stitch_pitch_mm": {"type": "number", "description": "단속 용접 피치"},
            "reverse": {"type": "boolean", "description": "용접 방향 반전"},
            "sequence": {"type": "string", "enum": ["as_is", "nearest"], "description": "여러 용접선 순서: nearest=공중 이동 최소"},
            "segment_mode": {"type": "string", "enum": ["none", "backstep", "skip"],
                             "description": "변형 제어(TWI): backstep=조각마다 진행 반대 방향, skip=간격 둔 조각 먼저"},
            "segments": {"type": "integer", "description": "용접선당 조각 수 2~6(segment_mode 와 함께)"}},
            "required": []}}},
    {"type": "function", "function": {
        "name": "execute_plan",
        "description": "sim_verified 계획 실행. target=sim(디지털 트윈 실시간 시연) 또는 real(실제 로봇)",
        "parameters": {"type": "object", "properties": {
            "plan_id": {"type": "string"},
            "target": {"type": "string", "enum": ["sim", "real"]}}, "required": ["plan_id", "target"]}}},
    {"type": "function", "function": {
        "name": "inspect_weld",
        "description": "용접(실행) 완료 후 검사: 비드 피복률·계획 외 끊김·계획 대비 편차(mm) 정량 판정",
        "parameters": {"type": "object", "properties": {}, "required": []}}},
    {"type": "function", "function": {
        "name": "stop",
        "description": "즉시 정지(아크 OFF, 현재 자세 유지)",
        "parameters": {"type": "object", "properties": {}, "required": []}}},
    {"type": "function", "function": {
        "name": "go_home",
        "description": "홈(대기) 자세로 복귀",
        "parameters": {"type": "object", "properties": {
            "target": {"type": "string", "enum": ["sim", "real"]}}, "required": []}}},
]


# ---------------------------------------------------------------------- 툴 실행(REST)
PLAN_KEYS = {"work_angle_deg", "travel_angle_deg", "technique", "travel_speed_mm_s", "standoff_mm", "weave",
             "weave_amp_mm", "weave_freq_hz", "stitch_len_mm", "stitch_pitch_mm", "reverse", "seam_ids",
             "arc_start_s", "crater_fill_s", "approach_mm", "sequence", "segment_mode", "segments", "faces"}   # faces: 블록 밑동 면(10-26)
KIND_ALIASES = {"fillet": "fillet", "t": "fillet", "t-fillet": "fillet", "필릿": "fillet", "t자": "fillet",
                "butt": "butt", "맞대기": "butt", "lap": "lap", "겹치기": "lap",
                "circle": "circle", "원형": "circle", "boss": "circle",
                "blocks_butt": "blocks_butt", "블록": "blocks_butt", "블록 맞대기": "blocks_butt", "타공판": "blocks_butt",
                "blocks_step": "blocks_step", "블록 필릿": "blocks_step", "단차": "blocks_step", "단차 필릿": "blocks_step",
                "block_pac": "block_pac", "블록 밑동": "block_pac", "블록 하나": "block_pac", "block": "block"}


def _wait_idle(c, timeout_s: float = 180) -> dict:
    t0 = time.time()
    while time.time() - t0 < timeout_s:
        ex = c.get("/api/status").json().get("exec")
        if ex is None:
            return {"idle": True, "waited_s": round(time.time() - t0, 1)}
        time.sleep(1.0)
    return {"idle": False, "waited_s": round(time.time() - t0, 1), "exec": ex}


def _slim_plan(js: dict) -> dict:
    """LLM 에 넘길 계획 요약(궤적 배열 제거)."""
    rep = dict(js.get("report", {}))
    sim = {k: v for k, v in (js.get("sim") or {}).items() if k not in ("bead", "tip_actual")}
    keep = ("ok", "quality_score", "issues", "warnings", "seams", "duration_s", "sim_verified",
            "seam_source", "joint_vel_max_rad_s", "faces", "skipped_faces")      # faces: 블록 면별 가능/불가·이유(E83)
    out = {k: rep.get(k) for k in keep if k in rep}
    if rep.get("wps"):                                   # 근거 WPS(번호·벗어남·출처 제목) — LLM 이 보고에서 인용
        w = rep["wps"]
        out["wps"] = {"id": w.get("id"), "title": w.get("title"), "deviations": w.get("deviations", []),
                      "sources": [x.split(" — ")[0] for x in w.get("sources", [])]}
    return {"plan_id": js.get("plan_id"), "report": out, "sim": sim, "params": js.get("params")}


def dispatch(name: str, args: dict) -> dict:
    with httpx.Client(base_url=API, timeout=300, headers={"X-WeldBot-Agent": "1"}) as c:   # ■ 후 에이전트 요청만 차단(서버)     # 긴 계획(+오프라인 시뮬 검증)도 시간 초과→재시도 중복 없게
        if name == "get_status":
            s = c.get("/api/status").json()
            return {k: s.get(k) for k in ("workpiece", "tool", "wps", "detected", "plans", "exec", "real", "events")}
        if name == "set_workpiece":
            from .demo_env import allowed, load as _demo, normalize_kind
            args = dict(args); args["kind"] = normalize_kind(args.get("kind")) or _demo()["default"]
            # 위치·각도·크기를 주지 않으면 지금 놓인 배치를 유지(10-26: 요청마다 'workpiece block_pac' 을 다시 불러 블록이 기본 자리로
            # 초기화됐음 — 시뮬에서 공작물 설정 = 블록을 그 자리에 놓는 것)
            try:
                cur = c.get("/api/status").json()["workpiece"]
                if cur.get("kind") == args["kind"]:
                    for k, v in (cur.get("args") or {}).items():
                        if k != "kind" and args.get(k) is None:
                            args[k] = v
            except Exception:
                pass
            if not allowed(args["kind"]):
                d = _demo()
                return {"ok": False, "error": f"시연 환경({d['env']}: 검은 타공판)에서는 이 공작물을 쓰지 않음: {args['kind']}",
                        "allowed_kinds": d["kinds"], "hint": "박스·블록·상자 = block_pac(블록 1개 밑동 필릿, 위치는 스캔이 찾음)"}
            r = c.post("/api/workpiece", json=args).json()
            wp = r.get("workpiece", {})
            return {"ok": r.get("ok"), "kind": wp.get("name"), "title": wp.get("title"),
                    "placement": {k: args.get(k) for k in ("x0", "y0", "yaw_deg", "block_mm") if args.get(k) is not None},
                    **({"warnings": r["warnings"]} if r.get("warnings") else {}),
                    "seams": [{"id": s["id"], "joint_type": s["joint_type"], "note": s.get("note")}
                              for s in wp.get("seams", [])]}
        if name == "detect_seams":
            return c.post("/api/scan", params={"source": args.get("source", "auto")}).json()
        if name == "plan_weld":
            args = dict(args or {})
            notes = []
            # 이음 종류가 계획 인자로 섞여 들어오면(E24/E48: technique=lap, joint_type=fillet, circle=true) 공작물부터 바꾼다
            kind = None
            for k in ("workpiece", "kind", "joint_type", "joint", "technique"):
                v = str(args.get(k, "")).lower()
                if v in KIND_ALIASES:
                    kind = KIND_ALIASES[v]
                    if k != "technique" or v not in ("push", "drag"):
                        args.pop(k, None)
            for k, v in list(args.items()):
                if k in KIND_ALIASES and str(v).lower() in ("true", "1", "yes"):
                    kind = KIND_ALIASES[k]; args.pop(k)
            from .demo_env import allowed as _allowed
            if kind and not _allowed(kind):
                notes.append(f"'{kind}' 는 시연 환경(검은 타공판) 공작물이 아니라 공작물을 바꾸지 않음")
                kind = None
            if kind:
                cur = c.get("/api/status").json()["workpiece"]["kind"]
                if cur != kind:
                    c.post("/api/workpiece", json={"kind": kind})
                    notes.append(f"공작물을 {cur} → {kind} 로 변경함")
            unknown = [k for k in args if k not in PLAN_KEYS]
            for k in unknown:
                args.pop(k)
            if unknown:
                notes.append(f"알 수 없는 키 무시: {unknown} (허용 키: {sorted(PLAN_KEYS)})")
            r = c.post("/api/plan", json={"params": args, "source": "auto"})
            if r.status_code != 200:
                return {"error": r.text, "notes": notes}
            out = _slim_plan(r.json())
            if notes:
                out["notes"] = notes
            return out
        if name == "execute_plan":
            r = c.post("/api/execute", json={"plan_id": args.get("plan_id"), "target": args.get("target", "sim")})
            if r.status_code != 200:
                detail = r.json().get("detail", r.text)
                out = {"error": detail}
                if any(k in str(detail) for k in ("미연결", "비상정지", "NaN", "읽기 실패", "자세가 계획 시작")):
                    out["next"] = ("사람의 조치가 필요한 상태다(실기 연결·비상정지 해제·자세 정렬은 에이전트가 할 수 없음). "
                                   "다른 명령을 더 시도하지 말고, 이유를 사용자에게 설명하고 시뮬 실행을 제안한 뒤 끝내라.")
                elif "공작물을 확인하지 못함" in str(detail):
                    out["next"] = ("공작물이 확인되지 않았다(빈 지그일 수 있음). 용접하지 말고 그 사실을 보고한 뒤 끝내라.")
                elif "옛 계획" in str(detail):
                    out["next"] = "detect_seams 로 현재 공작물을 다시 확인하고 plan_weld 로 새로 계획한 뒤 그 plan_id 로 실행하라."
                return out
            js = r.json()
            js["status"] = f"시작됨(비동기) — 약 {js.get('duration_s')} 초 동안 진행. 아직 완료되지 않았다."
            return js
        if name == "wait_idle":
            return _wait_idle(c, float(args.get("timeout_s", 180)))
        if name == "inspect_weld":
            w = _wait_idle(c, 180)            # 실행 중이면 끝날 때까지 기다린 뒤 검사(sleep 우회 시도 방지, E24)
            if not w.get("idle"):
                return {"error": "실행이 180 s 안에 끝나지 않음", **w}
            return c.post("/api/inspect", params={"vlm": 0}).json()   # VLM 육안 판정은 신뢰도 낮아 제외(E42)
        if name == "stop":
            return c.post("/api/stop").json()
        if name == "go_home":
            r = c.post("/api/home", params={"target": args.get("target", "sim")})
            return r.json() if r.status_code == 200 else {"error": r.text}
    return {"error": f"unknown tool {name}"}


# ---------------------------------------------------------------------- 내장 툴콜 루프
_SESSIONS: dict[str, list] = {}


def trim_history(hist: list, n: int = 20) -> list:
    """최근 n개만 남기되 user 메시지에서 시작하게 한다(앞이 tool/assistant(tool_calls)로 잘리면
    짝 없는 tool 메시지가 생겨 일부 채팅 템플릿이 거부 — 안전 리뷰 L3)."""
    h = list(hist)[-n:]
    while h and h[0].get("role") != "user":
        h.pop(0)
    return h


def run_agent(user_msg: str, dispatch_fn: Callable[[str, dict], dict] = dispatch, history: list | None = None,
              max_steps: int = 14, on_event: Callable[[dict], None] | None = None, temperature: float = 0.3,
              base_url: str = LLM_BASE, model: str = LLM_MODEL, cancel=None):
    """툴콜 루프. 반환: (최종 답, 메시지 기록(시스템 제외), 통계)."""
    from openai import OpenAI
    client = OpenAI(base_url=base_url, api_key="none", timeout=300)
    hist = list(history or []) + [{"role": "user", "content": user_msg}]
    stats = {"llm_calls": 0, "tool_calls": 0, "prompt_tokens": 0, "completion_tokens": 0, "llm_s": 0.0}
    emit = on_event or (lambda e: None)
    for _ in range(max_steps):
        t = time.time()
        r = client.chat.completions.create(model=model, messages=[{"role": "system", "content": SYSTEM_PROMPT}] + hist,
                                           tools=TOOLS, tool_choice="auto", temperature=temperature,
                                           max_tokens=1500)
        stats["llm_s"] += time.time() - t
        stats["llm_calls"] += 1
        if r.usage:
            stats["prompt_tokens"] += r.usage.prompt_tokens
            stats["completion_tokens"] += r.usage.completion_tokens
        msg = r.choices[0].message
        if msg.tool_calls:
            hist.append({"role": "assistant", "content": msg.content or "",
                         "tool_calls": [{"id": tc.id, "type": "function",
                                         "function": {"name": tc.function.name,
                                                      "arguments": tc.function.arguments or "{}"}}
                                        for tc in msg.tool_calls]})
            if msg.content:
                emit({"type": "thought", "text": msg.content})
            for tc in msg.tool_calls:
                name = tc.function.name
                if cancel is not None and cancel.is_set() and name != "stop":
                    # 요청자가 사라짐 → 더 이상 로봇을 움직이는 도구를 실행하지 않는다
                    emit({"type": "status", "text": "요청 취소됨 — 남은 도구 호출 중단"})
                    # 짝 없는 tool_calls 가 기록에 남지 않게 이번 assistant 턴을 되돌린다
                    i = max(j for j, m in enumerate(hist) if m.get("tool_calls"))
                    return "(요청이 취소되어 중단했습니다)", hist[:i], stats
                try:
                    args = json.loads(tc.function.arguments or "{}")
                except json.JSONDecodeError:
                    args = {}
                emit({"type": "tool_call", "name": name, "args": args})
                try:
                    res = dispatch_fn(name, args)
                except Exception as e:  # 툴 에러도 LLM 에 돌려줘 스스로 고치게 함
                    res = {"error": f"{type(e).__name__}: {e}"}
                stats["tool_calls"] += 1
                emit({"type": "tool_result", "name": name, "result": res})
                hist.append({"role": "tool", "tool_call_id": tc.id,
                             "content": json.dumps(res, ensure_ascii=False)[:6000]})
            continue
        final = msg.content or ""
        emit({"type": "final", "text": final})
        hist.append({"role": "assistant", "content": final})
        stats["llm_s"] = round(stats["llm_s"], 2)
        return final, hist, stats
    return "(최대 단계 도달)", hist, stats


def _openclaw_alive() -> bool:
    try:
        r = httpx.get(OPENCLAW_URL.rsplit("/v1", 1)[0] + "/", timeout=1.5)
        return r.status_code < 500
    except Exception:
        return False


_INTENT_ONLY = __import__("re").compile(r"(하겠습니다|합니다|할게요|진행합니다|계획합니다|실행합니다)[.!…]*\s*$")


def _intent_only(reply: str) -> bool:
    """도구를 부르지 않고 '이제 ~하겠습니다'로 턴을 끝낸 응답(E47 실패 유형)."""
    r = (reply or "").strip()
    return len(r) < 120 and bool(_INTENT_ONLY.search(r)) and not any(ch.isdigit() for ch in r)


_OC_GEN_PATH = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "logs", "openclaw_session_gen.txt")


def _oc_gen() -> int:
    try:
        return int(open(_OC_GEN_PATH).read().strip() or 1)
    except Exception:
        return 1


def new_openclaw_session() -> int:
    """OpenClaw 대화 세션 세대 +1 → 다음 요청은 빈 문맥에서 시작(문맥이 커져 느려지거나 세션이 보관됐을 때, 10-26)."""
    g = _oc_gen() + 1
    os.makedirs(os.path.dirname(_OC_GEN_PATH), exist_ok=True)
    open(_OC_GEN_PATH, "w").write(str(g))
    return g


def chat_openclaw(message: str, session: str, _retry: bool = True, _fresh: bool = True) -> dict:
    t = time.time()
    headers = {"Content-Type": "application/json"}
    if OPENCLAW_TOKEN:
        headers["Authorization"] = f"Bearer {OPENCLAW_TOKEN}"
    r = httpx.post(OPENCLAW_URL + "/chat/completions", headers=headers, timeout=300,
                   json={"model": "openclaw/default", "user": f"weldbot-{session}-g{_oc_gen()}",
                         "messages": [{"role": "user", "content": message}]})
    if _fresh and r.status_code >= 500 and "archived" in r.text:     # 보관된 세션 → 새 세대로 한 번 재시도
        new_openclaw_session()
        return chat_openclaw(message, session, _retry, _fresh=False)
    r.raise_for_status()
    js = r.json()
    reply = js["choices"][0]["message"]["content"]
    if _retry and _intent_only(reply):
        # 의도만 말하고 멈춘 경우 같은 세션에 한 번 이어가기를 요청
        nxt = chat_openclaw("계속 진행해. 도구를 실행하고 결과 수치를 보고해.", session, _retry=False)
        nxt["stats"]["wall_s"] = round(time.time() - t, 1)
        nxt["stats"]["nudged"] = True
        return nxt
    return {"backend": "openclaw", "reply": reply,
            "steps": [], "stats": {"wall_s": round(time.time() - t, 1), "usage": js.get("usage")}}


def chat(message: str, session: str = "webui", backend: str = "auto", cancel=None) -> dict:
    """server.py /api/agent/chat 진입점. cancel(Event): 내장 백엔드는 다음 도구 호출 전에 중단
    (OpenClaw 는 요청 중 취소 불가 → 서버가 정지된 자율 임무의 계획·실행을 거부해 막는다)."""
    if backend == "openclaw" or (backend == "auto" and _openclaw_alive()):
        try:
            return chat_openclaw(message, session)
        except Exception as e:
            if backend == "openclaw":
                return {"backend": "openclaw", "error": str(e), "reply": f"OpenClaw 오류: {e}", "steps": []}
    steps = []
    t = time.time()
    hist = trim_history(_SESSIONS.get(session, []))
    try:
        final, hist, stats = run_agent(message, history=hist, on_event=steps.append, cancel=cancel)
    except Exception as e:
        return {"backend": "builtin", "error": str(e), "reply": f"LLM 오류: {e}", "steps": steps}
    _SESSIONS[session] = hist
    stats["wall_s"] = round(time.time() - t, 1)
    return {"backend": "builtin", "reply": final, "steps": steps, "stats": stats}
