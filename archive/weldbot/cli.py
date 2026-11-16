"""WeldBot 툴 CLI — OpenClaw 스킬이 exec 로 호출하는 단일 진입점.

내장 에이전트(agent.dispatch)와 동일한 툴 의미·요약 JSON 을 돌려준다.
  weldbot status
  weldbot workpiece block_pac|blocks_butt|blocks_step [--x 0.25] [--y 0.05] [--yaw 0] [--size 68x50x25]  (주지 않은 값은 지금 배치 유지)
  weldbot scan
  weldbot plan weave=zigzag weave_amp_mm=2.5      (또는 JSON 한 덩어리)
  weldbot exec <plan_id> sim|real
  weldbot inspect                       (실행이 끝날 때까지 기다린 뒤 비드 검사)
  weldbot wait [초]                     (실행 완료까지 대기 — sleep 대신 사용)
  weldbot stop | weldbot home [sim|real]
"""
from __future__ import annotations

import json
import sys

from .agent import dispatch

USAGE = __doc__


def _val(v: str):
    if v.lower() in ("true", "false"):
        return v.lower() == "true"
    try:
        return int(v) if v.lstrip("-").isdigit() else float(v)
    except ValueError:
        return v


def _plan_args(rest: list[str]) -> dict:
    """JSON 한 덩어리 또는 key=value 나열 둘 다 허용(LLM 의 인용부호 실수 방지)."""
    if not rest:
        return {}
    joined = " ".join(rest).strip()
    if joined.startswith("{"):
        return json.loads(joined)
    out = {}
    for tok in rest:
        if "=" in tok:
            k, v = tok.split("=", 1)
            out[k.strip().lstrip("-")] = _val(v.strip())
    return out


def main(argv=None):
    a = list(sys.argv[1:] if argv is None else argv)
    if not a or a[0] in ("-h", "--help", "help"):
        print(USAGE)
        return 0
    cmd, rest = a[0], a[1:]
    if cmd == "status":
        out = dispatch("get_status", {})
    elif cmd == "workpiece":
        args = {"kind": rest[0] if rest else "fillet"}
        if "--yaw" in rest:
            args["yaw_deg"] = float(rest[rest.index("--yaw") + 1])
        for flag, key in (("--x", "x0"), ("--y", "y0")):   # 블록 중심 위치(m): x 로봇 앞쪽 +, y 로봇 왼쪽 +
            if flag in rest:
                args[key] = float(rest[rest.index(flag) + 1])
        if "--size" in rest:                      # 블록 치수 길이x폭x높이 mm (예: --size 60x40x45)
            args["block_mm"] = [float(v) for v in rest[rest.index("--size") + 1].lower().split("x")]
        out = dispatch("set_workpiece", args)
    elif cmd == "scan":
        out = dispatch("detect_seams", {})
    elif cmd == "plan":
        out = dispatch("plan_weld", _plan_args(rest))
    elif cmd == "exec":
        if not rest:
            out = {"error": "usage: weldbot exec <plan_id> sim|real"}
        else:
            out = dispatch("execute_plan", {"plan_id": rest[0], "target": rest[1] if len(rest) > 1 else "sim"})
    elif cmd == "inspect":
        out = dispatch("inspect_weld", {})
    elif cmd == "wait":
        out = dispatch("wait_idle", {"timeout_s": float(rest[0]) if rest else 180})
    elif cmd == "stop":
        out = dispatch("stop", {})
    elif cmd == "home":
        out = dispatch("go_home", {"target": rest[0] if rest else "sim"})
    else:
        out = {"error": f"unknown command {cmd}", "usage": USAGE}
    print(json.dumps(out, ensure_ascii=False, indent=1))
    return 0 if "error" not in out else 1


if __name__ == "__main__":
    sys.exit(main())
