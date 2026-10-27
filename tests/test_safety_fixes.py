"""안전 리뷰(H1~H4, M2~M5, L3·L4·L7) 수정 회귀 테스트.
단위 테스트는 하드웨어·서버 없이, live_* 는 :8765 서버 + MockBus 로 실행."""
import json
import math
import sys
import time

import httpx
import numpy as np
import pytest

sys.path.insert(0, ".")
import weldbot  # noqa: F401
from weldbot.hardware import MockBus, RealArm, default_calibration
from weldbot.scene import SERVO, build_model

API = __import__("os").environ.get("WELDBOT_TEST_API", "http://127.0.0.1:8765")   # 격리 서버로 돌릴 때 지정


def _arm():
    cal = default_calibration()
    m = build_model(None, save=False)
    bus = MockBus(cal, kp_scale=1.0)
    arm = RealArm(bus, cal, model=m, kp_model=SERVO["kp"])
    arm.connect()
    return arm, bus


# ------------------------------------------------------------------ H4: NaN 판독/명령
def test_nan_read_does_not_poison_commands():
    arm, bus = _arm()
    real_read = bus.read_pos
    bus.read_pos = lambda ids: {k: v for k, v in real_read(ids).items() if k != 3}   # 서보 3 응답 없음
    q = arm.read()
    assert np.isnan(q[2]) and arm.bad_reads == 1
    before = arm.q_last_cmd.copy()
    assert arm.command(list(q), q) is None                    # NaN 목표는 버림
    assert np.allclose(arm.q_last_cmd, before)
    out = arm.command(list(before), q)                        # NaN 측정 → 적분 생략, 명령은 정상
    assert out is not None and np.all(np.isfinite(arm.q_last_cmd))
    with pytest.raises(IOError):
        arm.resync()                                          # NaN 이면 재동기화 거부
    bus.read_pos = real_read
    assert np.all(np.isfinite(arm.resync())) and arm.bad_reads == 0


# ------------------------------------------------------------------ M1: 스텝 제한
def test_step_limiter_bounds_jumps():
    arm, _ = _arm()
    q0 = arm.q_last_cmd.copy()
    target = q0.copy(); target[1] += 1.0                      # 1 rad 점프 요청
    lim = arm.vmax * 1.5 * arm.dt
    prev = q0
    for _ in range(5):
        out = arm.command(list(target), None)
        assert np.max(np.abs(out - prev)) <= lim + 1e-9
        prev = out
    assert lim < 0.05                                         # 이전: 0.19 rad/스텝(≈9.6 rad/s)


# ------------------------------------------------------------------ L7: 닫힌 용접선 공백
def test_closed_seam_gap_wraps():
    from weldbot.inspect import metrics
    n = 400
    a = np.linspace(0, 2 * math.pi, n)
    seam = np.stack([0.27 + 0.02 * np.cos(a), 0.02 * np.sin(a), np.full(n, 0.004)], 1)
    keep = (a > 0.4) & (a < 2 * math.pi - 0.4)                # 시작점(0 rad)을 가로지르는 0.8 rad 공백
    r = metrics(seam[keep], seam.tolist())
    # 호 길이 16 mm − 양끝 피복 반경 2×2 mm ≈ 12 mm 하나로 잡혀야 함(wrap 없으면 ≈6 mm 두 조각)
    assert 10.0 < r["max_gap_mm"] < 14.5, r["max_gap_mm"]


# ------------------------------------------------------------------ L3: 기록 정리
def test_trim_history_starts_at_user():
    from weldbot.agent import trim_history
    h = [{"role": "user"}, {"role": "assistant", "tool_calls": [1]}, {"role": "tool"}, {"role": "tool"},
         {"role": "assistant"}, {"role": "user"}, {"role": "assistant"}]
    t = trim_history(h, n=4)
    assert t[0]["role"] == "user" and t == h[5:]


# ------------------------------------------------------------------ M5: SSE 축약은 유효한 JSON
def test_sse_safe_is_valid_json():
    from weldbot.server import _sse_safe
    big = {"type": "tool_result", "name": "detect_seams",
           "result": {"seams": [{"points": [[0.1, 0.2, 0.3]] * 5000, "note": "x" * 9000}], "info": {"a": list(range(500))}}}
    s = json.dumps(_sse_safe(big), ensure_ascii=False)
    assert len(s) < 20000 and json.loads(s)["name"] == "detect_seams"


# ------------------------------------------------------------------ live: 서버 안전 동작
def _c():
    return httpx.Client(base_url=API, timeout=120)


def _idle(c, t=120):
    t0 = time.time()
    while time.time() - t0 < t:
        if c.get("/api/status").json()["exec"] is None:
            return True
        time.sleep(0.3)
    return False


def test_live_estop_blocks_home_and_reset_during_exec():
    with _c() as c:
        c.post("/api/stop"); _idle(c); c.post("/api/real/disconnect")
        assert c.post("/api/real/connect", json={"bus": "mock"}).json()["ok"]
        c.post("/api/stop")                                    # 실기 비상정지
        assert c.post("/api/home", params={"target": "real"}).status_code == 403     # H1
        pid = c.post("/api/plan", json={"params": {}, "source": "cad"}).json()["plan_id"]
        c.post("/api/execute", json={"plan_id": pid, "target": "sim"})
        assert c.post("/api/real/reset_estop").status_code == 409                     # H1: 실행 중 해제 금지
        c.post("/api/stop"); _idle(c)
        r = c.post("/api/real/reset_estop")
        assert r.status_code == 200 and all(np.isfinite(r.json()["q"]))
        c.post("/api/real/disconnect")


def test_live_connect_blocked_during_exec_and_disconnect_aborts_real():
    with _c() as c:
        c.post("/api/stop"); _idle(c); c.post("/api/real/disconnect")
        pid = c.post("/api/plan", json={"params": {}, "source": "cad"}).json()["plan_id"]
        c.post("/api/execute", json={"plan_id": pid, "target": "sim"})
        assert c.post("/api/real/connect", json={"bus": "mock"}).status_code == 409   # H2
        c.post("/api/stop"); _idle(c)
        assert c.post("/api/real/connect", json={"bus": "mock"}).json()["ok"]
        c.post("/api/real/reset_estop")
        c.post("/api/home", params={"target": "real"}); _idle(c)
        # 이미 시뮬로 재생한 계획 → 바로 실기 실행, 도중 해제하면 실행 중단
        c.post("/api/home", params={"target": "sim"}); _idle(c)
        pid = c.post("/api/plan", json={"params": {}, "source": "cad"}).json()["plan_id"]
        c.post("/api/execute", json={"plan_id": pid, "target": "sim"}); _idle(c)
        r = c.post("/api/execute", json={"plan_id": pid, "target": "real"})
        assert r.status_code == 200 and r.json()["target"] == "real"
        time.sleep(2)
        c.post("/api/real/disconnect")
        assert c.get("/api/status").json()["exec"] is None
        c.post("/api/home", params={"target": "sim"}); _idle(c)


def test_live_home_plan_cannot_run_as_real_and_target_validated():
    with _c() as c:
        c.post("/api/stop"); _idle(c); c.post("/api/real/disconnect")
        assert c.post("/api/real/connect", json={"bus": "mock"}).json()["ok"]
        c.post("/api/real/reset_estop")
        hid = c.post("/api/home", params={"target": "sim"}).json()["plan_id"]; _idle(c)
        assert c.post("/api/execute", json={"plan_id": hid, "target": "real"}).status_code == 403   # M2
        pid = c.post("/api/plan", json={"params": {}, "source": "cad"}).json()["plan_id"]
        assert c.post("/api/execute", json={"plan_id": pid, "target": "robot"}).status_code == 400  # L4
        c.post("/api/real/disconnect")


def test_live_status_json_always_valid():
    with _c() as c:
        r = c.get("/api/status")
        assert r.status_code == 200 and json.loads(r.text)                # NaN 이 섞이면 500 이 났음(H4)


def test_halted_autonomy_blocks_agent_only():
    """리뷰 #4: ■ 후 중단된 자율 임무의 에이전트 요청만 423, 사람 운영자(UI, 헤더 없음)의 홈 복귀 등은 허용."""
    from types import SimpleNamespace
    from fastapi import HTTPException
    from weldbot.server import Core
    fake = SimpleNamespace(auto=SimpleNamespace(halted=True, state="running"))
    Core._check_auto_halt(fake, by_agent=False)            # 운영자: 통과
    try:
        Core._check_auto_halt(fake, by_agent=True)
        raise AssertionError("에이전트 요청이 차단되지 않음")
    except HTTPException as e:
        assert e.status_code == 423
    fake.auto.state = "idle"                                 # 임무 스레드 종료 후에는 해제
    Core._check_auto_halt(fake, by_agent=True)
