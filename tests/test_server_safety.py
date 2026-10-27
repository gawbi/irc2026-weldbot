"""서버 안전 회귀 테스트(라이브 :8765 + MockBus). E19c.
1) 실기 실행 요청 → 시뮬 미리보기 먼저, 끝나면 실기 자동 실행
2) 시뮬 전용 실행을 중간 정지해도 실기는 움직이지 않음(계획 외 동작 없음)
3) 미연결/검증 미통과 계획은 실기 거부
"""
import time
import httpx
import numpy as np

API = __import__("os").environ.get("WELDBOT_TEST_API", "http://127.0.0.1:8765")   # 격리 서버로 돌릴 때 지정


def wait_idle(c, timeout=120):
    t = time.time()
    while time.time() - t < timeout:
        if c.get("/api/status").json()["exec"] is None:
            return True
        time.sleep(0.5)
    return False


def test_real_requires_connection():
    with httpx.Client(base_url=API, timeout=120) as c:
        c.post("/api/real/disconnect")
        pid = c.post("/api/plan", json={"params": {}, "source": "cad"}).json()["plan_id"]
        r = c.post("/api/execute", json={"plan_id": pid, "target": "real"})
        assert r.status_code == 400


def test_preview_then_real_and_no_unplanned_motion():
    with httpx.Client(base_url=API, timeout=120) as c:
        c.post("/api/stop"); wait_idle(c)
        c.post("/api/workpiece", json={"kind": "fillet"})
        assert c.post("/api/real/connect", json={"bus": "mock"}).json()["ok"]
        c.post("/api/real/reset_estop")
        c.post("/api/home", params={"target": "real"}); assert wait_idle(c)
        c.post("/api/home", params={"target": "sim"}); assert wait_idle(c)
        pid = c.post("/api/plan", json={"params": {}, "source": "cad"}).json()["plan_id"]
        r = c.post("/api/execute", json={"plan_id": pid, "target": "real"}).json()
        assert r.get("preview_first") is True
        # 미리보기 동안 실기는 정지 상태여야 함
        q0 = np.array(c.get("/api/status").json()["real"]["q"])
        targets = []
        for _ in range(200):
            st = c.get("/api/status").json()
            ex = st["exec"]
            if ex is None:
                break
            targets.append(ex["target"])
            if ex["target"] == "sim":
                assert np.max(np.abs(np.array(st["real"]["q"]) - q0)) < 0.03, "미리보기 중 실기가 움직임"
            time.sleep(0.5)
        assert "sim" in targets and "real" in targets, targets
        # 2) 시뮬 전용 실행 중간 정지 → 실기 자세 불변
        assert wait_idle(c)
        c.post("/api/real/reset_estop")
        pid2 = c.post("/api/plan", json={"params": {}, "source": "cad"}).json()["plan_id"]
        qa = np.array(c.get("/api/status").json()["real"]["q"])
        c.post("/api/execute", json={"plan_id": pid2, "target": "sim"})
        time.sleep(6)
        c.post("/api/stop")
        time.sleep(2)
        qb = np.array(c.get("/api/status").json()["real"]["q"])
        assert np.max(np.abs(qb - qa)) < 0.03, f"시뮬 정지 후 실기 이동 {np.max(np.abs(qb-qa))}"
        c.post("/api/real/disconnect")
        c.post("/api/real/reset_estop")


def test_stale_plan_after_workpiece_change_is_refused():
    """E55d: 자율 임무가 이전 공작물로 만든 계획을 재사용해 실기로 실행했던 문제 — 공작물이 바뀌면 옛 계획 거부."""
    import httpx
    with httpx.Client(base_url=API, timeout=120) as c:
        c.post("/api/stop"); c.post("/api/real/disconnect")
        c.post("/api/workpiece", json={"kind": "fillet"})
        pid = c.post("/api/plan", json={"params": {}, "source": "cad"}).json()["plan_id"]
        c.post("/api/workpiece", json={"kind": "fillet", "x0": 0.28})
        r = c.post("/api/execute", json={"plan_id": pid, "target": "sim"})
        assert r.status_code == 409 and "옛 계획" in r.json()["detail"]
        pid2 = c.post("/api/plan", json={"params": {}, "source": "cad"}).json()["plan_id"]
        assert c.post("/api/execute", json={"plan_id": pid2, "target": "sim"}).json()["ok"]
        c.post("/api/stop")
