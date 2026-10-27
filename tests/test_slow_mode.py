"""첫 실물 투입용 저속 모드(speed 0.25~1.0) — 라이브 :8765 + MockBus."""
import time
import httpx
import numpy as np

API = __import__("os").environ.get("WELDBOT_TEST_API", "http://127.0.0.1:8765")   # 격리 서버로 돌릴 때 지정


def _idle(c, t=240):
    t0 = time.time()
    while time.time() - t0 < t:
        if c.get("/api/status").json()["exec"] is None:
            return True
        time.sleep(0.5)
    return False


def test_slow_mode_real_mock():
    with httpx.Client(base_url=API, timeout=120) as c:
        c.post("/api/stop"); _idle(c); c.post("/api/real/disconnect")
        c.post("/api/workpiece", json={"kind": "fillet"})
        assert c.post("/api/real/connect", json={"bus": "mock"}).json()["ok"]
        c.post("/api/real/reset_estop")
        c.post("/api/home", params={"target": "real"}); assert _idle(c)
        c.post("/api/home", params={"target": "sim"}); assert _idle(c)
        assert c.post("/api/execute", json={"plan_id": "x", "target": "sim", "speed": 0.1}).status_code in (400, 404)
        pid = c.post("/api/plan", json={"params": {}, "source": "cad"}).json()["plan_id"]
        full = c.get(f"/api/plan/{pid}", params={"stride": 1}).json()
        r = c.post("/api/execute", json={"plan_id": pid, "target": "real", "speed": 0.5}).json()
        assert r["ok"] and r.get("preview_first")
        assert abs(r["duration_s"] - 2 * 2 * full["duration_s"]) < 1.0       # 미리보기+실기, 각 2배
        slow_id = r["plan_id"]
        slow = c.get(f"/api/plan/{slow_id}", params={"stride": 1}).json()
        v_full = np.abs(np.diff(np.array(full["q"]), axis=0)).max()
        v_slow = np.abs(np.diff(np.array(slow["q"]), axis=0)).max()
        assert v_slow < 0.6 * v_full                                          # 관절 스텝 최대치 ≈ 절반
        seen = set()
        t0 = time.time()
        while time.time() - t0 < 200:
            ex = c.get("/api/status").json()["exec"]
            if ex is None and "real" in seen:
                break
            if ex:
                seen.add(ex["target"])
            time.sleep(0.5)
        assert {"sim", "real"} <= seen
        ins = c.post("/api/inspect", params={"vlm": 0}).json()
        assert ins["verdict"] == "pass", ins
        c.post("/api/real/disconnect")
