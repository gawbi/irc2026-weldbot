"""실물 카메라 없이 실물 팔이 연결된 경우: 가상 카메라 인식 결과를 실기 계획에 쓰지 않는다(라이브 :8765 + MockBus)."""
import time
import httpx

API = __import__("os").environ.get("WELDBOT_TEST_API", "http://127.0.0.1:8765")   # 격리 서버로 돌릴 때 지정


def _idle(c, t=120):
    t0 = time.time()
    while time.time() - t0 < t and c.get("/api/status").json()["exec"] is not None:
        time.sleep(0.3)


def test_virtual_camera_never_drives_real_arm():
    with httpx.Client(base_url=API, timeout=120) as c:
        c.post("/api/stop"); _idle(c); c.post("/api/real/disconnect")
        c.post("/api/workpiece", json={"kind": "fillet"})
        # 실물 미연결: 가상 카메라 스캔 → 계획 출처 vision_sim
        assert c.post("/api/scan", params={"vlm": 0}).json()["n"] >= 1
        p_sim = c.post("/api/plan", json={"params": {}, "source": "auto"}).json()
        assert p_sim["report"]["seam_source"] == "vision_sim"
        # 실물(Mock) 연결 후: 가상 카메라 스캔에는 경고, 자동 계획은 지그(CAD) 좌표
        assert c.post("/api/real/connect", json={"bus": "mock"}).json()["ok"]
        c.post("/api/real/reset_estop")
        r = c.post("/api/scan", params={"vlm": 0}).json()
        assert "가상 카메라" in r.get("warning", "")
        p_jig = c.post("/api/plan", json={"params": {}, "source": "auto"}).json()
        assert p_jig["report"]["seam_source"] == "cad_jig"
        # 가상 카메라 인식으로 만든 계획은 실기 실행 거부
        assert c.post("/api/execute", json={"plan_id": p_sim["plan_id"], "target": "real"}).status_code == 403
        c.post("/api/real/disconnect")
