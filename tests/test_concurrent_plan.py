"""E55b 회귀: 동시 계획 요청이 공유 Kinematics(MjData)를 오염시키지 않는다(라이브 :8765)."""
import threading
import httpx

API = __import__("os").environ.get("WELDBOT_TEST_API", "http://127.0.0.1:8765")   # 격리 서버로 돌릴 때 지정


def test_concurrent_plans_do_not_corrupt_each_other():
    httpx.post(API + "/api/stop", timeout=30)
    httpx.post(API + "/api/workpiece", json={"kind": "fillet"}, timeout=60)
    res = []

    def go():
        r = httpx.post(API + "/api/plan", json={"params": {}, "source": "cad"}, timeout=300).json()
        res.append(r["report"])

    ts = [threading.Thread(target=go) for _ in range(2)]
    [t.start() for t in ts]
    [t.join() for t in ts]
    assert len(res) == 2
    for rep in res:
        assert rep["ok"], rep["issues"]
        assert rep["quality_score"] > 80
