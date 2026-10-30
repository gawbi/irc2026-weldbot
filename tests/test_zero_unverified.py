"""10-27: LeRobot(SO-102) 보정을 가져온 임시 영점(zero_verified=false)으로는 실제 서보 이동을 거부해야 한다."""
import json
import zipfile

from fastapi.testclient import TestClient


def test_import_marks_zero_unverified(tmp_path, monkeypatch):
    import scripts.import_lerobot_calib as imp  # noqa: F401  (경로 확인용)
    from weldbot.hardware import JointCalib
    assert JointCalib("x", 1).zero_verified is False            # 기본은 미확인
    z = tmp_path / "c.zip"
    data = {n: {"id": i + 1, "drive_mode": 0, "homing_offset": 10 * i, "range_min": 1000, "range_max": 3000}
            for i, n in enumerate(imp.ORDER)}
    with zipfile.ZipFile(z, "w") as f:
        f.writestr("robots/so102_follower/so102_follower.json", json.dumps(data))
    loaded, _ = imp.load_follower(str(z))
    assert loaded["elbow_flex"]["homing_offset"] == 20


def test_real_moves_refused_when_zero_unverified():
    import weldbot.server as W
    with TestClient(W.app) as c:
        assert c.post("/api/workpiece", json={"kind": "block_pac", "x0": 0.25}).status_code == 200
        assert c.post("/api/real/connect", json={"bus": "mock"}).json()["ok"]
        try:
            W.core.zero_unverified = True                       # 실제 서보 + 미확인 영점 상황
            r = c.post("/api/home", params={"target": "real"})
            assert r.status_code == 403 and "영점" in r.text
            pid = c.post("/api/plan", json={"params": {}, "source": "cad"}).json()["plan_id"]
            r = c.post("/api/execute", json={"plan_id": pid, "target": "real"})
            assert r.status_code == 403 and "영점" in r.text
        finally:
            W.core.zero_unverified = False
            c.post("/api/real/disconnect")


def test_no_real_commands_when_zero_unverified():
    """영점 미확인이면 대기 중 유지 명령(중력 보상·그리퍼 0)도 보내지 않고, 트윈이 실물 자세를 따라간다."""
    import time
    import numpy as np
    import weldbot.server as W
    with TestClient(W.app) as c:
        assert c.post("/api/real/connect", json={"bus": "mock"}).json()["ok"]
        try:
            W.core.zero_unverified = True
            arm = W.core.real
            sent = []
            orig = arm.bus.write_goal
            arm.bus.write_goal = lambda g: (sent.append(g), orig(g))
            time.sleep(0.5)                                     # 제어 루프 50 Hz × 0.5 s
            assert sent == []
            q_real = arm.read()
            assert np.allclose(W.core.hold_q, q_real, atol=1e-3)
        finally:
            W.core.zero_unverified = False
            c.post("/api/real/disconnect")


def test_teleop_mirror_moves_twin_without_real_commands():
    """텔레옵 브리지(ZMQ) 관절값이 들어오면 트윈·실물 고스트가 따라가고, 서버는 실물에 연결·명령하지 않는다."""
    import time
    import numpy as np
    import weldbot.server as W
    from weldbot.hardware import JointCalib, lerobot_pos_to_rad
    from weldbot.scene import ALL_JOINTS
    cal = [JointCalib(n, i + 1, zero_tick=2048, min_tick=1048, max_tick=3048) for i, n in enumerate(ALL_JOINTS)]
    pos = {c.name: 0.0 for c in cal}
    pos.update(shoulder_pan=20.0, elbow_flex=-15.0, gripper=50.0)
    q = lerobot_pos_to_rad(pos, cal)
    assert abs(q[0] - np.deg2rad(20.0)) < np.deg2rad(0.2)       # DEGREES: 범위 중앙 = 0°
    with TestClient(W.app) as c:
        try:
            W.core.teleop = {"t": time.time() + 3600, "q": q}    # 계속 '최신'
            time.sleep(1.0)
            s = W.core.snapshot()
            assert s["real"]["teleop"] and not s["real"]["connected"] and "poses_real" in s
            assert np.allclose(W.core.hold_q, q) and W.core.real is None
            assert abs(W.core.sim.q[0] - q[0]) < np.deg2rad(3)       # 트윈이 따라감
        finally:
            W.core.teleop = None


def test_mirror_off_and_urdf_zero_pose():
    """미러링을 끄면 트윈이 실물과 분리되고, /api/sim/pose 로 URDF q=0 자세를 표시할 수 있다(실물 명령 없음)."""
    import time
    import numpy as np
    import weldbot.server as W
    with TestClient(W.app) as c:
        try:
            W.core.teleop = {"t": time.time() + 3600, "q": [0.3] * 7}
            assert c.post("/api/sim/pose", json={"q": [0] * 7}).status_code == 409      # 미러링 중 거부
            assert c.post("/api/teleop/mirror", params={"on": False}).json()["mirror"] is False
            assert c.post("/api/sim/pose", json={"q": [0] * 7}).json()["ok"]
            time.sleep(0.5)
            s = W.core.snapshot()
            assert "poses_real" not in s and not s["real"].get("teleop")
            assert np.max(np.abs(W.core.sim.q[:6])) < np.deg2rad(2)                     # 트윈 = URDF 0 자세 유지
        finally:
            W.core.teleop = None
            W.core.teleop_mirror = True


def test_mirror_roll_crossing_pi_does_not_spin_twin():
    """wrist_roll 이 +179° → −179° 로 넘어가면(같은 자세) 트윈이 반대로 한 바퀴 돌지 않고 바로 옮겨 간다."""
    import time
    import numpy as np
    import weldbot.server as W
    from weldbot.scene import ALL_JOINTS
    k = ALL_JOINTS.index("wrist_roll")
    q = [0.0] * 7
    with TestClient(W.app) as c:
        try:
            q[k] = np.deg2rad(179); W.core.teleop = {"t": time.time() + 3600, "q": list(q)}
            time.sleep(1.0)
            q[k] = np.deg2rad(-179); W.core.teleop = {"t": time.time() + 3600, "q": list(q)}
            time.sleep(0.2)
            assert abs(W.core.sim.q[k] - np.deg2rad(-179)) < np.deg2rad(15)    # 반대로 한 바퀴 도는 중이면 수십~백여 도 차이
        finally:
            W.core.teleop = None


def test_keyboard_jog_moves_twin_only():
    """키보드 조종(/api/sim/jog): 트윈 관절을 상대 이동하고 관절 범위로 자른다. 텔레옵 미러링 중에는 거부."""
    import time
    import numpy as np
    import weldbot.server as W
    with TestClient(W.app) as c:
        try:
            assert c.post("/api/sim/pose", json={"q": [0] * 7}).json()["ok"]
            q = c.post("/api/sim/jog", json={"dq": [0.1, 0, 0.2, 0, 0, 0]}).json()["q"]
            assert np.allclose(q[:3], [0.1, 0, 0.2])
            lo, hi = W.core.m.joint("wrist_yaw").range
            assert np.isclose(c.post("/api/sim/jog", json={"dq": [0, 0, 0, 0, 50, 0]}).json()["q"][4], hi, atol=1e-3)    # 범위로 자름
            W.core.teleop = {"t": time.time() + 3600, "q": [0.3] * 7}
            assert c.post("/api/sim/jog", json={"dq": [0.1]}).status_code == 409                          # 미러링 중 거부
        finally:
            W.core.teleop = None
