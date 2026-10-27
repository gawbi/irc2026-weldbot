"""완전 자율 모드(weldbot/autonomy.py) 단위 시험 — 가짜 Core/에이전트로 감지·임무·정지 연동을 확인."""
import threading
import time
from types import SimpleNamespace

from weldbot.autonomy import AutoRunner


class FakeCore:
    def __init__(self):
        self.wp = SimpleNamespace(name="fillet", boxes=[SimpleNamespace(center=[0.27, 0, 0.01])], seams=[1])
        self.real = None
        self.exec = None
        self.events = []

    def camera_available(self):
        return False

    def log(self, kind, msg):
        self.events.append((kind, msg))


def _wait(cond, t=5.0):
    t0 = time.time()
    while time.time() - t0 < t:
        if cond():
            return True
        time.sleep(0.05)
    return False


def test_single_mission_targets_sim_without_real():
    core, calls = FakeCore(), []
    r = AutoRunner(core, lambda m, s, b: calls.append(m) or {"reply": "완료", "backend": b})
    assert r.start(loop=False)["ok"]
    assert _wait(lambda: r.status()["state"] == "idle" and r.missions)
    assert r.missions[0]["target"] == "sim"
    assert 'target="sim"' in calls[0] and "질문" in calls[0]


def test_auto_target_prefers_connected_real():
    core = FakeCore()
    core.real = SimpleNamespace(connected=True, estop=False)
    r = AutoRunner(core, lambda m, s, b: {"reply": "ok"})
    assert r.run_mission()["target"] == "real"
    core.real.estop = True           # 비상정지 상태면 실기 대신 시뮬
    assert r.run_mission(target="real")["target"] == "sim"


def test_watch_triggers_once_per_new_workpiece():
    core, calls = FakeCore(), []
    r = AutoRunner(core, lambda m, s, b: calls.append(s) or {"reply": "ok"})
    r.start(loop=True, interval=0.5)
    assert _wait(lambda: len(r.missions) == 1)
    time.sleep(1.2)
    assert len(r.missions) == 1      # 같은 공작물로는 재임무 없음
    core.wp = SimpleNamespace(name="lap", boxes=[SimpleNamespace(center=[0.27, 0, 0.01])], seams=[1])
    assert _wait(lambda: len(r.missions) == 2)
    r.stop()
    assert _wait(lambda: r.status()["state"] == "idle")


def test_halt_stops_watch_and_flags_running_mission():
    core, gate = FakeCore(), threading.Event()
    r = AutoRunner(core, lambda m, s, b: gate.wait(5) and {"reply": "ok"})
    r.start(loop=True, interval=0.5)
    assert _wait(lambda: r.state == "running")
    r.halt()
    assert r.halted and r.state == "running"   # Core.execute 는 이 상태에서 423 으로 거부
    gate.set()
    assert _wait(lambda: r.status()["state"] == "idle")
    assert r.start(loop=False)["ok"] and not r.halted   # 사람이 다시 켜면 해제


def test_camera_signature_tolerance():
    a = ("cam", "fillet", 0.2700, 0.0040)
    assert not AutoRunner.changed(("cam", "fillet", 0.2715, 0.0035), a)   # 잡음 1.5 mm → 같은 공작물
    assert AutoRunner.changed(("cam", "fillet", 0.2800, 0.0040), a)       # 10 mm 이동 → 새 공작물
    assert AutoRunner.changed(("cam", "lap", 0.2700, 0.0040), a)          # 같은 자리, 종류 변경
    assert AutoRunner.changed(a, None)


def test_identical_piece_after_removal_triggers_new_mission():
    core = FakeCore()
    sigs = iter([("cam", "fillet", 0.27, 0.0)] * 3 + [("cam", None)] * 3 + [("cam", "fillet", 0.27, 0.0)] * 50)
    r = AutoRunner(core, lambda m, s, b: {"reply": "ok"})
    r.signature = lambda: next(sigs)
    r.start(loop=True, interval=0.5)
    assert _wait(lambda: len(r.missions) == 2, t=10)   # 제거 확인 후 같은 종류·같은 자리 → 새 임무
    r.stop()
    assert _wait(lambda: r.status()["state"] == "idle")


def test_single_missed_detection_does_not_rearm():
    core = FakeCore()
    sigs = iter([("cam", "fillet", 0.27, 0.0)] * 3 + [("cam", None)] + [("cam", "fillet", 0.27, 0.0)] * 50)
    r = AutoRunner(core, lambda m, s, b: {"reply": "ok"})
    r.signature = lambda: next(sigs)
    r.start(loop=True, interval=0.5)
    assert _wait(lambda: len(r.missions) == 1)
    time.sleep(3)
    assert len(r.missions) == 1
    r.stop()
    assert _wait(lambda: r.status()["state"] == "idle")


def test_restart_refused_while_previous_mission_thread_alive():
    """리뷰 #1: ■/끄기 후에도 이전 임무(에이전트 응답 대기)가 살아 있으면 새 시작을 거부(두 작업 스레드 겹침 방지)."""
    core, gate = FakeCore(), threading.Event()
    r = AutoRunner(core, lambda m, s, b: gate.wait(5) and {"reply": "ok"})
    r.start(loop=True, interval=0.5)
    assert _wait(lambda: r.state == "running")
    r.halt()
    res = r.start(loop=True)
    assert not res["ok"] and "아직" in res["detail"]
    gate.set()
    assert _wait(lambda: r.status()["state"] == "idle")
    assert r.start(loop=False)["ok"]


def test_seam_hidden_after_weld_does_not_rearm_or_reweld():
    """리뷰 #3: 용접 후 비드가 용접선을 가려 'noseam' 이 연속돼도 재무장하지 않고, 다시 보여도 같은 부품을 재용접하지 않는다."""
    core = FakeCore()
    a = ("cam", "fillet", 0.27, 0.0)
    seq = [a, ("cam", "noseam")] + [("cam", "noseam")] * 4 + [a] * 50
    it = iter(seq)
    r = AutoRunner(core, lambda m, s, b: {"reply": "ok"})
    r.signature = lambda: next(it)
    r.start(loop=True, interval=0.5)
    assert _wait(lambda: len(r.missions) == 1)
    time.sleep(4)
    assert len(r.missions) == 1
    r.stop()
    assert _wait(lambda: r.status()["state"] == "idle")
