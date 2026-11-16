"""관제 화면(scripts/monitor_gui.py)이 실행 기록에서 읽어 내는 값."""
import json
import sys
import time

sys.path.insert(0, "."); sys.path.insert(0, "scripts")
import monitor_gui as mg


def write(path, lines, mode="a"):
    with open(path, mode, encoding="utf-8") as file:
        for line in lines:
            file.write(json.dumps(line) + "\n")


def line(step, t, grip=40.0, error=0.0):
    state = [1.0, 2.0, 3.0, 4.0, 5.0, 6.0, grip]
    sent = [1.0, 2.0, 3.0, 4.0 + error, 5.0, 6.0, grip]
    return {"step": step, "t": t, "state": state, "action": sent, "sent": sent}


def test_tracker_reads_laser_error_and_follows_appends(tmp_path):
    run = tmp_path / "20261111_100000"
    run.mkdir()
    trace = run / "trace.jsonl"
    write(trace, [line(0, 0.0), line(1, 0.1, error=2.5), line(2, 1.0, grip=10.0), line(3, 2.0, grip=10.0)], "w")
    tracker = mg.RunTracker(tmp_path)
    tracker.poll()
    view = tracker.view()
    assert view["steps"] == 4 and view["t"] == 2.0
    assert view["laser_on"] and view["laser_s"] == 1.0          # on from t=1.0 to 2.0
    assert [e["text"] for e in view["events"]] == ["팔 제어 시작", "레이저 ON"]
    series = tracker.series()
    assert series["t"] == [0.0, 1.0, 2.0] and series["err"][0] == 2.5 and series["laser"] == [0, 1, 1]

    with open(trace, "a", encoding="utf-8") as file:              # a torn line is kept until it completes
        file.write(json.dumps(line(4, 3.0, error=1.5))[:20])
    tracker.poll()
    assert tracker.steps == 4
    with open(trace, "a", encoding="utf-8") as file:
        file.write(json.dumps(line(4, 3.0, error=1.5))[20:] + "\n")
    tracker.poll()
    view = tracker.view()
    assert view["steps"] == 5 and view["error"] == {"deg": 1.5, "joint": 3}
    assert not view["laser_on"] and view["laser_s"] == 2.0 and view["events"][-1]["text"] == "레이저 OFF"


def test_tracker_switches_to_a_newer_run(tmp_path):
    for name, t in (("20261111_100000", 5.0), ("20261111_100500", 0.5)):
        (tmp_path / name).mkdir()
        write(tmp_path / name / "trace.jsonl", [line(0, t)], "w")
    tracker = mg.RunTracker(tmp_path)
    tracker.poll()
    assert tracker.view()["id"] == "20261111_100500" and tracker.view()["t"] == 0.5


def test_phase_and_hand_event(tmp_path):
    run = tmp_path / "20261111_100000"
    run.mkdir()
    write(run / "trace.jsonl", [line(0, 0.0), line(1, 4.0)], "w")
    processes = {}
    monitor = mg.Monitor(tmp_path, lambda: processes)
    monitor.refresh()
    snap = monitor.snapshot()
    assert snap["phase"] == "idle" and not snap["current"] and not snap["guard"]["on"]

    processes["rollout"] = {"pid": 1, "seconds": 60.0, "started": time.time() + 100}   # trace is older: not this run
    monitor.refresh()
    assert monitor.snapshot()["phase"] == "prepare"

    processes["rollout"]["started"] = time.time() - 100
    write(run / "trace.jsonl", [line(2, 5.0)])
    monitor.refresh()
    snap = monitor.snapshot()
    assert snap["phase"] == "run" and snap["current"] and snap["limit_s"] == 60.0 and not snap["tripped"]

    monitor.guard, monitor.guard_at = {"hand": True, "n": 1, "score": 0.93, "boxes": [[0.1, 0.2, 0.3, 0.4]]}, time.monotonic()
    snap = monitor.snapshot()
    assert snap["guard"] == {"on": True, "hand": True, "score": 0.93, "boxes": [[0.1, 0.2, 0.3, 0.4]], "error": None,
                             "fps": None, "age_ms": None, "detect_ms": None}
    assert snap["tripped"] and snap["run"]["events"][-1] == {"t": 5.0, "kind": "hand", "text": "손 감지 → 정지, 원위치 복귀"}
    assert monitor.tracker.series()["marks"] == [5.0]
    assert len([e for e in monitor.snapshot()["run"]["events"] if e["kind"] == "hand"]) == 1   # one event per hand

    monitor.tracker.last_read -= mg.STALL_S + 0.1                 # the policy loop stopped writing
    assert monitor.snapshot()["phase"] == "return"

    monitor.guard_at -= mg.GUARD_OFF_S + 0.1                      # guard silent = off
    assert not monitor.snapshot()["guard"]["on"]


def test_seam_line_needs_a_live_fresh_answer(tmp_path):
    monitor = mg.Monitor(tmp_path, dict)
    assert monitor.seam_view(time.monotonic()) == {"on": False, "model": False, "line": None}
    now, wall = time.monotonic(), 1000.0
    top = {"role": "top", "model": True, "detected": True, "conf": 0.98, "infer_ms": 11.0, "t": wall - 0.1,
           "pts": [[0.7, 0.66], [0.3, 0.66]], "occlusion": [0.0, 1.0]}
    monitor.seam, monitor.seam_at = {"top": top, "wrist": {"role": "wrist", "model": False}}, now
    view = monitor.seam_view(now, wall)
    assert view["on"] and view["model"] and view["line"]["pts"] == top["pts"] and view["line"]["occ"] == [0.0, 1.0]
    assert monitor.seam_view(now, wall + 1.0)["line"] is None          # YOLO stopped answering new frames
    assert monitor.seam_view(now + 2.0, wall)["on"] is False           # viewer gone
    monitor.seam = {"top": {"role": "top", "model": False}}
    assert monitor.seam_view(now, wall) == {"on": True, "model": False, "fresh": False, "line": None, "plate": None}


def test_control_view_follows_gui(tmp_path):
    monitor = mg.Monitor(folder=tmp_path, processes=lambda: {})
    now = time.monotonic()
    assert monitor.control_view(now) == {"enabled": True, "gui": False, "busy": None, "log": [], "foreign": []}
    monitor.control, monitor.control_at = {
        "rollout": {"running": True, "log": ["판 판정: T판 직선", "손 감시 준비됨: 상단 카메라에 손이 보이면 즉시 정지 후 복귀"]},
        "home": {"running": False, "log": []}, "torque": {"running": False, "log": []},
        "record": {"running": False}, "foreign": []}, now
    view = monitor.control_view(now)
    assert view["busy"] == "rollout" and view["armed"] and view["seconds"] == 60 and view["log"][0] == "판 판정: T판 직선"
    monitor.control["rollout"]["running"] = False
    monitor.control["torque"] = {"running": True, "log": ["토크 해제됨"]}
    view = monitor.control_view(now)
    assert view["busy"] == "torque" and not view["armed"] and view["log"] == ["토크 해제됨"]
    assert not monitor.control_view(now + mg.GUI_OFF_S + 0.1)["gui"]   # :8780 silent -> buttons off


def test_weld_choices_per_plate():
    assert mg.policy_label("outputs/runpod/act_x/checkpoints/040000/pretrained_model", "real_corner3_v4_mark") \
        == "real_corner3_v4_mark · 40k"
    assert mg.policy_label("outputs/hf_act_real_tplate_v4_mark_step-100000", "real_tplate_v4_mark") == "real_tplate_v4_mark · 100k"
    config = {"plates": {"tplate_seam": {"policy": "outputs/t1", "dataset": "real_tplate_v4_mark", "task": "t"},
                         "corner3_seam": {"policy": "outputs/gone", "dataset": "real_corner3_v4_mark", "task": "c"}},
              "labels": {"tplate_seam": "T판 직선"}, "problems": []}
    catalog = {"policies": [{"path": "outputs/t1", "trained_on": "real_tplate_v4_mark"},
                            {"path": "outputs/c1", "trained_on": "real_corner3_v4_cut"}]}
    out = mg.weld_choices(config, catalog)
    assert [o["path"] for o in out["options"]["tplate_seam"]] == ["outputs/t1"]           # only T-plate policies
    assert out["options"]["tplate_seam"][0]["mark"]
    assert [o["path"] for o in out["options"]["corner3_seam"]] == ["outputs/gone", "outputs/c1"]  # current kept
    assert out["plates"]["tplate_seam"]["label"] == "real_tplate_v4_mark"
