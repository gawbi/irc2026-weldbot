"""고도화(docs/ROADMAP.md) 회귀 시험: WPS(출처) · 용접선별 진행 · 여러 판 배치·순서(TWI) · 반복 학습(ILC) · 승인·검사·보고서."""
import os
import time

import weldbot  # noqa: F401  (EGL — mujoco 보다 먼저)
import httpx
import numpy as np
from weldbot.scene import HOME_Q, build_model, make_workpiece
from weldbot.weld_planner import WeldParams, WeldPlanner

API = os.environ.get("WELDBOT_TEST_API", "http://127.0.0.1:8765")


def test_wps_rows_have_sources_and_flag_deviations():
    from weldbot import wps
    js = wps.load()
    for r in js["rows"]:
        assert r["sources"] and all(k in js["sources"] and js["sources"][k]["url"].startswith("https://") for k in r["sources"]), r["id"]
    row = wps.lookup("fillet", "smaw")
    assert row["id"] == "WPS-S-FIL"
    dev = wps.check(row, WeldParams(travel_speed_mm_s=6.0, technique="push"))
    assert any("travel_speed" in d for d in dev) and any("technique" in d for d in dev)
    assert wps.check(wps.lookup("butt", "mock"), WeldParams()) == []


def test_plan_seam_index_marks_weld_steps():
    wp = make_workpiece("circle")
    p = WeldPlanner(build_model(wp, save=False), HOME_Q).plan(wp.seams, WeldParams())
    si = np.asarray(p.seam_idx)
    assert len(si) == len(p.q)
    assert all(si[k] == 0 for k, ph in enumerate(p.phase) if ph in ("weld", "arc_start", "crater"))
    assert all(si[k] == -1 for k, ph in enumerate(p.phase) if ph in ("move", "home"))


def test_layout_sequence_and_twi_segments():
    from weldbot.layout import DEFAULT_LAYOUT, make_layout, order, split, air_travel_mm
    wp = make_layout(DEFAULT_LAYOUT)
    names = [b.name for b in wp.boxes]
    assert len(names) == len(set(names)) and len(wp.seams) == 4
    start = np.array([0.245, 0.0, 0.2])
    assert air_travel_mm(order(wp.seams, start, "nearest"), start) <= air_travel_mm(wp.seams, start)
    s = make_workpiece("fillet").seams[0]
    bs = split(s, 3, "backstep")
    P0, P1 = np.asarray(s.points[0]), np.asarray(s.points[-1])
    d = (P1 - P0) / np.linalg.norm(P1 - P0)
    assert len(bs) == 3 and all(np.dot(np.asarray(b.points[-1]) - np.asarray(b.points[0]), d) < 0 for b in bs)   # 조각마다 반대 방향
    starts = [np.dot(np.asarray(b.points[-1]) - P0, d) for b in bs]
    assert starts == sorted(starts)                                                                      # 전체 진행은 앞으로
    sk = split(s, 4, "skip")
    assert [x.id[-2:] for x in sk] == ["#1", "#3", "#2", "#4"]
    m = build_model(wp, save=False)
    pl = WeldPlanner(m, HOME_Q).plan(wp.seams, WeldParams(sequence="nearest"))
    if not pl.report["ok"]:
        # 10-26: 노즐을 충돌 검사에 넣자 기존 통과가 거짓(원형 보스에 노즐 1.6 mm 침투)으로 드러남 → 표준 조건 실패 시
        # 용접선마다 조건 탐색(seam_search)으로 다시 계획, 안 되는 용접선은 이유와 함께 제외되어야 한다
        assert any("충돌" in x or "도달" in x for x in pl.report["issues"]), pl.report["issues"]
        from weldbot.seam_search import plan_seams
        pl, items = plan_seams(WeldPlanner(m, HOME_Q), wp.seams, WeldParams(sequence="nearest"))
        assert pl is not None and pl.report["ok"], pl.report["issues"] if pl else items
        assert all(it["status"] == "ok" or it.get("reason") for it in items)
    assert pl.report["sequence"]["air_travel_mm"]["planned"] <= pl.report["sequence"]["air_travel_mm"]["as_given"]


def test_ilc_never_returns_worse_and_improves_circle():
    from weldbot.ilc import learn
    wp = make_workpiece("circle")
    m = build_model(wp, save=False)
    pl = WeldPlanner(m, HOME_Q)
    plan = pl.plan(wp.seams, WeldParams())
    best, hist = learn(pl, m, plan, HOME_Q, iters=3, backlash=np.deg2rad([1.0] * 6))
    b = [h for h in hist if h["best"]][0]
    assert b["tip_err_mean_mm"] < hist[0]["tip_err_mean_mm"] * 0.8          # E73: 0.51 → 0.20 (3회)


def _idle(c, t=120):
    t0 = time.time()
    while time.time() - t0 < t:
        if c.get("/api/status").json()["exec"] is None:
            return True
        time.sleep(0.5)
    return False


def test_live_approve_execute_inspect_report():
    with httpx.Client(base_url=API, timeout=300) as c:
        c.post("/api/stop"); _idle(c); c.post("/api/real/disconnect")
        c.post("/api/workpiece", json={"kind": "fillet"})
        js = c.post("/api/plan", json={"params": {}, "source": "cad"}).json()
        pid = js["plan_id"]
        assert js["report"]["wps"]["id"] == "WPS-G-FIL" and js["report"]["wps"]["sources"]
        a = c.post(f"/api/plan/{pid}/approve", json={"by": "pytest"}).json()
        assert a["approved"]["by"] == "pytest"
        c.post("/api/execute", json={"plan_id": pid, "target": "sim"}); assert _idle(c)
        ins = c.post("/api/inspect", params={"vlm": 0}).json()
        assert ins["seams"][0]["verdict"] == "pass" and len(ins["heat"]) > 50
        h = c.get(f"/api/report/{pid}.html")
        assert h.status_code == 200 and "WPS-G-FIL" in h.text and "pytest" in h.text and "용접선별 결과" in h.text
        c.post("/api/home", params={"target": "sim"}); _idle(c)
